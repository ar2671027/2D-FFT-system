# SME212 峰值检测系统 (Peak Detection System) — 模块设计与实现详解

> **项目概述**: 本工程在 Gowin Logos PGL22G FPGA 上实现了一个完整的 **64×64 二维数据峰值检测系统**。系统通过 UART 从 PC 接收 8 位灰度图像数据存入 BRAM，然后使用 5×5 滑动窗口遍历矩阵中的每一个像素点，检测满足局部最大值和幅度阈值双重条件的 Top-6 峰值，最终将检测结果通过数码管和 LED 呈现给用户。

---

## 目录

1. [整体架构概览](#1-整体架构概览)
2. [Top — 顶层模块](#2-top--顶层模块)
3. [Core — 峰值检测核心](#3-core--峰值检测核心)
4. [Control — 系统控制模块](#4-control--系统控制模块)
5. [KeyDebounce — 按键消抖模块](#5-keydebounce--按键消抖模块)
6. [SegWrapper — 七段数码管显示模块](#6-segwrapper--七段数码管显示模块)
7. [UartWrapper — UART 协议封装层](#7-uartwrapper--uart-协议封装层)
8. [uart_rx — UART 单字节接收器](#8-uart_rx--uart-单字节接收器)
9. [uart_tx — UART 单字节发送器](#9-uart_tx--uart-单字节发送器)
10. [Top.fdc — 管脚与时序约束](#10-topfdc--管脚与时序约束)
11. [IP 核 (BRAM / PLL)](#11-ip-核-bram--pll)
12. [测试验证 (Simulation)](#12-测试验证-simulation)
13. [设计流程 (impl.tcl)](#13-设计流程-impltcl)

---

## 1. 整体架构概览

### 1.1 系统框图

```
                          ┌──────────────────────────────────────────┐
                          │                  Top                     │
                          │                                          │
   clk ──────────────────►│──► PLL ──► core_clk ──────────────────┐  │
                          │                                        │  │
   rstn ─────────────────►│──► sys_rstn (pll_lock & rstn)          │  │
                          │                                        │  │
   keys[6:0] ────────────►│──► KeyDebounce ──► Control ──► LED[7:0]│  │
   sw[7:0] ──────────────►│       ▲                      │         │  │
                          │       │ detect_start         │         │  │
   uart_rx ──────────────►│       │ detect_finish        │         │  │
   uart_tx ◄──────────────│       │ detect_peak_num      │         │  │
                          │       ▼                      ▼         │  │
                          │  UartWrapper ──► BRAM ◄── Core ◄──────┘  │
                          │       │           │         │ disp_peak_* │
                          │       │           │         │             │
                          │       ▼           ▼         ▼             │
   seg_sel[3:0] ◄────────│── SegWrapper ◄── Control (disp_mode,     │
   seg_data[7:0] ◄───────│                   detect_time,            │
                          │                   disp_peak_*)           │
                          └──────────────────────────────────────────┘
```

### 1.2 模块层级

| 层级 | 模块名 | 文件 | 功能 |
|------|--------|------|------|
| 顶层 | **Top** | `Top.v` | 系统顶层，连接所有子模块，跨时钟域同步 |
| 控制 | **Control** | `Control.v` | 系统状态机，按键/LED/数码管控制，耗时统计 |
| 核心算法 | **Core** | `Core.v` | 5×5 窗口峰值检测，Top-6 排序维护 |
| 输入处理 | **KeyDebounce** | `KeyDebounce.v` | 多路按键同步与消抖 |
| 显示驱动 | **SegWrapper** | `SegWrapper.v` | 四位七段数码管动态扫描与十进制转换 |
| 通信 | **UartWrapper** | `UartWrapper.v` | UART 请求/响应协议与 BRAM 写入适配 |
| 通信 | **uart_rx** | `uart_rx.v` | UART 单字节接收 (多数采样) |
| 通信 | **uart_tx** | `uart_tx.v` | UART 单字节发送 |
| IP 核 | **BRAM** | 自动生成 | 4096×8bit 块 RAM，双端口读写 |
| IP 核 | **PLL** | 自动生成 | 锁相环，生成 Core 专用时钟 |
| 约束 | **Top.fdc** | `Top.fdc` | 管脚位置、时序、I/O 电气约束 |

### 1.3 时钟域设计

系统存在两个独立的时钟域：

| 时钟域 | 时钟源 | 工作模块 | 频率 |
|--------|--------|----------|------|
| `clk` (控制域) | 外部晶振输入 | Control, KeyDebounce, SegWrapper, UartWrapper, BRAM 写端口 | 50 MHz |
| `core_clk` (核心域) | PLL 输出 | Core, BRAM 读端口 | 50 MHz |

**跨时钟域 (CDC) 处理**: Top 模块中所有跨域信号均采用**两级寄存器同步**，包括 `detect_start`、`detect_finish`、`detect_peak_num`、`disp_peak_idx` 以及查询结果。BRAM 的读/写端口也分别工作在 `core_clk` 和 `clk` 时钟域。

---

## 2. Top — 顶层模块

**文件**: `source/Top.v`  
**设计者思路**: 作为系统连接中枢，不参与算法逻辑，专注于**模块互联、时钟域隔离和信号同步**。

### 2.1 核心设计决策

1. **PLL 复位管理**: 只有当外部复位 `rstn` 释放**且** PLL 锁定 `pll_lock` 有效时，才向所有内部模块释放 `sys_rstn`。这确保了 `core_clk` 稳定后才开始内部逻辑，避免了 PLL 未锁定期间 Core 在不可靠时钟下误操作。

   ```verilog
   assign sys_rstn = pll_lock & rstn;
   ```

2. **两级寄存器跨时钟域同步**: 所有在 `clk` 域和 `core_clk` 域之间传递的控制信号，全都采用标准的两级触发器同步器，有效降低亚稳态传播概率：

   - `detect_start` (clk → core_clk): 通过 `detect_start_d[1:0]` 同步
   - `detect_finish` (core_clk → clk): 通过 `detect_finish_d[1:0]` 同步
   - `detect_peak_num` (core_clk → clk): 通过 `detect_peak_num_d1/d0` 同步
   - `disp_peak_idx` (clk → core_clk): 通过 `disp_peak_idx_d1/d0` 同步
   - `disp_peak_row/col/val` (core_clk → clk): 通过各自的两级寄存器同步

3. **拨码开关实现 BRAM 地址页切换**: BRAM 的写地址和读地址中，最高 4 位由 `sw` 拨码开关提供，低 12 位由 `UartWrapper`/`Core` 负责。这种设计支持通过按键切换不同的数据页，在一次上电周期内处理多组 64×64 数据。

   ```verilog
   assign bram_wr_addr = {sw, bram_wr_addr_from_uart};  // 共 16 位
   assign bram_rd_addr = {sw, bram_rd_addr_from_core};  // 共 16 位
   ```

### 2.2 参数化设计

```verilog
parameter CLK_FREQ         = 32'd50_000_000;
parameter DATA_COLS        = 64;
parameter DATA_ROWS        = 64;
parameter COLS_ADDR_WIDTH  = 6;
parameter ROWS_ADDR_WIDTH  = 6;
```

通过参数化行列数和地址位宽，理论上可扩展到其他矩阵尺寸（如 32×32、128×128），只需修改参数并调整 BRAM IP。

---

## 3. Core — 峰值检测核心

**文件**: `source/Core.v`  
**设计者思路**: 这是整个系统的**算法核心**，负责对一个 64×64 的 8 位灰度矩阵做全遍历，利用 **5×5 滑动窗口**判断每个点是否为峰值，并维护排序后的 **Top-6** 结果。

### 3.1 峰值判定条件

一个点 `(row, col)` 被认定为峰值，必须**同时**满足三个条件：

| 条件 | 判断逻辑 | 设计意图 |
|------|----------|----------|
| **局部最大** | `center_val > max_neighbor` | 中心点必须严格大于 5×5 窗口内所有有效邻域点的值 |
| **幅度阈值** | `center_val × outer_count > 2 × outer_sum` | 中心点的值必须大于 5×5 外环有效点平均值的 2 倍 |
| **外环有效** | `outer_count != 0` | 至少存在一个外环邻域点（排除全越界的角点情况） |

**关键实现技巧 — 避免除法**: 阈值公式原始形式为 `center_val > 2 × (outer_sum / outer_count)`。设计者将其改写为交叉相乘形式 `center_val × outer_count > 2 × outer_sum`，完全消除了硬件除法器的需求，用乘法器和比较器替代。

```verilog
assign amplitude_lhs = center_val * outer_count;  // 16 位
assign amplitude_rhs = outer_sum * 2;              // 16 位
assign candidate_peak = (outer_count != 0) &&
                        (center_val > max_neighbor) &&
                        (amplitude_lhs > amplitude_rhs);
```

### 3.2 状态机设计 (6 状态)

| 状态 | 编码 | 描述 |
|------|------|------|
| `STATE_IDLE` | 0 | 等待 `detect_start` 拉高 |
| `STATE_ISSUE` | 1 | 向 BRAM 发出当前邻域点的读地址 |
| `STATE_WAIT` | 2 | 等待一周期，补偿 BRAM 的两周期读延迟 |
| `STATE_CAPTURE` | 3 | 读取 `bram_rd_data`，更新 `max_neighbor`、`outer_sum`、`outer_count` |
| `STATE_EVALUATE` | 4 | 5×5 窗口扫描完毕，判断峰值条件，维护 Top-6 |
| `STATE_DONE` | 5 | 保持完成信号，等待 Control 撤销 `detect_start` |

### 3.3 5×5 邻域窗口遍历策略

对于每个中心点 `(center_row, center_col)`：

1. 使用 `row_offset` ∈ [-2, 2] 和 `col_offset` ∈ [-2, 2] 生成 25 个候选坐标
2. **边界处理**: `req_valid = (req_row >= 0) && (req_row < 64) && (req_col >= 0) && (req_col < 64)`，只有有效坐标才访问 BRAM
3. 偏移 `(0,0)` 对应中心点本身 — 只记录 `center_val`，**不参与**邻域最大值比较
4. **外环判定**: `row_offset == -2 || row_offset == 2 || col_offset == -2 || col_offset == 2` 的点属于外环

```
    5×5 窗口示意 (数字为偏移)
    (-2,-2) (-2,-1) (-2, 0) (-2, 1) (-2, 2)   ← 外环
    (-1,-2) (-1,-1) (-1, 0) (-1, 1) (-1, 2)   ← 内环 (非外环也非中心)
    ( 0,-2) ( 0,-1) ( 0, 0) ( 0, 1) ( 0, 2)   ← 中心(0,0)
    ( 1,-2) ( 1,-1) ( 1, 0) ( 1, 1) ( 1, 2)
    ( 2,-2) ( 2,-1) ( 2, 0) ( 2, 1) ( 2, 2)   ← 外环
```

### 3.4 Top-6 排序维护

采用**在线插入排序**策略，在扫描过程中维护一个按数值降序排列的 Top-6 表：

1. **查找插入位置** (`insert_pos`): 遍历当前 Top-6 数组，找到第一个数值小于候选峰值的下标（数值相同则地址更小者优先）
2. **数组移位**: 从尾部向 `insert_pos` 方向，将元素逐个后移
3. **写入新值**: 将候选峰值写入腾出的位置
4. **饱和计数**: `peak_count` 达到 6 后不再增加，但仍然插入新的更大峰值（最小的被挤出）

```verilog
// 查找插入位置 (组合逻辑)
for (search_idx = 0; search_idx < 6; search_idx = search_idx + 1) begin
    if (!insert_valid) begin
        if (search_idx >= peak_count) begin
            insert_valid = 1'b1;   // 第一个空位
            insert_pos = search_idx;
        end
        else if ((center_val > peak_val[search_idx]) ||
                 ((center_val == peak_val[search_idx]) &&
                  ({center_row, center_col} < {peak_row[search_idx], peak_col[search_idx]}))) begin
            insert_valid = 1'b1;   // 找到更小值，插入当前位置
            insert_pos = search_idx;
        end
    end
end
```

### 3.5 结果查询接口

Core 提供**组合逻辑查询接口**，`disp_peak_idx` 改变后立即（组合延迟后）输出对应峰值的坐标和数值，无需重新启动检测：

```verilog
always @(*) begin
    if (disp_peak_idx < peak_count) begin
        disp_peak_row_r = peak_row[disp_peak_idx];
        disp_peak_col_r = peak_col[disp_peak_idx];
        disp_peak_val_r = peak_val[disp_peak_idx];
    end
end
```

---

## 4. Control — 系统控制模块

**文件**: `source/Control.v`  
**设计者思路**: 系统的**人机交互中枢**，管理整个系统的工作流程状态、处理按键输入、驱动 LED 指示和数码管显示模式。

### 4.1 系统状态机 (5 状态)

```
            ┌──────────┐
    上电 ──►│ INITED   │──(自动)──► PENDING
            └──────────┘            ▲    │
                                    │    │ KEY7=0 (进入加载)
                    KEY0 ───────────┘    ▼
                                    LOADING ──(KEY7=1)→ PENDING
                                    
            ┌──────────┐            │    │ KEY0 (开始检测)
            │  DONE    │◄───────────┘    ▼
            └────┬─────┘            RUNNING
                 │ detect_finish       │ detect_finish=1
                 │                     ▼
                 └────────────────── DONE
                 (KEY0 → 返回 PENDING)
```

| 状态 | 行为 |
|------|------|
| `INITED` | 上电复位后的初始状态，自动跳转至 `PENDING` |
| `LOADING` | UART 数据加载模式，`bram_wr_start=1`，LED7 闪烁 |
| `PENDING` | 等待用户操作：KEY7 低→LOADING，KEY0→RUNNING |
| `RUNNING` | 检测中，`detect_start=1`，LED0 闪烁 |
| `DONE` | 检测完成，可查看结果，LED0 常亮，LED1~6 显示峰值数量 |

### 4.2 按键事件检测

使用消抖后的 `keys_stable` 进行边沿检测（下降沿 = 按下事件）：

```verilog
wire pressed_dw_key0 = keys_d1[0] & (~keys_stable[0]); // 高→低跳变
```

这种写法确保每个按键按下**只触发一次事件**（单时钟周期脉冲），避免长按导致状态机反复跳转。

### 4.3 检测耗时统计

使用 **微秒 (μs) 定时器** 在 RUNNING 状态精确计数：

```verilog
wire us_tick = (us_cnt == (CLK_FREQ/1000000 - 1));

always @(posedge clk) begin
    if (~rstn || (current_state <= STATE_PENDING))
        detect_time_us <= 13'b0;
    else if (us_tick && (current_state == STATE_RUNNING))
        detect_time_us <= (detect_time_us < 13'h1fff)
                        ? detect_time_us + 13'b1 : detect_time_us; // 饱和保护
end
```

`us_tick` 每微秒产生一次，`detect_time_us` 最大可统计约 8191 μs (≈ 8.2 ms)，超出后饱和保护。

### 4.4 数码管显示模式切换

按下 KEY1~KEY6 查看对应峰值时，按以下顺序循环：

```
SEG_MODE_TIME (检测时间) ──KEY1~6──► SEG_MODE_POS (坐标 row/col) ──同一KEY──► SEG_MODE_VAL (数值)
        ▲                                                                              │
        └──────────────────────同一 KEY────────────────────────────────────────────────┘
```

按不同的 KEY 时，无论当前在什么模式，都直接跳到新峰值的坐标模式。

### 4.5 LED 指示灯设计

| LED | 含义 | 行为 |
|-----|------|------|
| LED0 | 检测状态 | 熄灭=PENDING/LOADING，闪烁=RUNNING，常亮=DONE |
| LED1~6 | 峰值指示 | 常亮=存在该名次峰值，闪烁=正在数码管查看该峰值 |
| LED7 | 加载状态 | 闪烁=UART 正在接收数据 |

---

## 5. KeyDebounce — 按键消抖模块

**文件**: `source/KeyDebounce.v`  
**设计者思路**: 对机械按键进行**两级同步 + 20ms 稳定时间滤波**，消除触点抖动产生的伪脉冲。

### 5.1 处理流程

```
原始按键 keys ──► keys_sync0 ──► keys_sync1 ──► 变化检测 ──► 20ms 稳定计时 ──► keys_stable
  (异步)          (第1级同步)    (第2级同步)    (keys_prev)   (debouncing=1)    (输出)
```

### 5.2 核心机制

1. **两级同步器**: `keys_sync0` → `keys_sync1`，将外部异步信号可靠同步到 `clk` 时钟域
2. **变化检测**: `keys_sync1 != keys_prev` 时，记录新候选值并**从零开始**重新计时
3. **20ms 稳定窗口**: 计数器达到 `DELAY_CNT = CLK_FREQ/1000 * 20` 后才确认输出
4. **按键极性**: 低电平有效（0=按下），通过 `{~sw, keys}` 拼接传入，将拨码开关也统一纳入消抖

```verilog
localparam DELAY_MS  = 20;                      // 20 ms 消抖窗口
localparam DELAY_CNT = CLK_FREQ / 1000 * DELAY_MS;  // = 1,000,000 个时钟周期
localparam CNT_WIDTH  = $clog2(DELAY_CNT);      // 自动计算计数器位宽 (20 bit)
```

### 5.3 参数化

`KEY_CNT` 参数决定消抖信号的数量，本项目中为 8 路（1 个拨码开关 + 7 个按键）。

---

## 6. SegWrapper — 七段数码管显示模块

**文件**: `source/SegWrapper.v`  
**设计者思路**: 使用**动态扫描**技术驱动 4 位共阳极七段数码管，根据 `disp_mode` 在不同模式下显示对应的十进制数值。

### 6.1 动态扫描原理

FPGA 开发板的 4 位数码管**共享段选线**（`seg_data`），通过 4 根**位选线**（`seg_sel`）快速轮流选通每一位，利用人眼视觉暂留效应造成四位数同时显示的错觉。

| 信号 | 功能 |
|------|------|
| `seg_sel[3:0]` | 位选：`1000`=个位, `0100`=十位, `0010`=百位, `0001`=千位 |
| `seg_data[7:0]` | 段选：`seg_data[6:0]` 对应七段 a~g，`seg_data[7]` 对应小数点 |

配置参数 `SEG_FLASH_DUR = 49_999`，每位保持 50,000 个周期（1 ms @ 50 MHz），四位数完整扫描周期约 4 ms，对应的刷新频率为 250 Hz，远超肉眼感知的闪烁阈值。

### 6.2 四种显示模式

| 模式 | 数码管显示内容 | 示例 (输入) | 数码管显示 |
|------|---------------|-------------|------------|
| `SEG_MODE_NONE` (0) | 全部显示 0 | — | `0000` |
| `SEG_MODE_TIME` (1) | 检测耗时 (μs) | `detect_time=1234` | `1234` |
| `SEG_MODE_POS` (2) | 峰值坐标 (行, 列) | row=12, col=34 | `12 34` (千位=行十位, 百位=行个位, 十位=列十位, 个位=列个位) |
| `SEG_MODE_VAL` (3) | 峰值数值 | val=128 | `0128` (千位固定为 0) |

### 6.3 十进制拆分

使用纯组合逻辑将二进制数值拆分为 BCD 码：

```verilog
// 以检测时间为例
wire [3:0] time_d0 = detect_time % 10;       // 个位
wire [3:0] time_d1 = (detect_time / 10) % 10; // 十位
wire [3:0] time_d2 = (detect_time / 100) % 10; // 百位
wire [3:0] time_d3 = (detect_time / 1000) % 10; // 千位
```

> **注**: `% 10` 和 `/ 10` 在综合时会被工具优化为乘加运算或查找表实现，不会真的例化除法器。

### 6.4 七段编码

```verilog
function [7:0] seg_encode;
    input [3:0] num;
    case (num)
        4'd0: seg_encode = 8'b1100_0000;  // a,b,c,d,e,f 亮 → 显示 0
        4'd1: seg_encode = 8'b1111_1001;  // b,c 亮 → 显示 1
        ...
    endcase
endfunction
```

共阳极数码管，段选低电平点亮。编码表按标准七段排列 `{dp, g, f, e, d, c, b, a}`。

---

## 7. UartWrapper — UART 协议封装层

**文件**: `source/UartWrapper.v`  
**设计者思路**: 在底层 UART 字节收发模块之上构建**请求/响应协议**，实现 PC→FPGA 的矩阵数据加载。

### 7.1 通信协议

```
FPGA (发送请求)                  PC (响应数据)
─────────────►                   ◄─────────────
1. 发送 行坐标 (1 byte)          PC 解析行坐标
2. 发送 列坐标 (1 byte)          PC 查找坐标对应的像素值
3. 等待                          PC 发送 8-bit 像素值 (1 byte)
4. 接收像素值 ──► 写入 BRAM
5. 地址 +1，回到步骤 1
```

### 7.2 发送状态机

| 状态 | 编码 | 描述 |
|------|------|------|
| `UART_ENCODE_TX_ROW` | 001 | 发送行坐标字节 |
| `UART_ENCODE_TX_COL` | 100 | 发送列坐标字节 |
| `UART_ENCODE_TX_WAIT` | 111 | 等待 PC 返回数据或下一个加载请求 |

### 7.3 协议字节编码

发送的行/列坐标字节中嵌入了**协议类型标识**，便于 PC 端区分行坐标和列坐标：

```verilog
// 12 位地址 (6位行 + 6位列)，BRAM_ADDR_WIDTH/2 = 6
tx_data <= {UART_ENCODE_TX_ROW[2:1], uart_tx_data_row};  // 行坐标: 2'b00 + 6位行坐标
tx_data <= {UART_ENCODE_TX_COL[2:1], uart_tx_data_col};  // 列坐标: 2'b10 + 6位列坐标
```

### 7.4 发送间隔控制

通过 `uart_wait_cnt` 在每次字节发送之间插入额外的等待周期，防止连续发送导致 PC 端 UART 缓冲区溢出。这是一个简单的流量控制机制。

### 7.5 加载启动检测

```verilog
wire bram_wr_new_request = (~bram_wr_start_d1) & bram_wr_start; // 上升沿检测
```

`bram_wr_start` 的上升沿触发一次新的完整矩阵加载流程，地址从 0 开始遍历到 4,095。

---

## 8. uart_rx — UART 单字节接收器

**文件**: `source/uart_rx.v`  
**设计者思路**: 实现标准 UART 8-N-1 帧格式的单字节接收，采用**过采样与多数判决**提升抗干扰能力。

### 8.1 UART 帧格式

```
空闲(高) ──┐ 起始位 ┌── bit0 ──┬── bit1 ──┬── ... ──┬── bit7 ──┬── 停止位 ┐── 空闲(高)
            └─(低)──┘          │          │          │          │  (高)     │
                            sampling point
```

### 8.2 分数波特率补偿

50 MHz / 115200 = 434.0277... 不是一个整数。若每 bit 都按 434 周期计数，**累积误差**可能导致第 10 个 bit 采样位置偏移 +0.277 个周期。本模块通过 **`BAUD_CYCLES_FRAC` + `ADDITION_CYCLES` 查表** 将分数误差均匀分配到各个 bit 周期中：

- `BAUD_CYCLES = 434`（整数部分）
- `BAUD_CYCLES_FRAC = 0.0277... × 10 ≈ 0`（实际计算后四舍五入）
- `ADDITION_CYCLES` 表中某位为 1 时，对应 bit 的计数目标 +1

**精细计算**:
```
BAUD_CYCLES = ((50000000 × 10 × 2 + 115200) / (115200 × 2)) / 10 = 434
BAUD_CYCLES_FRAC = ((50000000 × 10 × 2 + 115200) / (115200 × 2)) % 10
```

通过乘以 20 再除以 2 取整的技巧，避免了浮点运算，精确计算了 `(CLK_FREQ + BAUD_RATE/2) / BAUD_RATE`。

### 8.3 多数采样

```verilog
wire rxbit = countp[32];  // countp >= 0x1_0000_0000 → bit = 1
```

在每个 bit 周期的 `cycles[rxcnt]` 个时钟中，对 `rx_d1` 的每个 `1` 做 `countp += 1`，每个 `0` 做 `countp -= 1`。计数器初始值为 `0x1_0000_0000`，因此：
- 最终 `countp[32] = 1` → 采样到 `1` 的时钟周期更多 → 该 bit 判定为 1
- 最终 `countp[32] = 0` → 采样到 `0` 的时钟周期更多 → 该 bit 判定为 0

### 8.4 起始位检测

```verilog
if ((count1 >= THREE_QUARTER_BAUD_CYCLES) && (rx_d1 == 1'b0))
    state <= S_RX;   // 检测到起始位
```

要求信号线上出现**至少 3/4 bit 周期的高电平空闲后**再检测到低电平，才能被认定为有效起始位。这个设计有效滤除了噪声毛刺引起的误触发。

### 8.5 停止位与校验

| 特性 | 实现 |
|------|------|
| 停止位检测 | 在 `S_STOP_BIT` 状态等待 3/4 bit 周期，确保停止位为高 |
| 奇偶校验 | 参数化支持 NONE / ODD / EVEN，通过 `PARITY` 参数配置 |
| 起始位确认 | 采样第一个 bit 时若结果为 1（非起始位），立即退回 IDLE |

---

## 9. uart_tx — UART 单字节发送器

**文件**: `source/uart_tx.v`  
**设计者思路**: 提供简洁的**触发式单字节发送**接口，调用方只需拉高 `tx_pluse` 即可启动发送。

### 9.1 状态机

```
IDLE ──tx_pluse↑──► SEND_START ──1 bit周期──► SEND_DATA ──8 bit周期──► SEND_STOP ──1 bit周期──► SEND_END ──► IDLE
  ▲                    │                          │                          │                        │
  └────────────────────┴──────────────────────────┴──────────────────────────┴────────────────────────┘
```

### 9.2 接口设计

| 信号 | 方向 | 说明 |
|------|------|------|
| `tx_data[7:0]` | 输入 | 待发送字节，在 `tx_pluse` 上升沿被锁存 |
| `tx_pluse` | 输入 | 发送触发信号，**上升沿有效** |
| `uart_tx` | 输出 | 串行发送线，空闲为高 |
| `tx_busy` | 输出 | 忙标志，高=正在发送，此时不应发起新发送 |

### 9.3 波特率时钟分频

```verilog
parameter BPS_NUM = 16'd434;  // CLK_FREQ/BAUD_RATE = 50M/115200 ≈ 434

always @(posedge clk) begin
    if (~rstn)
        clk_div_cnt <= 0;
    else if (clk_div_cnt == BPS_NUM || (~tx_pluse_reg & tx_pluse))
        clk_div_cnt <= 0;   // 到达目标或新触发时清零
    else
        clk_div_cnt <= clk_div_cnt + 1;
end
```

计数器从 0 计数到 `BPS_NUM` (434)，每个 bit 持续 434 个时钟周期，对应 115200 bps @ 50 MHz。

> `BPS_NUM` 由顶层 `UartWrapper` 通过参数传递，确保收发两端波特率一致。

### 9.4 发送时序

```
tx_pluse  ──┐  ┌──────────────────────────────────────────
             └──┘
clk_div_cnt  ──/──/──/── ... ──/──434──/0──/── ... ──/──434──/0──/── ...
             0  1  2  3          434
uart_tx      ───────────────┐  ┌───┐  ┌───┐      ┌───┐  ┌───────────
               IDLE          └──┘   └──┘          └───┘    STOP
                            START   bit0  ...     bit7
```

---

## 10. Top.fdc — 管脚与时序约束

**文件**: `source/Top.fdc`  
**设计者思路**: 将 Verilog 端口映射到 FPGA 芯片物理管脚，配置电气特性，并定义时钟约束。

### 10.1 时钟约束

```tcl
create_clock -name {clk} [get_ports {clk}] -period {20.000} -waveform {0.000 10.000}
```

定义了 50 MHz (周期 20 ns) 的输入时钟，占空比 50%。这是 FPGA 时序分析的基准 — P&R 工具会基于此时钟确保所有路径满足 setup/hold 时间。

### 10.2 接口分类

| 接口 | 管脚类型 | 电压标准 | 驱动强度 |
|------|----------|----------|----------|
| 系统时钟 `clk` | INPUT | LVCMOS33 (3.3V) | — |
| 复位 `rstn` | INPUT | LVCMOS15 (1.5V) | — |
| 拨码开关 `sw[7:0]` | INPUT | LVCMOS15 (1.5V) | — |
| 按键 `keys[6:0]` | INPUT | LVCMOS15 (1.5V) | — |
| LED `led[7:0]` | OUTPUT | LVCMOS33 (3.3V) | 4 mA, SLOW slew |
| 数码管位选 `seg_sel[3:0]` | OUTPUT | LVCMOS33 (3.3V) | 4 mA, SLOW slew |
| 数码管段选 `seg_data[7:0]` | OUTPUT | LVCMOS33 (3.3V) | 4 mA, SLOW slew |
| UART 发送 `uart_tx` | OUTPUT | LVCMOS33 (3.3V) | 4 mA, SLOW slew |
| UART 接收 `uart_rx` | INPUT | LVCMOS33 (3.3V) | — |

### 10.3 电气设计考量

- **驱动强度 4 mA**: 适中的驱动能力，足以驱动板载 LED 和数码管，同时不会产生过大的 EMI
- **SLOW 压摆率**: 降低输出边沿斜率，减少信号反射和串扰
- **1.5V 输入**: 部分 GPIO bank 使用 1.5V 供电，因此开关和按键配置为 LVCMOS15

---

## 11. IP 核 (BRAM / PLL)

### 11.1 BRAM — 块 RAM

**文件**: `ipcore/BRAM/BRAM.v` (由 Gowin IP Generator 生成)

| 参数 | 值 | 说明 |
|------|-----|------|
| 数据宽度 | 8 bit | 存储单个像素的灰度值 |
| 地址宽度 | 16 bit | 最大可寻址 65536 个 8-bit 单元 |
| 实际使用 | 4096 | 64×64 = 4096，其余空间通过页切换使用 |
| 读端口时钟 | `core_clk` | 配合 Core 的时钟域 |
| 写端口时钟 | `clk` | 配合 UART 的时钟域 |
| 读延迟 | 2 周期 | Core 状态机的 `STATE_WAIT` 专为此设计 |

**双端口独立时钟**使得 BRAM 可以同时支持 UART 写入和 Core 读取（虽然实际使用时不会同时发生），同时也避免了跨时钟域逻辑的额外开销。

### 11.2 PLL — 锁相环

**文件**: `ipcore/pll/pll.v` (由 Gowin IP Generator 生成)

| 参数 | 值 |
|------|-----|
| 输入时钟 | 50 MHz |
| 输出时钟 `core_clk` | 50 MHz |
| 锁定指示 `pll_lock` | 高有效 |

虽然当前 `core_clk` 频率与输入 `clk` 相同，但独立时钟域的设计使得未来可以独立调整 Core 的工作频率（例如超频到 100 MHz 以加速检测），而不影响 Control / UART / 显示逻辑的时序。

---

## 12. 测试验证 (Simulation)

### 12.1 Core 仿真 (`sim/tb_Core.v`)

测试平台模拟了一个完整的 BRAM 内存并验证 Core 的峰值检测功能：

1. **BRAM 模拟**: 使用 Verilog 数组 `bram_mem[0:4095]` 模拟 4096 bytes 的块 RAM
2. **数据加载**: 从 `bram_64x64.dat` 十六进制文件读取测试数据
3. **检测流程**:
   - 拉高 `detect_start`
   - 等待 `detect_finish` 拉高
   - 依次查询 Top-6 峰值的坐标和数值
   - 打印结果并结束仿真
4. **超时保护**: 100 ms 后若未完成则自动终止，防止死锁

### 12.2 BRAM 仿真 (`sim/tb_BRAM.v`)

对生成的 BRAM IP 进行基本的读写功能验证，通过 GTP_GRS 全局复位仿真原语模拟芯片上电行为。

---

## 13. 设计流程 (impl.tcl)

**文件**: `impl.tcl`

```tcl
set_arch -family Logos -device PGL22G -speedgrade -6 -package MBG324
compile -top_module Top
synthesize -ads -selected_syn_tool_opt 2
dev_map
pnr
report_timing
gen_bit_stream
```

**FPGA 实现流程** (从左到右):

```
源文件       综合          器件映射      布局布线      时序分析      生成比特流
Top.v    → synthesize →  dev_map   →    pnr     → report_timing → gen_bit_stream
Core.v      (snr.db)    (dmr.db)     (prr.db)     (rtr.db)        (sbit/smsk)
Control.v      ↓            ↓            ↓
...         编译        约束检查
KeyDebounce.v  (cmr.db) (constraint_check)
              parse_design (screen.pds)
```

| 步骤 | 工具命令 | 输出 | 说明 |
|------|----------|------|------|
| 编译 | `compile` | `cmr.db` | 解析 Verilog 源文件，检查语法和模块连接 |
| 综合 | `synthesize` | `snr.db`, `Top_syn.vm` | RTL → 门级网表，优化组合逻辑和寄存器 |
| 器件映射 | `dev_map` | `dmr.db`, `Top.pcf` | 将通用门映射到目标器件的 LUT/FF/BRAM/PLL |
| 布局布线 | `pnr` | `prr.db`, `Top_pnr.netlist` | 将逻辑元件放置到芯片物理位置，完成互连 |
| 时序分析 | `report_timing` | `rtr.db` | 检查所有时序路径是否满足 setup/hold 约束 |
| 生成比特流 | `gen_bit_stream` | `Top.sbit`, `Top.smsk` | 生成可下载到 FPGA 的配置文件 |

---

## 附录: 关键设计模式总结

| 设计模式 | 应用位置 | 说明 |
|----------|----------|------|
| **两级同步器** | Top (CDC) | 消除跨时钟域亚稳态 |
| **上升沿检测** | Control, UartWrapper | `~sig_d1 & sig` 产生单周期脉冲 |
| **消抖+边沿检测** | KeyDebounce → Control | 消除机械抖动，确保单次事件 |
| **除法转乘法** | Core (幅度阈值) | `a/b > c` → `a > c×b` 避免硬件除法器 |
| **在线插入排序** | Core (Top-6) | 实时维护排序结果，每周期可插入 |
| **动态扫描** | SegWrapper | 分时复用 I/O，减少管脚使用 |
| **分数周期补偿** | uart_rx | 查表法均匀分配波特率分数误差 |
| **多数采样** | uart_rx | 累计加减计数，提升噪声环境下的鲁棒性 |
| **饱和计数** | Control (detect_time), Core (peak_count) | 防止计数器溢出导致异常行为 |

---

*本文档基于 `template_26S` 工程源码分析生成，旨在帮助理解每个模块的设计思路、实现细节和模块间的协作关系。*
