// ============================================================================
// Top: 峰值检测系统顶层
//
// 该模块不直接执行峰值算法，而是负责连接：
// - PLL：产生 Core 使用的 core_clk；
// - Control：处理状态机、按键、LED 和显示模式；
// - BRAM：保存 64x64 的 8 位矩阵数据；
// - UartWrapper：从 PC 获取数据并写入 BRAM；
// - Core：读取 BRAM 并检测 Top-6 峰值；
// - SegWrapper：驱动四位七段数码管。
//
// Control 工作在 clk 时钟域，Core 工作在 core_clk 时钟域，因此顶层还负责
// detect_start、detect_finish、峰值数量、查询索引和查询结果的跨时钟域同步。
// ============================================================================
module Top #(
    parameter CLK_FREQ = 32'd50_000_000, // Control、UART 和显示逻辑的时钟频率
    parameter DATA_COLS = 64,             // 矩阵列数
    parameter DATA_ROWS = 64,             // 矩阵行数
    parameter COLS_ADDR_WIDTH = 6,        // 列坐标位宽
    parameter ROWS_ADDR_WIDTH = 6         // 行坐标位宽
) (
    input             clk,      // 开发板输入时钟
    input             rstn,     // 全局低电平有效复位
    input      [7:0]  sw,       // 八位拨码开关
    input      [6:0]  keys,     // KEY0~KEY6，KEY7 直接连接 rstn
    // UART interface
    input             uart_rx,
    output            uart_tx,
    // LED indicators
    output     [7:0]  led,
    // 7-segment display tubes
    output     [3:0]  seg_sel,
    output     [7:0]  seg_data
);


//==========================================================================
// PLL, generate core clock signals: 
//          - core_clk, 50MHz, which is used for core logic, can be changed
//==========================================================================

wire pll_lock; // PLL 输出时钟已经稳定的指示
wire core_clk; // Core 和 BRAM 读端口使用的时钟

pll u_pll (
  .pll_rst(~rstn),        // input
  .clkin1(clk),           // input
  .pll_lock(pll_lock),    // output
  .clkout0(core_clk)      // output
);

// 只有外部复位释放且 PLL 锁定后，内部模块才退出复位。
wire sys_rstn;
assign sys_rstn = pll_lock & rstn;


//==========================================================================
// Control signals
//==========================================================================

wire detect_start;           // Control 发出的检测运行电平
wire detect_finish;          // 同步到 clk 域后的检测完成信号
wire [2:0] detect_peak_num;  // 同步到 clk 域后的有效峰值数量
wire [12:0] detect_time;     // Control 统计的检测耗时，单位为微秒

wire [1:0] disp_mode;                         // 数码管显示模式
wire [2:0] disp_peak_idx;                     // Control 选择的峰值下标
wire [ROWS_ADDR_WIDTH-1:0] disp_peak_row;     // 同步后的峰值行坐标
wire [COLS_ADDR_WIDTH-1:0] disp_peak_col;     // 同步后的峰值列坐标
wire [7:0] disp_peak_val;                     // 同步后的峰值数值

wire bram_wr_start; // 高电平允许 UART 向 BRAM 加载数据


Control #(
    .CLK_FREQ(CLK_FREQ)
) u_control (
    // clock input
    .clk    (clk),
    // system reset, low active
    .rstn   (sys_rstn),
    // switch & key pins, raw input
    .sw     (sw[7]),
    .keys   (keys),
    // LED indicators outputs
    .led    (led),
    // core detection related signals 
    .detect_start   (detect_start),
    .detect_finish  (detect_finish),
    .detect_peak_num(detect_peak_num),
    .detect_time    (detect_time), // us
    // 7-segment display mode control
    .disp_mode      (disp_mode), 
    .disp_peak_idx  (disp_peak_idx),
    // BRAM control signals
    .bram_wr_start  (bram_wr_start)
);


//==========================================================================
// BRAM - stored image data
//          which write from UART, and read by core logic 
//==========================================================================

wire bram_wr_en;          // BRAM 写使能
wire [7:0] bram_wr_data;  // UART 接收并写入 BRAM 的单字节数据
wire [15:0] bram_wr_addr; // BRAM 完整写地址
wire [7:0] bram_rd_data;  // BRAM 读端口返回给 Core 的数据
wire [15:0] bram_rd_addr; // BRAM 完整读地址

BRAM u_bram (
  .wr_data(bram_wr_data),    // input [7:0]
  .wr_addr(bram_wr_addr),    // input [15:0]
  .wr_en(bram_wr_en),        // input
  .wr_clk(clk),          // input
  .wr_rst(~rstn),        // input
  .rd_addr(bram_rd_addr),    // input [15:0]
  .rd_data(bram_rd_data),    // output [7:0]
  .rd_clk(core_clk),         // input
  .rd_rst(~rstn)         // input
);


//==========================================================================
// 7-segment display wrapper
//==========================================================================

SegWrapper #(
  .CLK_FREQ (CLK_FREQ),
  .ROW_ADDR_WIDTH(ROWS_ADDR_WIDTH),
  .COL_ADDR_WIDTH(COLS_ADDR_WIDTH)
) u_seg (
    .clk            (clk),
    .rstn           (sys_rstn),
    .disp_mode      (disp_mode), 
    .detect_time    (detect_time),
    .disp_peak_idx  (disp_peak_idx),
    .disp_peak_row  (disp_peak_row),
    .disp_peak_col  (disp_peak_col),
    .disp_peak_val  (disp_peak_val),
    .seg_sel        (seg_sel),
    .seg_data       (seg_data)
);


//==========================================================================
// Uart wrapper
//          which read image data by UART from PC host,
//          and write to BRAM
//==========================================================================

// UART 包装层只负责矩阵内部的 12 位行列地址。
wire [ROWS_ADDR_WIDTH+COLS_ADDR_WIDTH-1:0] bram_wr_addr_from_uart;

UartWrapper #(
   .CLK_FREQ (CLK_FREQ),
   .BRAM_ADDR_WIDTH(ROWS_ADDR_WIDTH+COLS_ADDR_WIDTH)
) u_uart_wrapper (
   .clk            (clk),
   .rstn           (sys_rstn),
   .uart_rx        (uart_rx),
   .uart_tx        (uart_tx),
   .bram_wr_start  (bram_wr_start),
   // w/ BRAM: data path and control signals
   .bram_wr_en     (bram_wr_en),
   .bram_wr_addr   (bram_wr_addr_from_uart),
   .bram_wr_data   (bram_wr_data)
);

// 将拨码开关作为 BRAM 高地址，把 UART 的行列地址放在低位。
// bram_wr_addr 只有 16 位，因此拼接结果赋值时自动保留最低 16 位。
assign bram_wr_addr = {sw, bram_wr_addr_from_uart};


//==========================================================================
// Core logic
//          - image data read from BRAM
//          - do peak detection
//          - output detection result
//          - NOTE: cross-clock domain signals synchronization
//==========================================================================

// detect_start 从 clk 域进入 core_clk 域，使用两级寄存器同步。
reg [1:0] detect_start_d;
always @(posedge core_clk) begin
    if (~sys_rstn) begin
        detect_start_d <= 2'b0;
    end 
    else begin
        detect_start_d <= {detect_start_d[0], detect_start};
    end 
end

wire detect_finish_w;       // Core 在 core_clk 域产生的原始完成信号
reg [1:0] detect_finish_d;  // 完成信号同步寄存器
// Control 只使用同步后的第二级信号。
assign detect_finish = detect_finish_d[1];
always @(posedge clk) begin
    if (~sys_rstn) begin
        detect_finish_d <= 2'b0;
    end 
    else begin
        detect_finish_d <= {detect_finish_d[0], detect_finish_w};
    end 
end

// 峰值数量在检测完成后保持稳定，通过两级寄存器传回 clk 域。
reg [2:0] detect_peak_num_d0;
reg [2:0] detect_peak_num_d1;
wire [2:0] detect_peak_num_w; // Core 时钟域内的峰值数量
assign detect_peak_num = detect_peak_num_d1;
always @(posedge clk) begin
    if (~sys_rstn) begin
        detect_peak_num_d0 <= 3'b0;
        detect_peak_num_d1 <= 3'b0;
    end 
    else begin
        detect_peak_num_d0 <= detect_peak_num_w;
        detect_peak_num_d1 <= detect_peak_num_d0;
    end
end

// 查询索引从 Control 的 clk 域同步到 Core 的 core_clk 域。
reg [2:0] disp_peak_idx_d0;
reg [2:0] disp_peak_idx_d1;
always @(posedge core_clk) begin
    if (~sys_rstn) begin
        disp_peak_idx_d0 <= 3'b0;
        disp_peak_idx_d1 <= 3'b0;
    end 
    else begin
        disp_peak_idx_d0 <= disp_peak_idx;
        disp_peak_idx_d1 <= disp_peak_idx_d0;
    end
end

// 以下 w 信号是 Core 时钟域内的原始查询结果。
wire [ROWS_ADDR_WIDTH-1:0] disp_peak_row_w;
wire [COLS_ADDR_WIDTH-1:0] disp_peak_col_w;
wire [7:0] disp_peak_val_w;
// d0/d1 构成两级结果同步寄存器。
reg [ROWS_ADDR_WIDTH-1:0] disp_peak_row_d0;
reg [COLS_ADDR_WIDTH-1:0] disp_peak_col_d0;
reg [7:0] disp_peak_val_d0;
reg [ROWS_ADDR_WIDTH-1:0] disp_peak_row_d1;
reg [COLS_ADDR_WIDTH-1:0] disp_peak_col_d1;
reg [7:0] disp_peak_val_d1;
// 数码管使用第二级同步后的稳定结果。
assign disp_peak_row = disp_peak_row_d1;
assign disp_peak_col = disp_peak_col_d1;
assign disp_peak_val = disp_peak_val_d1;
always @(posedge clk) begin
    if (~sys_rstn) begin
        disp_peak_row_d0 <= {ROWS_ADDR_WIDTH{1'b0}};
        disp_peak_col_d0 <= {COLS_ADDR_WIDTH{1'b0}};
        disp_peak_val_d0 <= 8'b0;
        disp_peak_row_d1 <= {ROWS_ADDR_WIDTH{1'b0}};
        disp_peak_col_d1 <= {COLS_ADDR_WIDTH{1'b0}};
        disp_peak_val_d1 <= 8'b0;
    end 
    else begin
        disp_peak_row_d0 <= disp_peak_row_w;
        disp_peak_col_d0 <= disp_peak_col_w;
        disp_peak_val_d0 <= disp_peak_val_w;
        disp_peak_row_d1 <= disp_peak_row_d0;
        disp_peak_col_d1 <= disp_peak_col_d0;
        disp_peak_val_d1 <= disp_peak_val_d0;
    end
end

// Core 输出的 12 位矩阵内部读取地址。
wire [ROWS_ADDR_WIDTH+COLS_ADDR_WIDTH-1:0] bram_rd_addr_from_core;

Core #(
    .COLS(DATA_COLS),
    .ROWS(DATA_ROWS),
    .COLS_ADDR_WIDTH(COLS_ADDR_WIDTH),
    .ROWS_ADDR_WIDTH(ROWS_ADDR_WIDTH)
) u_core (
   .clk               (core_clk),
   .rstn              (sys_rstn),
   // BRAM read interface
   .bram_rd_addr      (bram_rd_addr_from_core),
   .bram_rd_data      (bram_rd_data),
   // detection control signals
   .detect_start      (detect_start_d[1]),
   .detect_finish     (detect_finish_w),
   // detection result related signals
   .detect_peak_num   (detect_peak_num_w),
   .disp_peak_idx     (disp_peak_idx_d1),
   .disp_peak_row     (disp_peak_row_w),
   .disp_peak_col     (disp_peak_col_w),  
   .disp_peak_val     (disp_peak_val_w)
);

// 与写地址相同，拨码开关构成 BRAM 高地址，Core 地址位于低 12 位。
assign bram_rd_addr = {sw, bram_rd_addr_from_core};

endmodule
