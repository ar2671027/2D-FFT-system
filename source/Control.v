// ============================================================================
// Control: 系统控制与人机交互模块
//
// 本模块负责：
// 1. 对按键和数据加载开关进行消抖及事件检测。
// 2. 维护 INITED/LOADING/PENDING/RUNNING/DONE 五个系统状态。
// 3. 向 Core 提供 detect_start，并统计检测耗时。
// 4. 控制数码管显示时间、峰值坐标或峰值数值。
// 5. 根据系统状态和峰值数量驱动 LED0~LED7。
// ============================================================================
module Control #(
    // clock frequency(Mhz), 50 MHz
    parameter CLK_FREQ = 50_000_000
)
(
    // clock input
    input               clk,
    // system reset, low active
    input               rstn,
    // switch & key pins, raw input
    input               sw,
    input   [6:0]       keys,
    // LED indicators
    output  [7:0]       led,
    // core detection related signals 
    output              detect_start,
    input               detect_finish,
    input   [2:0]       detect_peak_num,
    output  [12:0]      detect_time, // ms
    // 7-segment display mode control
    output  [1:0]       disp_mode, 
    output  [2:0]       disp_peak_idx,
    // BRAM control signals
    output              bram_wr_start
);


//==========================================================================
// 1ms timer - DONT MODIFY THIS CODE
//==========================================================================

reg  [15:0] ms_cnt;        // count 1ms
wire        ms_tick;       // 1ms tick

assign ms_tick = (ms_cnt == (CLK_FREQ/1000 - 1));

always @(posedge clk) begin
    if (~rstn) begin
        ms_cnt <= 16'b0;
    end 
    else if (ms_tick) begin
        ms_cnt <= 16'b0;
    end 
    else begin 
        ms_cnt <= ms_cnt + 16'b1;
    end 
end
////////////////////////////////////////////////////////////////////////////

//==========================================================================
// 1us timer - DONT MODIFY THIS CODE
//==========================================================================
reg  [5:0]  us_cnt;         // count 1us
wire        us_tick;        // 1us tick

assign us_tick = (us_cnt == (CLK_FREQ/1000000 - 1));

always @(posedge clk) begin
    if (~rstn) begin
        us_cnt <= 6'b0;
    end 
    else if (us_tick) begin
        us_cnt <= 6'b0;
    end 
    else begin 
        us_cnt <= us_cnt + 6'b1;
    end 
end
////////////////////////////////////////////////////////////////////////////


//==========================================================================
// Key debounce & events - DONT MODIFY THIS CODE
//==========================================================================

wire [7:0] keys_stable;

reg  [7:0] keys_d1 = 8'hff; // keys_stable with 1 clock delay 
always @(posedge clk) begin
   keys_d1 <= keys_stable;
end

wire pressed_dw_key0      = keys_d1[0] & (~keys_stable[0]);
wire pressed_dw_key1      = keys_d1[1] & (~keys_stable[1]);
wire pressed_dw_key2      = keys_d1[2] & (~keys_stable[2]);
wire pressed_dw_key3      = keys_d1[3] & (~keys_stable[3]);
wire pressed_dw_key4      = keys_d1[4] & (~keys_stable[4]);
wire pressed_dw_key5      = keys_d1[5] & (~keys_stable[5]);
wire pressed_dw_key6      = keys_d1[6] & (~keys_stable[6]);

wire switch_on_loading;
assign switch_on_loading = ~keys_stable[7]; 

KeyDebounce #(
   .CLK_FREQ(CLK_FREQ),
   .KEY_CNT(8)
) u_key (
   .clk(clk), 
   .keys({~sw, keys}),
   .keys_stable(keys_stable)
);
////////////////////////////////////////////////////////////////////////////


//==========================================================================
// System state machine - DONT MODIFY THIS CODE
//==========================================================================

localparam STATE_INITED     = 3'b000;
localparam STATE_LOADING    = 3'b001;
localparam STATE_PENDING    = 3'b010;
localparam STATE_RUNNING    = 3'b011;
localparam STATE_DONE       = 3'b100;

reg [2:0] current_state = STATE_INITED;
reg [2:0] next_state = STATE_INITED;

always @(posedge clk) begin
    if (~rstn) begin
        current_state <= STATE_INITED;
    end 
    else begin 
        current_state <= next_state;
    end 
end

always @(*) begin 
    if (~rstn) next_state = STATE_INITED;
    else begin 
        case (current_state)
            STATE_INITED: begin
                next_state = STATE_PENDING;
            end 
            STATE_LOADING: begin
                next_state = switch_on_loading ? STATE_LOADING : STATE_PENDING;
            end 
            STATE_PENDING: begin
                if (switch_on_loading) next_state = STATE_LOADING;
                else next_state = pressed_dw_key0 ? STATE_RUNNING : STATE_PENDING;
            end 
            STATE_RUNNING: begin
                next_state = detect_finish ? STATE_DONE : STATE_RUNNING;
            end 
            STATE_DONE: begin
                if (pressed_dw_key0) next_state = STATE_PENDING;
                else next_state = STATE_DONE;
            end 
            default: begin
                next_state = STATE_INITED;
            end 
        endcase
    end 
end
////////////////////////////////////////////////////////////////////////////


//==========================================================================
// BRAM control signals - DONT MODIFY THIS CODE
//==========================================================================

assign bram_wr_start = (current_state == STATE_LOADING);

////////////////////////////////////////////////////////////////////////////


//==========================================================================
// Detect control signals - DONT MODIFY THIS CODE
//==========================================================================
assign detect_start = (current_state == STATE_RUNNING);


reg [12:0] detect_time_us;

always @(posedge clk) begin
    if (~rstn || (current_state <= STATE_PENDING)) begin
        detect_time_us <= 13'b0;
    end 
    else if (us_tick && (current_state == STATE_RUNNING)) begin
        detect_time_us <= (detect_time_us < 13'h1fff) 
                        ? detect_time_us + 13'b1 : detect_time_us;
    end 
end 

assign detect_time = detect_time_us;
//////////////////////////////////////////////////////////////////////////////


//==========================================================================
// 7-segment display control
//==========================================================================

// 未完成检测或非 DONE 状态时，数码管显示全零。
localparam SEG_MODE_NONE      = 2'b00;
// DONE 状态默认显示检测耗时，单位为微秒。
localparam SEG_MODE_TIME      = 2'b01;
// 显示当前选中峰值的两位行坐标和两位列坐标。
localparam SEG_MODE_POS       = 2'b10;
// 显示当前选中峰值的 8 位无符号数值。
localparam SEG_MODE_VAL       = 2'b11;

reg [1:0] disp_mode_r;      // 当前数码管显示模式寄存器
reg [2:0] disp_peak_idx_r;  // 当前选中的峰值数组下标，0 对应 Top-1
// 将内部寄存器直接连接到输出端口。
assign disp_mode = disp_mode_r;
assign disp_peak_idx = disp_peak_idx_r;

// KEY1~KEY6 任意一个产生按下事件时，该信号为高一个时钟周期。
wire pressed_peak_key = pressed_dw_key1 || pressed_dw_key2 ||
                        pressed_dw_key3 || pressed_dw_key4 ||
                        pressed_dw_key5 || pressed_dw_key6;
reg [2:0] pressed_peak_idx; // 当前按下的峰值键所对应的数组下标

// 把用户按键编号 1~6 转换为数组下标 0~5。
always @(*) begin
    // KEY1 查询 Top-1，即数组元素 0。
    if (pressed_dw_key1) pressed_peak_idx = 3'd0;
    // KEY2 查询 Top-2，即数组元素 1。
    else if (pressed_dw_key2) pressed_peak_idx = 3'd1;
    // KEY3 查询 Top-3，即数组元素 2。
    else if (pressed_dw_key3) pressed_peak_idx = 3'd2;
    // KEY4 查询 Top-4，即数组元素 3。
    else if (pressed_dw_key4) pressed_peak_idx = 3'd3;
    // KEY5 查询 Top-5，即数组元素 4。
    else if (pressed_dw_key5) pressed_peak_idx = 3'd4;
    // 前面均未命中时，本组合块只可能由 KEY6 触发，因此对应元素 5。
    else pressed_peak_idx = 3'd5;
end

// 数码管交互状态控制。
always @(posedge clk) begin
    // 复位后不选择任何峰值，并显示全零。
    if (~rstn) begin
        disp_mode_r <= SEG_MODE_NONE;
        disp_peak_idx_r <= 3'b111;
    end 
    // 只有检测完成状态允许查看时间和结果，其余状态统一显示全零。
    else if (current_state != STATE_DONE) begin
        disp_mode_r <= SEG_MODE_NONE;
        disp_peak_idx_r <= 3'b111;
    end
    // 刚进入 DONE 时，从 NONE 自动切换到检测耗时。
    else if (disp_mode_r == SEG_MODE_NONE) begin
        disp_mode_r <= SEG_MODE_TIME;
        disp_peak_idx_r <= 3'b111;
    end
    // DONE 状态下，KEY1~KEY6 用于选择峰值并循环切换显示内容。
    else if (pressed_peak_key) begin
        // 当前在时间模式，或用户换了另一个峰值键时，首先显示新峰值坐标。
        if ((disp_mode_r == SEG_MODE_TIME) ||
            (pressed_peak_idx != disp_peak_idx_r)) begin
            disp_mode_r <= SEG_MODE_POS;
            disp_peak_idx_r <= pressed_peak_idx;
        end
        // 对同一峰值再次按键：坐标模式切换到数值模式。
        else if (disp_mode_r == SEG_MODE_POS) begin
            disp_mode_r <= SEG_MODE_VAL;
        end
        // 对同一峰值第三次按键：数值模式返回检测时间模式。
        else begin
            disp_mode_r <= SEG_MODE_TIME;
            disp_peak_idx_r <= 3'b111;
        end
    end
end 
//////////////////////////////////////////////////////////////////////////////

//==========================================================================
// LED indicators output 
//==========================================================================

////////////////////////////// DONT MODIFY THIS CODE ////////////////////////
reg [8:0] blink_ms = 9'd0; // count 500ms

always @(posedge clk) begin
    if (~rstn) begin
        blink_ms <= 9'b0;
    end 
    else if (ms_tick) begin
        blink_ms <= (blink_ms < 9'd500) 
                        ? blink_ms + 9'b1 : 9'b0;
    end
end

reg led7 = 1'b0; 
always @(posedge clk) begin
    if (~rstn) begin
        led7 <= 1'b0;
    end 
    else if (current_state == STATE_LOADING) begin
        led7 <= ((blink_ms == 9'd500) && ms_tick) ? ~led7 : led7;
    end 
    else begin
        led7 <= 1'b1;
    end
end
//////////////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////////////
reg led0 = 1'b0; 
// LED0 表示检测流程状态：等待时熄灭、检测中闪烁、完成后常亮。
always @(posedge clk) begin
    // 复位期间 LED0 熄灭。
    if (~rstn) begin
        led0 <= 1'b0;
    end
    // RUNNING 状态每约 500 ms 翻转一次，形成肉眼可见闪烁。
    else if (current_state == STATE_RUNNING) begin
        if ((blink_ms == 9'd500) && ms_tick) begin
            led0 <= ~led0;
        end
    end
    // DONE 状态表示结果就绪，因此 LED0 常亮。
    else if (current_state == STATE_DONE) begin
        led0 <= 1'b1;
    end
    // INITED、PENDING 和 LOADING 状态均保持熄灭。
    else begin
        led0 <= 1'b0;
    end
end
//////////////////////////////////////////////////////////////////////////////


//////////////////////////////////////////////////////////////////////////////
reg [5:0] peak_led = 6'b0; // LED1~LED6 的内部输出向量
reg peak_blink = 1'b0;     // 当前被查看峰值对应 LED 的闪烁相位
reg [5:0] peak_valid_mask; // 根据 detect_peak_num 生成的有效峰值掩码

// 将峰值数量转换为低位连续为 1 的 LED 掩码。
always @(*) begin
    case (detect_peak_num)
        // 没有检测到峰值，LED1~LED6 全灭。
        3'd0: peak_valid_mask = 6'b000000;
        // 检测到 1 个峰值，只点亮 LED1。
        3'd1: peak_valid_mask = 6'b000001;
        // 检测到 2 个峰值，点亮 LED1~LED2。
        3'd2: peak_valid_mask = 6'b000011;
        // 后续情况以同样方式连续点亮有效峰值 LED。
        3'd3: peak_valid_mask = 6'b000111;
        3'd4: peak_valid_mask = 6'b001111;
        3'd5: peak_valid_mask = 6'b011111;
        // detect_peak_num 合法最大值为 6；default 同时覆盖 6 和异常更大值。
        default: peak_valid_mask = 6'b111111;
    endcase
end

// 只有在 DONE 状态查看峰值坐标或数值时才运行闪烁相位。
always @(posedge clk) begin
    // 非查询状态将闪烁相位清零，避免下一次查询从不确定相位开始。
    if (~rstn || (current_state != STATE_DONE) ||
        ((disp_mode_r != SEG_MODE_POS) && (disp_mode_r != SEG_MODE_VAL))) begin
        peak_blink <= 1'b0;
    end
    // 每约 500 ms 翻转一次，对应约 1 秒完整闪烁周期。
    else if ((blink_ms == 9'd500) && ms_tick) begin
        peak_blink <= ~peak_blink;
    end
end

// 组合生成 LED1~LED6 的最终显示内容。
always @(*) begin
    // 检测尚未完成时，峰值 LED 全部熄灭。
    if (current_state != STATE_DONE) begin
        peak_led = 6'b0;
    end
    else begin
        // DONE 状态先根据峰值数量点亮全部有效峰值 LED。
        peak_led = peak_valid_mask;
        // 查看某个峰值时，用闪烁相位覆盖对应 LED，突出当前选择。
        if (((disp_mode_r == SEG_MODE_POS) || (disp_mode_r == SEG_MODE_VAL)) &&
            (disp_peak_idx_r < 6)) begin
            peak_led[disp_peak_idx_r] = peak_blink;
        end
    end
end
//////////////////////////////////////////////////////////////////////////////


////////////////////////////// DONT MODIFY THIS CODE ////////////////////////
// assign LED output
assign led = {led7, peak_led, led0};
//////////////////////////////////////////////////////////////////////////////

endmodule
