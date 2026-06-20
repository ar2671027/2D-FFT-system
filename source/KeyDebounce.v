// ============================================================================
// KeyDebounce: 多路机械按键同步与消抖
//
// 外部机械按键相对于 clk 是异步信号，并且按下/释放时会发生触点抖动。
// 本模块先使用两级寄存器同步，再要求输入连续稳定 20 ms 才更新输出。
// 按键为低电平有效：keys_stable 中 0 表示按下，1 表示释放。
// ============================================================================
module KeyDebounce #(
                              // clock frequency(Mhz), 50 MHz
   parameter CLK_FREQ = 50_000_000, // 输入时钟频率
   parameter KEY_CNT = 8            // 同时进行消抖的输入信号数量
)
(
   input                clk,               // 系统时钟
   input  [KEY_CNT-1:0] keys,              // 未同步、未消抖的原始按键输入
   output [KEY_CNT-1:0] keys_stable        // 消抖后的稳定状态，0 表示按下
);

    localparam DELAY_MS = 20; // 输入必须连续稳定 20 ms 才被接受
    // 将毫秒时间转换为需要计数的时钟周期数量。
    localparam DELAY_CNT = CLK_FREQ / 1000 * DELAY_MS;
    // 根据最大计数值自动计算计数器位宽。
    localparam CNT_WIDTH = $clog2(DELAY_CNT);

    // 第一级同步寄存器，初值全 1 表示按键均未按下。
    reg [KEY_CNT-1:0] keys_sync0 = {KEY_CNT{1'b1}};
    // 第二级同步寄存器，用于降低亚稳态传播到后级逻辑的概率。
    reg [KEY_CNT-1:0] keys_sync1 = {KEY_CNT{1'b1}};
    // 记录最近一次观察到的候选输入状态。
    reg [KEY_CNT-1:0] keys_prev = {KEY_CNT{1'b1}};
    // 已通过稳定时间检查、可以供 Control 使用的按键状态。
    reg [KEY_CNT-1:0] keys_stable_reg = {KEY_CNT{1'b1}};
    // 输入稳定时间计数器。
    reg [CNT_WIDTH-1:0] cnt = {CNT_WIDTH{1'b0}};
    // 1 表示当前正在等待候选输入达到 20 ms 稳定时间。
    reg debouncing = 1'b0;

    // 两级同步器：把外部异步输入同步到 clk 时钟域。
    always @(posedge clk) begin
        keys_sync0 <= keys;
        keys_sync1 <= keys_sync0;
    end

    // 消抖计数与稳定输出更新逻辑。
    always @(posedge clk) begin
        // 输入再次发生变化时，重新记录候选值并从零开始计时。
        if (keys_sync1 != keys_prev) begin
            keys_prev <= keys_sync1;
            cnt <= 0;
            debouncing <= 1;
        end else if (debouncing) begin
            // 候选输入保持不变，但尚未稳定满 20 ms，继续计数。
            if (cnt < DELAY_CNT - 1) begin
                cnt <= cnt + 1;
            end else begin
                // 已连续稳定满 20 ms，结束消抖并正式更新输出。
                debouncing <= 0;
                keys_stable_reg <= keys_sync1;
            end
        end
    end

    // 输出当前已经确认稳定的按键状态。
    assign keys_stable = keys_stable_reg;

endmodule
