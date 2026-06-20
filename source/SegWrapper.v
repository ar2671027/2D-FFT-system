// ============================================================================
// SegWrapper: 四位七段数码管动态扫描与十进制显示
//
// seg_sel 为位选信号，决定当前驱动哪一位数码管。
// seg_data 为段选信号，决定当前位显示 0~9 中的哪一个数字。
// 板上物理位选方向与逻辑个位到千位相反，因此 SEG_SEL_0 对应 4'b1000。
// ============================================================================
`define SEG_SEL_NULL  4'b0000
`define SEG_SEL_0     4'b1000 // 最右侧个位数码管
`define SEG_SEL_1     4'b0100 // 右侧第二位，即十位数码管
`define SEG_SEL_2     4'b0010 // 左侧第二位，即百位数码管
`define SEG_SEL_3     4'b0001 // 最左侧千位数码管

module SegWrapper #(
   parameter CLK_FREQ = 50_000_000, // 输入时钟频率
   parameter SEG_FLASH_DUR = 49_999,// 每一位保持点亮的时钟周期数
   parameter ROW_ADDR_WIDTH = 5,    // 行坐标输入位宽
   parameter COL_ADDR_WIDTH = 5     // 列坐标输入位宽
) (
   input                            clk,           // 数码管扫描时钟
   input                            rstn,          // 低电平有效异步复位
   input      [1:0]                 disp_mode,     // 0:全零，1:时间，2:坐标，3:数值
   input      [12:0]                detect_time,   // 检测耗时，单位为微秒
   input      [2:0]                 disp_peak_idx, // 当前峰值索引；接口保留但本模块不直接使用
   input      [ROW_ADDR_WIDTH-1:0]  disp_peak_row, // 当前峰值行坐标
   input      [COL_ADDR_WIDTH-1:0]  disp_peak_col, // 当前峰值列坐标
   input      [7:0]                 disp_peak_val, // 当前峰值数值
   output reg [3:0]                 seg_sel,       // 四位数码管位选
   output reg [7:0]                 seg_data       // 七段段选加小数点
);

// 把一个 0~9 的十进制数字编码为低电平有效的七段码。
function [7:0] seg_encode;
        input [3:0] num; // 待编码的单个十进制数字
        begin
            case (num)
                // seg_data[6:0] 对应七段 a~g，最高位通常为小数点。
                4'd0: seg_encode = 8'b1100_0000;
                4'd1: seg_encode = 8'b1111_1001;
                4'd2: seg_encode = 8'b1010_0100;
                4'd3: seg_encode = 8'b1011_0000;
                4'd4: seg_encode = 8'b1001_1001;
                4'd5: seg_encode = 8'b1001_0010;
                4'd6: seg_encode = 8'b1000_0010;
                4'd7: seg_encode = 8'b1111_1000;
                4'd8: seg_encode = 8'b1000_0000;
                4'd9: seg_encode = 8'b1001_0000;
                default: seg_encode = 8'b1111_1111; // 非十进制输入时关闭全部段
            endcase
        end
    endfunction

    reg [15:0] scan_cnt;   // 当前数码管位的保持时间计数器
    reg [1:0]  scan_idx;   // 当前扫描位编号，循环范围 0~3
    reg [3:0]  display_num;// 当前扫描位需要显示的单个数字

    // 将检测耗时拆分为个位、十位、百位和千位。
    wire [3:0] time_d0 = detect_time % 10;
    wire [3:0] time_d1 = (detect_time / 10) % 10;
    wire [3:0] time_d2 = (detect_time / 100) % 10;
    wire [3:0] time_d3 = (detect_time / 1000) % 10;

    // 行列坐标范围为 0~63，因此各拆分为两位十进制数。
    wire [3:0] row_d0 = disp_peak_row % 10;
    wire [3:0] row_d1 = (disp_peak_row / 10) % 10;
    wire [3:0] col_d0 = disp_peak_col % 10;
    wire [3:0] col_d1 = (disp_peak_col / 10) % 10;

    // 峰值范围为 0~255，因此拆分为个位、十位和百位。
    wire [3:0] val_d0 = disp_peak_val % 10;
    wire [3:0] val_d1 = (disp_peak_val / 10) % 10;
    wire [3:0] val_d2 = disp_peak_val / 100;

    // 动态扫描计数器；异步复位便于复位时立即回到第 0 位。
    always @(posedge clk or negedge rstn) begin
        if (!rstn) begin
            // 复位后清零计数器，并从逻辑个位开始扫描。
            scan_cnt <= 0;
            scan_idx <= 0;
        end else begin
            // 当前位保持足够时间后切换到下一位。
            if (scan_cnt >= SEG_FLASH_DUR) begin
                scan_cnt <= 0;
                // 2 位加法会自然从 3 回绕到 0。
                scan_idx <= scan_idx + 1;
            end else begin
                // 尚未达到切换时刻，继续保持当前位。
                scan_cnt <= scan_cnt + 1;
            end
        end
    end

    // 根据显示模式和当前扫描位，组合选择位选与数字。
    always @(*) begin
        case (disp_mode)
            // 模式 0：四位全部显示数字 0。
            2'd0: begin
                case (scan_idx)
                    2'd0: begin seg_sel = `SEG_SEL_0; display_num = 0; end
                    2'd1: begin seg_sel = `SEG_SEL_1; display_num = 0; end
                    2'd2: begin seg_sel = `SEG_SEL_2; display_num = 0; end
                    2'd3: begin seg_sel = `SEG_SEL_3; display_num = 0; end
                endcase
            end
            // 模式 1：从左到右显示检测时间的千、百、十、个位。
            2'd1: begin
                case (scan_idx)
                    2'd0: begin seg_sel = `SEG_SEL_0; display_num = time_d0; end
                    2'd1: begin seg_sel = `SEG_SEL_1; display_num = time_d1; end
                    2'd2: begin seg_sel = `SEG_SEL_2; display_num = time_d2; end
                    2'd3: begin seg_sel = `SEG_SEL_3; display_num = time_d3; end
                endcase
            end
            // 模式 2：左两位显示 row，右两位显示 col。
            2'd2: begin
                case (scan_idx)
                    2'd0: begin seg_sel = `SEG_SEL_0; display_num = col_d0; end
                    2'd1: begin seg_sel = `SEG_SEL_1; display_num = col_d1; end
                    2'd2: begin seg_sel = `SEG_SEL_2; display_num = row_d0; end
                    2'd3: begin seg_sel = `SEG_SEL_3; display_num = row_d1; end
                endcase
            end
            // 模式 3：按四位格式显示峰值数值，例如 128 显示为 0128。
            2'd3: begin
                case (scan_idx)
                    2'd0: begin seg_sel = `SEG_SEL_0; display_num = val_d0; end
                    2'd1: begin seg_sel = `SEG_SEL_1; display_num = val_d1; end
                    2'd2: begin seg_sel = `SEG_SEL_2; display_num = val_d2; end
                    2'd3: begin seg_sel = `SEG_SEL_3; display_num = 0; end
                endcase
            end
            default: begin
                // 非法模式关闭全部位选，防止显示随机内容。
                seg_sel = `SEG_SEL_NULL;
                display_num = 0;
            end
        endcase
        // 将当前选中的十进制数字转换为实际段选电平。
        seg_data = seg_encode(display_num);
    end

endmodule
