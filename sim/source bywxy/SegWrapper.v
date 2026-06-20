`define SEG_SEL_NULL  4'b0000
`define SEG_SEL_0     4'b0001
`define SEG_SEL_1     4'b0010
`define SEG_SEL_2     4'b0100
`define SEG_SEL_3     4'b1000

module SegWrapper #(
   parameter CLK_FREQ = 50_000_000,
   parameter SEG_FLASH_DUR = 49_999,
   parameter ROW_ADDR_WIDTH = 5,
   parameter COL_ADDR_WIDTH = 5
) (
   input                            clk,
   input                            rstn,
   input      [1:0]                 disp_mode, 
   input      [12:0]                detect_time,
   input      [2:0]                 disp_peak_idx,
   input      [ROW_ADDR_WIDTH-1:0]  disp_peak_row,
   input      [COL_ADDR_WIDTH-1:0]  disp_peak_col,
   input      [7:0]                 disp_peak_val,
   output     [3:0]                 seg_sel,
   output     [7:0]                 seg_data
);
reg[15:0]scan_cnt;
reg[1:0]scan_idx;
reg[3:0]seg_sel_i;
reg[7:0]seg_data_i;
reg[3:0]current_digit;
reg[3:0]digit3;
reg[3:0]digit2;
reg[3:0]digit1;
reg[3:0]digit0;

assign seg_sel=seg_sel_i;
assign seg_data=seg_data_i;

always @(*)begin
    case (disp_mode)
        2'b00:begin
          digit3=4'd0;
          digit2=4'd0;
          digit1=4'd0;
          digit0=4'd0;
        end
        2'b01:begin
           digit3=(detect_time/13'd1000)%13'd10;
           digit2=(detect_time/13'd100)%13'd10;
           digit1=(detect_time/13'd10)%13'd10;
           digit0=detect_time%13'd10;
        end
        2'b10:begin
           digit3=disp_peak_row/10;
           digit2=disp_peak_row%10;
           digit1=disp_peak_col/10;
           digit0=disp_peak_col%10;
        end
        2'b11:begin
           digit3=4'd0;
           digit2=(disp_peak_val/8'd100)%8'd10;
           digit1=(disp_peak_val/8'd10)%8'd10;
           digit0=disp_peak_val%8'd10;
        end
        default:begin
           digit3=4'd0;
           digit2=4'd0;
           digit1=4'd0;
           digit0=4'd0;
        end
    endcase
end

always @(posedge clk)begin
    if (~rstn)begin
       scan_cnt<=16'd0;
        scan_idx<=2'd0;
    end 
    else if (scan_cnt<=SEG_FLASH_DUR)begin
        scan_cnt<=scan_cnt+16'd1;
    end 
    else begin
        // FIX BUG 6: 复位scan_cnt使动态扫描正常工作(原scan_cnt<=scan_cnt导致永不复位)
        scan_cnt<=16'd0;
        scan_idx<=scan_idx+2'd1;
    end
end

always @(*)begin
    case (scan_idx)
        2'b00:begin current_digit=digit0; seg_sel_i=`SEG_SEL_0; end
        2'b01:begin current_digit=digit1; seg_sel_i=`SEG_SEL_1; end
        2'b10:begin current_digit=digit2; seg_sel_i=`SEG_SEL_2; end
        2'b11:begin current_digit=digit3; seg_sel_i=`SEG_SEL_3; end
    endcase
end

always @(*)begin
    case (current_digit)
        4'd0:seg_data_i=8'b11000000;
        4'd1:seg_data_i=8'b11111001;
        4'd2:seg_data_i=8'b10100100;
        4'd3:seg_data_i=8'b10110000;
        4'd4:seg_data_i=8'b10011001;
        4'd5:seg_data_i=8'b10010010;
        4'd6:seg_data_i=8'b10000010;
        4'd7:seg_data_i=8'b11111000;
        4'd8:seg_data_i=8'b10000000;
        4'd9:seg_data_i=8'b10010000;
        default:seg_data_i=8'b11111111;
    endcase
end
// TODO - implement 7-segments tube display logic here
//      -  following code NEED TO REMOVE IN YOUR CODE
endmodule