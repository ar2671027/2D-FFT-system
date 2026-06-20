module KeyDebounce #(
                              // clock frequency(Mhz), 50 MHz
   parameter CLK_FREQ = 50_000_000,
   // Fix Bug 8: 修复乱码字符和缺少的逗号分隔符
   parameter KEY_CNT = 8,
   parameter delay_cnt = CLK_FREQ/50
)
(
   input                clk,               // clock input
   input  [KEY_CNT-1:0] keys,              // input key pins, raw input
   output reg[KEY_CNT-1:0] keys_stable        // output stable key status, 0 - press down
);

reg[KEY_CNT-1:0] key_previous;
wire [KEY_CNT-1:0]key_change=keys^key_previous;
reg[25:0]time_cnt=26'b0;

always @(posedge clk)begin
  key_previous<=keys;
  if (key_change!=0)begin
    time_cnt<=0;
  end
  else if(time_cnt<=delay_cnt)begin
    time_cnt<=time_cnt+1;   
    if(time_cnt==delay_cnt-1)begin
    keys_stable<=keys;
    end
  end
end

endmodule


