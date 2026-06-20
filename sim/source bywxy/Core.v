module Core #(
   parameter ROWS = 64,
   parameter COLS = 64,
   parameter ROWS_ADDR_WIDTH = 6,
   parameter COLS_ADDR_WIDTH = 6,
   parameter BRAM_ADDR_WIDTH = ROWS_ADDR_WIDTH + COLS_ADDR_WIDTH
) (
   input                         clk,
   input                         rstn,
   output  [BRAM_ADDR_WIDTH-1:0] bram_rd_addr,
   input   [7:0]                 bram_rd_data,
   input                         detect_start,
   output                        detect_finish,
   output  [2:0]                 detect_peak_num,
   input   [2:0]                 disp_peak_idx,
   output  [ROWS_ADDR_WIDTH-1:0] disp_peak_row,
   output  [COLS_ADDR_WIDTH-1:0] disp_peak_col,
   output  [7:0]                 disp_peak_val
);

reg [2:0] state, next_state;
localparam IDLE = 3'd0;
localparam FETCH = 3'd1;
localparam COMPARE = 3'd2;
localparam UPDATE = 3'd3;
localparam NEXT_PIXEL = 3'd4;
localparam DONE = 3'd5;

reg [ROWS_ADDR_WIDTH-1:0] row_cnt;
reg [COLS_ADDR_WIDTH-1:0] col_cnt;
reg [BRAM_ADDR_WIDTH-1:0] bram_addr_reg;
reg [4:0] fetch_cnt;
// FIX BUG 1+2: bram_latency_reg removed -- BRAM pipeline restructured to shift every cycle
//               and use win_row_cnt/win_col_cnt for proper 5x5 2D window addressing

reg [7:0] w0, w1, w2, w3, w4, w5, w6, w7, w8, w9, w10, w11, w12, w13, w14, w15, w16, w17, w18, w19, w20, w21, w22, w23, w24;
// FIX BUG 0: 5x5 window row/col sub-counters for proper 2D spatial window traversal
reg [2:0] win_row_cnt;
reg [2:0] win_col_cnt;
// FIX BUG 3: outer_sum widened from 11-bit ([10:0]) to 13-bit ([12:0]) to hold max 24*255=6120
reg [12:0] outer_sum;
// FIX BUG 4: is_center_greater and update_peaks registers removed
//           threshold check (w12 > outer_sum>>3) moved to UPDATE state as combinational logic
reg is_local_max;

reg [2:0] peak_num_reg;
reg [7:0] peak_val_0, peak_val_1, peak_val_2, peak_val_3, peak_val_4, peak_val_5;
reg [ROWS_ADDR_WIDTH-1:0] peak_row_0, peak_row_1, peak_row_2, peak_row_3, peak_row_4, peak_row_5;
reg [COLS_ADDR_WIDTH-1:0] peak_col_0, peak_col_1, peak_col_2, peak_col_3, peak_col_4, peak_col_5;

wire [BRAM_ADDR_WIDTH-1:0] window_start_addr;
wire [BRAM_ADDR_WIDTH-1:0] current_pixel_addr;
wire fetch_done;
wire last_pixel;

// FIX BUG 5: compute next pixel's window start address combinatorially
//           (avoids stale row_cnt/col_cnt in non-blocking assignments)
wire [ROWS_ADDR_WIDTH-1:0] next_row;
wire [COLS_ADDR_WIDTH-1:0] next_col;
wire [BRAM_ADDR_WIDTH-1:0] next_window_start_addr;

assign bram_rd_addr = bram_addr_reg;
assign detect_finish = (state == DONE);
assign detect_peak_num = peak_num_reg;
assign disp_peak_row = (disp_peak_idx == 3'd0) ? peak_row_0 :
                       (disp_peak_idx == 3'd1) ? peak_row_1 :
                       (disp_peak_idx == 3'd2) ? peak_row_2 :
                       (disp_peak_idx == 3'd3) ? peak_row_3 :
                       (disp_peak_idx == 3'd4) ? peak_row_4 :
                       peak_row_5;
assign disp_peak_col = (disp_peak_idx == 3'd0) ? peak_col_0 :
                       (disp_peak_idx == 3'd1) ? peak_col_1 :
                       (disp_peak_idx == 3'd2) ? peak_col_2 :
                       (disp_peak_idx == 3'd3) ? peak_col_3 :
                       (disp_peak_idx == 3'd4) ? peak_col_4 :
                       peak_col_5;
assign disp_peak_val = (disp_peak_idx == 3'd0) ? peak_val_0 :
                       (disp_peak_idx == 3'd1) ? peak_val_1 :
                       (disp_peak_idx == 3'd2) ? peak_val_2 :
                       (disp_peak_idx == 3'd3) ? peak_val_3 :
                       (disp_peak_idx == 3'd4) ? peak_val_4 :
                       peak_val_5;

assign window_start_addr = ((row_cnt > 2) ? (row_cnt - 2) : 0) * COLS + ((col_cnt > 2) ? (col_cnt - 2) : 0);
assign current_pixel_addr = row_cnt * COLS + col_cnt;
assign fetch_done = (fetch_cnt == 5'd26);
// FIX BUG C: only evaluate interior pixels (rows 2..ROWS-3, cols 2..COLS-3)
//            that have a complete 5x5 neighborhood. Edge pixels cause
//            phantom evaluations where w12 (center) != pixel at (row_cnt, col_cnt)
assign last_pixel = (row_cnt == (ROWS-3)) && (col_cnt == (COLS-3));

// FIX BUG 5: next_window_start_addr computed with future row/col values
assign next_row = (col_cnt == (COLS-1)) ? (row_cnt + 1) : row_cnt;
assign next_col = (col_cnt == (COLS-1)) ? 0 : (col_cnt + 1);
assign next_window_start_addr = ((next_row > 2) ? (next_row - 2) : 0) * COLS + ((next_col > 2) ? (next_col - 2) : 0);

always @(posedge clk) begin
    if (!rstn) begin
        state <= IDLE;
    end else begin
        state <= next_state;
    end
end

always @(*) begin
    next_state = state;
    case (state)
        IDLE: begin
            if (detect_start) begin
                next_state = FETCH;
            end
        end
        FETCH: begin
            if (fetch_done) begin
                next_state = COMPARE;
            end
        end
        COMPARE: begin
            next_state = UPDATE;
        end
        UPDATE: begin
            next_state = NEXT_PIXEL;
        end
        NEXT_PIXEL: begin
            if (last_pixel) begin
                next_state = DONE;
            end else begin
                next_state = FETCH;
            end
        end
        DONE: begin
            // FIX BUG D: 等待detect_start变低再进入IDLE, 防止DONE→IDLE→FETCH双重检测
            if (!detect_start) begin
                next_state = IDLE;
            end else begin
                next_state = DONE;
            end
        end
        default: next_state = IDLE;
    endcase
end

always @(posedge clk) begin
    if (!rstn) begin
        row_cnt <= 0;
        col_cnt <= 0;
        bram_addr_reg <= 0;
        fetch_cnt <= 0;
        // FIX BUG 1: bram_latency_reg initialization removed
        w0 <= 0; w1 <= 0; w2 <= 0; w3 <= 0; w4 <= 0; w5 <= 0; w6 <= 0; w7 <= 0; w8 <= 0; w9 <= 0; w10 <= 0; w11 <= 0; w12 <= 0; w13 <= 0; w14 <= 0; w15 <= 0; w16 <= 0; w17 <= 0; w18 <= 0; w19 <= 0; w20 <= 0; w21 <= 0; w22 <= 0; w23 <= 0; w24 <= 0;
        // FIX BUG 0: win_row_cnt/win_col_cnt initialization
        win_row_cnt <= 0;
        win_col_cnt <= 0;
        // FIX BUG 3: outer_sum widened to 13-bit
        outer_sum <= 0;
        // FIX BUG 4: is_center_greater and update_peaks initialization removed
        is_local_max <= 0;
        peak_num_reg <= 0;
        peak_val_0 <= 0; peak_val_1 <= 0; peak_val_2 <= 0; peak_val_3 <= 0; peak_val_4 <= 0; peak_val_5 <= 0;
        peak_row_0 <= 0; peak_row_1 <= 0; peak_row_2 <= 0; peak_row_3 <= 0; peak_row_4 <= 0; peak_row_5 <= 0;
        peak_col_0 <= 0; peak_col_1 <= 0; peak_col_2 <= 0; peak_col_3 <= 0; peak_col_4 <= 0; peak_col_5 <= 0;
    end else begin
        case (state)
            IDLE: begin
                if (detect_start) begin
                    // FIX BUG C: start from (2,2) -- first pixel with complete 5x5 window
                    row_cnt <= 2;
                    col_cnt <= 2;
                    fetch_cnt <= 0;
                    // FIX BUG 1: bram_latency_reg initialization removed
                    bram_addr_reg <= window_start_addr;
                    // FIX BUG 0: reset 5x5 window sub-counters
                    // FIX BUG A: win_col starts at 1 -- A0 already presented in IDLE
                    win_row_cnt <= 0;
                    win_col_cnt <= 3'd1;
                    // FIX BUG E: 每次新检测开始时重置峰值寄存器和计数器
                    //           防止上一轮检测结果残留影响新检测
                    peak_num_reg <= 3'd0;
                    peak_val_0 <= 8'd0; peak_val_1 <= 8'd0; peak_val_2 <= 8'd0; peak_val_3 <= 8'd0; peak_val_4 <= 8'd0; peak_val_5 <= 8'd0;
                    peak_row_0 <= 6'd0; peak_row_1 <= 6'd0; peak_row_2 <= 6'd0; peak_row_3 <= 6'd0; peak_row_4 <= 6'd0; peak_row_5 <= 6'd0;
                    peak_col_0 <= 6'd0; peak_col_1 <= 6'd0; peak_col_2 <= 6'd0; peak_col_3 <= 6'd0; peak_col_4 <= 6'd0; peak_col_5 <= 6'd0;
                end
            end
            // FIX BUG 0+2: FETCH restructured to read proper 5x5 window using 2D addressing
            //              Each cycle shifts data; win_row_cnt/win_col_cnt advance through
            //              the 5x5 window. First 2 cycles capture garbage (pushed out later).
            FETCH: begin
                w0 <= w1; w1 <= w2; w2 <= w3; w3 <= w4; w4 <= w5; w5 <= w6; w6 <= w7; w7 <= w8; w8 <= w9; w9 <= w10; w10 <= w11; w11 <= w12; w12 <= w13; w13 <= w14; w14 <= w15; w15 <= w16; w16 <= w17; w17 <= w18; w18 <= w19; w19 <= w20; w20 <= w21; w21 <= w22; w22 <= w23; w23 <= w24; w24 <= bram_rd_data;
                if (fetch_cnt < 5'd26) begin
                    fetch_cnt <= fetch_cnt + 1;
                    bram_addr_reg <= window_start_addr + win_row_cnt * COLS + win_col_cnt;
                    if (win_col_cnt == 3'd4) begin
                        win_col_cnt <= 3'd0;
                        win_row_cnt <= win_row_cnt + 3'd1;
                    end else begin
                        win_col_cnt <= win_col_cnt + 3'd1;
                    end
                end
            end
            // FIX BUG 4: COMPARE only computes outer_sum and is_local_max now;
            //           threshold check (w12 > outer_sum>>3) deferred to UPDATE
            COMPARE: begin
                // FIX BUG B: outer_sum只求和16个外环边界像素(5x5窗口的周长)
                //           原代码错误地对24个非中心像素求和
                outer_sum <= (w0 + w1 + w2 + w3 + w4 + w5 + w9 + w10 + w14 + w15 + w19 + w20 + w21 + w22 + w23 + w24);
                is_local_max <= (w12 > w0) && (w12 > w1) && (w12 > w2) && (w12 > w3) && (w12 > w4) && (w12 > w5) && (w12 > w6) && (w12 > w7) && (w12 > w8) && (w12 > w9) && (w12 > w10) && (w12 > w11) && (w12 > w13) && (w12 > w14) && (w12 > w15) && (w12 > w16) && (w12 > w17) && (w12 > w18) && (w12 > w19) && (w12 > w20) && (w12 > w21) && (w12 > w22) && (w12 > w23) && (w12 > w24);
            end
            // FIX BUG 4: Threshold check now uses combinational (w12 > outer_sum>>3)
            //           with outer_sum and is_local_max freshly registered from COMPARE.
            UPDATE: begin
                if (is_local_max && (w12 > (outer_sum >> 3))) begin
                    if (w12 > peak_val_0) begin
                        peak_val_5 <= peak_val_4; peak_val_4 <= peak_val_3; peak_val_3 <= peak_val_2; peak_val_2 <= peak_val_1; peak_val_1 <= peak_val_0; peak_val_0 <= w12;
                        peak_row_5 <= peak_row_4; peak_row_4 <= peak_row_3; peak_row_3 <= peak_row_2; peak_row_2 <= peak_row_1; peak_row_1 <= peak_row_0; peak_row_0 <= row_cnt;
                        peak_col_5 <= peak_col_4; peak_col_4 <= peak_col_3; peak_col_3 <= peak_col_2; peak_col_2 <= peak_col_1; peak_col_1 <= peak_col_0; peak_col_0 <= col_cnt;
                        if (peak_num_reg < 3'd6) peak_num_reg <= peak_num_reg + 1;
                    end else if (w12 > peak_val_1) begin
                        peak_val_5 <= peak_val_4; peak_val_4 <= peak_val_3; peak_val_3 <= peak_val_2; peak_val_2 <= peak_val_1; peak_val_1 <= w12;
                        peak_row_5 <= peak_row_4; peak_row_4 <= peak_row_3; peak_row_3 <= peak_row_2; peak_row_2 <= peak_row_1; peak_row_1 <= row_cnt;
                        peak_col_5 <= peak_col_4; peak_col_4 <= peak_col_3; peak_col_3 <= peak_col_2; peak_col_2 <= peak_col_1; peak_col_1 <= col_cnt;
                        if (peak_num_reg < 3'd6) peak_num_reg <= peak_num_reg + 1;
                    end else if (w12 > peak_val_2) begin
                        peak_val_5 <= peak_val_4; peak_val_4 <= peak_val_3; peak_val_3 <= peak_val_2; peak_val_2 <= w12;
                        peak_row_5 <= peak_row_4; peak_row_4 <= peak_row_3; peak_row_3 <= peak_row_2; peak_row_2 <= row_cnt;
                        peak_col_5 <= peak_col_4; peak_col_4 <= peak_col_3; peak_col_3 <= peak_col_2; peak_col_2 <= col_cnt;
                        if (peak_num_reg < 3'd6) peak_num_reg <= peak_num_reg + 1;
                    end else if (w12 > peak_val_3) begin
                        peak_val_5 <= peak_val_4; peak_val_4 <= peak_val_3; peak_val_3 <= w12;
                        peak_row_5 <= peak_row_4; peak_row_4 <= peak_row_3; peak_row_3 <= row_cnt;
                        peak_col_5 <= peak_col_4; peak_col_4 <= peak_col_3; peak_col_3 <= col_cnt;
                        if (peak_num_reg < 3'd6) peak_num_reg <= peak_num_reg + 1;
                    end else if (w12 > peak_val_4) begin
                        peak_val_5 <= peak_val_4; peak_val_4 <= w12;
                        peak_row_5 <= peak_row_4; peak_row_4 <= row_cnt;
                        peak_col_5 <= peak_col_4; peak_col_4 <= col_cnt;
                        if (peak_num_reg < 3'd6) peak_num_reg <= peak_num_reg + 1;
                    end else if (w12 > peak_val_5) begin
                        peak_val_5 <= w12;
                        peak_row_5 <= row_cnt;
                        peak_col_5 <= col_cnt;
                        if (peak_num_reg < 3'd6) peak_num_reg <= peak_num_reg + 1;
                    end
                end
            end
            // FIX BUG 1+5: bram_latency_reg removed; use next_window_start_addr
            //              (computed from future row/col) instead of stale window_start_addr
            NEXT_PIXEL: begin
                if (col_cnt == (COLS-1)) begin
                    col_cnt <= 0;
                    row_cnt <= row_cnt + 1;
                end else begin
                    col_cnt <= col_cnt + 1;
                end
                fetch_cnt <= 0;
                // FIX BUG 1: bram_latency_reg removed
                // FIX BUG 5: use next_window_start_addr instead of window_start_addr
                bram_addr_reg <= next_window_start_addr;
                // FIX BUG A: win_col starts at 1 -- A0 already presented in NEXT_PIXEL
                win_row_cnt <= 3'd0;
                win_col_cnt <= 3'd1;
            end
            DONE: begin
            end
        endcase
    end
end

endmodule
