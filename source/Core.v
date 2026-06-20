// ============================================================================
// Core: 64x64 二维数据峰值检测核心
//
// 主要工作：
// 1. 以行优先顺序遍历 BRAM 中的全部数据点。
// 2. 对每个中心点读取其最大 5x5 邻域，并自动跳过矩阵边界外的位置。
// 3. 判断中心点是否严格大于所有有效邻域点。
// 4. 判断中心点是否大于 5x5 外环有效数据平均值的两倍。
// 5. 只保存排序后的 Top-6 峰值，数值相同时低地址优先。
// 6. 检测结束后，根据 disp_peak_idx 提供峰值坐标和值。
// ============================================================================
module Core #(
   parameter ROWS = 64,                    // 二维矩阵的总行数
   parameter COLS = 64,                    // 二维矩阵的总列数
   parameter ROWS_ADDR_WIDTH = 6,          // 行坐标位宽，64 行需要 6 位
   parameter COLS_ADDR_WIDTH = 6,          // 列坐标位宽，64 列需要 6 位
   parameter BRAM_ADDR_WIDTH = ROWS_ADDR_WIDTH + COLS_ADDR_WIDTH // BRAM 矩阵地址总位宽
) (
   input                         clk,             // Core 所在时钟域的时钟
   input                         rstn,            // 低电平有效同步复位
   output  [BRAM_ADDR_WIDTH-1:0] bram_rd_addr,    // BRAM 读地址：高位为行，低位为列
   input   [7:0]                 bram_rd_data,    // BRAM 在两周期读延迟后返回的数据
   input                         detect_start,    // 高电平表示允许执行检测
   output                        detect_finish,   // 检测完成握手信号
   output  [2:0]                 detect_peak_num, // 当前保存的有效峰值数量，范围 0~6
   input   [2:0]                 disp_peak_idx,   // 外部希望查询的峰值数组下标
   output  [ROWS_ADDR_WIDTH-1:0] disp_peak_row,   // 被查询峰值的行坐标
   output  [COLS_ADDR_WIDTH-1:0] disp_peak_col,   // 被查询峰值的列坐标
   output  [7:0]                 disp_peak_val    // 被查询峰值的数值
);

// 空闲状态：等待 detect_start 拉高。
localparam STATE_IDLE     = 3'd0;
// 发地址状态：把当前邻域坐标转换为 BRAM 地址。
localparam STATE_ISSUE    = 3'd1;
// 等待状态：补足 BRAM 的读取延迟。
localparam STATE_WAIT     = 3'd2;
// 采样状态：读取 bram_rd_data，并更新邻域统计量。
localparam STATE_CAPTURE  = 3'd3;
// 判断状态：判断当前中心点是否为峰值，并维护 Top-6。
localparam STATE_EVALUATE = 3'd4;
// 完成状态：保持完成信号，等待 detect_start 撤销。
localparam STATE_DONE     = 3'd5;

reg [2:0] state;             // 当前检测状态机状态
reg detect_finish_r;         // detect_finish 的内部寄存器
reg [2:0] peak_count;        // 当前 Top-6 数组中有效元素的数量

reg [ROWS_ADDR_WIDTH-1:0] center_row; // 当前待判断中心点的行坐标
reg [COLS_ADDR_WIDTH-1:0] center_col; // 当前待判断中心点的列坐标
integer row_offset;                  // 当前邻域点相对中心点的行偏移，范围 -2~2
integer col_offset;                  // 当前邻域点相对中心点的列偏移，范围 -2~2

reg [7:0] center_val;     // 当前中心点的数据值
reg [7:0] max_neighbor;   // 除中心点外，所有有效邻域点的最大值
reg [12:0] outer_sum;     // 5x5 外环中所有有效点的数值之和
reg [4:0] outer_count;    // 外环有效点数量，完整窗口时为 16

// 三个数组共同组成 Top-6 表；同一数组下标对应同一个峰值。
reg [7:0] peak_val [0:5];                         // 峰值数值数组
reg [ROWS_ADDR_WIDTH-1:0] peak_row [0:5];         // 峰值行坐标数组
reg [COLS_ADDR_WIDTH-1:0] peak_col [0:5];         // 峰值列坐标数组

integer req_row;       // 加上偏移后的候选读取行坐标，使用 integer 以表示负数
integer req_col;       // 加上偏移后的候选读取列坐标，使用 integer 以表示负数
reg req_valid;         // 当前候选邻域坐标是否位于矩阵范围内
reg [BRAM_ADDR_WIDTH-1:0] bram_rd_addr_r; // 组合生成的 BRAM 读取地址

integer reset_idx;     // 复位或新检测时清空 Top-6 数组使用的循环变量
integer shift_idx;     // 插入新峰值时向后移动数组元素的循环变量
integer search_idx;    // 搜索新峰值插入位置时使用的循环变量
reg insert_valid;      // 当前候选峰值是否能够进入 Top-6
reg [2:0] insert_pos;  // 当前候选峰值应插入的数组下标

wire [15:0] amplitude_lhs; // 阈值公式左侧：中心值 x 外环有效点数量
wire [15:0] amplitude_rhs; // 阈值公式右侧：外环数据和 x 2
wire candidate_peak;       // 当前中心点是否同时满足两个峰值条件

// 原条件 center_val > 2 * outer_sum / outer_count。
// 交叉相乘后无需硬件除法：center_val * outer_count > outer_sum * 2。
assign amplitude_lhs = center_val * outer_count;
assign amplitude_rhs = outer_sum * 2;
// 峰值必须有有效外环点、严格大于全部邻域点，并通过幅度阈值。
assign candidate_peak = (outer_count != 0) &&
                        (center_val > max_neighbor) &&
                        (amplitude_lhs > amplitude_rhs);

// 根据中心坐标和当前偏移，组合计算下一次应读取的邻域地址。
always @(*) begin
   // integer 运算保留负偏移，避免无符号下溢被误判为合法地址。
   req_row = center_row + row_offset;
   req_col = center_col + col_offset;
   // 只有行列同时落在矩阵内，该邻域点才参与检测。
   req_valid = (req_row >= 0) && (req_row < ROWS) &&
               (req_col >= 0) && (req_col < COLS);
   // 越界时输出零地址；因为状态机不会进入采样流程，所以该数据不会参与计算。
   bram_rd_addr_r = {BRAM_ADDR_WIDTH{1'b0}};
   if (req_valid) begin
      // 高位拼接行坐标，低位拼接列坐标，形成行优先 BRAM 地址。
      bram_rd_addr_r = {
         req_row[ROWS_ADDR_WIDTH-1:0],
         req_col[COLS_ADDR_WIDTH-1:0]
      };
   end
end

// 把内部组合地址连接到模块输出端口。
assign bram_rd_addr = bram_rd_addr_r;

// 组合搜索当前中心点在已排序 Top-6 数组中的插入位置。
always @(*) begin
   // 默认不能插入；只有找到空位或更低优先级元素时才置位。
   insert_valid = 1'b0;
   insert_pos = 3'd0;
   // 从 Top-1 开始向 Top-6 顺序查找第一个合适位置。
   for (search_idx = 0; search_idx < 6; search_idx = search_idx + 1) begin
      // 找到位置后停止更新，保证选择最靠前的合法位置。
      if (!insert_valid) begin
         // 当搜索下标超过当前有效数量时，该位置是第一个空位。
         if (search_idx >= peak_count) begin
            insert_valid = 1'b1;
            insert_pos = search_idx;
         end
         // 数值更大时，新峰值应排在当前元素之前。
         else if ((center_val > peak_val[search_idx]) ||
                  // 数值相同时，拼接地址 {row,col} 更小的峰值优先。
                  ((center_val == peak_val[search_idx]) &&
                   ({center_row, center_col} <
                    {peak_row[search_idx], peak_col[search_idx]}))) begin
            insert_valid = 1'b1;
            insert_pos = search_idx;
         end
      end
   end
end

// 检测主状态机；所有检测寄存器只在 clk 上升沿更新。
always @(posedge clk) begin
   // 低有效同步复位：返回空闲状态并清除全部检测结果。
   if (~rstn) begin
      state <= STATE_IDLE;
      detect_finish_r <= 1'b0;
      peak_count <= 3'd0;
      center_row <= {ROWS_ADDR_WIDTH{1'b0}};
      center_col <= {COLS_ADDR_WIDTH{1'b0}};
      row_offset <= -2;
      col_offset <= -2;
      center_val <= 8'd0;
      max_neighbor <= 8'd0;
      outer_sum <= 13'd0;
      outer_count <= 5'd0;
      // 清空 Top-6 的数值和坐标，避免复位后查询到旧结果。
      for (reset_idx = 0; reset_idx < 6; reset_idx = reset_idx + 1) begin
         peak_val[reset_idx] <= 8'd0;
         peak_row[reset_idx] <= {ROWS_ADDR_WIDTH{1'b0}};
         peak_col[reset_idx] <= {COLS_ADDR_WIDTH{1'b0}};
      end
   end
   else begin
      // 根据当前状态执行检测流程。
      case (state)
         STATE_IDLE: begin
            // 空闲状态不声明检测完成。
            detect_finish_r <= 1'b0;
            // detect_start 拉高时开始一轮全新的矩阵扫描。
            if (detect_start) begin
               // 新检测必须清空峰值数量和中心坐标。
               peak_count <= 3'd0;
               center_row <= {ROWS_ADDR_WIDTH{1'b0}};
               center_col <= {COLS_ADDR_WIDTH{1'b0}};
               // 第一个待访问邻域点是中心点左上方的 (-2,-2)。
               row_offset <= -2;
               col_offset <= -2;
               // 清空当前中心点对应的临时统计数据。
               center_val <= 8'd0;
               max_neighbor <= 8'd0;
               outer_sum <= 13'd0;
               outer_count <= 5'd0;
               // 清除上一轮检测保存的全部 Top-6 数据。
               for (reset_idx = 0; reset_idx < 6; reset_idx = reset_idx + 1) begin
                  peak_val[reset_idx] <= 8'd0;
                  peak_row[reset_idx] <= {ROWS_ADDR_WIDTH{1'b0}};
                  peak_col[reset_idx] <= {COLS_ADDR_WIDTH{1'b0}};
               end
               // 地址组合逻辑已经指向 (-2,-2)，进入发地址流程。
               state <= STATE_ISSUE;
            end
         end

         STATE_ISSUE: begin
            // 有效邻域点需要等待 BRAM 返回数据。
            if (req_valid) begin
               state <= STATE_WAIT;
            end
            // 无效邻域点不访问 BRAM，直接推进到下一个偏移。
            else if (col_offset == 2) begin
               // 行列偏移均到 2，表示 5x5 窗口已经扫描完成。
               if (row_offset == 2) begin
                  state <= STATE_EVALUATE;
               end
               else begin
                  // 当前邻域行结束，转到下一行最左侧的偏移位置。
                  row_offset <= row_offset + 1;
                  col_offset <= -2;
               end
            end
            else begin
               // 当前邻域行还未结束，移动到右侧下一个偏移位置。
               col_offset <= col_offset + 1;
            end
         end

         STATE_WAIT: begin
            // 保持地址一个额外周期，以匹配工程 BRAM 的两周期读延迟。
            state <= STATE_CAPTURE;
         end

         STATE_CAPTURE: begin
            // 偏移 (0,0) 对应中心点，只保存中心值，不参与邻域最大值。
            if ((row_offset == 0) && (col_offset == 0)) begin
               center_val <= bram_rd_data;
            end
            else begin
               // 所有非中心有效点均参与局部最大值判断。
               if (bram_rd_data > max_neighbor) begin
                  max_neighbor <= bram_rd_data;
               end
               // 偏移位于最外层行或列时，该点属于 5x5 外环。
               if ((row_offset == -2) || (row_offset == 2) ||
                   (col_offset == -2) || (col_offset == 2)) begin
                  // 累加外环值，并记录实际有效外环点数量。
                  outer_sum <= outer_sum + bram_rd_data;
                  outer_count <= outer_count + 1'b1;
               end
            end

            // 当前采样完成后推进 5x5 窗口扫描坐标。
            if (col_offset == 2) begin
               // 右下角 (2,2) 采样完成，进入峰值判断。
               if (row_offset == 2) begin
                  state <= STATE_EVALUATE;
               end
               else begin
                  // 切换到下一邻域行，并回到发地址状态。
                  row_offset <= row_offset + 1;
                  col_offset <= -2;
                  state <= STATE_ISSUE;
               end
            end
            else begin
               // 同一邻域行中移动到下一列。
               col_offset <= col_offset + 1;
               state <= STATE_ISSUE;
            end
         end

         STATE_EVALUATE: begin
            // 只有满足峰值条件且排名足以进入 Top-6 时才更新数组。
            if (candidate_peak && insert_valid) begin
               // 从数组尾部向后复制，为 insert_pos 腾出位置。
               for (shift_idx = 5; shift_idx > 0; shift_idx = shift_idx - 1) begin
                  if (shift_idx > insert_pos) begin
                     peak_val[shift_idx] <= peak_val[shift_idx-1];
                     peak_row[shift_idx] <= peak_row[shift_idx-1];
                     peak_col[shift_idx] <= peak_col[shift_idx-1];
                  end
               end
               // 将新峰值写入计算出的插入位置。
               peak_val[insert_pos] <= center_val;
               peak_row[insert_pos] <= center_row;
               peak_col[insert_pos] <= center_col;
               // 数组未满时有效数量加一；达到 6 后保持饱和。
               if (peak_count < 6) begin
                  peak_count <= peak_count + 1'b1;
               end
            end

            // 当前点是矩阵最后一个点时结束整轮检测。
            if ((center_row == ROWS-1) && (center_col == COLS-1)) begin
               detect_finish_r <= 1'b1;
               state <= STATE_DONE;
            end
            else begin
               // 行末时列坐标清零，并进入下一行。
               if (center_col == COLS-1) begin
                  center_col <= {COLS_ADDR_WIDTH{1'b0}};
                  center_row <= center_row + 1'b1;
               end
               else begin
                  // 非行末时只移动到下一列。
                  center_col <= center_col + 1'b1;
               end
               // 为下一个中心点重新初始化邻域扫描和统计寄存器。
               row_offset <= -2;
               col_offset <= -2;
               center_val <= 8'd0;
               max_neighbor <= 8'd0;
               outer_sum <= 13'd0;
               outer_count <= 5'd0;
               state <= STATE_ISSUE;
            end
         end

         STATE_DONE: begin
            // detect_finish 保持为高，直到 Control 离开 RUNNING 并撤销 detect_start。
            if (~detect_start) begin
               detect_finish_r <= 1'b0;
               state <= STATE_IDLE;
            end
         end

         default: begin
            // 非法状态保护：安全返回空闲状态，并撤销完成信号。
            state <= STATE_IDLE;
            detect_finish_r <= 1'b0;
         end
      endcase
   end
end

// 输出检测完成状态和有效峰值数量。
assign detect_finish = detect_finish_r;
assign detect_peak_num = peak_count;

reg [ROWS_ADDR_WIDTH-1:0] disp_peak_row_r; // 查询结果的内部行坐标
reg [COLS_ADDR_WIDTH-1:0] disp_peak_col_r; // 查询结果的内部列坐标
reg [7:0] disp_peak_val_r;                 // 查询结果的内部峰值数值

// 查询接口是组合逻辑，因此索引改变后无需重新启动检测。
always @(*) begin
   // 索引无效时默认返回全零。
   disp_peak_row_r = {ROWS_ADDR_WIDTH{1'b0}};
   disp_peak_col_r = {COLS_ADDR_WIDTH{1'b0}};
   disp_peak_val_r = 8'd0;
   // 只有索引小于有效峰值数量时，才读取对应数组元素。
   // 此处不能依赖 detect_finish_r，因为完成握手结束后结果仍需保持可查询。
   if (disp_peak_idx < peak_count) begin
      disp_peak_row_r = peak_row[disp_peak_idx];
      disp_peak_col_r = peak_col[disp_peak_idx];
      disp_peak_val_r = peak_val[disp_peak_idx];
   end
end

// 将内部查询结果连接到模块输出端口。
assign disp_peak_row = disp_peak_row_r;
assign disp_peak_col = disp_peak_col_r;
assign disp_peak_val = disp_peak_val_r;

endmodule
