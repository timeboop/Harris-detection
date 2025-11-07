/*module sobel_edge_detection (
    input clk, rst_n,
    input hsync_in, vsync_in, de_in,
    input [7:0] pixel_in,
    output reg hsync_out, vsync_out, de_out,
    output reg [7:0] pixel_out,
    // 梯度输出接口（供harris角点检测使用）
    output reg signed [15:0] grad_x, // X方向梯度
    output reg signed [15:0] grad_y  // Y方向梯度
);

    // Line buffer size for 1280x720 resolution
    parameter H_ACTIVE = 1280;
    parameter V_ACTIVE = 720;

    // Sobel kernels
    reg signed [10:0] Gx[0:8];
    reg signed [10:0] Gy[0:8];

    // Buffer for pixels
    reg [7:0] line_buffer_0[0:H_ACTIVE-1];
    reg [7:0] line_buffer_1[0:H_ACTIVE-1];
    reg [7:0] line_buffer_2[0:H_ACTIVE-1];
    reg [7:0] window[0:8];
    reg window_valid;

    // Synchronization signals
    reg hsync_d1, vsync_d1, de_d1;
    reg hsync_d2, vsync_d2, de_d2;
    reg hsync_d3, vsync_d3, de_d3;

    // Coordinates and buffer management
    reg [10:0] h_count;
    reg [9:0] v_count;
    reg [1:0] buf_wr_ptr;
    reg [1:0] buf_rd_ptr;

    // Sobel sum and result
    reg signed [18:0] Gx_sum, Gy_sum;
    reg [7:0] edge_result;

    // 修复：将变量声明移到 always 块外部
    reg [1:0] prev_line, curr_line, next_line;

    integer i;

    // 初始化Sobel核
    initial begin
        // Gx Sobel kernel
        Gx[0] = -11'sd1; Gx[1] = 11'sd0; Gx[2] = 11'sd1;
        Gx[3] = -11'sd2; Gx[4] = 11'sd0; Gx[5] = 11'sd2;
        Gx[6] = -11'sd1; Gx[7] = 11'sd0; Gx[8] = 11'sd1;
        
        // Gy Sobel kernel
        Gy[0] = -11'sd1; Gy[1] = -11'sd2; Gy[2] = -11'sd1;
        Gy[3] = 11'sd0;  Gy[4] = 11'sd0;  Gy[5] = 11'sd0;
        Gy[6] = 11'sd1;  Gy[7] = 11'sd2;  Gy[8] = 11'sd1;
    end

    // 初始化行缓冲器
    initial begin
        for (i = 0; i < H_ACTIVE; i = i + 1) begin
            line_buffer_0[i] = 8'b0;
            line_buffer_1[i] = 8'b0;
            line_buffer_2[i] = 8'b0;
        end
        for (i = 0; i < 9; i = i + 1) begin
            window[i] = 8'b0;
        end
    end

    // Synchronize signals with the clock
    always @(posedge clk) begin
        if (!rst_n) begin
            hsync_d1 <= 0; vsync_d1 <= 0; de_d1 <= 0;
            hsync_d2 <= 0; vsync_d2 <= 0; de_d2 <= 0;
            hsync_d3 <= 0; vsync_d3 <= 0; de_d3 <= 0;
        end else begin
            hsync_d1 <= hsync_in;
            vsync_d1 <= vsync_in;
            de_d1 <= de_in;
            hsync_d2 <= hsync_d1;
            vsync_d2 <= vsync_d1;
            de_d2 <= de_d1;
            hsync_d3 <= hsync_d2;
            vsync_d3 <= vsync_d2;
            de_d3 <= de_d2;
        end
    end

    // Line and column counters
    always @(posedge clk) begin
        if (!rst_n) begin
            h_count <= 0;
            v_count <= 0;
            buf_wr_ptr <= 0;
            buf_rd_ptr <= 0;
        end else if (de_in) begin
            if (h_count == H_ACTIVE - 1) begin
                h_count <= 0;
                if (v_count == V_ACTIVE - 1) begin
                    v_count <= 0;
                    buf_wr_ptr <= 0;
                    buf_rd_ptr <= 1;
                end else begin
                    v_count <= v_count + 1;
                    buf_wr_ptr <= (buf_wr_ptr + 1) % 3;
                    buf_rd_ptr <= (buf_rd_ptr + 1) % 3;
                end
            end else begin
                h_count <= h_count + 1;
            end
        end
        
        // Reset counters on vertical sync
        if (vsync_in && !vsync_d1) begin
            h_count <= 0;
            v_count <= 0;
            buf_wr_ptr <= 0;
            buf_rd_ptr <= 1;
        end
    end

    // 行缓冲器写入
    always @(posedge clk) begin
        if (!rst_n) begin
            // 已在initial块中初始化
        end else if (de_in) begin
            case (buf_wr_ptr)
                2'd0: line_buffer_0[h_count] <= pixel_in;
                2'd1: line_buffer_1[h_count] <= pixel_in;
                2'd2: line_buffer_2[h_count] <= pixel_in;
            endcase
        end
    end

    // Window data construction - 修复：移除了块内声明
    always @(posedge clk) begin
        if (!rst_n) begin
            window_valid <= 0;
        end else if (de_in) begin
            if (h_count >= 1 && h_count < H_ACTIVE-1 && v_count >= 1 && v_count < V_ACTIVE-1) begin
                // 计算三行索引 - 使用已声明的变量
                prev_line = (buf_rd_ptr + 2) % 3;  // 上一行
                curr_line = buf_rd_ptr;            // 当前行
                next_line = (buf_rd_ptr + 1) % 3;  // 下一行
                
                // 构建3x3窗口
                case (prev_line)
                    2'd0: begin
                        window[0] <= line_buffer_0[h_count-1];  // 左上
                        window[1] <= line_buffer_0[h_count];    // 中上
                        window[2] <= line_buffer_0[h_count+1];  // 右上
                    end
                    2'd1: begin
                        window[0] <= line_buffer_1[h_count-1];
                        window[1] <= line_buffer_1[h_count];
                        window[2] <= line_buffer_1[h_count+1];
                    end
                    2'd2: begin
                        window[0] <= line_buffer_2[h_count-1];
                        window[1] <= line_buffer_2[h_count];
                        window[2] <= line_buffer_2[h_count+1];
                    end
                endcase
                
                case (curr_line)
                    2'd0: begin
                        window[3] <= line_buffer_0[h_count-1];  // 左中
                        window[4] <= line_buffer_0[h_count];    // 中心
                        window[5] <= line_buffer_0[h_count+1];  // 右中
                    end
                    2'd1: begin
                        window[3] <= line_buffer_1[h_count-1];
                        window[4] <= line_buffer_1[h_count];
                        window[5] <= line_buffer_1[h_count+1];
                    end
                    2'd2: begin
                        window[3] <= line_buffer_2[h_count-1];
                        window[4] <= line_buffer_2[h_count];
                        window[5] <= line_buffer_2[h_count+1];
                    end
                endcase
                
                case (next_line)
                    2'd0: begin
                        window[6] <= line_buffer_0[h_count-1];  // 左下
                        window[7] <= line_buffer_0[h_count];    // 下中
                        window[8] <= line_buffer_0[h_count+1];  // 右下
                    end
                    2'd1: begin
                        window[6] <= line_buffer_1[h_count-1];
                        window[7] <= line_buffer_1[h_count];
                        window[8] <= line_buffer_1[h_count+1];
                    end
                    2'd2: begin
                        window[6] <= line_buffer_2[h_count-1];
                        window[7] <= line_buffer_2[h_count];
                        window[8] <= line_buffer_2[h_count+1];
                    end
                endcase
                
                window_valid <= 1;
            end else begin
                window_valid <= 0;
                for (i = 0; i < 9; i = i + 1)
                    window[i] <= 8'b0;
            end
        end else begin
            window_valid <= 0;
        end
    end

    // Sobel gradient calculation
    always @(posedge clk) begin
        if (!rst_n) begin
            Gx_sum <= 0;
            Gy_sum <= 0;
            edge_result <= 0;
        end else if (window_valid) begin
            // Calculate Gx and Gy gradients
            Gx_sum <= (Gx[0] * $signed({1'b0, window[0]})) + 
                      (Gx[1] * $signed({1'b0, window[1]})) + 
                      (Gx[2] * $signed({1'b0, window[2]})) +
                      (Gx[3] * $signed({1'b0, window[3]})) + 
                      (Gx[4] * $signed({1'b0, window[4]})) + 
                      (Gx[5] * $signed({1'b0, window[5]})) +
                      (Gx[6] * $signed({1'b0, window[6]})) + 
                      (Gx[7] * $signed({1'b0, window[7]})) + 
                      (Gx[8] * $signed({1'b0, window[8]}));
            
            Gy_sum <= (Gy[0] * $signed({1'b0, window[0]})) + 
                      (Gy[1] * $signed({1'b0, window[1]})) + 
                      (Gy[2] * $signed({1'b0, window[2]})) +
                      (Gy[3] * $signed({1'b0, window[3]})) + 
                      (Gy[4] * $signed({1'b0, window[4]})) + 
                      (Gy[5] * $signed({1'b0, window[5]})) +
                      (Gy[6] * $signed({1'b0, window[6]})) + 
                      (Gy[7] * $signed({1'b0, window[7]})) + 
                      (Gy[8] * $signed({1'b0, window[8]}));

            // Calculate gradient magnitude
            edge_result <= gradient_magnitude(Gx_sum, Gy_sum);
        end
    end

    // Gradient magnitude calculation
    function [7:0] gradient_magnitude(input signed [18:0] Gx_sum, input signed [18:0] Gy_sum);
        reg [18:0] abs_gx, abs_gy;
        reg [19:0] sum;
        begin
            abs_gx = (Gx_sum > 0) ? Gx_sum : -Gx_sum;
            abs_gy = (Gy_sum > 0) ? Gy_sum : -Gy_sum;
            sum = abs_gx + abs_gy;
            
            // 简单的阈值处理
            if (sum > 400)
                gradient_magnitude = 8'hFF;
            else if (sum > 200)
                gradient_magnitude = 8'hC0;
            else if (sum > 100)
                gradient_magnitude = 8'h80;
            else
                gradient_magnitude = 8'h00;
        end
    endfunction

    // Output the processed pixel
    always @(posedge clk) begin
        if (!rst_n) begin
            pixel_out <= 0;
            hsync_out <= 0;
            vsync_out <= 0;
            de_out <= 0;
        end else begin
            // Pass through sync signals
            hsync_out <= hsync_d3;
            vsync_out <= vsync_d3;
            de_out <= de_d3 && window_valid;

            // Output edge detection result
            if (de_d3 && window_valid)
                pixel_out <= edge_result;
            else
                pixel_out <= 0;
        end
    end

endmodule*/
module sobel_edge_detection (
    input clk, rst_n,
    input hsync_in, vsync_in, de_in,
    input [7:0] pixel_in,
    output reg hsync_out, vsync_out, de_out,
    output reg [7:0] pixel_out,
    // 梯度输出接口（供harris角点检测使用）
    output reg signed [15:0] grad_x, // X方向梯度
    output reg signed [15:0] grad_y  // Y方向梯度
);

    // 参数定义
    parameter H_ACTIVE = 1280;
    parameter V_ACTIVE = 720;

    // Sobel卷积核
    reg signed [2:0] Gx[0:8];
    reg signed [2:0] Gy[0:8];

    // 行缓冲器 - 用于构建3x3窗口
    reg [7:0] line_buffer_0[0:H_ACTIVE-1];
    reg [7:0] line_buffer_1[0:H_ACTIVE-1];
    reg [7:0] line_buffer_2[0:H_ACTIVE-1];
    
    // 3x3窗口数据
    reg [7:0] window[0:8];
    reg window_valid;

    // 同步信号延迟链
    reg hsync_d1, vsync_d1, de_d1;
    reg hsync_d2, vsync_d2, de_d2;
    reg hsync_d3, vsync_d3, de_d3;
    
    // 坐标计数器
    reg [10:0] h_count;
    reg [9:0] v_count;
    
    // 缓冲器读写指针
    reg [1:0] buf_wr_ptr;
    reg [1:0] buf_rd_ptr;

    // Sobel计算中间变量
    reg signed [18:0] Gx_sum, Gy_sum;
    reg signed [18:0] abs_Gx, abs_Gy;
    reg [18:0] gradient_mag;
    reg [7:0] edge_result;
    // 梯度输出信号声明
    reg signed [15:0] grad_x, grad_y;
    
    // 行索引变量
    reg [1:0] prev_line, curr_line, next_line;

    // 初始化Sobel卷积核
    initial begin
        // Gx Sobel kernel
        Gx[0] = -3'sd1; Gx[1] = 3'sd0; Gx[2] = 3'sd1;
        Gx[3] = -3'sd2; Gx[4] = 3'sd0; Gx[5] = 3'sd2;
        Gx[6] = -3'sd1; Gx[7] = 3'sd0; Gx[8] = 3'sd1;
        
        // Gy Sobel kernel
        Gy[0] = -3'sd1; Gy[1] = -3'sd2; Gy[2] = -3'sd1;
        Gy[3] = 3'sd0;  Gy[4] = 3'sd0;  Gy[5] = 3'sd0;
        Gy[6] = 3'sd1;  Gy[7] = 3'sd2;  Gy[8] = 3'sd1;
    end

    // 初始化行缓冲器（模拟环境下使用）
    integer i;
    initial begin
        for (i = 0; i < H_ACTIVE; i = i + 1) begin
            line_buffer_0[i] = 8'b0;
            line_buffer_1[i] = 8'b0;
            line_buffer_2[i] = 8'b0;
        end
    end

    // 同步信号延迟链
    always @(posedge clk) begin
        if (!rst_n) begin
            hsync_d1 <= 0; vsync_d1 <= 0; de_d1 <= 0;
            hsync_d2 <= 0; vsync_d2 <= 0; de_d2 <= 0;
            hsync_d3 <= 0; vsync_d3 <= 0; de_d3 <= 0;
        end else begin
            // 第一级延迟
            hsync_d1 <= hsync_in;
            vsync_d1 <= vsync_in;
            de_d1 <= de_in;
            
            // 第二级延迟
            hsync_d2 <= hsync_d1;
            vsync_d2 <= vsync_d1;
            de_d2 <= de_d1;
            
            // 第三级延迟
            hsync_d3 <= hsync_d2;
            vsync_d3 <= vsync_d2;
            de_d3 <= de_d2;
        end
    end

    // 行列计数器
    always @(posedge clk) begin
        if (!rst_n) begin
            h_count <= 0;
            v_count <= 0;
            buf_wr_ptr <= 0;
            buf_rd_ptr <= 0;
        end else if (de_in) begin
            if (h_count == H_ACTIVE - 1) begin
                h_count <= 0;
                if (v_count == V_ACTIVE - 1) begin
                    v_count <= 0;
                end else begin
                    v_count <= v_count + 1;
                    // 换行时更新缓冲器指针
                    buf_wr_ptr <= (buf_wr_ptr + 1) % 3;
                    buf_rd_ptr <= (buf_rd_ptr + 1) % 3;
                end
            end else begin
                h_count <= h_count + 1;
            end
        end
        
        // 场同步复位计数器
        if (vsync_in && !vsync_d1) begin
            h_count <= 0;
            v_count <= 0;
            buf_wr_ptr <= 0;
            buf_rd_ptr <= 1;
        end
    end

    // 行缓冲器写入
    always @(posedge clk) begin
        if (!rst_n) begin
            // 已在initial块中初始化
        end else if (de_in) begin
            case (buf_wr_ptr)
                2'd0: line_buffer_0[h_count] <= pixel_in;
                2'd1: line_buffer_1[h_count] <= pixel_in;
                2'd2: line_buffer_2[h_count] <= pixel_in;
            endcase
        end
    end

    // 构建3x3窗口
    always @(posedge clk) begin
        if (!rst_n) begin
            window_valid <= 0;
        end else if (de_d1) begin
            // 确保窗口在有效图像区域内
            if (h_count >= 1 && h_count < H_ACTIVE-1 && v_count >= 1 && v_count < V_ACTIVE-1) begin
                // 计算三行索引
                prev_line = (buf_rd_ptr + 2) % 3;  // 上一行
                curr_line = buf_rd_ptr;            // 当前行
                next_line = (buf_rd_ptr + 1) % 3;  // 下一行
                
                // 上一行
                case (prev_line)
                    2'd0: begin
                        window[0] <= line_buffer_0[h_count-1];  // 左上
                        window[1] <= line_buffer_0[h_count];    // 中上
                        window[2] <= line_buffer_0[h_count+1];  // 右上
                    end
                    2'd1: begin
                        window[0] <= line_buffer_1[h_count-1];
                        window[1] <= line_buffer_1[h_count];
                        window[2] <= line_buffer_1[h_count+1];
                    end
                    2'd2: begin
                        window[0] <= line_buffer_2[h_count-1];
                        window[1] <= line_buffer_2[h_count];
                        window[2] <= line_buffer_2[h_count+1];
                    end
                endcase
                
                // 当前行
                case (curr_line)
                    2'd0: begin
                        window[3] <= line_buffer_0[h_count-1];  // 左中
                        window[4] <= line_buffer_0[h_count];    // 中心
                        window[5] <= line_buffer_0[h_count+1];  // 右中
                    end
                    2'd1: begin
                        window[3] <= line_buffer_1[h_count-1];
                        window[4] <= line_buffer_1[h_count];
                        window[5] <= line_buffer_1[h_count+1];
                    end
                    2'd2: begin
                        window[3] <= line_buffer_2[h_count-1];
                        window[4] <= line_buffer_2[h_count];
                        window[5] <= line_buffer_2[h_count+1];
                    end
                endcase
                
                // 下一行
                case (next_line)
                    2'd0: begin
                        window[6] <= line_buffer_0[h_count-1];  // 左下
                        window[7] <= line_buffer_0[h_count];    // 下中
                        window[8] <= line_buffer_0[h_count+1];  // 右下
                    end
                    2'd1: begin
                        window[6] <= line_buffer_1[h_count-1];
                        window[7] <= line_buffer_1[h_count];
                        window[8] <= line_buffer_1[h_count+1];
                    end
                    2'd2: begin
                        window[6] <= line_buffer_2[h_count-1];
                        window[7] <= line_buffer_2[h_count];
                        window[8] <= line_buffer_2[h_count+1];
                    end
                endcase
                
                window_valid <= 1;
            end else begin
                window_valid <= 0;
            end
        end else begin
            window_valid <= 0;
        end
    end

    // Sobel梯度计算
    always @(posedge clk) begin
        if (!rst_n) begin
            Gx_sum <= 0;
            Gy_sum <= 0;
            abs_Gx <= 0;
            abs_Gy <= 0;
            gradient_mag <= 0;
            edge_result <= 0;
            grad_x <= 0;
            grad_y <= 0;
        end else if (window_valid) begin
            // 计算Gx和Gy梯度
            Gx_sum <= (Gx[0] * $signed({1'b0, window[0]})) + 
                      (Gx[1] * $signed({1'b0, window[1]})) + 
                      (Gx[2] * $signed({1'b0, window[2]})) +
                      (Gx[3] * $signed({1'b0, window[3]})) + 
                      (Gx[4] * $signed({1'b0, window[4]})) + 
                      (Gx[5] * $signed({1'b0, window[5]})) +
                      (Gx[6] * $signed({1'b0, window[6]})) + 
                      (Gx[7] * $signed({1'b0, window[7]})) + 
                      (Gx[8] * $signed({1'b0, window[8]}));
            
            Gy_sum <= (Gy[0] * $signed({1'b0, window[0]})) + 
                      (Gy[1] * $signed({1'b0, window[1]})) + 
                      (Gy[2] * $signed({1'b0, window[2]})) +
                      (Gy[3] * $signed({1'b0, window[3]})) + 
                      (Gy[4] * $signed({1'b0, window[4]})) + 
                      (Gy[5] * $signed({1'b0, window[5]})) +
                      (Gy[6] * $signed({1'b0, window[6]})) + 
                      (Gy[7] * $signed({1'b0, window[7]})) + 
                      (Gy[8] * $signed({1'b0, window[8]}));

            // 输出原始梯度值（扩展到16位）供harris模块使用
            grad_x <= {{3{Gx_sum[18]}}, Gx_sum[14:0]}; // 符号扩展到16位
            grad_y <= {{3{Gy_sum[18]}}, Gy_sum[14:0]}; // 符号扩展到16位

            // 计算绝对值
            abs_Gx <= (Gx_sum > 0) ? Gx_sum : -Gx_sum;
            abs_Gy <= (Gy_sum > 0) ? Gy_sum : -Gy_sum;
            
            // 计算梯度幅度（简化的绝对值和）
            gradient_mag <= abs_Gx + abs_Gy;
            
            // 梯度幅度映射到8位输出
            if (gradient_mag > 600)  // 强边缘
                edge_result <= 8'hFF;
            else if (gradient_mag > 300)  // 中等边缘
                edge_result <= 8'hA0;
            else if (gradient_mag > 150)  // 弱边缘
                edge_result <= 8'h60;
            else  // 无边缘
                edge_result <= 8'h00;
        end else begin
            edge_result <= 0;
            grad_x <= 0;
            grad_y <= 0;
        end
    end

    // 输出处理后的数据和同步信号
    always @(posedge clk) begin
        if (!rst_n) begin
            hsync_out <= 0;
            vsync_out <= 0;
            de_out <= 0;
            pixel_out <= 0;
        end else begin
            // 传递同步信号（考虑处理延迟）
            hsync_out <= hsync_d3;
            vsync_out <= vsync_d3;
            de_out <= de_d3;
            
            // 输出边缘检测结果
            if (de_d3 && window_valid)
                pixel_out <= edge_result;
            else
                pixel_out <= 0;  // 边界区域输出黑色
        end
    end

    // 调试信号
    wire [10:0] debug_h_count = h_count;
    wire [9:0] debug_v_count = v_count;

endmodule