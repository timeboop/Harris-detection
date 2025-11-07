module threshold_detection(
    input wire clk,
    input wire rst_n,
    input wire signed [31:0] response,
    input wire pixel_valid,
    input wire vsync_in,
    input wire href_in,
    input wire signed [15:0] grad_x,
    input wire signed [15:0] grad_y,
    output reg corner_detected,
    output reg [7:0] corner_response,
    output reg result_valid,
    output reg vsync_out,
    output reg href_out
);

    // 参数设置 - 调整为更稳定的角点检测参数
    parameter RESPONSE_THRESHOLD = 32'h00060000; // 稍微降低阈值但保持足够高
    parameter GRAD_THRESHOLD = 16'h0018;        // 提高梯度阈值减少噪声影响
    parameter IMAGE_WIDTH = 1280;               // 图像宽度
    parameter NMS_WINDOW = 7;                   // 增大非极大值抑制窗口提高稳定性
    parameter EDGE_SUPPRESSION_FACTOR = 6;      // 增加边缘抑制因子
    parameter STABILITY_THRESHOLD = 2;          // 稳定性检查帧数
    parameter HYSTERESIS_FACTOR = 3;            // 滞后阈值因子
    
    // 寄存器声明
    reg [3:0] valid_delay;           // 有效信号延迟链
    reg [1:0] vsync_delay, href_delay;  // 同步信号延迟链
    
    // 用于非极大值抑制的移位寄存器 - 更大的邻域
    reg signed [31:0] response_line[6:0];  // 当前行7个像素的响应值
    
    // 角点历史稳定性检查 - 使用双缓冲机制存储上一帧的角点状态
    // 这样只需要一个完整的行缓冲区，而不是每个像素存储多个历史位
    reg prev_corner_detected;         // 上一帧对应位置的角点状态
    reg prev_corner_detected_valid;   // 上一帧状态是否有效
    
    // 控制信号
    reg [10:0] pixel_count;         // 像素计数器
    reg row_change;                 // 行变化标志
    reg is_border_pixel;            // 边界像素标志
    reg is_local_max;               // 局部最大值标志
    reg corner_stable;              // 角点稳定性标志
    
    // 响应值平滑相关
    reg signed [31:0] response_smoothed; // 平滑后的响应值
    reg frame_count;                // 帧计数器，用于交替更新历史数据
    
    // 梯度相关
    reg [15:0] grad_magnitude;      // 梯度幅值
    reg grad_above_threshold;       // 梯度超过阈值标志
    
    // 角点特异性判断 - 新增判断逻辑
    reg is_corner_like;             // 是否为角点而非边缘
    reg [31:0] grad_x_sq, grad_y_sq; // 梯度平方
    reg both_dirs_have_gradient;    // 两个方向都有梯度标志
    reg gradient_ratio_check;       // 梯度比例检查标志
    reg corner_quality_check;       // 角点质量检查
    
    // 行缓冲控制
    reg [1:0] line_buffer_pointer;
    reg buffer_initialized;
    
    // 延迟输入信号
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            valid_delay <= 0;
            vsync_delay <= 0;
            href_delay <= 0;
            pixel_count <= 0;
            row_change <= 0;
            buffer_initialized <= 0;
            line_buffer_pointer <= 0;
        end else begin
            // 有效信号延迟
            valid_delay <= {valid_delay[2:0], pixel_valid};
            
            // 同步信号延迟
            vsync_delay <= {vsync_delay[0], vsync_in};
            href_delay <= {href_delay[0], href_in};
            
            // 行变化检测
            row_change <= (href_in == 1'b1) && (href_delay[0] == 1'b0);
            
            // 像素计数
            if (row_change) begin
                pixel_count <= 0;
                if (buffer_initialized) begin
                    line_buffer_pointer <= line_buffer_pointer + 1;
                end else begin
                    buffer_initialized <= 1;
                end
            end else if (pixel_valid && href_in) begin
                if (pixel_count < IMAGE_WIDTH - 1) begin
                    pixel_count <= pixel_count + 1'b1;
                end
            end
            
            // 边界像素标志 - 扩大边界排除区域
            is_border_pixel <= (pixel_count < NMS_WINDOW/2) || 
                              (pixel_count >= IMAGE_WIDTH - NMS_WINDOW/2);
        end
    end
    
    // 梯度处理和响应值分析
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            grad_magnitude <= 0;
            grad_above_threshold <= 0;
            grad_x_sq <= 0;
            grad_y_sq <= 0;
        end else if (pixel_valid && href_in) begin
            // 计算梯度幅值的平方和
            grad_x_sq <= grad_x * grad_x;
            grad_y_sq <= grad_y * grad_y;
            grad_magnitude <= grad_x_sq[15:0] + grad_y_sq[15:0];
            
            grad_above_threshold <= (grad_magnitude > (GRAD_THRESHOLD * GRAD_THRESHOLD));
        end
    end
    
    // 响应值平滑处理
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            response_smoothed <= 0;
            frame_count <= 0;
        end else if (pixel_valid && href_in) begin
            // 简单的移动平均平滑
            response_smoothed <= (response * 3 + response_smoothed) / 4;
        end else if (vsync_in) begin
            frame_count <= ~frame_count;
        end
    end
    
    // 非极大值抑制和行缓冲管理
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (integer i = 0; i < 7; i = i + 1) begin
                response_line[i] <= 0;
            end
            is_local_max <= 0;
            both_dirs_have_gradient <= 0;
            gradient_ratio_check <= 0;
            corner_quality_check <= 0;
            is_corner_like <= 0;
            corner_stable <= 0;
            prev_corner_detected <= 0;
            prev_corner_detected_valid <= 0;
        end else if (pixel_valid && href_in) begin
            // 更新当前行移位寄存器
            for (integer i = 0; i < 6; i = i + 1) begin
                response_line[i] <= response_line[i + 1];
            end
            response_line[6] <= response_smoothed; // 使用平滑后的响应值
            
            // 角点特异性判断 - 更严格的逻辑
            // 1. 两个方向都要有显著的梯度
            both_dirs_have_gradient <= (grad_x_sq > (GRAD_THRESHOLD * GRAD_THRESHOLD / 4)) && 
                                      (grad_y_sq > (GRAD_THRESHOLD * GRAD_THRESHOLD / 4));
            
            // 存储当前帧的角点状态用于下一帧稳定性检查
            if (valid_delay[3] && href_delay[1]) begin
                prev_corner_detected <= corner_detected;
                prev_corner_detected_valid <= 1;
            end else begin
                prev_corner_detected_valid <= 0;
            end
            
            // 2. 梯度比例检查 - 避免边缘响应
            // 真正的角点应该在两个方向都有相当的梯度
            gradient_ratio_check <= ((grad_x_sq * EDGE_SUPPRESSION_FACTOR) > grad_y_sq) && 
                                  ((grad_y_sq * EDGE_SUPPRESSION_FACTOR) > grad_x_sq);
            
            // 3. 角点质量检查 - 响应值应该足够显著
            corner_quality_check <= (response_smoothed > (RESPONSE_THRESHOLD >> 1));
            
            // 综合判断
            is_corner_like <= both_dirs_have_gradient && 
                             gradient_ratio_check && 
                             corner_quality_check;
            
            // 改进的非极大值抑制 - 使用更大的窗口
            if (!is_border_pixel && pixel_count >= 3 && pixel_count <= IMAGE_WIDTH - 4) begin
                // 使用7个像素窗口进行非极大值抑制
                is_local_max <= (response_line[3] > response_line[0]) && 
                               (response_line[3] > response_line[1]) && 
                               (response_line[3] > response_line[2]) && 
                               (response_line[3] > response_line[4]) && 
                               (response_line[3] > response_line[5]) && 
                               (response_line[3] > response_line[6]) &&
                               (response_line[3] > (RESPONSE_THRESHOLD));
            end else begin
                is_local_max <= 0;
            end
            
            // 角点稳定性检查 - 查看历史状态
            if (pixel_count < IMAGE_WIDTH) begin
                // 简化的稳定性检查 - 使用上一帧的角点状态作为参考
                // 只有当前帧和上一帧都检测到角点，才认为是稳定角点
                corner_stable <= (is_local_max && is_corner_like && response_line[3] > 0 && 
                                prev_corner_detected_valid && prev_corner_detected);
            end
        end
    end
    
    // 输出控制
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            corner_detected <= 0;
            corner_response <= 0;
            result_valid <= 0;
            vsync_out <= 0;
            href_out <= 0;
        end else begin
            // 同步信号输出
            vsync_out <= vsync_delay[1];
            href_out <= href_delay[1];
            
            // 角点检测结果输出 - 增加稳定性检查
            if (valid_delay[3] && href_delay[1]) begin
                // 综合条件：确保检测到的是真正的、稳定的角点
                // 1. 如果是稳定角点（当前帧和上一帧都检测到），直接保留
                // 2. 如果是新的强响应角点，也予以保留
                // 3. 弱响应的角点会被过滤掉，减少噪声影响
                if (grad_above_threshold && 
                    !is_border_pixel &&
                    (response_line[3] > 0) && // 使用平滑后的响应值进行正负判断
                    ((corner_stable) || 
                     (is_local_max && is_corner_like && response_line[3] > RESPONSE_THRESHOLD))) begin
                    
                    corner_detected <= 1;
                    // 保持角点亮度一致性，避免亮度闪烁
                    corner_response <= 8'hFF; // 统一使用最大亮度输出
                end else begin
                    corner_detected <= 0;
                    corner_response <= 0;
                end
                
                result_valid <= 1;
            end else begin
                corner_detected <= 0;
                corner_response <= 0;
                result_valid <= 0;
            end
        end
    end
endmodule