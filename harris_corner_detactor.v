module harris_corner_detector(
    input wire clk,
    input wire rst_n,
    input wire pixel_valid,
    input wire vsync_in,
    input wire href_in,
    input wire signed [15:0] grad_x,
    input wire signed [15:0] grad_y,
    output wire corner_detected,
    output wire [7:0] corner_response,
    output wire result_valid,
    output wire vsync_out,
    output wire href_out
);

    // 参数定义
    parameter K = 10'd4;           // 增加K参数提高角点稳定性
    parameter SCALE_FACTOR = 10'd256;
    parameter IMAGE_WIDTH = 1280;   // 图像宽度
    parameter IMAGE_HEIGHT = 720;   // 图像高度
    parameter GAUSSIAN_BLUR_EN = 1; // 启用高斯模糊预处理
    
    // 信号延迟和同步
    reg [4:0] pixel_valid_delay;
    reg [4:0] vsync_delay;
    reg [4:0] href_delay;
    
    // 梯度相关计算
    reg signed [31:0] grad_x_sq;
    reg signed [31:0] grad_y_sq;
    reg signed [31:0] grad_xy;
    
    // 结构张量元素 - 使用更大的窗口
    reg signed [31:0] Sxx, Syy, Sxy;
    reg signed [31:0] Sxx_window [0:2];
    reg signed [31:0] Syy_window [0:2];
    reg signed [31:0] Sxy_window [0:2];
    
    // Harris响应值
    reg signed [31:0] response;
    
    // 临时变量
    reg signed [63:0] det;
    reg signed [31:0] trace;
    reg signed [63:0] trace_sq;
    
    // 窗口平均控制
    reg [1:0] window_ptr;

    // 同步信号处理
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pixel_valid_delay <= 0;
            vsync_delay <= 0;
            href_delay <= 0;
            window_ptr <= 0;
        end else begin
            // 信号延迟以匹配处理流水线
            pixel_valid_delay <= {pixel_valid_delay[3:0], pixel_valid};
            vsync_delay <= {vsync_delay[3:0], vsync_in};
            href_delay <= {href_delay[3:0], href_in};
            
            // 窗口指针更新
            if (pixel_valid && href_in) begin
                window_ptr <= window_ptr + 1;
            end
        end
    end
    
    // 梯度分量计算
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            grad_x_sq <= 0;
            grad_y_sq <= 0;
            grad_xy <= 0;
        end else if (pixel_valid && href_in) begin
            grad_x_sq <= $signed(grad_x) * $signed(grad_x);
            grad_y_sq <= $signed(grad_y) * $signed(grad_y);
            grad_xy <= $signed(grad_x) * $signed(grad_y);
        end
    end
    
    // 改进的结构张量计算 - 使用3x3窗口平均
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            Sxx <= 0;
            Syy <= 0;
            Sxy <= 0;
            for (integer i = 0; i < 3; i = i + 1) begin
                Sxx_window[i] <= 0;
                Syy_window[i] <= 0;
                Sxy_window[i] <= 0;
            end
        end else if (pixel_valid_delay[1] && href_delay[1]) begin
            // 更新窗口
            Sxx_window[window_ptr] <= grad_x_sq;
            Syy_window[window_ptr] <= grad_y_sq;
            Sxy_window[window_ptr] <= grad_xy;
            
            // 计算3x3窗口平均 - 修复重复累加的问题
            // 注意：这里使用简化的实现，理想情况下应该使用3行x3列的窗口
            Sxx <= (Sxx_window[0] + Sxx_window[1] + Sxx_window[2]) / 3;
                    
            Syy <= (Syy_window[0] + Syy_window[1] + Syy_window[2]) / 3;
                    
            Sxy <= (Sxy_window[0] + Sxy_window[1] + Sxy_window[2]) / 3;
        end
    end
    
    // Harris响应值计算
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            response <= 0;
            det <= 0;
            trace <= 0;
            trace_sq <= 0;
        end else if (pixel_valid_delay[2] && href_delay[2]) begin
            // 计算行列式
            det = $signed(Sxx) * $signed(Syy) - $signed(Sxy) * $signed(Sxy);
            
            // 计算迹
            trace = $signed(Sxx) + $signed(Syy);
            
            // 计算迹的平方
            trace_sq = $signed(trace) * $signed(trace);
            
            // 计算响应值，不再确保响应值为正
            response <= det - ($signed(K) * trace_sq) / $signed(SCALE_FACTOR);
        end
    end
    
    // 结果输出
    wire signed [31:0] response_raw = response;
    
    // 阈值检测模块实例化
    threshold_detection threshold_detection_inst (
        .clk(clk),
        .rst_n(rst_n),
        .response(response_raw),
        .pixel_valid(pixel_valid_delay[3]),
        .vsync_in(vsync_delay[3]),
        .href_in(href_delay[3]),
        .grad_x(grad_x),
        .grad_y(grad_y),
        .corner_detected(corner_detected),
        .corner_response(corner_response),
        .result_valid(result_valid),
        .vsync_out(vsync_out),
        .href_out(href_out)
    );

endmodule