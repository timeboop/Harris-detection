module gaussian_filter (
    input clk,
    input rst_n,
    input valid_in, // 输入有效信号
    input [7:0] pixel_in, // 输入像素（假设是8位灰度图像）
    input hsync_in, // 水平同步信号
    input vsync_in, // 垂直同步信号
    output reg valid_out, // 输出有效信号
    output reg [7:0] pixel_out, // 输出像素
    output reg hsync_out, // 水平同步信号输出
    output reg vsync_out // 垂直同步信号输出
);

    // 3x3高斯滤波器归一化权重
    reg [7:0] kernel [0:8];  // 3x3滤波核，假设为灰度图像
    reg [7:0] window [0:8];  // 存储3x3窗口像素值

    // 滤波器系数初始化（完整的高斯核，经过归一化处理）
    initial begin
        kernel[0] = 8'd1; kernel[1] = 8'd2; kernel[2] = 8'd1;
        kernel[3] = 8'd2; kernel[4] = 8'd4; kernel[5] = 8'd2;
        kernel[6] = 8'd1; kernel[7] = 8'd2; kernel[8] = 8'd1;
    end

    // 滤波过程的寄存器和变量
    reg [7:0] pixel_out_buffer;
    reg [15:0] weighted_sum;
    integer i;

    // 状态机控制模块
    always @(posedge clk or negedge rst_n) begin
        if (~rst_n) begin
            // 重置
            valid_out <= 0;
            hsync_out <= 0;
            vsync_out <= 0;
            pixel_out <= 0;
        end else if (valid_in) begin
            // 启动处理过程
            // 滚动3x3窗口
            for (i = 0; i < 8; i = i + 1) begin
                window[i] <= window[i + 1];  // 将窗口中的像素移位
            end
            window[8] <= pixel_in;  // 将新的像素加入窗口

            // 计算加权和
            weighted_sum = 0;
            for (i = 0; i < 9; i = i + 1) begin
                weighted_sum = weighted_sum + (window[i] * kernel[i]);
            end

            // 除以总权重系数（16）
            pixel_out_buffer = weighted_sum >> 4;  // 简单归一化处理

            // 输出结果
            pixel_out <= pixel_out_buffer;
            valid_out <= 1; // 标记有效输出

            // 传递同步信号
            hsync_out <= hsync_in;
            vsync_out <= vsync_in;
        end else begin
            valid_out <= 0;
        end
    end

endmodule
