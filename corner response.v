module corner_response(
    input wire clk,
    input wire rst_n,
    input wire [31:0] sum_x2,
    input wire [31:0] sum_xy,
    input wire [31:0] sum_y2,
    input wire pixel_valid,
    input wire vsync_in,
    input wire href_in,
    output reg [31:0] response,
    output reg signed [31:0] o_det,
    output reg signed [31:0] o_trace,
    output reg signed [31:0] o_R
);

    parameter K = 32'h000004CC; // 调整为0.03，减少边缘响应
    parameter MIN_EIGEN_THRESHOLD = 32'h00010000; // 最小特征值阈值
    
    reg signed [31:0] sum_x2_signed, sum_y2_signed, sum_xy_signed;
    reg signed [63:0] det_temp, trace_sq_temp, k_trace_sq_temp;
    reg signed [31:0] det, trace, trace_sq, k_trace_sq;
    reg pixel_valid_d1, pixel_valid_d2;
    reg href_d1, vsync_d1;
    
    // 新增：特征值计算相关
    reg signed [63:0] eigen_temp1, eigen_temp2;
    reg signed [31:0] min_eigen;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            det <= 0;
            trace <= 0;
            trace_sq <= 0;
            k_trace_sq <= 0;
            response <= 0;
            o_det <= 0;
            o_trace <= 0;
            o_R <= 0;
            pixel_valid_d1 <= 0;
            pixel_valid_d2 <= 0;
            href_d1 <= 0;
            vsync_d1 <= 0;
            sum_x2_signed <= 0;
            sum_y2_signed <= 0;
            sum_xy_signed <= 0;
            min_eigen <= 0;
        end else begin
            pixel_valid_d1 <= pixel_valid;
            pixel_valid_d2 <= pixel_valid_d1;
            href_d1 <= href_in;
            vsync_d1 <= vsync_in;
            
            sum_x2_signed <= $signed(sum_x2);
            sum_y2_signed <= $signed(sum_y2);
            sum_xy_signed <= $signed(sum_xy);
            
            if (pixel_valid_d1 && href_d1) begin
                // 计算行列式
                det_temp <= (sum_x2_signed * sum_y2_signed) - (sum_xy_signed * sum_xy_signed);
                det <= det_temp[31:0];
                
                // 计算迹
                trace <= sum_x2_signed + sum_y2_signed;
                
                // 计算迹的平方
                trace_sq_temp <= trace * trace;
                trace_sq <= trace_sq_temp[31:0];
                
                // 计算 k * trace^2
                k_trace_sq_temp <= $signed(K) * trace_sq;
                k_trace_sq <= k_trace_sq_temp[47:16];
                
                // 改进的响应计算：增加最小特征值检查
                // 计算最小特征值的近似值
                eigen_temp1 <= (trace * trace) >> 2;
                eigen_temp2 <= eigen_temp1 - det_temp;
                if (eigen_temp2 > 0) begin
                    min_eigen <= (trace >> 1) - eigen_temp2[31:0];
                end else begin
                    min_eigen <= 0;
                end
                
                // 只有当最小特征值超过阈值时才认为是有效角点
                if (min_eigen > MIN_EIGEN_THRESHOLD) begin
                    response <= det - k_trace_sq;
                    o_R <= det - k_trace_sq;
                end else begin
                    response <= 0;
                    o_R <= 0;
                end
                
                o_det <= det;
                o_trace <= trace;
            end else if (!href_d1) begin
                response <= 0;
                o_det <= 0;
                o_trace <= 0;
                o_R <= 0;
            end
        end
    end
endmodule