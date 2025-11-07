module buffer_sync(
    input wire clk,
    input wire rst_n,
    input wire pixel_valid,
    input wire signed [31:0] response,
    input wire vsync_in,
    input wire href_in,
    output reg signed [31:0] response_out,
    output reg vsync_out,
    output reg href_out,
    output reg pixel_valid_out
);

    reg signed [31:0] response_d1;
    reg vsync_d1;
    reg href_d1;
    reg pixel_valid_d1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            response_d1 <= 0;
            vsync_d1 <= 0;
            href_d1 <= 0;
            pixel_valid_d1 <= 0;
        end else begin
            response_d1 <= response;
            vsync_d1 <= vsync_in;
            href_d1 <= href_in;
            pixel_valid_d1 <= pixel_valid;

            // 将上一个时钟周期的结果输出
            response_out <= response_d1;
            vsync_out <= vsync_d1;
            href_out <= href_d1;
            pixel_valid_out <= pixel_valid_d1;
        end
    end
endmodule
