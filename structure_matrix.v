module structure_matrix(
    input wire clk,
    input wire rst_n,
    input wire [15:0] grad_x,
    input wire [15:0] grad_y,
    input wire pixel_valid,
    input wire vsync_in,
    input wire href_in,
    output reg [31:0] sum_x2,
    output reg [31:0] sum_xy,
    output reg [31:0] sum_y2,
    output reg signed [31:0] o_Ix2,
    output reg signed [31:0] o_Iy2,
    output reg signed [31:0] o_Ixy
);

    reg signed [15:0] grad_x_signed, grad_y_signed;
    reg [31:0] Ix2_temp, Iy2_temp, Ixy_temp;
    reg pixel_valid_d1, pixel_valid_d2;
    reg href_d1, vsync_d1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sum_x2 <= 0;
            sum_xy <= 0;
            sum_y2 <= 0;
            Ix2_temp <= 0;
            Iy2_temp <= 0;
            Ixy_temp <= 0;
            o_Ix2 <= 0;
            o_Iy2 <= 0;
            o_Ixy <= 0;
            pixel_valid_d1 <= 0;
            pixel_valid_d2 <= 0;
            href_d1 <= 0;
            vsync_d1 <= 0;
            grad_x_signed <= 0;
            grad_y_signed <= 0;
        end else begin
            pixel_valid_d1 <= pixel_valid;
            pixel_valid_d2 <= pixel_valid_d1;
            href_d1 <= href_in;
            vsync_d1 <= vsync_in;
            
            grad_x_signed <= $signed(grad_x);
            grad_y_signed <= $signed(grad_y);
            
            if (pixel_valid_d1 && href_d1) begin
                Ix2_temp <= grad_x_signed * grad_x_signed;
                Iy2_temp <= grad_y_signed * grad_y_signed;
                Ixy_temp <= grad_x_signed * grad_y_signed;
                
                sum_x2 <= Ix2_temp;
                sum_y2 <= Iy2_temp;
                sum_xy <= Ixy_temp;
                
                o_Ix2 <= Ix2_temp;
                o_Iy2 <= Iy2_temp;
                o_Ixy <= Ixy_temp;
            end else if (!href_d1) begin
                sum_x2 <= 0;
                sum_xy <= 0;
                sum_y2 <= 0;
                o_Ix2 <= 0;
                o_Iy2 <= 0;
                o_Ixy <= 0;
            end
        end
    end
endmodule
