`timescale 1ns / 1ps

module multer64 (
    input aclr,
    input clken,
    input clock,
    input signed [31:0] dataa,
    input signed [31:0] datab,
    output signed [63:0] result
);

    reg signed [63:0] result_reg;
    
    always @(posedge clock or posedge aclr) begin
        if (aclr)
            result_reg <= 64'd0;
        else if (clken)
            result_reg <= dataa * datab;
    end
    
    assign result = result_reg;
    
endmodule