// Copyright (c) 2026 Jamie Blanks

// 74LS20 dual 4-input NAND.

module ttl_74ls20 (
	input  logic [2:1] a_i,     // 1, 9
	input  logic [2:1] b_i,     // 2, 10
	input  logic [2:1] c_i,     // 4, 12
	input  logic [2:1] d_i,     // 5, 13
	output logic [2:1] y_o      // 6, 8
);
	assign y_o = ~(a_i & b_i & c_i & d_i);
endmodule
