// Copyright (c) 2026 Jamie Blanks

// 74LS32 quad 2-input OR. The 74PC32 uses this module.

module ttl_74ls32 (
	input  logic [4:1] a_i,     // 1, 4, 9, 12
	input  logic [4:1] b_i,     // 2, 5, 10, 13
	output logic [4:1] y_o      // 3, 6, 8, 11
);
	assign y_o = a_i | b_i;
endmodule
