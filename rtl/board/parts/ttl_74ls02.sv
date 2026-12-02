// Copyright (c) 2026 Jamie Blanks

// 74LS02 quad 2-input NOR. Output 1Y is pin 1, so y_o comes first.

module ttl_74ls02 (
	output logic [4:1] y_o,     // 1, 4, 10, 13
	input  logic [4:1] a_i,     // 2, 5, 8, 11
	input  logic [4:1] b_i      // 3, 6, 9, 12
);
	assign y_o = ~(a_i | b_i);
endmodule
