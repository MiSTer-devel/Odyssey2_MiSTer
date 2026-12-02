// Copyright (c) 2026 Jamie Blanks

// 74LS157 quad 2-to-1 multiplexer. S low picks A, high picks B; G high
// forces every output low.

module ttl_74ls157 (
	input  logic       s_i,     // 1
	input  logic [4:1] a_i,     // 2, 5, 11, 14
	input  logic [4:1] b_i,     // 3, 6, 10, 13
	output logic [4:1] y_o,     // 4, 7, 9, 12
	input  logic       g_n_i    // 15
);
	assign y_o = g_n_i ? 4'b0000 : (s_i ? b_i : a_i);
endmodule
