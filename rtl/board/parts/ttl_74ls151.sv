// Copyright (c) 2026 Jamie Blanks

// 74LS151 8-to-1 multiplexer. Y is the input numbered {C,B,A} and W its
// complement; G high forces Y low and W high.

module ttl_74ls151 (
	input  logic [7:0] d_i,     // 4 D0, 3, 2, 1, 15, 14, 13, 12 D7
	output logic       y_o,     // 5
	output logic       w_o,     // 6
	input  logic       g_n_i,   // 7
	input  logic       c_i,     // 9
	input  logic       b_i,     // 10
	input  logic       a_i      // 11
);
	assign y_o = ~g_n_i & d_i[{c_i, b_i, a_i}];
	assign w_o = ~y_o;
endmodule
