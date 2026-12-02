// Copyright (c) 2026 Jamie Blanks

// 74LS125 quad 3-state buffer, each section enabled by its own low G.

module ttl_74ls125 (
	input  logic [4:1] g_n_i,   // 1, 4, 10, 13
	input  logic [4:1] a_i,     // 2, 5, 9, 12
	output logic [4:1] y_o,     // 3, 6, 8, 11
	output logic [4:1] y_oe
);
	assign y_o  = a_i;
	assign y_oe = ~g_n_i;
endmodule
