// Copyright (c) 2026 Jamie Blanks

// 74LS365 hex 3-state buffer. All six drive only while G1 and G2 are both
// low.

module ttl_74ls365 (
	input  logic       g1_n_i,  // 1
	input  logic [6:1] a_i,     // 2, 4, 6, 10, 12, 14
	output logic [6:1] y_o,     // 3, 5, 7, 9, 11, 13
	output logic       y_oe,
	input  logic       g2_n_i   // 15
);
	assign y_o  = a_i;
	assign y_oe = ~g1_n_i & ~g2_n_i;
endmodule
