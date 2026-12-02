// Copyright (c) 2026 Jamie Blanks

// 74LS138 3-to-8 decoder. With G1 high and both G2 low, the output numbered
// {C,B,A} goes low; otherwise all outputs are high. The 74PC138 uses this
// module.

module ttl_74ls138 (
	input  logic       a_i,     // 1
	input  logic       b_i,     // 2
	input  logic       c_i,     // 3
	input  logic       g2a_n_i, // 4
	input  logic       g2b_n_i, // 5
	input  logic       g1_i,    // 6
	output logic [7:0] y_n_o    // 15 Y0 ... 9 Y6, 7 Y7
);
	logic enable;

	assign enable = g1_i & ~g2a_n_i & ~g2b_n_i;
	assign y_n_o  = ~({7'd0, enable} << {c_i, b_i, a_i});
endmodule
