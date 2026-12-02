// Copyright (c) 2026 Jamie Blanks

// 74LS156 dual 2-to-4 decoder with open-collector outputs. Both sections
// share the B,A address. Section 1 is enabled by G1 low and C1 high, section
// 2 by G2 and C2 both low. The selected output pulls low; the rest float.

module ttl_74ls156 (
	input  logic       c1_i,    // 1
	input  logic       g1_n_i,  // 2
	input  logic       b_i,     // 3
	output logic [3:0] y1_n_o,  // 7 1Y0, 6, 5, 4 1Y3
	output logic [3:0] y1_n_oe,
	output logic [3:0] y2_n_o,  // 9 2Y0, 10, 11, 12 2Y3
	output logic [3:0] y2_n_oe,
	input  logic       a_i,     // 13
	input  logic       g2_n_i,  // 14
	input  logic       c2_n_i   // 15
);
	logic [3:0] sel;

	assign sel     = 4'b0001 << {b_i, a_i};
	assign y1_n_o  = 4'b0000;
	assign y2_n_o  = 4'b0000;
	assign y1_n_oe = (!g1_n_i && c1_i) ? sel : 4'b0000;
	assign y2_n_oe = (!g2_n_i && !c2_n_i) ? sel : 4'b0000;
endmodule
