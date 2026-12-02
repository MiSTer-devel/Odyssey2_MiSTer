// Copyright (c) 2026 Jamie Blanks

// 74LS368 hex 3-state inverter. G1 enables sections 1-4, G2 sections 5-6.

module ttl_74ls368 (
	input  logic [2:1] g_n_i,   // 1, 15
	input  logic [6:1] a_i,     // 2, 4, 6, 10, 12, 14
	output logic [6:1] y_o,     // 3, 5, 7, 9, 11, 13
	output logic [6:1] y_oe
);
	assign y_o  = ~a_i;
	assign y_oe = {{2{~g_n_i[2]}}, {4{~g_n_i[1]}}};
endmodule
