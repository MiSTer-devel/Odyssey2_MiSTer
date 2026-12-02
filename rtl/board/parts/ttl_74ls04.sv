// Copyright (c) 2026 Jamie Blanks

// 74LS04 hex inverter. The 74PC04 uses this module.

module ttl_74ls04 (
	input  logic [6:1] a_i,     // 1, 3, 5, 9, 11, 13
	output logic [6:1] y_o      // 2, 4, 6, 8, 10, 12
);
	assign y_o = ~a_i;
endmodule
