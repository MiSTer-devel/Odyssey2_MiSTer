// Copyright (c) 2026 Jamie Blanks

// 7407 hex open-collector buffer: a low input pulls the output low, a high
// input lets it float.

module ttl_7407 (
	input  logic [6:1] a_i,     // 1, 3, 5, 9, 11, 13
	output logic [6:1] y_o,     // 2, 4, 6, 8, 10, 12
	output logic [6:1] y_oe
);
	assign y_o  = 6'b000000;
	assign y_oe = ~a_i;
endmodule
