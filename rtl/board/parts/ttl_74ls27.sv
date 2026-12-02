// Copyright (c) 2026 Jamie Blanks

// 74LS27 triple 3-input NOR. Section 1 has its C input and output on pins 13
// and 12, so c_i and y_o start at section 2's pins.

module ttl_74ls27 (
	input  logic [3:1] a_i,     // 1, 3, 9
	input  logic [3:1] b_i,     // 2, 4, 10
	input  logic [3:1] c_i,     // 13, 5, 11
	output logic [3:1] y_o      // 12, 6, 8
);
	assign y_o = ~(a_i | b_i | c_i);
endmodule
