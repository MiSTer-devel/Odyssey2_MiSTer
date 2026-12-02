// Copyright (c) 2026 Jamie Blanks

// TI TBP24S10 256 x 4 PROM with 3-state outputs, enabled by G1 and G2 both
// low.
//
// The board reads it as plain logic in the same clk, so the 128 bytes live in
// LUTs rather than block RAM, which would add a clk of latency.

module tbp24s10 #(
	parameter ROM_INIT = "rtl/roms/data16.mem"
) (
	input  logic [7:0] a_i,     // 5 A0, 6 A1, 7 A2, 4 A3, 3 A4, 2 A5, 1 A6, 15 A7
	output logic [3:0] q_o,     // 12 Q0, 11 Q1, 10 Q2, 9 Q3
	output logic       q_oe,
	input  logic       g1_n_i,  // 13
	input  logic       g2_n_i   // 14
);
	(* romstyle = "logic" *) logic [3:0] rom [0:255];

	// A blank part reads high at every bit, so words the file leaves out are F.
	initial begin
		for (int i = 0; i < 256; i++)
			rom[i] = 4'hF;
		$readmemh(ROM_INIT, rom);
	end

	assign q_o  = rom[a_i];
	assign q_oe = ~g1_n_i & ~g2_n_i;
endmodule
