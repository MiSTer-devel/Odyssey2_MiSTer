// Copyright (c) 2026 Jamie Blanks

// XROM cartridge (Videopac 31 Musician, 40 4 in 1 Row): one 2732 with all
// twelve address lines from the console and a 74LS00 on its CE#.
//
//   P11, E ──NAND(1,2→3)──┐
//                         └─NAND(4,5→6)── PSEN# on 5
//                                 └─NAND(9,10→8)── CE#
//
//   CE# = ~(~PSEN# | (P11 & E))      OE# = GND      P10 not connected
//
// Fetches read ROM 0x400-0xFFF unbanked. A MOVX read with P11 = 1 reads
// ROM[P23-P20 : A7-A0]. OE# is grounded and E is also high on a gated
// write, so a write with P11 = 1 makes the ROM fight the CPU on DB.

module cart_xrom
	import o2_pkg::*, cart_pkg::*;
(
	/* verilator lint_off UNUSEDSIGNAL */
	input  o2_cart_down_t  down_i,
	/* verilator lint_on UNUSEDSIGNAL */
	output cart_rom_pins_t rom_o
);
	/* verilator lint_off UNUSEDSIGNAL */
	logic [4:1] ls00_y /* verilator split_var */;    // section 4 unused, inputs tied high
	/* verilator lint_on UNUSEDSIGNAL */

	ttl_74ls00 u_ls00 (
		.a_i ({1'b1, ls00_y[2], ls00_y[1], down_i.p11}),
		.b_i ({1'b1, ls00_y[2], down_i.psen_n, down_i.e}),
		.y_o (ls00_y)
	);

	assign rom_o.a    = {2'b00, down_i.a[11:0]};
	assign rom_o.ce_n = ls00_y[3];
	assign rom_o.oe_n = 1'b0;
endmodule
