// Copyright (c) 2026 Jamie Blanks

// 3K-bank cartridge (KTAA board, Soeren Gust's 12K board, the G7000RAM in
// run mode): one 27C64 or 27C128 with every console address line.
//
//   EPROM A0-A11 = A0-A11 (A10 from pin 10)
//   EPROM A12 = P10      EPROM A13 = P11
//   /CE = GND            /G = PSEN#
//
// Each P10/P11 value is a 4K page of which the console reads 0x400-0xFFF.
// A 27C64 has no A13, so P11 is ignored there.

module cart_3k
	import o2_pkg::*, cart_pkg::*;
(
	/* verilator lint_off UNUSEDSIGNAL */
	input  o2_cart_down_t  down_i,
	/* verilator lint_on UNUSEDSIGNAL */
	output cart_rom_pins_t rom_o
);
	assign rom_o.a    = {down_i.p11, down_i.p10, down_i.a[11:0]};
	assign rom_o.ce_n = 1'b0;
	assign rom_o.oe_n = down_i.psen_n;
endmodule
