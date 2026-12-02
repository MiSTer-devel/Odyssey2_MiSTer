// Copyright (c) 2026 Jamie Blanks

// Philips standard cartridge: one 2K ROM, a 2732 (4K) or a 2764 (8K).
//
//   ROM A0-A9 = A0-A9    ROM A10 = A11 (pin 14)
//   ROM A11   = P10      ROM A12 = P11
//   CE# = GND            OE# = PSEN#
//
// Console A10 (pin 10) is not connected, so 0x800-0xBFF and 0xC00-0xFFF
// read the same bytes. Each P10/P11 value is a 2K bank, and the boot bank
// is the last one because port 1 resets high.

module cart_std
	import o2_pkg::*, cart_pkg::*;
(
	/* verilator lint_off UNUSEDSIGNAL */
	input  o2_cart_down_t  down_i,
	/* verilator lint_on UNUSEDSIGNAL */
	output cart_rom_pins_t rom_o
);
	assign rom_o.a    = {1'b0, down_i.p11, down_i.p10, down_i.a[11], down_i.a[9:0]};
	assign rom_o.ce_n = 1'b0;
	assign rom_o.oe_n = down_i.psen_n;
endmodule
