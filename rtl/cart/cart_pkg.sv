// Copyright (c) 2026 Jamie Blanks

// Cartridge board types and the ROM socket every board wires up.

package cart_pkg;

	// The board in the slot. o2_load picks one per file. On the OSD input,
	// CART_NONE means "detect".
	typedef enum logic [3:0] {
		CART_NONE   = 4'd0,  // empty slot
		CART_STD    = 4'd1,  // Philips 2K, 4K (P10) and 8K (P10, P11)
		CART_XROM   = 4'd2,  // Videopac 31 and 40
		CART_RALLY  = 4'd3,  // Videopac+ 55, 58, 59, 60 bank latch
		CART_3K     = 4'd4,  // KTAA and other 3K-bank boards
		CART_TEST   = 4'd5,  // G7000 service test
		CART_TESTPL = 4'd6,  // Videopac+ service test
		CART_C7010  = 4'd7,  // chess module; its cart ROM alone reads as CART_STD
		CART_C7420  = 4'd8,  // home computer; its cart ROM alone reads as CART_STD
		CART_SID    = 4'd9   // Sid the Spellbinder: standard 4K plus a speech ROM on the Voice bus
	} cart_type_e;

	// Pins of the slot's ROM socket (27128 pinout). A board that fits a
	// smaller chip leaves the top lines to the slot, which grounds them.
	typedef struct packed {
		logic [13:0] a;      // A0-A13
		logic        ce_n;
		logic        oe_n;
	} cart_rom_pins_t;

endpackage
