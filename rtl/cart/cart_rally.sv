// Copyright (c) 2026 Jamie Blanks

// Videopac+ bank-latch cartridge (55, 58, 59, 60, and the bank half of the
// Videopac+ service test cartridge). No drawing of this board is known.
// It is built from the described behaviour: an 8-bit latch, written like
// The Voice by a MOVX write with A7 = 1 and P14 = 0, whose low three bits
// pick a 2K bank while P10 = 0; with P10 = 1 the bank is all ones. The
// decode below copies The Voice's 74LS27.
//
//   A7 ─────────────NOR3──> A7#
//   P14, WR#, A7# ──NOR3──> SEL ──NOR3──> LE#   (rises at the end of the write)
//   DB0-DB7 ──'374 D, clocked by LE#, OC# = P10──> Q1-Q3 ──> ROM A11-A13
//
// With the outputs off, pull-ups hold the bank lines high. ROM A0-A9 =
// A0-A9 and ROM A10 = A11 as on the standard board; CE# = GND, OE# = PSEN#.
// A 12K image (55 and 58: a 4K and an 8K chip) is placed by the loader so
// that latch value b reads socket page b.

module cart_rally
	import o2_pkg::*, cart_pkg::*;
#(
	parameter integer SS_BASE   = 256,
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic           clk,
	/* verilator lint_off UNUSEDSIGNAL */
	input  o2_cart_down_t  down_i,
	/* verilator lint_on UNUSEDSIGNAL */
	output cart_rom_pins_t rom_o,
	input  logic [63:0]    ss_din,
	input  logic [9:0]     ss_addr,
	input  logic           ss_wren,
	input  logic           ss_rst,
	output logic [63:0]    ss_dout
);
	logic [3:1] ls27_y /* verilator split_var */;
	/* verilator lint_off UNUSEDSIGNAL */
	logic [8:1] latch_q;
	/* verilator lint_on UNUSEDSIGNAL */
	logic       latch_oe;
	logic [2:0] bank;

	// Sections: 1 = SEL, 2 = A7#, 3 = LE#.
	ttl_74ls27 u_ls27 (
		.a_i ({ls27_y[1], down_i.a[7], down_i.p14}),
		.b_i ({ls27_y[1], down_i.a[7], down_i.wr_n}),
		.c_i ({ls27_y[1], down_i.a[7], ls27_y[2]}),
		.y_o (ls27_y)
	);

	ttl_74ls374 #(.SS_BASE(SS_BASE), .SAVESTATE(SAVESTATE)) u_latch (
		.clk     (clk),
		.oc_n_i  (down_i.p10),
		.q_o     (latch_q),
		.q_oe    (latch_oe),
		.d_i     (down_i.db),
		.clk_i   (ls27_y[3]),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout)
	);

	assign bank = latch_oe ? latch_q[3:1] : 3'b111;

	assign rom_o.a    = {bank, down_i.a[11], down_i.a[9:0]};
	assign rom_o.ce_n = 1'b0;
	assign rom_o.oe_n = down_i.psen_n;
endmodule
