// Copyright (c) 2026 Jamie Blanks

// C7010 panel A, the chess cartridge: the 2K 8048 program ROM and the gates
// that pick the box's two latches.
//
//   P10, P14 ──IC659a OR──IC657a NAND (pin 2 = +5V)──> SEL
//   SEL, A7  ──IC657b NAND──> A7_SEL#
//   A5, E    ──IC657c NAND──> A5_E#
//   A5_E#, A7_SEL#  ──IC659c OR──> OE#     cable 2: box output latch onto DB
//   A7_SEL#, WR#    ──IC659d OR──> LE      cable 11: box input latch clock
//   P11, GND        ──IC659b OR──> RESET#  cable 1: NSC800 RESET IN
//
// So the 8048 reads the box with MOVX at A7 = A5 = 1 and writes it with MOVX
// at A7 = 1, both with P10 = P14 = 0. E is high on gated writes too, so a
// write with A5 = 1 also turns the output latch onto DB.
//
// DB0-DB7 run straight through the cable (pins 3-10): the box's output latch
// drives the connector from here.

module c7010_cart
	import o2_pkg::*;
#(
	parameter ROM_INIT = "rtl/roms/data10.mem",
	parameter ROM_MIF  = "rtl/roms/data10.mif"
) (
	input  logic          clk,

	/* verilator lint_off UNUSEDSIGNAL */
	input  o2_cart_down_t cart_down_i,     // A10 (pin 10) and T0 are not connected
	/* verilator lint_on UNUSEDSIGNAL */
	output o2_cart_up_t   cart_up_o,

	// Cable to panel B, by pin
	output logic          cbl_reset_n_o,   // 1  RESET#
	output logic          cbl_oe_n_o,      // 2  OE#
	output logic [7:0]    cbl_d_o,         // 3-10 D0-D7, the DB net
	input  logic [7:0]    cbl_d_i,         //      panel B's drive
	input  logic          cbl_d_oe_i,
	output logic          cbl_le_o         // 11 LE
);
	logic       p10_or_p14, sel, a7_sel_n, a5_e_n;
	logic [7:0] rom_q;
	logic       rom_oe;

	/* verilator lint_off UNUSEDSIGNAL */
	logic       ic657_y4;
	/* verilator lint_on UNUSEDSIGNAL */

	// Section d is not drawn; its inputs sit high.
	ttl_74ls00 u_ic657 (
		.a_i ({1'b1, cart_down_i.a[5], sel,             p10_or_p14}),
		.b_i ({1'b1, cart_down_i.e,    cart_down_i.a[7], 1'b1}),
		.y_o ({ic657_y4, a5_e_n, a7_sel_n, sel})
	);

	ttl_74ls32 u_ic659 (
		.a_i ({a7_sel_n,         a5_e_n,   1'b0,            cart_down_i.p10}),
		.b_i ({cart_down_i.wr_n, a7_sel_n, cart_down_i.p11, cart_down_i.p14}),
		.y_o ({cbl_le_o, cbl_oe_n_o, cbl_reset_n_o, p10_or_p14})
	);

	// 2316-type mask ROM. Pin 19 (A10) takes A11 from pin 14; pin 10 is
	// open. CS2 (18) is grounded and CS3 (21) at +5V, so the mask levels are
	// low and high; CS1 (20) is PSEN#, active low.
	rom_23xx #(
		.VARIANT       (2316),
		.CS1_ACTIVE    (0),
		.CS2_ACTIVE    (0),
		.CS3_ACTIVE    (1),
		.MEM_INIT_FILE (ROM_MIF),
		.SIM_INIT_FILE (ROM_INIT)
	) u_ic655 (
		.clk   (clk),
		.a_i   ({2'd0, cart_down_i.a[11], cart_down_i.a[9:0]}),
		.o_o   (rom_q),
		.o_oe  (rom_oe),
		.cs2_i (1'b0),
		.cs1_i (cart_down_i.psen_n),
		.cs3_i (1'b1)
	);

	// The cable's D lines carry the box's drive; pin B is tied to C (ground).
	o2_cart_up_t rom_up, pins_up;

	assign rom_up  = '{db_o: rom_q,   db_oe: rom_oe,     t0_o: 1'b1, t0_oe: 1'b0, b_gnd: 1'b0, spr: O2_SPR_UP_NONE};
	assign pins_up = '{db_o: cbl_d_i, db_oe: cbl_d_oe_i, t0_o: 1'b1, t0_oe: 1'b0, b_gnd: 1'b1, spr: O2_SPR_UP_NONE};

	assign cart_up_o = o2_cart_up_merge(rom_up, pins_up);
	assign cbl_d_o   = cart_down_i.db;
endmodule
