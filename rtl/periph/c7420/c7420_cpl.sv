// Copyright (c) 2026 Jamie Blanks

// C7420 coupling cartridge: the 2K 8048 program ROM and the gates that pick
// the computer panel's two latches.
//
//   A7, A5        ──IC657a NAND──IC657b NAND (inputs tied)──> A7·A5
//   A7·A5, E      ──IC657c NAND──┐
//   P11           ──────────────IC659c OR──> OE#     cable 2: IC759 onto DB, clears T0
//   A7            ──IC657d NAND (pin 12 = +5V)──> A7#
//   P14, A7#      ──IC659b OR──┐
//   WR# (pin A)   ────────────IC659d OR──> LE        cable 11: IC758 clock
//   P10, P11      ──IC659a OR──> RESET#               cable 1: Z80 RESET
//   P10           ──────────────> INT#                cable 13: Z80 INT
//   T0 (pin 1)   <────────────── IC765a Q             cable 12
//
// So the 8048 reads the Z80's byte with MOVX at A7 = A5 = 1 and P11 = 0, and
// writes the panel's input latch with MOVX at A7 = 1 and P14 = 0. Pin E is
// high on gated writes too, so such a write at A5 = 1 with P11 = 0 also
// turns IC759 onto DB.
//
// DB runs straight through the cable (pins 3-10); the panel's IC759 drives
// the connector from here. T0 is driven at all times.

module c7420_cpl
	import o2_pkg::*;
#(
	parameter ROM_INIT = "rtl/roms/data12.mem",
	parameter ROM_MIF  = "rtl/roms/data12.mif"
) (
	input  logic          clk,

	/* verilator lint_off UNUSEDSIGNAL */
	input  o2_cart_down_t cart_down_i,     // pin 10 (A10) and T0 are not read
	/* verilator lint_on UNUSEDSIGNAL */
	output o2_cart_up_t   cart_up_o,

	// Cable to the computer panel, by pin
	output logic          cbl_reset_n_o,   // 1  RESET#
	output logic          cbl_oe_n_o,      // 2  OE#
	output logic [7:0]    cbl_b_o,         // 3-10 B0-B7, the DB net
	input  logic [7:0]    cbl_b_i,         //      the panel's drive
	input  logic          cbl_b_oe_i,
	output logic          cbl_le_o,        // 11 LE
	input  logic          cbl_t0_i,        // 12 T0
	output logic          cbl_int_n_o      // 13 INT#
);
	logic       u657a_y, a7a5, u657c_y, a7_n, u659b_y;
	logic [7:0] rom_q;
	logic       rom_oe;

	ttl_74ls00 u_ic657 (
		.a_i ({1'b1,             a7a5,           u657a_y, cart_down_i.a[7]}),
		.b_i ({cart_down_i.a[7], cart_down_i.e,  u657a_y, cart_down_i.a[5]}),
		.y_o ({a7_n,             u657c_y,        a7a5,    u657a_y})
	);

	ttl_74ls32 u_ic659 (
		.a_i ({u659b_y,           u657c_y,         cart_down_i.p14, cart_down_i.p10}),
		.b_i ({cart_down_i.wr_n,  cart_down_i.p11, a7_n,            cart_down_i.p11}),
		.y_o ({cbl_le_o,          cbl_oe_n_o,      u659b_y,         cbl_reset_n_o})
	);

	// TMS2316. Pin 19 (A10) takes A11 from edge pin 14; edge pin 10 is open.
	// CS (18) is grounded and /CS1 (20) is PSEN#. Pin 21 is not drawn; it is
	// taken as tied to +5V with an active-high mask level.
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

	// Pin B is not connected.
	o2_cart_up_t rom_up, pins_up;

	assign rom_up  = '{db_o: rom_q,   db_oe: rom_oe,     t0_o: 1'b1,     t0_oe: 1'b0, b_gnd: 1'b0, spr: O2_SPR_UP_NONE};
	assign pins_up = '{db_o: cbl_b_i, db_oe: cbl_b_oe_i, t0_o: cbl_t0_i, t0_oe: 1'b1, b_gnd: 1'b0, spr: O2_SPR_UP_NONE};

	assign cart_up_o   = o2_cart_up_merge(rom_up, pins_up);
	assign cbl_b_o     = cart_down_i.db;
	assign cbl_int_n_o = cart_down_i.p10;
endmodule
