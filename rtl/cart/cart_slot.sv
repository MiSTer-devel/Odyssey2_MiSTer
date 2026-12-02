// Copyright (c) 2026 Jamie Blanks

// Cartridge slot: one cartridge board on the connector, picked by type_i.
//
// Every board type is built; the one in the slot sees the connector and the
// others see an idle one, so their latches hold. All boards share one ROM
// socket (u_rom, a 27128-sized array the loader fills). The fitted chip's
// size comes from rom_aw_i, and socket lines above that chip are grounded:
// a 2K file reads as a 2716 whatever its board drives on A11-A13.
//
//   cart_down ──┬─> cart_std ────┐
//               ├─> cart_xrom ───┤
//               ├─> cart_rally ──┼─ type_i ─> socket A, CE#, OE# ─> u_rom ─> DB
//               ├─> cart_3k ─────┤
//               ├─> cart_test ───┤
//               ├─> cart_testpl ─┤
//               └─> cart_sid ────┘ ── speech ROM ─> up.spr
//
// Pin B is a board property, set by the loader from the title (b_gnd_i).
// No board drives T0. Only cart_sid answers on the Voice's speech bus. CART_C7010 and CART_C7420 read as the standard board:
// their own module replaces this slot when it is built.

module cart_slot
	import o2_pkg::*, cart_pkg::*;
#(
	parameter bit SAVESTATE = 1'b1
) (
	input  logic          clk,
	input  o2_cart_down_t cart_down_i,
	output o2_cart_up_t   cart_up_o,
	input  cart_type_e    type_i,
	input  logic [1:0]    rom_aw_i,        // fitted chip: 0 = 2K, 1 = 4K, 2 = 8K, 3 = 16K
	input  logic          b_gnd_i,
	input  logic [13:0]   rom_wr_addr,
	input  logic [7:0]    rom_wr_data,
	input  logic          rom_wr_en,
	output logic [7:0]    rom_rd_data,
	input  logic [63:0]   ss_din,
	input  logic [9:0]    ss_addr,
	input  logic          ss_wren,
	input  logic          ss_rst,
	output logic [63:0]   ss_dout,
	output logic [7:0]    dbg_display_o    // test cartridge digits (see cart_test, cart_testpl)
);
	`include "ss_map.svh"

	cart_rom_pins_t rom_std, rom_xrom, rom_rally, rom_3k, rom_test, rom_testpl, rom_sid, rom_pins;
	logic [63:0]    ss_dout_rally, ss_dout_test, ss_dout_testpl, ss_dout_sid;
	o2_spr_up_t     spr_sid;
	logic [7:0]     test_digit, testpl_digits;
	logic [13:0]    socket_a;
	logic [7:0]     rom_q;
	logic           rom_oe;

	o2_cart_down_t  down_std, down_xrom, down_rally, down_3k, down_test, down_testpl, down_sid;

	assign down_std    = (type_i == CART_STD || type_i == CART_C7010 || type_i == CART_C7420)
	                     ? cart_down_i : O2_CART_DOWN_IDLE;
	assign down_xrom   = (type_i == CART_XROM)   ? cart_down_i : O2_CART_DOWN_IDLE;
	assign down_rally  = (type_i == CART_RALLY)  ? cart_down_i : O2_CART_DOWN_IDLE;
	assign down_3k     = (type_i == CART_3K)     ? cart_down_i : O2_CART_DOWN_IDLE;
	assign down_test   = (type_i == CART_TEST)   ? cart_down_i : O2_CART_DOWN_IDLE;
	assign down_testpl = (type_i == CART_TESTPL) ? cart_down_i : O2_CART_DOWN_IDLE;
	assign down_sid    = (type_i == CART_SID)    ? cart_down_i : O2_CART_DOWN_IDLE;

	cart_std u_std (
		.down_i (down_std),
		.rom_o  (rom_std)
	);

	cart_xrom u_xrom (
		.down_i (down_xrom),
		.rom_o  (rom_xrom)
	);

	cart_rally #(.SS_BASE(SSW_CART + 0), .SAVESTATE(SAVESTATE)) u_rally (
		.clk     (clk),
		.down_i  (down_rally),
		.rom_o   (rom_rally),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_rally)
	);

	cart_3k u_3k (
		.down_i (down_3k),
		.rom_o  (rom_3k)
	);

	cart_testpl #(.SS_BASE(SSW_CART + 1), .SAVESTATE(SAVESTATE)) u_testpl (
		.clk          (clk),
		.down_i       (down_testpl),
		.rom_o        (rom_testpl),
		.ss_din       (ss_din),
		.ss_addr      (ss_addr),
		.ss_wren      (ss_wren),
		.ss_rst       (ss_rst),
		.ss_dout      (ss_dout_testpl),
		.dbg_digits_o (testpl_digits)
	);

	cart_test #(.SS_BASE(SSW_CART + 3), .SAVESTATE(SAVESTATE)) u_test (
		.clk         (clk),
		.down_i      (down_test),
		.rom_o       (rom_test),
		.ss_din      (ss_din),
		.ss_addr     (ss_addr),
		.ss_wren     (ss_wren),
		.ss_rst      (ss_rst),
		.ss_dout     (ss_dout_test),
		.dbg_digit_o (test_digit)
	);

	cart_sid #(.SS_BASE(SSW_CART + 4), .SAVESTATE(SAVESTATE)) u_sid (
		.clk     (clk),
		.down_i  (down_sid),
		.rom_o   (rom_sid),
		.spr_o   (spr_sid),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_sid)
	);

	always_comb begin
		case (type_i)
			CART_XROM:   rom_pins = rom_xrom;
			CART_RALLY:  rom_pins = rom_rally;
			CART_3K:     rom_pins = rom_3k;
			CART_TEST:   rom_pins = rom_test;
			CART_TESTPL: rom_pins = rom_testpl;
			CART_SID:    rom_pins = rom_sid;
			CART_NONE:   rom_pins = {14'd0, 1'b1, 1'b1};    // no chip
			default:     rom_pins = rom_std;
		endcase
	end

	assign socket_a = {rom_pins.a[13] & (rom_aw_i == 2'd3),
	                   rom_pins.a[12] & rom_aw_i[1],
	                   rom_pins.a[11] & (rom_aw_i != 2'd0),
	                   rom_pins.a[10:0]};

	eprom_27xx #(.VARIANT(27128)) u_rom (
		.clk         (clk),
		.a_i         (socket_a),
		.o_o         (rom_q),
		.o_oe        (rom_oe),
		.ce_n_i      (rom_pins.ce_n),
		.oe_n_i      (rom_pins.oe_n),
		.rom_wr_addr (rom_wr_addr),
		.rom_wr_data (rom_wr_data),
		.rom_wr_en   (rom_wr_en),
		.rom_rd_data (rom_rd_data)
	);

	assign cart_up_o.db_o  = rom_q;
	assign cart_up_o.db_oe = rom_oe;
	assign cart_up_o.t0_o  = 1'b1;
	assign cart_up_o.t0_oe = 1'b0;
	assign cart_up_o.b_gnd = b_gnd_i & (type_i != CART_NONE);
	assign cart_up_o.spr   = (type_i == CART_SID) ? spr_sid : O2_SPR_UP_NONE;

	// Savestate readback: one source per word, so a word two boards claim
	// fails visibly instead of merging.
	always_comb begin
		case (ss_addr)
			10'(SSW_CART + 0):                    ss_dout = ss_dout_rally;
			10'(SSW_CART + 1), 10'(SSW_CART + 2): ss_dout = ss_dout_testpl;
			10'(SSW_CART + 3):                    ss_dout = ss_dout_test;
			10'(SSW_CART + 4):                    ss_dout = ss_dout_sid;
			default:                              ss_dout = 64'd0;
		endcase
	end

	assign dbg_display_o = (type_i == CART_TEST) ? test_digit : testpl_digits;
endmodule
