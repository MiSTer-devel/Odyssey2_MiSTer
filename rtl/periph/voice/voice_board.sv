// Copyright (c) 2026 Jamie Blanks

// The Voice (Magnavox C7020 / AC7605): an SP0256B-019 speech processor and
// a 16 KB SPR128 speech ROM in a box with its own cartridge slot.
//
//   J1 (console) ═══════════ all 30 pins ═══════════ J2 (slot)
//
//   A7 ───────────────IC1 NOR3──> A7#
//   P14, WR#, A7# ────IC1 NOR3──> VOICE_WR ──IC1 NOR3──> ALD# ──> IC2 ALD
//                                                           └───> IC5 CLK
//   A0-A6 ──> IC2 A1-A7, A8 = GND
//   DB5 ──> IC5 D, Q ──> IC2 RESET and SBY RESET   (0 holds the chip in reset)
//   T0 <── IC2 LRQ                                 (1 = input buffer full)
//
//   IC2 C1-C3, ROM CLOCK, SER IN/OUT, ROM DISABLE ══ IC3 SPR128 ($4000-$7FFF)
//   IC2 C1-C3, ROM CLOCK, SER OUT ──> J2 speech bus ──> cartridge speech ROM
//   (pins inferred), whose SER OUT joins IC3's on IC2 SER IN
//   IC2 SBY ──Q1/Q2──> ROM_VDD: IC3 is powered and selected while SBY is low
//   IC2 DIGITAL OUT ──> AUDIO ──> RC filter, LM386, speaker: analog, so the
//   audio adapter takes the PWM level on dac_level_o instead.
//
// ALD# falls with WR# and rises at its end, so IC5 takes DB5 after the SP0256
// has seen the strobe: a DB5 = 0 write loads the address, then resets; a
// DB5 = 1 write to a chip in reset loses its address, then releases it.

module voice_board
	import o2_pkg::*;
#(
	parameter bit SAVESTATE = 1'b1       // 0: no savestate words on the board
) (
	input  logic          clk,
	input  logic          ce,              // Y1 3.12 MHz rising (SP0256 OSC1)
	input  o2_cart_down_t j1_down_i,       // console side
	output o2_cart_up_t   j1_up_o,         // own T0 merged with the slot's drive
	output o2_cart_down_t j2_down_o,       // slot side: j1_down_i, plus the speech bus
	input  o2_cart_up_t   j2_up_i,
	input  logic [63:0]   ss_din,
	input  logic [9:0]    ss_addr,
	input  logic          ss_wren,
	input  logic          ss_rst,
	output logic [63:0]   ss_dout,
	output logic [6:0]    dac_level_o,     // IC2 pin 24 PWM level, 64 = silence
	output logic          dac_level_ce_o   // one clk when it changes
);
	`include "ss_map.svh"

	logic a7_n, voice_wr, ald_n;
	logic sp_reset_n;
	logic rom_disable, rom_c1, rom_c2, rom_c3, sby, lrq;
	logic sp_serin, sp_serout, romclk, romclk_ce;
	logic rom_vdd;
	logic ic3_ser_out, ic3_ser_oe;
	logic [63:0] ss_dout_ic2, ss_dout_ic3, ss_dout_ic5;

	/* verilator lint_off UNUSEDSIGNAL */
	logic       ic5_q1, audio;
	logic [2:1] ic5_q_n;
	/* verilator lint_on UNUSEDSIGNAL */

	// Sections: 1 = VOICE_WR, 2 = A7#, 3 = ALD#.
	ttl_74ls27 u_ic1 (
		.a_i ({voice_wr, j1_down_i.a[7], j1_down_i.p14}),
		.b_i ({voice_wr, j1_down_i.a[7], j1_down_i.wr_n}),
		.c_i ({voice_wr, j1_down_i.a[7], a7_n}),
		.y_o ({ald_n, a7_n, voice_wr})
	);

	// Section 1 is not drawn; its inputs are held inactive. /2Q is unused.
	ttl_74ls74 #(.SS_BASE(SSW_VOICE + 0), .SAVESTATE(SAVESTATE)) u_ic5 (
		.clk     (clk),
		.clr_n_i (2'b11),
		.d_i     ({j1_down_i.db[5], 1'b1}),
		.clk_i   ({ald_n, 1'b1}),
		.pre_n_i (2'b11),
		.q_o     ({sp_reset_n, ic5_q1}),
		.q_n_o   (ic5_q_n),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic5)
	);

	// SE is not drawn; ALD loading needs it high.
	sp0256 #(
		.ROM_INIT  ("rtl/roms/data7.mem"),
		.ROM_MIF   ("rtl/roms/data7.mif"),
		.SS_BASE   (SSW_SP0256),
		.SAVESTATE (SAVESTATE)
	) u_ic2 (
		.clk            (clk),
		.ce             (ce),
		.reset_n_i      (sp_reset_n),
		.rom_disable_o  (rom_disable),
		.c1_o           (rom_c1),
		.c2_o           (rom_c2),
		.c3_o           (rom_c3),
		.sby_o          (sby),
		.lrq_n_o        (lrq),
		.a_i            ({1'b0, j1_down_i.a[6:0]}),
		.ser_out_o      (sp_serout),
		.se_i           (1'b1),
		.ald_n_i        (ald_n),
		.ser_in_i       (sp_serin),
		.digital_out_o  (audio),
		.sby_reset_n_i  (sp_reset_n),
		.rom_clock_o    (romclk),
		.rom_clock_ce_o (romclk_ce),
		.ss_din         (ss_din),
		.ss_addr        (ss_addr),
		.ss_wren        (ss_wren),
		.ss_rst         (ss_rst),
		.ss_dout        (ss_dout_ic2),
		.dac_level_o    (dac_level_o),
		.dac_level_ce_o (dac_level_ce_o)
	);

	// Q1/Q2 switch the ROM supply on while SBY is low.
	assign rom_vdd = ~sby;

	spr_rom #(
		.SIZE      (128),
		.CS_CODE   (5'b01000),
		.ROM_INIT  ("rtl/roms/data8.mem"),
		.ROM_MIF   ("rtl/roms/data8.mif"),
		.SS_BASE   (SSW_SPR + 0),
		.SAVESTATE (SAVESTATE)
	) u_ic3 (
		.clk            (clk),
		.ce             (romclk_ce),
		.c3_i           (rom_c3),
		.cs1_i          (rom_vdd),
		.cs2_n_i        (1'b0),
		.rom_enable_n_i (rom_disable),
		.ser_out_o      (ic3_ser_out),
		.ser_out_oe     (ic3_ser_oe),
		.ser_in_i       (sp_serout),
		.c1_i           (rom_c1),
		.c2_i           (rom_c2),
		.ss_din         (ss_din),
		.ss_addr        (ss_addr),
		.ss_wren        (ss_wren),
		.ss_rst         (ss_rst),
		.ss_dout        (ss_dout_ic3)
	);

	// Undriven SER IN reads 1.
	assign sp_serin = (ic3_ser_out | ~ic3_ser_oe) & (j2_up_i.spr.ser_o | ~j2_up_i.spr.ser_oe);

	o2_cart_up_t own;
	assign own.db_o  = 8'hFF;
	assign own.db_oe = 1'b0;
	assign own.t0_o  = lrq;
	assign own.t0_oe = 1'b1;
	assign own.b_gnd = 1'b0;
	assign own.spr   = O2_SPR_UP_NONE;

	always_comb begin
		j2_down_o            = j1_down_i;
		j2_down_o.spr.c      = {rom_c1, rom_c2, rom_c3};
		j2_down_o.spr.clk    = romclk;
		j2_down_o.spr.clk_ce = romclk_ce;
		j2_down_o.spr.ser    = sp_serout;
	end

	always_comb begin
		j1_up_o     = o2_cart_up_merge(own, j2_up_i);
		j1_up_o.spr = O2_SPR_UP_NONE;
	end

	// Savestate readback by window: SP0256 288-335, IC3 336, IC5 344.
	always_comb begin
		if (ss_addr >= 10'(SSW_SP0256) && ss_addr < 10'(SSW_SP0256 + SSW_SP0256_N))
			ss_dout = ss_dout_ic2;
		else if (ss_addr == 10'(SSW_SPR))
			ss_dout = ss_dout_ic3;
		else if (ss_addr == 10'(SSW_VOICE))
			ss_dout = ss_dout_ic5;
		else
			ss_dout = 64'd0;
	end
endmodule
