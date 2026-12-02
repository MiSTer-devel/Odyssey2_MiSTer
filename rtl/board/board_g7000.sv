// Copyright (c) 2026 Jamie Blanks

// Philips Videopac G7000 main board, Rev ML (drawing CS 61 802, IC1-IC30).
// Also the C52 / Radiola Jet 25: its BIOS comes in through bios_wr_* and its
// crystal through the PLL; its SECAM ident window (IDENT_N) only leaves the
// board, so the netlist is the same.
//
//   IC1 8048 ──DB──┬── IC2 8245 (own ALE latch)
//                  ├── IC5/IC6 '175 ── LA0-LA7 (ALE fall through IC24c)
//                  ├── IC3 6810 RAM
//                  ├── IC8/IC30 '365 sticks (scan row 0 / row 1, on RD)
//                  └── cartridge
//
// Frame extension: at the end of the 8245's own VBL, IC11a makes M/S low;
// IC25f then drives VBL with NOT HSYNC and IC15 counts lines on BG. Lines
// 7-10 give VSY (IC18a); line 49 sets M/S high again. IC11b makes the
// vertical interrupt on a master VBL only; reading 0xA1 clears it.
//
// The crystal, the IC9/IC13/IC14/IC26 dividers, the subcarrier and H/2
// flip-flops (IC10, IC12) and the encoder IC29 are the board edge or live in
// o2_clocks. Undriven DB bits read 1 (R47-R54); undriven T0 reads 0 (C94).

module board_g7000
	import o2_pkg::*;
#(
	parameter integer RESET_HOLD = 0,
	parameter bit     SAVESTATE  = 1'b1
) (
	input  logic          clk,
	input  logic          ce_cpu,
	input  logic          ce_cpu_fall,
	input  logic          ce_vdc,
	input  logic          ce_vdc_fall,
	/* verilator lint_off UNUSEDSIGNAL */
	input  logic          ce_xv,
	input  logic          ce_xv_fall,
	input  logic          opt_sync_tl_i,
	/* verilator lint_on UNUSEDSIGNAL */

	input  logic          reset_key_i,
	output logic [7:0]    kb_row_n_o,
	input  logic [7:0]    kb_col_n_i,
	input  logic [4:0]    joy_row0_n_i,
	input  logic [4:0]    joy_row1_n_i,

	output o2_cart_down_t cart_down_o,
	input  o2_cart_up_t   cart_up_i,

	output o2_video_t     video_o,
	output logic          snd_o,
	output logic [3:0]    snd_level_o,

	input  logic [10:0]   bios_wr_addr,
	input  logic [7:0]    bios_wr_data,
	input  logic          bios_wr_en,
	input  logic [8:0]    chr_wr_addr,
	input  logic [7:0]    chr_wr_data,
	input  logic          chr_wr_en,

	input  logic [63:0]   ss_din,
	input  logic [9:0]    ss_addr,
	input  logic          ss_wren,
	input  logic          ss_rst,
	output logic [63:0]   ss_dout,
	output logic          ss_ready,
	output logic          ss_window,      // a save may park: own VBL (M/S high), from its second line
	output logic          ss_busy,        // no unpausable work on this board

	input  logic [2:0]    ss_mem_type,
	input  logic [14:0]   ss_mem_addr,
	input  logic [7:0]    ss_mem_din,
	input  logic          ss_mem_wren,
	output logic [7:0]    ss_mem_dout,

	output logic          dbg_ale_o,
	output logic          dbg_rd_n_o,
	output logic          dbg_wr_n_o
);
	`include "ss_map.svh"

	// About 0.7 x 200 kOhm x 1 uF of 5.911 MHz XTAL rises (inferred).
	localparam integer HOLD = (RESET_HOLD != 0) ? RESET_HOLD : 827_609;

	//------------------------------------------------------------------
	// Nets (names from g7000.nets.tsv)
	//------------------------------------------------------------------
	logic [7:0] db;
	logic       t0;
	logic [7:0] p1, p2;
	logic       rd_n, wr_n, psen_n, ale, ale_n;
	logic       reset_n, int_n, int_sum, lp;
	logic       vdc_intr_n, vdc_rd_n, ext_wr_n, ext_acc;
	logic       hsync, hsync_n, hbl, hbl_n, vbl, vbl_n, bg, bg_n, bgg, bg_enc;
	logic       ms, vint_n, statrd_n, comp_bl, csy, csy_a, csy_b;
	logic       vsy, vsy_n, serr, serr_r_n, idwin, ident_n, lineclk;
	logic       lum_vdc, lum_inv, lum_g, vdc_r, vdc_g, vdc_b, snd;
	logic       line7_n, line10_n, line13_n, line22_n, line49_n;
	logic       a750, nor_a1rd, nor_a32, nor_a4, nor_a6;
	logic [7:0] la;
	logic [5:0] lc;
	logic [7:0] lo, hi;
	logic [5:0] kscan_n;

	// Drivers on DB, T0 and VBL.
	logic [7:0] cpu_db_o, vdc_d_o, ram_d_o, ram_db;
	logic       cpu_db_oe, vdc_d_oe, ram_d_oe;
	logic [6:1] ic8_y, ic30_y;
	logic       ic8_oe, ic30_oe;
	logic [7:0] ic8_db, ic30_db;
	logic       cpu_t0_o, cpu_t0_oe;
	logic [7:0] cpu_p1_o, cpu_p1_oe, cpu_p2_o, cpu_p2_oe;
	logic [2:0] ic4_a_n;
	logic       ic4_gs_n;
	logic [3:0] ic7_y1_oe, ic7_y2_oe;
	logic       vdc_vbl_o, vdc_vbl_oe;
	logic [6:1] ic25_y, ic25_oe;

	// 74LS365 outputs to DB: Y1 DB0, Y2 DB1, Y3 DB2, Y6 DB3, Y5 DB4.
	assign ic8_db  = {3'b111, ic8_y[5],  ic8_y[6],  ic8_y[3],  ic8_y[2],  ic8_y[1]};
	assign ic30_db = {3'b111, ic30_y[5], ic30_y[6], ic30_y[3], ic30_y[2], ic30_y[1]};

	// RAM data pins are wired bit-reversed: D0 = DB7 ... D7 = DB0.
	assign ram_db = {ram_d_o[0], ram_d_o[1], ram_d_o[2], ram_d_o[3],
	                 ram_d_o[4], ram_d_o[5], ram_d_o[6], ram_d_o[7]};

	always_comb begin
		db = 8'hFF;
		if (cpu_db_oe)       db = db & cpu_db_o;
		if (vdc_d_oe)        db = db & vdc_d_o;
		if (ram_d_oe)        db = db & ram_db;
		if (ic8_oe)          db = db & ic8_db;
		if (ic30_oe)         db = db & ic30_db;
		if (cart_up_i.db_oe) db = db & cart_up_i.db_o;
	end

	assign t0 = (cpu_t0_oe | cart_up_i.t0_oe)
	          & (cpu_t0_o | ~cpu_t0_oe) & (cart_up_i.t0_o | ~cart_up_i.t0_oe);

	assign p1 = cpu_p1_o | ~cpu_p1_oe;
	assign p2 = (cpu_p2_o | ~cpu_p2_oe) & {ic4_a_n, ic4_gs_n, 4'hF};

	// VBL: the 8245 drives it as master; IC25f drives NOT HSYNC while M/S is low.
	assign vbl = (vdc_vbl_o | ~vdc_vbl_oe) & (ic25_y[6] | ~ic25_oe[6]);

	// Scan lines leave IC7 through R36-R41; KSCAN0/1 have pull-ups R17/R18.
	assign kscan_n = ~{ic7_y1_oe[1:0], ic7_y2_oe};

	//------------------------------------------------------------------
	// IC1 8048
	//------------------------------------------------------------------
	logic [63:0] ic1_ss, ic2_ss, ic11_ss, rst_ss;
	/* verilator lint_off UNUSEDSIGNAL */
	logic [63:0] ic5_ss, ic6_ss, ic15_ss, ic18_ss, c20_ss;  // unsaved parts: always 0
	/* verilator lint_on UNUSEDSIGNAL */
	logic [7:0]  ic1_mem, ic3_mem;

	mcs48 #(
		.VARIANT (8048),
		.ROM_INIT("rtl/roms/data0.mem"),
		.ROM_MIF ("rtl/roms/data0.mif"),
		.SS_BASE (SSW_CPU),
		.SAVESTATE (SAVESTATE)
	) IC1 (
		.clk        (clk),
		.ce         (ce_cpu),
		.ce_fall    (ce_cpu_fall),
		.t0_i       (t0),
		.t0_o       (cpu_t0_o),
		.t0_oe      (cpu_t0_oe),
		.reset_n_i  (reset_n),
		.sstep_n_i  (1'b1),
		.int_n_i    (int_n),
		.ea_i       (1'b0),
		.rd_n_o     (rd_n),
		.psen_n_o   (psen_n),
		.wr_n_o     (wr_n),
		.ale_o      (ale),
		.db_i       (db),
		.db_o       (cpu_db_o),
		.db_oe      (cpu_db_oe),
		.p2_i       (p2),
		.p2_o       (cpu_p2_o),
		.p2_oe      (cpu_p2_oe),
		.prog_o     (),
		.p1_i       (p1),
		.p1_o       (cpu_p1_o),
		.p1_oe      (cpu_p1_oe),
		.t1_i       (lp),
		.rom_wr_addr(bios_wr_addr),
		.rom_wr_data(bios_wr_data),
		.rom_wr_en  (bios_wr_en),
		.ss_din     (ss_din),
		.ss_addr    (ss_addr),
		.ss_wren    (ss_wren),
		.ss_rst     (ss_rst),
		.ss_dout    (ic1_ss),
		.ss_ready   (ss_ready),
		.ss_mem_type(ss_mem_type),
		.ss_mem_addr(ss_mem_addr),
		.ss_mem_din (ss_mem_din),
		.ss_mem_wren(ss_mem_wren),
		.ss_mem_dout(ic1_mem)
	);

	// RESET: C14 to ground with the internal pull-up; RESET key through R44.
	rc_reset #(.HOLD(HOLD), .SS_BASE(SSW_BOARD + 1), .SAVESTATE(SAVESTATE)) C14 (
		.clk         (clk),
		.ce          (ce_cpu),
		.discharge_i (reset_key_i),
		.q_o         (reset_n),
		.ss_din      (ss_din),
		.ss_addr     (ss_addr),
		.ss_wren     (ss_wren),
		.ss_rst      (ss_rst),
		.ss_dout     (rst_ss)
	);

	//------------------------------------------------------------------
	// IC2 8245 VDC; M/S from IC11a
	//------------------------------------------------------------------
	// STB (pin 3) is not drawn; tied low as on the Odyssey2 (inferred).
	i8244 #(.VARIANT(8245), .SAVESTATE(SAVESTATE)) IC2 (
		.clk            (clk),
		.ce             (ce_vdc),
		.ce_fall        (ce_vdc_fall),
		.irq_n_o        (vdc_intr_n),
		.stb_i          (1'b0),
		.bg_o           (bg),
		.hsync_o        (hsync),
		.m_s_i          (ms),
		.hbl_o          (hbl),
		.vbl_i          (vbl),
		.vbl_o          (vdc_vbl_o),
		.vbl_oe         (vdc_vbl_oe),
		.cx_i           (1'b0),
		.l_o            (lum_vdc),
		.cs_n_i         (p1[3]),
		.wr_n_i         (wr_n),
		.rd_n_i         (vdc_rd_n),
		.d_i            (db),
		.d_o            (vdc_d_o),
		.d_oe           (vdc_d_oe),
		.r_o            (vdc_r),
		.g_o            (vdc_g),
		.b_o            (vdc_b),
		.ale_i          (ale),
		.snd_o          (snd),
		.rom_wr_addr    (chr_wr_addr),
		.rom_wr_data    (chr_wr_data),
		.rom_wr_en      (chr_wr_en),
		.ss_din         (ss_din),
		.ss_addr        (ss_addr),
		.ss_wren        (ss_wren),
		.ss_rst         (ss_rst),
		.ss_dout        (ic2_ss),
		.snd_level_o    (snd_level_o)
	);

	//------------------------------------------------------------------
	// IC5, IC6 74LS175: LA0-LA7 from DB, clocked by ALE_N. Not saved: every
	// ALE fall refills them before PSEN, RD or WR.
	//------------------------------------------------------------------
	logic [4:1] ic5_q, ic6_q;

	ttl_74ls175 #(.SAVESTATE(1'b0)) IC5 (
		.clk     (clk),
		.clr_n_i (1'b1),
		.q_o     (ic5_q),
		.q_n_o   (),
		.d_i     (db[3:0]),
		.clk_i   (ale_n),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic5_ss)
	);

	ttl_74ls175 #(.SAVESTATE(1'b0)) IC6 (
		.clk     (clk),
		.clr_n_i (1'b1),
		.q_o     (ic6_q),
		.q_n_o   (),
		.d_i     (db[7:4]),
		.clk_i   (ale_n),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic6_ss)
	);

	assign la = {ic6_q, ic5_q};

	//------------------------------------------------------------------
	// IC3 6810, data bit-reversed, address scrambled as drawn
	//------------------------------------------------------------------
	mcm6810 #(.SS_MEM_TYPE(int'(SS_MEM_EXT_RAM)), .SS_MEM_BASE(0), .SAVESTATE(SAVESTATE)) IC3 (
		.clk         (clk),
		.d_i         ({db[0], db[1], db[2], db[3], db[4], db[5], db[6], db[7]}),
		.d_o         (ram_d_o),
		.d_oe        (ram_d_oe),
		.cs0_i       (ext_acc),
		.cs1_n_i     (p1[4]),
		.cs2_n_i     (1'b0),
		.cs3_i       (1'b1),
		.cs4_n_i     (1'b0),
		.cs5_n_i     (la[7]),
		.r_w_i       (ext_wr_n),
		.a_i         ({la[0], la[1], la[2], la[3], la[4], la[5], la[6]}),
		.ss_rst      (ss_rst),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren),
		.ss_mem_dout (ic3_mem)
	);

	//------------------------------------------------------------------
	// Keyboard: IC7 74LS156 scan, IC4 74LS148 sense
	//------------------------------------------------------------------
	ttl_74ls156 IC7 (
		.c1_i    (p2[2]),
		.g1_n_i  (p1[2]),
		.b_i     (p2[1]),
		.y1_n_o  (),
		.y1_n_oe (ic7_y1_oe),
		.y2_n_o  (),
		.y2_n_oe (ic7_y2_oe),
		.a_i     (p2[0]),
		.g2_n_i  (p1[2]),
		.c2_n_i  (p2[2])
	);

	// P5-1..6 = KSCAN0-5; 1Y2 and 1Y3 are not connected.
	assign kb_row_n_o = {2'b11, kscan_n};

	ttl_74ls148 IC4 (
		.i_n_i  (kb_col_n_i),
		.ei_n_i (1'b0),
		.a_n_o  (ic4_a_n),
		.gs_n_o (ic4_gs_n),
		.eo_n_o ()
	);

	//------------------------------------------------------------------
	// Sticks: IC8 P3 "RIGHT" on scan row 0, IC30 P2 "LEFT" on scan row 1
	//------------------------------------------------------------------
	// Buffer inputs: A1 up, A2 right, A3 down, A5 action, A6 left; A4 unused.
	ttl_74ls365 IC8 (
		.g1_n_i (rd_n),
		.a_i    ({joy_row0_n_i[3], joy_row0_n_i[4], 1'b1, joy_row0_n_i[2], joy_row0_n_i[1], joy_row0_n_i[0]}),
		.y_o    (ic8_y),
		.y_oe   (ic8_oe),
		.g2_n_i (kscan_n[0])
	);

	ttl_74ls365 IC30 (
		.g1_n_i (rd_n),
		.a_i    ({joy_row1_n_i[3], joy_row1_n_i[4], 1'b1, joy_row1_n_i[2], joy_row1_n_i[1], joy_row1_n_i[0]}),
		.y_o    (ic30_y),
		.y_oe   (ic30_oe),
		.g2_n_i (kscan_n[1])
	);

	//------------------------------------------------------------------
	// IC21 74LS32: external write, VDC read, composite blank
	//------------------------------------------------------------------
	logic [4:1] ic21_y;

	ttl_74ls32 IC21 (
		.a_i ({1'b1, vbl, p1[6], wr_n}),
		.b_i ({1'b1, hbl, rd_n,  p1[6]}),
		.y_o (ic21_y)
	);
	assign ext_wr_n = ic21_y[1];
	assign vdc_rd_n = ic21_y[2];
	assign comp_bl  = ic21_y[3];

	//------------------------------------------------------------------
	// IC19 74LS00: luminance gate, T1, external access strobe, interrupt
	//------------------------------------------------------------------
	logic [4:1] ic19_y;

	ttl_74ls00 IC19 (
		.a_i ({vdc_intr_n, ext_wr_n, vbl_n, lum_inv}),
		.b_i ({vint_n,     rd_n,     hbl_n, p1[7]}),
		.y_o (ic19_y)
	);
	assign lum_g   = ic19_y[1];
	assign lp      = ic19_y[2];
	assign ext_acc = ic19_y[3];
	assign int_sum = ic19_y[4];

	//------------------------------------------------------------------
	// IC24 74LS04 and IC25 74LS368 inverters
	//------------------------------------------------------------------
	logic [6:1] ic24_y;

	ttl_74ls04 IC24 (
		.a_i ({bg, int_sum, bg_n, ale, hbl, lum_vdc}),
		.y_o (ic24_y)
	);
	assign lum_inv = ic24_y[1];
	assign hbl_n   = ic24_y[2];
	assign ale_n   = ic24_y[3];
	assign lineclk = ic24_y[4];
	assign int_n   = ic24_y[5];
	assign bg_n    = ic24_y[6];

	// /1G (pin 1) is not drawn; it must be low for gates 1-4 to work (inferred).
	ttl_74ls368 IC25 (
		.g_n_i ({ms, 1'b0}),
		.a_i   ({hsync, 1'b1, vbl, vsy, bgg, hsync}),
		.y_o   (ic25_y),
		.y_oe  (ic25_oe)
	);
	assign hsync_n = ic25_y[1];
	assign bg_enc  = ic25_y[2];
	assign vsy_n   = ic25_y[3];
	assign vbl_n   = ic25_y[4];

	//------------------------------------------------------------------
	// IC11 74LS74: a = master/slave, b = vertical interrupt
	//------------------------------------------------------------------
	logic [2:1] ic11_qn;

	ttl_74ls74 #(.SS_BASE(SSW_BOARD + 0), .SAVESTATE(SAVESTATE)) IC11 (
		.clk     (clk),
		.clr_n_i ({statrd_n, line49_n}),
		.d_i     ({ms,       1'b1}),
		.clk_i   ({vbl,      vbl_n}),
		.pre_n_i ({1'b1,     1'b1}),
		.q_o     (),
		.q_n_o   (ic11_qn),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic11_ss)
	);
	assign ms     = ic11_qn[1];
	assign vint_n = ic11_qn[2];

	//------------------------------------------------------------------
	// Line counter IC15 and decoders IC16, IC17, IC22, IC23. IC15 is not
	// saved: M/S holds it clear through the own VBL, where a save parks.
	//------------------------------------------------------------------
	logic [3:0] ic15_q1, ic15_q2;

	ttl_74ls393 #(.SAVESTATE(1'b0)) IC15 (
		.clk     (clk),
		.a_i     ({lc[3], lineclk}),
		.clr_i   ({ms, ms}),
		.q1_o    (ic15_q1),
		.q2_o    (ic15_q2),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic15_ss)
	);
	assign lc = {ic15_q2[1:0], ic15_q1};

	// IC16 decodes the low three bits only while HSYNC is high (stable).
	ttl_74ls138 IC16 (
		.a_i     (lc[0]),
		.b_i     (lc[1]),
		.c_i     (lc[2]),
		.g2a_n_i (1'b0),
		.g2b_n_i (hsync_n),
		.g1_i    (1'b1),
		.y_n_o   (lo)
	);

	ttl_74ls138 IC17 (
		.a_i     (lc[3]),
		.b_i     (lc[4]),
		.c_i     (lc[5]),
		.g2a_n_i (1'b0),
		.g2b_n_i (1'b0),
		.g1_i    (1'b1),
		.y_n_o   (hi)
	);

	logic [4:1] ic22_y, ic23_y;

	ttl_74ls32 IC22 (
		.a_i ({hi[0], lo[2], bg_n,  lo[1]}),
		.b_i ({lo[7], hi[1], vsy_n, hi[6]}),
		.y_o (ic22_y)
	);
	assign line49_n = ic22_y[1];
	assign bgg      = ic22_y[2];
	assign line10_n = ic22_y[3];
	assign line7_n  = ic22_y[4];

	ttl_74ls32 IC23 (
		.a_i ({hi[2], hi[1], 1'b1, 1'b1}),
		.b_i ({lo[6], lo[5], 1'b1, 1'b1}),
		.y_o (ic23_y)
	);
	assign line13_n = ic23_y[3];
	assign line22_n = ic23_y[4];

	//------------------------------------------------------------------
	// IC18 74LS279: a = VSY, b = ident window, d = serration. Not saved: no
	// input moves in the own VBL, where a save parks, so VSY is set and the
	// ident window clear (the levels each frame extension leaves); the
	// serration latch comes back within a line.
	//------------------------------------------------------------------
	logic [4:1] ic18_q;

	ttl_74ls279 #(.SAVESTATE(1'b0), .DEFAULT(4'b0001)) IC18 (
		.clk     (clk),
		.r_n_i   ({serr_r_n, 1'b1, line22_n, line7_n}),
		.s_n_i   ({hsync_n,  1'b1, line13_n, 1'b1}),
		.s2_n_i  ({1'b1, line10_n}),
		.q_o     (ic18_q),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic18_ss)
	);
	assign vsy   = ic18_q[1];
	assign idwin = ic18_q[2];
	assign serr  = ic18_q[4];

	// C20 470 pF / R43 10k / D2 turn the fall of HBL_N into a short low
	// pulse on SERR_R_N. Modelled as one clk at that fall (inferred), with a
	// delay that follows HBL_N and is not saved.
	logic hbl_n_d;

	loop_break #(.SAVESTATE(1'b0)) C20 (
		.clk     (clk),
		.d_i     (hbl_n),
		.q_o     (hbl_n_d),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (c20_ss)
	);
	assign serr_r_n = ~(hbl_n_d & ~hbl_n);

	//------------------------------------------------------------------
	// IC20 74LS00: composite sync, ident output
	//------------------------------------------------------------------
	logic [4:1] ic20_y;

	ttl_74ls00 IC20 (
		.a_i ({csy_b, vsy,   hbl_n, serr}),
		.b_i ({csy_a, hsync, idwin, vsy_n}),
		.y_o (ic20_y)
	);
	assign csy_b   = ic20_y[1];
	assign ident_n = ic20_y[2];
	assign csy_a   = ic20_y[3];
	assign csy     = ic20_y[4];

	//------------------------------------------------------------------
	// IC27 74LS20, IC28 74LS02: STATRD_N = read of latched address 0xA1
	//------------------------------------------------------------------
	logic [2:1] ic27_y;
	logic [4:1] ic28_y;

	ttl_74ls20 IC27 (
		.a_i ({nor_a1rd, 1'b1}),
		.b_i ({nor_a32,  la[0]}),
		.c_i ({nor_a6,   la[7]}),
		.d_i ({nor_a4,   la[5]}),
		.y_o (ic27_y)
	);
	assign a750     = ic27_y[1];
	assign statrd_n = ic27_y[2];

	ttl_74ls02 IC28 (
		.y_o (ic28_y),
		.a_i ({1'b0,  a750,  la[2], vdc_rd_n}),
		.b_i ({la[6], la[4], la[3], la[1]})
	);
	assign nor_a1rd = ic28_y[1];
	assign nor_a32  = ic28_y[2];
	assign nor_a4   = ic28_y[3];
	assign nor_a6   = ic28_y[4];

	//------------------------------------------------------------------
	// Board edge
	//------------------------------------------------------------------
	assign cart_down_o.a      = {p2[3:0], la};
	assign cart_down_o.db     = db;
	assign cart_down_o.psen_n = psen_n;
	assign cart_down_o.wr_n   = ext_wr_n;
	assign cart_down_o.e      = ext_acc;
	assign cart_down_o.p14    = p1[4];
	assign cart_down_o.p11    = p1[1];
	assign cart_down_o.p10    = p1[0];
	assign cart_down_o.t0     = t0;
	assign cart_down_o.spr    = O2_SPR_DOWN_IDLE;
	wire   unused_cart_spr    = ^cart_up_i.spr;     // speech bus: Voice slot only

	// IC29 encoder inputs; CSY is high during sync.
	assign video_o.r       = vdc_r;
	assign video_o.g       = vdc_g;
	assign video_o.b       = vdc_b;
	assign video_o.l       = lum_g;
	assign video_o.blank   = comp_bl;
	assign video_o.csync_n = ~csy;
	assign video_o.hsync   = hsync;
	assign video_o.hbl     = hbl;
	assign video_o.vbl     = vbl;
	assign video_o.ce_pix  = ce_vdc | ce_vdc_fall;

	assign snd_o = snd;

	// Savestate park window: the 8245's own VBL, outside the frame extension,
	// with lines counted by HBL rises.
	logic       win_hbl_q;
	logic [4:0] win_line;

	always_ff @(posedge clk) begin
		win_hbl_q <= hbl;
		if (ss_rst || !(vbl && ms))
			win_line <= 5'd0;
		else if (hbl && !win_hbl_q && win_line != 5'd31)
			win_line <= win_line + 5'd1;
	end

	assign ss_window = vbl && ms && (win_line != 5'd0);

	assign ss_busy = 1'b0;

	// Savestate readback: one source per address window and region type.
	always_comb begin
		if (ss_addr >= 10'(SSW_CPU) && ss_addr < 10'(SSW_CPU + SSW_CPU_N))
			ss_dout = ic1_ss;
		else if (ss_addr >= 10'(SSW_VDC_REGS) && ss_addr < 10'(SSW_VDC_CORE + SSW_VDC_CORE_N))
			ss_dout = ic2_ss;
		else if (ss_addr == 10'(SSW_BOARD + 0))
			ss_dout = ic11_ss;
		else if (ss_addr == 10'(SSW_BOARD + 1))
			ss_dout = rst_ss;
		else
			ss_dout = 64'd0;
	end

	always_comb begin
		case (ss_mem_type)
			SS_MEM_CPU_RAM: ss_mem_dout = ic1_mem;
			SS_MEM_EXT_RAM: ss_mem_dout = ic3_mem;
			default:        ss_mem_dout = 8'd0;
		endcase
	end

	assign dbg_ale_o  = ale;
	assign dbg_rd_n_o = rd_n;
	assign dbg_wr_n_o = wr_n;

	/* verilator lint_off UNUSEDSIGNAL */
	logic unused;
	assign unused = &{1'b0, cart_up_i.b_gnd, ic7_y1_oe[3:2], ic8_y[4], ic30_y[4], p1[5],
	                  ic25_y[5], ic25_oe[5:1], bg_enc, ident_n, ic18_q[3], ic15_q2[3:2],
	                  ic21_y[4], ic23_y[2:1], lo[0], lo[4:3], hi[5:3], hi[7]};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule
