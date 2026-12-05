// Copyright (c) 2026 Jamie Blanks

// Philips Videopac+ G7400 main board, also the Brandt Jopac JO7400, and the
// Odyssey3 built on the same netlist (VARIANT "O3").
//
// Two crystals. X697 runs the 8048. X696 drives the TEA1002, whose pin 17
// (CK) clocks the 8245 and, through IC656, the EF9340. IC660A stops the
// EF9340 clock from each TL rise until HSY falls, so the VIN line locks to
// the 8245 line:
//
//   TL      ‾‾‾\________________/‾‾‾‾‾‾‾‾‾‾‾
//   HSY     _______/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_______
//   CK_VIN  /\/\/\/\/\/\/\/\/\/\____/\/\/\/\   held low from the TL rise to the HSY fall
//
// Frame. After its own 21-line VBL the 8245 is held in slave mode, with
// IC673 pulsing its VBL pin once per HSY. IC664 counts TL meanwhile and the
// PROM IC665 decodes the count:
//
//   M/S     ‾‾‾\_____________________________________/‾‾‾‾
//   count       0 1     8-10     15-17            50
//   /VSY    ‾‾‾‾‾‾‾‾‾‾‾\____/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾   8245 frame sync
//   VSY1    ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_____/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾   EF9340 SYT
//   MMP     ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\/‾‾‾‾‾‾   ends slave mode
//
// The PROM contents are not printed on any drawing; its image is rebuilt
// from the timing diagram (inferred).
//
// The Odyssey3 board is undocumented; its build (VARIANT "O3") is inferred
// throughout. An 8244 takes the 8245's place, clocked straight from
// ce_vdc, and stays master (M/S high), so the frame is the 8244's own 263
// lines. IC660A holds CK_VIN from the TL rise to the fall of the 8244's
// pin 5 (composite sync) on active lines, and to the BG rise (through a
// spare IC694 inverter) in the VBL. CK_VIN comes from its own half-crystal
// flip-flop held by that gate, so the VIN can stop for half clocks and
// stays in step with the 8244's 227.5-clock line. IC664 counts TL during the 8244's VBL and the
// Odyssey3 PROM image pulses VSY1 on VBL lines 3-5, which puts the VIN's
// first display line (R6 = 0) on 8244 line 14, where an object at Y = 15 starts.

module board_g7400
	import o2_pkg::*;
#(
	parameter string  VARIANT    = "G7400",  // "G7400" (also Jopac) or "O3"
	parameter integer RESET_HOLD = 0,        // rc_reset HOLD in XTAL rises; 0 = 0.14 s at this board's crystal
	parameter bit     SAVESTATE  = 1'b1
) (
	input  logic          clk,
	input  logic          ce_cpu,          // 8048 XTAL1 rising
	input  logic          ce_cpu_fall,     // 8048 XTAL1 falling
	input  logic          ce_vdc,          // O3: 8244 and EF9340 CLK source
	input  logic          ce_vdc_fall,
	input  logic          ce_xv,           // X696 crystal rising into the TEA1002
	input  logic          ce_xv_fall,
	input  logic          opt_sync_tl_i,   // R714 (/TL) fitted instead of R713 (HSY) into IC668 pin 5: Jopac

	input  logic          reset_key_i,     // RESET key closed (J1-15/16)
	output logic [7:0]    kb_row_n_o,      // scan rows: 0 = pulled low, 1 = floating
	input  logic [7:0]    kb_col_n_i,      // sense columns: 0 = joined to a low row
	input  logic [4:0]    joy_row0_n_i,    // P2 (right) stick: [0] up, [1] right, [2] down, [3] left, [4] action
	input  logic [4:0]    joy_row1_n_i,    // P1 (left) stick, same order

	output o2_cart_down_t cart_down_o,
	input  o2_cart_up_t   cart_up_i,

	output o2_video_t     video_o,
	output logic          snd_o,           // IC652 pin 27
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
	output logic          ss_window,      // a save may park: own VBL
	output logic          ss_busy,        // VIN bus work in flight holds the freeze
	input  logic [2:0]    ss_mem_type,
	input  logic [14:0]   ss_mem_addr,
	input  logic [7:0]    ss_mem_din,
	input  logic          ss_mem_wren,
	output logic [7:0]    ss_mem_dout,

	output logic          dbg_ale_o,       // IC651 pin 11
	output logic          dbg_rd_n_o,      // IC651 pin 8
	output logic          dbg_wr_n_o       // IC651 pin 10
);

	`include "ss_map.svh"

	localparam bit IS_O3 = (VARIANT == "O3");

	// RC networks in XTAL rises: C783 reset 0.14 s, C782 power-on 0.1 s.
	localparam integer RST_DEF  = IS_O3 ? 751705 : 827540;
	localparam integer POR_DEF  = IS_O3 ? 536932 : 591100;
	localparam integer RST_HOLD = (RESET_HOLD > 0) ? RESET_HOLD : RST_DEF;
	localparam integer POR_HOLD = (RESET_HOLD > 0) ? ((RESET_HOLD * 5 / 7 > 0) ? RESET_HOLD * 5 / 7 : 1) : POR_DEF;

	localparam integer SSW_IC659 = SSW_BOARD + 0;
	localparam integer SSW_IC660 = SSW_BOARD + 1;
	localparam integer SSW_IC664 = SSW_BOARD + 2;
	localparam integer SSW_IC679 = SSW_BOARD + 3;
	localparam integer SSW_C783  = SSW_BOARD + 4;
	localparam integer SSW_C782  = SSW_BOARD + 5;
	localparam integer SSW_NETS  = SSW_BOARD + 6;

	// ------------------------------------------------------------------
	// Nets, named as on the drawing
	// ------------------------------------------------------------------

	logic [7:0] db;                    // B0-B7, R725 pull-ups
	logic [7:0] a_lat;                 // A0-A7 from IC655
	logic [7:0] p1, p2;
	logic       t0;
	logic       ale, psen_n, rd_n, wr1_n, prog;
	logic       wr2_n, rd2_n, e, cs;
	logic       rst_n, n_por;
	logic       int_n, irq_n, n_virq_n;
	logic       cblk;                  // C.BLK = HBL or VBLX

	logic       ck, ck_ce, ck_ce_fall; // TEA1002 pin 17, or ce_vdc on O3
	logic       hsy, hbl, bg, vblx, ms;
	logic       vdc_r, vdc_g, vdc_b, vdc_i;
	logic       cx, s_sel, st, i1;
	logic       vid_i0, vid_r0, vid_g0, vid_b0;

	logic       tl, tl_n, sm_n, sg_n, st_n, r_wi, ve_n;
	logic       r_vin, g_vin, b_vin, i_vin;
	logic [9:0] ad;
	logic [7:0] ta, tb;
	logic [7:0] xq;                    // IC669 Q0-Q7
	logic [8:5] xa;                    // IC663 outputs to IC671 A5-A8
	logic       n_xcs;

	logic       n_ckgate, l_2, n_half_n;
	logic [5:0] lc;                    // IC664 line count
	logic       mmp, n_prom_o2, vsy_n, vsy1;
	logic       vsy, csy, n_csy_h, n_csy_a, n_csy_b, n_csy_n, brst, identif;
	logic       a1h_n;
	logic       cart_b;

	logic [3:0] p4, p5, p6, p7;        // 8243 port nets into IC674/IC678

	assign cart_b = ~cart_up_i.b_gnd;                  // R751 pull-up
	assign n_csy_h = opt_sync_tl_i ? tl_n : hsy;        // R714 or R713

	// ------------------------------------------------------------------
	// CPU IC651, address latch IC655, RAM IC653
	// ------------------------------------------------------------------

	logic [7:0] cpu_db_o, cpu_p1_o, cpu_p1_oe, cpu_p2_o, cpu_p2_oe;
	logic       cpu_db_oe, cpu_t0_o, cpu_t0_oe;
	logic [63:0] cpu_ss_dout;
	logic [7:0] cpu_mem_dout;

	// Separate instances so each ROM name stays a plain string literal.
	generate
	if (IS_O3) begin : g_cpu_o3
		mcs48 #(
			.VARIANT  (8048),
			.ROM_INIT ("rtl/roms/data4.mem"),
			.ROM_MIF  ("rtl/roms/data4.mif"),
			.SS_BASE  (SSW_CPU),
			.SAVESTATE(SAVESTATE)
		) ic651 (
			.clk         (clk),
			.ce          (ce_cpu),
			.ce_fall     (ce_cpu_fall),
			.t0_i        (t0),
			.t0_o        (cpu_t0_o),
			.t0_oe       (cpu_t0_oe),
			.reset_n_i   (rst_n),
			.sstep_n_i   (1'b1),                 // R880 to +5 V
			.int_n_i     (int_n),
			.ea_i        (1'b0),                 // R767 to GND
			.rd_n_o      (rd_n),
			.psen_n_o    (psen_n),
			.wr_n_o      (wr1_n),
			.ale_o       (ale),
			.db_i        (db),
			.db_o        (cpu_db_o),
			.db_oe       (cpu_db_oe),
			.p2_i        (p2),
			.p2_o        (cpu_p2_o),
			.p2_oe       (cpu_p2_oe),
			.prog_o      (prog),
			.p1_i        (p1),
			.p1_o        (cpu_p1_o),
			.p1_oe       (cpu_p1_oe),
			.t1_i        (cblk),
			.rom_wr_addr (bios_wr_addr),
			.rom_wr_data (bios_wr_data),
			.rom_wr_en   (bios_wr_en),
			.ss_din      (ss_din),
			.ss_addr     (ss_addr),
			.ss_wren     (ss_wren),
			.ss_rst      (ss_rst),
			.ss_dout     (cpu_ss_dout),
			.ss_ready    (ss_ready),
			.ss_mem_type (ss_mem_type),
			.ss_mem_addr (ss_mem_addr),
			.ss_mem_din  (ss_mem_din),
			.ss_mem_wren (ss_mem_wren),
			.ss_mem_dout (cpu_mem_dout)
		);
	end else begin : g_cpu
		mcs48 #(
			.VARIANT  (8048),
			.ROM_INIT ("rtl/roms/data2.mem"),
			.ROM_MIF  ("rtl/roms/data2.mif"),
			.SS_BASE  (SSW_CPU),
			.SAVESTATE(SAVESTATE)
		) ic651 (
			.clk         (clk),
			.ce          (ce_cpu),
			.ce_fall     (ce_cpu_fall),
			.t0_i        (t0),
			.t0_o        (cpu_t0_o),
			.t0_oe       (cpu_t0_oe),
			.reset_n_i   (rst_n),
			.sstep_n_i   (1'b1),                 // R880 to +5 V
			.int_n_i     (int_n),
			.ea_i        (1'b0),                 // R767 to GND
			.rd_n_o      (rd_n),
			.psen_n_o    (psen_n),
			.wr_n_o      (wr1_n),
			.ale_o       (ale),
			.db_i        (db),
			.db_o        (cpu_db_o),
			.db_oe       (cpu_db_oe),
			.p2_i        (p2),
			.p2_o        (cpu_p2_o),
			.p2_oe       (cpu_p2_oe),
			.prog_o      (prog),
			.p1_i        (p1),
			.p1_o        (cpu_p1_o),
			.p1_oe       (cpu_p1_oe),
			.t1_i        (cblk),
			.rom_wr_addr (bios_wr_addr),
			.rom_wr_data (bios_wr_data),
			.rom_wr_en   (bios_wr_en),
			.ss_din      (ss_din),
			.ss_addr     (ss_addr),
			.ss_wren     (ss_wren),
			.ss_rst      (ss_rst),
			.ss_dout     (cpu_ss_dout),
			.ss_ready    (ss_ready),
			.ss_mem_type (ss_mem_type),
			.ss_mem_addr (ss_mem_addr),
			.ss_mem_din  (ss_mem_din),
			.ss_mem_wren (ss_mem_wren),
			.ss_mem_dout (cpu_mem_dout)
		);
	end
	endgenerate

	/* verilator lint_off UNUSEDSIGNAL */
	logic [63:0] ic655_ss_dout;            // unsaved: always 0
	/* verilator lint_on UNUSEDSIGNAL */

	/* verilator lint_off UNUSEDSIGNAL */
	logic ic655_q_oe;                  // /OC tied low through R707
	/* verilator lint_on UNUSEDSIGNAL */

	// Not saved: open while ALE is high, so every machine cycle refills it
	// before PSEN, RD or WR.
	ttl_74ls373 #(.SAVESTATE(1'b0)) ic655 (
		.clk     (clk),
		.oc_n_i  (1'b0),
		.q_o     (a_lat),
		.q_oe    (ic655_q_oe),
		.d_i     (db),
		.c_i     (ale),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic655_ss_dout)
	);

	// Data and address lines run in reverse order into the 6810.
	logic [7:0] ram_d_o;
	logic       ram_d_oe;
	logic [7:0] ram_mem_dout;

	mcm6810 #(.SS_MEM_TYPE(int'(SS_MEM_EXT_RAM)), .SS_MEM_BASE(0), .SAVESTATE(SAVESTATE)) ic653 (
		.clk         (clk),
		.d_i         ({db[0], db[1], db[2], db[3], db[4], db[5], db[6], db[7]}),
		.d_o         (ram_d_o),
		.d_oe        (ram_d_oe),
		.cs0_i       (cs),
		.cs1_n_i     (p1[4]),
		.cs2_n_i     (1'b0),
		.cs3_i       (1'b1),
		.cs4_n_i     (1'b0),
		.cs5_n_i     (a_lat[7]),
		.r_w_i       (wr2_n),
		.a_i         ({a_lat[0], a_lat[1], a_lat[2], a_lat[3], a_lat[4], a_lat[5], a_lat[6]}),
		.ss_rst      (ss_rst),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren),
		.ss_mem_dout (ram_mem_dout)
	);

	// ------------------------------------------------------------------
	// Decode gates
	// ------------------------------------------------------------------

	logic [4:1] ic670_y, ic668_y;

	/* verilator lint_off UNUSEDSIGNAL */
	logic [4:1] ic656_y;               // pin 8 (CK_VIN) is modelled by its enables below
	/* verilator lint_on UNUSEDSIGNAL */

	/* verilator lint_off UNUSEDSIGNAL */
	logic [4:1] ic693_y;               // gate 2 unused
	logic [6:1] ic694_y;               // gates 3-5 unused
	/* verilator lint_on UNUSEDSIGNAL */

	// IC670: /WR2, /RD2, C.BLK, IDENTIF
	ttl_74ls32 ic670 (
		.a_i ({hbl,       hbl,  p1[6], p1[6]}),
		.b_i ({n_prom_o2, vblx, rd_n,  wr1_n}),
		.y_o (ic670_y)
	);
	assign wr2_n   = ic670_y[1];
	assign rd2_n   = ic670_y[2];
	assign cblk    = ic670_y[3];
	assign identif = ic670_y[4];

	// IC668: composite sync and the RAM/cart strobe CS
	ttl_74ls00 ic668 (
		.a_i ({rd_n,  n_csy_a, vsy_n,   vblx}),
		.b_i ({wr2_n, n_csy_b, n_csy_h, vsy}),
		.y_o (ic668_y)
	);
	assign n_csy_b = ic668_y[1];
	assign n_csy_a = ic668_y[2];
	assign n_csy_n = ic668_y[3];
	assign cs      = ic668_y[4];

	// IC693: intensity, extension RAM select, E strobe. Gate 2 is unused.
	ttl_74ls00 ic693 (
		.a_i ({wr1_n, ad[4],      1'b1, ic694_y[1]}),
		.b_i ({rd_n,  ic694_y[2], 1'b1, p1[7]}),
		.y_o (ic693_y)
	);
	assign i1    = ic693_y[1];
	assign n_xcs = ic693_y[3];
	assign e     = ic693_y[4];

	// IC694: VDC_I, /SG and I_VIN inverted; gate 3 makes /BG on the
	// Odyssey3 build. Gates 4-5 are unused.
	ttl_74ls04 ic694 (
		.a_i ({i_vin, 1'b1, 1'b1, IS_O3 ? bg : 1'b1, sg_n, vdc_i}),
		.y_o (ic694_y)
	);

	// IC656: /INT, burst gate, VIN clock gate, ST
	ttl_74ls08 ic656 (
		.a_i ({ic694_y[6], ck,       bg,    irq_n}),
		.b_i ({cart_b,     n_ckgate, vsy_n, n_virq_n}),
		.y_o (ic656_y)
	);
	assign int_n = ic656_y[1];
	assign brst  = ic656_y[2];
	assign st    = ic656_y[4];

	// IC673: inverters; gate 6 puts /HSY on VBLX while M/S is low. Gate 5 is unused.
	/* verilator lint_off UNUSEDSIGNAL */
	logic [6:1] ic673_y, ic673_oe;     // gate 5 unused; gates 1-4 always enabled
	/* verilator lint_on UNUSEDSIGNAL */
	logic       n_vblx_n;

	ttl_74ls368 ic673 (
		.g_n_i ({ms, 1'b0}),
		.a_i   ({hsy, 1'b1, n_csy_n, vsy_n, tl, vblx}),
		.y_o   (ic673_y),
		.y_oe  (ic673_oe)
	);
	assign n_vblx_n = ic673_y[1];
	assign tl_n     = ic673_y[2];
	assign vsy      = ic673_y[3];
	assign csy      = ic673_y[4];

	// 0xA1 read decode: IC676 NORs into IC675
	logic [4:1] ic676_y;
	logic [2:1] ic675_y;

	ttl_74ls02 ic676 (
		.y_o (ic676_y),
		.a_i ({1'b0, ic675_y[1], a_lat[2], rd2_n}),
		.b_i ({a_lat[6], a_lat[4], a_lat[3], a_lat[1]})
	);

	ttl_74ls20 ic675 (
		.a_i ({ic676_y[2], a_lat[0]}),
		.b_i ({ic676_y[4], a_lat[5]}),
		.c_i ({ic676_y[3], a_lat[7]}),
		.d_i ({ic676_y[1], 1'b1}),
		.y_o (ic675_y)
	);
	assign a1h_n = ic675_y[2];

	// ------------------------------------------------------------------
	// Keyboard IC657/IC654 and hand controls IC677/IC658
	// ------------------------------------------------------------------

	logic [3:0] ic657_y1_oe, ic657_y2_oe;
	logic [2:0] ic654_a_n;
	logic       ic654_gs_n;

	/* verilator lint_off UNUSEDSIGNAL */
	logic [3:0] ic657_y1, ic657_y2;    // open collector: always 0
	logic       ic654_eo_n;
	/* verilator lint_on UNUSEDSIGNAL */

	ttl_74ls156 ic657 (
		.c1_i    (p2[2]),
		.g1_n_i  (p1[2]),
		.b_i     (p2[1]),
		.y1_n_o  (ic657_y1),
		.y1_n_oe (ic657_y1_oe),
		.y2_n_o  (ic657_y2),
		.y2_n_oe (ic657_y2_oe),
		.a_i     (p2[0]),
		.g2_n_i  (p1[2]),
		.c2_n_i  (p2[2])
	);
	assign kb_row_n_o = ~{ic657_y1_oe, ic657_y2_oe};

	ttl_74ls148 ic654 (
		.i_n_i  (kb_col_n_i),          // R705 pull-ups
		.ei_n_i (1'b0),
		.a_n_o  (ic654_a_n),
		.gs_n_o (ic654_gs_n),
		.eo_n_o (ic654_eo_n)
	);

	// Rows J1-1 and J1-2 (15k pull-ups) enable the right and left sticks.
	/* verilator lint_off UNUSEDSIGNAL */
	logic [6:1] ic658_y, ic677_y;      // pin 9 not connected
	/* verilator lint_on UNUSEDSIGNAL */
	logic       ic658_oe, ic677_oe;

	ttl_74ls365 ic658 (
		.g1_n_i (rd_n),
		.a_i    ({joy_row0_n_i[3], joy_row0_n_i[4], 1'b1, joy_row0_n_i[2], joy_row0_n_i[1], joy_row0_n_i[0]}),
		.y_o    (ic658_y),
		.y_oe   (ic658_oe),
		.g2_n_i (kb_row_n_o[0])
	);

	ttl_74ls365 ic677 (
		.g1_n_i (rd_n),
		.a_i    ({joy_row1_n_i[3], joy_row1_n_i[4], 1'b1, joy_row1_n_i[2], joy_row1_n_i[1], joy_row1_n_i[0]}),
		.y_o    (ic677_y),
		.y_oe   (ic677_oe),
		.g2_n_i (kb_row_n_o[1])
	);

	// ------------------------------------------------------------------
	// Video clock: TEA1002 IC679 (G7400), or ce_vdc (Odyssey3)
	// ------------------------------------------------------------------

	logic [63:0] ic679_ss_dout;

	// The Odyssey3 build uses only CK's edges, so IC656 sees no CK level.
	generate
	if (IS_O3) begin : g_o3_clock
		assign ck            = 1'b0;
		assign ck_ce         = ce_vdc;
		assign ck_ce_fall    = ce_vdc_fall;
		assign ic679_ss_dout = 64'd0;
	end else begin : g_tea1002
		/* verilator lint_off UNUSEDSIGNAL */
		logic [4:0] lum, cvbs;         // analog outputs, not carried
		/* verilator lint_on UNUSEDSIGNAL */

		tea1002 #(.SS_BASE(SSW_IC679), .SAVESTATE(SAVESTATE)) ic679 (
			.clk                 (clk),
			.ce                  (ce_xv),
			.ce_fall             (ce_xv_fall),
			.inv_i               (1'b0),
			.r_i                 (vid_r0),
			.g_i                 (vid_g0),
			.b_i                 (vid_b0),
			.csync_n_i           (csy),
			.lum_o               (lum),
			.comp_video_o        (cvbs),
			.pal_switch_i        (l_2),
			.cbf_i               (brst),
			.clock_out_o         (ck),
			.clock_out_ce_o      (ck_ce),
			.clock_out_ce_fall_o (ck_ce_fall),
			.cblnk_i             (1'b0),
			.ss_din              (ss_din),
			.ss_addr             (ss_addr),
			.ss_wren             (ss_wren),
			.ss_rst              (ss_rst),
			.ss_dout             (ic679_ss_dout)
		);
	end
	endgenerate

	// G7400: CK_VIN = CK and IC660A /Q (IC656 gate 3). A rise passes only
	// while the gate is open, and only a passed rise gets its fall, so the
	// EF9340 sees whole clocks; a short pulse is dropped.
	// Odyssey3: CK_VIN toggles at every crystal edge while the gate is open
	// and drops low while it is shut, so it restarts on a rise.
	logic ck_vin_high;
	logic ck_vin_ce, ck_vin_ce_fall;

	generate
	if (IS_O3) begin : g_o3_ck_vin
		wire ck_any = ck_ce | ck_ce_fall;
		assign ck_vin_ce      = ck_any & n_ckgate & ~ck_vin_high;
		assign ck_vin_ce_fall = ck_any & ck_vin_high;
	end else begin : g_ck_vin
		assign ck_vin_ce      = ck_ce & n_ckgate;
		assign ck_vin_ce_fall = ck_ce_fall & ck_vin_high;
	end
	endgenerate

	// ------------------------------------------------------------------
	// VDC IC652
	// ------------------------------------------------------------------

	logic [7:0]  vdc_d_o;
	logic        vdc_d_oe, vdc_vbl_o, vdc_vbl_oe;
	logic [63:0] vdc_ss_dout;

	i8244 #(.VARIANT(IS_O3 ? 8244 : 8245), .SAVESTATE(SAVESTATE)) ic652 (
		.clk             (clk),
		.ce              (ck_ce),
		.ce_fall         (ck_ce_fall),
		.irq_n_o         (irq_n),
		.stb_i           (1'b0),        // pin 3 not drawn; taken as grounded
		.bg_o            (bg),
		.hsync_o         (hsy),
		.m_s_i           (ms),
		.hbl_o           (hbl),
		.vbl_i           (vblx),
		.vbl_o           (vdc_vbl_o),
		.vbl_oe          (vdc_vbl_oe),
		.cx_i            (cx),
		.l_o             (vdc_i),
		.cs_n_i          (p1[3]),
		.wr_n_i          (wr1_n),
		.rd_n_i          (rd2_n),
		.d_i             (db),
		.d_o             (vdc_d_o),
		.d_oe            (vdc_d_oe),
		.r_o             (vdc_r),
		.g_o             (vdc_g),
		.b_o             (vdc_b),
		.ale_i           (ale),
		.snd_o           (snd_o),
		.rom_wr_addr     (chr_wr_addr),
		.rom_wr_data     (chr_wr_data),
		.rom_wr_en       (chr_wr_en),
		.ss_din          (ss_din),
		.ss_addr         (ss_addr),
		.ss_wren         (ss_wren),
		.ss_rst          (ss_rst),
		.ss_dout         (vdc_ss_dout),
		.snd_level_o     (snd_level_o)
	);

	// ------------------------------------------------------------------
	// Vertical interrupt and master/slave latches IC659, IC660
	// ------------------------------------------------------------------

	logic [2:1]  ic659_q_n, ic660_q_n;

	/* verilator lint_off UNUSEDSIGNAL */
	logic [2:1]  ic659_q, ic660_q;     // only IC660 pin 9 (L/2) is used
	/* verilator lint_on UNUSEDSIGNAL */
	logic [63:0] ic659_ss_dout, ic660_ss_dout;

	// FF1: M/S goes low at the VBLX fall once power-on has settled, and MMP
	// sends it high again. FF2: the vertical interrupt, set by the VBLX rise
	// in master mode and cleared by a 0xA1 read.
	ttl_74ls74 #(.SS_BASE(SSW_IC659), .SAVESTATE(SAVESTATE)) ic659 (
		.clk     (clk),
		.clr_n_i ({a1h_n, mmp}),
		.d_i     ({ms, n_por}),
		.clk_i   ({vblx, n_vblx_n}),
		.pre_n_i (2'b11),
		.q_o     (ic659_q),
		.q_n_o   (ic659_q_n),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic659_ss_dout)
	);
	assign ms       = IS_O3 ? 1'b1 : ic659_q_n[1];   // Odyssey3: M/S tied high
	assign n_virq_n = ic659_q_n[2];

	// FF1: the VIN clock gate. FF2: L/2, HSY halved for the PAL switch.
	// Odyssey3 (tuned): pin 5's sync fall releases the gate on active lines,
	// as on the G7400, so its VP+ layer lines up as on the G7400; /BG keeps
	// the lock through the VBL, where composite sync is serrated.
	wire ckgate_clr_n = (IS_O3 && vblx) ? ic694_y[3] : hsy;

	ttl_74ls74 #(.SS_BASE(SSW_IC660), .SAVESTATE(SAVESTATE)) ic660 (
		.clk     (clk),
		.clr_n_i ({1'b1, ckgate_clr_n}),
		.d_i     ({n_half_n, 1'b1}),
		.clk_i   ({hsy, tl}),
		.pre_n_i (2'b11),
		.q_o     (ic660_q),
		.q_n_o   (ic660_q_n),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic660_ss_dout)
	);
	assign n_ckgate = ic660_q_n[1];
	assign n_half_n = ic660_q_n[2];
	assign l_2      = ic660_q[2];

	// ------------------------------------------------------------------
	// Line counter IC664 and timing PROM IC665
	// ------------------------------------------------------------------

	logic [3:0]  lc_lo, lc_hi;
	logic [63:0] ic664_ss_dout;
	logic [3:0]  prom_q;

	/* verilator lint_off UNUSEDSIGNAL */
	logic [1:0]  lc_unused;            // 2QC, 2QD not connected
	logic        prom_q_oe;            // /G1, /G2 grounded
	/* verilator lint_on UNUSEDSIGNAL */

	ttl_74ls393 #(.SS_BASE(SSW_IC664), .SAVESTATE(SAVESTATE)) ic664 (
		.clk     (clk),
		.a_i     ({lc_lo[3], tl_n}),
		.clr_i   (IS_O3 ? {2{n_vblx_n}} : {ms, ms}),
		.q1_o    (lc_lo),
		.q2_o    (lc_hi),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic664_ss_dout)
	);
	assign lc        = {lc_hi[1:0], lc_lo};
	assign lc_unused = lc_hi[3:2];

	generate
	if (IS_O3) begin : g_prom_o3
		tbp24s10 #(
			.ROM_INIT ("rtl/roms/data17.mem")
		) ic665 (
			.a_i    ({2'b00, lc}),
			.q_o    (prom_q),
			.q_oe   (prom_q_oe),
			.g1_n_i (1'b0),
			.g2_n_i (1'b0)
		);
	end else begin : g_prom
		tbp24s10 #(
			.ROM_INIT ("rtl/roms/data16.mem")
		) ic665 (
			.a_i    ({2'b00, lc}),
			.q_o    (prom_q),
			.q_oe   (prom_q_oe),
			.g1_n_i (1'b0),
			.g2_n_i (1'b0)
		);
	end
	endgenerate
	assign mmp       = prom_q[0];
	assign n_prom_o2 = prom_q[1];
	assign vsy_n     = prom_q[2];
	assign vsy1      = prom_q[3];

	// ------------------------------------------------------------------
	// EF9340 IC661, EF9341 IC662 and their RAMs IC666, IC667, IC671
	// ------------------------------------------------------------------

	logic [63:0] vin_ss_dout, gen_ss_dout;
	logic        vin_busy;
	logic [7:0]  gen_d_o, gen_a_o, gen_b_o;
	logic        gen_d_oe, gen_a_oe, gen_b_oe;

	/* verilator lint_off UNUSEDSIGNAL */
	logic        vin_tt_n;             // pin 16 not connected
	/* verilator lint_on UNUSEDSIGNAL */

	ef9340 #(.SS_BASE(SSW_VIN), .SAVESTATE(SAVESTATE)) ic661 (
		.clk      (clk),
		.ce       (ck_vin_ce),
		.ce_fall  (ck_vin_ce_fall),
		.a_i      (ta),
		.ve_n_i   (ve_n),
		.c_t_i    (a_lat[1]),
		.b_o      (b_vin),
		.g_o      (g_vin),
		.r_o      (r_vin),
		.i_o      (i_vin),
		.sm_n_o   (sm_n),
		.sg_n_o   (sg_n),
		.st_n_o   (st_n),
		.r_wi_o   (r_wi),
		.tt_n_o   (vin_tt_n),
		.syt_i    (vsy1),
		.b_i      (tb[7:5]),
		.res_n_i  (1'b1),               // tied high: never reset by the board
		.tl_o     (tl),
		.adr_o    (ad),
		.ss_din   (ss_din),
		.ss_addr  (ss_addr),
		.ss_wren  (ss_wren),
		.ss_rst   (ss_rst),
		.ss_dout  (vin_ss_dout),
		.ss_busy (vin_busy)
	);

	// SG and SM by function; the drawing and data sheet swap pins 7 and 8.
	ef9341 #(.SS_BASE(SSW_GEN), .SAVESTATE(SAVESTATE)) ic662 (
		.clk      (clk),
		.adr_i    (ad[3:0]),
		.r_wi_i   (r_wi),
		.sg_n_i   (sg_n),
		.sm_n_i   (sm_n),
		.b_i      (tb),
		.b_o      (gen_b_o),
		.b_oe     (gen_b_oe),
		.st_n_i   (st_n),
		.ve_n_o   (ve_n),
		.cs_n_i   (p1[5]),
		.e_i      (e),
		.b_a_i    (a_lat[0]),
		.r_w_i    (a_lat[2]),
		.c_t_i    (a_lat[1]),
		.d_i      (db),
		.d_o      (gen_d_o),
		.d_oe     (gen_d_oe),
		.a_i      (ta),
		.a_o      (gen_a_o),
		.a_oe     (gen_a_oe),
		.ss_din   (ss_din),
		.ss_addr  (ss_addr),
		.ss_wren  (ss_wren),
		.ss_rst   (ss_rst),
		.ss_dout  (gen_ss_dout)
	);

	// Page RAMs: A10 grounded, so 1K of each is used.
	logic [7:0] ic666_q, ic667_q, ic671_q;
	logic       ic666_oe, ic667_oe, ic671_oe;
	logic [7:0] ic666_mem_dout, ic667_mem_dout, ic671_mem_dout;

	ram2128 #(.SS_MEM_TYPE(int'(SS_MEM_PLUS_RAM)), .SS_MEM_BASE(0), .SAVESTATE(SAVESTATE)) ic666 (
		.clk         (clk),
		.a_i         ({1'b0, ad}),
		.io_i        (ta),
		.io_o        (ic666_q),
		.io_oe       (ic666_oe),
		.cs_n_i      (sm_n),
		.oe_n_i      (1'b0),
		.we_n_i      (r_wi),
		.ss_rst      (ss_rst),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren),
		.ss_mem_dout (ic666_mem_dout)
	);

	ram2128 #(.SS_MEM_TYPE(int'(SS_MEM_PLUS_RAM)), .SS_MEM_BASE(2048), .SAVESTATE(SAVESTATE)) ic667 (
		.clk         (clk),
		.a_i         ({1'b0, ad}),
		.io_i        (tb),
		.io_o        (ic667_q),
		.io_oe       (ic667_oe),
		.cs_n_i      (sm_n),
		.oe_n_i      (1'b0),
		.we_n_i      (r_wi),
		.ss_rst      (ss_rst),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren),
		.ss_mem_dout (ic667_mem_dout)
	);

	// IC669 holds TB0-TB6 and TA7 from each page read; IC663 picks the
	// extension RAM's A5-A8 by AD3. IC669 is not saved: the VIN is quiet at
	// the park, and the SM rise of the next page read refills it before the
	// slice cycle uses it.
	/* verilator lint_off UNUSEDSIGNAL */
	logic [63:0] ic669_ss_dout;            // unsaved: always 0
	/* verilator lint_on UNUSEDSIGNAL */

	/* verilator lint_off UNUSEDSIGNAL */
	logic ic669_q_oe;                  // /OC tied low through R708
	/* verilator lint_on UNUSEDSIGNAL */

	ttl_74ls374 #(.SAVESTATE(1'b0)) ic669 (
		.clk     (clk),
		.oc_n_i  (1'b0),
		.q_o     (xq),
		.q_oe    (ic669_q_oe),
		.d_i     ({ta[7], tb[6:0]}),
		.clk_i   (sm_n),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic669_ss_dout)
	);

	ttl_74ls157 ic663 (
		.s_i   (ad[3]),
		.a_i   ({xq[6], xq[5], ad[1], ad[2]}),
		.b_i   ({1'b0,  1'b0,  xq[6], xq[5]}),
		.y_o   (xa),
		.g_n_i (1'b0)
	);

	ram2128 #(.SS_MEM_TYPE(int'(SS_MEM_PLUS_RAM)), .SS_MEM_BASE(4096), .SAVESTATE(SAVESTATE)) ic671 (
		.clk         (clk),
		.a_i         ({xq[7], ad[0], xa, xq[4:0]}),
		.io_i        (ta),
		.io_o        (ic671_q),
		.io_oe       (ic671_oe),
		.cs_n_i      (n_xcs),
		.oe_n_i      (1'b0),
		.we_n_i      (r_wi),
		.ss_rst      (ss_rst),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren),
		.ss_mem_dout (ic671_mem_dout)
	);

	// ------------------------------------------------------------------
	// Colour mix: 8243 IC672 masks, IC674/IC678 selects, IC680 pixel mux
	// ------------------------------------------------------------------

	logic [3:0]  x_p2_o, x_p4_o, x_p5_o, x_p6_o, x_p7_o;
	logic        x_p2_oe, x_p4_oe, x_p5_oe, x_p6_oe, x_p7_oe;
	logic [63:0] ic672_ss_dout;

	i8243 #(.SS_BASE(SSW_IO8243)) ic672 (
		.clk     (clk),
		.p5_i    (p5),
		.p5_o    (x_p5_o),
		.p5_oe   (x_p5_oe),
		.p4_i    (p4),
		.p4_o    (x_p4_o),
		.p4_oe   (x_p4_oe),
		.cs_n_i  (1'b0),                // R709 to GND
		.prog_i  (prog),
		.p2_i    (p2[3:0]),
		.p2_o    (x_p2_o),
		.p2_oe   (x_p2_oe),
		.p7_i    (p7),
		.p7_o    (x_p7_o),
		.p7_oe   (x_p7_oe),
		.p6_i    (p6),
		.p6_o    (x_p6_o),
		.p6_oe   (x_p6_oe),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic672_ss_dout)
	);

	// Undriven ports float to the '151 inputs, which read 1.
	assign p4 = x_p4_o | {4{~x_p4_oe}};
	assign p5 = x_p5_o | {4{~x_p5_oe}};
	assign p6 = x_p6_o | {4{~x_p6_oe}};
	assign p7 = x_p7_o | {4{~x_p7_oe}};

	/* verilator lint_off UNUSEDSIGNAL */
	logic ic674_y, ic678_y;
	/* verilator lint_on UNUSEDSIGNAL */

	// VIN colour masks (ports 5, 4): W is CX
	ttl_74ls151 ic674 (
		.d_i   ({p4, p5}),
		.y_o   (ic674_y),
		.w_o   (cx),
		.g_n_i (1'b0),
		.c_i   (b_vin),
		.b_i   (g_vin),
		.a_i   (r_vin)
	);

	// 8245 colour masks (ports 7, 6), enabled by ST: W low shows the 8245
	ttl_74ls151 ic678 (
		.d_i   ({p6, p7}),
		.y_o   (ic678_y),
		.w_o   (s_sel),
		.g_n_i (st),
		.c_i   (vdc_b),
		.b_i   (vdc_g),
		.a_i   (vdc_r)
	);

	ttl_74ls157 ic680 (
		.s_i   (s_sel),
		.a_i   ({vdc_b, vdc_g, vdc_r, i1}),
		.b_i   ({b_vin, g_vin, r_vin, cx}),
		.y_o   ({vid_b0, vid_g0, vid_r0, vid_i0}),
		.g_n_i (cblk)
	);

	// ------------------------------------------------------------------
	// Reset C783 and power-on C782 networks
	// ------------------------------------------------------------------

	logic [63:0] c783_ss_dout, c782_ss_dout;

	rc_reset #(.HOLD(RST_HOLD), .SS_BASE(SSW_C783), .SAVESTATE(SAVESTATE)) c783 (
		.clk         (clk),
		.ce          (ce_cpu),
		.discharge_i (reset_key_i),
		.q_o         (rst_n),
		.ss_din      (ss_din),
		.ss_addr     (ss_addr),
		.ss_wren     (ss_wren),
		.ss_rst      (ss_rst),
		.ss_dout     (c783_ss_dout)
	);

	// R734/C782 hold IC659 D1 low after power-on, so the first frames run
	// with the 8245 as master.
	rc_reset #(.HOLD(POR_HOLD), .SS_BASE(SSW_C782), .SAVESTATE(SAVESTATE)) c782 (
		.clk         (clk),
		.ce          (ce_cpu),
		.discharge_i (1'b0),
		.q_o         (n_por),
		.ss_din      (ss_din),
		.ss_addr     (ss_addr),
		.ss_wren     (ss_wren),
		.ss_rst      (ss_rst),
		.ss_dout     (c782_ss_dout)
	);

	// ------------------------------------------------------------------
	// Shared nets. A low wins and an undriven bit reads 1 where a pull-up
	// or an LS input sits on it; MOS-only lines keep their last level.
	// ------------------------------------------------------------------

	// DB: 8048, VDC, 6810, both sticks (DB0-DB4), EF9341, cartridge
	logic [4:0] joy_db;
	assign joy_db = ({ic658_y[5], ic658_y[6], ic658_y[3], ic658_y[2], ic658_y[1]} | {5{~ic658_oe}})
	              & ({ic677_y[5], ic677_y[6], ic677_y[3], ic677_y[2], ic677_y[1]} | {5{~ic677_oe}});

	assign db = (cpu_db_o | {8{~cpu_db_oe}})
	          & (vdc_d_o  | {8{~vdc_d_oe}})
	          & ({ram_d_o[0], ram_d_o[1], ram_d_o[2], ram_d_o[3], ram_d_o[4], ram_d_o[5], ram_d_o[6], ram_d_o[7]} | {8{~ram_d_oe}})
	          & {3'b111, joy_db}
	          & (gen_d_o  | {8{~gen_d_oe}})
	          & (cart_up_i.db_o | {8{~cart_up_i.db_oe}});

	// T0: no pull-up, so it reads 0 with nobody driving.
	assign t0 = (cpu_t0_oe | cart_up_i.t0_oe)
	          & (cpu_t0_o | ~cpu_t0_oe) & (cart_up_i.t0_o | ~cart_up_i.t0_oe);

	// P1: the 8048's weak pull-ups hold undriven pins high.
	assign p1 = cpu_p1_o | ~cpu_p1_oe;

	// P2: 8243 on P20-P23 during reads; IC654 drives P24-P27 at all times.
	assign p2[3:0] = (cpu_p2_o[3:0] | ~cpu_p2_oe[3:0]) & (x_p2_o | {4{~x_p2_oe}});
	assign p2[7:4] = (cpu_p2_o[7:4] | ~cpu_p2_oe[7:4]) & {ic654_a_n, ic654_gs_n};

	// VBLX: the 8245 in master mode, IC673 gate 6 in slave mode
	assign vblx = (vdc_vbl_o | ~vdc_vbl_oe) & (ic673_y[6] | ~ic673_oe[6]);

	// TA, TB: TA7 and TB0-TB6 go to IC669 (LS inputs) and float high;
	// TA0-TA6 and TB7 reach only MOS inputs and keep their last level.
	logic       ta_drv, tb_drv;
	logic [7:0] ta_val, tb_val;
	logic [6:0] ta_hold;
	logic       tb7_hold;

	assign ta_drv = gen_a_oe | ic666_oe | ic671_oe;
	assign tb_drv = gen_b_oe | ic667_oe;
	assign ta_val = (gen_a_o | {8{~gen_a_oe}}) & (ic666_q | {8{~ic666_oe}}) & (ic671_q | {8{~ic671_oe}});
	assign tb_val = (gen_b_o | {8{~gen_b_oe}}) & (ic667_q | {8{~ic667_oe}});
	assign ta     = ta_drv ? ta_val : {1'b1, ta_hold};
	assign tb     = tb_drv ? tb_val : {tb7_hold, 7'h7F};

	// Board word: the CK_VIN level. The held bus lines are not saved: a
	// load clears them, and only a VIN cycle that drives the bus first reads
	// them.
	logic [63:0] nets_ss_dout;
	logic        nets_saved, nets_load;

	ss_state #(
		.ADDR      (SSW_NETS),
		.BITS      (1),
		.SAVESTATE (SAVESTATE)
	) u_ss_nets (
		.clk     (clk),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (nets_ss_dout),
		.live    (ck_vin_high),
		.saved   (nets_saved),
		.load    (nets_load)
	);

	always_ff @(posedge clk) begin
		if (nets_load) begin
			ta_hold     <= 7'd0;
			tb7_hold    <= 1'b0;
			ck_vin_high <= nets_saved;
		end else begin
			ta_hold  <= ta[6:0];
			tb7_hold <= tb[7];
			if (ck_vin_ce)
				ck_vin_high <= 1'b1;
			else if (ck_vin_ce_fall)
				ck_vin_high <= 1'b0;
		end
	end

	// ------------------------------------------------------------------
	// Board edge
	// ------------------------------------------------------------------

	assign cart_down_o.a      = {p2[3:0], a_lat};
	assign cart_down_o.db     = db;
	assign cart_down_o.psen_n = psen_n;
	assign cart_down_o.wr_n   = wr2_n;
	assign cart_down_o.e      = cs;
	assign cart_down_o.p14    = p1[4];
	assign cart_down_o.p11    = p1[1];
	assign cart_down_o.p10    = p1[0];
	assign cart_down_o.t0     = t0;
	assign cart_down_o.spr    = O2_SPR_DOWN_IDLE;
	wire   unused_cart_spr    = ^cart_up_i.spr;     // speech bus: Voice slot only

	assign video_o.r       = vid_r0;
	assign video_o.g       = vid_g0;
	assign video_o.b       = vid_b0;
	assign video_o.l       = vid_i0;
	assign video_o.blank   = cblk;
	assign video_o.csync_n = csy;
	assign video_o.hsync   = hsy;
	assign video_o.hbl     = hbl;
	assign video_o.vbl     = vblx;
	assign video_o.ce_pix  = ck_ce | ck_ce_fall;

	// Savestate park window: the VDC's own VBL (M/S high) from its second
	// line (HBL rises counted). The VIN's ss_busy holds the park off while
	// it reads a display window or runs an access.
	logic       win_hbl_q;
	logic [4:0] win_line;

	always_ff @(posedge clk) begin
		win_hbl_q <= hbl;
		if (ss_rst || !(vblx && ms))
			win_line <= 5'd0;
		else if (hbl && !win_hbl_q && win_line != 5'd31)
			win_line <= win_line + 5'd1;
	end

	assign ss_window = vblx && ms && (win_line != 5'd0);

	assign ss_busy = vin_busy;

	// Savestate readback: one source per address window and region type.
	always_comb begin
		if (ss_addr >= 10'(SSW_CPU) && ss_addr < 10'(SSW_CPU + SSW_CPU_N))
			ss_dout = cpu_ss_dout;
		else if (ss_addr >= 10'(SSW_VDC_REGS) && ss_addr < 10'(SSW_VDC_CORE + SSW_VDC_CORE_N))
			ss_dout = vdc_ss_dout;
		else if (ss_addr >= 10'(SSW_IO8243) && ss_addr < 10'(SSW_IO8243 + SSW_IO8243_N))
			ss_dout = ic672_ss_dout;
		else if (ss_addr >= 10'(SSW_VIN) && ss_addr < 10'(SSW_VIN + SSW_VIN_N))
			ss_dout = vin_ss_dout;
		else if (ss_addr >= 10'(SSW_GEN) && ss_addr < 10'(SSW_GEN + SSW_GEN_N))
			ss_dout = gen_ss_dout;
		else begin
			case (ss_addr)
				10'(SSW_IC659): ss_dout = ic659_ss_dout;
				10'(SSW_IC660): ss_dout = ic660_ss_dout;
				10'(SSW_IC664): ss_dout = ic664_ss_dout;
				10'(SSW_IC679): ss_dout = ic679_ss_dout;
				10'(SSW_C783):  ss_dout = c783_ss_dout;
				10'(SSW_C782):  ss_dout = c782_ss_dout;
				10'(SSW_NETS):  ss_dout = nets_ss_dout;
				default:        ss_dout = 64'd0;
			endcase
		end
	end

	// The three page RAMs share region 2, 2 KB each.
	always_comb begin
		case (ss_mem_type)
			SS_MEM_CPU_RAM: ss_mem_dout = cpu_mem_dout;
			SS_MEM_EXT_RAM: ss_mem_dout = ram_mem_dout;
			SS_MEM_PLUS_RAM:
				case (ss_mem_addr[12:11])
					2'd0:    ss_mem_dout = ic666_mem_dout;
					2'd1:    ss_mem_dout = ic667_mem_dout;
					2'd2:    ss_mem_dout = ic671_mem_dout;
					default: ss_mem_dout = 8'd0;
				endcase
			default: ss_mem_dout = 8'd0;
		endcase
	end

	assign dbg_ale_o  = ale;
	assign dbg_rd_n_o = rd_n;
	assign dbg_wr_n_o = wr1_n;

	// IDENTIF goes only to the encoder plug; the rest are unused on one build.
	/* verilator lint_off UNUSEDSIGNAL */
	logic unused_nets;
	assign unused_nets = identif ^ l_2 ^ brst ^ ce_xv ^ ce_xv_fall ^ ce_vdc ^ ce_vdc_fall;
	/* verilator lint_on UNUSEDSIGNAL */

endmodule
