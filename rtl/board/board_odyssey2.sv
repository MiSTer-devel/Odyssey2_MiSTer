// Copyright (c) 2026 Jamie Blanks

// Magnavox Odyssey2 main board (BJ/BK7600), service manual 6510 sheets
// 6510-7 and 6510-8. Instances carry the board's IC designators.
//
//   IC7 8048 ──DB──┬── IC5 8244 (own ALE latch)
//                  ├── IC10/IC11 '175 ── A0-A7 (latched on ALE fall via Q3)
//                  ├── IC9 6810 RAM (P14, A7, XSEL)
//                  ├── IC8/IC14 '365 sticks (row 1 / row 0, on RD)
//                  └── cartridge J1
//   P20-P22 ── IC12 '156 ── keyboard rows      columns ── IC13 '148 ── P24-P27
//
// The crystal, the IC2 dividers and the x3 tank live in o2_clocks; the
// colour encoder IC1 and the RF module are the board edge (video_o).
// Undriven DB bits read 1 (RN1, R2); undriven T0 reads 0 (C47 only).

module board_odyssey2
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
	output logic          ss_window,      // a save may park: own VBL, from its second line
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

	// About 0.7 x 200 kOhm x 1 uF of 5.369 MHz XTAL rises (inferred).
	localparam integer HOLD = (RESET_HOLD != 0) ? RESET_HOLD : 751_705;

	//------------------------------------------------------------------
	// Nets
	//------------------------------------------------------------------
	logic [7:0] db;                       // DB0-DB7, RN1 and R2 pull-ups
	logic       t0;                       // T0, C47 to ground
	logic [7:0] p1, p2;                   // P10-P17, P20-P27
	logic       rd_n, wr_n, psen_n, ale;
	logic       reset_n;
	logic       vdc_intr_n, vdc_rd_n, xwr_n, xsel;
	logic       csync, burst, hblank, vblank, blank;
	logic       vdc_l, vdc_l_n, lum, vdc_r, vdc_g, vdc_b, snd;
	logic       latch_clk;
	logic [7:0] a;                        // A0-A7 latched
	logic       joyr_en_n, joyl_en_n;

	// Drivers on DB and T0.
	logic [7:0] cpu_db_o, vdc_d_o, ram_d_o, ram_db;
	logic       cpu_db_oe, vdc_d_oe, ram_d_oe;
	logic [6:1] ic8_y, ic14_y;
	logic       ic8_oe, ic14_oe;
	logic [7:0] ic8_db, ic14_db;
	logic       cpu_t0_o, cpu_t0_oe;
	logic [7:0] cpu_p1_o, cpu_p1_oe, cpu_p2_o, cpu_p2_oe;
	logic [2:0] ic13_a_n;
	logic       ic13_gs_n;
	logic [3:0] ic12_y1_oe, ic12_y2_oe;

	// Each 74LS365 output pin to its DB bit: Y2 DB3, Y3 DB4, Y4 DB2, Y5 DB1, Y6 DB0.
	assign ic8_db  = {3'b111, ic8_y[3],  ic8_y[2],  ic8_y[4],  ic8_y[5],  ic8_y[6]};
	assign ic14_db = {3'b111, ic14_y[3], ic14_y[2], ic14_y[4], ic14_y[5], ic14_y[6]};

	// RAM data pins are wired in a scrambled order: D0-D6 = DB6-DB0, D7 = DB7.
	assign ram_db = {ram_d_o[7], ram_d_o[0], ram_d_o[1], ram_d_o[2],
	                 ram_d_o[3], ram_d_o[4], ram_d_o[5], ram_d_o[6]};

	always_comb begin
		db = 8'hFF;
		if (cpu_db_oe)       db = db & cpu_db_o;
		if (vdc_d_oe)        db = db & vdc_d_o;
		if (ram_d_oe)        db = db & ram_db;
		if (ic8_oe)          db = db & ic8_db;
		if (ic14_oe)         db = db & ic14_db;
		if (cart_up_i.db_oe) db = db & cart_up_i.db_o;
	end

	assign t0 = (cpu_t0_oe | cart_up_i.t0_oe)
	          & (cpu_t0_o | ~cpu_t0_oe) & (cart_up_i.t0_o | ~cart_up_i.t0_oe);

	// Quasi-bidirectional ports: undriven bits sit on the 8048's weak pull-up.
	assign p1 = cpu_p1_o | ~cpu_p1_oe;
	assign p2 = (cpu_p2_o | ~cpu_p2_oe) & {ic13_a_n, ic13_gs_n, 4'hF};

	// Q3: NPN inverter from ALE to the latch clock (R43, C48, R44 pull-up).
	assign latch_clk = ~ale;

	// Scan rows 0 and 1 pull the right and left stick enables low; R52 and
	// R53 pull them up. The junction to IC12 is not printed (inferred).
	assign joyr_en_n = ~ic12_y2_oe[0];
	assign joyl_en_n = ~ic12_y2_oe[1];

	//------------------------------------------------------------------
	// IC7 8048
	//------------------------------------------------------------------
	logic [63:0] ic7_ss, ic5_ss, rst_ss;
	/* verilator lint_off UNUSEDSIGNAL */
	logic [63:0] ic10_ss, ic11_ss;          // unsaved latches: always 0
	/* verilator lint_on UNUSEDSIGNAL */
	logic [7:0]  ic7_mem, ic9_mem;

	mcs48 #(
		.VARIANT (8048),
		.ROM_INIT("rtl/roms/data0.mem"),
		.ROM_MIF ("rtl/roms/data0.mif"),
		.SS_BASE (SSW_CPU),
		.SAVESTATE (SAVESTATE)
	) IC7 (
		.clk        (clk),
		.ce         (ce_cpu),
		.ce_fall    (ce_cpu_fall),
		.t0_i       (t0),
		.t0_o       (cpu_t0_o),
		.t0_oe      (cpu_t0_oe),
		.reset_n_i  (reset_n),
		.sstep_n_i  (1'b1),
		.int_n_i    (vdc_intr_n),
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
		.t1_i       (blank),
		.rom_wr_addr(bios_wr_addr),
		.rom_wr_data(bios_wr_data),
		.rom_wr_en  (bios_wr_en),
		.ss_din     (ss_din),
		.ss_addr    (ss_addr),
		.ss_wren    (ss_wren),
		.ss_rst     (ss_rst),
		.ss_dout    (ic7_ss),
		.ss_ready   (ss_ready),
		.ss_mem_type(ss_mem_type),
		.ss_mem_addr(ss_mem_addr),
		.ss_mem_din (ss_mem_din),
		.ss_mem_wren(ss_mem_wren),
		.ss_mem_dout(ic7_mem)
	);

	// RESET: C28 to ground with the 8048's internal pull-up; the RESET key
	// discharges it through R16.
	rc_reset #(.HOLD(HOLD), .SS_BASE(SSW_BOARD + 0), .SAVESTATE(SAVESTATE)) C28 (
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
	// IC5 8244 VDC, master mode
	//------------------------------------------------------------------
	i8244 #(.VARIANT(8244), .SAVESTATE(SAVESTATE)) IC5 (
		.clk            (clk),
		.ce             (ce_vdc),
		.ce_fall        (ce_vdc_fall),
		.irq_n_o        (vdc_intr_n),
		.stb_i          (1'b0),
		.bg_o           (burst),
		.hsync_o        (csync),
		.m_s_i          (1'b1),
		.hbl_o          (hblank),
		.vbl_i          (vblank),
		.vbl_o          (vblank),
		.vbl_oe         (),
		.cx_i           (1'b0),
		.l_o            (vdc_l),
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
		.ss_dout        (ic5_ss),
		.snd_level_o    (snd_level_o)
	);

	//------------------------------------------------------------------
	// Glue: IC3 74LS32, IC4 74LS00
	//------------------------------------------------------------------
	logic [4:1] ic3_y, ic4_y;

	ttl_74ls32 IC3 (
		.a_i ({rd_n,  1'b1, vblank, wr_n}),
		.b_i ({p1[6], 1'b1, hblank, p1[6]}),
		.y_o (ic3_y)
	);
	assign xwr_n    = ic3_y[1];
	assign blank    = ic3_y[2];
	assign vdc_rd_n = ic3_y[4];

	ttl_74ls00 IC4 (
		.a_i ({vdc_l, 1'b1, xwr_n, vdc_l_n}),
		.b_i ({vdc_l, 1'b1, rd_n,  p1[7]}),
		.y_o (ic4_y)
	);
	assign lum     = ic4_y[1];
	assign xsel    = ic4_y[2];
	assign vdc_l_n = ic4_y[4];

	//------------------------------------------------------------------
	// IC10, IC11 74LS175: A0-A7 from DB on the latch clock rise. Not saved:
	// every ALE fall refills them before PSEN, RD or WR.
	//------------------------------------------------------------------
	logic [4:1] ic10_q, ic11_q;

	ttl_74ls175 #(.SAVESTATE(1'b0)) IC10 (
		.clk     (clk),
		.clr_n_i (1'b1),
		.q_o     (ic10_q),
		.q_n_o   (),
		.d_i     ({db[3], db[4], db[6], db[5]}),
		.clk_i   (latch_clk),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic10_ss)
	);

	ttl_74ls175 #(.SAVESTATE(1'b0)) IC11 (
		.clk     (clk),
		.clr_n_i (1'b1),
		.q_o     (ic11_q),
		.q_n_o   (),
		.d_i     ({db[7], db[0], db[1], db[2]}),
		.clk_i   (latch_clk),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ic11_ss)
	);

	assign a = {ic11_q[4], ic10_q[2], ic10_q[1], ic10_q[3], ic10_q[4], ic11_q[1], ic11_q[2], ic11_q[3]};

	//------------------------------------------------------------------
	// IC9 MCM6810, address and data pins in the board's scrambled order
	//------------------------------------------------------------------
	mcm6810 #(.SS_MEM_TYPE(int'(SS_MEM_EXT_RAM)), .SS_MEM_BASE(0), .SAVESTATE(SAVESTATE)) IC9 (
		.clk         (clk),
		.d_i         ({db[7], db[0], db[1], db[2], db[3], db[4], db[5], db[6]}),
		.d_o         (ram_d_o),
		.d_oe        (ram_d_oe),
		.cs0_i       (1'b1),
		.cs1_n_i     (p1[4]),
		.cs2_n_i     (1'b0),
		.cs3_i       (xsel),
		.cs4_n_i     (1'b0),
		.cs5_n_i     (a[7]),
		.r_w_i       (xwr_n),
		.a_i         ({a[0], a[1], a[2], a[3], a[4], a[5], a[6]}),
		.ss_rst      (ss_rst),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren),
		.ss_mem_dout (ic9_mem)
	);

	//------------------------------------------------------------------
	// Keyboard: IC12 74LS156 rows, IC13 74LS148 columns
	//------------------------------------------------------------------
	ttl_74ls156 IC12 (
		.c1_i    (p2[2]),
		.g1_n_i  (p1[2]),
		.b_i     (p2[1]),
		.y1_n_o  (),
		.y1_n_oe (ic12_y1_oe),
		.y2_n_o  (),
		.y2_n_oe (ic12_y2_oe),
		.a_i     (p2[0]),
		.g2_n_i  (p1[2]),
		.c2_n_i  (p2[2])
	);

	// J7-1..6 = 2Y0-2Y3, 1Y0, 1Y1. 1Y2 is NC and 1Y3 a stub: no connector pin.
	assign kb_row_n_o = {2'b11, ~ic12_y1_oe[1:0], ~ic12_y2_oe};

	ttl_74ls148 IC13 (
		.i_n_i  (kb_col_n_i),
		.ei_n_i (1'b0),
		.a_n_o  (ic13_a_n),
		.gs_n_o (ic13_gs_n),
		.eo_n_o ()
	);

	//------------------------------------------------------------------
	// Sticks: IC14 right (J5, scan row 0), IC8 left (J4, scan row 1)
	//------------------------------------------------------------------
	// Buffer inputs: A2 left, A3 action, A4 down, A5 right, A6 up; A1 not connected.
	ttl_74ls365 IC14 (
		.g1_n_i (joyr_en_n),
		.a_i    ({joy_row0_n_i[0], joy_row0_n_i[1], joy_row0_n_i[2], joy_row0_n_i[4], joy_row0_n_i[3], 1'b1}),
		.y_o    (ic14_y),
		.y_oe   (ic14_oe),
		.g2_n_i (rd_n)
	);

	ttl_74ls365 IC8 (
		.g1_n_i (joyl_en_n),
		.a_i    ({joy_row1_n_i[0], joy_row1_n_i[1], joy_row1_n_i[2], joy_row1_n_i[4], joy_row1_n_i[3], 1'b1}),
		.y_o    (ic8_y),
		.y_oe   (ic8_oe),
		.g2_n_i (rd_n)
	);

	//------------------------------------------------------------------
	// Board edge
	//------------------------------------------------------------------
	assign cart_down_o.a      = {p2[3:0], a};
	assign cart_down_o.db     = db;
	assign cart_down_o.psen_n = psen_n;
	assign cart_down_o.wr_n   = xwr_n;
	assign cart_down_o.e      = xsel;
	assign cart_down_o.p14    = p1[4];
	assign cart_down_o.p11    = p1[1];
	assign cart_down_o.p10    = p1[0];
	assign cart_down_o.t0     = t0;
	assign cart_down_o.spr    = O2_SPR_DOWN_IDLE;
	wire   unused_cart_spr    = ^cart_up_i.spr;     // speech bus: Voice slot only

	// IC1 encoder inputs. Pin 5 is composite sync, high during sync as the
	// 8244 model drives it (the drawing gives no polarity).
	assign video_o.r       = vdc_r;
	assign video_o.g       = vdc_g;
	assign video_o.b       = vdc_b;
	assign video_o.l       = lum;
	assign video_o.blank   = blank;
	assign video_o.csync_n = ~csync;
	assign video_o.hsync   = csync;
	assign video_o.hbl     = hblank;
	assign video_o.vbl     = vblank;
	assign video_o.ce_pix  = ce_vdc | ce_vdc_fall;

	assign snd_o = snd;

	// Savestate park window: lines counted by HBL rises inside the VBL.
	logic       win_hbl_q;
	logic [4:0] win_line;

	always_ff @(posedge clk) begin
		win_hbl_q <= hblank;
		if (ss_rst || !vblank)
			win_line <= 5'd0;
		else if (hblank && !win_hbl_q && win_line != 5'd31)
			win_line <= win_line + 5'd1;
	end

	assign ss_window = vblank && (win_line != 5'd0);

	assign ss_busy = 1'b0;

	// Savestate readback: one source per address window and region type.
	always_comb begin
		if (ss_addr >= 10'(SSW_CPU) && ss_addr < 10'(SSW_CPU + SSW_CPU_N))
			ss_dout = ic7_ss;
		else if (ss_addr >= 10'(SSW_VDC_REGS) && ss_addr < 10'(SSW_VDC_CORE + SSW_VDC_CORE_N))
			ss_dout = ic5_ss;
		else if (ss_addr == 10'(SSW_BOARD + 0))
			ss_dout = rst_ss;
		else
			ss_dout = 64'd0;
	end

	always_comb begin
		case (ss_mem_type)
			SS_MEM_CPU_RAM: ss_mem_dout = ic7_mem;
			SS_MEM_EXT_RAM: ss_mem_dout = ic9_mem;
			default:        ss_mem_dout = 8'd0;
		endcase
	end

	assign dbg_ale_o  = ale;
	assign dbg_rd_n_o = rd_n;
	assign dbg_wr_n_o = wr_n;

	/* verilator lint_off UNUSEDSIGNAL */
	logic unused;
	assign unused = &{1'b0, burst, cart_up_i.b_gnd, ic12_y1_oe[3:2], ic8_y[1], ic14_y[1], p1[5], ic3_y[3], ic4_y[3]};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule
