// Copyright (c) 2026 Jamie Blanks

// C7010 panel B, the box: NSC800 with its own crystal, 8K ROM, 2K RAM and
// the two one-byte latches that are the only path to the 8048.
//
//   X770 4.433619 MHz ──> IC752 NSC800 XIN (CLK = XIN / 2)
//   AD0-AD7 ──IC768 8212 (output mode, open while ALE is high)──> A0-A7
//   A13-A15 ──IC764 '138, enabled by IO/M# low──> Y0#, Y1#, Y7#
//     Y0# OR RD# (IC762a) ──> IC756 ROM CE#     0000-1FFF
//     Y7#                ──> IC754 RAM CS#     E000-FFFF, A0-A10, mirrored
//   IO/M# ──IC760a──> IO#
//     IO# OR RD# (IC762d)             ──> IC766 '374 OE#   IN  A,(n)
//     IO# OR WR# (IC762c) ──IC760b──> IC767 8212 STB       OUT (n),A
//   cable LE  ──> IC766 CLK, D = DB      the 8048's byte, taken at the end
//                                         of its write
//   cable OE# ──> IC767 DS1#, DO = DB    the NSC800's byte, read by the 8048
//
// I/O ignores the port number. There are no flags and no interrupts either
// way: both programs poll. RESET IN# comes from P11 through the cable.
//
// AD0-AD7 have 3k3 pull-ups, so an undriven bit reads 1. A8-A15 and IO/M#
// float while the NSC800 is in reset; RD# and WR# stay high then, so
// nothing reads them. BREQ# is tied high, so the bus is never released.
// Socket IC757 (EPROM option) is empty on this build.

module c7010_box #(
	parameter     ROM_INIT  = "rtl/roms/data11.mem",
	parameter     ROM_MIF   = "rtl/roms/data11.mif",
	parameter bit SAVESTATE = 1'b1       // 0: no savestate words or region port
) (
	input  logic        clk,
	input  logic        x770_ce,         // X770: one clk per XIN rise

	// Cable from panel A, by pin
	input  logic        cbl_reset_n_i,   // 1  RESET#
	input  logic        cbl_oe_n_i,      // 2  OE#
	input  logic [7:0]  cbl_d_i,         // 3-10 D0-D7
	output logic [7:0]  cbl_d_o,
	output logic        cbl_d_oe,
	input  logic        cbl_le_i,        // 11 LE

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout,
	output logic        ss_ready,        // NSC800 between instructions

	input  logic [2:0]  ss_mem_type,
	input  logic [14:0] ss_mem_addr,
	input  logic [7:0]  ss_mem_din,
	input  logic        ss_mem_wren,
	output logic [7:0]  ss_mem_dout
);
	`include "ss_map.svh"

	logic [15:0] za;                     // A0-A7 from IC768, A8-A15 from IC752
	logic [7:0]  ad;
	logic [7:0]  cpu_ad, ic766_q, rom_q, ram_q;
	logic        cpu_ad_oe, ic766_oe, rom_oe, ram_oe;
	logic        ale, z_rd_n, z_wr_n, io_m;
	logic        io_n, iowr_n, out_stb, in_oe_n, rom_ce_n;
	logic        y0_n, y1_n, y7_n;
	logic [63:0] ss_dout_cpu, ss_dout_ic766, ss_dout_ic767;

	/* verilator lint_off UNUSEDSIGNAL */
	logic        cpu_a_oe, cpu_rd_oe, cpu_wr_oe, cpu_io_m_oe;
	logic        cpu_clk, cpu_clk_ce, inta_n, s0, s1, rfsh_n, back_n, reset_out;
	logic        ic767_int_n, ic768_int_n, ic768_oe;
	logic        y1_gated_n;
	logic [6:2]  y_free_n;
	logic [6:3]  ic760_y;
	logic [63:0] ss_dout_ic756, ss_dout_ic768;   // not saved: always 0
	/* verilator lint_on UNUSEDSIGNAL */

	nsc800 #(.SS_BASE(SSW_C7010_CPU), .SAVESTATE(SAVESTATE)) u_ic752 (
		.clk          (clk),
		.ce           (x770_ce),
		.a_o          (za[15:8]),
		.a_oe         (cpu_a_oe),
		.clk_o        (cpu_clk),
		.clk_ce_o     (cpu_clk_ce),
		.ad_i         (ad),
		.ad_o         (cpu_ad),
		.ad_oe        (cpu_ad_oe),
		.nmi_n_i      (1'b1),
		.rsta_n_i     (1'b1),
		.rstb_n_i     (1'b1),
		.rstc_n_i     (1'b1),
		.intr_n_i     (1'b1),
		.inta_n_o     (inta_n),
		.s1_o         (s1),
		.rfsh_n_o     (rfsh_n),
		.s0_o         (s0),
		.ale_o        (ale),
		.wr_n_o       (z_wr_n),
		.wr_n_oe      (cpu_wr_oe),
		.rd_n_o       (z_rd_n),
		.rd_n_oe      (cpu_rd_oe),
		.reset_in_n_i (cbl_reset_n_i),
		.io_m_o       (io_m),
		.io_m_oe      (cpu_io_m_oe),
		.back_n_o     (back_n),
		.breq_n_i     (1'b1),
		.reset_out_o  (reset_out),
		.wait_n_i     (1'b1),
		.ps_n_i       (1'b1),
		.ss_din       (ss_din),
		.ss_addr      (ss_addr),
		.ss_wren      (ss_wren),
		.ss_rst       (ss_rst),
		.ss_dout      (ss_dout_cpu),
		.ss_ready     (ss_ready)
	);

	// Address latch. MD, STB and CLR# at +5V and DS1# grounded are on the
	// sheet edge and read as such. Not saved: refilled in T1 before use.
	ttl_8212 #(.SS_BASE(SSW_C7010_BOARD + 0), .SAVESTATE(1'b0)) u_ic768 (
		.clk     (clk),
		.ds1_n_i (1'b0),
		.md_i    (1'b1),
		.di_i    (ad),
		.do_o    (za[7:0]),
		.do_oe   (ic768_oe),
		.stb_i   (1'b1),
		.ds2_i   (ale),
		.clr_n_i (1'b1),
		.int_n_o (ic768_int_n),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic768)
	);

	// Both G2 inputs on IO/M# are a cross-page tie.
	ttl_74ls138 u_ic764 (
		.a_i     (za[13]),
		.b_i     (za[14]),
		.c_i     (za[15]),
		.g2a_n_i (io_m),
		.g2b_n_i (io_m),
		.g1_i    (1'b1),
		.y_n_o   ({y7_n, y_free_n, y1_n, y0_n})
	);

	// Section b (Y1# OR RD#) goes off the sheet to nothing fitted.
	ttl_74ls32 u_ic762 (
		.a_i ({io_n,   io_n,   z_rd_n, y0_n}),
		.b_i ({z_rd_n, z_wr_n, y1_n,   z_rd_n}),
		.y_o ({in_oe_n, iowr_n, y1_gated_n, rom_ce_n})
	);

	// Sections 3-6 are unused; their inputs are taken as grounded.
	ttl_74ls04 u_ic760 (
		.a_i ({4'd0, iowr_n, io_m}),
		.y_o ({ic760_y, out_stb, io_n})
	);

	// "M36000-5-B1", taken as the Mostek MK36000: the address is latched as
	// CE# falls with RD#. Not saved: CE# is high at a park.
	mk36000 #(
		.MEM_INIT_FILE (ROM_MIF),
		.SIM_INIT_FILE (ROM_INIT),
		.SS_BASE       (SSW_C7010_BOARD + 3),
		.SAVESTATE     (1'b0)
	) u_ic756 (
		.clk     (clk),
		.a_i     (za[12:0]),
		.o_o     (rom_q),
		.o_oe    (rom_oe),
		.ce_n_i  (rom_ce_n),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic756)
	);

	// OE# on RD# and WE# on WR# are cross-page ties.
	ram2128 #(
		.VARIANT     (4016),
		.SS_MEM_TYPE (int'(SS_MEM_CHESS_RAM)),
		.SS_MEM_BASE (0),
		.SAVESTATE   (SAVESTATE)
	) u_ic754 (
		.clk         (clk),
		.a_i         (za[10:0]),
		.io_i        (ad),
		.io_o        (ram_q),
		.io_oe       (ram_oe),
		.cs_n_i      (y7_n),
		.oe_n_i      (z_rd_n),
		.we_n_i      (z_wr_n),
		.ss_rst      (ss_rst),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren),
		.ss_mem_dout (ss_mem_dout)
	);

	// Input latch: the 8048's byte, clocked by LE. DB6 is drawn to pin 19
	// (Q8); it is taken as pin 17 (D7).
	ttl_74ls374 #(.SS_BASE(SSW_C7010_BOARD + 2), .SAVESTATE(SAVESTATE)) u_ic766 (
		.clk     (clk),
		.oc_n_i  (in_oe_n),
		.q_o     (ic766_q),
		.q_oe    (ic766_oe),
		.d_i     (cbl_d_i),
		.clk_i   (cbl_le_i),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic766)
	);

	// Output latch: input mode (MD grounded), open while STB is high.
	ttl_8212 #(.SS_BASE(SSW_C7010_BOARD + 1), .SAVESTATE(SAVESTATE)) u_ic767 (
		.clk     (clk),
		.ds1_n_i (cbl_oe_n_i),
		.md_i    (1'b0),
		.di_i    (ad),
		.do_o    (cbl_d_o),
		.do_oe   (cbl_d_oe),
		.stb_i   (out_stb),
		.ds2_i   (1'b1),
		.clr_n_i (1'b1),
		.int_n_o (ic767_int_n),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic767)
	);

	// AD net: R777-R784 pull every undriven bit high.
	assign ad = (cpu_ad | {8{~cpu_ad_oe}}) & (ic766_q | {8{~ic766_oe}})
	          & (rom_q  | {8{~rom_oe}})    & (ram_q   | {8{~ram_oe}});

	// Savestate readback by window: NSC800 352-367, IC767 369, IC766 370.
	always_comb begin
		if (ss_addr >= 10'(SSW_C7010_CPU) && ss_addr < 10'(SSW_C7010_CPU + SSW_C7010_CPU_N))
			ss_dout = ss_dout_cpu;
		else if (ss_addr == 10'(SSW_C7010_BOARD + 1))
			ss_dout = ss_dout_ic767;
		else if (ss_addr == 10'(SSW_C7010_BOARD + 2))
			ss_dout = ss_dout_ic766;
		else
			ss_dout = 64'd0;
	end
endmodule
