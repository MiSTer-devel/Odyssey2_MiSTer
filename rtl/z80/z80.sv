// Copyright (c) 2026 Jamie Blanks

// Zilog Z80 CPU, 40-pin DIP.
//
// One T state per CLK period. `ce` marks each CLK rise and `ce_fall` each
// CLK fall; the two never come in the same clk. MREQ, IORQ, RD and WR float
// together while BUSAK is low, so they share one output enable.

module z80 #(
	parameter integer SS_BASE   = 384,          // SSW_C7420_CPU
	parameter bit     SAVESTATE = 1'b1          // 0: no savestate words
) (
	input  logic        clk,
	input  logic        ce,          // CLK rising
	input  logic        ce_fall,     // CLK falling

	output logic [15:0] a_o,         // 30-40 A0-A10, 1-5 A11-A15
	output logic        a_oe,
	input  logic [7:0]  d_i,         // 14 D0, 15 D1, 12 D2, 8 D3, 7 D4, 9 D5, 10 D6, 13 D7
	output logic [7:0]  d_o,
	output logic        d_oe,
	input  logic        int_n_i,     // 16  INT
	input  logic        nmi_n_i,     // 17  NMI
	output logic        halt_n_o,    // 18  HALT
	output logic        mreq_n_o,    // 19  MREQ
	output logic        mreq_n_oe,
	output logic        iorq_n_o,    // 20  IORQ
	output logic        iorq_n_oe,
	output logic        rd_n_o,      // 21  RD
	output logic        rd_n_oe,
	output logic        wr_n_o,      // 22  WR
	output logic        wr_n_oe,
	output logic        busak_n_o,   // 23  BUSAK
	input  logic        wait_n_i,    // 24  WAIT
	input  logic        busrq_n_i,   // 25  BUSRQ
	input  logic        reset_n_i,   // 26  RESET
	output logic        m1_n_o,      // 27  M1
	output logic        rfsh_n_o,    // 28  RFSH

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout,
	output logic        ss_ready
);
	logic ctl_oe;

	/* verilator lint_off UNUSEDSIGNAL */
	logic ale, s0, s1, io_m, io_m_oe, inta_n;
	/* verilator lint_on UNUSEDSIGNAL */

	z80_core #(
		.NSC       (1'b0),
		.SS_BASE   (SS_BASE),
		.SAVESTATE (SAVESTATE)
	) u_core (
		.clk       (clk),
		.ce_r      (ce),
		.ce_f      (ce_fall),
		.reset_n_i (reset_n_i),
		.wait_n_i  (wait_n_i),
		.busrq_n_i (busrq_n_i),
		.int_n_i   (int_n_i),
		.nmi_n_i   (nmi_n_i),
		.rsta_n_i  (1'b1),
		.rstb_n_i  (1'b1),
		.rstc_n_i  (1'b1),
		.ps_n_i    (1'b1),
		.d_i       (d_i),
		.a_o       (a_o),
		.a_oe      (a_oe),
		.d_o       (d_o),
		.d_oe      (d_oe),
		.rd_n_o    (rd_n_o),
		.wr_n_o    (wr_n_o),
		.ctl_oe    (ctl_oe),
		.rfsh_n_o  (rfsh_n_o),
		.busak_n_o (busak_n_o),
		.mreq_n_o  (mreq_n_o),
		.iorq_n_o  (iorq_n_o),
		.m1_n_o    (m1_n_o),
		.halt_n_o  (halt_n_o),
		.ale_o     (ale),
		.s0_o      (s0),
		.s1_o      (s1),
		.io_m_o    (io_m),
		.io_m_oe   (io_m_oe),
		.inta_n_o  (inta_n),
		.ss_din    (ss_din),
		.ss_addr   (ss_addr),
		.ss_wren   (ss_wren),
		.ss_rst    (ss_rst),
		.ss_dout   (ss_dout),
		.ss_ready  (ss_ready)
	);

	assign mreq_n_oe = ctl_oe;
	assign iorq_n_oe = ctl_oe;
	assign rd_n_oe   = ctl_oe;
	assign wr_n_oe   = ctl_oe;
endmodule
