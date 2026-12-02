// Copyright (c) 2026 Jamie Blanks

// National NSC800 CPU, 40-pin DIP: the Z80 core on a multiplexed bus.
//
// `ce` runs at the crystal rate. CLK is half of it and every pin edge lands
// on a CLK edge, so CLK rises on one `ce` and falls on the next:
//
//   ce      _|_|_|_|_|_|_
//   CLK     __/‾‾\__/‾‾\_     clk_ce_o marks each rise
//
// AD0-AD7 carry the low address while ALE is high in T1 (and the refresh
// address in T3 of an M1), then data. S1, S0 and IO/M give the cycle type.
// RESET OUT is RESET IN inverted, taken on each CLK rise.

module nsc800 #(
	parameter integer SS_BASE   = 352,          // SSW_C7010_CPU
	parameter bit     SAVESTATE = 1'b1          // 0: no savestate words
) (
	input  logic        clk,
	input  logic        ce,          // XIN rising, crystal rate; CLK toggles on every ce

	output logic [15:8] a_o,         // 1-8 A8-A15
	output logic        a_oe,
	output logic        clk_o,       // 9   CLK = XIN / 2
	output logic        clk_ce_o,    //     one clk at each CLK rise
	input  logic [7:0]  ad_i,        // 12-19 AD0-AD7
	output logic [7:0]  ad_o,
	output logic        ad_oe,
	input  logic        nmi_n_i,     // 21  NMI
	input  logic        rsta_n_i,    // 22  RSTA
	input  logic        rstb_n_i,    // 23  RSTB
	input  logic        rstc_n_i,    // 24  RSTC
	input  logic        intr_n_i,    // 25  INTR
	output logic        inta_n_o,    // 26  INTA
	output logic        s1_o,        // 27  S1
	output logic        rfsh_n_o,    // 28  RFSH
	output logic        s0_o,        // 29  S0
	output logic        ale_o,       // 30  ALE
	output logic        wr_n_o,      // 31  WR
	output logic        wr_n_oe,
	output logic        rd_n_o,      // 32  RD
	output logic        rd_n_oe,
	input  logic        reset_in_n_i,// 33  RESET IN
	output logic        io_m_o,      // 34  IO/M, 1 = I/O
	output logic        io_m_oe,
	output logic        back_n_o,    // 35  BACK
	input  logic        breq_n_i,    // 36  BREQ
	output logic        reset_out_o, // 37  RESET OUT
	input  logic        wait_n_i,    // 38  WAIT
	input  logic        ps_n_i,      // 39  PS

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout,
	output logic        ss_ready
);
	logic        clk_ph;
	logic        rst_out;
	logic        ctl_oe;
	logic        core_ready;

	wire ce_r = ce & ~clk_ph;
	wire ce_f = ce &  clk_ph;

	/* verilator lint_off UNUSEDSIGNAL */
	logic [15:0] a_full;
	logic        mreq_n, iorq_n, m1_n, halt_n;
	/* verilator lint_on UNUSEDSIGNAL */

	z80_core #(
		.NSC       (1'b1),
		.SS_BASE   (SS_BASE),
		.SAVESTATE (SAVESTATE)
	) u_core (
		.clk       (clk),
		.ce_r      (ce_r),
		.ce_f      (ce_f),
		.reset_n_i (reset_in_n_i),
		.wait_n_i  (wait_n_i),
		.busrq_n_i (breq_n_i),
		.int_n_i   (intr_n_i),
		.nmi_n_i   (nmi_n_i),
		.rsta_n_i  (rsta_n_i),
		.rstb_n_i  (rstb_n_i),
		.rstc_n_i  (rstc_n_i),
		.ps_n_i    (ps_n_i),
		.d_i       (ad_i),
		.a_o       (a_full),
		.a_oe      (a_oe),
		.d_o       (ad_o),
		.d_oe      (ad_oe),
		.rd_n_o    (rd_n_o),
		.wr_n_o    (wr_n_o),
		.ctl_oe    (ctl_oe),
		.rfsh_n_o  (rfsh_n_o),
		.busak_n_o (back_n_o),
		.mreq_n_o  (mreq_n),
		.iorq_n_o  (iorq_n),
		.m1_n_o    (m1_n),
		.halt_n_o  (halt_n),
		.ale_o     (ale_o),
		.s0_o      (s0_o),
		.s1_o      (s1_o),
		.io_m_o    (io_m_o),
		.io_m_oe   (io_m_oe),
		.inta_n_o  (inta_n_o),
		.ss_din    (ss_din),
		.ss_addr   (ss_addr),
		.ss_wren   (ss_wren),
		.ss_rst    (ss_rst),
		.ss_dout   (ss_dout),
		.ss_ready  (core_ready)
	);

	// CLK divider and RESET OUT. A park only lands with CLK low, so a
	// restore sets the divider there; RESET OUT follows RESET IN meanwhile.
	always_ff @(posedge clk) begin
		if (ss_rst) begin
			clk_ph  <= 1'b0;
			rst_out <= ~reset_in_n_i;
		end else if (ce) begin
			clk_ph <= ~clk_ph;
			if (!clk_ph)
				rst_out <= ~reset_in_n_i;
		end
	end

	assign ss_ready = core_ready & ~clk_ph;

	assign a_o         = a_full[15:8];
	assign clk_o       = clk_ph;
	assign clk_ce_o    = ce_r;
	assign reset_out_o = rst_out;
	assign rd_n_oe     = ctl_oe;
	assign wr_n_oe     = ctl_oe;

endmodule
