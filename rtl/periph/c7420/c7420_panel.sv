// Copyright (c) 2026 Jamie Blanks

// C7420 computer panel: Z80A on its own 3.547 MHz crystal, 16K BASIC in two
// TMS4764 mask ROMs, 16K of TMS4416 DRAM (32K with IC891/IC893 fitted), the
// two one-byte latches to the 8048 and the cassette port.
//
//   Memory (/MREQ)                       I/O (/IORQ, only A7 and A6 decoded)
//   0000-1FFF IC753  /CSM2 (IC762)       A7 = 0  IN IC758, the 8048's byte
//   2000-3FFF IC754  /CSM1                       OUT IC759 to the 8048; its
//   4000-7FFF ROM again (A14 not decoded)        end sets T0 (IC765a)
//   8000-BFFF IC774 (D0-3), IC775 (D4-7) A6 = 0  IN IC768: D0 = /T0, D6 tape
//   C000-FFFF IC891, IC893 (if fitted)           clock, D7 tape data
//                                                OUT IC766: D0 data, D1 clock,
//                                                D7 motor
//
// DRAM: /RAS is /MREQ itself, so every memory cycle strobes a row. The row
// is A0-A6 plus L7 (A7, or during refresh IC772's count bit 7 through
// IC771, so all 256 rows get refreshed). For A15 = 1 outside refresh,
// IC765b switches IC756/IC757 to the column (A8-A13) on the next CLK rise;
// IC757's spare section makes that edge CAS, and IC773 sends it to /CAS1 or
// /CAS2 by A14. /MREQ going high (RAZ low) clears both.
//
//   CLK   _/‾‾\__/‾‾\__/‾‾\__/‾‾
//   /MREQ ‾‾‾‾\_____________/‾‾     row latched here
//   MUXSEL ______/‾‾‾‾‾‾‾‾‾‾\__     column on L1-L6
//   /CAS1 ‾‾‾‾‾‾‾\__________/‾‾
//
// D0-D7 have the R890 3k3 pull-ups, so an undriven bit reads 1. The Z80's
// address and strobe pins float from reset to its first bus cycle; the LS
// inputs read them high. IC769 and its RC network sit with the tape player.

module c7420_panel #(
	parameter     IC753_INIT = "rtl/roms/data14.mem",
	parameter     IC753_MIF  = "rtl/roms/data14.mif",
	parameter     IC754_INIT = "rtl/roms/data15.mem",
	parameter     IC754_MIF  = "rtl/roms/data15.mif",
	parameter bit SAVESTATE  = 1'b1      // 0: no savestate words or region port
) (
	input  logic        clk,
	input  logic        ce,              // X892 rising
	input  logic        ce_fall,         // X892 falling
	input  logic        ram32_i,         // IC891, IC893 fitted

	// Cable from the coupling cartridge, by pin
	input  logic        cbl_reset_n_i,   // 1  RESET#
	input  logic        cbl_oe_n_i,      // 2  OE#
	input  logic [7:0]  cbl_b_i,         // 3-10 B0-B7
	output logic [7:0]  cbl_b_o,
	output logic        cbl_b_oe,
	input  logic        cbl_le_i,        // 11 LE
	output logic        cbl_t0_o,        // 12 T0
	input  logic        cbl_int_n_i,     // 13 INT#

	// Tape: IC766 outputs and the IC769 comparator outputs
	output logic        rem_drv_o,       // IC766 pin 2
	output logic        save_d1_o,       // IC766 pin 7
	output logic        save_d0_n_o,     // IC766 pin 11
	input  logic        cmp_hi_n_i,      // IC769 pin 1
	input  logic        cmp_lo_n_i,      // IC769 pin 2
	input  logic        cass_data_i,     // IC769 pin 14

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout,
	output logic        ss_ready,        // Z80 between instructions

	input  logic [2:0]  ss_mem_type,
	input  logic [14:0] ss_mem_addr,
	input  logic [7:0]  ss_mem_din,
	input  logic        ss_mem_wren,
	output logic [7:0]  ss_mem_dout
);
	`include "ss_map.svh"

	// Z80 pins and the nets they drive
	logic [15:0] cpu_a, za;
	logic [7:0]  cpu_d, d;
	logic        cpu_a_oe, cpu_d_oe;
	logic        cpu_mreq_n, cpu_iorq_n, cpu_rd_n, cpu_wr_n;
	logic        cpu_mreq_oe, cpu_iorq_oe, cpu_rd_oe, cpu_wr_oe;
	logic        mreq_n, iorq_n, rd_n, wr_n, m1_n, rfsh_n;

	// Clock
	logic        osc_in, osc_mid, osc_out, clk_net;

	// Decode
	logic        iowr_n, iord_n, u761d_y, memrd_n, romsel_n, csm1_n, csm2_n;
	logic        load_en_n, cass_wr, latch_rd_n, latch_wr;
	logic        a13_n, rf_ck, rfsh, raz;

	// Latches, flags, tape
	logic [7:0]  ic758_q;
	logic        ic758_oe;
	logic        t0, flag_n, muxsel, u765b_qn;
	logic        u767a_y, u767b_y, u767c_y, cass_clk, cass_clk_fb;

	// ROM
	logic [7:0]  ic753_q, ic754_q;
	logic        ic753_oe, ic754_oe;

	// DRAM
	logic [7:1]  l;
	logic        cas, cas1_n, cas2_n, ras_n, refsel, rfc7, u772_1qd;
	logic        u770_q1n, u770_q2;
	logic [4:1]  ic774_q, ic775_q, ic891_q, ic893_q;
	logic        ic774_oe, ic775_oe, ic891_oe, ic893_oe;
	logic        cas2_fit_n;

	logic [63:0] ss_dout_cpu, ss_dout_ic758, ss_dout_ic759, ss_dout_ic765;
	logic [63:0] ss_dout_ic766, ss_dout_ic767, ss_dout_ic770;
	logic        ss_mem_bank;

	/* verilator lint_off UNUSEDSIGNAL */
	logic [4:1]  ic768_y, ic768_oe;    // section d not drawn
	logic        halt_n, busak_n;
	logic [6:4]  ic763_y_free;
	logic        ic761_y3;
	logic        ic764_y4, ic764_y6;
	logic        ic756_y1;
	logic [4:2]  ic771_y_free;
	logic [2:0]  ic772_q1_low, ic772_q2_low;
	logic [4:3]  ic766_q_free;
	logic        ic766_qn4, ic766_qn2, ic766_qn1;
	logic        ic770_q1, ic773_q2, ic773_q1n;
	logic [63:0] ss_dout_ic772, ss_dout_ic773;   // not saved: always 0
	logic [7:0]  ss_mem_lo, ss_mem_hi, ss_mem_ext_lo, ss_mem_ext_hi;   // one nibble used each
	/* verilator lint_on UNUSEDSIGNAL */

	//------------------------------------------------------------------
	// X892 and IC763: the Z80 clock
	//------------------------------------------------------------------

	// The crystal loop through IC763a/b stands in as the level at IC763
	// pin 1, which follows the X892 enables; IC763c makes CLK from it. The
	// Z80 is only between instructions after a CLK fall (S_END), so a load
	// leaves CLK low.
	always_ff @(posedge clk) begin
		if (ss_rst)
			osc_in <= 1'b1;
		else if (ce)
			osc_in <= 1'b0;
		else if (ce_fall)
			osc_in <= 1'b1;
	end

	// Sections d-f are not drawn.
	ttl_74ls04 u_ic763 (
		.a_i ({3'b111,       osc_out, osc_mid, osc_in}),
		.y_o ({ic763_y_free, clk_net, osc_out, osc_mid})
	);

	//------------------------------------------------------------------
	// IC752 Z80A
	//------------------------------------------------------------------

	// NMI, WAIT and BUSRQ have 1k pull-ups (R778-R780); HALT and BUSAK are
	// not drawn.
	z80 #(.SS_BASE(SSW_C7420_CPU), .SAVESTATE(SAVESTATE)) u_ic752 (
		.clk       (clk),
		.ce        (ce),
		.ce_fall   (ce_fall),
		.a_o       (cpu_a),
		.a_oe      (cpu_a_oe),
		.d_i       (d),
		.d_o       (cpu_d),
		.d_oe      (cpu_d_oe),
		.int_n_i   (cbl_int_n_i),
		.nmi_n_i   (1'b1),
		.halt_n_o  (halt_n),
		.mreq_n_o  (cpu_mreq_n),
		.mreq_n_oe (cpu_mreq_oe),
		.iorq_n_o  (cpu_iorq_n),
		.iorq_n_oe (cpu_iorq_oe),
		.rd_n_o    (cpu_rd_n),
		.rd_n_oe   (cpu_rd_oe),
		.wr_n_o    (cpu_wr_n),
		.wr_n_oe   (cpu_wr_oe),
		.busak_n_o (busak_n),
		.wait_n_i  (1'b1),
		.busrq_n_i (1'b1),
		.reset_n_i (cbl_reset_n_i),
		.m1_n_o    (m1_n),
		.rfsh_n_o  (rfsh_n),
		.ss_din    (ss_din),
		.ss_addr   (ss_addr),
		.ss_wren   (ss_wren),
		.ss_rst    (ss_rst),
		.ss_dout   (ss_dout_cpu),
		.ss_ready  (ss_ready)
	);

	assign za     = cpu_a | {16{~cpu_a_oe}};
	assign mreq_n = cpu_mreq_n | ~cpu_mreq_oe;
	assign iorq_n = cpu_iorq_n | ~cpu_iorq_oe;
	assign rd_n   = cpu_rd_n | ~cpu_rd_oe;
	assign wr_n   = cpu_wr_n | ~cpu_wr_oe;

	//------------------------------------------------------------------
	// Decode
	//------------------------------------------------------------------

	// Section c is not drawn.
	ttl_74ls32 u_ic761 (
		.a_i ({m1_n,    1'b1,     rd_n,   iorq_n}),
		.b_i ({memrd_n, 1'b1,     iorq_n, wr_n}),
		.y_o ({u761d_y, ic761_y3, iord_n, iowr_n})
	);

	ttl_74ls32 u_ic760 (
		.a_i ({za[7],    iord_n,     za[6],   iord_n}),
		.b_i ({iowr_n,   za[7],      iowr_n,  za[6]}),
		.y_o ({latch_wr, latch_rd_n, cass_wr, load_en_n})
	);

	ttl_74ls32 u_ic762 (
		.a_i ({rd_n,    za[15],   za[13],   a13_n}),
		.b_i ({mreq_n,  memrd_n,  romsel_n, romsel_n}),
		.y_o ({memrd_n, romsel_n, csm2_n,   csm1_n})
	);

	// Pins 9 and 13 are not drawn.
	ttl_74ls04 u_ic764 (
		.a_i ({1'b1,     mreq_n, 1'b1,     rfsh_n, u761d_y, za[13]}),
		.y_o ({ic764_y6, raz,    ic764_y4, rfsh,   rf_ck,   a13_n})
	);

	//------------------------------------------------------------------
	// ROMs. R784 and R785 (33 ohm) link /CSM2 and /CSM1 to the S pins, so
	// IC753 answers at A13 = 0 and IC754 at A13 = 1. Pins 18 and 21 are A11
	// and A12 on a TMS4764.
	//------------------------------------------------------------------

	rom_23xx #(
		.VARIANT       (2364),
		.CS1_ACTIVE    (0),
		.MEM_INIT_FILE (IC753_MIF),
		.SIM_INIT_FILE (IC753_INIT)
	) u_ic753 (
		.clk   (clk),
		.a_i   (za[12:0]),
		.o_o   (ic753_q),
		.o_oe  (ic753_oe),
		.cs2_i (1'b0),
		.cs1_i (csm2_n),
		.cs3_i (1'b1)
	);

	rom_23xx #(
		.VARIANT       (2364),
		.CS1_ACTIVE    (0),
		.MEM_INIT_FILE (IC754_MIF),
		.SIM_INIT_FILE (IC754_INIT)
	) u_ic754 (
		.clk   (clk),
		.a_i   (za[12:0]),
		.o_o   (ic754_q),
		.o_oe  (ic754_oe),
		.cs2_i (1'b0),
		.cs1_i (csm1_n),
		.cs3_i (1'b1)
	);

	//------------------------------------------------------------------
	// Latches to and from the 8048, and the T0 flag
	//------------------------------------------------------------------

	// Input latch: the 8048's byte, clocked at the end of its write.
	ttl_74ls374 #(.SS_BASE(SSW_C7420_BOARD + 0), .SAVESTATE(SAVESTATE)) u_ic758 (
		.clk     (clk),
		.oc_n_i  (latch_rd_n),
		.q_o     (ic758_q),
		.q_oe    (ic758_oe),
		.d_i     (cbl_b_i),
		.clk_i   (cbl_le_i),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic758)
	);

	// Output latch: the Z80's byte, onto the cable while OE# is low.
	ttl_74ls374 #(.SS_BASE(SSW_C7420_BOARD + 1), .SAVESTATE(SAVESTATE)) u_ic759 (
		.clk     (clk),
		.oc_n_i  (cbl_oe_n_i),
		.q_o     (cbl_b_o),
		.q_oe    (cbl_b_oe),
		.d_i     (d),
		.clk_i   (latch_wr),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic759)
	);

	// a: T0 flag, set by the end of an OUT to IC759 (D and /PRE pulled up by
	// R781, R782), cleared while the 8048 reads it. b: MUXSEL, set on a CLK
	// rise inside a memory cycle at A15 = 1 outside refresh, held through
	// IC767b, cleared when /MREQ goes high (/PRE pulled up by R821).
	ttl_74ls74 #(.SS_BASE(SSW_C7420_BOARD + 2), .SAVESTATE(SAVESTATE)) u_ic765 (
		.clk     (clk),
		.clr_n_i ({raz,      cbl_oe_n_i}),
		.d_i     ({u767b_y,  1'b1}),
		.clk_i   ({clk_net,  latch_wr}),
		.pre_n_i ({1'b1,     1'b1}),
		.q_o     ({muxsel,   t0}),
		.q_n_o   ({u765b_qn, flag_n}),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic765)
	);

	assign cbl_t0_o = t0;

	// a, b: MUXSEL logic. c, d: a set/reset latch on the tape comparators,
	// high after a positive excursion, low after a negative one.
	ttl_74ls132 u_ic767 (
		.a_i ({u767c_y,    cmp_lo_n_i,  u767a_y,  za[15]}),
		.b_i ({cmp_hi_n_i, cass_clk_fb, u765b_qn, rfsh_n}),
		.y_o ({cass_clk,   u767c_y,     u767b_y,  u767a_y})
	);

	loop_break #(.DEFAULT(1'b0), .SS_BASE(SSW_C7420_BOARD + 7), .SAVESTATE(SAVESTATE)) u_ic767_loop (
		.clk     (clk),
		.d_i     (cass_clk),
		.q_o     (cass_clk_fb),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic767)
	);

	// Status buffers: D0 = /T0 (1 = the 8048 took the last byte), D7 tape
	// data, D6 tape clock. Section d is not drawn.
	ttl_74ls125 u_ic768 (
		.g_n_i ({1'b1, load_en_n, load_en_n,   load_en_n}),
		.a_i   ({1'b1, cass_clk,  cass_data_i, flag_n}),
		.y_o   (ic768_y),
		.y_oe  (ic768_oe)
	);

	// Tape out: D7 motor, D1 clock, D0 data (taken inverted). /CLR is only
	// pulled up (R787), so reset leaves it alone. Pin 13 is not drawn and
	// taken as floating high.
	ttl_74ls175 #(.SS_BASE(SSW_C7420_BOARD + 3), .SAVESTATE(SAVESTATE)) u_ic766 (
		.clk     (clk),
		.clr_n_i (1'b1),
		.q_o     ({ic766_q_free, save_d1_o, rem_drv_o}),
		.q_n_o   ({ic766_qn4, save_d0_n_o, ic766_qn2, ic766_qn1}),
		.d_i     ({1'b1, d[0], d[1], d[7]}),
		.clk_i   (cass_wr),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic766)
	);

	//------------------------------------------------------------------
	// DRAM control
	//------------------------------------------------------------------

	assign ras_n = mreq_n;               // through R820

	// Row/column mux. Section a of IC756 is unused; IC757 section d (A
	// grounded, B at +5V) is CAS, MUXSEL one mux delay later.
	ttl_74ls157 u_ic756 (
		.s_i   (muxsel),
		.a_i   ({za[3],  za[2],  za[1], 1'b1}),
		.b_i   ({za[10], za[9],  za[8], 1'b1}),
		.y_o   ({l[3],   l[2],   l[1],  ic756_y1}),
		.g_n_i (1'b0)
	);

	ttl_74ls157 u_ic757 (
		.s_i   (muxsel),
		.a_i   ({1'b0, za[6],  za[5],  za[4]}),
		.b_i   ({1'b1, za[13], za[12], za[11]}),
		.y_o   ({cas,  l[6],   l[5],   l[4]}),
		.g_n_i (1'b0)
	);

	// Row bit 7: A7, or IC772's count from the end of an opcode fetch to the
	// end of its refresh (REFSEL).
	ttl_74ls157 u_ic771 (
		.s_i   (refsel),
		.a_i   ({3'b111, za[7]}),
		.b_i   ({3'b111, rfc7}),
		.y_o   ({ic771_y_free, l[7]}),
		.g_n_i (1'b0)
	);

	// Counts refreshes; 2QD is bit 7 of the row count. Not saved: it only
	// picks which row a refresh touches.
	ttl_74ls393 #(.SS_BASE(SSW_C7420_BOARD + 5), .SAVESTATE(1'b0)) u_ic772 (
		.clk     (clk),
		.a_i     ({u772_1qd, rfsh}),
		.clr_i   (2'b00),
		.q1_o    ({u772_1qd, ic772_q1_low}),
		.q2_o    ({rfc7, ic772_q2_low}),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic772)
	);

	// a sets on an opcode fetch (RF_CK), b passes it on at the /MREQ rise
	// ending the fetch and drops it at the one ending the refresh; a is
	// cleared by b. /2PRE and /2CLR are pulled up by R823, R824. Saved: b
	// rests set between instructions, and cleared it would steer the first
	// RAM cycle after a load to the refresh row.
	ttl_74ls74 #(.SS_BASE(SSW_C7420_BOARD + 4), .SAVESTATE(SAVESTATE)) u_ic770 (
		.clk     (clk),
		.clr_n_i ({1'b1,     u770_q2}),
		.d_i     ({u770_q1n, 1'b1}),
		.clk_i   ({mreq_n,   rf_ck}),
		.pre_n_i ({1'b1,     1'b1}),
		.q_o     ({u770_q2,  ic770_q1}),
		.q_n_o   ({refsel,   u770_q1n}),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic770)
	);

	// CAS to bank 1 (A14 = 0, /CAS1 = 1Q) or bank 2 (A14 = 1, /CAS2 = /2Q);
	// RAZ presets 1Q and clears 2Q between memory cycles, so it is not saved.
	ttl_74ls74 #(.SS_BASE(SSW_C7420_BOARD + 6), .SAVESTATE(1'b0)) u_ic773 (
		.clk     (clk),
		.clr_n_i ({raz,      1'b1}),
		.d_i     ({za[14],   za[14]}),
		.clk_i   ({cas,      cas}),
		.pre_n_i ({1'b1,     raz}),
		.q_o     ({ic773_q2, cas1_n}),
		.q_n_o   ({cas2_n,   ic773_q1n}),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_ic773)
	);

	//------------------------------------------------------------------
	// DRAM. /G is /RD and /W is /WR on every chip.
	//------------------------------------------------------------------

	tms4416 #(
		.SS_MEM_TYPE (int'(SS_MEM_HOME_RAM)),
		.SS_MEM_BASE (0),
		.SS_MEM_LANE (0),
		.SAVESTATE   (SAVESTATE)
	) u_ic774 (
		.clk         (clk),
		.g_n_i       (rd_n),
		.dq_i        (d[3:0]),
		.dq_o        (ic774_q),
		.dq_oe       (ic774_oe),
		.w_n_i       (wr_n),
		.ras_n_i     (ras_n),
		.a_i         ({l, za[0]}),
		.cas_n_i     (cas1_n),
		.ss_rst      (ss_rst),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren),
		.ss_mem_dout (ss_mem_lo)
	);

	tms4416 #(
		.SS_MEM_TYPE (int'(SS_MEM_HOME_RAM)),
		.SS_MEM_BASE (0),
		.SS_MEM_LANE (1),
		.SAVESTATE   (SAVESTATE)
	) u_ic775 (
		.clk         (clk),
		.g_n_i       (rd_n),
		.dq_i        (d[7:4]),
		.dq_o        (ic775_q),
		.dq_oe       (ic775_oe),
		.w_n_i       (wr_n),
		.ras_n_i     (ras_n),
		.a_i         ({l, za[0]}),
		.cas_n_i     (cas1_n),
		.ss_rst      (ss_rst),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren),
		.ss_mem_dout (ss_mem_hi)
	);

	// Sockets IC891 and IC893 hold chips only with ram32_i. An empty socket
	// sees no CAS, drives nothing, and its region reads 0 and drops writes.
	assign cas2_fit_n = cas2_n | ~ram32_i;

	tms4416 #(
		.SS_MEM_TYPE (int'(SS_MEM_HOME_RAM)),
		.SS_MEM_BASE (16384),
		.SS_MEM_LANE (0),
		.SAVESTATE   (SAVESTATE)
	) u_ic891 (
		.clk         (clk),
		.g_n_i       (rd_n),
		.dq_i        (d[3:0]),
		.dq_o        (ic891_q),
		.dq_oe       (ic891_oe),
		.w_n_i       (wr_n),
		.ras_n_i     (ras_n),
		.a_i         ({l, za[0]}),
		.cas_n_i     (cas2_fit_n),
		.ss_rst      (ss_rst),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren & ram32_i),
		.ss_mem_dout (ss_mem_ext_lo)
	);

	tms4416 #(
		.SS_MEM_TYPE (int'(SS_MEM_HOME_RAM)),
		.SS_MEM_BASE (16384),
		.SS_MEM_LANE (1),
		.SAVESTATE   (SAVESTATE)
	) u_ic893 (
		.clk         (clk),
		.g_n_i       (rd_n),
		.dq_i        (d[7:4]),
		.dq_o        (ic893_q),
		.dq_oe       (ic893_oe),
		.w_n_i       (wr_n),
		.ras_n_i     (ras_n),
		.a_i         ({l, za[0]}),
		.cas_n_i     (cas2_fit_n),
		.ss_rst      (ss_rst),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren & ram32_i),
		.ss_mem_dout (ss_mem_ext_hi)
	);

	//------------------------------------------------------------------
	// D net: R890 pulls every undriven bit high.
	//------------------------------------------------------------------

	assign d = (cpu_d   | {8{~cpu_d_oe}})
	         & (ic754_q | {8{~ic754_oe}})
	         & (ic753_q | {8{~ic753_oe}})
	         & (ic758_q | {8{~ic758_oe}})
	         & {ic768_y[2] | ~ic768_oe[2], ic768_y[3] | ~ic768_oe[3], 5'h1F, ic768_y[1] | ~ic768_oe[1]}
	         & {ic775_q | {4{~ic775_oe}}, ic774_q | {4{~ic774_oe}}}
	         & {ic893_q | {4{~(ic893_oe & ram32_i)}}, ic891_q | {4{~(ic891_oe & ram32_i)}}};

	// Savestate readback by window: Z80 384-399, then the board parts by
	// their word; IC772 (405) and IC773 (406) are not saved.
	always_comb begin
		if (ss_addr >= 10'(SSW_C7420_CPU) && ss_addr < 10'(SSW_C7420_CPU + SSW_C7420_CPU_N))
			ss_dout = ss_dout_cpu;
		else case (ss_addr)
			10'(SSW_C7420_BOARD + 0): ss_dout = ss_dout_ic758;
			10'(SSW_C7420_BOARD + 1): ss_dout = ss_dout_ic759;
			10'(SSW_C7420_BOARD + 2): ss_dout = ss_dout_ic765;
			10'(SSW_C7420_BOARD + 3): ss_dout = ss_dout_ic766;
			10'(SSW_C7420_BOARD + 4): ss_dout = ss_dout_ic770;
			10'(SSW_C7420_BOARD + 7): ss_dout = ss_dout_ic767;
			default:                  ss_dout = 64'd0;
		endcase
	end

	// Region bytes: each chip gives its own nibble; A14 picks the bank, a
	// clk late like the chips' block RAM.
	always_ff @(posedge clk)
		ss_mem_bank <= ss_mem_addr[14];

	assign ss_mem_dout = !ss_mem_bank ? {ss_mem_hi[7:4], ss_mem_lo[3:0]}
	                   : ram32_i      ? {ss_mem_ext_hi[7:4], ss_mem_ext_lo[3:0]}
	                   :                8'd0;
endmodule
