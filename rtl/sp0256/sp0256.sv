// Copyright (c) 2026 Jamie Blanks

// General Instrument SP0256 speech processor (SP0256B, SP0256A-AL2, -012).
//
//   A1-A8, ALD, SE ──> input buffer ──> controller ══ C1-C3, SER OUT, SER IN ══ ROMs
//                       LRQ, SBY          │    └── internal 2 KB ROM at $1000-$17FF
//                                         v
//                               vocal tract model ──> PWM ──> DIGITAL OUT
//
// OSC1 (`ce`) is 3.12 MHz; ROM CLOCK is OSC1 / 2. C1-C3 and SER OUT change on
// ROM CLOCK rising edges; ROMs and the SP0256 sample on falling edges.
//
// The input buffer holds one entry address. ALD falling sets LRQ and pulls SBY
// low; the address is latched on ALD rising, or three OSC1 clocks after the
// fall if ALD is still low. With SE = 0 the address latches about 1 us after
// any address pin rises. A halted controller takes the address on its second
// 52-clock slot boundary, so LRQ falls 16.7-33.3 us after the load. Entry n
// starts at $1000 + 2n.
//
// RESET clears the controller and vocal tract; SBY RESET clears the input
// buffer. Both act on OSC1 clocks, hold SBY high and LRQ low (ready); C1-C3
// read 111 during RESET.
//
// DIGITAL OUT is high for twice the DAC code OSC1 clocks at the start of each
// 312-clock sample.

module sp0256 #(
	parameter         ROM_INIT = "rtl/roms/data7.mem",
	parameter         ROM_MIF  = "rtl/roms/data7.mif",
	parameter integer SS_BASE  = 288,
	parameter bit     SAVESTATE = 1'b1   // 0: no savestate words, here or in the parts below
) (
	input  logic       clk,
	input  logic       ce,

	input  logic       reset_n_i,      // 2   RESET
	output logic       rom_disable_o,  // 3   ROM DISABLE
	output logic       c1_o,           // 4   C1 (code MSB)
	output logic       c2_o,           // 5   C2
	output logic       c3_o,           // 6   C3 (code LSB)
	output logic       sby_o,          // 8   SBY
	output logic       lrq_n_o,        // 9   LRQ: 1 = input buffer full
	input  logic [8:1] a_i,            // 10 A8, 11 A7, 13-18 A6-A1
	output logic       ser_out_o,      // 12  SER OUT
	input  logic       se_i,           // 19  SE
	input  logic       ald_n_i,        // 20  ALD
	input  logic       ser_in_i,       // 21  SER IN
	output logic       digital_out_o,  // 24  DIGITAL OUT (PWM)
	input  logic       sby_reset_n_i,  // 25  SBY RESET
	output logic       rom_clock_o,    // 26  ROM CLOCK = OSC1 / 2
	output logic       rom_clock_ce_o, //     one clk at each ROM CLOCK fall

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout,

	output logic [6:0]  dac_level_o,   // level DIGITAL OUT averages to, 64 = silence
	output logic        dac_level_ce_o // one clk when the DAC takes a sample
);
	import sp0256_pkg::*;

	logic rom_clock;
	logic rise, fall;

	assign rise           = ce & ~rom_clock;
	assign fall           = ce & rom_clock;
	assign rom_clock_o    = rom_clock;
	assign rom_clock_ce_o = fall;

	logic reset;
	assign reset = ~reset_n_i;

	// Input buffer.
	logic [7:0] ib;
	logic       ibf;
	logic       ald_q, ald_open;
	logic [1:0] ald_cnt;
	logic       se_arm, se_busy;
	logic [1:0] se_cnt;
	logic       take;

	logic ald_fall, ald_rise;
	assign ald_fall = ald_q & ~ald_n_i;
	assign ald_rise = ~ald_q & ald_n_i;

	logic        halted;
	logic [2:0]  c;
	logic        ctrl_ser_out, ctrl_rom_disable;
	logic        ser_bit, irom_out, irom_oe;
	logic        wr_en, start, vtm_busy, stage_end;
	logic [3:0]  wr_idx, rd_idx;
	logic [7:0]  wr_data, rd_data;
	logic [15:0] clr_mask;
	logic [5:0]  start_rpt;
	logic [63:0] ss_top, ss_ctrl, ss_vtm, ss_irom;

	assign c1_o          = c[2];
	assign c2_o          = c[1];
	assign c3_o          = c[0];
	assign ser_out_o     = ctrl_ser_out;
	assign rom_disable_o = ctrl_rom_disable;
	// The datasheet shows LRQ high in reset, but Puzzle Piece Panic waits for
	// it low there and no other game reads it in reset.
	assign lrq_n_o       = ibf & sby_reset_n_i & reset_n_i;
	assign sby_o         = (halted & ~ibf) | ~sby_reset_n_i | ~reset_n_i;
	assign ser_bit       = irom_oe ? irom_out : ser_in_i;

	// A save lands between ALD strobes with SE high, so the ALD window and
	// the SE latch are idle and ALD's last level is the pin's.
	sp0256_state_t ss_live, ss_st;
	logic          ss_load;

	// Readback by window: this word, controller, vocal tract, internal ROM.
	always_comb begin
		if (ss_addr == 10'(SS_BASE))
			ss_dout = ss_top;
		else if (ss_addr >= 10'(SS_BASE + 1) && ss_addr < 10'(SS_BASE + 4))
			ss_dout = ss_ctrl;
		else if (ss_addr >= 10'(SS_BASE + 4) && ss_addr < 10'(SS_BASE + 12))
			ss_dout = ss_vtm;
		else if (ss_addr == 10'(SS_BASE + 12))
			ss_dout = ss_irom;
		else
			ss_dout = 64'd0;
	end

	always_ff @(posedge clk) begin
		if (ss_load) begin
			rom_clock <= ss_st.rom_clock;
			ib        <= ss_st.ib;
			ibf       <= ss_st.ibf;
			ald_q     <= ald_n_i;
			ald_open  <= 1'b0;
			ald_cnt   <= 2'd0;
			se_arm    <= 1'b0;
			se_busy   <= 1'b0;
			se_cnt    <= 2'd0;
		end else begin
			ald_q <= ald_n_i;
			if (ce)
				rom_clock <= ~rom_clock;

			if (!sby_reset_n_i) begin
				if (ce) begin
					ib       <= 8'd0;
					ibf      <= 1'b0;
					ald_open <= 1'b0;
					se_busy  <= 1'b0;
					se_arm   <= 1'b0;
				end
			end else begin
				if (take)
					ibf <= 1'b0;

				// SE = 1: ALD strobe.
				if (se_i && ald_fall && !ibf) begin
					ibf      <= 1'b1;
					ald_open <= 1'b1;
					ald_cnt  <= 2'd0;
				end else if (ald_open && ald_rise) begin
					ib       <= a_i;
					ald_open <= 1'b0;
				end else if (ald_open && ce) begin
					if (ald_cnt == 2'd2) begin
						ib       <= a_i;
						ald_open <= 1'b0;
					end
					ald_cnt <= ald_cnt + 2'd1;
				end

				// SE = 0: latch about 1 us after any address pin rises.
				if (ce && !se_i) begin
					if (a_i == 8'd0) begin
						se_arm <= 1'b1;
					end else if (se_busy) begin
						se_cnt <= se_cnt + 2'd1;
						if (se_cnt == 2'd2) begin
							ib      <= a_i;
							ibf     <= 1'b1;
							se_busy <= 1'b0;
						end
					end else if (se_arm && !ibf) begin
						se_arm  <= 1'b0;
						se_busy <= 1'b1;
						se_cnt  <= 2'd0;
					end
				end
			end
		end
	end

	sp0256_ctrl #(.SS_BASE(SS_BASE + 1), .SAVESTATE(SAVESTATE)) u_ctrl (
		.clk           (clk),
		.ce            (ce),
		.rise          (rise),
		.fall          (fall),
		.reset         (reset),
		.stage_end     (stage_end),
		.ibf           (ibf),
		.ib            (ib),
		.take          (take),
		.c_o           (c),
		.ser_out_o     (ctrl_ser_out),
		.ser_bit       (ser_bit),
		.rom_disable_o (ctrl_rom_disable),
		.wr_en         (wr_en),
		.wr_idx        (wr_idx),
		.wr_data       (wr_data),
		.clr_mask      (clr_mask),
		.rd_idx        (rd_idx),
		.rd_data       (rd_data),
		.start         (start),
		.start_rpt     (start_rpt),
		.vtm_busy      (vtm_busy),
		.halted        (halted),
		.ss_din        (ss_din),
		.ss_addr       (ss_addr),
		.ss_wren       (ss_wren),
		.ss_rst        (ss_rst),
		.ss_dout       (ss_ctrl)
	);

	sp0256_vtm #(.SS_BASE(SS_BASE + 4), .SAVESTATE(SAVESTATE)) u_vtm (
		.clk       (clk),
		.ce        (ce),
		.reset     (reset),
		.wr_en     (wr_en),
		.wr_idx    (wr_idx),
		.wr_data   (wr_data),
		.clr_mask  (clr_mask),
		.rd_idx    (rd_idx),
		.rd_data   (rd_data),
		.start     (start),
		.start_rpt (start_rpt),
		.busy      (vtm_busy),
		.idle      (halted),
		.stage_end (stage_end),
		.dac       (dac_level_o),
		.dac_ce    (dac_level_ce_o),
		.pwm       (digital_out_o),
		.ss_din    (ss_din),
		.ss_addr   (ss_addr),
		.ss_wren   (ss_wren),
		.ss_rst    (ss_rst),
		.ss_dout   (ss_vtm)
	);

	// Internal mask ROM: an on-chip serial ROM answering $1000-$17FF.
	spr_rom #(
		.SIZE     (16),
		.CS_CODE  (5'b00010),
		.ROM_INIT (ROM_INIT),
		.ROM_MIF  (ROM_MIF),
		.SS_BASE  (SS_BASE + 12),
		.SAVESTATE(SAVESTATE)
	) u_irom (
		.clk            (clk),
		.ce             (fall),
		.c3_i           (c[0]),
		.cs1_i          (1'b1),
		.cs2_n_i        (1'b0),
		.rom_enable_n_i (1'b0),
		.ser_out_o      (irom_out),
		.ser_out_oe     (irom_oe),
		.ser_in_i       (ctrl_ser_out),
		.c1_i           (c[2]),
		.c2_i           (c[1]),
		.ss_din         (ss_din),
		.ss_addr        (ss_addr),
		.ss_wren        (ss_wren),
		.ss_rst         (ss_rst),
		.ss_dout        (ss_irom)
	);

	// Savestate word: the state struct at SS_BASE, low bits first. The controller,
	// vocal tract and internal ROM follow from SS_BASE + 1, + 4 and + 12.

	always_comb begin
		ss_live           = '0;
		ss_live.rom_clock = rom_clock;
		ss_live.ib        = ib;
		ss_live.ibf       = ibf;
	end

	function automatic sp0256_state_t ss_default();
		ss_default = '0;
	endfunction

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (SP0256_SS_BITS),
		.DEFAULT   (SP0256_SS_BITS'(ss_default())),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk(clk), .ss_din(ss_din), .ss_addr(ss_addr), .ss_wren(ss_wren), .ss_rst(ss_rst),
		.ss_dout(ss_top), .live(ss_live), .saved(ss_st), .load(ss_load)
	);
endmodule
