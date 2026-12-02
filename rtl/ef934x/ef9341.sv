// Copyright (c) 2026 Jamie Blanks

// Thomson EF9341 GEN: the CPU mailbox (TA, TB, busy) and the character
// generator of the EF9340/EF9341 display pair.
//
// CPU side. With CS low and E high, B/A picks TA or TB and C/T says command
// or data. A write is taken at the E fall. Any TB access pulls VE low for
// the VIN and sets busy as it ends; with C/T = 1 and B/A = 0 a read returns
// busy on D7.
//
// Internal side. The VIN owns the strobes; R/WI at each strobe's fall says
// which way the transfer goes:
//
//   ST low, write   TA, TB drive A, B until ST rises (mailbox is the source)
//   ST low, read    A, B load TA, TB at the ST rise
//   SM low, read    A7, B7-B0 load the character code CC at the SM rise
//   SG low, read    A gets slice ADR0-3 of the CC character from the ROM,
//                   or the CC byte itself for a delimiter. Codes with
//                   B7 and (B5 or B6) belong to an external generator, so
//                   A is left alone.
//
// Any ST rise clears busy.
//
// The ROM holds 128 alphanumerics (A7 = 0) and 128 semigraphics (A7 = 1),
// ten slices each, at (A7, B6-B0) x 10 + slice. Bit 0 is the leftmost dot.
//
// Strobes and E are sampled every clk; the bus is kept while a strobe is
// low (and the CPU pins while E is high) so the value from before an edge
// is what gets stored.

module ef9341 #(
	parameter         CHR_INIT = "rtl/roms/data6.mem",   // simulation image
	parameter         CHR_MIF  = "rtl/roms/data6.mif",   // Quartus image of the same ROM
	parameter integer SS_BASE  = 224,        // SSW_GEN
	parameter bit     SAVESTATE = 1'b1       // 0: no savestate word
) (
	input  logic       clk,

	input  logic [3:0] adr_i,       // 2-5 ADR0-ADR3
	input  logic       r_wi_i,      // 6   R/WI
	input  logic       sg_n_i,      // 7   SG
	input  logic       sm_n_i,      // 8   SM
	input  logic [7:0] b_i,         // 9 B7 ... 16 B0
	output logic [7:0] b_o,
	output logic       b_oe,
	input  logic       st_n_i,      // 17  ST
	output logic       ve_n_o,      // 18  VE
	input  logic       cs_n_i,      // 19  CS
	input  logic       e_i,         // 20  E
	input  logic       b_a_i,       // 22  B/A, 1 = TB
	input  logic       r_w_i,       // 23  R/W, 1 = read
	input  logic       c_t_i,       // 24  C/T, 1 = command
	input  logic [7:0] d_i,         // 25 D7 ... 32 D0
	output logic [7:0] d_o,
	output logic       d_oe,
	input  logic [7:0] a_i,         // 33 A0 ... 40 A7
	output logic [7:0] a_o,
	output logic       a_oe,

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	import ef934x_pkg::*;

	logic [7:0]  ta, tb;
	logic        busy;
	logic [8:0]  cc;            // {A7, B7-B0} of the last code read
	logic        e_q, ve_q, sm_q, sg_q, st_q;
	logic        sm_rd, sg_rd, st_rd;   // R/WI at each strobe's fall
	logic [10:0] cpu_cap;       // {CS, R/W, B/A, D} while E is high
	logic [7:0]  cap_a, cap_b;  // A and B while SM or ST is low
	logic        adr_hi_q;      // slice number 10-15 on the last clk

	assign ve_n_o = ~(~cs_n_i & e_i & b_a_i);

	wire e_fall  = e_q & ~e_i;
	wire ve_rise = ~ve_q & ve_n_o;
	wire sm_rise = ~sm_q & sm_n_i;
	wire st_rise = ~st_q & st_n_i;

	// A strobe that fell this clk has no stored direction yet.
	wire sg_read = sg_q ? r_wi_i : sg_rd;
	wire st_read = st_q ? r_wi_i : st_rd;

	wire st_src   = ~st_n_i & ~st_read;
	wire cc_ext   = cc[7] & (cc[6] | cc[5]);
	wire gc_drive = ~sg_n_i & sg_read & ~cc_ext;

	// Character ROM: (A7, B6-B0) x 10 + slice, built from shifts.
	wire [7:0]  chr_idx  = {cc[8], cc[6:0]};
	wire [11:0] rom_addr = {1'b0, chr_idx, 3'd0} + {3'd0, chr_idx, 1'b0} + {8'd0, adr_i};
	logic [7:0] rom_q;
	/* verilator lint_off UNUSEDSIGNAL */
	logic [7:0] rom_q_b;
	/* verilator lint_on UNUSEDSIGNAL */

	o2_bram_dp #(
		.ADDR_WIDTH    (12),
		.DATA_WIDTH    (8),
		.MEM_INIT_FILE (CHR_MIF),
		.SIM_INIT_FILE (CHR_INIT)
	) u_rom (
		.clk_i     (clk),
		.addr_a_i  (rom_addr),
		.wren_a_i  (1'b0),
		.wdata_a_i (8'd0),
		.q_a_o     (rom_q),
		.addr_b_i  (12'd0),
		.wren_b_i  (1'b0),
		.wdata_b_i (8'd0),
		.q_b_o     (rom_q_b)
	);

	// A delimiter (B7 = 1, B6 = B5 = 0) puts its own code on A.
	wire [7:0] gc_data = cc[7] ? cc[7:0] : (adr_hi_q ? 8'hFF : rom_q);

	assign a_oe = st_src | gc_drive;
	assign a_o  = st_src ? ta : gc_data;
	assign b_oe = st_src;
	assign b_o  = tb;

	assign d_oe = ~cs_n_i & e_i & r_w_i;
	always_comb begin
		case ({c_t_i, b_a_i})
			2'b00:   d_o = ta;
			2'b01:   d_o = tb;
			2'b10:   d_o = {busy, 7'd0};
			default: d_o = 8'h00;        // illegal read
		endcase
	end

	// Saved state: mailbox, busy and the last code. The captures and strobe
	// directions load fixed values; each is written again before its next
	// use. Cold start: all clear.
	ef9341_state_t ss_live, ss_st;
	logic          ss_load;

	always_ff @(posedge clk) begin
		e_q      <= e_i;
		ve_q     <= ve_n_o;
		sm_q     <= sm_n_i;
		sg_q     <= sg_n_i;
		st_q     <= st_n_i;
		adr_hi_q <= adr_i > 4'd9;
	end

	always_ff @(posedge clk) begin
		if (ss_load) begin
			ta    <= ss_st.ta;
			tb    <= ss_st.tb;
			cc    <= ss_st.cc;
			busy  <= ss_st.busy;
			sm_rd <= 1'b1;
			sg_rd <= 1'b1;
			st_rd <= 1'b1;
		end else begin
			if (sm_q & ~sm_n_i) sm_rd <= r_wi_i;
			if (sg_q & ~sg_n_i) sg_rd <= r_wi_i;
			if (st_q & ~st_n_i) st_rd <= r_wi_i;

			if (e_fall && !cpu_cap[10] && !cpu_cap[9]) begin
				if (cpu_cap[8])
					tb <= cpu_cap[7:0];
				else
					ta <= cpu_cap[7:0];
			end

			if (sm_rise && sm_rd)
				cc <= {cap_a[7], cap_b};

			if (st_rise) begin
				busy <= 1'b0;
				if (st_rd) begin
					ta <= cap_a;
					tb <= cap_b;
				end
			end
			// Set as the TB access ends, once the mailbox has been accessed.
			if (ve_rise)
				busy <= 1'b1;
		end
	end

	always_ff @(posedge clk) begin
		if (ss_load) begin
			cpu_cap <= 11'h600;      // deselected read
			cap_a   <= 8'h00;
			cap_b   <= 8'h00;
		end else begin
			if (e_i)
				cpu_cap <= {cs_n_i, r_w_i, b_a_i, d_i};
			if (!sm_n_i || !st_n_i) begin
				cap_a <= a_i;
				cap_b <= b_i;
			end
		end
	end

	// Savestate word at SS_BASE

	always_comb begin
		ss_live      = '0;
		ss_live.ta   = ta;
		ss_live.tb   = tb;
		ss_live.cc   = cc;
		ss_live.busy = busy;
	end

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (EF9341_SS_BITS),
		.DEFAULT   ('0),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk(clk), .ss_din(ss_din), .ss_addr(ss_addr), .ss_wren(ss_wren), .ss_rst(ss_rst),
		.ss_dout(ss_dout), .live(ss_live), .saved(ss_st), .load(ss_load)
	);
endmodule
