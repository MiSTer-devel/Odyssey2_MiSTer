// Copyright (c) 2026 Jamie Blanks

// Intel 8244 (NTSC) and 8245 (PAL) video display controller.
//
// This module holds the sync generator, the CPU bus interface, the control,
// status, colour, position and sound registers, the interrupt flip-flop and
// the sound generator. Characters, quads, sprites, the grid and collision
// detection live in i8244_gfx.
//
// Horizontal timing in half-CLK steps from the rise of HBL. The active part
// of the line follows, so a line is LINE_HALF steps in all:
//
//   HBL    /‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\______
//   HSYNC  ______/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\___________________________
//   BG     ____________________________/‾‾‾‾‾‾‾‾\______________
//          0     10                44  48       66            88
//
// Lines count from the end of the VBL in use: this chip's own VBL in master
// mode, the VBL pin in slave mode, where a fall restarts the count at the
// next HBL. The own sequence is 242 active lines and 21 lines of VBL. A
// G7000 or G7400 board holds the 8245 in slave mode after its VBL and pulses
// the pin once per line, which keeps the count at zero until the board lets
// go. The Y position the CPU reads steps at the start of BG, so it reads 1
// through the first line after VBL and F2 through the last active line.
// Objects and the grid are placed against that same Y.

module i8244 #(
	parameter integer VARIANT   = 8244,                         // 8244 (NTSC) or 8245 (PAL)
	parameter integer LINE_HALF = (VARIANT == 8244) ? 455 : 456, // half-CLK per line; 454 = 227 CLK
	parameter bit     HORZ_IRQ  = (VARIANT == 8245),             // horizontal interrupt on control bit 0
	parameter         CHR_INIT  = "rtl/roms/data5.mem",
	parameter         CHR_MIF   = "rtl/roms/data5.mif",   // Quartus init, passed to i8244_gfx
	parameter bit     X9_HALF   = 1'b1,                          // passed to i8244_gfx
	parameter bit     COLL_EDGE = 1'b1,                          // passed to i8244_gfx
	parameter bit     SAVESTATE = 1'b1                           // 0: no savestate words
) (
	input  logic       clk,
	input  logic       ce,          // CLK rising
	input  logic       ce_fall,     // CLK falling

	output logic       irq_n_o,     // 2   INTR
	input  logic       stb_i,       // 3   STB
	output logic       bg_o,        // 4   BG
	output logic       hsync_o,     // 5   HSYNC (8245) / composite sync (8244)
	input  logic       m_s_i,       // 6   M/S, 1 = master
	output logic       hbl_o,       // 7   HBL, always driven
	input  logic       vbl_i,       // 8   VBL
	output logic       vbl_o,
	output logic       vbl_oe,      //     = m_s_i
	input  logic       cx_i,        // 9   CX
	output logic       l_o,         // 10  L
	input  logic       cs_n_i,      // 11  CS
	input  logic       wr_n_i,      // 12  WR
	input  logic       rd_n_i,      // 13  RD
	input  logic [7:0] d_i,         // 15-17 D7-D5, 21-25 D4-D0
	output logic [7:0] d_o,
	output logic       d_oe,
	output logic       r_o,         // 18  R
	output logic       g_o,         // 19  G
	output logic       b_o,         // 20  B
	input  logic       ale_i,       // 26  ALE
	output logic       snd_o,       // 27  SND

	input  logic [8:0] rom_wr_addr, // OSD charset override
	input  logic [7:0] rom_wr_data,
	input  logic       rom_wr_en,

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout,

	output logic [3:0]  snd_level_o      // the level pin 27 SND averages to
);

	`include "ss_map.svh"

	import i8244_pkg::*;

	localparam bit IS_8244 = (VARIANT == 8244);

	// Both chips interrupt on CX overlap. The 8244 also interrupts at the
	// start of its own VBL; the 8245 leaves that to its boards and instead
	// has the sound interrupt (control bit 2) and, by parameter, the
	// horizontal one (control bit 0). On the 8244 those bits are only stored.
	localparam bit VERT_IRQ = IS_8244;
	localparam bit SND_IRQ  = !IS_8244;
	localparam bit H_IRQ    = !IS_8244 && HORZ_IRQ;

	localparam [8:0] LINE_END  = LINE_HALF[8:0] - 9'd1;
	localparam [8:0] HBL_START = LINE_HALF[8:0] - 9'd88;   // HBL 12.32 us
	localparam [8:0] HSYNC_ON  = HBL_START + 9'd10;        // 1.4 us into HBL
	localparam [8:0] HSYNC_OFF = HSYNC_ON + 9'd34;         // 4.76 us wide
	localparam [8:0] BG_ON     = HBL_START + 9'd48;        // 6.72 us into HBL
	localparam [8:0] BG_OFF    = BG_ON + 9'd18;            // 2.52 us wide
	localparam [8:0] HSTAT_ON  = HBL_START - (IS_8244 ? 9'd141 : 9'd142); // 8244 as measured; 8245 20 us
	localparam [8:0] SERR_ON   = HBL_START - 9'd21;        // 2.9 us before HBL

	localparam [8:0] V_ACTIVE  = 9'd242;
	localparam [8:0] V_LAST    = V_ACTIVE + 9'd20;         // last of 21 VBL lines
	localparam [8:0] VS_FIRST  = V_ACTIVE + 9'd3;          // 8244 vertical sync starts on VBL line 3

	localparam [7:0] A_CTRL   = 8'hA0;
	localparam [7:0] A_STATUS = 8'hA1;
	localparam [7:0] A_COLL   = 8'hA2;
	localparam [7:0] A_COLOR  = 8'hA3;
	localparam [7:0] A_Y      = 8'hA4;
	localparam [7:0] A_X      = 8'hA5;
	localparam [7:0] A_SND0   = 8'hA7;
	localparam [7:0] A_SND1   = 8'hA8;
	localparam [7:0] A_SND2   = 8'hA9;
	localparam [7:0] A_SNDCTL = 8'hAA;

	wire half = ce | ce_fall;

	// ------------------------------------------------------------------
	// Savestate: the core's state from SSW_VDC_CORE, the gfx block's below
	// it. A save is taken in the own VBL with the bus idle, so bus samples
	// and edge histories are not saved: they follow their pins while the
	// words load.
	// ------------------------------------------------------------------

	i8244_state_t ss_live, ss_st;
	logic         ss_load;
	logic [63:0]  core_ss_dout, gfx_ss_dout;

	ss_state #(
		.ADDR      (SSW_VDC_CORE),
		.BITS      (I8244_SS_BITS),
		.DEFAULT   ('0),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk(clk), .ss_din(ss_din), .ss_addr(ss_addr), .ss_wren(ss_wren), .ss_rst(ss_rst),
		.ss_dout(core_ss_dout), .live(ss_live), .saved(ss_st), .load(ss_load)
	);

	assign ss_dout = (ss_addr < 10'(SSW_VDC_CORE)) ? gfx_ss_dout : core_ss_dout;

	// ------------------------------------------------------------------
	// Sync generator
	// ------------------------------------------------------------------

	logic [8:0] hpos;        // half-CLK steps since HBL fell
	logic [8:0] vcnt;        // lines since the VBL in use ended
	logic       own_vbl;
	logic       vbl_use_q;
	logic       vrst;        // slave VBL fell; the count restarts at the next HBL
	logic       vs_on;       // 8244 vertical sync lines
	logic       half_q;      // the clock after a half-CLK step; 0 while parked

	always_ff @(posedge clk)
		half_q <= half;

	wire hbl      = (hpos >= HBL_START);
	wire hsync    = (hpos >= HSYNC_ON) && (hpos < HSYNC_OFF);
	wire bg       = (hpos >= BG_ON) && (hpos < BG_OFF);
	wire vbl_use  = m_s_i ? own_vbl : vbl_i;
	// VBL edges are taken only in the clock after a half-CLK step, so
	// nothing moves while the enables are stopped.
	wire vbl_fall = half_q & vbl_use_q & ~vbl_use;
	wire pin_fall = vbl_fall & ~m_s_i;
	wire hbl_rise = half && (hpos == HBL_START - 9'd1);
	wire own_end  = own_vbl && (vcnt == V_LAST);
	wire own_rise = hbl_rise && !own_vbl && (vcnt == V_ACTIVE - 9'd1);

	// Y is the line count until BG starts and one more from there on.
	wire       y_early = (hpos >= HBL_START) && (hpos < BG_ON);
	wire [8:0] ybeam   = vcnt + {8'd0, !y_early};

	// Status bit 0: from about 20 us before HBL to the start of BG, on
	// lines whose Y is F2 or less.
	wire hstat    = (hpos >= HSTAT_ON) && (hpos < BG_ON) && (ybeam <= V_ACTIVE);
	// Bit 0 rises at the next half-CLK step
	wire hstat_on = half && (hpos == HSTAT_ON - 9'd1) && (vcnt < V_ACTIVE);

	always_ff @(posedge clk) begin
		if (ss_load) begin
			hpos      <= ss_st.hpos;
			vcnt      <= ss_st.vcnt;
			vs_on     <= ss_st.vs_on;
			// In master mode the own VBL is exactly the lines past the active ones.
			own_vbl   <= (ss_st.vcnt >= V_ACTIVE);
			vrst      <= 1'b0;
			vbl_use_q <= vbl_use;
		end else begin
			if (half_q)
				vbl_use_q <= vbl_use;
			if (half)
				hpos <= (hpos == LINE_END) ? 9'd0 : hpos + 9'd1;

			if (hbl_rise) begin
				if (own_end)
					own_vbl <= 1'b0;
				else if (vcnt == V_ACTIVE - 9'd1)
					own_vbl <= 1'b1;
			end

			// The own sequence wraps at the end of its VBL. In slave mode a
			// fall of the VBL pin, which a G7000 board makes in every line of
			// its frame extension, holds the count at zero.
			if (hbl_rise) begin
				vcnt <= (own_end || vrst || pin_fall) ? 9'd0 : vcnt + 9'd1;
				vrst <= 1'b0;
			end else if (pin_fall) begin
				vrst <= 1'b1;
			end

			// From the end of HSYNC on VBL line 3 to 21 half-CLK before the
			// HBL that starts VBL line 6.
			if (half && hpos == HSYNC_OFF - 9'd1 && vcnt == VS_FIRST)
				vs_on <= 1'b1;
			else if (half && hpos == SERR_ON - 9'd1 && vcnt == VS_FIRST + 9'd2)
				vs_on <= 1'b0;
		end
	end


	// The 8244 pin is HSYNC XOR vertical sync: one long pulse with a low
	// notch where each HSYNC would be.
	wire csync = hsync ^ vs_on;

	assign hbl_o   = hbl;
	assign bg_o    = bg;
	assign hsync_o = IS_8244 ? csync : hsync;
	assign vbl_o   = own_vbl;
	assign vbl_oe  = m_s_i;

	// ------------------------------------------------------------------
	// CPU bus. The address latches on the fall of ALE; WR and RD act on
	// their rising edge with CS low. Bus values come from the clock before
	// the edge, while the strobe was still active.
	// ------------------------------------------------------------------

	logic       ale_q, wr_lo, rd_lo, cs_lo;   // strobe levels last clock, 1 = active
	logic [7:0] d_q;
	logic [7:0] addr;

	always_ff @(posedge clk) begin
		ale_q <= ale_i;
		wr_lo <= !wr_n_i;
		rd_lo <= !rd_n_i;
		cs_lo <= !cs_n_i;
		d_q   <= d_i;
		if (ss_load)
			addr <= 8'h00;
		else if (ale_q && !ale_i)
			addr <= d_q;
	end

	wire wr_e = wr_lo && wr_n_i && cs_lo;
	wire rd_e = rd_lo && rd_n_i && cs_lo;

	// 0xB0-0xBF mirror the control block at 0xA0-0xAF.
	wire [7:0] reg_addr = (addr[7:5] == 3'b101) ? {addr[7:5], 1'b0, addr[3:0]} : addr;

	wire stat_rd = rd_e && (reg_addr == A_STATUS);
	wire x_rd    = rd_e && (reg_addr == A_X);

	// ------------------------------------------------------------------
	// Control, collision enable, colour and sound control registers
	// ------------------------------------------------------------------

	logic [7:0] ctrl, coll_en, color;
	logic [7:0] snd_ctl;     // bit 6 has no function and reads 0

	always_ff @(posedge clk) begin
		if (ss_load) begin
			ctrl    <= ss_st.ctrl;
			coll_en <= ss_st.coll_en;
			color   <= ss_st.color;
			snd_ctl <= ss_st.snd_ctl & 8'hBF;
		end else if (wr_e) begin
			case (reg_addr)
				A_CTRL:   ctrl    <= d_q;
				A_COLL:   coll_en <= d_q;
				A_COLOR:  color   <= d_q;
				A_SNDCTL: snd_ctl <= d_q & 8'hBF;
				default: ;
			endcase
		end
	end

	// ------------------------------------------------------------------
	// Sound: three 8-bit shift registers in a 24-bit ring, shifted at a
	// quarter or a sixteenth of the line rate, A9 bit 0 first. Noise adds
	// a feedback tap from bit 5. The volume chops the output with a duty of
	// V/16 at the CLK rate. A write to A7-A9 holds off the next HBL's shift
	// by one line without moving the prescaler, so a three-byte load that
	// meets a shift stays whole.
	// ------------------------------------------------------------------

	logic [23:0] sr;         // A7 = 23:16, A8 = 15:8, A9 = 7:0
	logic [3:0]  snd_pre;    // line prescaler
	logic [4:0]  snd_cnt;    // shifts, modulo 24
	logic        snd_bit;    // last bit shifted out
	logic [3:0]  chop;
	logic        sh_written; // A7-A9 written since the last HBL
	logic        sh_pending; // a shift held off by a write

	wire [3:0] pre_n    = snd_pre + 4'd1;
	wire       noise    = snd_ctl[4];
	wire       snd_due  = snd_ctl[5] ? (pre_n[1:0] == 2'd0) : (pre_n == 4'd0);
	wire       shift_e  = hbl_rise && (snd_due || sh_pending) && !sh_written;
	wire       fb       = sr[0] ^ (noise & sr[5]);
	wire       snd_wrap = shift_e && (snd_cnt == 5'd23);
	wire       sh_wr    = wr_e && (reg_addr == A_SND0 || reg_addr == A_SND1 || reg_addr == A_SND2);

	always_ff @(posedge clk) begin
		if (ss_load) begin
			sr         <= ss_st.sr;
			snd_pre    <= ss_st.snd_pre;
			snd_cnt    <= ss_st.snd_cnt;
			snd_bit    <= ss_st.snd_bit;
			sh_written <= ss_st.sh_written;
			sh_pending <= ss_st.sh_pending;
			chop       <= ss_st.chop;
		end else begin
			if (hbl_rise) begin
				snd_pre    <= pre_n;
				sh_pending <= (snd_due || sh_pending) && sh_written;
			end
			if (sh_wr)
				sh_written <= 1'b1;
			else if (hbl_rise)
				sh_written <= 1'b0;
			if (ce)
				chop <= chop + 4'd1;
			if (shift_e) begin
				snd_bit <= sr[0];
				sr      <= {fb, sr[23:17], noise ? fb : sr[16], sr[15:1]};
				snd_cnt <= snd_wrap ? 5'd0 : snd_cnt + 5'd1;
			end
			// A CPU write lands over a shift in the same clock.
			if (wr_e && reg_addr == A_SND0) sr[23:16] <= d_q;
			if (wr_e && reg_addr == A_SND1) sr[15:8]  <= d_q;
			if (wr_e && reg_addr == A_SND2) sr[7:0]   <= d_q;
		end
	end


	wire snd_on = snd_bit & snd_ctl[7];

	assign snd_o           = snd_on && (chop < snd_ctl[3:0]);
	assign snd_level_o = snd_on ? snd_ctl[3:0] : 4'd0;

	// ------------------------------------------------------------------
	// Beam position latches. X and Y follow the beam while the OR of STB
	// and control bit 1 is high. Its fall freezes them; reading X releases
	// the freeze, and they follow again once the OR is high.
	// ------------------------------------------------------------------

	logic [7:0] xlat, ylat;
	logic       frozen, str_q;

	wire strobe_or = stb_i | ctrl[1];
	wire str_fall  = str_q & ~strobe_or;

	always_ff @(posedge clk) begin
		if (ss_load) begin
			ylat   <= ss_st.ylat;
			xlat   <= ss_st.xlat;
			frozen <= ss_st.frozen;
			str_q  <= strobe_or;
		end else begin
			if (ce) begin
				str_q <= strobe_or;
				if (strobe_or && !frozen) begin
					xlat <= hpos[8:1];
					ylat <= ybeam[7:0];
				end
			end
			if (ce && str_fall)
				frozen <= 1'b1;
			else if (x_rd)
				frozen <= 1'b0;
		end
	end

	// ------------------------------------------------------------------
	// Status latches and the interrupt flip-flop, cleared by a status read
	// ------------------------------------------------------------------

	logic       snd_need;    // status bit 2
	logic       vint_l;      // status bit 3, set at the start of the own VBL
	logic       int_ff;
	logic       ovl_q;
	logic [1:0] stat_ovl;

	wire ovl_rise = half & stat_ovl[0] & ~ovl_q;
	wire irq_set  = (VERT_IRQ && own_rise) || (ctrl[4] && ovl_rise)
	             || (SND_IRQ && ctrl[2] && snd_wrap) || (H_IRQ && ctrl[0] && hstat_on);

	always_ff @(posedge clk) begin
		if (ss_load) begin
			snd_need <= ss_st.snd_need;
			vint_l   <= ss_st.vint_l;
			int_ff   <= ss_st.int_ff;
			ovl_q    <= stat_ovl[0];
		end else begin
			if (half)
				ovl_q <= stat_ovl[0];
			if (snd_wrap)
				snd_need <= 1'b1;
			else if (stat_rd)
				snd_need <= 1'b0;
			if (own_rise)
				vint_l <= 1'b1;
			else if (stat_rd)
				vint_l <= 1'b0;
			if (irq_set)
				int_ff <= 1'b1;
			else if (stat_rd)
				int_ff <= 1'b0;
		end
	end

	assign irq_n_o = ~int_ff;

	// Bit 5 is undriven and reads the address bit, which is always 1 here.
	wire [7:0] status = {stat_ovl, addr[5], 1'b0, vint_l, snd_need, strobe_or, hstat};

	always_comb begin
		ss_live            = '0;
		ss_live.ctrl       = ctrl;
		ss_live.coll_en    = coll_en;
		ss_live.color      = color;
		ss_live.snd_ctl    = snd_ctl;
		ss_live.sr         = sr;
		ss_live.xlat       = xlat;
		ss_live.ylat       = ylat;
		ss_live.snd_need   = snd_need;
		ss_live.vint_l     = vint_l;
		ss_live.frozen     = frozen;
		ss_live.int_ff     = int_ff;
		ss_live.hpos       = hpos;
		ss_live.vcnt       = vcnt;
		ss_live.vs_on      = vs_on;
		ss_live.snd_pre    = snd_pre;
		ss_live.snd_cnt    = snd_cnt;
		ss_live.snd_bit    = snd_bit;
		ss_live.sh_written = sh_written;
		ss_live.sh_pending = sh_pending;
		ss_live.chop       = chop;
	end

	// ------------------------------------------------------------------
	// Read data. Undriven registers read back the address byte still held
	// on the bus; A0 bit 0 of the 8244 reads 0.
	// ------------------------------------------------------------------

	logic       acc_hit;
	logic [7:0] acc_rdata;
	logic [7:0] core_rd;

	always_comb begin
		core_rd = addr;
		case (reg_addr)
			A_CTRL:   core_rd = IS_8244 ? {ctrl[7:1], 1'b0} : ctrl;
			A_STATUS: core_rd = status;
			A_Y:      core_rd = ylat;
			A_X:      core_rd = xlat;
			A_SNDCTL: core_rd = snd_ctl;
			default: ;
		endcase
	end

	assign d_o  = acc_hit ? acc_rdata : core_rd;
	assign d_oe = !cs_n_i && !rd_n_i;

	// ------------------------------------------------------------------
	// Objects, grid and collisions
	// ------------------------------------------------------------------

	i8244_gfx #(
		.VARIANT   (VARIANT),
		.CHR_INIT  (CHR_INIT),
		.CHR_MIF   (CHR_MIF),
		.X9_HALF   (X9_HALF),
		.COLL_EDGE (COLL_EDGE),
		.SAVESTATE (SAVESTATE)
	) u_gfx (
		.clk         (clk),
		.ce          (ce),
		.ce_fall     (ce_fall),
		.hpos        (hpos),
		.vpos        (ybeam),
		.hbl         (hbl),
		.vbl         (vbl_use),
		.acc_addr    (reg_addr),
		.acc_wdata   (d_q),
		.acc_wr      (wr_e),
		.acc_rd      (rd_e),
		.acc_hit     (acc_hit),
		.acc_rdata   (acc_rdata),
		.reg_ctrl    (ctrl),
		.reg_color   (color),
		.reg_coll_en (coll_en),
		.cx          (cx_i),
		.pix_r       (r_o),
		.pix_g       (g_o),
		.pix_b       (b_o),
		.pix_l       (l_o),
		.stat_ovl    (stat_ovl),
		.rom_wr_addr (rom_wr_addr),
		.rom_wr_data (rom_wr_data),
		.rom_wr_en   (rom_wr_en),
		.ss_din      (ss_din),
		.ss_addr     (ss_addr),
		.ss_wren     (ss_wren),
		.ss_rst      (ss_rst),
		.ss_dout     (gfx_ss_dout)
	);

	// synthesis translate_off
	initial begin
		if (VARIANT != 8244 && VARIANT != 8245)
			$fatal(1, "i8244: VARIANT must be 8244 or 8245");
		if (LINE_HALF < 400 || LINE_HALF > 511)
			$fatal(1, "i8244: LINE_HALF %0d out of range", LINE_HALF);
	end
	// synthesis translate_on

endmodule
