// Copyright (c) 2026 Jamie Blanks

// Video adapter at the board edge. It stands in for the colour encoder and
// for the TV's sync separator: the board hands over the encoder inputs
// ({R, G, B, L}, blanking, composite sync) and the VDC timing pins, and this
// turns them into RGB888 with separate syncs and blanks.
//
// Colour: one table per encoder, indexed by {R, G, B, L}. L is the
// intensity input as wired into the encoder; 1 is the brighter colour.
//
// Blanks: the encoder's own blanking input decides what is drawn. HBlank is
// the VDC HBL pin. VBlank takes the blanking net only while HBL is low, so
// the per-line VBL pulses a G7000 or G7400 board makes during its frame
// extension, which all fall inside HBL, never reach it.
//
// HSync: VDC pin 5, taken between the two edges it makes inside HBL. On an
// 8245 that is plain HSYNC. On an 8244 the pin is HSYNC XOR vertical sync,
// so during vertical sync the pulse is a notch; comparing against the
// pin's level at the start of HBL recovers it either way:
//
//   HBL       _/‾‾‾‾‾‾‾‾‾‾‾‾‾\______
//   pin 5     ____/‾‾‾\_________     normal line
//   pin 5     ‾‾‾‾\___/‾‾‾‾‾‾‾‾‾     vertical sync line (8244)
//   hsync_o   ____/‾‾‾\_________     both
//
// On the line where 8244 vertical sync starts the pin stays high to the
// end of HBL, so that one pulse is wider.
//
// VSync: an integrator on composite sync, one step per pixel, up while sync
// is active and down while not, held between 0 and 255. Normal lines keep it
// near 0; the long pulses of vertical sync drive it to 255. VSync follows
// its top bit and changes only as HSync rises.
//
// Scan-out: a TV keeps scanning when the signal stops or loses vertical
// sync, and so does this. A flywheel counts the board's pixels and lines
// while they come (follow). When the board stops (a cold start hold or a
// savestate park) it runs on by itself at the board's nominal timing, and
// when the board runs without vertical sync it gives one at the nominal
// frame length. Its frames have no active lines, except that a frame the
// board left part drawn is finished, so every frame the scaler sees has the
// normal active size or none. It locks back by moving
// its vertical sync at most SLIP lines a frame toward the board's, and
// follows again once the board's lands on its line 0 twice in a row.
//
// Savestate: the separator is saved, and so is the flywheel as it was when
// the engine stopped the machine. The flywheel keeps scanning through the
// park and the restore, and holds ss_busy until it comes round to that
// point again, so the board restarts exactly where the flywheel expects
// it, whichever machine the state came from.

module o2_video
	import o2_pkg::*;
#(
	parameter integer SS_BASE   = 440,        // SSW_VIDEO
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic       clk,
	input  o2_model_e  model,
	input  o2_video_t  video_i,     // selected board video_o
	output logic       ce_pix,      // one clk per pixel (each VDC CLK edge)
	output logic [7:0] r_o,
	output logic [7:0] g_o,
	output logic [7:0] b_o,
	output logic       hsync_o,     // active high
	output logic       vsync_o,     // active high
	output logic       hblank_o,
	output logic       vblank_o,
	output logic [3:0] dbg_idx_o,   // {r, g, b, l} of the pixel on r_o/g_o/b_o, same clk
	input  logic        ss_stop,    // savestate engine stop: the board is frozen
	output logic        ss_busy,    // scan-out not yet back at the park point
	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);

	// ------------------------------------------------------------------
	// Colour tables, index {R, G, B, L}
	// ------------------------------------------------------------------

	// Odyssey2 IC1, 612160-1 NTSC encoder, from screen captures of a real
	// Odyssey2 (inferred: capture chain unknown).
	function automatic logic [23:0] pal_o2(input logic [3:0] i);
		logic [23:0] c;
		case (i)
			4'h0: c = 24'h000000;  4'h1: c = 24'h5F6E6B;   // black, grey
			4'h2: c = 24'h0E3DD4;  4'h3: c = 24'h6AA1FF;   // blue
			4'h4: c = 24'h00981B;  4'h5: c = 24'h3DF07A;   // green
			4'h6: c = 24'h00BBD9;  4'h7: c = 24'h31FFFF;   // cyan
			4'h8: c = 24'hC70008;  4'h9: c = 24'hFF4255;   // red
			4'hA: c = 24'hCC16B3;  4'hB: c = 24'hFF98FF;   // violet
			4'hC: c = 24'h9D8710;  4'hD: c = 24'hD9AD5D;   // yellow
			4'hE: c = 24'hE1DEE1;  default: c = 24'hFFFFFF; // light grey, white
		endcase
		return c;
	endfunction

	// G7000 IC29, 612160-3 PAL encoder, calibrated against a real Videopac
	// (inferred: method unknown).
	function automatic logic [23:0] pal_g7000(input logic [3:0] i);
		logic [23:0] c;
		case (i)
			4'h0: c = 24'h000000;  4'h1: c = 24'h676767;
			4'h2: c = 24'h1A37BE;  4'h3: c = 24'h5C80F6;
			4'h4: c = 24'h006D07;  4'h5: c = 24'h56C469;
			4'h6: c = 24'h2AAABE;  4'h7: c = 24'h77E6EB;
			4'h8: c = 24'h790000;  4'h9: c = 24'hC75151;
			4'hA: c = 24'h94309F;  4'hB: c = 24'hDC84E8;
			4'hC: c = 24'h77670B;  4'hD: c = 24'hC6B86A;
			4'hE: c = 24'hCECECE;  default: c = 24'hFFFFFF;
		endcase
		return c;
	endfunction

	// SCART levels of one channel on the French G7400 board (Jopac): a diode
	// OR of a 7407 colour output with a 560R pull-up and a 7407 intensity
	// output with a 1k5 pull-up, into the TV's 75R. With 0.65 V per diode and
	// 0.7 V as full scale: colour 0.514 V (0xBB), intensity 0.207 V (0x4B),
	// both 0.676 V (0xF6).
	function automatic logic [7:0] scart(input logic c, input logic l);
		case ({c, l})
			2'b00:   return 8'h00;
			2'b01:   return 8'h4B;
			2'b10:   return 8'hBB;
			default: return 8'hF6;
		endcase
	endfunction

	// Primary plus a luminance step, clipped at full scale.
	function automatic logic [7:0] lum_add(input logic [7:0] base, input logic l);
		logic [8:0] s;
		s = {1'b0, base} + (l ? 9'h04B : 9'h000);
		return s[8] ? 8'hFF : s[7:0];
	endfunction

	logic [3:0]  idx;
	logic [23:0] rgb;

	// VBL already reaches us through the blanking net.
	/* verilator lint_off UNUSEDSIGNAL */
	logic unused_vbl;
	assign unused_vbl = video_i.vbl;
	/* verilator lint_on UNUSEDSIGNAL */

	assign idx = {video_i.r, video_i.g, video_i.b, video_i.l};

	// C52 SECAM coder: its Y matrix has the standard weights, so a TV decodes
	// each colour bit to one primary, and LUMINANCE adds luminance only. The
	// primary 0xBB and step 0x4B are the SCART proportions (inferred: the
	// coder's LUMINANCE weight is unread).
	localparam logic [7:0] SEC_P = 8'hBB;

	// G7400 TEA1002, pin 9 at +5 V and INV grounded: 75 % colour bars with
	// white at 100 %, which decode to primaries of 0xBF. Intensity joins the
	// luminance node through an 8k2 resistor; the SCART step 0x4B stands in
	// for its size (inferred).
	localparam logic [7:0] TEA_P = 8'hBF;

	// Odyssey3: an NTSC 8244 machine, given the Odyssey2 table (inferred:
	// encoder unknown).
	always_comb begin
		case (model)
			O2_G7000: rgb = pal_g7000(idx);
			O2_C52:   rgb = {lum_add(video_i.r ? SEC_P : 8'h00, video_i.l),
			                 lum_add(video_i.g ? SEC_P : 8'h00, video_i.l),
			                 lum_add(video_i.b ? SEC_P : 8'h00, video_i.l)};
			O2_G7400: rgb = (video_i.r & video_i.g & video_i.b) ? 24'hFFFFFF :
			                {lum_add(video_i.r ? TEA_P : 8'h00, video_i.l),
			                 lum_add(video_i.g ? TEA_P : 8'h00, video_i.l),
			                 lum_add(video_i.b ? TEA_P : 8'h00, video_i.l)};
			O2_JOPAC: rgb = {scart(video_i.r, video_i.l), scart(video_i.g, video_i.l),
			                 scart(video_i.b, video_i.l)};
			default:  rgb = pal_o2(idx);
		endcase
	end

	// ------------------------------------------------------------------
	// Timing constants
	// ------------------------------------------------------------------

	// Measured on the boards: HBL is 88 pixels, HSync rises 10 pixels into it
	// for 34, VSync lasts 3 lines and rises at an HSync rise.
	localparam logic [8:0] HBL_PX = 9'd88;
	localparam logic [8:0] HS_AT  = 9'd10;
	localparam logic [8:0] HS_PX  = 9'd34;
	localparam logic [8:0] VS_LN  = 9'd3;
	localparam logic signed [10:0] SLIP = 11'sd8;   // lines a frame may stretch or shrink

	logic       ntsc;
	logic [8:0] line_px;     // pixels per line
	logic [8:0] frame_ln;    // lines per frame
	logic [7:0] act_ln;      // active lines per frame
	logic [2:0] px_last;     // clk per pixel - 1

	assign ntsc     = (model == O2_ODYSSEY2) || (model == O2_ODYSSEY3);
	assign line_px  = ntsc ? 9'd455 : 9'd456;
	assign frame_ln = ntsc ? 9'd263 : 9'd313;
	assign act_ln   = ntsc ? 8'd242 : 8'd243;
	assign px_last  = ntsc ? 3'd5   : 3'd4;

	// ------------------------------------------------------------------
	// Saved state: sync separator, and the flywheel at the park
	// ------------------------------------------------------------------

	typedef struct packed {
		logic [7:0] integ;
		logic       pin_ref;     // pin 5 level when HBL rose
		logic       bvs;         // VSync from the board
		logic       bvbl;        // VBlank from the board
		logic [8:0] p_fv;
		logic [8:0] p_px;
		logic [8:0] p_flen;
		logic [8:0] p_bvs_line;
		logic [7:0] p_act_seen;
		logic       p_follow;
		logic       p_hlock;
		logic       p_finish;
		logic       p_line_act;
		logic       p_svs;
		logic       p_bvs_seen;
		logic [1:0] p_aligned;
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	/* verilator lint_off PROCASSINIT */
	state_t st    = '0;
	logic   hbl_q = 1'b0;
	logic   bhs_q = 1'b0;
	/* verilator lint_on PROCASSINIT */
	state_t st_saved;
	logic   st_load;

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (SS_BITS),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk     (clk),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout),
		.live    (st),
		.saved   (st_saved),
		.load    (st_load)
	);

	// ------------------------------------------------------------------
	// Sync separator: the board's timing
	// ------------------------------------------------------------------

	logic hbl_rise, ref_now, hs;
	logic b_ce, b_hs_rise, b_vs_rise;

	assign hbl_rise  = video_i.hbl & ~hbl_q;
	assign ref_now   = hbl_rise ? video_i.hsync : st.pin_ref;
	assign hs        = video_i.hbl & (video_i.hsync ^ ref_now);
	assign b_ce      = video_i.ce_pix;
	assign b_hs_rise = hs & ~bhs_q;
	assign b_vs_rise = b_hs_rise & st.integ[7] & ~st.bvs;

	// ------------------------------------------------------------------
	// Flywheel
	// ------------------------------------------------------------------

	/* verilator lint_off PROCASSINIT */
	logic       follow   = 1'b0;     // outputs come from the board
	logic       hlock    = 1'b0;     // board pixels and lines, flywheel frames
	logic [8:0] fv       = 9'd0;     // line in the flywheel frame, 0 = VSync line
	logic [8:0] px       = 9'd0;     // pixel in the line, 0 = HBL start
	logic [2:0] px_clk   = 3'd0;     // clk since the flywheel's last pixel
	logic [3:0] bgap     = 4'd15;    // clk since the board's last pixel
	logic [8:0] flen     = 9'd313;   // length of this flywheel frame
	logic       finish   = 1'b0;     // finishing a frame the board left part drawn
	logic       line_act = 1'b0;     // this flywheel line is active
	logic       svs      = 1'b0;     // flywheel VSync
	logic       bvs_seen = 1'b0;     // a board VSync came in this flywheel frame
	logic [8:0] bvs_line = 9'd0;     // on this flywheel line
	logic [1:0] aligned  = 2'd0;     // board VSyncs in a row on line 0
	logic [7:0] act_seen = 8'd0;     // active lines output since VSync
	logic [1:0] missed   = 2'd0;     // park frames that did not pass the park point
	logic       stop_q   = 1'b0;
	logic       shs_q    = 1'b0;
	logic       de_q     = 1'b0;
	logic       vs_q     = 1'b0;
	/* verilator lint_on PROCASSINIT */

	logic own, freeze, snap, f_px, f_line, f_hs_rise, last_line, shs, at_park, de_o;

	// The flywheel makes its own pixels and lines unless the board's drive it.
	assign own    = !follow && !hlock;
	assign freeze = ss_stop || (bgap >= 4'd8);
	assign shs    = (px >= HS_AT) && (px < HS_AT + HS_PX);

	// Back on the board's lines once it runs, at an HBL rise in a blank line.
	assign snap = own && !freeze && hbl_rise && !line_act && !finish;

	assign f_px      = own ? (px_clk >= px_last) : b_ce;
	assign f_line    = own ? ((f_px && px == line_px - 9'd1) || snap) : hbl_rise;
	assign f_hs_rise = own ? (shs && !shs_q) : b_hs_rise;
	assign last_line = (fv >= flen - 9'd1);

	// The clk after the flywheel's pixel at the park point.
	assign at_park = own && (fv == st.p_fv) && (px == st.p_px) && (px_clk == 3'd0);
	assign ss_busy = ss_stop && !at_park && (missed < 2'd2);

	// Where the board's next VSync falls in the frame starting now, from
	// where the last one fell: -frame_ln/2 < x <= frame_ln/2, and the new
	// frame is that much longer, by at most SLIP lines.
	logic signed [10:0] x_raw, x, slip;

	always_comb begin
		x_raw = bvs_seen ? $signed(11'(bvs_line) + 11'(frame_ln) - 11'(flen)) : 11'sd0;
		x     = (x_raw > $signed(11'(frame_ln >> 1))) ? x_raw - $signed(11'(frame_ln)) : x_raw;
		if (x > SLIP)
			slip = SLIP;
		else if (x < -SLIP)
			slip = -SLIP;
		else
			slip = x;
	end

	assign de_o = !hblank_o && !vblank_o;

	always_ff @(posedge clk) begin
		hbl_q  <= video_i.hbl;
		bhs_q  <= hs;
		shs_q  <= shs;
		stop_q <= ss_stop;
		de_q   <= de_o;
		vs_q   <= vsync_o;
		bgap   <= b_ce ? 4'd0 : (bgap == 4'd15) ? 4'd15 : bgap + 4'd1;

		// Separator, and the flywheel captured as the machine stops
		if (st_load) begin
			st <= st_saved;
		end else begin
			st.pin_ref <= ref_now;
			if (video_i.ce_pix) begin
				if (!video_i.csync_n)
					st.integ <= st.integ + {7'd0, st.integ != 8'hFF};
				else
					st.integ <= st.integ - {7'd0, st.integ != 8'h00};
			end
			if (!video_i.hbl)
				st.bvbl <= video_i.blank;
			if (b_hs_rise)
				st.bvs <= st.integ[7];
			if (ss_stop && !stop_q) begin
				st.p_fv       <= fv;
				st.p_px       <= px;
				st.p_flen     <= flen;
				st.p_bvs_line <= bvs_line;
				st.p_act_seen <= act_seen;
				st.p_follow   <= follow;
				st.p_hlock    <= hlock;
				st.p_finish   <= finish;
				st.p_line_act <= line_act;
				st.p_svs      <= svs;
				st.p_bvs_seen <= bvs_seen;
				st.p_aligned  <= aligned;
			end
		end

		// Pixels and lines
		if (own)
			px_clk <= f_px ? 3'd0 : (px_clk == 3'd7) ? 3'd7 : px_clk + 3'd1;
		else
			px_clk <= b_ce ? 3'd0 : (px_clk == 3'd7) ? 3'd7 : px_clk + 3'd1;
		if (f_line)
			px <= 9'd0;
		else if (f_px)
			px <= px + 9'd1;

		if (f_line) begin
			if (last_line) begin
				fv       <= 9'd0;
				finish   <= 1'b0;
				line_act <= 1'b0;
				bvs_seen <= 1'b0;
				if (follow)
					flen <= frame_ln;
				else if (ss_stop)
					flen <= st.p_flen;
				else
					flen <= 9'(11'(frame_ln) + slip);
			end else begin
				fv       <= fv + 9'd1;
				line_act <= finish && (act_seen < act_ln);
			end
		end
		// A cold start (ss_rst without a park) may change the model.
		if (ss_rst && !ss_stop)
			flen <= frame_ln;
		if (f_hs_rise)
			svs <= (fv < VS_LN);

		// Active lines output since VSync
		if (vsync_o && !vs_q)
			act_seen <= 8'd0;
		else if (de_o && !de_q && act_seen != 8'hFF)
			act_seen <= act_seen + 8'd1;

		// Park frames that did not come round to the park point
		if (!ss_stop || at_park)
			missed <= 2'd0;
		else if (f_line && last_line && missed != 2'd3)
			missed <= missed + 2'd1;

		// Modes
		if (follow) begin
			// The board's VSync restarts the count; one missing on line 0
			// becomes the flywheel's.
			if (b_vs_rise)
				fv <= 9'd0;
			else if (f_hs_rise && fv == 9'd0) begin
				follow <= 1'b0;
				hlock  <= 1'b1;
			end
		end else if (hlock && b_vs_rise) begin
			bvs_seen <= 1'b1;
			bvs_line <= fv;
			if (fv != 9'd0)
				aligned <= 2'd0;
			else if (aligned == 2'd1) begin
				follow  <= 1'b1;
				hlock   <= 1'b0;
				aligned <= 2'd0;
			end else
				aligned <= aligned + 2'd1;
		end
		if (snap)
			hlock <= 1'b1;

		// The board stops: run on alone. A frame it left part drawn is
		// finished. A line already past HBL keeps the board's active state;
		// one still in HBL is active only if the frame needs it.
		if (freeze && !own) begin
			follow <= 1'b0;
			hlock  <= 1'b0;
			if (follow) begin
				finish   <= (act_seen != 8'd0) && (act_seen < act_ln);
				line_act <= (px >= HBL_PX) ? !st.bvbl : (act_seen != 8'd0) && (act_seen < act_ln);
			end
		end

		// The engine lets the machine go at the park point: carry on as then.
		if (stop_q && !ss_stop) begin
			follow   <= st.p_follow;
			hlock    <= st.p_hlock;
			finish   <= st.p_finish;
			line_act <= st.p_line_act;
			svs      <= st.p_svs;
			flen     <= st.p_flen;
			bvs_seen <= st.p_bvs_seen;
			bvs_line <= st.p_bvs_line;
			aligned  <= st.p_aligned;
			act_seen <= st.p_act_seen;
			bgap     <= 4'd0;
		end
	end

	// ------------------------------------------------------------------
	// Outputs, all registered together
	// ------------------------------------------------------------------

	always_ff @(posedge clk) begin
		ce_pix    <= f_px;
		dbg_idx_o <= idx;
		{r_o, g_o, b_o} <= video_i.blank ? 24'd0 : rgb;
		hsync_o   <= own ? shs : hs;
		hblank_o  <= own ? (px < HBL_PX) : video_i.hbl;
	end

	assign vsync_o  = follow ? st.bvs  : svs;
	assign vblank_o = follow ? st.bvbl : !line_act;

endmodule
