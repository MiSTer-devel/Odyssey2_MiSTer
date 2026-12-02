// Copyright (c) 2026 Jamie Blanks

// Audio adapter at the board edge. Two sources, as on the real machines:
//
//   VDC level ──> RC low-pass ──> coupling cap ──────────────> console
//   Voice DAC ──> - mid-scale ──> DC block ──> RC ──> RC ────> Voice
//
// The console path stands in for the Odyssey2's SND network into its RF
// modulator: a pole near 24 kHz and the modulator's coupling capacitor near
// 3 Hz. The other boards get the same corners (inferred: their modulator or
// SCART audio input networks are unread). The Voice path stands in for the
// speech board's RC filters, a two-pole low-pass near 5 kHz, ahead of its own
// amplifier and speaker.
//
// Every filter is one RC pole stepped at a tick of about 1.12 MHz on every
// model (clk / 38 at 42.95 MHz, clk / 32 at 35.5 MHz), so one set of shifts
// gives the same corners everywhere:
//
//   shift 3  23.6-24.0 kHz     shift 4  11.4-11.6 kHz     shift 5  5.6-5.7 kHz
//   shift 14 10.8-11.0 Hz      shift 16 2.7 Hz
//
// Levels: console 0-15 x 1024, Voice (DAC - 64) x 128. A one-pole low-pass
// never leaves the range of its input, and a high-pass at most doubles the
// Voice's swing, so the console stays within +-15360 and the Voice within
// +-16256.
//
// The real Voice has its own speaker and volume slider, so the balance is
// the user's. With the Voice fitted the Voice takes VOC_GAIN (x 3.5) and
// the console drops by 2^CON_ATT (-12 dB); vol_i then picks:
//
//   0 Normal         speech a few dB over a full-level console tone
//   1 Console -6dB   console a further -6 dB
//   2 Console -14dB  console a further -14.5 dB (x 3/16): speech about
//                    16 dB over the key beeps, as recorded from a real
//                    Voice and console
//   3 Voice -6dB     Voice -6 dB
//
// Speech centred on mid-scale stays within +-8192, so no step clips even
// beside a full console; anything louder saturates rather than wraps.
// Without the Voice the console is unchanged.
//
// While the savestate engine holds the machine (ss_stop) the tick divider
// and every filter hold, and all of them are saved, so a loaded machine
// plays the same samples on the same clks as the one that saved.

module o2_audio
	import o2_pkg::*;
#(
	parameter integer SS_BASE   = 432,        // SSW_AUDIO
	parameter bit     SAVESTATE = 1'b1,
	parameter integer CON_ATT   = 2,          // console right shift while the Voice is fitted
	parameter integer VOC_GAIN  = 28          // Voice gain, in eighths (1-31)
) (
	input  logic        clk,
	input  o2_model_e   model,
	input  logic [3:0]  vdc_level_i,  // selected board snd_level_o
	input  logic        voice_i,      // Voice fitted
	input  logic [6:0]  dac_i,        // voice_board dac_level_o
	input  logic        dac_ce_i,     // voice_board dac_level_ce_o
	input  logic        sep_i,        // 1: console L, Voice R; 0: both mixed on L and R
	input  logic [1:0]  vol_i,        // Voice balance: 0 Normal, 1 console -6 dB, 2 console -14 dB, 3 Voice -6 dB
	input  logic        ss_stop,      // savestate engine stop: divider and filters hold
	output logic [15:0] audio_l,      // signed
	output logic [15:0] audio_r,
	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);

	// acc holds the pole's output times 2^k and moves 1/2^k of the way to x.
	function automatic logic signed [33:0] rc_step(input logic signed [33:0] acc,
	                                               input logic signed [33:0] x,
	                                               input int k);
		return acc + (((x <<< k) - acc) >>> k);
	endfunction

	// ------------------------------------------------------------------
	// State: tick divider, Voice DAC hold, filter accumulators, outputs
	// ------------------------------------------------------------------

	// Each accumulator holds its pole's output times 2^k, signed.
	typedef struct packed {
		logic [5:0]  div;
		logic        tick;
		logic [7:0]  voc_hold;       // DAC code - 64, signed
		logic [33:0] con_lp_acc;
		logic [33:0] con_dc_acc;
		logic [33:0] voc_dc_acc;
		logic [33:0] voc_lp1_acc;
		logic [33:0] voc_lp2_acc;
		logic [15:0] audio_l;
		logic [15:0] audio_r;
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	/* verilator lint_off PROCASSINIT */
	state_t st = '0;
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
	// Filters
	// ------------------------------------------------------------------

	logic       ntsc;
	logic [5:0] div_last;

	assign ntsc     = (model == O2_ODYSSEY2) || (model == O2_ODYSSEY3);
	assign div_last = ntsc ? 6'd37 : 6'd31;

	logic signed [33:0] con_x, con_lp, con_out;
	logic signed [33:0] voc_x, voc_hp, voc_lp1, voc_out;
	logic signed [19:0] voc_g8, con_lvl, voc_lvl, mix;

	assign con_x   = $signed({20'd0, vdc_level_i, 10'd0});
	assign con_lp  = $signed(st.con_lp_acc) >>> 3;
	assign con_out = con_lp - ($signed(st.con_dc_acc) >>> 16);

	assign voc_x   = voice_i ? (34'($signed(st.voc_hold)) <<< 7) : 34'sd0;
	assign voc_hp  = voc_x - ($signed(st.voc_dc_acc) >>> 14);
	assign voc_lp1 = $signed(st.voc_lp1_acc) >>> 4;
	assign voc_out = $signed(st.voc_lp2_acc) >>> 5;

	// Levels with the Voice fitted. voc_g8 is the Voice times VOC_GAIN, one
	// shifted copy per set bit.
	localparam logic [4:0] G = 5'(VOC_GAIN);

	assign voc_g8  = 20'((G[4] ? voc_out <<< 4 : 34'sd0) + (G[3] ? voc_out <<< 3 : 34'sd0)
	                   + (G[2] ? voc_out <<< 2 : 34'sd0) + (G[1] ? voc_out <<< 1 : 34'sd0)
	                   + (G[0] ? voc_out : 34'sd0));

	always_comb begin
		con_lvl = 20'(con_out >>> CON_ATT);
		voc_lvl = voc_g8 >>> 3;
		case (vol_i)
			2'd1:    con_lvl = 20'(con_out >>> (CON_ATT + 1));
			2'd2:    con_lvl = 20'((con_out >>> (CON_ATT + 3)) + (con_out >>> (CON_ATT + 4)));
			2'd3:    voc_lvl = voc_g8 >>> 4;
			default: ;
		endcase
	end

	assign mix = con_lvl + voc_lvl;

	function automatic logic [15:0] sat16(input logic signed [19:0] x);
		if (x > 20'sd32767)
			return 16'h7FFF;
		else if (x < -20'sd32768)
			return 16'h8000;
		else
			return x[15:0];
	endfunction

	always_ff @(posedge clk) begin
		if (st_load) begin
			st <= st_saved;
		end else begin
			if (dac_ce_i)
				st.voc_hold <= $signed({1'b0, dac_i}) - 8'sd64;

			if (!ss_stop) begin
				st.tick <= (st.div == div_last);
				st.div  <= (st.div == div_last) ? 6'd0 : st.div + 6'd1;
			end

			if (st.tick && !ss_stop) begin
				st.con_lp_acc  <= rc_step($signed(st.con_lp_acc), con_x, 3);
				st.con_dc_acc  <= rc_step($signed(st.con_dc_acc), con_lp, 16);
				st.voc_dc_acc  <= rc_step($signed(st.voc_dc_acc), voc_x, 14);
				st.voc_lp1_acc <= rc_step($signed(st.voc_lp1_acc), voc_hp, 4);
				st.voc_lp2_acc <= rc_step($signed(st.voc_lp2_acc), voc_lp1, 5);

				if (!voice_i) begin
					st.audio_l <= con_out[15:0];
					st.audio_r <= con_out[15:0];
				end else if (sep_i) begin
					st.audio_l <= con_lvl[15:0];
					st.audio_r <= sat16(voc_lvl);
				end else begin
					st.audio_l <= sat16(mix);
					st.audio_r <= sat16(mix);
				end
			end
		end
	end

	assign audio_l = st.audio_l;
	assign audio_r = st.audio_r;

endmodule
