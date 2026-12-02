// Copyright (c) 2026 Jamie Blanks

// Saved state of the peripherals' own logic, for the modules and the
// savestate layout hash. The boards' parts and chips export theirs from
// their own packages.

package periph_pkg;
	/* verilator lint_off UNUSEDPARAM */

	// tape_player: modulator phase, recorder, position and the J2 front end.
	typedef enum logic [1:0] { M_GAP, M_BIT } tape_mod_e;
	typedef enum logic [1:0] { D_QUIET, D_BITS } tape_dec_e;

	typedef struct packed {
		logic [17:0] y;            // C852 high-pass output, signed, six fraction bits
		logic [7:0]  x_prev;       // last sample into it, signed
		logic [9:0]  hold;         // ACT_DET hold left
		logic [10:0] rise;         // C855 charge time
		logic [7:0]  wbyte;        // recorder
		logic        wpend;
		logic [7:0]  dshift;
		logic [3:0]  dk;
		logic [12:0] dcnt;
		logic [9:0]  quiet;
		tape_dec_e   dstate;
		logic        rec_mode;
		logic        have;         // byte stream modulator
		logic [7:0]  cur_byte;
		logic        tone_hi;
		logic [8:0]  tone_cnt;
		logic [11:0] cell_cnt;
		logic [3:0]  idx;
		tape_mod_e   mstate;
		logic [22:0] acc;          // WAV sample phase
		logic [31:0] pos;          // next byte of the image
	} tape_state_t;

	localparam int TAPE_PLAYER_SS_BITS = $bits(tape_state_t);

	/* verilator lint_on UNUSEDPARAM */
endpackage
