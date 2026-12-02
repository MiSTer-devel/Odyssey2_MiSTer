// Copyright (c) 2026 Jamie Blanks

// 8244/8245 saved state, counted by the savestate layout hash. A save is
// taken in the chip's own VBL with the bus idle.

package i8244_pkg;
	// Core: control, colour, sound and position registers, the beam, the
	// sound sequencer and the status latches.
	typedef struct packed {
		logic [7:0]  ctrl, coll_en, color, snd_ctl;
		logic [23:0] sr;
		logic [7:0]  xlat, ylat;
		logic        snd_need, vint_l, frozen, int_ff;
		logic [8:0]  hpos, vcnt;
		logic        vs_on;
		logic [3:0]  snd_pre;
		logic [4:0]  snd_cnt;
		logic        snd_bit, sh_written, sh_pending;
		logic [3:0]  chop;
	} i8244_state_t;

	// Objects, grid and the collision and overflow latches.
	typedef struct packed {
		logic [3:0][7:0]  spr_y, spr_x;
		logic [3:0][5:0]  spr_a;
		logic [31:0][7:0] spr_shape;
		logic [11:0][6:0] chr_y;
		logic [11:0][7:0] chr_x;
		logic [11:0][8:0] chr_ptr;
		logic [11:0][2:0] chr_col;
		logic [3:0][6:0]  quad_y;
		logic [3:0][7:0]  quad_x;
		logic [15:0][8:0] quad_ptr;
		logic [15:0][2:0] quad_col;
		logic [8:0][7:0]  hgrid;
		logic [8:0]       hgrid8;
		logic [9:0][7:0]  vgrid;
		logic [7:0]       coll_det;
		logic [1:0]       stat_ovl;
	} i8244_gfx_state_t;

	/* verilator lint_off UNUSEDPARAM */
	localparam int I8244_SS_BITS     = $bits(i8244_state_t);
	localparam int I8244_GFX_SS_BITS = $bits(i8244_gfx_state_t);
	/* verilator lint_on UNUSEDPARAM */
endpackage
