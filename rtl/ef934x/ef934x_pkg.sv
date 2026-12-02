// Copyright (c) 2026 Jamie Blanks

// EF9340/EF9341 saved state, counted by the savestate layout hash.

package ef934x_pkg;

	// Each chip uses one of the two sizes.
	/* verilator lint_off UNUSEDPARAM */

	// VIN: display row, registers, access automaton, beam and TL. Taken
	// with no access and no display window in flight.
	typedef struct packed {
		logic       svc;
		logic [4:0] row;
		logic [3:0] slice;
		logic       zoom, zhalf, hpar, row_dh;
		logic [7:0] r_reg, m_reg;
		logic [5:0] cx;
		logic [4:0] cy;
		logic [5:0] y0;
		logic       tl_force, req, req_ct, req_arm;
		logic [2:0] op;
		logic       ext_acc, syt_s, syt_hit;
		logic       tl_o, dwin, disp_line;
		logic [6:0] fc;
		logic [8:0] ln;
		logic [5:0] win;
		logic [2:0] hc;
	} ef9340_state_t;

	localparam int EF9340_SS_BITS = $bits(ef9340_state_t);

	// GEN: mailbox, busy and the last character code.
	typedef struct packed {
		logic [7:0] ta, tb;
		logic [8:0] cc;
		logic       busy;
	} ef9341_state_t;

	localparam int EF9341_SS_BITS = $bits(ef9341_state_t);
	/* verilator lint_on UNUSEDPARAM */
endpackage
