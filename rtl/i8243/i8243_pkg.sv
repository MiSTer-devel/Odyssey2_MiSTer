// Copyright (c) 2026 Jamie Blanks

// 8243 saved state, counted by the savestate layout hash.

package i8243_pkg;
	// Saved between transfers, with PROG high.
	typedef struct packed {
		logic [3:0][3:0] port_lat;      // index 0 = port 4
		logic [3:0]      port_drive;
	} i8243_state_t;

	/* verilator lint_off UNUSEDPARAM */
	localparam int I8243_SS_BITS = $bits(i8243_state_t);
	/* verilator lint_on UNUSEDPARAM */
endpackage
