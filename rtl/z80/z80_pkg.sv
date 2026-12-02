// Copyright (c) 2026 Jamie Blanks

// Z80 / NSC800 core: the saved state the savestate layout hash counts.

package z80_pkg;

	// Saved between instructions. Words 0-2 hold the main set, the
	// alternate set and IX IY SP PC; the rest packs above them.
	typedef struct packed {
		logic [15:0] pa;
		logic [7:0]  pd;
		logic [7:0]  ivec;
		logic [3:0]  st, cyc;
		logic        a_drv, c_flt, p_doe, p_mreq, p_iorq, p_rd, p_wr, p_m1,
		             p_rfsh, p_busak, p_ale, p_s0, p_s1, p_iom, p_iom_drv, p_inta;
		logic [15:0] rWZ;
		logic [7:0]  rI, rR, rQ;
		logic        iff1, iff2;
		logic [1:0]  im;
		logic        halt;
		logic [3:0]  icr;
		logic [2:0]  next_kind;
		logic [1:0]  ik;
		logic [15:0] rIX, rIY, rSP, rPC;
		logic [7:0]  xA, xF, xB, xC, xD, xE, xH, xL;
		logic [7:0]  rA, rF, rB, rC, rD, rE, rH, rL;
	} z80_state_t;

	/* verilator lint_off UNUSEDPARAM */
	localparam int Z80_SS_BITS = $bits(z80_state_t);
	/* verilator lint_on UNUSEDPARAM */
endpackage
