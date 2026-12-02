// Copyright (c) 2026 Jamie Blanks

// MCS-48 types, and the saved state the savestate layout hash counts.

package mcs48_pkg;

	// What the instruction register holds. INTX and INTT are the two-cycle
	// calls to 3 and 7 that replace a fetched opcode; IDLE is reset and the
	// cycle that leaves it.
	typedef enum logic [1:0] {
		K_OP   = 2'd0,
		K_INTX = 2'd1,
		K_INTT = 2'd2,
		K_IDLE = 2'd3
	} kind_e;

	// Saved at the park point, between instructions.
	typedef struct packed {
		logic [11:0] pc;
		logic [7:0]  acc;
		logic        cy, ac, f0, bs;
		logic [2:0]  sp;
		logic        f1, mb;
		logic [7:0]  ir;
		kind_e       ir_kind;
		logic        inrst, t0_en, xie, in_irq;
		logic [7:0]  timer;
		logic [4:0]  presc;
		logic        run, cmode, tflag, tirq_pend, tie;
		logic [7:0]  p1_lat, p2_lat, bus_lat;
		logic        bus_drv;
	} mcs48_state_t;

	/* verilator lint_off UNUSEDPARAM */
	localparam int MCS48_SS_BITS = $bits(mcs48_state_t);
	/* verilator lint_on UNUSEDPARAM */
endpackage
