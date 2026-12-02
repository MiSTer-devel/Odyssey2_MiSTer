// Copyright (c) 2026 Jamie Blanks

// Saved bits of each board part with a savestate word, for the layout hash.
// Each part keeps its own state_t; the part bench checks every value here
// against $bits(state_t).

package parts_pkg;
	/* verilator lint_off UNUSEDPARAM */
	localparam int TTL_74LS74_SS_BITS  = 2;
	localparam int TTL_74S112_SS_BITS  = 2;
	localparam int TTL_74LS175_SS_BITS = 4;
	localparam int TTL_74LS279_SS_BITS = 4;
	localparam int TTL_74LS373_SS_BITS = 8;
	localparam int TTL_74LS374_SS_BITS = 8;
	localparam int TTL_74LS393_SS_BITS = 8;
	localparam int TTL_8212_SS_BITS    = 9;
	localparam int MK36000_SS_BITS     = 13;
	localparam int LOOP_BREAK_SS_BITS  = 1;
	localparam int TEA1002_SS_BITS     = 4;

	/* verilator lint_on UNUSEDPARAM */

	// rc_reset counts up to HOLD.
	function automatic int rc_reset_ss_bits(input int hold);
		return $clog2(hold + 1);
	endfunction
endpackage
