// Copyright (c) 2026 Jamie Blanks

// SP0256 types, and the saved state the savestate layout hash counts.

package sp0256_pkg;

	// Each part uses only its own SS_BITS.
	/* verilator lint_off UNUSEDPARAM */

	// Input buffer and ROM CLOCK phase; a save lands between ALD strobes.
	typedef struct packed {
		logic       rom_clock;
		logic [7:0] ib;
		logic       ibf;
	} sp0256_state_t;

	localparam int SP0256_SS_BITS = $bits(sp0256_state_t);

	// Controller sequence.
	typedef enum logic [3:0] {
		S_HALT, S_ARM, S_STACK, S_ASR, S_PCLD, S_RET, S_OP, S_EXEC,
		S_ADDR, S_SCAN, S_FIELD, S_FINISH, S_START, S_WAIT0, S_WAIT
	} ctrl_state_e;

	// Every controller register.
	typedef struct packed {
		ctrl_state_e state;
		logic        mode_p, mode_m;
		logic [1:0]  rprefix;
		logic [3:0]  page;
		logic        ret_flag, is_jsr;
		logic [7:0]  op8;
		logic [3:0]  bcnt;
		logic [7:0]  addr8;
		logic [4:0]  idx;
		logic [3:0]  flen;
		logic [2:0]  fshf;
		logic [1:0]  fkind;
		logic [7:0]  facc;
		logic [5:0]  rpt_hold;
		logic [15:0] asr;
		logic [4:0]  acnt;
		logic [2:0]  c;
		logic        ser_out, rom_disable;
		logic [7:0]  dbuf;
		logic [3:0]  have, used;
		logic [2:0]  fcnt;
		logic        due, issued;
		logic [15:0] pc, ret, chain;
		logic [2:0]  hold;
	} sp0256_ctrl_state_t;

	localparam int SP0256_CTRL_SS_BITS = $bits(sp0256_ctrl_state_t);

	// Every vocal tract register but the one-clk DAC strobe, which is low
	// whenever the chip is stopped.
	typedef struct packed {
		logic [15:0][7:0]  r;
		logic [5:0][15:0]  z0, z1;
		logic [14:0]       rng;
		logic [7:0]        cnt;
		logic [5:0]        rpt;
		logic              busy, run, out_ready;
		logic [2:0]        stage;
		logic [5:0]        ph;
		logic [15:0]       s;
		logic [25:0]       macc;
		logic [15:0]       out_s;
		logic [8:0]        mag;
		logic              neg;
		logic [6:0]        dac_q;
		logic [7:0]        pwm_left;
	} sp0256_vtm_state_t;

	localparam int SP0256_VTM_SS_BITS = $bits(sp0256_vtm_state_t);

	// SPR016 / SPR128 and the internal ROM.
	typedef struct packed {
		logic [15:0] pc, asr, ret;
		logic [7:0]  dsr;
		logic        ser_out, hit_q;
	} spr_rom_state_t;

	localparam int SPR_ROM_SS_BITS = $bits(spr_rom_state_t);

	/* verilator lint_on UNUSEDPARAM */
endpackage
