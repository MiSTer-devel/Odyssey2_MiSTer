// Copyright (c) 2026 Jamie Blanks

// Savestate layout hash, folded at elaboration: the walked word count,
// every window and region, every module's saved bit count, and the hash of
// the generated word map (ss_words.svh). Any change to them changes
// SS_LAYOUT, so a slot saved by another layout is refused.
//
// A module with saved state exports SS_BITS from its package and gets a
// line in ss_layout_hash. A field moved inside a module keeps SS_BITS; the
// word map does not see it either, so bump SS_LAYOUT_REV when that happens.
//
// Included inside o2_system's body, after ss_map.svh.

`include "ss_words.svh"

/* verilator lint_off UNUSEDPARAM */

localparam logic [31:0] SS_MAGIC      = 32'h4F32_5353;   // "O2SS"
localparam int          SS_LAYOUT_REV = 1;

// FNV-1a over the four bytes of v.
function automatic logic [31:0] ss_fnv(input logic [31:0] h, input int v);
	logic [31:0] x;
	x = h;
	for (int i = 0; i < 4; i++)
		x = (x ^ {24'd0, 8'(v >> (8 * i))}) * 32'd16777619;
	return x;
endfunction

function automatic logic [31:0] ss_layout_hash();
	logic [31:0] h;
	h = 32'h811C_9DC5;
	h = ss_fnv(h, SS_LAYOUT_REV);
	h = ss_fnv(h, SS_INTERNAL_WORDS);
	h = ss_fnv(h, RESET_HOLD);                 // rc_reset's saved count width follows it

	// Windows, base then size.
	h = ss_fnv(h, SSW_SYS);          h = ss_fnv(h, SSW_SYS_N);
	h = ss_fnv(h, SSW_CE);           h = ss_fnv(h, SSW_CE_N);
	h = ss_fnv(h, SSW_CPU);          h = ss_fnv(h, SSW_CPU_N);
	h = ss_fnv(h, SSW_VDC_REGS);     h = ss_fnv(h, SSW_VDC_REGS_N);
	h = ss_fnv(h, SSW_VDC_CORE);     h = ss_fnv(h, SSW_VDC_CORE_N);
	h = ss_fnv(h, SSW_IO8243);       h = ss_fnv(h, SSW_IO8243_N);
	h = ss_fnv(h, SSW_BOARD);        h = ss_fnv(h, SSW_BOARD_N);
	h = ss_fnv(h, SSW_VIN);          h = ss_fnv(h, SSW_VIN_N);
	h = ss_fnv(h, SSW_GEN);          h = ss_fnv(h, SSW_GEN_N);
	h = ss_fnv(h, SSW_CART);         h = ss_fnv(h, SSW_CART_N);
	h = ss_fnv(h, SSW_SP0256);       h = ss_fnv(h, SSW_SP0256_N);
	h = ss_fnv(h, SSW_SPR);          h = ss_fnv(h, SSW_SPR_N);
	h = ss_fnv(h, SSW_VOICE);        h = ss_fnv(h, SSW_VOICE_N);
	h = ss_fnv(h, SSW_C7010_CPU);    h = ss_fnv(h, SSW_C7010_CPU_N);
	h = ss_fnv(h, SSW_C7010_BOARD);  h = ss_fnv(h, SSW_C7010_BOARD_N);
	h = ss_fnv(h, SSW_C7420_CPU);    h = ss_fnv(h, SSW_C7420_CPU_N);
	h = ss_fnv(h, SSW_C7420_BOARD);  h = ss_fnv(h, SSW_C7420_BOARD_N);
	h = ss_fnv(h, SSW_C7420_TAPE);   h = ss_fnv(h, SSW_C7420_TAPE_N);
	h = ss_fnv(h, SSW_AUDIO);        h = ss_fnv(h, SSW_AUDIO_N);
	h = ss_fnv(h, SSW_VIDEO);        h = ss_fnv(h, SSW_VIDEO_N);

	// Regions.
	h = ss_fnv(h, SS_MEM_CPU_RAM_SIZE);
	h = ss_fnv(h, SS_MEM_EXT_RAM_SIZE);
	h = ss_fnv(h, SS_MEM_PLUS_RAM_SIZE);
	h = ss_fnv(h, SS_MEM_CHESS_RAM_SIZE);
	h = ss_fnv(h, SS_MEM_HOME_RAM_SIZE);

	// Saved bits per module, from each package.
	h = ss_fnv(h, parts_pkg::TTL_74LS74_SS_BITS);
	h = ss_fnv(h, parts_pkg::TTL_74S112_SS_BITS);
	h = ss_fnv(h, parts_pkg::TTL_74LS175_SS_BITS);
	h = ss_fnv(h, parts_pkg::TTL_74LS279_SS_BITS);
	h = ss_fnv(h, parts_pkg::TTL_74LS373_SS_BITS);
	h = ss_fnv(h, parts_pkg::TTL_74LS374_SS_BITS);
	h = ss_fnv(h, parts_pkg::TTL_74LS393_SS_BITS);
	h = ss_fnv(h, parts_pkg::TTL_8212_SS_BITS);
	h = ss_fnv(h, parts_pkg::MK36000_SS_BITS);
	h = ss_fnv(h, parts_pkg::LOOP_BREAK_SS_BITS);
	h = ss_fnv(h, parts_pkg::TEA1002_SS_BITS);
	h = ss_fnv(h, periph_pkg::TAPE_PLAYER_SS_BITS);
	h = ss_fnv(h, mcs48_pkg::MCS48_SS_BITS);
	h = ss_fnv(h, i8243_pkg::I8243_SS_BITS);
	h = ss_fnv(h, i8244_pkg::I8244_SS_BITS);
	h = ss_fnv(h, i8244_pkg::I8244_GFX_SS_BITS);
	h = ss_fnv(h, ef934x_pkg::EF9340_SS_BITS);
	h = ss_fnv(h, ef934x_pkg::EF9341_SS_BITS);
	h = ss_fnv(h, z80_pkg::Z80_SS_BITS);
	h = ss_fnv(h, sp0256_pkg::SP0256_SS_BITS);
	h = ss_fnv(h, sp0256_pkg::SP0256_CTRL_SS_BITS);
	h = ss_fnv(h, sp0256_pkg::SP0256_VTM_SS_BITS);
	h = ss_fnv(h, sp0256_pkg::SPR_ROM_SS_BITS);

	// Every word's address, bits in use and owner, from the state map.
	h = ss_fnv(h, int'(SS_WORDS_HASH));
	return h;
endfunction

localparam logic [31:0] SS_LAYOUT = ss_layout_hash();

/* verilator lint_on UNUSEDPARAM */
