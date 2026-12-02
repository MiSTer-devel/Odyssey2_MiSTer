// Copyright (c) 2026 Jamie Blanks

// Savestate address map.
//
// Every scalar word and memory region has its place here so no two blocks
// collide. Bump SS_FORMAT whenever a word's packing or a window moves; with
// the state size it is what stops an old state file loading into a new build.
//
// Included inside a module body, so every name is a module-scoped localparam.
// There is no include guard on purpose: one would hand the names to the first
// module of a compilation unit and leave the rest without them.
//
// Scalar words, 64 bits each. The bus has 1024 addresses; a save walks the
// first SS_INTERNAL_WORDS.
//
//    0- 15  system            identity word, then spare
//   16- 31  clock enables     crystal dividers and phase accumulators
//   32- 63  8048  IC651       A, PC, PSW, F1, MB, timer, prescaler, flags,
//                             interrupt state, P1, P2, BUS, cycle state
//   64- 95  8244/8245 IC652   register file image, byte k of word n = reg 8n+k
//   96-127  8244/8245 IC652   beam counters, position latches, sound shift
//                             register and clock, collisions, line state
//  128-131  8243  IC672       G7400 port expander
//  132-191  console board     latches, flip-flops and counters, by designator
//  192-223  EF9340 VIN IC661  R, M, Y0, cursor, timing and display automaton
//  224-255  EF9341 GEN IC662  TA, TB, busy, C/T, slice counter
//  256-287  cartridge         mapper latches and cart-side parts
//  288-335  SP0256            sequencer, coefficients, filter, address buffer
//  336-343  SPR016 sockets    PC, ASR, RET, DSR; an SPR128 uses socket 0
//  344-351  Voice board       command latch, flip-flops, reset
//  352-367  C7010 NSC800      registers, interrupt state, cycle state
//  368-383  C7010 board       two MM82PC12 latches, control
//  384-399  C7420 Z80         registers, interrupt state, cycle state
//  400-415  C7420 board       two latches, control, RAM size
//  416-431  C7420 tape        motor, position, bit phase, levels
//  432-439  o2_audio          tick divider, filters, outputs
//  440-447  o2_video          sync separator
//  448-511  spare
//
// All console models share the console windows; only the selected board is
// on the bus.

/* verilator lint_off UNUSEDPARAM */

localparam int SS_FORMAT         = 3;
localparam int SS_INTERNAL_WORDS = 512;

localparam int SSW_SYS          = 0;    localparam int SSW_SYS_N         = 16;
localparam int SSW_SYS_ID       = SSW_SYS + 0;   // magic, layout hash
localparam int SSW_SYS_CFG      = SSW_SYS + 1;   // configuration, cart CRC
localparam int SSW_CE           = 16;   localparam int SSW_CE_N          = 16;
localparam int SSW_CPU          = 32;   localparam int SSW_CPU_N         = 32;
localparam int SSW_VDC_REGS     = 64;   localparam int SSW_VDC_REGS_N    = 32;
localparam int SSW_VDC_CORE     = 96;   localparam int SSW_VDC_CORE_N    = 32;
localparam int SSW_IO8243       = 128;  localparam int SSW_IO8243_N      = 4;
localparam int SSW_BOARD        = 132;  localparam int SSW_BOARD_N       = 60;
localparam int SSW_VIN          = 192;  localparam int SSW_VIN_N         = 32;
localparam int SSW_GEN          = 224;  localparam int SSW_GEN_N         = 32;
localparam int SSW_CART         = 256;  localparam int SSW_CART_N        = 32;
localparam int SSW_SP0256       = 288;  localparam int SSW_SP0256_N      = 48;
localparam int SSW_SPR          = 336;  localparam int SSW_SPR_N         = 8;
localparam int SSW_VOICE        = 344;  localparam int SSW_VOICE_N       = 8;
localparam int SSW_C7010_CPU    = 352;  localparam int SSW_C7010_CPU_N   = 16;
localparam int SSW_C7010_BOARD  = 368;  localparam int SSW_C7010_BOARD_N = 16;
localparam int SSW_C7420_CPU    = 384;  localparam int SSW_C7420_CPU_N   = 16;
localparam int SSW_C7420_BOARD  = 400;  localparam int SSW_C7420_BOARD_N = 16;
localparam int SSW_C7420_TAPE   = 416;  localparam int SSW_C7420_TAPE_N  = 16;
localparam int SSW_AUDIO        = 432;  localparam int SSW_AUDIO_N       = 8;
localparam int SSW_VIDEO        = 440;  localparam int SSW_VIDEO_N       = 8;
localparam int SSW_SPARE        = 448;

// Memory regions, walked a byte at a time in type order after the scalar
// words. Each one is reached through its block RAM's second port.
localparam int   SS_MEM_COUNT          = 5;

localparam [2:0] SS_MEM_CPU_RAM        = 3'd0;   // 8048 internal RAM
localparam int   SS_MEM_CPU_RAM_SIZE   = 128;    // 8049 size; an 8048 fills 64
localparam [2:0] SS_MEM_EXT_RAM        = 3'd1;   // MCM6810 IC653
localparam int   SS_MEM_EXT_RAM_SIZE   = 128;
localparam [2:0] SS_MEM_PLUS_RAM       = 3'd2;   // 2128 IC666, IC667, IC671
localparam int   SS_MEM_PLUS_RAM_SIZE  = 6144;   // 2 KB each, in that order
localparam [2:0] SS_MEM_CHESS_RAM      = 3'd3;   // C7010
localparam int   SS_MEM_CHESS_RAM_SIZE = 2048;
localparam [2:0] SS_MEM_HOME_RAM       = 3'd4;   // C7420, four TMS4416 sockets
localparam int   SS_MEM_HOME_RAM_SIZE  = 32768;  // first 16 KB fitted as stock

localparam int SS_MEM_BYTES = SS_MEM_CPU_RAM_SIZE + SS_MEM_EXT_RAM_SIZE
                            + SS_MEM_PLUS_RAM_SIZE + SS_MEM_CHESS_RAM_SIZE
                            + SS_MEM_HOME_RAM_SIZE;

// Size word for the slot header: payload in 32-bit words.
localparam int SS_STATE_WORDS32 = (SS_INTERNAL_WORDS * 8 + SS_MEM_BYTES) >> 2;

// DDR3 slots, matching "SS3E000000:100000" in the config string.
localparam [31:0] SS_DDR_BASE   = 32'h3E00_0000;
localparam [31:0] SS_SLOT_BYTES = 32'h0010_0000;

/* verilator lint_on UNUSEDPARAM */
