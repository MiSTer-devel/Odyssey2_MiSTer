// Copyright (c) 2026 Jamie Blanks

// Types shared by the console boards, the cartridge slot, the modules and
// the board-edge adapters.
//
// Cartridge connector, seen from the console. "down" runs from the console
// toward the cartridge, "up" from the cartridge back to the console. A box
// with its own slot (The Voice) passes down through unchanged and merges its
// own drive into what its slot sends up:
//
//   board ── down ──> Voice J1 ═════ J2 ── down ──> cartridge
//   board <── up ──── merge(Voice, cart) <── up ──── cartridge
//
// down.db and down.t0 are the resolved nets, so every device on the bus sees
// the same value, its own drive included.
//
// The spr fields are the speech-ROM serial bus on the Voice's slot: the Voice
// drives spr down on J2 from its SP0256, and a cartridge speech ROM answers on
// spr up. Every other device leaves them idle. The pins are inferred: the six
// the Voice repurposes, C1-C3 on A, E and 10, ROM CLOCK on 11, the address
// bits on B and the ROM's data on 1.

package o2_pkg;

	// Console model. Also bits 18:16 of the savestate identity word.
	typedef enum logic [2:0] {
		O2_ODYSSEY2 = 3'd0,
		O2_G7000    = 3'd1,
		O2_C52      = 3'd2,
		O2_G7400    = 3'd3,
		O2_JOPAC    = 3'd4,
		O2_ODYSSEY3 = 3'd5
	} o2_model_e;

	// Speech-ROM bus, Voice to cartridge.
	typedef struct packed {
		logic [2:0] c;       // C1 C2 C3, C1 first
		logic       clk;     // ROM CLOCK
		logic       clk_ce;  // one clk at each ROM CLOCK fall, as the SP0256 gives it
		logic       ser;     // SP0256 SER OUT: address bits for the ROM
	} o2_spr_down_t;

	// Speech-ROM bus, cartridge to Voice.
	typedef struct packed {
		logic       ser_o;   // ROM SER OUT to the SP0256 SER IN
		logic       ser_oe;
	} o2_spr_up_t;

	// Pins the console drives. Comments give the connector pin.
	typedef struct packed {
		logic [11:0] a;      // A11-A8 = pins 14, 10, 15, R (P23-P20); A7-A0 = N, P, M, L, K, J, H, G (latched)
		logic [7:0]  db;     // DB7-DB0 = pins 9-2
		logic        psen_n; // F
		logic        wr_n;   // A: WR# or P16
		logic        e;      // E: high on every read, and on a write made with P16 low
		logic        p14;    // 11
		logic        p11;    // 12
		logic        p10;    // 13
		logic        t0;     // 1
		o2_spr_down_t spr;   // Voice slot only
	} o2_cart_down_t;

	// Pins a cartridge or module may drive. C and D are power, not modelled.
	typedef struct packed {
		logic [7:0] db_o;
		logic       db_oe;
		logic       t0_o;
		logic       t0_oe;
		logic       b_gnd;   // pin B tied to ground (Philips carts tie it to C)
		o2_spr_up_t spr;     // Voice slot only
	} o2_cart_up_t;

	/* verilator lint_off UNUSEDPARAM */

	// Speech bus with nothing on it: NOP, ROM CLOCK still, SER OUT undriven.
	localparam o2_spr_down_t O2_SPR_DOWN_IDLE = {3'b000, 1'b0, 1'b0, 1'b0};
	localparam o2_spr_up_t   O2_SPR_UP_NONE   = {1'b1, 1'b0};

	// Empty slot: nothing driven, pin B open.
	localparam o2_cart_up_t O2_CART_UP_NONE = {8'hFF, 1'b0, 1'b1, 1'b0, 1'b0, O2_SPR_UP_NONE};

	// Console not running: no strobes, port 1 lines high as after reset.
	localparam o2_cart_down_t O2_CART_DOWN_IDLE = {12'h000, 8'hFF, 1'b1, 1'b1, 1'b0, 1'b1, 1'b1, 1'b1, 1'b0,
	                                               O2_SPR_DOWN_IDLE};

	/* verilator lint_on UNUSEDPARAM */

	// Two devices on the same pins. Outputs are wired and a low wins, so the
	// pair looks like one driver to the parent. An undriven pin reads high.
	function automatic o2_cart_up_t o2_cart_up_merge(input o2_cart_up_t x, input o2_cart_up_t y);
		o2_cart_up_t m;
		m.db_o  = (x.db_o | {8{~x.db_oe}}) & (y.db_o | {8{~y.db_oe}});
		m.db_oe = x.db_oe | y.db_oe;
		m.t0_o  = (x.t0_o | ~x.t0_oe) & (y.t0_o | ~y.t0_oe);
		m.t0_oe = x.t0_oe | y.t0_oe;
		m.b_gnd = x.b_gnd | y.b_gnd;
		m.spr.ser_o  = (x.spr.ser_o | ~x.spr.ser_oe) & (y.spr.ser_o | ~y.spr.ser_oe);
		m.spr.ser_oe = x.spr.ser_oe | y.spr.ser_oe;
		return m;
	endfunction

	// Video nets a console board hands to the colour adapter: the inputs of
	// its colour encoder plus the VDC timing pins.
	typedef struct packed {
		logic r;
		logic g;
		logic b;
		logic l;        // luminance or intensity bit as wired into the encoder
		logic blank;    // composite blanking into the encoder, 1 = blanked
		logic csync_n;  // composite sync into the encoder, 0 = sync
		logic hsync;    // VDC pin 5 (composite sync on an 8244)
		logic hbl;      // VDC pin 7
		logic vbl;      // VDC pin 8 net, whoever drives it
		logic ce_pix;   // one clk at each VDC CLK edge
	} o2_video_t;

endpackage
