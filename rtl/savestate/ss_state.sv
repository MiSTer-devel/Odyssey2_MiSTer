// Copyright (c) 2026 Jamie Blanks

// A module's whole saved state (`state_t`, BITS wide) in consecutive words
// of the savestate bus, from ADDR up, low bits first:
//
//   word ADDR+k = live[64k+63 : 64k], zero above BITS
//
// Same timing as ss_reg: the first clk of `ss_rst` sets `saved` to
// DEFAULT, then bus writes fill it and `load` stays high until one clk
// after `ss_rst` falls. `ss_dout` is picked by address among this module's
// words and is zero outside them. SAVESTATE 0 keeps no shadow: `saved` is
// DEFAULT, so `ss_rst` still resets.

module ss_state #(
	parameter integer          ADDR      = 0,
	parameter integer          BITS      = 64,
	parameter logic [BITS-1:0] DEFAULT   = '0,
	parameter bit              SAVESTATE = 1'b1
) (
	input  wire             clk,
	input  wire  [63:0]     ss_din,
	input  wire  [9:0]      ss_addr,
	input  wire             ss_wren,
	input  wire             ss_rst,
	output logic [63:0]     ss_dout,

	input  wire  [BITS-1:0] live,
	output logic [BITS-1:0] saved,
	output logic            load
);
	localparam integer WORDS = (BITS + 63) / 64;

	logic [WORDS*64-1:0] live_w, def_w;
	/* verilator lint_off PROCASSINIT */
	/* verilator lint_off UNUSEDSIGNAL */
	logic [WORDS*64-1:0] saved_w = '0;   // bits above BITS are never read
	/* verilator lint_on UNUSEDSIGNAL */
	logic                rst_q   = 1'b0;
	logic                load_q  = 1'b0;
	/* verilator lint_on PROCASSINIT */

	always_comb begin
		live_w            = '0;
		live_w[BITS-1:0]  = live;
		def_w             = '0;
		def_w[BITS-1:0]   = DEFAULT;
	end

	always_ff @(posedge clk) begin
		rst_q  <= ss_rst;
		load_q <= ss_rst;
		if (!SAVESTATE || (ss_rst && !rst_q)) begin
			saved_w <= def_w;
		end else if (ss_wren) begin
			for (int w = 0; w < WORDS; w++)
				if (ss_addr == 10'(ADDR + w))
					saved_w[64*w +: 64] <= ss_din;
		end
	end

	always_comb begin
		ss_dout = 64'd0;
		if (SAVESTATE)
			for (int w = 0; w < WORDS; w++)
				if (ss_addr == 10'(ADDR + w))
					ss_dout = live_w[64*w +: 64];
	end

	assign saved = saved_w[BITS-1:0];
	assign load  = load_q;

	// synthesis translate_off
	initial begin
		if (ADDR < 0 || ADDR + WORDS > 512 || BITS < 1) begin
			$display("FAIL ss_state %m: words %0d-%0d are outside the walked words", ADDR, ADDR + WORDS - 1);
			$finish;
		end
		if (SAVESTATE && $test$plusargs("ssmap"))
			for (int w = 0; w < WORDS; w++)
				$display("SSMAP %0d %0d %m", ADDR + w, (BITS - 64 * w > 64) ? 64 : BITS - 64 * w);
	end
	// synthesis translate_on
endmodule
