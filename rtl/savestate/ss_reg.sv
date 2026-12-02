// Copyright (c) 2026 Jamie Blanks

// One 64-bit word of savestate state on the savestate bus.
//
// The owner packs its live registers into `live`; a save reads them through
// `ss_dout`, which is zero unless this word is addressed. Parents pick a
// child's `ss_dout` by address window. A bus write stores the value in
// `saved`, and the owner copies `saved` into its registers while `load` is
// high.
//
// A restore holds `ss_rst` high from before the first word to after the last.
// Its first clk sets `saved` to DEFAULT, the power-on value; a write in that
// clk is lost. From the next clk `load` stays high, so the owner follows
// `saved` every clk, and bus writes fill it. `load` falls one clk after
// `ss_rst`, so the owner holds the last value written. A cold start is the
// same with `ss_rst` high for four clk.
//
//   ss_rst   __/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\______
//   ss_wren  _______/‾\_____/‾\__________
//   saved    ===X DEF ==X=A=====X=B======   first clk: DEFAULT, then writes
//   load     _____/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\____   owner registers follow `saved`
//
// A write outside `ss_rst` only stores the value; nothing loads it.
// SAVESTATE 0 keeps no shadow: `saved` is DEFAULT, so `ss_rst` still resets.

module ss_reg #(
	parameter integer ADDR      = 0,        // word number from ss_map.svh
	parameter [63:0]  DEFAULT   = 64'd0,
	parameter integer BITS      = 64,       // bits of `live` in use, for the state map
	parameter bit     SAVESTATE = 1'b1
) (
	input  wire        clk,
	input  wire [63:0] ss_din,
	input  wire [9:0]  ss_addr,
	input  wire        ss_wren,
	input  wire        ss_rst,
	output wire [63:0] ss_dout,

	input  wire [63:0] live,
	output reg  [63:0] saved,
	output reg         load
);
	wire sel = (ss_addr == ADDR[9:0]);

	reg  rst_q;

	initial begin
		saved = DEFAULT;
		load  = 1'b0;
		rst_q = 1'b0;
	end

	always @(posedge clk) begin
		rst_q <= ss_rst;
		load  <= ss_rst;
		if (!SAVESTATE || (ss_rst && !rst_q))
			saved <= DEFAULT;
		else if (sel && ss_wren)
			saved <= ss_din;
	end

	assign ss_dout = (SAVESTATE && sel) ? live : 64'd0;

	// synthesis translate_off
	initial begin
		if (ADDR < 0 || ADDR >= 512 || BITS < 1 || BITS > 64) begin
			$display("FAIL ss_reg %m: ADDR %0d is outside the walked words, or BITS %0d", ADDR, BITS);
			$finish;
		end
		if (SAVESTATE && $test$plusargs("ssmap"))
			$display("SSMAP %0d %0d %m", ADDR, BITS);
	end
	// synthesis translate_on
endmodule
