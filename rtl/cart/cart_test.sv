// Copyright (c) 2026 Jamie Blanks

// G7000 service test cartridge: a 2K ROM wired as the standard board, plus
// one seven-segment digit. No drawing is known. The test program shows a
// digit with P10 = 0, P13 = P14 = 1, P16 = 0 and OUTL BUS, whose WR# strobe
// reaches pin A. So the digit latch takes DB at the end of a pin A strobe
// made while P10 = 0, and a segment lights where its bit was 0. The decimal
// point lights while P11 = 0.
//
// The digit only shows on the cartridge, so it leaves as a debug tap:
// dbg_digit_o bits 0-6 = segments a-g, bit 7 = point, 1 = lit.

module cart_test
	import o2_pkg::*, cart_pkg::*;
#(
	parameter integer SS_BASE   = 259,
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic           clk,
	input  o2_cart_down_t  down_i,
	output cart_rom_pins_t rom_o,
	input  logic [63:0]    ss_din,
	input  logic [9:0]     ss_addr,
	input  logic           ss_wren,
	input  logic           ss_rst,
	output logic [63:0]    ss_dout,
	output logic [7:0]     dbg_digit_o
);
	typedef struct packed {
		logic [6:0] seg;     // 1 = lit
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	state_t st;
	logic   wr_q;

	state_t st_saved;
	logic   st_load;

	cart_std u_board (
		.down_i (down_i),
		.rom_o  (rom_o)
	);

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (SS_BITS),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk     (clk),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout),
		.live    (st),
		.saved   (st_saved),
		.load    (st_load)
	);

	// The pin A history follows the pin every clk, also while a savestate
	// loads, so a restore makes no edge.
	always_ff @(posedge clk) begin
		wr_q <= down_i.wr_n;
		if (st_load)
			st <= st_saved;
		else if (down_i.wr_n && !wr_q && !down_i.p10)
			st.seg <= ~down_i.db[6:0];
	end

	assign dbg_digit_o = {~down_i.p11, st.seg};
endmodule
