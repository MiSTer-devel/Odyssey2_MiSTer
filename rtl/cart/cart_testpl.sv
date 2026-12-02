// Copyright (c) 2026 Jamie Blanks

// Videopac+ service test cartridge: the bank-latch board (8K ROM) plus two
// hex digits with built-in latches (TIL311). No drawing is known. A MOVX
// write made while P11 = 0 shows its data byte: high nibble on the first
// digit, low nibble on the second. The digits take the byte at the end of
// the write.
//
// The digits only show on the cartridge, so they leave as a debug tap.

module cart_testpl
	import o2_pkg::*, cart_pkg::*;
#(
	parameter integer SS_BASE   = 257,      // uses SS_BASE and SS_BASE + 1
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
	output logic [7:0]     dbg_digits_o
);
	typedef struct packed {
		logic [7:0] digits;
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	state_t st;
	logic   wr_q;

	logic [63:0] ss_dout_bank, ss_dout_disp;
	state_t st_saved;
	logic   st_load;

	cart_rally #(.SS_BASE(SS_BASE), .SAVESTATE(SAVESTATE)) u_bank (
		.clk     (clk),
		.down_i  (down_i),
		.rom_o   (rom_o),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_bank)
	);

	ss_state #(
		.ADDR      (SS_BASE + 1),
		.BITS      (SS_BITS),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk     (clk),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout_disp),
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
		else if (down_i.wr_n && !wr_q && !down_i.p11)
			st.digits <= down_i.db;
	end

	// Readback: one source per word.
	assign ss_dout      = (ss_addr == 10'(SS_BASE + 1)) ? ss_dout_disp : ss_dout_bank;
	assign dbg_digits_o = st.digits;
endmodule
