// Copyright (c) 2026 Jamie Blanks

// 8212 8-bit I/O port (INS8212, MM82PC12).
//
// Selected = DS1 low and DS2 high. The data latch is transparent while its
// clock is high: the select in output mode (MD high), STB in input mode.
// Like the 74LS373 it takes D every clk while open. CLR low empties it only
// while its clock is low. The outputs drive in output mode, or while
// selected.
//
// The service request flip-flop sets at an STB fall and is cleared by CLR
// low or by a select. INT is low while it is set or while selected. The STB
// history follows the pin every clk, also while a savestate loads, so a
// restore makes no edge.
//
// SAVESTATE 0 leaves the latch and request out of the savestate (an address
// latch refilled before use); ss_rst then clears them.

module ttl_8212 #(
	parameter integer SS_BASE   = 368,
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic        clk,
	input  logic        ds1_n_i,    // 1
	input  logic        md_i,       // 2
	input  logic [8:1]  di_i,       // 3, 5, 7, 9, 16, 18, 20, 22
	output logic [8:1]  do_o,       // 4, 6, 8, 10, 15, 17, 19, 21
	output logic        do_oe,
	input  logic        stb_i,      // 11
	input  logic        ds2_i,      // 13
	input  logic        clr_n_i,    // 14
	output logic        int_n_o,    // 23
	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	typedef struct packed {
		logic       request;
		logic [8:1] q;
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	state_t st;
	logic   stb_q;

	logic selected, latch_open;

	assign selected   = ~ds1_n_i & ds2_i;
	assign latch_open = md_i ? selected : stb_i;

	state_t st_saved;
	logic   st_load;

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

	always_ff @(posedge clk) begin
		stb_q <= stb_i;
		if (st_load) begin
			st <= st_saved;
		end else begin
			if (latch_open)
				st.q <= di_i;
			else if (!clr_n_i)
				st.q <= 8'd0;
			if (!clr_n_i || selected)
				st.request <= 1'b0;
			else if (!stb_i && stb_q)
				st.request <= 1'b1;
		end
	end

	assign do_o    = st.q;
	assign do_oe   = md_i | selected;
	assign int_n_o = ~(st.request | selected);
endmodule
