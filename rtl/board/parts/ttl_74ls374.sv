// Copyright (c) 2026 Jamie Blanks

// 74LS374 octal D flip-flop, rising edge, with 3-state outputs. Q takes D in
// the clk after a clock rise. OC only switches the outputs. The clock
// history follows the pin every clk, also while a savestate loads, so a
// restore makes no edge.
//
// SAVESTATE 0 leaves Q out of the savestate (a latch refilled before use);
// ss_rst then clears it.

module ttl_74ls374 #(
	parameter integer SS_BASE   = 132,
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic        clk,
	input  logic        oc_n_i,     // 1
	output logic [8:1]  q_o,        // 2, 5, 6, 9, 12, 15, 16, 19
	output logic        q_oe,
	input  logic [8:1]  d_i,        // 3, 4, 7, 8, 13, 14, 17, 18
	input  logic        clk_i,      // 11
	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	typedef struct packed {
		logic [8:1] q;
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	state_t st;
	logic   clk_q;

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
		clk_q <= clk_i;
		if (st_load)
			st <= st_saved;
		else if (clk_i && !clk_q)
			st.q <= d_i;
	end

	assign q_o  = st.q;
	assign q_oe = ~oc_n_i;
endmodule
