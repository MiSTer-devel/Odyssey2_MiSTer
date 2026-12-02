// Copyright (c) 2026 Jamie Blanks

// 74LS279 quad /S-/R latch. Latches 1 and 3 have a second /S input; either
// /S low sets. Set wins when /S and /R are both low. Q follows in the next clk.
//
// SAVESTATE 0 leaves Q out of the savestate, for latches the park point
// leaves at fixed levels; ss_rst then sets Q to DEFAULT.

module ttl_74ls279 #(
	parameter integer     SS_BASE   = 132,
	parameter bit         SAVESTATE = 1'b1,
	parameter logic [4:1] DEFAULT   = 4'b0000
) (
	input  logic        clk,
	input  logic [4:1]  r_n_i,      // 1, 5, 10, 14
	input  logic [4:1]  s_n_i,      // 2, 6, 11, 15
	input  logic [2:1]  s2_n_i,     // 3 (latch 1), 12 (latch 3)
	output logic [4:1]  q_o,        // 4, 7, 9, 13
	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	typedef struct packed {
		logic [4:1] q;
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	state_t     st;
	logic [4:1] set;

	assign set = ~s_n_i | {1'b0, ~s2_n_i[2], 1'b0, ~s2_n_i[1]};

	state_t st_saved;
	logic   st_load;

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (SS_BITS),
		.DEFAULT   (DEFAULT),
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
		if (st_load)
			st <= st_saved;
		else
			st.q <= set | (r_n_i & st.q);
	end

	assign q_o = st.q;
endmodule
