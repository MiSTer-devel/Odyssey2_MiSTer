// Copyright (c) 2026 Jamie Blanks

// 74S112 dual J-K flip-flop, falling edge, with preset and clear.
//
// At a clock fall: J=K=0 holds, J=1 K=0 sets, J=0 K=1 clears, J=K=1
// toggles. Preset and clear act in the next clk and win over the clock.
// Both low drive Q and /Q high; once they let go, Q shows the stored bit.
// The clock history and the both-low flag follow the pins every clk, also
// while a savestate loads, so a restore makes no edge.
//
// SAVESTATE 0 leaves Q out of the savestate; ss_rst then clears it.

module ttl_74s112 #(
	parameter integer SS_BASE   = 132,
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic        clk,
	input  logic [2:1]  clk_i,      // 1, 13
	input  logic [2:1]  k_i,        // 2, 12
	input  logic [2:1]  j_i,        // 3, 11
	input  logic [2:1]  pre_n_i,    // 4, 10
	output logic [2:1]  q_o,        // 5, 9
	output logic [2:1]  q_n_o,      // 6, 7
	input  logic [2:1]  clr_n_i,    // 15, 14
	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	typedef struct packed {
		logic [2:1] q;
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	state_t     st;
	logic [2:1] both_low;
	logic [2:1] clk_q;

	logic [2:1] set, clear, fall, jk;

	assign set   = ~pre_n_i & clr_n_i;
	assign clear = pre_n_i & ~clr_n_i;
	assign fall  = pre_n_i & clr_n_i & ~clk_i & clk_q;
	assign jk    = (j_i & ~st.q) | (~k_i & st.q);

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
		both_low <= ~pre_n_i & ~clr_n_i;
		clk_q    <= clk_i;
		if (st_load)
			st <= st_saved;
		else
			st.q <= set | (~clear & ((fall & jk) | (~fall & st.q)));
	end

	assign q_o   = st.q | both_low;
	assign q_n_o = ~st.q | both_low;
endmodule
