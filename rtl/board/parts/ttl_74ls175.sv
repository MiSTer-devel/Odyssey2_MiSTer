// Copyright (c) 2026 Jamie Blanks

// 74LS175 quad D flip-flop, rising edge, common clock and clear.
//
// Q takes D in the clk after a clock rise. Clear acts in the next clk and
// wins over the clock. The clock history follows the pin every clk, also
// while a savestate loads, so a restore makes no edge.
//
// SAVESTATE 0 leaves Q out of the savestate (an address latch refilled
// before use); ss_rst then clears it.

module ttl_74ls175 #(
	parameter integer SS_BASE   = 132,
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic        clk,
	input  logic        clr_n_i,    // 1
	output logic [4:1]  q_o,        // 2, 7, 10, 15
	output logic [4:1]  q_n_o,      // 3, 6, 11, 14
	input  logic [4:1]  d_i,        // 4, 5, 12, 13
	input  logic        clk_i,      // 9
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
		else if (!clr_n_i)
			st.q <= 4'b0000;
		else if (clk_i && !clk_q)
			st.q <= d_i;
	end

	assign q_o   = st.q;
	assign q_n_o = ~st.q;
endmodule
