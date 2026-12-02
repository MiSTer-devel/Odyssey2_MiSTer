// Copyright (c) 2026 Jamie Blanks

// 74LS393 dual 4-bit binary counter. Each section counts up in the clk after
// its A input falls; CLR high clears it and wins. QA is bit 0. The A
// histories follow the pins every clk, also while a savestate loads, so a
// restore makes no edge.
//
// SAVESTATE 0 leaves the counts out of the savestate (a counter the park
// point holds clear); ss_rst then clears them.

module ttl_74ls393 #(
	parameter integer SS_BASE   = 132,
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic        clk,
	input  logic [2:1]  a_i,        // 1, 13
	input  logic [2:1]  clr_i,      // 2, 12
	output logic [3:0]  q1_o,       // 3 QA, 4, 5, 6 QD
	output logic [3:0]  q2_o,       // 11 QA, 10, 9, 8 QD
	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	typedef struct packed {
		logic [3:0] q2;
		logic [3:0] q1;
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	state_t     st;
	logic [2:1] a_q;
	logic [2:1] fall;

	assign fall = ~a_i & a_q;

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
		a_q <= a_i;
		if (st_load) begin
			st <= st_saved;
		end else begin
			if (clr_i[1])
				st.q1 <= 4'd0;
			else if (fall[1])
				st.q1 <= st.q1 + 4'd1;
			if (clr_i[2])
				st.q2 <= 4'd0;
			else if (fall[2])
				st.q2 <= st.q2 + 4'd1;
		end
	end

	assign q1_o = st.q1;
	assign q2_o = st.q2;
endmodule
