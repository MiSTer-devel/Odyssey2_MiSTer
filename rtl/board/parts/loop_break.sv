// Copyright (c) 2026 Jamie Blanks

// One clk of delay on a feedback net that loops through gates, such as a
// cross-coupled NAND latch, so the loop holds a register.
//
// SAVESTATE 0 makes it a plain delay with no savestate word: it follows D
// every clk, also under ss_rst, for nets that only lag another net.

module loop_break #(
	parameter logic   DEFAULT   = 1'b0,
	parameter integer SS_BASE   = 132,
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic        clk,
	input  logic        d_i,
	output logic        q_o,
	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	typedef struct packed {
		logic q;
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	state_t st;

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
		if (SAVESTATE && st_load)
			st <= st_saved;
		else
			st.q <= d_i;
	end

	assign q_o = st.q;
endmodule
