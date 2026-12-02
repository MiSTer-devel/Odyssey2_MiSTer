// Copyright (c) 2026 Jamie Blanks

// 74LS373 octal transparent latch with 3-state outputs.
//
// While C is high Q takes D every clk, so Q lags D by one clk; when C falls
// Q keeps the last D seen with C high. The register breaks any loop from
// the outputs back through other logic to D. OC only switches the outputs.
//
// SAVESTATE 0 leaves Q out of the savestate (a latch refilled before use);
// ss_rst then clears it.

module ttl_74ls373 #(
	parameter integer SS_BASE   = 132,
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic        clk,
	input  logic        oc_n_i,     // 1
	output logic [8:1]  q_o,        // 2, 5, 6, 9, 12, 15, 16, 19
	output logic        q_oe,
	input  logic [8:1]  d_i,        // 3, 4, 7, 8, 13, 14, 17, 18
	input  logic        c_i,        // 11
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
		if (st_load)
			st <= st_saved;
		else if (c_i)
			st.q <= d_i;
	end

	assign q_o  = st.q;
	assign q_oe = ~oc_n_i;
endmodule
