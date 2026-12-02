// Copyright (c) 2026 Jamie Blanks

// Reset RC network on the CPU's RESET pin.
//
// The reset key empties the capacitor and the pin's pull-up charges it
// again. Modelled as a count of ce edges: the key clears it, and RESET reads
// high once it reaches HOLD. Cold start holds reset, since a state reset
// gives the empty count. SAVESTATE 0 leaves the count out of the savestate;
// ss_rst then empties it.

module rc_reset #(
	parameter integer HOLD      = 1,
	parameter integer SS_BASE   = 132,
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic        clk,
	input  logic        ce,
	input  logic        discharge_i,
	output logic        q_o,
	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	localparam integer W = $clog2(HOLD + 1);

	typedef struct packed {
		logic [W-1:0] count;
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	state_t st;

	assign q_o = (st.count == W'(HOLD));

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
		else if (ce) begin
			if (discharge_i)
				st.count <= '0;
			else if (!q_o)
				st.count <= st.count + 1'b1;
		end
	end

	// synthesis translate_off
	initial begin
		if (HOLD < 1 || W > 64)
			$fatal(1, "rc_reset: HOLD %0d must be at least 1 and fit 64 bits", HOLD);
	end
	// synthesis translate_on
endmodule
