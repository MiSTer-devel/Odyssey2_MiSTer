// Copyright (c) 2026 Jamie Blanks

// Philips TEA1002 PAL colour encoder, as a digital model.
//
// Pin 17 is the crystal divided by 2.5. ce and ce_fall mark the crystal's
// rising and falling edges; each is one tick, so pin 17 rises every 5 ticks,
// on rising and falling crystal edges in turn:
//
//   tick      | | | | | | | | | |
//   pin 17    ‾‾‾‾\_____/‾‾‾‾\_____/     high 2 ticks, low 3
//
// Each rise of (CBF high and CSYNC low) adds one tick to the next low half
// still to end. That happens twice a field: the frame offset. CBF and CSYNC
// are sampled on ticks, so a parked machine holds still whatever they do.
// The savestate keeps the divider; a load clears the pending offset (none
// waits at the park point) and the offset history follows its input.
// SAVESTATE 0 leaves the divider out too; ss_rst then clears it.
// clock_out_ce_o and clock_out_ce_fall_o are high in the clk that ends with
// pin 17 rising or falling, so chips clocked from pin 17 step on that edge.
//
// Pins 6 and 8 carry level codes:
//   0-15  {INV, B, G, R}, forced to 0 while CBLNK is high
//   16    sync tip, while CSYNC is low
//   17    burst, while CBF is high (pin 8 only)
// Pin 12 only steers the subcarrier phase, which the codes leave out.

module tea1002 #(
	parameter integer SS_BASE   = 132,
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic        clk,
	input  logic        ce,
	input  logic        ce_fall,
	input  logic        inv_i,          // 1
	input  logic        r_i,            // 2
	input  logic        g_i,            // 3
	input  logic        b_i,            // 4
	input  logic        csync_n_i,      // 5
	output logic [4:0]  lum_o,          // 6
	output logic [4:0]  comp_video_o,   // 8
	/* verilator lint_off UNUSEDSIGNAL */
	input  logic        pal_switch_i,   // 12
	/* verilator lint_on UNUSEDSIGNAL */
	input  logic        cbf_i,          // 15
	output logic        clock_out_o,    // 17
	output logic        clock_out_ce_o,
	output logic        clock_out_ce_fall_o,
	input  logic        cblnk_i,        // 18
	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	logic [3:0] colour;

	assign colour       = cblnk_i ? 4'd0 : {inv_i, b_i, g_i, r_i};
	assign lum_o        = !csync_n_i ? 5'd16 : {1'b0, colour};
	assign comp_video_o = !csync_n_i ? 5'd16 : cbf_i ? 5'd17 : {1'b0, colour};

	typedef struct packed {
		logic       level;
		logic [2:0] count;      // ticks since pin 17 last changed
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	state_t st;
	logic       pending;        // frame offset waiting for the low half
	logic       offset_q;

	logic tick, offset, rise, fall;

	assign tick   = ce | ce_fall;
	assign offset = cbf_i & ~csync_n_i;
	assign rise   = tick & ~st.level & (st.count == (pending ? 3'd3 : 3'd2));
	assign fall   = tick & st.level & (st.count == 3'd1);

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
		if (st_load) begin
			st       <= st_saved;
			pending  <= 1'b0;
			offset_q <= offset;
		end else begin
			if (rise || fall)
				st.count <= 3'd0;
			else if (tick)
				st.count <= st.count + 3'd1;

			if (rise)
				st.level <= 1'b1;
			else if (fall)
				st.level <= 1'b0;

			if (tick && offset && !offset_q)
				pending <= 1'b1;
			else if (rise)
				pending <= 1'b0;

			if (tick)
				offset_q <= offset;
		end
	end

	assign clock_out_o         = st.level;
	assign clock_out_ce_o      = rise;
	assign clock_out_ce_fall_o = fall;
endmodule
