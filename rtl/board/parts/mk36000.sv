// Copyright (c) 2026 Jamie Blanks

// Mostek MK36000 8K x 8 mask ROM with an edge-activated chip enable, on the
// 24-pin 2364 pinout. The fall of CE latches A0-A12; O0-O7 then drive the
// byte at that address and hold it, whatever the address does, until CE
// rises. CE is always active low; it is not a mask option.
//
//   CE  ‾‾‾‾\__________________/‾‾‾‾‾‾‾
//   A   ==X====VALID====X===============   taken in the first clk CE reads low
//   O   ------<=========BYTE=========>--   next clk until one clk after the rise
//
// The byte comes from block RAM, so the outputs start one clk after the fall
// with the data already valid. The CE history follows the pin every clk,
// also while a savestate loads, so a restore makes no edge.
//
// SAVESTATE 0 leaves the latched address out of the savestate (CE high at
// the park point, so the next fall refills it); ss_rst then clears it.
//

module mk36000 #(
	parameter         MEM_INIT_FILE = " ",
	parameter         SIM_INIT_FILE = " ",
	parameter integer SS_BASE       = 132,
	parameter bit     SAVESTATE     = 1'b1
) (
	input  logic        clk,
	input  logic [12:0] a_i,        // 8 A0 ... 1 A7, 23 A8, 22 A9, 19 A10, 18 A11, 21 A12
	output logic [7:0]  o_o,        // 9-11 O0-O2, 13-17 O3-O7
	output logic        o_oe,
	input  logic        ce_n_i,     // 20
	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	typedef struct packed {
		logic [12:0] a_lat;
	} state_t;

	localparam int SS_BITS = $bits(state_t);

	state_t      st;
	logic        ce_n_q;
	logic        fall;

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

	assign fall = ce_n_q & ~ce_n_i;

	always_ff @(posedge clk) begin
		ce_n_q <= ce_n_i;
		if (st_load)
			st <= st_saved;
		else if (fall)
			st.a_lat <= a_i;
	end

	assign o_oe = ~ce_n_q;

	/* verilator lint_off UNUSEDSIGNAL */
	logic [7:0] unused_q_b;
	/* verilator lint_on UNUSEDSIGNAL */

	// The array reads the new address in the clk of the fall, the latch after.
	o2_bram_dp #(
		.ADDR_WIDTH    (13),
		.DATA_WIDTH    (8),
		.MEM_INIT_FILE (MEM_INIT_FILE),
		.SIM_INIT_FILE (SIM_INIT_FILE)
	) u_array (
		.clk_i     (clk),
		.addr_a_i  (fall ? a_i : st.a_lat),
		.wren_a_i  (1'b0),
		.wdata_a_i (8'd0),
		.q_a_o     (o_o),
		.addr_b_i  (13'd0),
		.wren_b_i  (1'b0),
		.wdata_b_i (8'd0),
		.q_b_o     (unused_q_b)
	);
endmodule
