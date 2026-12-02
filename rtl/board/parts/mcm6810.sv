// Copyright (c) 2026 Jamie Blanks

// Motorola MCM6810 128 x 8 static RAM.
//
// Selected = CS0 and CS3 high, CS1, CS2, CS4 and CS5 low. A selected read
// drives D with the cell at A; the cell comes from block RAM, so D follows a
// new address one clk later. Every clk of a selected write stores D at A,
// so the last clk of the write window wins.
//
// The savestate region port reads and writes the array through the block
// RAM's second port. It answers only for its type and byte range. While
// ss_rst is high the pins write nothing, so restored strobes cannot touch
// the array. SAVESTATE 0 removes the region port and that gate.

module mcm6810 #(
	parameter integer SS_MEM_TYPE = 1,
	parameter integer SS_MEM_BASE = 0,
	parameter bit     SAVESTATE   = 1'b1
) (
	input  logic        clk,
	input  logic [7:0]  d_i,        // 2-9 D0-D7
	output logic [7:0]  d_o,
	output logic        d_oe,
	input  logic        cs0_i,      // 10
	input  logic        cs1_n_i,    // 11
	input  logic        cs2_n_i,    // 12
	input  logic        cs3_i,      // 13
	input  logic        cs4_n_i,    // 14
	input  logic        cs5_n_i,    // 15
	input  logic        r_w_i,      // 16, 1 = read
	input  logic [6:0]  a_i,        // 23 A0 ... 17 A6
	input  logic        ss_rst,
	input  logic [2:0]  ss_mem_type,
	input  logic [14:0] ss_mem_addr,
	input  logic [7:0]  ss_mem_din,
	input  logic        ss_mem_wren,
	output logic [7:0]  ss_mem_dout
);
	localparam logic [15:0] SS_BASE16 = 16'(SS_MEM_BASE);
	localparam logic [15:0] SS_SIZE   = 16'd128;

	logic selected;

	assign selected = cs0_i & ~cs1_n_i & ~cs2_n_i & cs3_i & ~cs4_n_i & ~cs5_n_i;
	assign d_oe     = selected & r_w_i;

	logic [6:0] ss_addr_b;
	logic       ss_wren_b, ss_block;
	logic [7:0] ss_q;

	generate
		if (SAVESTATE) begin : g_ss
			logic        ss_hit, ss_hit_q;
			logic [15:0] ss_off;

			// An address below the base wraps to a large offset and misses.
			assign ss_off    = {1'b0, ss_mem_addr} - SS_BASE16;
			assign ss_hit    = (ss_mem_type == 3'(SS_MEM_TYPE)) && (ss_off < SS_SIZE);
			assign ss_addr_b = ss_off[6:0];
			assign ss_wren_b = ss_mem_wren & ss_hit;
			assign ss_block  = ss_rst;

			always_ff @(posedge clk)
				ss_hit_q <= ss_hit;

			assign ss_mem_dout = ss_hit_q ? ss_q : 8'd0;
		end else begin : g_no_ss
			logic unused_ss;
			assign unused_ss   = ^{ss_mem_type, ss_mem_addr, ss_mem_din, ss_mem_wren, ss_rst, ss_q};
			assign ss_addr_b   = 7'd0;
			assign ss_wren_b   = 1'b0;
			assign ss_block    = 1'b0;
			assign ss_mem_dout = 8'd0;
		end
	endgenerate

	o2_bram_dp #(
		.ADDR_WIDTH (7),
		.DATA_WIDTH (8)
	) u_ram (
		.clk_i     (clk),
		.addr_a_i  (a_i),
		.wren_a_i  (selected & ~r_w_i & ~ss_block),
		.wdata_a_i (d_i),
		.q_a_o     (d_o),
		.addr_b_i  (ss_addr_b),
		.wren_b_i  (ss_wren_b),
		.wdata_b_i (ss_mem_din),
		.q_b_o     (ss_q)
	);
endmodule
