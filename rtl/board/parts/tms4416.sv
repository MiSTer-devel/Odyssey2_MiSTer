// Copyright (c) 2026 Jamie Blanks

// TI TMS4416 16K x 4 dynamic RAM, pin level.
//
//   RAS  ‾‾‾\_____________________/‾‾‾     fall latches the row (A0-A7)
//   CAS  ‾‾‾‾‾‾‾\_____________/‾‾‾‾‾‾‾     fall latches the column (A1-A6)
//   W    ‾‾‾‾‾‾‾‾‾‾‾‾‾\_____/‾‾‾‾‾‾‾‾‾     fall after CAS: late write, data taken here
//
// The cell is {row, column}. Data in is stored once per CAS cycle, at the
// later of the CAS fall and the W fall, so early, late and read-modify-write
// cycles all work. A cycle that starts as a read drives DQ while CAS and G
// are low, past the RAS rise, starting one clk after the CAS fall when the
// block RAM has the cell. An early write leaves DQ floating. RAS with CAS
// high only latches a row, as refresh does; cells keep their data anyway.
//
// Edges are found by comparing each pin with its level at the previous clk.
// The savestate region port reads and writes the array through the block
// RAM's second port, one nibble of each region byte per chip. While ss_rst
// is high the pins write nothing, so restored strobes cannot touch the
// array, and the cycle state clears (RAS and CAS are high at a park).
// SAVESTATE 0 removes the region port and the write gate.

module tms4416 #(
	parameter integer SS_MEM_TYPE = 4,
	parameter integer SS_MEM_BASE = 0,
	parameter integer SS_MEM_LANE = 0,
	parameter bit     SAVESTATE   = 1'b1
) (
	input  logic        clk,
	input  logic        g_n_i,      // 1
	input  logic [4:1]  dq_i,       // 2 DQ1, 3 DQ2, 15 DQ3, 17 DQ4
	output logic [4:1]  dq_o,
	output logic        dq_oe,
	input  logic        w_n_i,      // 4
	input  logic        ras_n_i,    // 5
	input  logic [7:0]  a_i,        // 14 A0, 13 A1, 12 A2, 11 A3, 8 A4, 7 A5, 6 A6, 10 A7
	input  logic        cas_n_i,    // 16
	input  logic        ss_rst,
	input  logic [2:0]  ss_mem_type,
	input  logic [14:0] ss_mem_addr,
	input  logic [7:0]  ss_mem_din,
	input  logic        ss_mem_wren,
	output logic [7:0]  ss_mem_dout
);
	localparam logic [15:0] SS_BASE16 = 16'(SS_MEM_BASE);
	localparam logic [15:0] SS_SIZE   = 16'd16384;

	logic [7:0] row;
	logic [5:0] col;
	logic       ras_q, cas_q;
	logic       in_cycle;       // CAS fell while RAS was low and is still low
	logic       early;          // W was low at the CAS fall
	logic       written;

	logic       ras_fall, cas_fall;
	logic [7:0] row_now;
	logic [5:0] col_now;
	logic       write_now;

	assign ras_fall  = ras_q & ~ras_n_i;
	assign cas_fall  = cas_q & ~cas_n_i & ~ras_n_i;
	assign row_now   = ras_fall ? a_i : row;
	assign col_now   = cas_fall ? a_i[6:1] : col;
	assign write_now = (cas_fall | (in_cycle & ~written)) & ~ras_n_i & ~cas_n_i & ~w_n_i;

	always_ff @(posedge clk) begin
		ras_q <= ras_n_i;
		cas_q <= cas_n_i;
		if (ss_rst) begin
			row      <= 8'd0;
			col      <= 6'd0;
			in_cycle <= 1'b0;
			early    <= 1'b0;
			written  <= 1'b0;
		end else begin
			row <= row_now;
			col <= col_now;

			if (cas_fall) begin
				in_cycle <= 1'b1;
				early    <= ~w_n_i;
			end else if (cas_n_i) begin
				in_cycle <= 1'b0;
			end

			if (cas_fall)
				written <= write_now;
			else if (write_now)
				written <= 1'b1;
		end
	end

	assign dq_oe = in_cycle & ~early & ~cas_n_i & ~g_n_i;

	logic [13:0] ss_addr_b;
	logic        ss_wren_b, ss_block;
	logic [3:0]  ss_q;

	generate
		if (SAVESTATE) begin : g_ss
			logic        ss_hit, ss_hit_q;
			logic [15:0] ss_off;

			// An address below the base wraps to a large offset and misses.
			assign ss_off    = {1'b0, ss_mem_addr} - SS_BASE16;
			assign ss_hit    = (ss_mem_type == 3'(SS_MEM_TYPE)) && (ss_off < SS_SIZE);
			assign ss_addr_b = ss_off[13:0];
			assign ss_wren_b = ss_mem_wren & ss_hit;
			assign ss_block  = ss_rst;

			always_ff @(posedge clk)
				ss_hit_q <= ss_hit;

			assign ss_mem_dout = !ss_hit_q ? 8'd0 : (SS_MEM_LANE != 0) ? {ss_q, 4'd0} : {4'd0, ss_q};
		end else begin : g_no_ss
			logic unused_ss;
			assign unused_ss   = ^{ss_mem_type, ss_mem_addr, ss_mem_din, ss_mem_wren, ss_q};
			assign ss_addr_b   = 14'd0;
			assign ss_wren_b   = 1'b0;
			assign ss_block    = 1'b0;
			assign ss_mem_dout = 8'd0;
		end
	endgenerate

	o2_bram_dp #(
		.ADDR_WIDTH (14),
		.DATA_WIDTH (4)
	) u_ram (
		.clk_i     (clk),
		.addr_a_i  ({row_now, col_now}),
		.wren_a_i  (write_now & ~ss_block),
		.wdata_a_i (dq_i),
		.q_a_o     (dq_o),
		.addr_b_i  (ss_addr_b),
		.wren_b_i  (ss_wren_b),
		.wdata_b_i ((SS_MEM_LANE != 0) ? ss_mem_din[7:4] : ss_mem_din[3:0]),
		.q_b_o     (ss_q)
	);
endmodule
