// Copyright (c) 2026 Jamie Blanks

// 2K x 8 static RAM: OKI MSM2128, or NEC uPD4016 with the same pins.
//
//   CS  WE  OE   mode
//   1   x   x    not selected, I/O floats
//   0   0   x    write I/O at A
//   0   1   0    read: I/O drives the cell at A
//   0   1   1    outputs off
//
// The cell comes from block RAM, so a read follows a new address one clk
// later. Every clk with CS and WE low stores I/O at A, so the last clk of the
// overlap wins. After a read, I/O keeps driving the cell for one clk once CS
// or OE rises, as the real outputs take time to float; a part latching the
// bus on that CS edge still sees the data.
//
// The savestate region port reads and writes the array through the block
// RAM's second port. It answers only for its type and byte range. While
// ss_rst is high the pins write nothing, so restored strobes cannot touch
// the array. SAVESTATE 0 removes the region port and that gate.

module ram2128 #(
	parameter integer VARIANT     = 2128,
	parameter integer SS_MEM_TYPE = 2,
	parameter integer SS_MEM_BASE = 0,
	parameter bit     SAVESTATE   = 1'b1
) (
	input  logic        clk,
	input  logic [10:0] a_i,        // 8 A0 ... 1 A7, 23 A8, 22 A9, 19 A10
	input  logic [8:1]  io_i,       // 9-11 I/O1-3, 13-17 I/O4-8
	output logic [8:1]  io_o,
	output logic        io_oe,
	input  logic        cs_n_i,     // 18
	input  logic        oe_n_i,     // 20
	input  logic        we_n_i,     // 21
	input  logic        ss_rst,
	input  logic [2:0]  ss_mem_type,
	input  logic [14:0] ss_mem_addr,
	input  logic [7:0]  ss_mem_din,
	input  logic        ss_mem_wren,
	output logic [7:0]  ss_mem_dout
);
	localparam logic [15:0] SS_BASE16 = 16'(SS_MEM_BASE);
	localparam logic [15:0] SS_SIZE   = 16'd2048;

	logic read_now, read_q;

	assign read_now = ~cs_n_i & we_n_i & ~oe_n_i;
	assign io_oe    = read_now | (read_q & we_n_i);

	always_ff @(posedge clk)
		read_q <= read_now;

	logic [10:0] ss_addr_b;
	logic        ss_wren_b, ss_block;
	logic [7:0]  ss_q;

	generate
		if (SAVESTATE) begin : g_ss
			logic        ss_hit, ss_hit_q;
			logic [15:0] ss_off;

			// An address below the base wraps to a large offset and misses.
			assign ss_off    = {1'b0, ss_mem_addr} - SS_BASE16;
			assign ss_hit    = (ss_mem_type == 3'(SS_MEM_TYPE)) && (ss_off < SS_SIZE);
			assign ss_addr_b = ss_off[10:0];
			assign ss_wren_b = ss_mem_wren & ss_hit;
			assign ss_block  = ss_rst;

			always_ff @(posedge clk)
				ss_hit_q <= ss_hit;

			assign ss_mem_dout = ss_hit_q ? ss_q : 8'd0;
		end else begin : g_no_ss
			logic unused_ss;
			assign unused_ss   = ^{ss_mem_type, ss_mem_addr, ss_mem_din, ss_mem_wren, ss_rst, ss_q};
			assign ss_addr_b   = 11'd0;
			assign ss_wren_b   = 1'b0;
			assign ss_block    = 1'b0;
			assign ss_mem_dout = 8'd0;
		end
	endgenerate

	o2_bram_dp #(
		.ADDR_WIDTH (11),
		.DATA_WIDTH (8)
	) u_ram (
		.clk_i     (clk),
		.addr_a_i  (a_i),
		.wren_a_i  (~cs_n_i & ~we_n_i & ~ss_block),
		.wdata_a_i (io_i),
		.q_a_o     (io_o),
		.addr_b_i  (ss_addr_b),
		.wren_b_i  (ss_wren_b),
		.wdata_b_i (ss_mem_din),
		.q_b_o     (ss_q)
	);

	// synthesis translate_off
	initial begin
		if (VARIANT != 2128 && VARIANT != 4016)
			$fatal(1, "ram2128: VARIANT %0d is not 2128 or 4016", VARIANT);
	end
	// synthesis translate_on
endmodule
