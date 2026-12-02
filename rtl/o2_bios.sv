// Copyright (c) 2026 Jamie Blanks

// Copies the selected model's 1 KB BIOS into the 8048 mask ROM of the board
// that runs it. Board-edge only: the 8048s run C52 and Jopac through this
// write port instead of a second board instance each.
//
// Every cold start copies, so a board that last ran C52 or Jopac gets its
// own image back. Each image is one block RAM with its own init file.

module o2_bios
	import o2_pkg::*;
(
	input  logic        clk,
	input  o2_model_e   model,
	input  logic        start_i,
	output logic        busy_o,
	output logic [10:0] rom_wr_addr,
	output logic [7:0]  rom_wr_data,
	output logic        rom_wr_en
);
	localparam int N = 5;

	logic [9:0]  rd_addr;
	logic [7:0]  q [N];
	logic [2:0]  img;
	logic        rd_valid;
	logic [9:0]  wr_addr;

	always_comb begin
		case (model)
			O2_C52:      img = 3'd1;
			O2_G7400:    img = 3'd2;
			O2_JOPAC:    img = 3'd3;
			O2_ODYSSEY3: img = 3'd4;
			default:     img = 3'd0;   // Odyssey2 and G7000 share one mask ROM
		endcase
	end

	o2_bram_dp #(.ADDR_WIDTH(10), .DATA_WIDTH(8),
		.MEM_INIT_FILE("rtl/roms/data0.mif"), .SIM_INIT_FILE("rtl/roms/data0.mem")) u_o2 (
		.clk_i(clk), .addr_a_i(rd_addr), .wren_a_i(1'b0), .wdata_a_i(8'd0), .q_a_o(q[0]),
		.addr_b_i(10'd0), .wren_b_i(1'b0), .wdata_b_i(8'd0), .q_b_o());
	o2_bram_dp #(.ADDR_WIDTH(10), .DATA_WIDTH(8),
		.MEM_INIT_FILE("rtl/roms/data1.mif"), .SIM_INIT_FILE("rtl/roms/data1.mem")) u_c52 (
		.clk_i(clk), .addr_a_i(rd_addr), .wren_a_i(1'b0), .wdata_a_i(8'd0), .q_a_o(q[1]),
		.addr_b_i(10'd0), .wren_b_i(1'b0), .wdata_b_i(8'd0), .q_b_o());
	o2_bram_dp #(.ADDR_WIDTH(10), .DATA_WIDTH(8),
		.MEM_INIT_FILE("rtl/roms/data2.mif"), .SIM_INIT_FILE("rtl/roms/data2.mem")) u_g7400 (
		.clk_i(clk), .addr_a_i(rd_addr), .wren_a_i(1'b0), .wdata_a_i(8'd0), .q_a_o(q[2]),
		.addr_b_i(10'd0), .wren_b_i(1'b0), .wdata_b_i(8'd0), .q_b_o());
	o2_bram_dp #(.ADDR_WIDTH(10), .DATA_WIDTH(8),
		.MEM_INIT_FILE("rtl/roms/data3.mif"), .SIM_INIT_FILE("rtl/roms/data3.mem")) u_jopac (
		.clk_i(clk), .addr_a_i(rd_addr), .wren_a_i(1'b0), .wdata_a_i(8'd0), .q_a_o(q[3]),
		.addr_b_i(10'd0), .wren_b_i(1'b0), .wdata_b_i(8'd0), .q_b_o());
	o2_bram_dp #(.ADDR_WIDTH(10), .DATA_WIDTH(8),
		.MEM_INIT_FILE("rtl/roms/data4.mif"), .SIM_INIT_FILE("rtl/roms/data4.mem")) u_o3 (
		.clk_i(clk), .addr_a_i(rd_addr), .wren_a_i(1'b0), .wdata_a_i(8'd0), .q_a_o(q[4]),
		.addr_b_i(10'd0), .wren_b_i(1'b0), .wdata_b_i(8'd0), .q_b_o());

	// Read address runs one clk ahead of the write.
	/* verilator lint_off PROCASSINIT */
	logic reading = 1'b0;
	/* verilator lint_on PROCASSINIT */

	always_ff @(posedge clk) begin
		rd_valid <= 1'b0;
		if (start_i) begin
			reading <= 1'b1;
			rd_addr <= 10'd0;
		end else if (reading) begin
			rd_valid <= 1'b1;
			wr_addr  <= rd_addr;
			rd_addr  <= rd_addr + 10'd1;
			if (rd_addr == 10'd1023)
				reading <= 1'b0;
		end
	end

	assign busy_o      = reading | rd_valid;
	assign rom_wr_addr = {1'b0, wr_addr};
	assign rom_wr_data = q[img];
	assign rom_wr_en   = rd_valid;
endmodule
