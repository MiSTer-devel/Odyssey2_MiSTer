// Copyright (c) 2026 Jamie Blanks

// 2716, 2732, 2764 and 27128 EPROMs in read mode. The four share one signal
// set; VARIANT picks the size and pinout:
//
//   VARIANT  package  address    CE#  OE#
//   2716     24-pin   A0-A10     18   20   (TMS2516: PD/PGM 18, S 20)
//   2732     24-pin   A0-A11     18   20   (OE#/VPP)
//   2764     28-pin   A0-A12     20   22
//   27128    28-pin   A0-A13     20   22
//
// A0-A7 are pins 8-1 (24-pin) or 10-3 (28-pin). VPP and PGM# are tied for
// reading wherever these sit, so they have no port. O0-O7 drive while CE#
// and OE# are both low; the byte comes from block RAM, so it follows a new
// address one clk later.
//
// rom_wr_* and rom_rd_data reach the array through the block RAM's second
// port: a board-edge loader fills a cartridge EPROM there, and built-in
// contents come from the init files instead.

module eprom_27xx #(
	parameter integer VARIANT       = 2732,
	parameter         MEM_INIT_FILE = " ",
	parameter         SIM_INIT_FILE = " "
) (
	input  logic        clk,
	/* verilator lint_off UNUSEDSIGNAL */
	input  logic [13:0] a_i,            // lines above the variant's top line are ignored
	/* verilator lint_on UNUSEDSIGNAL */
	output logic [7:0]  o_o,            // O0-O7: 9-11, 13-17 (24-pin); 11-13, 15-19 (28-pin)
	output logic        o_oe,
	input  logic        ce_n_i,
	input  logic        oe_n_i,
	/* verilator lint_off UNUSEDSIGNAL */
	input  logic [13:0] rom_wr_addr,
	/* verilator lint_on UNUSEDSIGNAL */
	input  logic [7:0]  rom_wr_data,
	input  logic        rom_wr_en,
	output logic [7:0]  rom_rd_data     // byte at rom_wr_addr, one clk later
);
	localparam integer AW = (VARIANT == 2716) ? 11 :
	                        (VARIANT == 2732) ? 12 :
	                        (VARIANT == 2764) ? 13 : 14;

	o2_bram_dp #(
		.ADDR_WIDTH    (AW),
		.DATA_WIDTH    (8),
		.MEM_INIT_FILE (MEM_INIT_FILE),
		.SIM_INIT_FILE (SIM_INIT_FILE)
	) u_array (
		.clk_i     (clk),
		.addr_a_i  (a_i[AW-1:0]),
		.wren_a_i  (1'b0),
		.wdata_a_i (8'd0),
		.q_a_o     (o_o),
		.addr_b_i  (rom_wr_addr[AW-1:0]),
		.wren_b_i  (rom_wr_en),
		.wdata_b_i (rom_wr_data),
		.q_b_o     (rom_rd_data)
	);

	assign o_oe = ~ce_n_i & ~oe_n_i;

	// synthesis translate_off
	initial begin
		if (VARIANT != 2716 && VARIANT != 2732 && VARIANT != 2764 && VARIANT != 27128)
			$fatal(1, "eprom_27xx: VARIANT %0d is not 2716, 2732, 2764 or 27128", VARIANT);
	end
	// synthesis translate_on
endmodule
