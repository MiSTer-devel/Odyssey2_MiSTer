// Copyright (c) 2026 Jamie Blanks

// Static 24-pin mask ROMs with the standard ROM pinout: the 2316 type (Intel
// 2316E, Synertek SY2316B, Mostek MK34000, TI TMS2316) and the 2364 type
// (TI TMS4764). Pins 18, 20 and 21 are selects or high address lines,
// depending on size:
//
//   VARIANT  size  pin 18  pin 20  pin 21
//   2316     2K    CS2     CS1     CS3
//   2364     8K    A11     CS1     A12      (TMS4764: pin 20 = S)
//
// Each select's active level is fixed in the mask, so it is a parameter:
// 0 = active low, 1 = active high, 2 = don't care (a Mostek option). The
// selects a variant lacks are ignored, and there is no output enable: O0-O7
// drive while every select is active. The byte comes from block RAM, so it
// follows a new address one clk later. The outputs keep driving one clk
// after the chip is deselected, as the real ones take up to 100 ns to float.

module rom_23xx #(
	parameter integer VARIANT       = 2316,
	parameter integer CS1_ACTIVE    = 0,
	parameter integer CS2_ACTIVE    = 0,
	parameter integer CS3_ACTIVE    = 1,
	parameter         MEM_INIT_FILE = " ",
	parameter         SIM_INIT_FILE = " "
) (
	input  logic        clk,
	/* verilator lint_off UNUSEDSIGNAL */
	input  logic [12:0] a_i,        // 8 A0 ... 1 A7, 23 A8, 22 A9, 19 A10, 18 A11, 21 A12
	/* verilator lint_on UNUSEDSIGNAL */
	output logic [7:0]  o_o,        // 9-11 O0-O2, 13-17 O3-O7
	output logic        o_oe,
	input  logic        cs2_i,      // 18, 2316 only
	input  logic        cs1_i,      // 20
	input  logic        cs3_i       // 21, 2316 only
);
	localparam integer AW = (VARIANT == 2316) ? 11 : 13;

	logic cs1_on, cs2_on, cs3_on;
	logic sel, sel_q;

	assign cs1_on = (CS1_ACTIVE == 2) || (cs1_i == CS1_ACTIVE[0]);
	assign cs2_on = (CS2_ACTIVE == 2) || (cs2_i == CS2_ACTIVE[0]);
	assign cs3_on = (CS3_ACTIVE == 2) || (cs3_i == CS3_ACTIVE[0]);
	assign sel    = (VARIANT == 2316) ? (cs1_on & cs2_on & cs3_on) : cs1_on;

	always_ff @(posedge clk)
		sel_q <= sel;

	assign o_oe = sel | sel_q;

	/* verilator lint_off UNUSEDSIGNAL */
	logic [7:0] unused_q_b;
	/* verilator lint_on UNUSEDSIGNAL */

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
		.addr_b_i  ({AW{1'b0}}),
		.wren_b_i  (1'b0),
		.wdata_b_i (8'd0),
		.q_b_o     (unused_q_b)
	);

	// synthesis translate_off
	initial begin
		if (VARIANT != 2316 && VARIANT != 2364)
			$fatal(1, "rom_23xx: VARIANT %0d is not 2316 or 2364", VARIANT);
		if (CS1_ACTIVE < 0 || CS1_ACTIVE > 2 || CS2_ACTIVE < 0 || CS2_ACTIVE > 2 ||
		    CS3_ACTIVE < 0 || CS3_ACTIVE > 2)
			$fatal(1, "rom_23xx: a CSn_ACTIVE is not 0, 1 or 2");
	end
	// synthesis translate_on
endmodule
