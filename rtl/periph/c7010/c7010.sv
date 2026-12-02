// Copyright (c) 2026 Jamie Blanks

// Philips C7010 chess module: the cartridge (panel A) in the console slot
// and the NSC800 box (panel B) on a 14-way cable.
//
//   slot ══ c7010_cart ══ cable: 1 RESET#, 2 OE#, 3-10 D0-D7, 11 LE ══ c7010_box
//
// Power and grounds on the cable (12-14) are not modelled. The box draws its
// 5 V from the console through the cable, so it is fitted whenever the
// cartridge is.

module c7010
	import o2_pkg::*;
#(
	parameter     VP_ROM_INIT  = "rtl/roms/data10.mem",
	parameter     VP_ROM_MIF   = "rtl/roms/data10.mif",
	parameter     Z80_ROM_INIT = "rtl/roms/data11.mem",
	parameter     Z80_ROM_MIF  = "rtl/roms/data11.mif",
	parameter bit SAVESTATE    = 1'b1    // 0: no savestate words or region port
) (
	input  logic          clk,
	input  logic          ce,               // X770 4.433619 MHz rising (NSC800 XIN)

	input  o2_cart_down_t cart_down_i,
	output o2_cart_up_t   cart_up_o,        // DB only; pin B grounded

	input  logic [63:0]   ss_din,
	input  logic [9:0]    ss_addr,
	input  logic          ss_wren,
	input  logic          ss_rst,
	output logic [63:0]   ss_dout,
	output logic          ss_ready,         // NSC800 between instructions

	input  logic [2:0]    ss_mem_type,
	input  logic [14:0]   ss_mem_addr,
	input  logic [7:0]    ss_mem_din,
	input  logic          ss_mem_wren,
	output logic [7:0]    ss_mem_dout
);
	logic       cbl_reset_n, cbl_oe_n, cbl_le;
	logic [7:0] cbl_d_down, cbl_d_up;
	logic       cbl_d_up_oe;

	c7010_cart #(
		.ROM_INIT (VP_ROM_INIT),
		.ROM_MIF  (VP_ROM_MIF)
	) u_cart (
		.clk           (clk),
		.cart_down_i   (cart_down_i),
		.cart_up_o     (cart_up_o),
		.cbl_reset_n_o (cbl_reset_n),
		.cbl_oe_n_o    (cbl_oe_n),
		.cbl_d_o       (cbl_d_down),
		.cbl_d_i       (cbl_d_up),
		.cbl_d_oe_i    (cbl_d_up_oe),
		.cbl_le_o      (cbl_le)
	);

	c7010_box #(
		.ROM_INIT  (Z80_ROM_INIT),
		.ROM_MIF   (Z80_ROM_MIF),
		.SAVESTATE (SAVESTATE)
	) u_box (
		.clk           (clk),
		.x770_ce       (ce),
		.cbl_reset_n_i (cbl_reset_n),
		.cbl_oe_n_i    (cbl_oe_n),
		.cbl_d_i       (cbl_d_down),
		.cbl_d_o       (cbl_d_up),
		.cbl_d_oe      (cbl_d_up_oe),
		.cbl_le_i      (cbl_le),
		.ss_din        (ss_din),
		.ss_addr       (ss_addr),
		.ss_wren       (ss_wren),
		.ss_rst        (ss_rst),
		.ss_dout       (ss_dout),
		.ss_ready      (ss_ready),
		.ss_mem_type   (ss_mem_type),
		.ss_mem_addr   (ss_mem_addr),
		.ss_mem_din    (ss_mem_din),
		.ss_mem_wren   (ss_mem_wren),
		.ss_mem_dout   (ss_mem_dout)
	);
endmodule
