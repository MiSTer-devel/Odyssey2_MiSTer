// Copyright (c) 2026 Jamie Blanks

// Philips C7420 home computer module: the coupling cartridge in the console
// slot and the computer panel on a 16-way cable.
//
//   slot ══ c7420_cpl ══ cable: 1 RESET#, 2 OE#, 3-10 B0-B7, 11 LE, ══ c7420_panel ══ J2 tape
//                               12 T0, 13 INT#
//
// Power and ground on the cable (14, 15) are not modelled; the panel runs
// from the console's 5 V, so it is fitted whenever the cartridge is.

module c7420
	import o2_pkg::*;
#(
	parameter     VP_ROM_INIT = "rtl/roms/data12.mem",
	parameter     VP_ROM_MIF  = "rtl/roms/data12.mif",
	parameter     IC753_INIT  = "rtl/roms/data14.mem",    // Z80 0000-1FFF
	parameter     IC753_MIF   = "rtl/roms/data14.mif",
	parameter     IC754_INIT  = "rtl/roms/data15.mem",    // Z80 2000-3FFF
	parameter     IC754_MIF   = "rtl/roms/data15.mif",
	parameter bit SAVESTATE   = 1'b1     // 0: no savestate words or region port
) (
	input  logic          clk,
	input  logic          ce,               // X892 rising (Z80 CLK)
	input  logic          ce_fall,          // X892 falling
	input  logic          ram32_i,          // IC891/IC893 fitted

	input  o2_cart_down_t cart_down_i,
	output o2_cart_up_t   cart_up_o,        // DB and T0; pin B not connected

	// J2 tape socket, to tape_player
	output logic          rem_drv_o,        // IC766 pin 2
	output logic          save_d1_o,        // IC766 pin 7
	output logic          save_d0_n_o,      // IC766 pin 11
	input  logic          cmp_hi_n_i,       // IC769 pin 1
	input  logic          cmp_lo_n_i,       // IC769 pin 2
	input  logic          cass_data_i,      // IC769 pin 14

	input  logic [63:0]   ss_din,
	input  logic [9:0]    ss_addr,
	input  logic          ss_wren,
	input  logic          ss_rst,
	output logic [63:0]   ss_dout,
	output logic          ss_ready,         // Z80 between instructions

	input  logic [2:0]    ss_mem_type,
	input  logic [14:0]   ss_mem_addr,
	input  logic [7:0]    ss_mem_din,
	input  logic          ss_mem_wren,
	output logic [7:0]    ss_mem_dout
);
	logic       cbl_reset_n, cbl_oe_n, cbl_le, cbl_t0, cbl_int_n;
	logic [7:0] cbl_b_down, cbl_b_up;
	logic       cbl_b_up_oe;

	c7420_cpl #(
		.ROM_INIT (VP_ROM_INIT),
		.ROM_MIF  (VP_ROM_MIF)
	) u_cpl (
		.clk           (clk),
		.cart_down_i   (cart_down_i),
		.cart_up_o     (cart_up_o),
		.cbl_reset_n_o (cbl_reset_n),
		.cbl_oe_n_o    (cbl_oe_n),
		.cbl_b_o       (cbl_b_down),
		.cbl_b_i       (cbl_b_up),
		.cbl_b_oe_i    (cbl_b_up_oe),
		.cbl_le_o      (cbl_le),
		.cbl_t0_i      (cbl_t0),
		.cbl_int_n_o   (cbl_int_n)
	);

	c7420_panel #(
		.IC753_INIT (IC753_INIT),
		.IC753_MIF  (IC753_MIF),
		.IC754_INIT (IC754_INIT),
		.IC754_MIF  (IC754_MIF),
		.SAVESTATE  (SAVESTATE)
	) u_panel (
		.clk           (clk),
		.ce            (ce),
		.ce_fall       (ce_fall),
		.ram32_i       (ram32_i),
		.cbl_reset_n_i (cbl_reset_n),
		.cbl_oe_n_i    (cbl_oe_n),
		.cbl_b_i       (cbl_b_down),
		.cbl_b_o       (cbl_b_up),
		.cbl_b_oe      (cbl_b_up_oe),
		.cbl_le_i      (cbl_le),
		.cbl_t0_o      (cbl_t0),
		.cbl_int_n_i   (cbl_int_n),
		.rem_drv_o     (rem_drv_o),
		.save_d1_o     (save_d1_o),
		.save_d0_n_o   (save_d0_n_o),
		.cmp_hi_n_i    (cmp_hi_n_i),
		.cmp_lo_n_i    (cmp_lo_n_i),
		.cass_data_i   (cass_data_i),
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
