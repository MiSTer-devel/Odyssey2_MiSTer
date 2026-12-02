// Copyright (c) 2026 Jamie Blanks

// Sid the Spellbinder: the standard 4K program board plus an SPR128 speech
// ROM (SPR128-004) that answers speech addresses $8000-$BFFF on the Voice's
// speech bus, so the SP0256 reads it in banks EB-EE.
//
//   down.spr C1-C3, ROM CLOCK, SER ──> SPR128 ──> up.spr SER OUT
//
// No drawing of this board is known. The bus carries no ROM DISABLE or
// switched supply, so the ROM is taken as powered from pin D and always
// enabled.

module cart_sid
	import o2_pkg::*, cart_pkg::*;
#(
	parameter integer SS_BASE   = 260,
	parameter         ROM_INIT  = "rtl/roms/data9.mem",
	parameter         ROM_MIF   = "rtl/roms/data9.mif",
	parameter bit     SAVESTATE = 1'b1      // 0: no savestate word
) (
	input  logic           clk,
	input  o2_cart_down_t  down_i,
	output cart_rom_pins_t rom_o,
	output o2_spr_up_t     spr_o,
	input  logic [63:0]    ss_din,
	input  logic [9:0]     ss_addr,
	input  logic           ss_wren,
	input  logic           ss_rst,
	output logic [63:0]    ss_dout
);
	cart_std u_prog (
		.down_i (down_i),
		.rom_o  (rom_o)
	);

	spr_rom #(
		.SIZE      (128),
		.CS_CODE   (5'b10000),
		.ROM_INIT  (ROM_INIT),
		.ROM_MIF   (ROM_MIF),
		.SS_BASE   (SS_BASE),
		.SAVESTATE (SAVESTATE)
	) u_speech (
		.clk            (clk),
		.ce             (down_i.spr.clk_ce),
		.c3_i           (down_i.spr.c[0]),
		.cs1_i          (1'b1),
		.cs2_n_i        (1'b0),
		.rom_enable_n_i (1'b0),
		.ser_out_o      (spr_o.ser_o),
		.ser_out_oe     (spr_o.ser_oe),
		.ser_in_i       (down_i.spr.ser),
		.c1_i           (down_i.spr.c[2]),
		.c2_i           (down_i.spr.c[1]),
		.ss_din         (ss_din),
		.ss_addr        (ss_addr),
		.ss_wren        (ss_wren),
		.ss_rst         (ss_rst),
		.ss_dout        (ss_dout)
	);
endmodule
