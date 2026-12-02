// Copyright (c) 2026 Jamie Blanks

// General Instrument SPR016 / SPR128 serial speech ROM.
//
// Every command on C1 C2 C3 is taken at a ROM CLOCK falling edge (`ce`):
//
//   000 NOP          100 DSR SHIFT: next DSR bit to SER OUT
//   001 ASR LOAD     101 RET LOAD: PC to RET
//   010 PC LOAD      110 RETURN: RET to PC
//   011 DSR LOAD     111 NOP (SP0256 in reset)
//
// ASR LOAD shifts SER IN into the 16-bit ASR, MSB first. DSR LOAD reads the
// byte at PC into the DSR, puts D0 on SER OUT and counts PC up; seven DSR
// SHIFTs then send D1-D7. Every ROM on the bus tracks the same PC; only the
// one whose mask code matched PC at the last DSR LOAD drives SER OUT, so the
// ROM holding the last byte of its range still sends all eight bits after PC
// has counted past it.
//
// The SP0256 keeps the same logic for its internal mask ROM.

module spr_rom #(
	parameter integer SIZE     = 128,
	parameter [4:0]   CS_CODE  = 5'b01000,
	parameter         ROM_INIT = "rtl/roms/data8.mem",
	parameter         ROM_MIF  = "rtl/roms/data8.mif",
	parameter integer SS_BASE  = 336,
	parameter bit     SAVESTATE = 1'b1    // 0: no savestate word
) (
	input  logic clk,
	input  logic ce,

	input  logic c3_i,            // SPR016 2,  SPR128 2
	input  logic cs1_i,           // SPR016 7,  SPR128 11
	input  logic cs2_n_i,         // SPR016 8,  SPR128 12
	input  logic rom_enable_n_i,  // SPR016 9,  SPR128 13
	output logic ser_out_o,       // SPR016 10, SPR128 14
	output logic ser_out_oe,
	input  logic ser_in_i,        // SPR016 14, SPR128 22
	input  logic c1_i,            // SPR016 15, SPR128 23
	input  logic c2_i,            // SPR016 16, SPR128 24

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	import sp0256_pkg::*;

	localparam integer AW = (SIZE == 128) ? 14 : 11;

	logic [15:0] pc, asr, ret;
	logic [7:0]  dsr;
	logic        ser_out;
	logic        hit_q;
	logic [7:0]  rom_q;
	logic        chip_hit;

	// SPR016 decodes PC[15:11], SPR128 PC[15:14].
	assign chip_hit   = (SIZE == 128) ? (pc[15:14] == CS_CODE[4:3]) : (pc[15:11] == CS_CODE);
	assign ser_out_oe = hit_q & cs1_i & ~cs2_n_i & ~rom_enable_n_i;
	assign ser_out_o  = ser_out;

	logic [7:0] unused_q_b;

	o2_bram_dp #(
		.ADDR_WIDTH    (AW),
		.DATA_WIDTH    (8),
		.MEM_INIT_FILE (ROM_MIF),
		.SIM_INIT_FILE (ROM_INIT)
	) u_rom (
		.clk_i     (clk),
		.addr_a_i  (pc[AW-1:0]),
		.wren_a_i  (1'b0),
		.wdata_a_i (8'd0),
		.q_a_o     (rom_q),
		.addr_b_i  ({AW{1'b0}}),
		.wren_b_i  (1'b0),
		.wdata_b_i (8'd0),
		.q_b_o     (unused_q_b)
	);

	spr_rom_state_t ss_live, ss_st;
	logic           ss_load;

	always_ff @(posedge clk) begin
		if (ss_load) begin
			pc      <= ss_st.pc;
			asr     <= ss_st.asr;
			ret     <= ss_st.ret;
			dsr     <= ss_st.dsr;
			ser_out <= ss_st.ser_out;
			hit_q   <= ss_st.hit_q;
		end else if (ce) begin
			case ({c1_i, c2_i, c3_i})
				3'b001: asr <= {asr[14:0], ser_in_i};
				3'b010: pc  <= asr;
				3'b011: begin
					dsr     <= rom_q;
					ser_out <= rom_q[0];
					hit_q   <= chip_hit;
					pc      <= pc + 16'd1;
				end
				3'b100: begin
					dsr     <= {1'b0, dsr[7:1]};
					ser_out <= dsr[1];
				end
				3'b101: ret <= pc;
				3'b110: pc  <= ret;
				default: ;
			endcase
		end
	end

	wire unused = &{1'b0, unused_q_b};

	// Savestate word: the state struct at SS_BASE, low bits first.

	always_comb begin
		ss_live         = '0;
		ss_live.pc      = pc;
		ss_live.asr     = asr;
		ss_live.ret     = ret;
		ss_live.dsr     = dsr;
		ss_live.ser_out = ser_out;
		ss_live.hit_q   = hit_q;
	end

	function automatic spr_rom_state_t ss_default();
		ss_default = '0;
	endfunction

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (SPR_ROM_SS_BITS),
		.DEFAULT   (SPR_ROM_SS_BITS'(ss_default())),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk(clk), .ss_din(ss_din), .ss_addr(ss_addr), .ss_wren(ss_wren), .ss_rst(ss_rst),
		.ss_dout(ss_dout), .live(ss_live), .saved(ss_st), .load(ss_load)
	);
endmodule
