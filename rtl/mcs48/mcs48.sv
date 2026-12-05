// Copyright (c) 2026 Jamie Blanks
//
// Intel MCS-48 single-chip microcomputer: 8048, 8049, 8035, 8039.
//
// A machine cycle is five states of three XTAL periods (t), 15 t in all.
// Pins move on XTAL rising edges (`ce`) and, for the half-t edges, falling
// edges (`ce_fall`). t counts from the start of S1:
//
//   t       0     3     6  7  7.5    10.5 11.5 12  13.5 14.5 15
//   state   |S1   |S2   |S3      |S4        |S5            |
//   ALE     ___________/‾‾‾‾‾‾‾‾‾‾‾\_____________________
//   BUS                    [ address  ]         [ write data ...
//   PSEN    ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_______________ up at 3 of the next cycle
//   RD, WR  ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\___________ up at 6 of the next cycle
//   PROG    ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\__________________ up at 6 of the next cycle
//
// Every cycle puts an address out with ALE: the next opcode, the second byte
// (or a dummy read of it), a MOVP/JMPP operand, or a MOVX data address. The
// byte comes back at t = 3 of the following cycle, from the mask ROM or, with
// PSEN, from BUS. Each instruction starts at that t = 3 edge.

`default_nettype none

module mcs48 #(
	parameter integer VARIANT  = 8048,                   // 8048, 8049, 8035, 8039
	parameter         ROM_INIT = "rtl/roms/data0.mem",  // internal mask ROM image, simulation init
	parameter         ROM_MIF  = "rtl/roms/data0.mif",  // the same image for Quartus
	parameter integer SS_BASE  = 32,                     // SSW_CPU
	parameter bit     SAVESTATE = 1'b1                   // 0: no savestate words or region port
) (
	input  logic        clk,
	input  logic        ce,           // XTAL1 rising
	input  logic        ce_fall,      // XTAL1 falling

	input  logic        t0_i,         // 1   T0
	output logic        t0_o,
	output logic        t0_oe,
	input  logic        reset_n_i,    // 4   RESET
	input  logic        sstep_n_i,    // 5   SS
	input  logic        int_n_i,      // 6   INT
	input  logic        ea_i,         // 7   EA
	output logic        rd_n_o,       // 8   RD
	output logic        psen_n_o,     // 9   PSEN
	output logic        wr_n_o,       // 10  WR
	output logic        ale_o,        // 11  ALE
	input  logic [7:0]  db_i,         // 12-19 DB0-DB7
	output logic [7:0]  db_o,
	output logic        db_oe,
	input  logic [7:0]  p2_i,         // 21-24 P20-P23, 35-38 P24-P27
	output logic [7:0]  p2_o,
	output logic [7:0]  p2_oe,
	output logic        prog_o,       // 25  PROG
	input  logic [7:0]  p1_i,         // 27-34 P10-P17
	output logic [7:0]  p1_o,
	output logic [7:0]  p1_oe,
	input  logic        t1_i,         // 39  T1

	input  logic [10:0] rom_wr_addr,  // BIOS select, board edge only, while enables are stopped
	input  logic [7:0]  rom_wr_data,
	input  logic        rom_wr_en,

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout,
	output logic        ss_ready,

	input  logic [2:0]  ss_mem_type,  // region 0 (SS_MEM_CPU_RAM)
	input  logic [14:0] ss_mem_addr,
	input  logic [7:0]  ss_mem_din,
	input  logic        ss_mem_wren,
	output logic [7:0]  ss_mem_dout
);

	`include "ss_map.svh"

	import mcs48_pkg::*;

	localparam integer ROM_SIZE = (VARIANT == 8048) ? 1024 : (VARIANT == 8049) ? 2048 : 0;
	localparam integer ROM_AW   = (VARIANT == 8049) ? 11 : 10;
	localparam integer RAM_SIZE = (VARIANT == 8049 || VARIANT == 8039) ? 128 : 64;
	localparam [6:0]   RAM_MASK = (RAM_SIZE == 128) ? 7'h7F : 7'h3F;
	localparam [12:0]  ROM_LIM  = ROM_SIZE[12:0];
	localparam [14:0]  RAM_LIM  = RAM_SIZE[14:0];

	// What the first cycle of a two-cycle instruction puts out with ALE.
	typedef enum logic [2:0] {
		SL_PC   = 3'd0,  // byte at PC: second byte, or read and dropped
		SL_PCA  = 3'd1,  // MOVP, JMPP: same page, low byte from A
		SL_P3A  = 3'd2,  // MOVP3: page 3
		SL_MOVX = 3'd3,  // data address from R0/R1, then RD or WR
		SL_EXP  = 3'd4,  // 8243 code on P20-P23, then PROG
		SL_NONE = 3'd5   // INS, OUTL BUS: strobe only
	} slot_e;

	typedef struct packed {
		logic  two;   // two machine cycles
		logic  imm;   // second byte fetched in the first cycle
		logic  jcc;   // conditional jump or DJNZ
		slot_e slot;
		logic  rd;
		logic  wr;
	} dec_t;

	function automatic dec_t decode(input logic [7:0] op, input kind_e k);
		dec_t d;
		d.two  = 1'b0;
		d.imm  = 1'b0;
		d.jcc  = 1'b0;
		d.slot = SL_PC;
		d.rd   = 1'b0;
		d.wr   = 1'b0;
		if (k == K_INTX || k == K_INTT) begin
			d.two = 1'b1;
		end else if (k == K_OP) begin
			casez (op)
				8'h02: begin d.two = 1'b1; d.slot = SL_NONE; d.wr = 1'b1; end  // OUTL BUS,A
				8'h08: begin d.two = 1'b1; d.slot = SL_NONE; d.rd = 1'b1; end  // INS A,BUS
				8'h80, 8'h81: begin d.two = 1'b1; d.slot = SL_MOVX; d.rd = 1'b1; end
				8'h90, 8'h91: begin d.two = 1'b1; d.slot = SL_MOVX; d.wr = 1'b1; end
				8'b0000_11??, 8'b0011_11??, 8'b100?_11??: begin             // MOVD, ORLD, ANLD
					d.two = 1'b1; d.slot = SL_EXP;
				end
				8'hA3, 8'hB3: begin d.two = 1'b1; d.slot = SL_PCA; end         // MOVP, JMPP
				8'hE3: begin d.two = 1'b1; d.slot = SL_P3A; end                // MOVP3
				8'h09, 8'h0A, 8'h39, 8'h3A, 8'h83, 8'h93: d.two = 1'b1;       // IN, OUTL, RET, RETR
				8'h03, 8'h13, 8'h23, 8'h43, 8'h53, 8'hD3,                     // A,#data
				8'h88, 8'h89, 8'h8A, 8'h98, 8'h99, 8'h9A,                     // ORL/ANL BUS/P,#data
				8'hB0, 8'hB1, 8'b1011_1???,                                   // MOV @R/Rn,#data
				8'b???0_0100, 8'b???1_0100: begin                             // JMP, CALL
					d.two = 1'b1; d.imm = 1'b1;
				end
				8'b???1_0010, 8'b1110_1???,                                   // JBb, DJNZ
				8'h16, 8'h26, 8'h36, 8'h46, 8'h56, 8'h76,
				8'h86, 8'h96, 8'hB6, 8'hC6, 8'hE6, 8'hF6: begin
					d.two = 1'b1; d.imm = 1'b1; d.jcc = 1'b1;
				end
				default: ;
			endcase
		end
		return d;
	endfunction

	//--------------------------------------------------------------------
	// Registers. The ones with a value come up in reset with the strobes
	// high and nothing driven, before the first ss_rst.
	//--------------------------------------------------------------------

	/* verilator lint_off PROCASSINIT */

	// Machine cycle position
	logic [3:0]  tq;        // whole t into the cycle, 0-14
	logic        half;      // a ce_fall came after the last ce
	logic        cyc  = 1'b0;   // second cycle of a two-cycle instruction
	logic        stop = 1'b0;   // held by SS with the next address out

	// Program state
	logic [11:0] pc;
	logic [7:0]  acc;
	logic        cy, ac, f0, bs;
	logic [2:0]  sp;
	logic        f1, mb;
	logic [7:0]  ir;
	kind_e       ir_kind = K_IDLE;
	logic        inrst   = 1'b1;   // RESET seen, not yet left
	logic        ea_q;      // EA taken under RESET

	// Working values inside one instruction
	logic [7:0]  imm;
	logic [7:0]  r1;        // first RAM read (Rn, R0/R1, stack low)
	logic [7:0]  r2;        // second RAM read (@R, stack high)
	logic [6:0]  ram_a;
	logic        cond_q;

	// Timer, counter and interrupts
	logic [7:0]  timer;
	logic [4:0]  presc;     // ALE divided by 32
	logic        run, cmode;
	logic        tflag, tirq_pend, tie, xie, in_irq;
	logic        t1_s4, t1_smp;   // T1 at the last S4 and the one before
	logic        int_smp;   // INT taken at ALE fall
	logic        t0_en = 1'b0;
	logic        t0_clk;

	// Ports
	logic [7:0]  p1_lat  = 8'hFF;
	logic [7:0]  p2_lat  = 8'hFF;
	logic [7:0]  bus_lat;
	logic        bus_drv = 1'b0;   // OUTL BUS latch drives the pins
	logic        p2l_ovr = 1'b0;   // P20-P23 carry an address or 8243 code
	logic [3:0]  p2l_val;
	logic        addr_ph = 1'b0;   // BUS carries an address
	logic [7:0]  addr_q;
	logic        wdat_ph = 1'b0;   // BUS carries MOVX write data
	logic [7:0]  wdat_q;
	logic [7:0]  p1_pu = 8'h00;   // strong pull-up on for these bits
	logic [7:0]  p2_pu = 8'h00;
	logic [1:0]  p1_pc, p2_pc;  // t left on the pull-up

	// Strobes and the address slot
	logic        ale_q  = 1'b0;
	logic        psen_q = 1'b1;
	logic        rd_q   = 1'b1;
	logic        wr_q   = 1'b1;
	logic        prog_q = 1'b1;
	logic [11:0] fa;
	logic        fetch_ext, slot_fetch;

	/* verilator lint_on PROCASSINIT */

	// Saved state, taken at the park point. Everything else takes a fixed
	// value, or follows its pin, while it loads.
	mcs48_state_t ss_live, ss_st;
	logic         ss_load;

	//--------------------------------------------------------------------
	// Decode and edge strobes
	//--------------------------------------------------------------------

	dec_t dec;
	assign dec = decode(ir, ir_kind);

	logic last_cyc, is_op, is_int;
	assign last_cyc = cyc | ~dec.two;
	assign is_op    = (ir_kind == K_OP);
	assign is_int   = (ir_kind == K_INTX) | (ir_kind == K_INTT);

	// SS low in the last cycle holds the machine at t = 8, ALE high and the
	// next address out, until SS goes high again.
	logic stop_req, hold, ce_s, cf_s;
	assign stop_req = ~stop & ~inrst & last_cyc & (tq == 4'd8) & ~sstep_n_i;
	assign hold     = stop ? ~sstep_n_i : stop_req;
	assign ce_s     = ce & ~hold;
	assign cf_s     = ce_fall & ~stop;

	// eN: the ce edge that starts t = N.  hN: the ce_fall edge at t = N.5.
	logic e0, e3, e4, e6, e7, e9, e12;
	logic h3, h4, h5, h7, h10, h11, h13, h14;
	assign e0  = ce_s & (tq == 4'd14);
	assign e3  = ce_s & (tq == 4'd2);
	assign e4  = ce_s & (tq == 4'd3);
	assign e6  = ce_s & (tq == 4'd5);
	assign e7  = ce_s & (tq == 4'd6);
	assign e9  = ce_s & (tq == 4'd8);
	assign e12 = ce_s & (tq == 4'd11);
	assign h3  = cf_s & (tq == 4'd3);
	assign h4  = cf_s & (tq == 4'd4);
	assign h5  = cf_s & (tq == 4'd5);
	assign h7  = cf_s & (tq == 4'd7);
	assign h10 = cf_s & (tq == 4'd10);
	assign h11 = cf_s & (tq == 4'd11);
	assign h13 = cf_s & (tq == 4'd13);
	assign h14 = cf_s & (tq == 4'd14);

	logic rst_ce;
	assign rst_ce = ce & ~reset_n_i;

	// Actions of the current cycle, gated off while in reset.
	logic c0, c1;
	assign c0 = ~inrst & ~cyc;
	assign c1 = ~inrst & cyc;

	//--------------------------------------------------------------------
	// Memories
	//--------------------------------------------------------------------

	logic [7:0] ram_q, ram_wd, ramb_q, rom_q;
	logic       ram_we;
	logic [6:0] ramb_a;
	logic       ramb_hit, ramb_hit_q;

	assign ramb_hit = SAVESTATE && (ss_mem_type == SS_MEM_CPU_RAM) && (ss_mem_addr < RAM_LIM);
	assign ramb_a   = ss_mem_addr[6:0];

	o2_bram_dp #(
		.ADDR_WIDTH (7),
		.DATA_WIDTH (8)
	) u_ram (
		.clk_i    (clk),
		.addr_a_i (ram_a),
		.wren_a_i (ram_we),
		.wdata_a_i(ram_wd),
		.q_a_o    (ram_q),
		.addr_b_i (ramb_a),
		.wren_b_i (ss_mem_wren & ramb_hit),
		.wdata_b_i(ss_mem_din),
		.q_b_o    (ramb_q)
	);

	always_ff @(posedge clk)
		ramb_hit_q <= ramb_hit;

	assign ss_mem_dout = ramb_hit_q ? ramb_q : 8'h00;

	generate
		if (ROM_SIZE > 0) begin : g_rom
			/* verilator lint_off UNUSEDSIGNAL */
			logic [7:0] rom_qb;
			/* verilator lint_on UNUSEDSIGNAL */
			o2_bram_dp #(
				.ADDR_WIDTH   (ROM_AW),
				.DATA_WIDTH   (8),
				.MEM_INIT_FILE(ROM_MIF),
				.SIM_INIT_FILE(ROM_INIT)
			) u_rom (
				.clk_i    (clk),
				.addr_a_i (fa[ROM_AW-1:0]),
				.wren_a_i (1'b0),
				.wdata_a_i(8'h00),
				.q_a_o    (rom_q),
				.addr_b_i (rom_wr_addr[ROM_AW-1:0]),
				.wren_b_i (rom_wr_en && ({2'b00, rom_wr_addr} < ROM_LIM)),
				.wdata_b_i(rom_wr_data),
				.q_b_o    (rom_qb)
			);
		end else begin : g_norom
			/* verilator lint_off UNUSEDSIGNAL */
			logic rom_wr_unused;
			assign rom_wr_unused = &{1'b0, rom_wr_addr, rom_wr_data, rom_wr_en};
			/* verilator lint_on UNUSEDSIGNAL */
			assign rom_q = 8'h00;
		end
	endgenerate

	//--------------------------------------------------------------------
	// Combinational helpers
	//--------------------------------------------------------------------

	logic [11:0] pc_inc;
	assign pc_inc = {pc[11], pc[10:0] + 11'd1};   // bit 11 only moves on JMP, CALL, RET

	logic [7:0] fetch_byte;
	assign fetch_byte = fetch_ext ? db_i : rom_q;

	logic take_x, take_t;
	assign take_x = int_smp & xie & ~in_irq;
	assign take_t = tirq_pend & tie & ~in_irq;

	logic [6:0] rn_a, ri_a, stk_lo, stk_hi, pop_lo, pop_hi;
	logic [2:0] sp_dn;
	assign rn_a   = {2'b00, bs, bs, ir[2:0]};          // bank 1 starts at 24
	assign ri_a   = {2'b00, bs, bs, 2'b00, ir[0]};
	assign sp_dn  = sp - 3'd1;
	assign stk_lo = 7'd8 + {3'b000, sp, 1'b0};
	assign stk_hi = 7'd9 + {3'b000, sp, 1'b0};
	assign pop_lo = 7'd8 + {3'b000, sp_dn, 1'b0};
	assign pop_hi = 7'd9 + {3'b000, sp_dn, 1'b0};

	// Operand forms: @R for xxxx000r, Rn for xxxx1rrr.
	logic ind;
	assign ind = is_op & (ir[3:1] == 3'b000) & (ir[7:4] != 4'h0) & (ir[7:4] != 4'h8) & (ir[7:4] != 4'h9);

	logic [7:0] opnd;
	assign opnd = ir[3] ? r1 : r2;

	logic call_op, push;
	assign call_op = is_op & (ir[4:0] == 5'b1_0100);
	assign push    = call_op | is_int;

	logic [11:0] ret_pc;
	assign ret_pc = is_int ? pc : pc_inc;

	logic mbit;
	assign mbit = mb & ~in_irq;   // interrupt code stays in the low 2K

	//--------------------------------------------------------------------
	// Address slot: what goes out with ALE this cycle
	//--------------------------------------------------------------------

	slot_e       sl_kind;
	logic [11:0] sl_addr;
	logic        sl_fetch, sl_ext, sl_movx, sl_exp;

	always_comb begin
		sl_kind = last_cyc ? SL_PC : dec.slot;
		case (sl_kind)
			SL_PCA:  sl_addr = {pc[11:8], acc};
			SL_P3A:  sl_addr = {4'h3, acc};
			default: sl_addr = pc;
		endcase
		sl_fetch = ~inrst & ((sl_kind == SL_PC) | (sl_kind == SL_PCA) | (sl_kind == SL_P3A));
		/* verilator lint_off UNSIGNED */
		sl_ext   = ea_q | ({1'b0, sl_addr} >= ROM_LIM);   // ROM-less parts fetch everything outside
		/* verilator lint_on UNSIGNED */
		sl_movx  = ~inrst & (sl_kind == SL_MOVX);
		sl_exp   = ~inrst & (sl_kind == SL_EXP);
	end

	//--------------------------------------------------------------------
	// Internal RAM traffic. First cycle: reads at 3.5 and 4.5, the write
	// address at 5.5, the write at 6. CALL pushes at 4 and 4.5 of its second
	// cycle; MOV Rn/@R,#data writes at 6 of its second cycle.
	//--------------------------------------------------------------------

	logic       wr_c0;      // instruction writes RAM in its first cycle
	logic [7:0] wd_c0;

	always_comb begin
		wr_c0 = 1'b0;
		wd_c0 = acc;
		if (is_op) begin
			casez (ir)
				8'h10, 8'h11, 8'b0001_1???: begin wr_c0 = 1'b1; wd_c0 = opnd + 8'd1; end  // INC
				8'h20, 8'h21, 8'b0010_1???: wr_c0 = 1'b1;                                 // XCH
				8'h30, 8'h31: begin wr_c0 = 1'b1; wd_c0 = {r2[7:4], acc[3:0]}; end         // XCHD
				8'hA0, 8'hA1, 8'b1010_1???: wr_c0 = 1'b1;                                 // MOV @R/Rn,A
				8'b1100_1???, 8'b1110_1???: begin wr_c0 = 1'b1; wd_c0 = r1 - 8'd1; end     // DEC Rn, DJNZ
				default: ;
			endcase
		end
	end

	always_comb begin
		ram_we = 1'b0;
		ram_wd = wd_c0;
		if (e6 & c0 & wr_c0) begin
			ram_we = 1'b1;
		end
		if (e6 & c1 & is_op & ((ir == 8'hB0) | (ir == 8'hB1) | (ir[7:3] == 5'b1011_1))) begin
			ram_we = 1'b1;
			ram_wd = imm;
		end
		if (e4 & c1 & push) begin
			ram_we = 1'b1;
			ram_wd = ret_pc[7:0];
		end
		if (h4 & c1 & push) begin
			ram_we = 1'b1;
			ram_wd = {cy, ac, f0, bs, ret_pc[11:8]};
		end
	end

	//--------------------------------------------------------------------
	// ALU and register results at t = 6
	//--------------------------------------------------------------------

	logic [7:0] src;
	logic       cin;
	logic [8:0] sum;
	logic       hc;
	assign src = dec.imm ? imm : opnd;
	assign cin = ((ir[7:4] == 4'h7) | (ir == 8'h13)) & cy;   // ADDC
	assign sum = {1'b0, acc} + {1'b0, src} + {8'd0, cin};
	assign hc  = sum[4] ^ acc[4] ^ src[4];                   // carry into bit 4

	// DA A: add 6 to a low digit over 9 or after AC, then 0x60 to a high
	// digit over 9 or after a carry.
	logic       da_lo, da_c1, da_hi;
	logic [7:0] da_1, da_2;
	assign da_lo = (acc[3:0] > 4'd9) | ac;
	assign da_c1 = da_lo & (acc > 8'hF9);
	assign da_1  = da_lo ? acc + 8'h06 : acc;
	assign da_hi = (da_1[7:4] > 4'd9) | cy | da_c1;
	assign da_2  = da_hi ? da_1 + 8'h60 : da_1;

	logic [7:0] a_nx;
	logic       a_we, cy_nx, cy_we, ac_we;

	always_comb begin
		a_nx  = acc;
		a_we  = 1'b0;
		cy_nx = cy;
		cy_we = 1'b0;
		ac_we = 1'b0;
		if (is_op & ~cyc) begin
			casez (ir)
				8'h07: begin a_we = 1'b1; a_nx = acc - 8'd1; end
				8'h17: begin a_we = 1'b1; a_nx = acc + 8'd1; end
				8'h27: begin a_we = 1'b1; a_nx = 8'h00; end
				8'h37: begin a_we = 1'b1; a_nx = ~acc; end
				8'h42: begin a_we = 1'b1; a_nx = timer; end
				8'h47: begin a_we = 1'b1; a_nx = {acc[3:0], acc[7:4]}; end
				8'h57: begin a_we = 1'b1; a_nx = da_2; cy_we = 1'b1; cy_nx = cy | da_c1 | (da_1[7:4] > 4'd9); end
				8'h67: begin a_we = 1'b1; a_nx = {cy, acc[7:1]}; cy_we = 1'b1; cy_nx = acc[0]; end
				8'h77: begin a_we = 1'b1; a_nx = {acc[0], acc[7:1]}; end
				8'h97: begin cy_we = 1'b1; cy_nx = 1'b0; end
				8'hA7: begin cy_we = 1'b1; cy_nx = ~cy; end
				8'hC7: begin a_we = 1'b1; a_nx = {cy, ac, f0, bs, 1'b1, sp}; end
				8'hE7: begin a_we = 1'b1; a_nx = {acc[6:0], acc[7]}; end
				8'hF7: begin a_we = 1'b1; a_nx = {acc[6:0], cy}; cy_we = 1'b1; cy_nx = acc[7]; end
				8'h20, 8'h21, 8'b0010_1???,                                       // XCH
				8'hF0, 8'hF1, 8'b1111_1???: begin a_we = 1'b1; a_nx = opnd; end    // MOV A,
				8'h30, 8'h31: begin a_we = 1'b1; a_nx = {acc[7:4], r2[3:0]}; end   // XCHD
				8'h40, 8'h41, 8'b0100_1???: begin a_we = 1'b1; a_nx = acc | opnd; end
				8'h50, 8'h51, 8'b0101_1???: begin a_we = 1'b1; a_nx = acc & opnd; end
				8'hD0, 8'hD1, 8'b1101_1???: begin a_we = 1'b1; a_nx = acc ^ opnd; end
				8'h60, 8'h61, 8'b0110_1???,
				8'h70, 8'h71, 8'b0111_1???: begin
					a_we = 1'b1; a_nx = sum[7:0]; cy_we = 1'b1; cy_nx = sum[8]; ac_we = 1'b1;
				end
				default: ;
			endcase
		end else if (is_op & cyc) begin
			case (ir)
				8'h03, 8'h13: begin
					a_we = 1'b1; a_nx = sum[7:0]; cy_we = 1'b1; cy_nx = sum[8]; ac_we = 1'b1;
				end
				8'h23, 8'hA3, 8'hE3: begin a_we = 1'b1; a_nx = imm; end   // MOV A,#; MOVP
				8'h43: begin a_we = 1'b1; a_nx = acc | imm; end
				8'h53: begin a_we = 1'b1; a_nx = acc & imm; end
				8'hD3: begin a_we = 1'b1; a_nx = acc ^ imm; end
				8'h08, 8'h80, 8'h81: begin a_we = 1'b1; a_nx = db_i; end  // INS, MOVX
				8'h09: begin a_we = 1'b1; a_nx = p1_i; end
				8'h0A: begin a_we = 1'b1; a_nx = p2_i; end
				8'h0C, 8'h0D, 8'h0E, 8'h0F: begin a_we = 1'b1; a_nx = {4'h0, p2_i[3:0]}; end
				default: ;
			endcase
		end
	end

	//--------------------------------------------------------------------
	// Position in the machine cycle
	//--------------------------------------------------------------------

	always_ff @(posedge clk) begin
		if (ss_load) begin
			tq   <= 4'd3;
			half <= 1'b0;
			cyc  <= 1'b0;
			stop <= 1'b0;
		end else begin
			if (ce) begin
				half <= 1'b0;
				if (inrst)
					stop <= 1'b0;
				else if (stop_req)
					stop <= 1'b1;
				else if (stop & sstep_n_i)
					stop <= 1'b0;
			end else if (ce_fall & ~stop) begin
				half <= 1'b1;
			end
			if (ce_s) begin
				tq <= (tq == 4'd14) ? 4'd0 : tq + 4'd1;
				if (tq == 4'd14)
					cyc <= ~cyc & dec.two & ~inrst;
			end
		end
	end

	// The savestate park point: just after the opcode fetch.
	assign ss_ready = SAVESTATE & (tq == 4'd3) & ~half & ~cyc & ~stop;

	//--------------------------------------------------------------------
	// Instruction register, RAM sequencing, program state
	//--------------------------------------------------------------------

	always_ff @(posedge clk) begin
		if (ss_load) begin
			pc      <= ss_st.pc;
			acc     <= ss_st.acc;
			cy      <= ss_st.cy;
			ac      <= ss_st.ac;
			f0      <= ss_st.f0;
			bs      <= ss_st.bs;
			sp      <= ss_st.sp;
			f1      <= ss_st.f1;
			mb      <= ss_st.mb;
			ir      <= ss_st.ir;
			ir_kind <= ss_st.ir_kind;
			inrst   <= ss_st.inrst;
			ea_q    <= ea_i;       // not saved: EA is strapped
			imm     <= 8'h00;
			r1      <= 8'h00;
			r2      <= 8'h00;
			ram_a   <= 7'd0;
			cond_q  <= 1'b0;
		end else if (rst_ce) begin
			inrst   <= 1'b1;
			ea_q    <= ea_i;
			ir_kind <= K_IDLE;
			pc      <= 12'h000;
			sp      <= 3'd0;
			bs      <= 1'b0;
			mb      <= 1'b0;
			f0      <= 1'b0;
			f1      <= 1'b0;
		end else begin
			// Fetch: a new opcode in the first cycle, the slot byte in the second.
			if (e3) begin
				if (inrst) begin
					inrst <= 1'b0;   // RESET went high; this cycle fetches from 0
				end else if (~cyc) begin
					ir      <= fetch_byte;
					ir_kind <= take_x ? K_INTX : take_t ? K_INTT : K_OP;
				end else begin
					imm <= fetch_byte;
				end
			end

			// RAM reads and the write address
			if (h3 & c0)
				ram_a <= (dec.slot == SL_MOVX || ind || ir == 8'hB0 || ir == 8'hB1) ? ri_a
				       : (ir == 8'h83 || ir == 8'h93) ? pop_lo : rn_a;
			if (h4 & c0) begin
				r1 <= ram_q;
				if (ind)
					ram_a <= ram_q[6:0] & RAM_MASK;
				else if (ir == 8'h83 || ir == 8'h93)
					ram_a <= pop_hi;
			end
			if (h5 & c0) begin
				r2 <= ram_q;
				if (ind)
					ram_a <= r1[6:0] & RAM_MASK;
				else
					ram_a <= rn_a;
			end
			if (h3 & c1)
				ram_a <= stk_lo;
			if (e4 & c1)
				ram_a <= stk_hi;
			if (h5 & c1)
				ram_a <= (ir[3]) ? rn_a : (r1[6:0] & RAM_MASK);

			// Conditions are taken in S3 of the first cycle.
			if (e9 & c0 & is_op & dec.jcc) begin
				casez (ir)
					8'b???1_0010: cond_q <= acc[ir[7:5]];
					8'h16: cond_q <= tflag;
					8'h26: cond_q <= ~t0_i;
					8'h36: cond_q <= t0_i;
					8'h46: cond_q <= ~t1_i;
					8'h56: cond_q <= t1_i;
					8'h76: cond_q <= f1;
					8'h86: cond_q <= ~int_n_i;
					8'h96: cond_q <= (acc != 8'h00);
					8'hB6: cond_q <= f0;
					8'hC6: cond_q <= (acc == 8'h00);
					8'hE6: cond_q <= ~cy;
					8'hF6: cond_q <= cy;
					default: cond_q <= (r1 != 8'h01);   // DJNZ
				endcase
			end

			// Results at t = 6
			if (e6 & ~inrst) begin
				if (a_we)
					acc <= a_nx;
				if (cy_we)
					cy <= cy_nx;
				if (ac_we)
					ac <= hc;
				if (~cyc) begin
					if (is_op)
						pc <= pc_inc;
					if (is_op) begin
						case (ir)
							8'h85: f0 <= 1'b0;
							8'h95: f0 <= ~f0;
							8'hA5: f1 <= 1'b0;
							8'hB5: f1 <= ~f1;
							8'hC5: bs <= 1'b0;
							8'hD5: bs <= 1'b1;
							8'hE5: mb <= 1'b0;
							8'hF5: mb <= 1'b1;
							8'hD7: begin
								cy <= acc[7];
								ac <= acc[6];
								f0 <= acc[5];
								bs <= acc[4];
								sp <= acc[2:0];
							end
							8'h83, 8'h93: sp <= sp_dn;
							default: ;
						endcase
					end
				end else begin
					if (is_int) begin
						pc <= (ir_kind == K_INTT) ? 12'h007 : 12'h003;
						sp <= sp + 3'd1;
					end else if (call_op) begin
						pc <= {mbit, ir[7:5], imm};
						sp <= sp + 3'd1;
					end else if (ir[4:0] == 5'b0_0100) begin   // JMP
						pc <= {mbit, ir[7:5], imm};
					end else if (dec.jcc) begin
						pc <= cond_q ? {pc[11:8], imm} : pc_inc;
					end else if (ir == 8'hB3) begin             // JMPP
						pc <= {pc[11:8], imm};
					end else if (ir == 8'h83 || ir == 8'h93) begin
						pc <= {r2[3:0], r1};
						if (ir == 8'h93) begin
							cy <= r2[7];
							ac <= r2[6];
							f0 <= r2[5];
							bs <= r2[4];
						end
					end else if (dec.imm) begin
						pc <= pc_inc;
					end
				end
			end
		end
	end

	//--------------------------------------------------------------------
	// Timer, event counter, interrupts, T0 clock
	//--------------------------------------------------------------------

	always_ff @(posedge clk) begin
		if (ss_load) begin
			t0_en     <= ss_st.t0_en;
			xie       <= ss_st.xie;
			in_irq    <= ss_st.in_irq;
			timer     <= ss_st.timer;
			presc     <= ss_st.presc;
			run       <= ss_st.run;
			cmode     <= ss_st.cmode;
			tflag     <= ss_st.tflag;
			tirq_pend <= ss_st.tirq_pend;
			tie       <= ss_st.tie;
			t1_s4     <= t1_i;
			t1_smp    <= t1_i;     // no T1 edge on release
			int_smp   <= 1'b0;
			t0_clk  <= 1'b0;
		end else if (rst_ce) begin
			run       <= 1'b0;
			tflag     <= 1'b0;
			tirq_pend <= 1'b0;
			tie       <= 1'b0;
			xie       <= 1'b0;
			in_irq    <= 1'b0;
			t0_en     <= 1'b0;
		end else begin
			// State clock on T0: high from 1.5 t to 2.5 t of each state.
			if (cf_s) begin
				if (tq == 4'd1 || tq == 4'd4 || tq == 4'd7 || tq == 4'd10 || tq == 4'd13)
					t0_clk <= 1'b1;
				else if (tq == 4'd2 || tq == 4'd5 || tq == 4'd8 || tq == 4'd11 || tq == 4'd14)
					t0_clk <= 1'b0;
			end

			if (h10)
				int_smp <= ~int_n_i;

			if (e3 & c0) begin
				if (take_x) begin
					in_irq <= 1'b1;
				end else if (take_t) begin
					in_irq    <= 1'b1;
					tirq_pend <= 1'b0;
				end
			end

			if (e6 & c0 & is_op & (ir == 8'h62))
				timer <= acc;

			if (e9 & c0 & is_op & (ir == 8'h16))
				tflag <= 1'b0;

			// S4: prescaler, T1 sample and the count. A T1 fall counts one
			// cycle after the S4 that first sees it low.
			if (e12) begin
				presc  <= presc + 5'd1;
				t1_s4  <= t1_i;
				t1_smp <= t1_s4;
				if (run & ((~cmode & (presc == 5'd31)) | (cmode & t1_smp & ~t1_s4))) begin
					timer <= timer + 8'd1;
					if (timer == 8'hFF) begin
						tflag <= 1'b1;
						if (tie)
							tirq_pend <= 1'b1;
					end
				end
				if (c0 & is_op) begin
					case (ir)
						8'h05: xie <= 1'b1;
						8'h15: xie <= 1'b0;
						8'h25: tie <= 1'b1;
						8'h35: begin tie <= 1'b0; tirq_pend <= 1'b0; end
						8'h75: t0_en <= 1'b1;
						default: ;
					endcase
				end
			end

			// End of S5 of the first cycle
			if (e0 & c0 & is_op) begin
				case (ir)
					8'h45: begin run <= 1'b1; cmode <= 1'b1; end
					8'h55: begin run <= 1'b1; cmode <= 1'b0; presc <= 5'd0; end
					8'h65: run <= 1'b0;
					8'h93: in_irq <= 1'b0;   // RETR re-arms as its second cycle starts
					default: ;
				endcase
			end
		end
	end

	assign t0_o  = t0_clk;
	assign t0_oe = t0_en;

	//--------------------------------------------------------------------
	// Strobes and the address slot
	//--------------------------------------------------------------------

	always_ff @(posedge clk) begin
		if (ss_load) begin
			ale_q      <= 1'b0;
			psen_q     <= 1'b1;
			rd_q       <= 1'b1;
			wr_q       <= 1'b1;
			prog_q     <= 1'b1;
			fa         <= 12'h000;
			fetch_ext  <= 1'b0;
			slot_fetch <= 1'b0;
		end else begin
			if (e7)
				ale_q <= 1'b1;
			if (h10)
				ale_q <= 1'b0;

			if (h7) begin
				fa         <= sl_addr;
				fetch_ext  <= sl_ext;
				slot_fetch <= sl_fetch;
			end

			if (inrst | rst_ce) begin
				psen_q <= 1'b1;
				rd_q   <= 1'b1;
				wr_q   <= 1'b1;
				prog_q <= 1'b1;
			end else begin
				if (e3)
					psen_q <= 1'b1;
				if (e12 & slot_fetch & fetch_ext)
					psen_q <= 1'b0;
				if (e6) begin
					rd_q   <= 1'b1;
					wr_q   <= 1'b1;
					prog_q <= 1'b1;
				end
				if (h10 & c0 & sl_exp)
					prog_q <= 1'b0;
				if (h13 & c0 & dec.rd)
					rd_q <= 1'b0;
				if (h13 & c0 & dec.wr)
					wr_q <= 1'b0;
			end
		end
	end

	assign ale_o    = ale_q;
	assign psen_n_o = psen_q;
	assign rd_n_o   = rd_q;
	assign wr_n_o   = wr_q;
	assign prog_o   = prog_q;

	//--------------------------------------------------------------------
	// Ports: BUS, P1, P2
	//--------------------------------------------------------------------

	// Effective port 2 drive: the latch, with P20-P23 replaced while they
	// carry an address or an 8243 code.
	logic [7:0] p2_eff;
	assign p2_eff = {p2_lat[7:4], p2l_ovr ? p2l_val : p2_lat[3:0]};

	logic [7:0] p_new;   // next latch value for OUTL, ANL, ORL
	always_comb begin
		case (ir)
			8'h39:   p_new = acc;
			8'h3A:   p_new = acc;
			8'h89:   p_new = p1_lat | imm;
			8'h8A:   p_new = p2_lat | imm;
			8'h99:   p_new = p1_lat & imm;
			8'h9A:   p_new = p2_lat & imm;
			8'h88:   p_new = bus_lat | imm;
			8'h98:   p_new = bus_lat & imm;
			default: p_new = acc;
		endcase
	end

	logic p1_wr, p2_wr, bus_wr;   // latch writes this edge
	assign p1_wr  = ((e0 & c0 & (ir == 8'h39)) | (e12 & c1 & ((ir == 8'h89) | (ir == 8'h99)))) & is_op;
	assign p2_wr  = ((e0 & c0 & (ir == 8'h3A)) | (e12 & c1 & ((ir == 8'h8A) | (ir == 8'h9A)))) & is_op;
	assign bus_wr = e12 & c1 & is_op & ((ir == 8'h88) | (ir == 8'h98));

	logic [3:0] p2l_code;   // 8243 code: 00 read, 01 write, 10 OR, 11 AND; then the port
	assign p2l_code = {ir[7], ir[4], ir[1:0]};

	always_ff @(posedge clk) begin
		if (ss_load) begin
			p1_lat  <= ss_st.p1_lat;
			p2_lat  <= ss_st.p2_lat;
			bus_lat <= ss_st.bus_lat;
			bus_drv <= ss_st.bus_drv;
			p2l_ovr <= 1'b0;
			p2l_val <= 4'h0;
			addr_ph <= 1'b0;
			addr_q  <= 8'h00;
			wdat_ph <= 1'b0;
			wdat_q  <= 8'h00;
			p1_pu   <= 8'h00;
			p2_pu   <= 8'h00;
			p1_pc   <= 2'd0;
			p2_pc   <= 2'd0;
		end else if (rst_ce) begin
			p1_lat  <= 8'hFF;
			p2_lat  <= 8'hFF;
			bus_drv <= 1'b0;
			p2l_ovr <= 1'b0;
			addr_ph <= 1'b0;
			wdat_ph <= 1'b0;
			p1_pu   <= 8'h00;
			p2_pu   <= 8'h00;
			p1_pc   <= 2'd0;
			p2_pc   <= 2'd0;
		end else begin
			// The strong pull-up stays on for three t after a 0 to 1 change.
			if (ce) begin
				if (p1_pc != 2'd0)
					p1_pc <= p1_pc - 2'd1;
				if (p1_pc == 2'd1)
					p1_pu <= 8'h00;
				if (p2_pc != 2'd0)
					p2_pc <= p2_pc - 2'd1;
				if (p2_pc == 2'd1)
					p2_pu <= 8'h00;
			end

			if (e3)
				p2l_ovr <= 1'b0;   // address off P20-P23 after the fetch

			// Address slot
			if (h7 & sl_fetch & sl_ext) begin
				addr_ph <= 1'b1;
				addr_q  <= sl_addr[7:0];
				bus_drv <= 1'b0;   // an outside fetch loses the OUTL latch
				p2l_ovr <= 1'b1;
				p2l_val <= sl_addr[11:8];
				p2_pu   <= {4'h0, ~p2_eff[3:0] & sl_addr[11:8]};
				p2_pc   <= 2'd3;
			end
			if (h7 & c0 & sl_movx) begin
				addr_ph <= 1'b1;
				addr_q  <= r1;
				bus_drv <= 1'b0;   // MOVX loses the OUTL latch
			end
			if (h7 & c0 & sl_exp) begin
				p2l_ovr <= 1'b1;
				p2l_val <= p2l_code;
				p2_pu   <= {4'h0, ~p2_eff[3:0] & p2l_code};
				p2_pc   <= 2'd3;
			end
			if (h11)
				addr_ph <= 1'b0;

			// 8243 read: P20-P23 let go as PROG falls, for the 8243 to drive.
			if (h10 & c0 & sl_exp & (ir[7:4] == 4'h0)) begin
				p2l_ovr     <= 1'b0;
				p2_lat[3:0] <= 4'hF;
			end

			// Single step: hold the next address on BUS and P20-P23.
			if (ce & stop_req) begin
				addr_ph <= 1'b1;
				addr_q  <= fa[7:0];
				bus_drv <= 1'b0;
				p2l_ovr <= 1'b1;
				p2l_val <= fa[11:8];
			end

			// S5 of the first cycle: write data, BUS latch, 8243 write data
			if (h14 & c0 & is_op) begin
				if (ir == 8'h90 || ir == 8'h91) begin
					wdat_ph <= 1'b1;
					wdat_q  <= acc;
				end
				if (ir == 8'h02) begin
					bus_lat <= acc;
					bus_drv <= 1'b1;
				end
				if (dec.slot == SL_EXP && ir[7:4] != 4'h0) begin
					p2l_ovr     <= 1'b0;
					p2_lat[3:0] <= acc[3:0];
					p2_pu       <= {4'h0, ~p2_eff[3:0] & acc[3:0]};
					p2_pc       <= 2'd3;
				end
			end
			if (e7 & c1)
				wdat_ph <= 1'b0;

			if (p1_wr) begin
				p1_lat <= p_new;
				p1_pu  <= ~p1_lat & p_new;
				p1_pc  <= 2'd3;
			end
			if (p2_wr) begin
				p2_lat <= p_new;
				p2_pu  <= ~p2_eff & {p_new[7:4], p2l_ovr ? p2l_val : p_new[3:0]};
				p2_pc  <= 2'd3;
			end
			if (bus_wr) begin
				bus_lat <= p_new;
				bus_drv <= 1'b1;
			end
		end
	end

	assign db_oe = addr_ph | wdat_ph | bus_drv;
	assign db_o  = addr_ph ? addr_q : wdat_ph ? wdat_q : bus_lat;
	assign p1_o  = p1_lat;
	assign p1_oe = ~p1_lat | p1_pu;
	assign p2_o  = p2_eff;
	assign p2_oe = ~p2_eff | p2_pu;

	//--------------------------------------------------------------------
	// Savestate words: the state from SS_BASE up, low bits first
	//--------------------------------------------------------------------

	always_comb begin
		ss_live           = '0;
		ss_live.pc        = pc;
		ss_live.acc       = acc;
		ss_live.cy        = cy;
		ss_live.ac        = ac;
		ss_live.f0        = f0;
		ss_live.bs        = bs;
		ss_live.sp        = sp;
		ss_live.f1        = f1;
		ss_live.mb        = mb;
		ss_live.ir        = ir;
		ss_live.ir_kind   = ir_kind;
		ss_live.inrst     = inrst;
		ss_live.t0_en     = t0_en;
		ss_live.xie       = xie;
		ss_live.in_irq    = in_irq;
		ss_live.timer     = timer;
		ss_live.presc     = presc;
		ss_live.run       = run;
		ss_live.cmode     = cmode;
		ss_live.tflag     = tflag;
		ss_live.tirq_pend = tirq_pend;
		ss_live.tie       = tie;
		ss_live.p1_lat    = p1_lat;
		ss_live.p2_lat    = p2_lat;
		ss_live.bus_lat   = bus_lat;
		ss_live.bus_drv   = bus_drv;
	end

	// Power-on: in reset, ports high.
	function automatic mcs48_state_t ss_default();
		ss_default         = '0;
		ss_default.ir_kind = K_IDLE;
		ss_default.inrst   = 1'b1;
		ss_default.p1_lat  = 8'hFF;
		ss_default.p2_lat  = 8'hFF;
	endfunction

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (MCS48_SS_BITS),
		.DEFAULT   (MCS48_SS_BITS'(ss_default())),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk(clk), .ss_din(ss_din), .ss_addr(ss_addr), .ss_wren(ss_wren), .ss_rst(ss_rst),
		.ss_dout(ss_dout), .live(ss_live), .saved(ss_st), .load(ss_load)
	);

endmodule

`default_nettype wire
