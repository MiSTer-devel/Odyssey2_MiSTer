// Copyright (c) 2026 Jamie Blanks

// Z80 CPU core shared by z80.sv (Zilog pins) and nsc800.sv (National pins).
//
// Every instruction is a run of machine cycles. The opcode fetch is step 0;
// the decoder names each later step's cycle, its address and how many
// internal T states follow it. Pins move on the CLK edges of each T state:
//
//            T1    T2    T3    T4         MR/MW: T1 T2 [Tw] T3 [Tx..]
//   CLK    _/‾\_/‾\_/‾\_/‾\_/‾\          IO:    T1 T2 Tw* [Tw] T3
//   A      =X==PC=====X==I,R=====X       INTA:  T1 T2 Tw* Tw* [Tw] T3 T4
//   M1     ‾\_________/‾‾‾‾‾‾‾‾‾‾        internal cycles: Tx only
//   MREQ   ‾‾‾\_______/‾‾\___/‾‾‾
//   RD     ‾‾‾\_______/‾‾‾‾‾‾‾‾‾‾
//   RFSH   ‾‾‾‾‾‾‾‾‾‾‾\_________/‾
//
// A step's results are committed on the fall of its last T state, so a
// park between instructions leaves no half-done work. Data reads land on
// the fall of T3 (rise of T3 for opcodes and vectors). INT, NMI and BUSRQ
// are sampled on the rise that opens the last T state; WAIT on falls.
//
// NSC = 1 gives the NSC800: 8-bit R, RSTA-C with the interrupt control
// register at port BBh, power save, and the multiplexed AD bus with ALE
// and S0/S1/IO-M status. RD, WR, RFSH, BUSAK (BACK), A15-A8 and the D/AD
// bus share ports; each chip's own strobes have their own.

module z80_core #(
	parameter bit     NSC       = 1'b0,
	parameter integer SS_BASE   = 384,
	parameter bit     SAVESTATE = 1'b1         // 0: no savestate words
) (
	input  logic        clk,
	input  logic        ce_r,           // CLK rising edge
	input  logic        ce_f,           // CLK falling edge

	input  logic        reset_n_i,
	input  logic        wait_n_i,
	input  logic        busrq_n_i,
	input  logic        int_n_i,
	input  logic        nmi_n_i,
	input  logic        rsta_n_i,
	input  logic        rstb_n_i,
	input  logic        rstc_n_i,
	input  logic        ps_n_i,
	input  logic [7:0]  d_i,            // D0-D7, or AD0-AD7 on the NSC800

	output logic [15:0] a_o,
	output logic        a_oe,
	output logic [7:0]  d_o,
	output logic        d_oe,
	output logic        rd_n_o,
	output logic        wr_n_o,
	output logic        ctl_oe,         // RD, WR (and MREQ, IORQ on the Z80)
	output logic        rfsh_n_o,
	output logic        busak_n_o,

	output logic        mreq_n_o,       // Z80 only
	output logic        iorq_n_o,
	output logic        m1_n_o,
	output logic        halt_n_o,

	output logic        ale_o,          // NSC800 only
	output logic        s0_o,
	output logic        s1_o,
	output logic        io_m_o,
	output logic        io_m_oe,
	output logic        inta_n_o,

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout,
	output logic        ss_ready
);
	import z80_pkg::*;

	// Sequencer states. S_END sits between machine cycles.
	localparam logic [3:0] S_RESET = 4'd0, S_END = 4'd1, S_T1 = 4'd2, S_T2 = 4'd3,
	                       S_TWA = 4'd4, S_TWB = 4'd5, S_TW = 4'd6, S_T3 = 4'd7,
	                       S_T4 = 4'd8, S_TX = 4'd9, S_BUS = 4'd10, S_PS = 4'd11;

	// Machine cycle kinds
	localparam logic [3:0] K_M1 = 4'd0,     // opcode fetch
	                       K_M1H = 4'd1,    // fetch while halted, data ignored
	                       K_M1N = 4'd2,    // NMI or RSTA-C restart, data ignored
	                       K_INTA = 4'd3,   // interrupt acknowledge
	                       K_INTQ = 4'd4,   // NSC800 mode 1: acknowledge without INTA
	                       K_MR = 4'd5, K_MW = 4'd6, K_IOR = 4'd7, K_IOW = 4'd8,
	                       K_INT = 4'd9,    // internal, no bus activity
	                       K_IAR = 4'd10;   // NSC800 mode 0: operand byte read under INTA

	// What starts after the current instruction
	localparam logic [2:0] N_FETCH = 3'd0, N_NMI = 3'd1, N_INT = 3'd2,
	                       N_RSTA = 3'd3, N_RSTB = 3'd4, N_RSTC = 3'd5;

	// Interrupt response being run as an instruction
	localparam logic [1:0] IK_NONE = 2'd0, IK_IM0 = 2'd1, IK_RST = 2'd2, IK_IM2 = 2'd3;

	// Opcode pages
	/* verilator lint_off UNUSEDPARAM */
	localparam logic [1:0] G_MAIN = 2'd0, G_CB = 2'd1, G_ED = 2'd2;
	/* verilator lint_on UNUSEDPARAM */

	// Step cycle types, address and write data selects
	localparam logic [2:0] CY_NONE = 3'd0, CY_MR = 3'd1, CY_MW = 3'd2, CY_IOR = 3'd3,
	                       CY_IOW = 3'd4, CY_INT = 3'd5;
	localparam logic [3:0] A_HOLD = 4'd0, A_PC = 4'd1, A_HL = 4'd2, A_BC = 4'd3, A_DE = 4'd4,
	                       A_SPD = 4'd5, A_SPI = 4'd6, A_SP = 4'd7, A_SP1 = 4'd8,
	                       A_WZ = 4'd9, A_WZI = 4'd10, A_PORT = 4'd11;
	localparam logic [3:0] W_A = 4'd0, W_RY = 4'd1, W_RZ = 4'd2, W_PCH = 4'd3, W_PCL = 4'd4,
	                       W_RPH = 4'd5, W_RPL = 4'd6, W_R2H = 4'd7, W_R2L = 4'd8, W_T = 4'd9;

	// Instruction classes. Bit 6 set: ED-page block, I/R and interrupt classes.
	localparam logic [6:0]
		C_NOP = 7'd0, C_EXAF = 7'd1, C_DJNZ = 7'd2, C_JR = 7'd3, C_JRCC = 7'd4,
		C_LDRPNN = 7'd5, C_ADDHL = 7'd6, C_LDBCA = 7'd7, C_LDABC = 7'd8, C_LDNNHL = 7'd9,
		C_LDHLNN = 7'd10, C_LDNNA = 7'd11, C_LDANN = 7'd12, C_INCRP = 7'd13, C_DECRP = 7'd14,
		C_INCR = 7'd15, C_DECR = 7'd16, C_INCM = 7'd17, C_DECM = 7'd18, C_LDRN = 7'd19,
		C_LDMN = 7'd20, C_ROTA = 7'd21, C_DAA = 7'd22, C_CPL = 7'd23, C_SCF = 7'd24,
		C_CCF = 7'd25, C_LDRR = 7'd26, C_LDRM = 7'd27, C_LDMR = 7'd28, C_HALT = 7'd29,
		C_ALUR = 7'd30, C_ALUM = 7'd31, C_ALUN = 7'd32, C_RETCC = 7'd33, C_POP = 7'd34,
		C_RET = 7'd35, C_EXX = 7'd36, C_JPHL = 7'd37, C_LDSPHL = 7'd38, C_JPCC = 7'd39,
		C_JP = 7'd40, C_OUTNA = 7'd41, C_INAN = 7'd42, C_EXSPHL = 7'd43, C_EXDEHL = 7'd44,
		C_DI = 7'd45, C_EI = 7'd46, C_CALLCC = 7'd47, C_PUSH = 7'd48, C_CALL = 7'd49,
		C_RST = 7'd50, C_PFX = 7'd51, C_CBR = 7'd52, C_CBM = 7'd53, C_BITM = 7'd54,
		C_CBX = 7'd55, C_INRC = 7'd56, C_OUTCR = 7'd57, C_SBCHL = 7'd58, C_ADCHL = 7'd59,
		C_LDNNRP = 7'd60, C_LDRPNN2 = 7'd61, C_NEG = 7'd62, C_RETN = 7'd63, C_IM = 7'd64,
		C_LDIA = 7'd65, C_LDRA = 7'd66, C_LDAI = 7'd67, C_LDAR = 7'd68, C_RRD = 7'd69,
		C_RLD = 7'd70, C_LDI = 7'd71, C_CPI = 7'd72, C_INI = 7'd73, C_OUTI = 7'd74,
		C_EDNOP = 7'd75, C_RSTI = 7'd76, C_IM2 = 7'd77;

	// ---------------------------------------------------------------
	// State
	// ---------------------------------------------------------------

	logic [7:0]  rA, rF, rB, rC, rD, rE, rH, rL;
	logic [7:0]  xA, xF, xB, xC, xD, xE, xH, xL;      // alternate set
	logic [15:0] rIX, rIY, rSP, rPC, rWZ;
	logic [7:0]  rI, rR, rQ;
	logic        iff1, iff2, halt;
	logic [1:0]  im;
	logic [3:0]  icr;
	logic        nmi_pend, nmi_prev;

	logic [7:0]  ir, tmp, dl;
	logic [1:0]  grp, xy, ik;
	logic [7:0]  ivec;
	logic [2:0]  mstep;
	logic        pfx;               // a prefix was fetched, the next cycle is its opcode
	logic        instr_done;        // the next cycle starts a new instruction
	logic [2:0]  next_kind;
	logic        ps_pend;
	logic        fw;                // flags were written earlier in this instruction
	logic [6:0]  cls;

	logic [3:0]  st, cyc;
	logic [2:0]  xcnt;              // Tx states still to come
	logic        last_t;            // this T state ends the cycle
	logic        wait_q;
	logic        bus_pend;          // release the bus after this cycle
	logic        bus_hi;            // BUSRQ seen high while released

	// Pin registers, held as "asserted" so all-zero is the reset state
	logic [15:0] pa;
	logic [7:0]  pd;
	logic        a_drv, c_flt, p_doe;
	logic        p_mreq, p_iorq, p_rd, p_wr, p_m1, p_rfsh, p_busak, p_inta;
	logic        p_ale, p_s0, p_s1, p_iom, p_iom_drv;

	// ---------------------------------------------------------------
	// Operand views
	// ---------------------------------------------------------------

	wire [1:0]  x = ir[7:6];
	wire [2:0]  y = ir[5:3];
	wire [2:0]  z = ir[2:0];
	wire [1:0]  p = ir[5:4];
	wire        q = ir[3];
	wire        idx = (xy != 2'd0);

	wire [15:0] rHL = {rH, rL};
	wire [15:0] rBC = {rB, rC};
	wire [15:0] rDE = {rD, rE};
	wire [15:0] hlx = (xy == 2'd1) ? rIX : (xy == 2'd2) ? rIY : rHL;

	// Registers by field: B C D E H L - A. rsx swaps in IXH/IXL or IYH/IYL.
	logic [7:0][7:0]  rsx, rsn;
	logic [3:0][15:0] rps, rp2s;
	assign rsx  = {rA, 8'h00, hlx[7:0], hlx[15:8], rE, rD, rC, rB};
	assign rsn  = {rA, 8'h00, rL, rH, rE, rD, rC, rB};
	assign rps  = {rSP, hlx, rDE, rBC};
	assign rp2s = {rA, rF, hlx, rDE, rBC};

	wire m1t = (cyc == K_M1) || (cyc == K_M1H) || (cyc == K_M1N) ||
	           (cyc == K_INTA) || (cyc == K_INTQ);
	wire ackt = (cyc == K_INTA) || (cyc == K_INTQ);
	wire iot  = (cyc == K_IOR) || (cyc == K_IOW);

	// Byte read by this step, valid on its commit
	wire [7:0] rdata = (st == S_T3) ? d_i : dl;

	/* verilator lint_off UNUSEDSIGNAL */
	function automatic logic cond(input logic [2:0] c, input logic [7:0] f);
		case (c[2:1])
			2'd0:    cond = f[6] ^ ~c[0];
			2'd1:    cond = f[0] ^ ~c[0];
			2'd2:    cond = f[2] ^ ~c[0];
			default: cond = f[7] ^ ~c[0];
		endcase
	endfunction

	/* verilator lint_on UNUSEDSIGNAL */

	wire cc    = cond(y, rF);
	wire cc_jr = cond({1'b0, y[1:0]}, rF);
	wire rep   = ir[4];
	wire bc_nz = (rBC != 16'd0);

	// ---------------------------------------------------------------
	// Arithmetic
	// ---------------------------------------------------------------

	/* verilator lint_off UNUSEDSIGNAL */
	// {flags, result}: ADD ADC SUB SBC AND XOR OR CP
	function automatic logic [15:0] alu8(input logic [2:0] op, input logic [7:0] a,
	                                     input logic [7:0] b, input logic cf);
		logic [8:0] s;
		logic [4:0] h;
		logic [7:0] r, f;
		logic       sub, cy, v;
		sub = (op == 3'd2) || (op == 3'd3) || (op == 3'd7);
		cy  = cf & op[0] & ~op[2];
		if (sub) begin
			s = {1'b0, a} - {1'b0, b} - {8'd0, cy};
			h = {1'b0, a[3:0]} - {1'b0, b[3:0]} - {4'd0, cy};
			v = (a[7] ^ b[7]) & (a[7] ^ s[7]);
		end else begin
			s = {1'b0, a} + {1'b0, b} + {8'd0, cy};
			h = {1'b0, a[3:0]} + {1'b0, b[3:0]} + {4'd0, cy};
			v = ~(a[7] ^ b[7]) & (a[7] ^ s[7]);
		end
		case (op)
			3'd4:    r = a & b;
			3'd5:    r = a ^ b;
			3'd6:    r = a | b;
			default: r = s[7:0];
		endcase
		if (op[2] && op != 3'd7)
			f = {r[7], r == 8'd0, r[5], op == 3'd4, r[3], ~^r, 1'b0, 1'b0};
		else if (op == 3'd7)
			f = {r[7], r == 8'd0, b[5], h[4], b[3], v, 1'b1, s[8]};
		else
			f = {r[7], r == 8'd0, r[5], h[4], r[3], v, sub, s[8]};
		alu8 = {f, r};
	endfunction

	function automatic logic [15:0] incdec8(input logic dec, input logic [7:0] a, input logic cf);
		logic [7:0] r;
		r = dec ? a - 8'd1 : a + 8'd1;
		incdec8 = {r[7], r == 8'd0, r[5], dec ? (a[3:0] == 4'h0) : (a[3:0] == 4'hF), r[3],
		           dec ? (a == 8'h80) : (a == 8'h7F), dec, cf, r};
	endfunction

	// {carry, result}: RLC RRC RL RR SLA SRA SLL SRL
	function automatic logic [8:0] shift8(input logic [2:0] op, input logic [7:0] v, input logic cf);
		case (op)
			3'd0:    shift8 = {v[7], v[6:0], v[7]};
			3'd1:    shift8 = {v[0], v[0], v[7:1]};
			3'd2:    shift8 = {v[7], v[6:0], cf};
			3'd3:    shift8 = {v[0], cf, v[7:1]};
			3'd4:    shift8 = {v[7], v[6:0], 1'b0};
			3'd5:    shift8 = {v[0], v[7], v[7:1]};
			3'd6:    shift8 = {v[7], v[6:0], 1'b1};
			default: shift8 = {v[0], 1'b0, v[7:1]};
		endcase
	endfunction

	function automatic logic [15:0] daa8(input logic [7:0] a, input logic [7:0] f);
		logic [7:0] corr, r;
		logic       c, h;
		corr = 8'h00;
		c    = f[0];
		if (f[4] || a[3:0] > 4'd9)
			corr[3:0] = 4'h6;
		if (f[0] || a > 8'h99) begin
			corr[7:4] = 4'h6;
			c = 1'b1;
		end
		r = f[1] ? a - corr : a + corr;
		h = f[1] ? (f[4] & (a[3:0] < 4'd6)) : (a[3:0] > 4'd9);
		daa8 = {r[7], r == 8'd0, r[5], h, r[3], ~^r, f[1], c, r};
	endfunction

	/* verilator lint_on UNUSEDSIGNAL */

	// Flags for anything whose S, Z, Y, X and parity come from one byte
	function automatic logic [7:0] szp(input logic [7:0] v, input logic pv, input logic cf);
		szp = {v[7], v == 8'd0, v[5], 1'b0, v[3], pv, 1'b0, cf};
	endfunction

	logic [2:0]  alu_op;
	logic [7:0]  alu_a, alu_b, alu_r, alu_f;
	logic [7:0]  id_in, id_r, id_f;
	logic [7:0]  cb_in, cb_r, cb_f, cb_bitf;
	logic        cb_c;
	logic [7:0]  ra_r, ra_f;
	logic        ra_c;
	logic [7:0]  daa_r, daa_f;

	always_comb begin
		alu_op = y;
		alu_a  = rA;
		alu_b  = (mstep == 3'd0) ? rsx[z] : rdata;
		if (cls == C_NEG) begin
			alu_op = 3'd2;
			alu_a  = 8'h00;
			alu_b  = rA;
		end else if (cls == C_CPI) begin
			alu_op = 3'd7;
		end
		{alu_f, alu_r} = alu8(alu_op, alu_a, alu_b, rF[0]);

		id_in = (mstep == 3'd0) ? rsx[y] : rdata;
		{id_f, id_r} = incdec8(ir[0], id_in, rF[0]);

		// CB page: shifts, BIT, RES, SET
		cb_in = (mstep == 3'd0) ? rsn[z] : rdata;
		{cb_c, cb_r} = shift8(y, cb_in, rF[0]);
		cb_f = szp(cb_r, ~^cb_r, cb_c);
		if (x == 2'd2)
			cb_r = cb_in & ~(8'h01 << y);
		else if (x == 2'd3)
			cb_r = cb_in | (8'h01 << y);
		// BIT takes Y and X from the operand, or from W for a memory operand
		cb_bitf = {(y == 3'd7) & cb_in[7], ~cb_in[y], 1'b0, 1'b1, 1'b0, ~cb_in[y], 1'b0, rF[0]};
		if (mstep == 3'd0) begin
			cb_bitf[5] = cb_in[5];
			cb_bitf[3] = cb_in[3];
		end else begin
			cb_bitf[5] = rWZ[13];
			cb_bitf[3] = rWZ[11];
		end

		// RLCA RRCA RLA RRA
		{ra_c, ra_r} = shift8({1'b0, y[1:0]}, rA, rF[0]);
		ra_f = {rF[7:6], ra_r[5], 1'b0, ra_r[3], rF[2], 1'b0, ra_c};

		{daa_f, daa_r} = daa8(rA, rF);
	end

	// 16-bit arithmetic on HL (or IX, IY) and a register pair
	/* verilator lint_off UNUSEDSIGNAL */
	wire [15:0] rp_v  = rps[p];
	wire [16:0] add16 = {1'b0, hlx} + {1'b0, rp_v};
	wire [12:0] add12 = {1'b0, hlx[11:0]} + {1'b0, rp_v[11:0]};
	wire [16:0] adc16 = {1'b0, rHL} + {1'b0, rp_v} + {16'd0, rF[0]};
	wire [12:0] adc12 = {1'b0, rHL[11:0]} + {1'b0, rp_v[11:0]} + {12'd0, rF[0]};
	wire [16:0] sbc16 = {1'b0, rHL} - {1'b0, rp_v} - {16'd0, rF[0]};
	wire [12:0] sbc12 = {1'b0, rHL[11:0]} - {1'b0, rp_v[11:0]} - {12'd0, rF[0]};
	/* verilator lint_on UNUSEDSIGNAL */

	// ---------------------------------------------------------------
	// Decoder
	// ---------------------------------------------------------------

	always_comb begin
		cls = C_NOP;
		if (ik == IK_RST) begin
			cls = C_RSTI;
		end else if (ik == IK_IM2) begin
			cls = C_IM2;
		end else if (grp == G_CB) begin
			if (idx)                        cls = C_CBX;
			else if (z != 3'd6)             cls = C_CBR;
			else if (x == 2'd1)             cls = C_BITM;
			else                            cls = C_CBM;
		end else if (grp == G_ED) begin
			if (x == 2'd1) begin
				case (z)
					3'd0: cls = C_INRC;
					3'd1: cls = C_OUTCR;
					3'd2: cls = q ? C_ADCHL : C_SBCHL;
					3'd3: cls = q ? C_LDRPNN2 : C_LDNNRP;
					3'd4: cls = C_NEG;
					3'd5: cls = C_RETN;
					3'd6: cls = C_IM;
					default: begin
						case (y)
							3'd0:    cls = C_LDIA;
							3'd1:    cls = C_LDRA;
							3'd2:    cls = C_LDAI;
							3'd3:    cls = C_LDAR;
							3'd4:    cls = C_RRD;
							3'd5:    cls = C_RLD;
							default: cls = C_EDNOP;
						endcase
					end
				endcase
			end else begin
				if (x == 2'd2 && y[2] && !z[2]) begin
					case (z[1:0])
						2'd0:    cls = C_LDI;
						2'd1:    cls = C_CPI;
						2'd2:    cls = C_INI;
						default: cls = C_OUTI;
					endcase
				end else
					cls = C_EDNOP;
			end
		end else begin
			case (x)
				2'd0: case (z)
					3'd0: case (y)
						3'd0:    cls = C_NOP;
						3'd1:    cls = C_EXAF;
						3'd2:    cls = C_DJNZ;
						3'd3:    cls = C_JR;
						default: cls = C_JRCC;
					endcase
					3'd1: cls = q ? C_ADDHL : C_LDRPNN;
					3'd2: case (y)
						3'd0, 3'd2: cls = C_LDBCA;
						3'd1, 3'd3: cls = C_LDABC;
						3'd4:       cls = C_LDNNHL;
						3'd5:       cls = C_LDHLNN;
						3'd6:       cls = C_LDNNA;
						default:    cls = C_LDANN;
					endcase
					3'd3: cls = q ? C_DECRP : C_INCRP;
					3'd4: cls = (y == 3'd6) ? C_INCM : C_INCR;
					3'd5: cls = (y == 3'd6) ? C_DECM : C_DECR;
					3'd6: cls = (y == 3'd6) ? C_LDMN : C_LDRN;
					default: case (y)
						3'd4:    cls = C_DAA;
						3'd5:    cls = C_CPL;
						3'd6:    cls = C_SCF;
						3'd7:    cls = C_CCF;
						default: cls = C_ROTA;
					endcase
				endcase
				2'd1: begin
					if (y == 3'd6 && z == 3'd6) cls = C_HALT;
					else if (z == 3'd6)         cls = C_LDRM;
					else if (y == 3'd6)         cls = C_LDMR;
					else                        cls = C_LDRR;
				end
				2'd2: cls = (z == 3'd6) ? C_ALUM : C_ALUR;
				default: case (z)
					3'd0: cls = C_RETCC;
					3'd1: begin
						if (!q)              cls = C_POP;
						else case (p)
							2'd0:    cls = C_RET;
							2'd1:    cls = C_EXX;
							2'd2:    cls = C_JPHL;
							default: cls = C_LDSPHL;
						endcase
					end
					3'd2: cls = C_JPCC;
					3'd3: case (y)
						3'd0:    cls = C_JP;
						3'd1:    cls = C_PFX;
						3'd2:    cls = C_OUTNA;
						3'd3:    cls = C_INAN;
						3'd4:    cls = C_EXSPHL;
						3'd5:    cls = C_EXDEHL;
						3'd6:    cls = C_DI;
						default: cls = C_EI;
					endcase
					3'd4: cls = C_CALLCC;
					3'd5: cls = !q ? C_PUSH : (p == 2'd0) ? C_CALL : C_PFX;
					3'd6: cls = C_ALUN;
					default: cls = C_RST;
				endcase
			endcase
		end
	end

	// Per-step cycle: kind, address, extra T states, write data, last step
	typedef struct packed {
		logic [2:0] cyc;
		logic [3:0] asel;
		logic [2:0] ext;
		logic [3:0] wsel;
		logic       last;
	} ustep_t;

	ustep_t     u;
	logic [2:0] u_ext0;
	logic       u_pfx;

	function automatic logic [14:0] stp(input logic [2:0] c, input logic [3:0] a, input logic [2:0] e,
	                                    input logic [3:0] w, input logic l);
		stp = {c, a, e, w, l};
	endfunction

	always_comb begin
		u      = stp(CY_NONE, A_HOLD, 3'd0, W_A, 1'b0);
		u_ext0 = 3'd0;
		u_pfx  = 1'b0;
		if (!cls[6]) begin
			case (cls)
				C_INCRP, C_DECRP, C_LDSPHL: begin u_ext0 = 3'd2; u.last = 1'b1; end
				C_PFX: u_pfx = !(ir == 8'hCB && idx);
				C_DJNZ: case (mstep)
					3'd0:    u_ext0 = 3'd1;
					3'd1:    u = stp(CY_MR, A_PC, 3'd0, W_A, rB == 8'd0);
					default: u = stp(CY_INT, A_HOLD, 3'd5, W_A, 1'b1);
				endcase
				C_JR, C_JRCC: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_MR, A_PC, 3'd0, W_A, (cls == C_JRCC) && !cc_jr);
					default: u = stp(CY_INT, A_HOLD, 3'd5, W_A, 1'b1);
				endcase
				C_LDRPNN, C_JP, C_JPCC: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_MR, A_PC, 3'd0, W_A, 1'b0);
					default: u = stp(CY_MR, A_PC, 3'd0, W_A, 1'b1);
				endcase
				C_ADDHL: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_INT, A_HOLD, 3'd4, W_A, 1'b0);
					default: u = stp(CY_INT, A_HOLD, 3'd3, W_A, 1'b1);
				endcase
				C_LDBCA: if (mstep != 3'd0) u = stp(CY_MW, ir[4] ? A_DE : A_BC, 3'd0, W_A, 1'b1);
				C_LDABC: if (mstep != 3'd0) u = stp(CY_MR, ir[4] ? A_DE : A_BC, 3'd0, W_A, 1'b1);
				C_LDNNHL, C_LDHLNN, C_LDNNA, C_LDANN: case (mstep)
					3'd0: ;
					3'd1, 3'd2: u = stp(CY_MR, A_PC, 3'd0, W_A, 1'b0);
					3'd3: case (cls)
						C_LDNNHL: u = stp(CY_MW, A_WZI, 3'd0, W_RPL, 1'b0);
						C_LDHLNN: u = stp(CY_MR, A_WZI, 3'd0, W_A, 1'b0);
						C_LDNNA:  u = stp(CY_MW, A_WZI, 3'd0, W_A, 1'b1);
						default:  u = stp(CY_MR, A_WZI, 3'd0, W_A, 1'b1);
					endcase
					default: u = stp((cls == C_LDNNHL) ? CY_MW : CY_MR, A_WZ, 3'd0, W_RPH, 1'b1);
				endcase
				C_INCM, C_DECM: begin
					if (!idx) case (mstep)
						3'd0:    ;
						3'd1:    u = stp(CY_MR, A_HL, 3'd1, W_A, 1'b0);
						default: u = stp(CY_MW, A_HL, 3'd0, W_T, 1'b1);
					endcase else case (mstep)
						3'd0:    ;
						3'd1:    u = stp(CY_MR, A_PC, 3'd0, W_A, 1'b0);
						3'd2:    u = stp(CY_INT, A_HOLD, 3'd5, W_A, 1'b0);
						3'd3:    u = stp(CY_MR, A_WZ, 3'd1, W_A, 1'b0);
						default: u = stp(CY_MW, A_WZ, 3'd0, W_T, 1'b1);
					endcase
				end
				C_LDRN, C_ALUN: if (mstep != 3'd0) u = stp(CY_MR, A_PC, 3'd0, W_A, 1'b1);
				C_LDMN: begin
					if (!idx) case (mstep)
						3'd0:    ;
						3'd1:    u = stp(CY_MR, A_PC, 3'd0, W_A, 1'b0);
						default: u = stp(CY_MW, A_HL, 3'd0, W_T, 1'b1);
					endcase else case (mstep)
						3'd0:    ;
						3'd1:    u = stp(CY_MR, A_PC, 3'd0, W_A, 1'b0);
						3'd2:    u = stp(CY_MR, A_PC, 3'd2, W_A, 1'b0);
						default: u = stp(CY_MW, A_WZ, 3'd0, W_T, 1'b1);
					endcase
				end
				C_LDRM, C_LDMR, C_ALUM: begin
					if (!idx) begin
						if (mstep != 3'd0)
							u = stp((cls == C_LDMR) ? CY_MW : CY_MR, A_HL, 3'd0, W_RZ, 1'b1);
					end else case (mstep)
						3'd0:    ;
						3'd1:    u = stp(CY_MR, A_PC, 3'd0, W_A, 1'b0);
						3'd2:    u = stp(CY_INT, A_HOLD, 3'd5, W_A, 1'b0);
						default: u = stp((cls == C_LDMR) ? CY_MW : CY_MR, A_WZ, 3'd0, W_RZ, 1'b1);
					endcase
				end
				C_RETCC, C_RET, C_POP: case (mstep)
					3'd0: begin
						u_ext0 = (cls == C_RETCC) ? 3'd1 : 3'd0;
						u.last = (cls == C_RETCC) && !cc;
					end
					3'd1:    u = stp(CY_MR, A_SPI, 3'd0, W_A, 1'b0);
					default: u = stp(CY_MR, A_SPI, 3'd0, W_A, 1'b1);
				endcase
				C_OUTNA, C_INAN: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_MR, A_PC, 3'd0, W_A, 1'b0);
					default: u = stp((cls == C_OUTNA) ? CY_IOW : CY_IOR, A_PORT, 3'd0, W_A, 1'b1);
				endcase
				C_EXSPHL: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_MR, A_SP, 3'd0, W_A, 1'b0);
					3'd2:    u = stp(CY_MR, A_SP1, 3'd1, W_A, 1'b0);
					3'd3:    u = stp(CY_MW, A_SP1, 3'd0, W_RPH, 1'b0);
					default: u = stp(CY_MW, A_SP, 3'd2, W_RPL, 1'b1);
				endcase
				C_CALL, C_CALLCC: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_MR, A_PC, 3'd0, W_A, 1'b0);
					3'd2:    u = stp(CY_MR, A_PC, (cls == C_CALL || cc) ? 3'd1 : 3'd0, W_A,
					             (cls == C_CALLCC) && !cc);
					3'd3:    u = stp(CY_MW, A_SPD, 3'd0, W_PCH, 1'b0);
					default: u = stp(CY_MW, A_SPD, 3'd0, W_PCL, 1'b1);
				endcase
				C_PUSH: case (mstep)
					3'd0:    u_ext0 = 3'd1;
					3'd1:    u = stp(CY_MW, A_SPD, 3'd0, W_R2H, 1'b0);
					default: u = stp(CY_MW, A_SPD, 3'd0, W_R2L, 1'b1);
				endcase
				C_RST: case (mstep)
					3'd0:    u_ext0 = 3'd1;
					3'd1:    u = stp(CY_MW, A_SPD, 3'd0, W_PCH, 1'b0);
					default: u = stp(CY_MW, A_SPD, 3'd0, W_PCL, 1'b1);
				endcase
				C_CBM: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_MR, A_HL, 3'd1, W_A, 1'b0);
					default: u = stp(CY_MW, A_HL, 3'd0, W_T, 1'b1);
				endcase
				C_BITM: if (mstep != 3'd0) u = stp(CY_MR, A_HL, 3'd1, W_A, 1'b1);
				C_CBX: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_MR, A_PC, 3'd0, W_A, 1'b0);
					3'd2:    u = stp(CY_MR, A_PC, 3'd2, W_A, 1'b0);
					3'd3:    u = stp(CY_MR, A_WZ, 3'd1, W_A, x == 2'd1);
					default: u = stp(CY_MW, A_WZ, 3'd0, W_T, 1'b1);
				endcase
				C_INRC:  if (mstep != 3'd0) u = stp(CY_IOR, A_BC, 3'd0, W_A, 1'b1);
				C_OUTCR: if (mstep != 3'd0) u = stp(CY_IOW, A_BC, 3'd0, W_RY, 1'b1);
				C_SBCHL, C_ADCHL: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_INT, A_HOLD, 3'd4, W_A, 1'b0);
					default: u = stp(CY_INT, A_HOLD, 3'd3, W_A, 1'b1);
				endcase
				C_LDNNRP, C_LDRPNN2: case (mstep)
					3'd0:       ;
					3'd1, 3'd2: u = stp(CY_MR, A_PC, 3'd0, W_A, 1'b0);
					3'd3:       u = stp((cls == C_LDNNRP) ? CY_MW : CY_MR, A_WZI, 3'd0, W_RPL, 1'b0);
					default:    u = stp((cls == C_LDNNRP) ? CY_MW : CY_MR, A_WZ, 3'd0, W_RPH, 1'b1);
				endcase
				C_RETN: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_MR, A_SPI, 3'd0, W_A, 1'b0);
					default: u = stp(CY_MR, A_SPI, 3'd0, W_A, 1'b1);
				endcase
				default: u.last = 1'b1;
			endcase
		end else begin
			case (cls)
				C_LDIA, C_LDRA, C_LDAI, C_LDAR: begin u_ext0 = 3'd1; u.last = 1'b1; end
				C_RRD, C_RLD: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_MR, A_HL, 3'd0, W_A, 1'b0);
					3'd2:    u = stp(CY_INT, A_HOLD, 3'd4, W_A, 1'b0);
					default: u = stp(CY_MW, A_HL, 3'd0, W_T, 1'b1);
				endcase
				C_LDI: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_MR, A_HL, 3'd0, W_A, 1'b0);
					3'd2:    u = stp(CY_MW, A_DE, 3'd2, W_T, !(rep && bc_nz));
					default: u = stp(CY_INT, A_HOLD, 3'd5, W_A, 1'b1);
				endcase
				C_CPI: case (mstep)
					3'd0:    ;
					3'd1:    u = stp(CY_MR, A_HL, 3'd0, W_A, 1'b0);
					3'd2:    u = stp(CY_INT, A_HOLD, 3'd5, W_A, !(rep && bc_nz && !rF[6]));
					default: u = stp(CY_INT, A_HOLD, 3'd5, W_A, 1'b1);
				endcase
				C_INI: case (mstep)
					3'd0:    u_ext0 = 3'd1;
					3'd1:    u = stp(CY_IOR, A_BC, 3'd0, W_A, 1'b0);
					3'd2:    u = stp(CY_MW, A_HL, 3'd0, W_T, !(rep && rB != 8'd0));
					default: u = stp(CY_INT, A_HOLD, 3'd5, W_A, 1'b1);
				endcase
				C_OUTI: case (mstep)
					3'd0:    u_ext0 = 3'd1;
					3'd1:    u = stp(CY_MR, A_HL, 3'd0, W_A, 1'b0);
					3'd2:    u = stp(CY_IOW, A_BC, 3'd0, W_T, !(rep && rB != 8'd0));
					default: u = stp(CY_INT, A_HOLD, 3'd5, W_A, 1'b1);
				endcase
				C_RSTI: case (mstep)
					3'd0:    u_ext0 = 3'd1;
					3'd1:    u = stp(CY_MW, A_SPD, 3'd0, W_PCH, 1'b0);
					default: u = stp(CY_MW, A_SPD, 3'd0, W_PCL, 1'b1);
				endcase
				C_IM2: case (mstep)
					3'd0:    u_ext0 = 3'd1;
					3'd1:    u = stp(CY_MW, A_SPD, 3'd0, W_PCH, 1'b0);
					3'd2:    u = stp(CY_MW, A_SPD, 3'd0, W_PCL, 1'b0);
					3'd3:    u = stp(CY_MR, A_WZI, 3'd0, W_A, 1'b0);
					default: u = stp(CY_MR, A_WZ, 3'd0, W_A, 1'b1);
				endcase
				default: u.last = 1'b1;
			endcase
		end
	end

	wire instr_end = u.last && !u_pfx;

	// Data for a write cycle
	logic [7:0] wdata;
	always_comb begin
		case (u.wsel)
			W_RY:    wdata = rsn[y];
			W_RZ:    wdata = rsn[z];
			W_PCH:   wdata = rPC[15:8];
			W_PCL:   wdata = rPC[7:0];
			W_RPH:   wdata = rps[p][15:8];
			W_RPL:   wdata = rps[p][7:0];
			W_R2H:   wdata = rp2s[p][15:8];
			W_R2L:   wdata = rp2s[p][7:0];
			W_T:     wdata = tmp;
			default: wdata = rA;
		endcase
	end

	// ---------------------------------------------------------------
	// Sequencer
	// ---------------------------------------------------------------

	// What the next cycle start runs
	logic [3:0]  nb_kind, nb_asel;
	logic [15:0] nb_addr;
	logic [2:0]  nb_ext;
	logic        nb_new, nb_pcinc;
	logic [1:0]  nb_ik;
	logic [7:0]  nb_vec;

	// An NSC800 mode 0 response reads every instruction byte from the device
	wire im0_dev = NSC && (ik == IK_IM0);

	always_comb begin
		nb_kind  = K_INT;
		nb_asel  = A_HOLD;
		nb_addr  = pa;
		nb_ext   = 3'd0;
		nb_new   = 1'b0;
		nb_pcinc = 1'b0;
		nb_ik    = IK_NONE;
		nb_vec   = 8'h00;
		if (instr_done || st == S_RESET) begin
			nb_new  = 1'b1;
			nb_addr = rPC;
			case (next_kind)
				N_NMI:  begin nb_kind = K_M1N; nb_ik = IK_RST; nb_vec = 8'h66; end
				N_RSTA: begin nb_kind = K_M1N; nb_ik = IK_RST; nb_vec = 8'h3C; end
				N_RSTB: begin nb_kind = K_M1N; nb_ik = IK_RST; nb_vec = 8'h34; end
				N_RSTC: begin nb_kind = K_M1N; nb_ik = IK_RST; nb_vec = 8'h2C; end
				N_INT: case (im)
					2'd1:    begin nb_kind = NSC ? K_INTQ : K_INTA; nb_ik = IK_RST; nb_vec = 8'h38; end
					2'd2:    begin nb_kind = K_INTA; nb_ik = IK_IM2; end
					default: begin nb_kind = K_INTA; nb_ik = IK_IM0; end
				endcase
				default: begin
					nb_kind  = halt ? K_M1H : K_M1;
					nb_pcinc = !halt;
				end
			endcase
		end else if (pfx) begin
			nb_kind  = im0_dev ? K_INTA : K_M1;
			nb_addr  = rPC;
			nb_pcinc = !im0_dev;
		end else begin
			nb_asel = u.asel;
			nb_ext  = u.ext;
			case (u.cyc)
				CY_MR:   nb_kind = K_MR;
				CY_MW:   nb_kind = K_MW;
				CY_IOR:  nb_kind = K_IOR;
				CY_IOW:  nb_kind = K_IOW;
				default: nb_kind = K_INT;
			endcase
			case (u.asel)
				A_PC:        nb_addr = rPC;
				A_HL:        nb_addr = rHL;
				A_BC:        nb_addr = rBC;
				A_DE:        nb_addr = rDE;
				A_SPD:       nb_addr = rSP - 16'd1;
				A_SPI, A_SP: nb_addr = rSP;
				A_SP1:       nb_addr = rSP + 16'd1;
				A_WZ, A_WZI: nb_addr = rWZ;
				A_PORT:      nb_addr = {rA, rWZ[7:0]};
				default:     nb_addr = pa;
			endcase
			// The interrupting device supplies the operand bytes; PC stays put
			if (im0_dev && u.cyc == CY_MR && u.asel == A_PC) begin
				nb_kind = K_IAR;
				nb_asel = A_HOLD;
			end
		end
	end

	logic [3:0] st_nx;
	logic [2:0] xcnt_nx;
	logic       last_nx, begin_now, busrel_now, ps_go;

	always_comb begin
		st_nx      = st;
		xcnt_nx    = xcnt;
		last_nx    = 1'b0;
		begin_now  = 1'b0;
		busrel_now = 1'b0;
		ps_go      = NSC && nb_new && ps_pend && !(st == S_BUS && ps_n_i);
		case (st)
			S_RESET: begin_now = 1'b1;
			S_END:   if (bus_pend) busrel_now = 1'b1; else begin_now = 1'b1;
			S_BUS:   if (bus_hi) begin_now = 1'b1;
			S_PS:    if (ps_n_i) st_nx = S_T1;
			S_T1:    st_nx = S_T2;
			S_T2:    st_nx = (ackt || iot) ? S_TWA : (wait_q ? S_TW : S_T3);
			S_TWA:   st_nx = ackt ? S_TWB : (wait_q ? S_TW : S_T3);
			S_TWB,
			S_TW:    st_nx = wait_q ? S_TW : S_T3;
			S_T3:    if (m1t) st_nx = S_T4; else begin st_nx = S_TX; xcnt_nx = xcnt - 3'd1; end
			S_T4:    begin st_nx = S_TX; xcnt_nx = xcnt - 3'd1; end
			S_TX:    begin st_nx = S_TX; xcnt_nx = xcnt - 3'd1; end
			default: ;
		endcase
		if (begin_now) begin
			if (nb_kind == K_INT) begin
				st_nx   = S_TX;
				xcnt_nx = nb_ext - 3'd1;
			end else begin
				st_nx   = ps_go ? S_PS : S_T1;
				xcnt_nx = nb_ext;
			end
		end
		if (st_nx == S_T3 && st != S_T3)
			last_nx = !m1t && (xcnt == 3'd0);
		if (st_nx == S_T4) begin
			xcnt_nx = u_ext0;
			last_nx = (u_ext0 == 3'd0);
		end
		if (st_nx == S_TX)
			last_nx = (xcnt_nx == 3'd0);
		if (busrel_now)
			st_nx = S_BUS;
	end

	// Interrupt choice at the last T state of an instruction
	wire dec_now = ce_r && reset_n_i && last_nx && instr_end;
	wire blk     = (cls == C_EI) || (cls == C_DI);
	logic [2:0] dec_kind;
	always_comb begin
		dec_kind = N_FETCH;
		if (busrq_n_i) begin
			if (nmi_pend)
				dec_kind = N_NMI;
			else if (iff1 && !blk) begin
				if (NSC && !rsta_n_i && icr[3])           dec_kind = N_RSTA;
				else if (NSC && !rstb_n_i && icr[2])      dec_kind = N_RSTB;
				else if (NSC && !rstc_n_i && icr[1])      dec_kind = N_RSTC;
				else if (!int_n_i && (!NSC || icr[0]))    dec_kind = N_INT;
			end
		end
	end

	wire commit   = ce_f && last_t;
	wire t3_rise  = ce_r && reset_n_i && (st_nx == S_T3) && (st != S_T3);
	wire maskable = (next_kind >= N_INT);

	// ---------------------------------------------------------------
	// Commit: next register values at the end of a step
	// ---------------------------------------------------------------

	logic [7:0]  nA, nF, nB, nC, nD, nE, nH, nL, nxA, nxF, nxB, nxC, nxD, nxE, nxH, nxL;
	logic [15:0] nIX, nIY, nSP, nPC, nWZ;
	logic [7:0]  nI, nR, nT, nIR, nQ;
	logic        nIFF1, nIFF2, nHalt, f_we;
	logic [1:0]  nIM, nGrp, nXy;
	logic [3:0]  nIcr;

	// One byte or register-pair write per commit, by opcode field
	logic        w8_en, w8_sx, w16_en, w16_af;
	logic [2:0]  w8_f;
	logic [7:0]  w8_v;
	logic [1:0]  w16_p, w16_be;
	logic [15:0] w16_v;

	logic [15:0] dsp;       // HL, IX or IY plus the displacement just read
	logic [8:0]  io_k;
	logic [7:0]  io_b, io_l, rld_a, rld_t;
	/* verilator lint_off UNUSEDSIGNAL */
	logic [7:0]  ldi_n, cpi_n, xyv;
	/* verilator lint_on UNUSEDSIGNAL */
	logic        cpi_h;

	always_comb begin
		{nA, nF, nB, nC, nD, nE, nH, nL}         = {rA, rF, rB, rC, rD, rE, rH, rL};
		{nxA, nxF, nxB, nxC, nxD, nxE, nxH, nxL} = {xA, xF, xB, xC, xD, xE, xH, xL};
		{nIX, nIY, nSP, nPC, nWZ}                = {rIX, rIY, rSP, rPC, rWZ};
		{nI, nR, nT, nIR, nQ}                    = {rI, rR, tmp, ir, rQ};
		{nIFF1, nIFF2, nHalt, nIM}               = {iff1, iff2, halt, im};
		{nGrp, nXy, nIcr}                        = {grp, xy, icr};
		f_we   = 1'b0;
		w8_en  = 1'b0;
		w8_sx  = 1'b0;
		w8_f   = y;
		w8_v   = rdata;
		w16_en = 1'b0;
		w16_af = 1'b0;
		w16_p  = p;
		w16_be = 2'b11;
		w16_v  = {rdata, rdata};

		dsp   = hlx + {{8{rdata[7]}}, rdata};
		io_b  = rB - 8'd1;
		io_l  = ir[3] ? rL - 8'd1 : rL + 8'd1;
		io_k  = (cls == C_OUTI) ? {1'b0, rdata} + {1'b0, io_l}
		                        : {1'b0, rdata} + {1'b0, ir[3] ? rC - 8'd1 : rC + 8'd1};
		ldi_n = rA + rdata;
		cpi_h = alu_f[4];
		cpi_n = alu_r - {7'd0, cpi_h};
		xyv   = (rQ ^ rF) | rA;
		rld_a = (cls == C_RLD) ? {rA[7:4], rdata[7:4]} : {rA[7:4], rdata[3:0]};
		rld_t = (cls == C_RLD) ? {rdata[3:0], rA[3:0]} : {rA[3:0], rdata[7:4]};

		if (!cls[6]) begin
			case (cls)
				C_EXAF: begin
					{nA, nF}   = {xA, xF};
					{nxA, nxF} = {rA, rF};
				end
				C_EXX: begin
					{nB, nC, nD, nE, nH, nL}       = {xB, xC, xD, xE, xH, xL};
					{nxB, nxC, nxD, nxE, nxH, nxL} = {rB, rC, rD, rE, rH, rL};
				end
				C_EXDEHL: {nD, nE, nH, nL} = {rH, rL, rD, rE};
				C_LDRR: begin w8_en = 1'b1; w8_sx = 1'b1; w8_v = rsx[z]; end
				C_INCR, C_DECR: begin
					w8_en = 1'b1; w8_sx = 1'b1; w8_v = id_r;
					nF = id_f; f_we = 1'b1;
				end
				C_ROTA: begin nA = ra_r; nF = ra_f; f_we = 1'b1; end
				C_DAA:  begin nA = daa_r; nF = daa_f; f_we = 1'b1; end
				C_CPL: begin
					nA = ~rA;
					nF = {rF[7:6], ~rA[5], 1'b1, ~rA[3], rF[2], 1'b1, rF[0]};
					f_we = 1'b1;
				end
				C_SCF: begin nF = {rF[7:6], xyv[5], 1'b0, xyv[3], rF[2], 1'b0, 1'b1}; f_we = 1'b1; end
				C_CCF: begin nF = {rF[7:6], xyv[5], rF[0], xyv[3], rF[2], 1'b0, ~rF[0]}; f_we = 1'b1; end
				C_ALUR: begin
					if (y != 3'd7) nA = alu_r;
					nF = alu_f; f_we = 1'b1;
				end
				C_JPHL:   nPC = hlx;
				C_LDSPHL: nSP = hlx;
				C_DI:     {nIFF1, nIFF2} = 2'b00;
				C_EI:     {nIFF1, nIFF2} = 2'b11;
				C_HALT:   nHalt = 1'b1;
				C_INCRP:  begin w16_en = 1'b1; w16_v = rp_v + 16'd1; end
				C_DECRP:  begin w16_en = 1'b1; w16_v = rp_v - 16'd1; end
				C_PFX: case (ir)
					8'hCB:   nGrp = G_CB;
					8'hED:   begin nGrp = G_ED; nXy = 2'd0; end
					8'hDD:   nXy = 2'd1;
					default: nXy = 2'd2;
				endcase
				C_CBR: begin
					if (x == 2'd1) begin
						nF = cb_bitf; f_we = 1'b1;
					end else begin
						w8_en = 1'b1; w8_v = cb_r; w8_f = z;
						if (x == 2'd0) begin nF = cb_f; f_we = 1'b1; end
					end
				end
				C_DJNZ: case (mstep)
					3'd0:    nB = rB - 8'd1;
					3'd1:    nT = rdata;
					default: begin nPC = rPC + {{8{tmp[7]}}, tmp}; nWZ = nPC; end
				endcase
				C_JR, C_JRCC: case (mstep)
					3'd1:    nT = rdata;
					3'd2:    begin nPC = rPC + {{8{tmp[7]}}, tmp}; nWZ = nPC; end
					default: ;
				endcase
				C_LDRPNN: if (mstep != 3'd0) begin
					w16_en = 1'b1;
					w16_be = (mstep == 3'd1) ? 2'b01 : 2'b10;
				end
				C_ADDHL: if (mstep == 3'd2) begin
					w16_en = 1'b1; w16_p = 2'd2; w16_v = add16[15:0];
					nF = {rF[7:6], add16[13], add12[12], add16[11], rF[2], 1'b0, add16[16]};
					f_we = 1'b1;
					nWZ = hlx + 16'd1;
				end
				C_LDBCA: if (mstep == 3'd1)
					nWZ = {rA, (ir[4] ? rE : rC) + 8'd1};
				C_LDABC: if (mstep == 3'd1) begin
					nA  = rdata;
					nWZ = (ir[4] ? rDE : rBC) + 16'd1;
				end
				C_LDNNHL, C_LDHLNN, C_LDNNA, C_LDANN: case (mstep)
					3'd1: nWZ[7:0]  = rdata;
					3'd2: nWZ[15:8] = rdata;
					3'd3: case (cls)
						C_LDHLNN: begin w8_en = 1'b1; w8_sx = 1'b1; w8_f = 3'd5; end
						C_LDNNA:  nWZ[15:8] = rA;
						C_LDANN:  nA = rdata;
						default:  ;
					endcase
					3'd4: if (cls == C_LDHLNN) begin w8_en = 1'b1; w8_sx = 1'b1; w8_f = 3'd4; end
					default: ;
				endcase
				C_INCM, C_DECM: begin
					if (idx && mstep == 3'd1)
						nWZ = dsp;
					if (mstep == (idx ? 3'd3 : 3'd1)) begin
						nT = id_r; nF = id_f; f_we = 1'b1;
					end
				end
				C_LDRN: if (mstep == 3'd1) begin w8_en = 1'b1; w8_sx = 1'b1; end
				C_LDMN: begin
					if (idx && mstep == 3'd1) nWZ = dsp;
					if (mstep == (idx ? 3'd2 : 3'd1)) nT = rdata;
				end
				C_LDRM, C_LDMR, C_ALUM: begin
					if (idx && mstep == 3'd1) nWZ = dsp;
					if (mstep == (idx ? 3'd3 : 3'd1)) begin
						if (cls == C_LDRM) w8_en = 1'b1;
						if (cls == C_ALUM) begin
							if (y != 3'd7) nA = alu_r;
							nF = alu_f; f_we = 1'b1;
						end
					end
				end
				C_ALUN: if (mstep == 3'd1) begin
					if (y != 3'd7) nA = alu_r;
					nF = alu_f; f_we = 1'b1;
				end
				C_RETCC, C_RET: case (mstep)
					3'd1:    nWZ[7:0] = rdata;
					3'd2:    begin nPC = {rdata, rWZ[7:0]}; nWZ = nPC; end
					default: ;
				endcase
				C_RETN: case (mstep)
					3'd0:    nIFF1 = iff2;
					3'd1:    nWZ[7:0] = rdata;
					default: begin nPC = {rdata, rWZ[7:0]}; nWZ = nPC; end
				endcase
				C_POP: if (mstep != 3'd0) begin
					w16_en = 1'b1; w16_af = 1'b1;
					w16_be = (mstep == 3'd1) ? 2'b01 : 2'b10;
				end
				C_JP, C_JPCC, C_CALL, C_CALLCC: case (mstep)
					3'd1: nWZ[7:0] = rdata;
					3'd2: begin
						nWZ[15:8] = rdata;
						if ((cls == C_JP) || (cls == C_JPCC && cc))
							nPC = {rdata, rWZ[7:0]};
					end
					3'd4: nPC = rWZ;
					default: ;
				endcase
				C_OUTNA: case (mstep)
					3'd1:    nWZ[7:0] = rdata;
					3'd2:    nWZ = {rA, rWZ[7:0] + 8'd1};
					default: ;
				endcase
				C_INAN: case (mstep)
					3'd1:    nWZ[7:0] = rdata;
					3'd2:    begin nA = rdata; nWZ = {rA, rWZ[7:0]} + 16'd1; end
					default: ;
				endcase
				C_EXSPHL: case (mstep)
					3'd1: nWZ[7:0]  = rdata;
					3'd2: nWZ[15:8] = rdata;
					3'd4: begin w16_en = 1'b1; w16_p = 2'd2; w16_v = rWZ; end
					default: ;
				endcase
				C_RST: if (mstep == 3'd2) begin nPC = {10'd0, y, 3'd0}; nWZ = nPC; end
				C_CBM: if (mstep == 3'd1) begin
					nT = cb_r;
					if (x == 2'd0) begin nF = cb_f; f_we = 1'b1; end
				end
				C_BITM: if (mstep == 3'd1) begin nF = cb_bitf; f_we = 1'b1; end
				C_CBX: case (mstep)
					3'd1: nWZ = dsp;
					3'd2: nIR = rdata;
					3'd3: begin
						if (x == 2'd1) begin
							nF = cb_bitf; f_we = 1'b1;
						end else begin
							nT = cb_r;
							if (x == 2'd0) begin nF = cb_f; f_we = 1'b1; end
							if (z != 3'd6) begin w8_en = 1'b1; w8_f = z; w8_v = cb_r; end
						end
					end
					default: ;
				endcase
				C_INRC: if (mstep == 3'd1) begin
					if (y != 3'd6) w8_en = 1'b1;
					nF = szp(rdata, ~^rdata, rF[0]); f_we = 1'b1;
					nWZ = rBC + 16'd1;
				end
				C_OUTCR: if (mstep == 3'd1) nWZ = rBC + 16'd1;
				C_SBCHL, C_ADCHL: if (mstep == 3'd2) begin
					w16_en = 1'b1; w16_p = 2'd2;
					if (cls == C_ADCHL) begin
						w16_v = adc16[15:0];
						nF = {adc16[15], adc16[15:0] == 16'd0, adc16[13], adc12[12], adc16[11],
						      ~(rHL[15] ^ rp_v[15]) & (rHL[15] ^ adc16[15]), 1'b0, adc16[16]};
					end else begin
						w16_v = sbc16[15:0];
						nF = {sbc16[15], sbc16[15:0] == 16'd0, sbc16[13], sbc12[12], sbc16[11],
						      (rHL[15] ^ rp_v[15]) & (rHL[15] ^ sbc16[15]), 1'b1, sbc16[16]};
					end
					f_we = 1'b1;
					nWZ = rHL + 16'd1;
				end
				C_LDNNRP, C_LDRPNN2: case (mstep)
					3'd1: nWZ[7:0]  = rdata;
					3'd2: nWZ[15:8] = rdata;
					3'd3, 3'd4: if (cls == C_LDRPNN2) begin
						w16_en = 1'b1;
						w16_be = (mstep == 3'd3) ? 2'b01 : 2'b10;
					end
					default: ;
				endcase
				C_NEG: begin nA = alu_r; nF = alu_f; f_we = 1'b1; end
				default: ;
			endcase
		end else begin
			case (cls)
				C_IM:   nIM = y[1] ? (y[0] ? 2'd2 : 2'd1) : 2'd0;
				C_LDIA: nI = rA;
				C_LDRA: nR = rA;
				C_LDAI, C_LDAR: begin
					nA = (cls == C_LDAI) ? rI : rR;
					// An interrupt taken right after this leaves P/V clear
					nF = szp(nA, iff2 & ~(!NSC && maskable && instr_end), rF[0]);
					f_we = 1'b1;
				end
				C_RRD, C_RLD: if (mstep == 3'd1) begin
					nA = rld_a; nT = rld_t;
					nF = szp(rld_a, ~^rld_a, rF[0]); f_we = 1'b1;
					nWZ = rHL + 16'd1;
				end
				C_LDI: case (mstep)
					3'd1: begin
						nT = rdata;
						{nB, nC} = rBC - 16'd1;
						{nH, nL} = ir[3] ? rHL - 16'd1 : rHL + 16'd1;
						nF = {rF[7:6], ldi_n[1], 1'b0, ldi_n[3], rBC != 16'd1, 1'b0, rF[0]};
						f_we = 1'b1;
					end
					3'd2: {nD, nE} = ir[3] ? rDE - 16'd1 : rDE + 16'd1;
					3'd3: begin nPC = rPC - 16'd2; nWZ = rPC - 16'd1; end
					default: ;
				endcase
				C_CPI: case (mstep)
					3'd1: begin
						{nB, nC} = rBC - 16'd1;
						{nH, nL} = ir[3] ? rHL - 16'd1 : rHL + 16'd1;
						nWZ = ir[3] ? rWZ - 16'd1 : rWZ + 16'd1;
						nF = {alu_f[7:6], cpi_n[1], cpi_h, cpi_n[3], rBC != 16'd1, 1'b1, rF[0]};
						f_we = 1'b1;
					end
					3'd3: begin nPC = rPC - 16'd2; nWZ = rPC - 16'd1; end
					default: ;
				endcase
				C_INI, C_OUTI: case (mstep)
					3'd1: begin
						nT = rdata;
						nB = io_b;
						if (cls == C_INI)
							nWZ = ir[3] ? rBC - 16'd1 : rBC + 16'd1;
						else begin
							nWZ = ir[3] ? {io_b, rC} - 16'd1 : {io_b, rC} + 16'd1;
							{nH, nL} = ir[3] ? rHL - 16'd1 : rHL + 16'd1;
						end
						nF = {io_b[7], io_b == 8'd0, io_b[5], io_k[8], io_b[3],
						      ~^((io_k[7:0] & 8'h07) ^ io_b), rdata[7], io_k[8]};
						f_we = 1'b1;
					end
					3'd2: if (cls == C_INI) {nH, nL} = ir[3] ? rHL - 16'd1 : rHL + 16'd1;
					3'd3: nPC = rPC - 16'd2;
					default: ;
				endcase
				C_RSTI: if (mstep == 3'd2) begin nPC = {8'h00, ivec}; nWZ = nPC; end
				C_IM2: case (mstep)
					3'd2: nWZ = {rI, tmp};
					3'd3: nT = rdata;
					3'd4: begin nPC = {rdata, tmp}; nWZ = nPC; end
					default: ;
				endcase
				default: ;
			endcase
		end

		if (w16_en) begin
			case (w16_p)
				2'd0: begin
					if (w16_be[1]) nB = w16_v[15:8];
					if (w16_be[0]) nC = w16_v[7:0];
				end
				2'd1: begin
					if (w16_be[1]) nD = w16_v[15:8];
					if (w16_be[0]) nE = w16_v[7:0];
				end
				2'd2: begin
					if (xy == 2'd1) begin
						if (w16_be[1]) nIX[15:8] = w16_v[15:8];
						if (w16_be[0]) nIX[7:0]  = w16_v[7:0];
					end else if (xy == 2'd2) begin
						if (w16_be[1]) nIY[15:8] = w16_v[15:8];
						if (w16_be[0]) nIY[7:0]  = w16_v[7:0];
					end else begin
						if (w16_be[1]) nH = w16_v[15:8];
						if (w16_be[0]) nL = w16_v[7:0];
					end
				end
				default: begin
					if (w16_af) begin
						if (w16_be[1]) nA = w16_v[15:8];
						if (w16_be[0]) nF = w16_v[7:0];
					end else begin
						if (w16_be[1]) nSP[15:8] = w16_v[15:8];
						if (w16_be[0]) nSP[7:0]  = w16_v[7:0];
					end
				end
			endcase
		end

		if (w8_en) begin
			case (w8_f)
				3'd0: nB = w8_v;
				3'd1: nC = w8_v;
				3'd2: nD = w8_v;
				3'd3: nE = w8_v;
				3'd4: if (w8_sx && xy == 2'd1) nIX[15:8] = w8_v;
				      else if (w8_sx && xy == 2'd2) nIY[15:8] = w8_v;
				      else nH = w8_v;
				3'd5: if (w8_sx && xy == 2'd1) nIX[7:0] = w8_v;
				      else if (w8_sx && xy == 2'd2) nIY[7:0] = w8_v;
				      else nL = w8_v;
				3'd6: ;
				default: nA = w8_v;
			endcase
		end

		// The NSC800 interrupt control register sits at port BBh
		if (NSC && cyc == K_IOW && pa[7:0] == 8'hBB)
			nIcr = pd[3:0];

		if (instr_end) begin
			nQ = (f_we || fw) ? nF : 8'h00;
			if (next_kind != N_FETCH)
				nHalt = 1'b0;
			if (next_kind == N_NMI)
				nIFF1 = 1'b0;
			else if (maskable)
				{nIFF1, nIFF2} = 2'b00;
		end
	end

	// ---------------------------------------------------------------
	// Saved state, taken between instructions. Everything else takes a
	// fixed value, or follows its pin, while it loads.
	// ---------------------------------------------------------------


	z80_state_t ss_live, ss_st;
	logic       ss_load;

	assign ss_ready = SAVESTATE && ((st == S_RESET) || (st == S_PS) || ((st == S_END || st == S_BUS) && instr_done));

	// ---------------------------------------------------------------
	// Registers
	// ---------------------------------------------------------------

	always_ff @(posedge clk) begin
		if (ss_load) begin
			{rA, rF, rB, rC, rD, rE, rH, rL} <= {ss_st.rA, ss_st.rF, ss_st.rB, ss_st.rC,
			                                     ss_st.rD, ss_st.rE, ss_st.rH, ss_st.rL};
			{xA, xF, xB, xC, xD, xE, xH, xL} <= {ss_st.xA, ss_st.xF, ss_st.xB, ss_st.xC,
			                                     ss_st.xD, ss_st.xE, ss_st.xH, ss_st.xL};
			{rIX, rIY, rSP, rPC, rWZ}        <= {ss_st.rIX, ss_st.rIY, ss_st.rSP, ss_st.rPC, ss_st.rWZ};
			{rI, rR, rQ}                     <= {ss_st.rI, ss_st.rR, ss_st.rQ};
			{iff1, iff2, im, halt}           <= {ss_st.iff1, ss_st.iff2, ss_st.im, ss_st.halt};
			{icr, next_kind, ik, ivec}       <= {ss_st.icr, ss_st.next_kind, ss_st.ik, ss_st.ivec};
			{ir, tmp, dl}                    <= 24'd0;
			{mstep, pfx, grp, xy, fw}        <= 9'd0;
			// Parked between instructions in S_END or S_BUS
			instr_done <= (ss_st.st == S_END) || (ss_st.st == S_BUS);
			// NMI, BUSRQ and PS are idle at a park
			{nmi_pend, ps_pend, bus_pend, bus_hi} <= 4'd0;
			nmi_prev <= nmi_n_i;
		end else if (ce_r) begin
			nmi_prev <= nmi_n_i;
			nmi_pend <= (nmi_pend & ~(dec_now && dec_kind == N_NMI)) | (nmi_prev & ~nmi_n_i);
			if (!reset_n_i) begin
				rPC        <= 16'h0000;
				rI         <= 8'h00;
				rR         <= 8'h00;
				{iff1, iff2, halt, im} <= 5'd0;
				icr        <= 4'b0001;
				nmi_pend   <= 1'b0;
				ps_pend    <= 1'b0;
				{grp, xy, ik, mstep, pfx, fw} <= 11'd0;
				instr_done <= 1'b1;
				next_kind  <= N_FETCH;
				bus_pend   <= 1'b0;
				bus_hi     <= 1'b0;
			end else begin
				if (last_nx)
					bus_pend <= ~busrq_n_i;
				if (busrel_now)
					bus_hi <= 1'b0;
				else if (st == S_BUS && busrq_n_i)
					bus_hi <= 1'b1;
				if (begin_now) begin
					bus_pend <= 1'b0;
					case (nb_asel)
						A_PC:    rPC <= rPC + 16'd1;
						A_SPD:   rSP <= rSP - 16'd1;
						A_SPI:   rSP <= rSP + 16'd1;
						A_WZI:   rWZ <= rWZ + 16'd1;
						default: ;
					endcase
					if (nb_pcinc)
						rPC <= rPC + 16'd1;
					if (nb_new) begin
						{grp, xy, mstep, pfx, instr_done} <= 9'd0;
						ik   <= nb_ik;
						ivec <= nb_vec;
					end else
						pfx <= 1'b0;
				end
				if (t3_rise && m1t) begin
					rR <= NSC ? rR + 8'd1 : {rR[7], rR[6:0] + 7'd1};
					ir <= (cyc == K_M1 || (cyc == K_INTA && ik == IK_IM0)) ? d_i : 8'h00;
					if (cyc == K_INTA && ik == IK_IM2)
						tmp <= d_i;
				end
				if (dec_now) begin
					next_kind <= dec_kind;
					ps_pend   <= NSC && !ps_n_i;
				end
			end
		end else if (ce_f) begin
			nmi_prev <= nmi_n_i;
			nmi_pend <= nmi_pend | (nmi_prev & ~nmi_n_i);
			if (st == S_T3 && (cyc == K_MR || cyc == K_IOR || cyc == K_IAR))
				dl <= d_i;
			if (commit) begin
				{rA, rF, rB, rC, rD, rE, rH, rL} <= {nA, nF, nB, nC, nD, nE, nH, nL};
				{xA, xF, xB, xC, xD, xE, xH, xL} <= {nxA, nxF, nxB, nxC, nxD, nxE, nxH, nxL};
				{rIX, rIY, rSP, rPC, rWZ}        <= {nIX, nIY, nSP, nPC, nWZ};
				{rI, rR, tmp, ir, rQ}            <= {nI, nR, nT, nIR, nQ};
				{iff1, iff2, halt, im}           <= {nIFF1, nIFF2, nHalt, nIM};
				{grp, xy, icr}                   <= {nGrp, nXy, nIcr};
				if (instr_end) begin
					mstep      <= 3'd0;
					instr_done <= 1'b1;
					fw         <= 1'b0;
				end else begin
					mstep <= u_pfx ? 3'd0 : mstep + 3'd1;
					pfx   <= u_pfx;
					fw    <= fw | f_we;
				end
			end
		end
	end

	// Sequencer and pins
	always_ff @(posedge clk) begin
		if (ss_load) begin
			{pa, pd, st, cyc} <= {ss_st.pa, ss_st.pd, ss_st.st, ss_st.cyc};
			{a_drv, c_flt, p_doe, p_mreq, p_iorq, p_rd, p_wr, p_m1, p_rfsh, p_busak,
			 p_ale, p_s0, p_s1, p_iom, p_iom_drv, p_inta} <=
				{ss_st.a_drv, ss_st.c_flt, ss_st.p_doe, ss_st.p_mreq, ss_st.p_iorq, ss_st.p_rd,
				 ss_st.p_wr, ss_st.p_m1, ss_st.p_rfsh, ss_st.p_busak, ss_st.p_ale, ss_st.p_s0,
				 ss_st.p_s1, ss_st.p_iom, ss_st.p_iom_drv, ss_st.p_inta};
			{xcnt, last_t} <= 4'd0;
			wait_q <= ~wait_n_i;
		end else if (ce_r) begin
			if (!reset_n_i) begin
				st     <= S_RESET;
				last_t <= 1'b0;
				{a_drv, c_flt, p_doe, p_mreq, p_iorq, p_rd, p_wr, p_m1, p_rfsh, p_busak,
				 p_ale, p_s0, p_s1, p_iom, p_iom_drv, p_inta} <= 16'd0;
			end else begin
				st     <= st_nx;
				xcnt   <= xcnt_nx;
				last_t <= last_nx;

				if (busrel_now) begin
					// Buses and strobes float; M1, RFSH and BUSAK stay driven
					{a_drv, p_doe, p_iom_drv} <= 3'b000;
					c_flt   <= 1'b1;
					p_busak <= 1'b1;
					{p_mreq, p_iorq, p_rd, p_wr, p_m1, p_rfsh, p_ale, p_inta} <= 8'd0;
				end else if (begin_now) begin
					cyc     <= nb_kind;
					pa      <= nb_addr;
					a_drv   <= 1'b1;
					c_flt   <= 1'b0;
					p_rfsh  <= 1'b0;
					p_busak <= 1'b0;
					if (NSC) begin
						p_ale     <= 1'b1;
						pd        <= nb_addr[7:0];
						p_doe     <= 1'b1;
						p_iom_drv <= 1'b1;
						case (nb_kind)
							K_M1, K_M1N:   {p_s1, p_s0, p_iom} <= 3'b110;
							K_M1H:         {p_s1, p_s0, p_iom} <= 3'b000;
							K_INTA, K_INTQ,
							K_IAR:         {p_s1, p_s0, p_iom} <= 3'b111;
							K_MW:          {p_s1, p_s0, p_iom} <= 3'b010;
							K_IOR:         {p_s1, p_s0, p_iom} <= 3'b101;
							K_IOW:         {p_s1, p_s0, p_iom} <= 3'b011;
							default:       {p_s1, p_s0, p_iom} <= 3'b100;
						endcase
					end else begin
						p_doe <= 1'b0;
						p_m1  <= (nb_kind == K_M1) || (nb_kind == K_M1H) ||
						         (nb_kind == K_M1N) || (nb_kind == K_INTA);
					end
				end else begin
					case (st)
						S_T1: if (NSC) begin
							// T2 rise
							if (cyc == K_M1 || cyc == K_M1H || cyc == K_MR || cyc == K_IOR)
								p_rd <= 1'b1;
							if (cyc == K_INTA || cyc == K_IAR)
								p_inta <= 1'b1;
							if (cyc == K_MW || cyc == K_IOW)
								pd <= wdata;
							else
								p_doe <= 1'b0;
						end else if (cyc == K_IOR) begin
							{p_iorq, p_rd} <= 2'b11;
						end else if (cyc == K_IOW) begin
							{p_iorq, p_wr} <= 2'b11;
						end
						S_T3: begin
							// leaving T3: write data and refresh address end
							p_doe <= 1'b0;
						end
						S_T4: p_rfsh <= 1'b0;
						S_TX: if (NSC && cyc == K_INT) p_doe <= 1'b0;
						default: ;
					endcase
					if (t3_rise && m1t) begin
						p_rfsh <= 1'b1;
						if (NSC) begin
							{p_rd, p_inta} <= 2'b00;
							p_ale  <= 1'b1;
							pa     <= {rI, pa[7:0]};
							pd     <= rR;
							p_doe  <= 1'b1;
						end else begin
							{p_m1, p_mreq, p_rd, p_iorq} <= 4'b0000;
							pa <= {rI, rR};
						end
					end
				end
			end
		end else if (ce_f) begin
			wait_q <= ~wait_n_i;
			if (last_t) begin
				st     <= S_END;
				last_t <= 1'b0;
			end
			if (st == S_BUS && bus_hi)
				p_busak <= 1'b0;
			if (NSC) begin
				case (st)
					S_T1: p_ale <= 1'b0;
					S_T2: if (cyc == K_MW || cyc == K_IOW) p_wr <= 1'b1;
					S_T3: begin
						if (m1t) p_ale <= 1'b0;
						if (cyc == K_MR || cyc == K_IOR) p_rd <= 1'b0;
						if (cyc == K_IAR) p_inta <= 1'b0;
						if (cyc == K_MW || cyc == K_IOW) p_wr <= 1'b0;
					end
					S_TX: if (cyc == K_INT) p_ale <= 1'b0;
					default: ;
				endcase
			end else begin
				case (st)
					S_T1: case (cyc)
						K_M1, K_M1H, K_M1N, K_MR: {p_mreq, p_rd} <= 2'b11;
						K_MW:  begin p_mreq <= 1'b1; pd <= wdata; p_doe <= 1'b1; end
						K_IOW: begin pd <= wdata; p_doe <= 1'b1; end
						default: ;
					endcase
					S_T2:  if (cyc == K_MW) p_wr <= 1'b1;
					S_TWA: if (cyc == K_INTA) p_iorq <= 1'b1;
					S_T3: begin
						if (m1t) p_mreq <= 1'b1;
						if (cyc == K_MR || cyc == K_MW) {p_mreq, p_rd, p_wr} <= 3'b000;
						if (iot) {p_iorq, p_rd, p_wr} <= 3'b000;
					end
					S_T4: if (m1t) p_mreq <= 1'b0;
					default: ;
				endcase
			end
		end
	end

	assign a_o       = pa;
	assign a_oe      = a_drv;
	assign d_o       = pd;
	assign d_oe      = p_doe;
	assign rd_n_o    = ~p_rd;
	assign wr_n_o    = ~p_wr;
	assign ctl_oe    = ~c_flt;
	assign rfsh_n_o  = ~p_rfsh;
	assign busak_n_o = ~p_busak;
	assign mreq_n_o  = ~p_mreq;
	assign iorq_n_o  = ~p_iorq;
	assign m1_n_o    = ~p_m1;
	assign halt_n_o  = ~halt;
	assign ale_o     = p_ale;
	assign s0_o      = p_s0;
	assign s1_o      = p_s1;
	assign io_m_o    = p_iom;
	assign io_m_oe   = p_iom_drv;
	assign inta_n_o  = ~p_inta;

	// ---------------------------------------------------------------
	// Savestate words: the state from SS_BASE up, low bits first
	// ---------------------------------------------------------------

	always_comb begin
		ss_live = '0;
		{ss_live.rA, ss_live.rF, ss_live.rB, ss_live.rC,
		 ss_live.rD, ss_live.rE, ss_live.rH, ss_live.rL} = {rA, rF, rB, rC, rD, rE, rH, rL};
		{ss_live.xA, ss_live.xF, ss_live.xB, ss_live.xC,
		 ss_live.xD, ss_live.xE, ss_live.xH, ss_live.xL} = {xA, xF, xB, xC, xD, xE, xH, xL};
		{ss_live.rIX, ss_live.rIY, ss_live.rSP, ss_live.rPC, ss_live.rWZ} = {rIX, rIY, rSP, rPC, rWZ};
		{ss_live.rI, ss_live.rR, ss_live.rQ}                            = {rI, rR, rQ};
		{ss_live.iff1, ss_live.iff2, ss_live.im, ss_live.halt}          = {iff1, iff2, im, halt};
		{ss_live.icr, ss_live.next_kind, ss_live.ik, ss_live.ivec}      = {icr, next_kind, ik, ivec};
		{ss_live.pa, ss_live.pd, ss_live.st, ss_live.cyc}               = {pa, pd, st, cyc};
		{ss_live.a_drv, ss_live.c_flt, ss_live.p_doe, ss_live.p_mreq, ss_live.p_iorq, ss_live.p_rd,
		 ss_live.p_wr, ss_live.p_m1, ss_live.p_rfsh, ss_live.p_busak, ss_live.p_ale, ss_live.p_s0,
		 ss_live.p_s1, ss_live.p_iom, ss_live.p_iom_drv, ss_live.p_inta} =
			{a_drv, c_flt, p_doe, p_mreq, p_iorq, p_rd, p_wr, p_m1, p_rfsh, p_busak,
			 p_ale, p_s0, p_s1, p_iom, p_iom_drv, p_inta};
	end

	// Power-on: all clear; the NSC800 interrupt control register enables RSTA.
	function automatic z80_state_t ss_default();
		ss_default     = '0;
		ss_default.icr = NSC ? 4'b0001 : 4'b0000;
	endfunction

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (Z80_SS_BITS),
		.DEFAULT   (Z80_SS_BITS'(ss_default())),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk(clk), .ss_din(ss_din), .ss_addr(ss_addr), .ss_wren(ss_wren), .ss_rst(ss_rst),
		.ss_dout(ss_dout), .live(ss_live), .saved(ss_st), .load(ss_load)
	);

endmodule
