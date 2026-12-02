// Copyright (c) 2026 Jamie Blanks

// SP0256 controller: reads the speech program bit by bit over the serial ROM
// bus and updates the vocal tract registers.
//
// The program counter lives in the ROMs (internal and external alike). The
// controller only issues one C1-C3 command per ROM CLOCK period:
//
//   bytes      DSR LOAD, then 7 DSR SHIFTs; bits come back LSB first
//   JMP, JSR   (RET LOAD,) 16 ASR LOADs with the address MSB first, PC LOAD
//   RTS        RETURN
//
// After PC LOAD or RETURN, 7 NOPs give a newly selected ROM its 8T select
// time before the next DSR LOAD. The controller follows PC and RET in a copy
// of its own. JMP and JSR land in the page the last SETPAGE chose; reset
// picks page 1, where the internal ROM sits.
//
// A bit is read one ROM CLOCK period after the ROM put it out:
//
//   ROM CLOCK   rise    fall    rise    fall      rise    fall
//   C1-C3       DSRLD           DSRSH             DSRSH
//   ROM                 D0 out          D1 out            D2 out
//   SP0256                              D0 in             D1 in
//
// Each instruction is 4 bits of immediate then 4 bits of opcode, both read
// LSB first. A parameter instruction with a repeat count R > 0 is followed by
// bit fields for a fixed set of registers; then the vocal tract runs R counts
// and the controller waits. One with R = 0 chains: its registers join those of
// the next instruction, whose format reads all the fields in register order.
// RTS with no return pending halts until the input buffer holds the next entry
// address.

module sp0256_ctrl #(
	parameter integer SS_BASE   = 290,
	parameter bit     SAVESTATE = 1'b1   // 0: no savestate words
) (
	input  logic        clk,
	input  logic        ce,
	input  logic        rise,          // ce where ROM CLOCK rises
	input  logic        fall,          // ce where ROM CLOCK falls
	input  logic        reset,
	input  logic        stage_end,

	input  logic        ibf,
	input  logic [7:0]  ib,
	output logic        take,          // entry address taken from the buffer

	output logic [2:0]  c_o,           // {C1, C2, C3}
	output logic        ser_out_o,
	input  logic        ser_bit,       // SER IN, or the internal ROM when it drives
	output logic        rom_disable_o,

	output logic        wr_en,
	output logic [3:0]  wr_idx,
	output logic [7:0]  wr_data,
	output logic [15:0] clr_mask,
	output logic [3:0]  rd_idx,
	input  logic [7:0]  rd_data,
	output logic        start,
	output logic [5:0]  start_rpt,
	input  logic        vtm_busy,
	output logic        halted,

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	import sp0256_pkg::*;

	localparam logic [2:0] C_NOP = 3'b000, C_ASRLD = 3'b001, C_PCLD = 3'b010,
	                       C_DSRLD = 3'b011, C_DSRSH = 3'b100, C_STACK = 3'b101,
	                       C_RET = 3'b110, C_RESET = 3'b111;

	ctrl_state_e state;
	logic        mode_p, mode_m;       // precision, 12-pole
	logic [1:0]  rprefix;              // repeat bits 5:4 for the next instruction
	logic [3:0]  page;
	logic        ret_flag, is_jsr;
	logic [7:0]  op8;                  // immediate in 3:0, opcode in 7:4
	logic [3:0]  bcnt;
	logic [7:0]  addr8;
	logic [4:0]  idx;
	logic [3:0]  flen;
	logic [2:0]  fshf;
	logic [1:0]  fkind;
	logic [7:0]  facc;
	logic [5:0]  rpt_hold;
	logic [15:0] asr;
	logic [4:0]  acnt;
	logic [2:0]  c;
	logic        ser_out, rom_disable;
	logic [7:0]  dbuf;                 // byte being read, bits in arrival order
	logic [3:0]  have, used;
	logic [2:0]  fcnt;                 // DSR SHIFTs still to send for this byte
	logic        issued, due;          // a data bit is on its way
	logic [2:0]  hold;                 // NOPs still to send after PC LOAD or RETURN
	logic [15:0] pc, ret;              // the ROMs' PC and RET, as commanded
	logic [15:0] chain;                // registers of chained R = 0 instructions

	localparam logic [1:0] K_LOAD = 2'd0, K_DELTA = 2'd1, K_MSB = 2'd2;

	logic [3:0] opcode, imm;
	assign opcode = op8[7:4];
	assign imm    = op8[3:0];

	assign c_o           = c;
	assign ser_out_o     = ser_out;
	assign rom_disable_o = rom_disable;
	assign halted        = (state == S_HALT) || (state == S_ARM);

	// Registers each parameter instruction loads: 0 A, 1 P, 2-13 B0 F0 ... B5 F5,
	// 14 AI, 15 PI. B5 and F5 only in 12-pole mode.
	function automatic [15:0] op_mask(input logic [3:0] op, input logic m);
		logic [15:0] b5f5;
		b5f5 = m ? 16'h3000 : 16'h0000;
		case (op)
			4'h8, 4'h4: op_mask = 16'hCFFF | b5f5;   // LOADALL, LOAD_2
			4'h3, 4'h9: op_mask = 16'h0FFF | b5f5;   // LOAD_C, DELTA_9
			4'h2, 4'hB: op_mask = 16'h0F03 | b5f5;   // LOAD_4, DELTA_D
			4'hC:       op_mask = 16'hC0A9;          // SETMSB_3
			4'hA:       op_mask = 16'h00AB;          // SETMSB_5
			4'h5:       op_mask = 16'h00A9;          // SETMSB_A
			4'h6:       op_mask = 16'h0A01 | (m ? 16'h2000 : 16'h0000);  // SETMSB_6
			4'h7:       op_mask = 16'h0003;          // LOAD_E
			default:    op_mask = 16'h0000;          // PAUSE
		endcase
	endfunction

	// Field width and left shift, from the two precision maps.
	function automatic [6:0] fmt_abs(input logic [3:0] i, input logic p);
		case (i)
			4'd0:              fmt_abs = {4'd6, 3'd2};
			4'd1:              fmt_abs = {4'd8, 3'd0};
			4'd2, 4'd4, 4'd6:  fmt_abs = p ? {4'd6, 3'd1} : {4'd3, 3'd4};
			4'd3, 4'd5, 4'd7:  fmt_abs = p ? {4'd6, 3'd2} : {4'd5, 3'd3};
			4'd8:              fmt_abs = p ? {4'd6, 3'd1} : {4'd4, 3'd3};
			4'd9:              fmt_abs = p ? {4'd7, 3'd1} : {4'd6, 3'd2};
			4'd10:             fmt_abs = p ? {4'd8, 3'd0} : {4'd7, 3'd1};
			4'd11:             fmt_abs = p ? {4'd8, 3'd0} : {4'd6, 3'd2};
			4'd12, 4'd13:      fmt_abs = {4'd8, 3'd0};
			default:           fmt_abs = {4'd5, 3'd0};
		endcase
	endfunction

	function automatic [6:0] fmt_delta(input logic [3:0] i, input logic p);
		case (i)
			4'd0:              fmt_delta = {4'd4, 3'd2};
			4'd2, 4'd4, 4'd6:  fmt_delta = p ? {4'd4, 3'd1} : {4'd3, 3'd4};
			4'd3, 4'd5, 4'd7:  fmt_delta = p ? {4'd4, 3'd2} : {4'd3, 3'd3};
			4'd8:              fmt_delta = p ? {4'd4, 3'd1} : {4'd3, 3'd3};
			4'd9:              fmt_delta = p ? {4'd5, 3'd1} : {4'd4, 3'd2};
			4'd10:             fmt_delta = p ? {4'd5, 3'd0} : {4'd4, 3'd1};
			4'd11:             fmt_delta = p ? {4'd5, 3'd0} : {4'd4, 3'd2};
			default:           fmt_delta = {4'd5, 3'd0};
		endcase
	endfunction

	logic        is_delta, is_msb_op, is_api, is_pause, clr_low, is_param;
	logic [15:0] mask_now;
	assign mask_now = op_mask(opcode, mode_m);
	assign is_param = (opcode != 4'h0) && (opcode != 4'h1) && (opcode != 4'hD) && (opcode != 4'hE);

	logic [6:0] fmt_sel;
	logic [1:0] kind_sel;

	assign is_delta  = (opcode == 4'h9) || (opcode == 4'hB);
	assign is_msb_op = (opcode == 4'h5) || (opcode == 4'h6) || (opcode == 4'hA) || (opcode == 4'hC);
	assign is_api    = (opcode == 4'h8) || (opcode == 4'h4) || (opcode == 4'hC);
	assign is_pause  = (opcode == 4'hF);
	assign clr_low   = (opcode == 4'h2) || (opcode == 4'hB);

	always_comb begin
		if (opcode == 4'h8)
			fmt_sel = {4'd8, 3'd0};
		else if (is_delta)
			fmt_sel = fmt_delta(idx[3:0], mode_p);
		else
			fmt_sel = fmt_abs(idx[3:0], mode_p);

		if (is_delta)
			kind_sel = K_DELTA;
		else if (is_msb_op && idx[0] && idx[3:0] != 4'd1 && idx[3:0] < 4'd14)
			kind_sel = K_MSB;
		else
			kind_sel = K_LOAD;
	end

	// Bit buffer.
	logic       avail, bit_in, fetch_idle, want_bits;
	assign avail      = (used != have);
	assign bit_in     = dbuf[used[2:0]];
	assign fetch_idle = (fcnt == 3'd0) && !due;
	assign want_bits  = (state == S_OP) || (state == S_ADDR) || (state == S_FIELD);

	// Field value once its last bit is in.
	logic [7:0] fval, sx, shifted, newval;
	logic       last_bit;
	assign last_bit = avail && (bcnt == flen - 4'd1);
	assign fval     = facc | (8'(bit_in) << bcnt);
	assign sx       = (fkind == K_DELTA && fval[3'(flen - 4'd1)]) ? (fval | (8'hFF << flen)) : fval;
	assign shifted  = sx << fshf;
	always_comb begin
		case (fkind)
			K_DELTA: newval = rd_data + shifted;
			K_MSB:   newval = (rd_data & ~(8'hFF << fshf)) | shifted;
			default: newval = shifted;
		endcase
	end

	assign rd_idx    = idx[3:0];
	assign wr_idx    = idx[3:0];
	assign wr_data   = newval;
	assign wr_en     = (state == S_FIELD) && last_bit;
	assign start     = (state == S_START);
	assign start_rpt = rpt_hold;

	logic [5:0] rep;
	assign rep = {rprefix, imm};

	// Zeroing lands before any field, so a chained instruction's loads win.
	always_comb begin
		clr_mask = 16'h0000;
		if (state == S_EXEC && is_param) begin
			if (!mode_m)
				clr_mask = clr_mask | 16'h3000;
			if (clr_low)
				clr_mask = clr_mask | 16'h00FC;
			if (!is_api)
				clr_mask = clr_mask | 16'hC000;
			if (is_pause)
				clr_mask = clr_mask | 16'h0003;
		end
	end

	assign take = ce && !reset && (state == S_ARM) && stage_end && ibf;

	// Every register is saved.
	sp0256_ctrl_state_t ss_live, ss_st;
	logic               ss_load;

	always_ff @(posedge clk) begin
		if (ss_load) begin
			state       <= ss_st.state;
			mode_p      <= ss_st.mode_p;
			mode_m      <= ss_st.mode_m;
			rprefix     <= ss_st.rprefix;
			page        <= ss_st.page;
			ret_flag    <= ss_st.ret_flag;
			is_jsr      <= ss_st.is_jsr;
			op8         <= ss_st.op8;
			bcnt        <= ss_st.bcnt;
			addr8       <= ss_st.addr8;
			idx         <= ss_st.idx;
			flen        <= ss_st.flen;
			fshf        <= ss_st.fshf;
			fkind       <= ss_st.fkind;
			facc        <= ss_st.facc;
			rpt_hold    <= ss_st.rpt_hold;
			asr         <= ss_st.asr;
			acnt        <= ss_st.acnt;
			c           <= ss_st.c;
			ser_out     <= ss_st.ser_out;
			rom_disable <= ss_st.rom_disable;
			dbuf        <= ss_st.dbuf;
			have        <= ss_st.have;
			used        <= ss_st.used;
			fcnt        <= ss_st.fcnt;
			due         <= ss_st.due;
			issued      <= ss_st.issued;
			pc          <= ss_st.pc;
			ret         <= ss_st.ret;
			chain       <= ss_st.chain;
			hold        <= ss_st.hold;
		end else if (ce && reset) begin
			// Only on OSC1 clocks, so a stopped chip keeps its state.
			state       <= S_HALT;
			mode_p      <= 1'b0;
			mode_m      <= 1'b0;
			rprefix     <= 2'd0;
			page        <= 4'd1;
			chain       <= 16'd0;
			ret_flag    <= 1'b0;
			c           <= C_RESET;
			ser_out     <= 1'b1;
			rom_disable <= 1'b1;
			have        <= 4'd8;
			used        <= 4'd8;
			fcnt        <= 3'd0;
			hold        <= 3'd0;
			issued      <= 1'b0;
			due         <= 1'b0;
		end else if (ce) begin
			// ROM bus: one command per ROM CLOCK period.
			if (rise) begin
				issued <= 1'b0;
				c      <= C_NOP;
				if (fcnt != 3'd0) begin
					c      <= C_DSRSH;
					fcnt   <= fcnt - 3'd1;
					issued <= 1'b1;
				end else if (hold != 3'd0) begin
					hold <= hold - 3'd1;
				end else if (want_bits && !avail && have == 4'd8 && !due) begin
					c      <= C_DSRLD;
					fcnt   <= 3'd7;
					have   <= 4'd0;
					used   <= 4'd0;
					issued <= 1'b1;
					pc     <= pc + 16'd1;
				end else if (fetch_idle) begin
					case (state)
						S_STACK: begin
							c        <= C_STACK;
							ret_flag <= 1'b1;
							ret      <= pc;
							state    <= S_ASR;
						end
						S_ASR: begin
							// Rotate: after 16 loads asr holds the address again.
							c       <= C_ASRLD;
							ser_out <= asr[15];
							asr     <= {asr[14:0], asr[15]};
							acnt    <= acnt - 5'd1;
							if (acnt == 5'd1)
								state <= S_PCLD;
						end
						S_PCLD: begin
							c           <= C_PCLD;
							pc          <= asr;
							hold        <= 3'd7;
							rom_disable <= 1'b0;
							have        <= 4'd8;
							used        <= 4'd8;
							bcnt        <= 4'd0;
							state       <= S_OP;
						end
						S_RET: begin
							c        <= C_RET;
							pc       <= ret;
							hold     <= 3'd7;
							ret_flag <= 1'b0;
							have     <= 4'd8;
							used     <= 4'd8;
							bcnt     <= 4'd0;
							state    <= S_OP;
						end
						default: ;
					endcase
				end
			end

			if (fall) begin
				due <= issued;
				if (due) begin
					dbuf[have[2:0]] <= ser_bit;
					have            <= have + 4'd1;
				end
			end

			// Decoder.
			case (state)
				S_HALT: begin
					if (ibf && stage_end)
						state <= S_ARM;
				end

				S_ARM: begin
					if (!ibf) begin
						state <= S_HALT;
					end else if (stage_end) begin
						asr   <= {7'b0001_000, ib, 1'b0};
						acnt  <= 5'd16;
						state <= S_ASR;
					end
				end

				S_OP: begin
					if (avail) begin
						op8[bcnt[2:0]] <= bit_in;
						used           <= used + 4'd1;
						bcnt           <= bcnt + 4'd1;
						if (bcnt == 4'd7)
							state <= S_EXEC;
					end
				end

				S_EXEC: begin
					bcnt    <= 4'd0;
					rprefix <= 2'd0;
					case (opcode)
						4'h0: begin
							if (imm != 4'd0) begin
								page  <= {imm[0], imm[1], imm[2], imm[3]};
								state <= S_OP;
							end else if (ret_flag) begin
								state <= S_RET;
							end else begin
								mode_p <= 1'b0;
								mode_m <= 1'b0;
								chain  <= 16'd0;
								state  <= S_HALT;
							end
						end
						4'h1: begin
							mode_p  <= imm[2];
							mode_m  <= imm[3];
							rprefix <= imm[1:0];
							state   <= S_OP;
						end
						4'hD, 4'hE: begin
							is_jsr <= (opcode == 4'hD);
							state  <= S_ADDR;
						end
						default: begin
							chain <= chain | mask_now;
							if (rep == 6'd0) begin
								state <= S_OP;
							end else begin
								rpt_hold <= rep;
								idx      <= 5'd0;
								state    <= S_SCAN;
							end
						end
					endcase
				end

				S_ADDR: begin
					if (avail) begin
						addr8[bcnt[2:0]] <= bit_in;
						used             <= used + 4'd1;
						bcnt             <= bcnt + 4'd1;
						if (bcnt == 4'd7) begin
							// Page, then the 12 address bits in the order read.
							asr   <= {page, imm[0], imm[1], imm[2], imm[3],
							          addr8[0], addr8[1], addr8[2], addr8[3],
							          addr8[4], addr8[5], addr8[6], bit_in};
							acnt  <= 5'd16;
							state <= is_jsr ? S_STACK : S_ASR;
						end
					end
				end

				S_SCAN: begin
					if (idx[4]) begin
						state <= S_FINISH;
					end else if (chain[idx[3:0]]) begin
						flen  <= fmt_sel[6:3];
						fshf  <= fmt_sel[2:0];
						fkind <= kind_sel;
						facc  <= 8'd0;
						bcnt  <= 4'd0;
						state <= S_FIELD;
					end else begin
						idx <= idx + 5'd1;
					end
				end

				S_FIELD: begin
					if (avail) begin
						used <= used + 4'd1;
						if (last_bit) begin
							idx   <= idx + 5'd1;
							state <= S_SCAN;
						end else begin
							facc <= fval;
							bcnt <= bcnt + 4'd1;
						end
					end
				end

				S_FINISH: begin
					bcnt  <= 4'd0;
					chain <= 16'd0;
					state <= S_START;
				end
				S_START:  state <= S_WAIT0;
				S_WAIT0:  state <= S_WAIT;
				S_WAIT:   if (!vtm_busy) state <= S_OP;

				default: ;
			endcase
		end
	end

	// Savestate words: the state struct from SS_BASE up, low bits first.

	always_comb begin
		ss_live             = '0;
		ss_live.state       = state;
		ss_live.mode_p      = mode_p;
		ss_live.mode_m      = mode_m;
		ss_live.rprefix     = rprefix;
		ss_live.page        = page;
		ss_live.ret_flag    = ret_flag;
		ss_live.is_jsr      = is_jsr;
		ss_live.op8         = op8;
		ss_live.bcnt        = bcnt;
		ss_live.addr8       = addr8;
		ss_live.idx         = idx;
		ss_live.flen        = flen;
		ss_live.fshf        = fshf;
		ss_live.fkind       = fkind;
		ss_live.facc        = facc;
		ss_live.rpt_hold    = rpt_hold;
		ss_live.asr         = asr;
		ss_live.acnt        = acnt;
		ss_live.c           = c;
		ss_live.ser_out     = ser_out;
		ss_live.rom_disable = rom_disable;
		ss_live.dbuf        = dbuf;
		ss_live.have        = have;
		ss_live.used        = used;
		ss_live.fcnt        = fcnt;
		ss_live.due         = due;
		ss_live.issued      = issued;
		ss_live.pc          = pc;
		ss_live.ret         = ret;
		ss_live.chain       = chain;
		ss_live.hold        = hold;
	end

	// Power-on: halted in page 1, C1-C3 at 111, bit buffer empty.
	function automatic sp0256_ctrl_state_t ss_default();
		ss_default             = '0;
		ss_default.state       = S_HALT;
		ss_default.page        = 4'd1;
		ss_default.c           = C_RESET;
		ss_default.ser_out     = 1'b1;
		ss_default.rom_disable = 1'b1;
		ss_default.have        = 4'd8;
		ss_default.used        = 4'd8;
	endfunction

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (SP0256_CTRL_SS_BITS),
		.DEFAULT   (SP0256_CTRL_SS_BITS'(ss_default())),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk(clk), .ss_din(ss_din), .ss_addr(ss_addr), .ss_wren(ss_wren), .ss_rst(ss_rst),
		.ss_dout(ss_dout), .live(ss_live), .saved(ss_st), .load(ss_load)
	);
endmodule
