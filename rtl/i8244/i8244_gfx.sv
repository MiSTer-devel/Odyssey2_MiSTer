// Copyright (c) 2026 Jamie Blanks

// Intel 8244/8245 object and grid generator.
//
// Holds the object registers ($00-$9F), the grid registers ($C0-$EF), the
// character ROM, the collision latch ($A2 read) and the two overlap status
// bits of $A1. Everything here steps on half-CLK ticks; hpos counts them.
//
// Every object has a vertical CAM that locks when the line counter reaches
// its Y, and a horizontal CAM that fires when the dot counter reaches its X
// on a locked line. A fire loads one pattern row into a shift register:
//
//   12 chars, 4 quads -> shared LSS bus -> 9-bit adder (+ line/2) -> ROM
//                                                       -> one major shifter
//   4 sprites -> own 8-byte pattern RAM -> own shifter
//
// The CAMs see the dot counter four CLK late, so an object at X shows its
// first dot at dot X + 5 and the grid's first bar (dot 13) lines up with
// X = 8.
//
// Per half-CLK slot (dot = hpos / 2):
//
//   hpos      2X+8   2X+9   2X+10  2X+11  2X+12
//   CAM fire         ^
//   ROM addr  ===A=========
//   load             ^
//   pixel                   [ dot 0 ...  ][ dot 1
//
// Chars and quads run on whole CLKs. A sprite row shifted by X9 or S starts
// one tick later, on the other CLK edge; a double-size row starts a whole CLK
// later. A char or sprite that has shown a row does not fire while the
// display is off, so it cannot end there: a char carries on into the next
// glyph and a sprite's row counter wraps. One locked with the display off
// runs unseen. Quads fire regardless and end on their fourth char.

module i8244_gfx #(
	parameter integer VARIANT  = 8244,
	parameter         CHR_INIT = "rtl/roms/data5.mem",
	parameter         CHR_MIF  = "rtl/roms/data5.mif",
	parameter bit     X9_HALF  = 1'b1,   // 0: X9 and S shift a whole CLK
	parameter bit     COLL_EDGE = 1'b1,  // count objects that touch on the left
	parameter bit     SAVESTATE = 1'b1   // 0: no savestate words
) (
	input  logic       clk,
	input  logic       ce,
	input  logic       ce_fall,

	input  logic [8:0] hpos,
	input  logic [8:0] vpos,
	input  logic       hbl,
	input  logic       vbl,

	input  logic [7:0] acc_addr,
	input  logic [7:0] acc_wdata,
	input  logic       acc_wr,
	input  logic       acc_rd,
	output logic       acc_hit,
	output logic [7:0] acc_rdata,

	input  logic [7:0] reg_ctrl,
	input  logic [7:0] reg_color,
	input  logic [7:0] reg_coll_en,
	input  logic       cx,

	output logic       pix_r,
	output logic       pix_g,
	output logic       pix_b,
	output logic       pix_l,
	output logic [1:0] stat_ovl,

	input  logic [8:0] rom_wr_addr,
	input  logic [7:0] rom_wr_data,
	input  logic       rom_wr_en,

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	`include "ss_map.svh"

	import i8244_pkg::*;

	localparam [7:0] CAM_LAG = 8'd4;    // CLK between dot counter and CAM
	localparam [7:0] GRID_X0 = 8'd13;   // dot of the first vertical bar
	localparam [8:0] GRID_Y0 = 9'd24;   // line of the first horizontal bar

	wire tick   = ce | ce_fall;
	wire t_odd  = tick &  hpos[0];
	wire [7:0] dot = hpos[8:1];

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_in = &{1'b0, reg_ctrl[2:0], reg_color[7]};   // used by the core half
	/* verilator lint_on UNUSEDSIGNAL */

	wire dispen = reg_ctrl[5];
	wire griden = reg_ctrl[3];
	wire active = ~hbl & ~vbl;

	// ------------------------------------------------------------------
	// Registers. They sit in fabric: every CAM compares at once, and the
	// savestate reads them as words.
	// ------------------------------------------------------------------

	logic [7:0] spr_y     [0:3];
	logic [7:0] spr_x     [0:3];
	logic [5:0] spr_a     [0:3];    // B G R D S X9
	logic [7:0] spr_shape [0:31];
	logic [7:1] chr_y     [0:11];   // Y bit 0 reads back as 0
	logic [7:0] chr_x     [0:11];
	logic [8:0] chr_ptr   [0:11];
	logic [2:0] chr_col   [0:11];   // B G R
	logic [7:1] quad_y    [0:3];    // one CAM per quad
	logic [7:0] quad_x    [0:3];
	logic [8:0] quad_ptr  [0:15];
	logic [2:0] quad_col  [0:15];
	logic [7:0] hgrid     [0:8];    // per column, bit = horizontal bar 0-7
	logic       hgrid8    [0:8];    // horizontal bar 8
	logic [7:0] vgrid     [0:9];    // per vertical bar, bit = row 0-7

	// Stored value of one register address.
	function automatic [7:0] reg_byte(input logic [7:0] a);
		logic [3:0] n;
		logic [3:0] qj;
		n  = a[5:2] - 4'd4;
		qj = a[5:2];
		reg_byte = 8'h00;
		case (a[7:4])
			4'h0: case (a[1:0])
				2'd0: reg_byte = spr_y[a[3:2]];
				2'd1: reg_byte = spr_x[a[3:2]];
				2'd2: reg_byte = {2'b00, spr_a[a[3:2]]};
				default: ;
			endcase
			4'h1, 4'h2, 4'h3: case (a[1:0])
				2'd0: reg_byte = {chr_y[n], 1'b0};
				2'd1: reg_byte = chr_x[n];
				2'd2: reg_byte = chr_ptr[n][7:0];
				default: reg_byte = {4'h0, chr_col[n], chr_ptr[n][8]};
			endcase
			4'h4, 4'h5, 4'h6, 4'h7: case (a[1:0])
				2'd0: reg_byte = {quad_y[a[5:4]], 1'b0};
				2'd1: reg_byte = quad_x[a[5:4]];
				2'd2: reg_byte = quad_ptr[qj][7:0];
				default: reg_byte = {4'h0, quad_col[qj], quad_ptr[qj][8]};
			endcase
			4'h8, 4'h9: reg_byte = spr_shape[a[4:0]];
			4'hC: if (a[3:0] < 4'd9)  reg_byte = hgrid[a[3:0]];
			4'hD: if (a[3:0] < 4'd9)  reg_byte = {7'd0, hgrid8[a[3:0]]};
			4'hE: if (a[3:0] < 4'd10) reg_byte = vgrid[a[3:0]];
			default: ;
		endcase
	endfunction

	// $A0-$AF repeat at $B0-$BF.
	wire is_coll   = (acc_addr[7:5] == 3'b101) && (acc_addr[3:0] == 4'h2);
	wire is_status = (acc_addr[7:5] == 3'b101) && (acc_addr[3:0] == 4'h1);
	wire is_obj    = ~acc_addr[7];
	wire is_shape  = (acc_addr[7:5] == 3'b100);
	wire is_grid   = (acc_addr[7:6] == 2'b11) && (acc_addr[5:4] != 2'b11);

	logic [7:0] coll_det;

	// Object CAMs and pointers read 0 while the display runs, the grid while
	// it is shown. The sprite attributes are write-only.
	always_comb begin
		acc_hit   = is_obj | is_shape | is_grid | is_coll;
		acc_rdata = 8'h00;
		if (is_coll)
			acc_rdata = coll_det;
		else if (is_shape)
			acc_rdata = reg_byte(acc_addr);
		else if (is_obj && !dispen && !(acc_addr[7:4] == 4'h0 && acc_addr[1]))
			acc_rdata = reg_byte(acc_addr);
		else if (is_grid && !griden)
			acc_rdata = reg_byte(acc_addr);
	end

	// ------------------------------------------------------------------
	// Savestate: the registers and the collision and overflow latches, from
	// SSW_VDC_REGS. A save is taken in VBL, where the line state is clear
	// and the shifters are empty, so those load as 0.
	// ------------------------------------------------------------------

	i8244_gfx_state_t ss_live, ss_st;
	logic             ss_load;

	ss_state #(
		.ADDR      (SSW_VDC_REGS),
		.BITS      (I8244_GFX_SS_BITS),
		.DEFAULT   ('0),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk(clk), .ss_din(ss_din), .ss_addr(ss_addr), .ss_wren(ss_wren), .ss_rst(ss_rst),
		.ss_dout(ss_dout), .live(ss_live), .saved(ss_st), .load(ss_load)
	);

	always_comb begin
		for (int i = 0; i < 4; i++) begin
			ss_live.spr_y[i] = spr_y[i];
			ss_live.spr_x[i] = spr_x[i];
			ss_live.spr_a[i] = spr_a[i];
			ss_live.quad_y[i] = quad_y[i];
			ss_live.quad_x[i] = quad_x[i];
		end
		for (int k = 0; k < 32; k++)
			ss_live.spr_shape[k] = spr_shape[k];
		for (int i = 0; i < 12; i++) begin
			ss_live.chr_y[i]   = chr_y[i];
			ss_live.chr_x[i]   = chr_x[i];
			ss_live.chr_ptr[i] = chr_ptr[i];
			ss_live.chr_col[i] = chr_col[i];
		end
		for (int k = 0; k < 16; k++) begin
			ss_live.quad_ptr[k] = quad_ptr[k];
			ss_live.quad_col[k] = quad_col[k];
		end
		for (int c = 0; c < 9; c++) begin
			ss_live.hgrid[c]  = hgrid[c];
			ss_live.hgrid8[c] = hgrid8[c];
		end
		for (int c = 0; c < 10; c++)
			ss_live.vgrid[c] = vgrid[c];
		ss_live.coll_det = coll_det;
		ss_live.stat_ovl = stat_ovl;
	end

	// ------------------------------------------------------------------
	// CPU writes and savestate restore of the registers
	// ------------------------------------------------------------------

	wire [3:0] wr_chr = acc_addr[5:2] - 4'd4;
	wire [3:0] wr_qj  = acc_addr[5:2];

	always_ff @(posedge clk) begin
		if (acc_wr) begin
			if (is_obj && !dispen) begin
				case (acc_addr[7:4])
					4'h0: case (acc_addr[1:0])
						2'd0: spr_y[acc_addr[3:2]] <= acc_wdata;
						2'd1: spr_x[acc_addr[3:2]] <= acc_wdata;
						2'd2: spr_a[acc_addr[3:2]] <= acc_wdata[5:0];
						default: ;
					endcase
					4'h1, 4'h2, 4'h3: case (acc_addr[1:0])
						2'd0: chr_y[wr_chr] <= acc_wdata[7:1];
						2'd1: chr_x[wr_chr] <= acc_wdata;
						2'd2: chr_ptr[wr_chr][7:0] <= acc_wdata;
						default: begin
							chr_ptr[wr_chr][8] <= acc_wdata[0];
							chr_col[wr_chr]    <= acc_wdata[3:1];
						end
					endcase
					default: case (acc_addr[1:0])
						2'd0: quad_y[acc_addr[5:4]] <= acc_wdata[7:1];
						2'd1: quad_x[acc_addr[5:4]] <= acc_wdata;
						2'd2: quad_ptr[wr_qj][7:0] <= acc_wdata;
						default: begin
							quad_ptr[wr_qj][8] <= acc_wdata[0];
							quad_col[wr_qj]    <= acc_wdata[3:1];
						end
					endcase
				endcase
			end
			if (is_shape)
				spr_shape[acc_addr[4:0]] <= acc_wdata;
			if (is_grid && !griden) begin
				case (acc_addr[5:4])
					2'd0: if (acc_addr[3:0] < 4'd9)  hgrid[acc_addr[3:0]]  <= acc_wdata;
					2'd1: if (acc_addr[3:0] < 4'd9)  hgrid8[acc_addr[3:0]] <= acc_wdata[0];
					default: if (acc_addr[3:0] < 4'd10) vgrid[acc_addr[3:0]] <= acc_wdata;
				endcase
			end
		end

		if (ss_load) begin
			for (int i = 0; i < 4; i++) begin
				spr_y[i]  <= ss_st.spr_y[i];
				spr_x[i]  <= ss_st.spr_x[i];
				spr_a[i]  <= ss_st.spr_a[i];
				quad_y[i] <= ss_st.quad_y[i];
				quad_x[i] <= ss_st.quad_x[i];
			end
			for (int k = 0; k < 32; k++)
				spr_shape[k] <= ss_st.spr_shape[k];
			for (int i = 0; i < 12; i++) begin
				chr_y[i]   <= ss_st.chr_y[i];
				chr_x[i]   <= ss_st.chr_x[i];
				chr_ptr[i] <= ss_st.chr_ptr[i];
				chr_col[i] <= ss_st.chr_col[i];
			end
			for (int k = 0; k < 16; k++) begin
				quad_ptr[k] <= ss_st.quad_ptr[k];
				quad_col[k] <= ss_st.quad_col[k];
			end
			for (int c = 0; c < 9; c++) begin
				hgrid[c]  <= ss_st.hgrid[c];
				hgrid8[c] <= ss_st.hgrid8[c];
			end
			for (int c = 0; c < 10; c++)
				vgrid[c] <= ss_st.vgrid[c];
		end
	end

	// ------------------------------------------------------------------
	// Major system: 12 chars and 4 quads share one LSS bus, adder, ROM and
	// shift register
	// ------------------------------------------------------------------

	wire [7:0] cam_dot = dot - CAM_LAG;
	wire       cam_ok  = (dot >= CAM_LAG) & ~hbl & ~vbl;

	logic [11:0] vl_c;              // vertical lock per char
	logic [3:0]  vl_q;              // vertical lock per quad
	logic [11:0] sh_c;              // has shown a row since locking
	logic [3:0]  qprog;             // quad has fired its first char this line
	logic [1:0]  qsub [0:3];        // next char of the quad

	logic [11:0] hm_c;
	logic [3:0]  hm_q;
	logic [3:0]  qsel [0:3];        // quad_ptr index of each firing quad
	logic [11:0] lss;               // wired-OR of every firing object
	logic [4:0]  hm_n;

	always_comb begin
		lss  = 12'd0;
		hm_n = 5'd0;
		for (int i = 0; i < 12; i++) begin
			hm_c[i] = vl_c[i] & cam_ok & (dispen | ~sh_c[i]) & (cam_dot == chr_x[i]);
			if (hm_c[i])
				lss = lss | {chr_col[i], chr_ptr[i]};
			hm_n = hm_n + {4'd0, hm_c[i]};
		end
		for (int q = 0; q < 4; q++) begin
			// A quad still fires with the display off, so it ends on its fourth char.
			hm_q[q] = vl_q[q] & cam_ok & (qprog[q] ? (cam_dot[3:0] == quad_x[q][3:0])
			                                       : (cam_dot == quad_x[q]));
			qsel[q] = {2'(q), qprog[q] ? qsub[q] : 2'd0};
			if (hm_q[q])
				lss = lss | {quad_col[qsel[q]], quad_ptr[qsel[q]]};
			hm_n = hm_n + {4'd0, hm_q[q]};
		end
	end

	wire [8:0] rom_a  = lss[8:0] + {1'b0, vpos[8:1]};
	wire       m_load = |{hm_c, hm_q};
	wire       m_eop  = (rom_a[2:0] == 3'd6) & vpos[0];   // last line of the last row
	wire [7:0] rom_q;

	/* verilator lint_off UNUSEDSIGNAL */
	wire [7:0] rom_q_b;
	/* verilator lint_on UNUSEDSIGNAL */

	o2_bram_dp #(
		.ADDR_WIDTH    (9),
		.DATA_WIDTH    (8),
		.MEM_INIT_FILE (CHR_MIF),
		.SIM_INIT_FILE (CHR_INIT)
	) u_chr (
		.clk_i     (clk),
		.addr_a_i  (rom_a),
		.wren_a_i  (1'b0),
		.wdata_a_i (8'h00),
		.q_a_o     (rom_q),
		.addr_b_i  (rom_wr_addr),
		.wren_b_i  (rom_wr_en),
		.wdata_b_i (rom_wr_data),
		.q_b_o     (rom_q_b)
	);

	logic [7:0] msr;                // major shift register, MSB first
	logic [2:0] mcol;
	logic [2:0] mcnt;               // dots still to come after the current one
	logic       hbl_q;

	wire hbl_rise = tick & hbl & ~hbl_q;

	// Line bit 8 must be clear for a vertical match.
	wire line_ok = ~vpos[8] & ~vbl;

	// The 8244 draws no char or quad above line 0Eh; the 8245 does.
	wire mj_line = line_ok & ((VARIANT != 8244) | (vpos[7:0] >= 8'h0E));

	always_ff @(posedge clk) begin
		if (t_odd) begin
			if (m_load) begin
				msr  <= rom_q;
				mcol <= lss[11:9];
				mcnt <= 3'd7;
			end else begin
				msr <= {msr[6:0], 1'b0};
				if (mcnt != 3'd0)
					mcnt <= mcnt - 3'd1;
			end

			for (int i = 0; i < 12; i++) begin
				if (vbl || (hm_c[i] && m_eop)) begin
					vl_c[i] <= 1'b0;
					sh_c[i] <= 1'b0;
				end else begin
					if (mj_line && vpos[7:0] == {chr_y[i], 1'b0})
						vl_c[i] <= 1'b1;
					if (hm_c[i] && dispen)
						sh_c[i] <= 1'b1;
				end
			end

			// The fourth char of a quad ends the whole quad.
			for (int q = 0; q < 4; q++) begin
				if (vbl)
					vl_q[q] <= 1'b0;
				else if (hm_q[q] && qprog[q] && qsub[q] == 2'd3 && m_eop)
					vl_q[q] <= 1'b0;
				else if (mj_line && vpos[7:0] == {quad_y[q], 1'b0})
					vl_q[q] <= 1'b1;

				if (vbl) begin
					qprog[q] <= 1'b0;
					qsub[q]  <= 2'd0;
				end else if (hm_q[q]) begin
					qprog[q] <= !(qprog[q] && qsub[q] == 2'd3);
					qsub[q]  <= qprog[q] ? qsub[q] + 2'd1 : 2'd1;
				end
			end
		end

		if (hbl_rise) begin
			for (int q = 0; q < 4; q++) begin
				qprog[q] <= 1'b0;
				qsub[q]  <= 2'd0;
			end
		end

		if (tick)
			hbl_q <= hbl;

		if (ss_load) begin
			msr   <= 8'h00;
			mcol  <= 3'd0;
			mcnt  <= 3'd0;
			hbl_q <= hbl;
			vl_c  <= 12'd0;
			vl_q  <= 4'd0;
			sh_c  <= 12'd0;
			qprog <= 4'd0;
			for (int q = 0; q < 4; q++)
				qsub[q] <= 2'd0;
		end
	end

	// ------------------------------------------------------------------
	// Minor system: four sprites, each with its own pattern RAM, row counter
	// and shift register
	// ------------------------------------------------------------------

	logic [3:0] vl_s;               // vertical lock
	logic [3:0] sh_s;               // has shown a row since locking
	logic [3:0] s_run;              // first row loaded, row counter running
	logic [2:0] s_row  [0:3];
	logic [1:0] s_line [0:3];       // line within the row
	logic [1:0] s_pend [0:3];       // ticks until a delayed load
	logic [7:0] ssr    [0:3];       // LSB first
	logic [1:0] s_ph   [0:3];       // ticks since the last shift

	logic [3:0] hm_s;
	logic [1:0] s_dly  [0:3];       // load delay in ticks for this row
	logic [3:0] s_go;               // load this tick
	logic [3:0] s_shift;            // this row starts late
	logic [3:0] s_last;             // last line of the row
	logic [3:0] spr_pos_wr;         // CPU writes this sprite's Y or X

	always_comb begin
		for (int i = 0; i < 4; i++) begin
			hm_s[i]    = vl_s[i] & cam_ok & (dispen | ~sh_s[i]) & (cam_dot == spr_x[i]) & t_odd;
			// Even rows move by X9 xor S, odd rows by X9.
			s_shift[i] = s_row[i][0] ? spr_a[i][0] : (spr_a[i][0] ^ spr_a[i][1]);
			s_dly[i]   = !s_shift[i] ? 2'd0 : (spr_a[i][2] || !X9_HALF) ? 2'd2 : 2'd1;
			s_go[i]    = tick & (dispen | ~sh_s[i]) & ((hm_s[i] && s_dly[i] == 2'd0) || s_pend[i] == 2'd1);
			s_last[i]  = s_line[i] == (spr_a[i][2] ? 2'd3 : 2'd1);
			spr_pos_wr[i] = acc_wr && is_obj && !dispen && acc_addr[7:4] == 4'h0
			                && acc_addr[3:2] == 2'(i) && !acc_addr[1];
		end
	end

	always_ff @(posedge clk) begin
		for (int i = 0; i < 4; i++) begin
			if (t_odd && line_ok && vpos[7:0] == spr_y[i])
				vl_s[i] <= 1'b1;
			if (s_go[i] && dispen)
				sh_s[i] <= 1'b1;
			if (spr_pos_wr[i] && !acc_addr[0]) begin
				vl_s[i] <= 1'b0;
				sh_s[i] <= 1'b0;
			end

			if (hm_s[i] && s_dly[i] != 2'd0)
				s_pend[i] <= s_dly[i];
			else if (tick && s_pend[i] != 2'd0)
				s_pend[i] <= s_pend[i] - 2'd1;

			if (s_go[i]) begin
				ssr[i]  <= spr_shape[{2'(i), s_row[i]}];
				s_ph[i] <= 2'd0;
			end else if (tick) begin
				if (s_ph[i] == (spr_a[i][2] ? 2'd3 : 2'd1)) begin
					ssr[i]  <= {1'b0, ssr[i][7:1]};
					s_ph[i] <= 2'd0;
				end else begin
					s_ph[i] <= s_ph[i] + 2'd1;
				end
			end

			// Rows advance at the start of horizontal blanking, every
			// second line, or every fourth when double size.
			if (hbl_rise && s_run[i]) begin
				s_line[i] <= s_last[i] ? 2'd0 : s_line[i] + 2'd1;
				if (s_last[i])
					s_row[i] <= s_row[i] + 3'd1;
			end

			// The match starts the row counter, so a row whose load is
			// delayed into HBL still counts that HBL.
			if (hm_s[i])
				s_run[i] <= 1'b1;
			if (s_go[i] && s_row[i] == 3'd7 && s_last[i]) begin
				vl_s[i]   <= 1'b0;
				sh_s[i]   <= 1'b0;
				s_run[i]  <= 1'b0;
				s_row[i]  <= 3'd0;
				s_line[i] <= 2'd0;
			end

			if (tick && vbl) begin
				vl_s[i]   <= 1'b0;
				sh_s[i]   <= 1'b0;
				s_run[i]  <= 1'b0;
				s_row[i]  <= 3'd0;
				s_line[i] <= 2'd0;
				s_pend[i] <= 2'd0;
			end

			// Writing X or Y restarts the row counter; Y also drops the lock.
			if (spr_pos_wr[i]) begin
				s_run[i]  <= 1'b0;
				s_row[i]  <= 3'd0;
				s_line[i] <= 2'd0;
				s_pend[i] <= 2'd0;
			end

			if (ss_load) begin
				vl_s[i]   <= 1'b0;
				sh_s[i]   <= 1'b0;
				s_run[i]  <= 1'b0;
				s_row[i]  <= 3'd0;
				s_line[i] <= 2'd0;
				s_pend[i] <= 2'd0;
				ssr[i]    <= 8'h00;
				s_ph[i]   <= 2'd0;
			end
		end
	end

	// ------------------------------------------------------------------
	// Grid: 9 x 8 boxes of 16 dots by 24 lines from (GRID_X0, GRID_Y0).
	// Horizontal bars are 3 lines, vertical bars 2 dots, or 16 when wide.
	// ------------------------------------------------------------------

	wire [7:0] gx     = dot - GRID_X0;
	wire       gx_ok  = (dot >= GRID_X0) && (gx[7:4] <= 4'd9);
	wire [3:0] gcol   = gx[7:4];
	wire       g_node = gx_ok && (gx[3:0] < 4'd2);    // on a vertical bar position

	wire [8:0] gy     = vpos - GRID_Y0;
	wire       gy_ok  = (vpos >= GRID_Y0);
	logic [3:0] grow;               // box row 0-8
	logic       g_top;              // first 8 lines of the row

	// Rows are 24 lines: split gy / 8 into row and eighth.
	always_comb begin
		grow  = 4'd15;
		g_top = 1'b0;
		for (int r = 0; r < 9; r++) begin
			if (gy[8:3] == 6'(3*r)) begin
				grow  = 4'(r);
				g_top = 1'b1;
			end else if (gy[8:3] == 6'(3*r + 1) || gy[8:3] == 6'(3*r + 2)) begin
				grow = 4'(r);
			end
		end
	end

	wire g_hbar = gy_ok && g_top && (gy[2:0] < 3'd3) && (grow <= 4'd8);
	wire g_vrow = gy_ok && (grow <= 4'd7);

	function automatic logic hbit(input logic [3:0] c, input logic [3:0] r);
		if (c > 4'd8)
			hbit = 1'b0;
		else if (r == 4'd8)
			hbit = hgrid8[c];
		else
			hbit = hgrid[c][r[2:0]];
	endfunction

	wire g_seg  = (gx_ok && hbit(gcol, grow))
	            | (g_node && gcol != 4'd0 && hbit(gcol - 4'd1, grow));
	wire g_h    = griden & g_hbar & (g_seg | (g_node & reg_ctrl[6]));
	wire g_v    = griden & g_vrow & gx_ok & vgrid[gcol][grow[2:0]]
	            & (reg_ctrl[7] | (gx[3:0] < 4'd2));

	// ------------------------------------------------------------------
	// Priority, outputs and collisions
	// ------------------------------------------------------------------

	logic [3:0] vid_s;
	logic       vid_m;
	logic [7:0] obj;                // {major, CX, h grid, v grid, sprite 3-0}
	logic [5:0] prev;               // grid and sprites one tick ago
	logic [7:0] coll_en;            // lit and enabled
	logic [7:0] coll_set;
	logic [3:0] nz;                 // lit single-size sprites
	logic       ext_set;
	logic       r_n, g_n, b_n, l_n;

	always_comb begin
		for (int i = 0; i < 4; i++)
			vid_s[i] = ssr[i][0] & dispen & active;
		vid_m = msr[7] & dispen & active;
		obj   = {vid_m, cx & active, g_h & active, g_v & active, vid_s};

		// Sprite 0 over 1 over 2 over 3, over chars, over grid, over background.
		{r_n, g_n, b_n, l_n} = {reg_color[5], reg_color[4], reg_color[3], 1'b0};
		if (obj[5] | obj[4])
			{r_n, g_n, b_n, l_n} = {reg_color[2], reg_color[1], reg_color[0], reg_color[6]};
		if (vid_m)
			{r_n, g_n, b_n, l_n} = {mcol[0], mcol[1], mcol[2], 1'b1};
		for (int i = 3; i >= 0; i--) begin
			if (vid_s[i])
				{r_n, g_n, b_n, l_n} = {spr_a[i][3], spr_a[i][4], spr_a[i][5], 1'b1};
		end

		// Each lit object flags every other lit object it is enabled
		// against. The two grid bits ignore each other.
		coll_en  = obj & reg_coll_en;
		coll_set = obj & {|(coll_en & 8'h7F), |(coll_en & 8'hBF),
		                  |(coll_en & 8'hCF), |(coll_en & 8'hCF),
		                  |(coll_en & 8'hF7), |(coll_en & 8'hFB),
		                  |(coll_en & 8'hFD), |(coll_en & 8'hFE)};

		// A char touching grid or a sprite on its left, and a single-size
		// sprite touching the grid on its left, also count.
		for (int i = 0; i < 4; i++)
			nz[i] = obj[i] & ~spr_a[i][2];
		if (COLL_EDGE) begin
			if (obj[7]) begin
				if (|(reg_coll_en[5:0] & prev))
					coll_set[7] = 1'b1;
				if (reg_coll_en[7])
					coll_set[5:0] = coll_set[5:0] | prev;
			end
			if (|(reg_coll_en[5:4] & prev[5:4]))
				coll_set[3:0] = coll_set[3:0] | nz;
			if (|(reg_coll_en[3:0] & nz))
				coll_set[5:4] = coll_set[5:4] | prev[5:4];
		end

		ext_set = reg_ctrl[4] & obj[6] & (|{obj[7], obj[5:0]});
	end

	wire m_ovl = t_odd & m_load & dispen & ((mcnt != 3'd0) | (hm_n > 5'd1));

	always_ff @(posedge clk) begin
		if (tick) begin
			{pix_r, pix_g, pix_b, pix_l} <= {r_n, g_n, b_n, l_n};
			prev <= obj[5:0];
		end

		// A read clears; anything found on the same clock stays.
		coll_det <= ((acc_rd && is_coll) ? 8'd0 : coll_det) | (tick ? coll_set : 8'd0);
		stat_ovl <= ((acc_rd && is_status) ? 2'd0 : stat_ovl)
		          | {m_ovl, tick & ext_set};

		if (ss_load) begin
			coll_det <= ss_st.coll_det;
			stat_ovl <= ss_st.stat_ovl;
			prev     <= 6'd0;
			{pix_r, pix_g, pix_b, pix_l} <= 4'b0000;
		end
	end


	// synthesis translate_off
	initial begin
		if (VARIANT != 8244 && VARIANT != 8245)
			$fatal(1, "i8244_gfx: VARIANT must be 8244 or 8245");
	end
	// synthesis translate_on
endmodule
