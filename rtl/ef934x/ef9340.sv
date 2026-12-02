// Copyright (c) 2026 Jamie Blanks

// Thomson EF9340 VIN: timing generator, display automaton and access
// automaton of the EF9340/EF9341 display pair.
//
// CLK runs at half the dot rate. Four CLK make a window of 8 dots, 56
// windows a line, 262 or 312 lines a frame (R6). Every CLK edge is a step,
// so a window has eight half-clock steps h0-h7, h0 on the rise that opens
// it. Line counting starts at window 0, 12 half-clocks before the TL fall;
// TT is low on the first two lines.
//
// The display automaton owns the bus in windows 12-51 of display lines
// (lines 40-289, or 32-241 with R6 = 0) while R0 = 1. Each window reads
// the page word, then the slice:
//
//   h     0   1   2   3   4   5   6   7   0
//   ADR   =page=========X=slice===========X
//   SM    ‾‾‾‾\_________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾   code latched at the rise
//   SG    ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_____________/   slice latched at the rise
//
// The slice comes out as dots in the next window, each dot half a clock
// after its step. All other windows belong to the access automaton,
// which runs at most one internal cycle per window once VE has fallen and
// risen again:
//
//   h      0   1   2   3   4   5   6
//   R/WI   ‾‾‾‾\_______________/‾‾‾‾‾   write cycles only
//   SM/SG  ‾‾‾‾\_______________/‾‾‾‾‾   write (read: rises at h6)
//   ST     ‾‾‾‾‾‾‾‾\_______________/‾   write (read: rises at h5)
//
// A slice transfer takes two windows in a row: a page read at the cursor
// (SM only, no ST, SM rising at h5), then the slice cycle with NT on ADR0-3
// and the extension bit on ADR4.

module ef9340 #(
	parameter integer SS_BASE   = 192,       // SSW_VIN
	parameter bit     SAVESTATE = 1'b1       // 0: no savestate words
) (
	input  logic       clk,
	input  logic       ce,          // CLK rising (G7400: CK_VIN, already gated by the board)
	input  logic       ce_fall,     // CLK falling

	input  logic [7:0] a_i,         // 36-40 A0-A4, 2 A5, 3 A6, 22 A7
	input  logic       ve_n_i,      // 6   VE
	input  logic       c_t_i,       // 7   C/T, latched on the VE fall
	output logic       b_o,         // 8   B (blue)
	output logic       g_o,         // 9   G
	output logic       r_o,         // 10  R
	output logic       i_o,         // 11  I (boxing)
	output logic       sm_n_o,      // 12  SM
	output logic       sg_n_o,      // 13  SG
	output logic       st_n_o,      // 14  ST
	output logic       r_wi_o,      // 15  R/WI, 1 = read
	output logic       tt_n_o,      // 16  TT
	input  logic       syt_i,       // 17  SYT
	input  logic [7:5] b_i,         // 18 B7, 19 B6, 20 B5
	input  logic       res_n_i,     // 23  RES
	output logic       tl_o,        // 25  TL
	output logic [9:0] adr_o,       // 26 ADR9 ... 35 ADR0

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout,
	output logic        ss_busy         // an access, or a display fetch and its dots, in flight
);
	import ef934x_pkg::*;

	// Internal cycle running in the current access window.
	localparam [2:0] OP_NONE = 3'd0;
	localparam [2:0] OP_CMD  = 3'd1;   // mailbox to VIN
	localparam [2:0] OP_WMP  = 3'd2;   // mailbox to page memory
	localparam [2:0] OP_RMP  = 3'd3;   // page memory to mailbox
	localparam [2:0] OP_WSL1 = 3'd4;   // page read before a slice write
	localparam [2:0] OP_RSL1 = 3'd5;   // page read before a slice read
	localparam [2:0] OP_WSL2 = 3'd6;   // mailbox to character generator
	localparam [2:0] OP_RSL2 = 3'd7;   // character generator to mailbox

	// Registers loaded by commands
	logic [7:0] r_reg, m_reg;
	logic [5:0] cx;
	logic [4:0] cy;
	logic [5:0] y0;
	logic       tl_force;           // RES was low; held until LOAD R

	// Access automaton
	logic       ve_q, req, req_ct, req_arm;
	logic [2:0] op;
	logic       ext_acc;            // extension bit from the slice op's page read

	// Timing generator
	logic [2:0] hc;                 // half-clock step in the window
	logic [5:0] win;                // window in the line
	logic [8:0] ln;                 // line in the frame, 0 = line 1
	logic [6:0] fc;                 // frame count; bit 6 is the blink phase
	logic       disp_line;
	logic       dwin;               // this window belongs to the display automaton
	logic       syt_s, syt_hit;

	// Display rows
	logic       svc;                // service row (row 31) is showing
	logic [4:0] row;
	logic [3:0] slice;
	logic       zoom, zhalf;        // zoomed rows show each slice on two lines
	logic       hpar, row_dh;       // H parity of this row; a double-height window seen
	logic [5:0] col;

	// Window just read, decoded when its slice arrives
	logic [6:0] attr_q;
	logic [3:0] typ_q;              // {B7, B6, B5, A7}
	logic       cur_q, ul_slice, wpar, last_dw, dpend;
	logic [2:0] c0s;                // serial background colour
	logic       ul, conc, box;      // serial underline, conceal and boxing
	logic [3:0] dw_hi;              // right half of the last pattern taken

	// Dots being shown
	logic [7:0] pat_q;
	logic [2:0] c0_q, c1_q;
	logic       visl_q, visr_q, dvalid;

	// Page address of column x, row y.
	function automatic logic [9:0] page_addr(input logic [5:0] x, input logic [4:0] y);
		if (y[4:3] == 2'b11)
			page_addr = {2'b11, x[5:3], 2'b11, x[2:0]};
		else if (x[5])
			page_addr = {2'b11, y[2:0], y[4:3], x[2:0]};
		else
			page_addr = {y, x[4:0]};
	endfunction

	// Rows 0-23 wrap at 23, rows 24-31 at 31.
	function automatic logic [4:0] row_inc(input logic [4:0] y);
		row_inc = (y == 5'd23 || y == 5'd31) ? 5'd0 : y + 5'd1;
	endfunction

	// Double height: slice s of the upper (hp = 0) or lower half of a pattern
	// stretched to 20 lines by tripling slice 0, doubling 1-8, keeping 9.
	function automatic logic [3:0] dh_slice(input logic hp, input logic [3:0] s);
		logic [4:0] t;
		/* verilator lint_off UNUSEDSIGNAL */
		logic [4:0] u;
		/* verilator lint_on UNUSEDSIGNAL */
		t = hp ? {1'b0, s} + 5'd10 : {1'b0, s};
		u = t - 5'd1;
		dh_slice = (t == 5'd0) ? 4'd0 : u[4:1];
	endfunction

	function automatic logic [7:0] dbl(input logic [3:0] p);
		dbl = {p[3], p[3], p[2], p[2], p[1], p[1], p[0], p[0]};
	endfunction

	function automatic logic bus_disp(input logic [5:0] w);
		bus_disp = r_reg[0] & disp_line & (w >= 6'd12) & (w <= 6'd51);
	endfunction

	// Step decode
	wire       ev     = ce | ce_fall;
	wire [2:0] nh     = ce ? {hc[2:1] + 2'd1, 1'b0} : {hc[2:1], 1'b1};
	wire       wwrap  = ce & (hc[2:1] == 2'd3);
	wire [5:0] nwin   = (win == 6'd55) ? 6'd0 : win + 6'd1;
	wire       lwrap  = wwrap & (win == 6'd55);
	wire [5:0] cw     = wwrap ? nwin : win;

	// TL edges trail the window grid by 12 half-clocks (inferred). Locked to
	// an 8245 by the G7400 board, this puts the picture where Videopac+
	// games line up their 8245 objects in EF9340 boxes; on window
	// boundaries it lands 12 half-clocks right of them.
	localparam [8:0] TL_LAG = 9'd12;
	wire [8:0] npos   = {cw, nh};
	wire [8:0] tl_q   = (npos >= TL_LAG) ? npos - TL_LAG : npos + 9'd448 - TL_LAG;
	wire       tl_new = tl_force | (r_reg[5] ? (tl_q >= 9'd424 || tl_q < 9'd104) : (tl_q >= 9'd32));

	wire [8:0] ln_first = r_reg[6] ? 9'd39  : 9'd31;
	wire [8:0] ln_lastd = r_reg[6] ? 9'd288 : 9'd240;
	wire [8:0] ln_end   = r_reg[6] ? 9'd311 : 9'd261;
	wire [8:0] nln      = (syt_hit || ln == ln_end) ? 9'd0 : ln + 9'd1;
	wire       nln_disp = (nln >= ln_first) && (nln <= ln_lastd);

	wire [9:0] cur_addr = page_addr(cx, cy);

	// Next access cycle, chosen at h0 of an access window.
	wire       acc_win   = ~bus_disp(cw);
	wire       next_free = ~bus_disp(cw + 6'd1);
	logic [2:0] req_op;
	always_comb begin
		if (req_ct)
			req_op = OP_CMD;
		else begin
			case (m_reg[7:5])
				3'b000, 3'b010: req_op = OP_WMP;
				3'b001, 3'b011: req_op = OP_RMP;
				3'b100:         req_op = OP_WSL1;
				3'b101:         req_op = OP_RSL1;
				default:        req_op = OP_NONE;    // illegal mode
			endcase
		end
	end
	wire two_win  = (req_op == OP_WSL1) || (req_op == OP_RSL1);
	wire op_busy  = (op == OP_WSL1) || (op == OP_RSL1);
	wire op_start = acc_win & req & req_arm & (~two_win | next_free) & ~op_busy;
	logic [2:0] op_new;
	always_comb begin
		if (op == OP_WSL1)
			op_new = OP_WSL2;
		else if (op == OP_RSL1)
			op_new = OP_RSL2;
		else if (op_start)
			op_new = req_op;
		else
			op_new = OP_NONE;
	end

	// Page word on the bus at the SM rise of a display window
	wire       now_del   = ~a_i[7] & b_i[7] & ~b_i[6] & ~b_i[5];
	wire       now_alpha = ~a_i[7] & ~now_del;
	wire       now_ext   = b_i[7] & (b_i[6] | b_i[5]);
	wire [3:0] now_slice = (now_alpha & a_i[4]) ? dh_slice(hpar, slice) : slice;

	// Decode of the window whose slice is on A at the SG rise
	wire w_del   = ~typ_q[0] & typ_q[3] & ~typ_q[2] & ~typ_q[1];
	wire w_ill   =  typ_q[0] & typ_q[3] & ~typ_q[2] & ~typ_q[1];
	wire w_alpha = ~typ_q[0] & ~w_del;
	wire w_gfx   =  typ_q[0] & ~w_ill;
	wire w_rev   = w_alpha & attr_q[6];
	wire blink   = r_reg[7] & fc[6];
	// S = 0 blinks: the pattern is cleared on alternate phases, the other
	// phase for reversed characters, never at the cursor.
	wire w_hide  = r_reg[7] & (w_alpha | w_gfx) & ~attr_q[3] & ~cur_q & (fc[6] ^ w_rev);
	wire w_inv   = w_rev ^ (cur_q & ~blink);
	wire w_dark  = (r_reg[2] & conc) | (svc & ~r_reg[3]);

	// Double width spreads one pattern over a W even and a W odd window. The
	// W odd window shows the right half of the W even window's pattern; its
	// own code only gives its attributes.
	logic [7:0] w_raw, w_base, w_pat;
	always_comb begin
		if (w_alpha && attr_q[5] && wpar)
			w_raw = {dw_hi, 4'h0};
		else if (w_del || w_ill || (w_alpha && !typ_q[3] && ul && ul_slice))
			w_raw = 8'hFF;
		else
			w_raw = a_i;
		w_base = (w_hide ? 8'h00 : w_raw) ^ {8{w_inv}};
		if (w_alpha && attr_q[5])
			w_pat = wpar ? dbl(w_base[7:4]) : dbl(w_base[3:0]);
		else
			w_pat = w_base;
	end
	wire [2:0] w_c0 = (w_alpha | w_ill) ? c0s : attr_q[6:4];

	// Dot shown at this step: the one from the step before.
	wire [2:0] dot_idx = nh - 3'd1;
	wire       dot_vis = dvalid & (dot_idx[2] ? visr_q : visl_q);
	wire [2:0] dot_rgb = pat_q[dot_idx] ? c1_q : c0_q;

	// Saved state: display row, registers, the access automaton, the beam
	// and TL. A save is taken while ss_busy is low, so the column, serial
	// attributes, window decode, dots and strobes load fixed values: the
	// column and serial attributes are only read in display windows and are
	// cleared at the line wrap before the next one, the window decode is
	// rewritten at h4 before its slice is used, and TT follows the line.
	ef9340_state_t ss_live, ss_st;
	logic          ss_load;

	// The freeze waits for this to fall: no access running or waiting, no
	// display window being read and no dots from one still showing.
	assign ss_busy = (op != OP_NONE) | req | dwin | dpend | dvalid | i_o;

	// TT is set at each line wrap; it powers up high.
	/* verilator lint_off PROCASSINIT */
	logic tt_q = 1'b1;
	/* verilator lint_on PROCASSINIT */
	assign tt_n_o = tt_q;

	always_ff @(posedge clk)
		ve_q <= ve_n_i;

	// Registers, cursor and access automaton
	always_ff @(posedge clk) begin
		if (ss_load) begin
			r_reg    <= ss_st.r_reg;
			m_reg    <= ss_st.m_reg;
			cx       <= ss_st.cx;
			cy       <= ss_st.cy;
			y0       <= ss_st.y0;
			tl_force <= ss_st.tl_force;
			req      <= ss_st.req;
			req_ct   <= ss_st.req_ct;
			req_arm  <= ss_st.req_arm;
			op       <= ss_st.op;
			ext_acc  <= ss_st.ext_acc;
			syt_s    <= ss_st.syt_s;
			syt_hit  <= ss_st.syt_hit;
		end else begin
			if (ev && nh == 3'd0) begin
				op <= op_new;
				if (op_start)
					req <= 1'b0;
				if (cw == 6'd11) begin
					syt_s <= syt_i;
					if (syt_s && !syt_i)
						syt_hit <= 1'b1;
				end
				if (lwrap)
					syt_hit <= 1'b0;
			end

			if (ev && nh == 3'd5) begin
				case (op)
					OP_CMD: begin
						case (b_i)
							3'b000: begin cx <= 6'd0; cy <= a_i[4:0]; end
							3'b001: cy <= a_i[4:0];
							3'b010: cx <= a_i[5:0];
							3'b011: begin
								if (cx == 6'd39 || cx == 6'd47 || cx == 6'd55 || cx == 6'd63) begin
									cx <= 6'd0;
									cy <= row_inc(cy);
								end else
									cx <= cx + 6'd1;
							end
							3'b100: m_reg <= a_i;
							3'b101: begin r_reg <= a_i; tl_force <= 1'b0; end
							3'b110: y0 <= a_i[5:0];
							default: ;
						endcase
					end
					OP_WSL1, OP_RSL1: ext_acc <= now_ext;
					default: ;
				endcase
			end

			if (ev && nh == 3'd6) begin
				case (op)
					OP_WMP, OP_RMP: begin
						if (!m_reg[6]) begin
							if (cx == 6'd39 || cx == 6'd47 || cx == 6'd55 || cx == 6'd63) begin
								cx <= 6'd0;
								cy <= row_inc(cy);
							end else
								cx <= cx + 6'd1;
						end
					end
					OP_WSL2, OP_RSL2:
						m_reg[3:0] <= (m_reg[3:0] == 4'd9) ? 4'd0 : m_reg[3:0] + 4'd1;
					default: ;
				endcase
			end

			// A new request replaces one that is still waiting.
			if (ve_q && !ve_n_i) begin
				req     <= 1'b1;
				req_ct  <= c_t_i;
				req_arm <= 1'b0;
			end else if (!ve_q && ve_n_i)
				req_arm <= 1'b1;

			if (!res_n_i)
				tl_force <= 1'b1;
		end
	end

	// Timing generator and display rows
	always_ff @(posedge clk) begin
		if (ss_load) begin
			hc        <= ss_st.hc;
			win       <= ss_st.win;
			ln        <= ss_st.ln;
			fc        <= ss_st.fc;
			disp_line <= ss_st.disp_line;
			dwin      <= ss_st.dwin;
			svc       <= ss_st.svc;
			row       <= ss_st.row;
			slice     <= ss_st.slice;
			zoom      <= ss_st.zoom;
			zhalf     <= ss_st.zhalf;
			hpar      <= ss_st.hpar;
			row_dh    <= ss_st.row_dh;
			col       <= 6'd0;
		end else if (ev) begin
			hc <= nh;
			if (wwrap) begin
				win  <= nwin;
				dwin <= bus_disp(nwin);
			end

			if (nh == 3'd4 && dwin) begin
				col <= col + 6'd1;
				if (now_alpha && a_i[4])
					row_dh <= 1'b1;
			end

			if (lwrap) begin
				ln        <= nln;
				disp_line <= nln_disp;
				col       <= 6'd0;
				if (nln == 9'd0)
					fc <= fc + 7'd1;
				if (nln == ln_first) begin
					svc    <= 1'b1;
					row    <= 5'd31;
					slice  <= 4'd0;
					zoom   <= 1'b0;
					zhalf  <= 1'b0;
					hpar   <= 1'b0;
					row_dh <= 1'b0;
				end else if (nln_disp && disp_line) begin
					if (zoom && !zhalf)
						zhalf <= 1'b1;
					else begin
						zhalf <= 1'b0;
						if (slice == 4'd9) begin
							slice  <= 4'd0;
							hpar   <= row_dh ? ~hpar : 1'b0;
							row_dh <= 1'b0;
							if (svc) begin
								svc  <= 1'b0;
								row  <= y0[4:0];
								zoom <= y0[5];
							end else
								row <= row_inc(row);
						end else
							slice <= slice + 4'd1;
					end
				end
			end
		end
	end

	// Bus strobes, window decode and dots
	always_ff @(posedge clk) begin
		if (ss_load) begin
			tl_o     <= ss_st.tl_o;
			tt_q     <= (ss_st.ln > 9'd1);
			sm_n_o   <= 1'b1;
			sg_n_o   <= 1'b1;
			st_n_o   <= 1'b1;
			r_wi_o   <= 1'b1;
			adr_o    <= 10'd0;
			{b_o, g_o, r_o, i_o} <= 4'd0;
			dvalid   <= 1'b0;
			pat_q    <= 8'd0;
			c0_q     <= 3'd0;
			c1_q     <= 3'd0;
			visl_q   <= 1'b0;
			visr_q   <= 1'b0;
			dpend    <= 1'b0;
			attr_q   <= 7'd0;
			typ_q    <= 4'd0;
			cur_q    <= 1'b0;
			ul_slice <= 1'b0;
			wpar     <= 1'b0;
			last_dw  <= 1'b0;
			c0s      <= 3'd0;
			ul       <= 1'b0;
			conc     <= 1'b0;
			box      <= 1'b0;
			dw_hi    <= 4'h0;
		end else if (ev) begin
			{b_o, g_o, r_o} <= dot_vis ? dot_rgb : 3'b000;
			i_o  <= dot_vis;
			tl_o <= tl_new;

			case (nh)
				3'd0: begin
					if (dpend) begin
						sg_n_o <= 1'b1;
						dpend  <= 1'b0;
						pat_q  <= w_pat;
						dw_hi  <= w_raw[7:4];
						c0_q   <= w_dark ? 3'd0 : w_c0;
						c1_q   <= w_dark ? 3'd0 : attr_q[2:0];
						visl_q <= ~r_reg[1] | box;
						visr_q <= ~r_reg[1] | (w_del ? a_i[1] : box);
						dvalid <= 1'b1;
						if (w_del) begin
							ul   <= a_i[2];
							box  <= a_i[1];
							conc <= a_i[0];
						end
						if (w_del || w_gfx)
							c0s <= attr_q[6:4];
					end else
						dvalid <= 1'b0;

					if (bus_disp(cw))
						adr_o <= page_addr(col, row);
					else begin
						case (op_new)
							OP_WMP, OP_RMP, OP_WSL1, OP_RSL1: adr_o <= cur_addr;
							OP_WSL2, OP_RSL2: adr_o <= {5'd0, ext_acc, m_reg[3:0]};
							default: ;
						endcase
					end

					if (lwrap) begin
						tt_q    <= (nln > 9'd1);
						wpar    <= 1'b0;
						last_dw <= 1'b0;
						c0s     <= 3'd0;
						ul      <= 1'b0;
						conc    <= 1'b0;
						box     <= 1'b0;
					end
				end

				3'd1: begin
					if (dwin)
						sm_n_o <= 1'b0;
					case (op)
						OP_CMD:                   r_wi_o <= 1'b0;
						OP_WMP:                   begin sm_n_o <= 1'b0; r_wi_o <= 1'b0; end
						OP_RMP, OP_WSL1, OP_RSL1: sm_n_o <= 1'b0;
						OP_WSL2:                  begin sg_n_o <= 1'b0; r_wi_o <= 1'b0; end
						OP_RSL2:                  sg_n_o <= 1'b0;
						default: ;
					endcase
				end

				3'd2: begin
					case (op)
						OP_CMD, OP_WMP, OP_RMP, OP_WSL2, OP_RSL2: st_n_o <= 1'b0;
						default: ;
					endcase
				end

				3'd4: begin
					if (dwin) begin
						sm_n_o   <= 1'b1;
						attr_q   <= a_i[6:0];
						typ_q    <= {b_i, a_i[7]};
						adr_o    <= {5'd0, now_ext, now_slice};
						ul_slice <= now_slice == 4'd9;
						cur_q    <= r_reg[4] && col == cx && row == cy;
						wpar     <= last_dw & ~wpar;
						last_dw  <= now_alpha & a_i[5];
					end
				end

				3'd5: begin
					if (dwin) begin
						sg_n_o <= 1'b0;
						dpend  <= 1'b1;
					end
					case (op)
						OP_CMD:           r_wi_o <= 1'b1;
						OP_WMP:           begin sm_n_o <= 1'b1; r_wi_o <= 1'b1; end
						OP_RMP, OP_RSL2:  st_n_o <= 1'b1;
						OP_WSL1, OP_RSL1: sm_n_o <= 1'b1;
						OP_WSL2:          begin sg_n_o <= 1'b1; r_wi_o <= 1'b1; end
						default: ;
					endcase
				end

				3'd6: begin
					case (op)
						OP_CMD, OP_WMP, OP_WSL2: st_n_o <= 1'b1;
						OP_RMP:                  sm_n_o <= 1'b1;
						OP_RSL2:                 sg_n_o <= 1'b1;
						default: ;
					endcase
				end

				default: ;
			endcase
		end

		// RES drives TL high at once, with or without CLK.
		if (!ss_load && !res_n_i)
			tl_o <= 1'b1;
	end

	// Savestate words from SS_BASE up

	always_comb begin
		ss_live           = '0;
		ss_live.svc       = svc;
		ss_live.row       = row;
		ss_live.slice     = slice;
		ss_live.zoom      = zoom;
		ss_live.zhalf     = zhalf;
		ss_live.hpar      = hpar;
		ss_live.row_dh    = row_dh;
		ss_live.r_reg     = r_reg;
		ss_live.m_reg     = m_reg;
		ss_live.cx        = cx;
		ss_live.cy        = cy;
		ss_live.y0        = y0;
		ss_live.tl_force  = tl_force;
		ss_live.req       = req;
		ss_live.req_ct    = req_ct;
		ss_live.req_arm   = req_arm;
		ss_live.op        = op;
		ss_live.ext_acc   = ext_acc;
		ss_live.syt_s     = syt_s;
		ss_live.syt_hit   = syt_hit;
		ss_live.tl_o      = tl_o;
		ss_live.dwin      = dwin;
		ss_live.disp_line = disp_line;
		ss_live.fc        = fc;
		ss_live.ln        = ln;
		ss_live.win       = win;
		ss_live.hc        = hc;
	end

	// Power-on: registers clear, TL high, the service row next.
	function automatic ef9340_state_t ss_default();
		ss_default      = '0;
		ss_default.svc  = 1'b1;
		ss_default.row  = 5'd31;
		ss_default.tl_o = 1'b1;
	endfunction

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (EF9340_SS_BITS),
		.DEFAULT   (EF9340_SS_BITS'(ss_default())),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk(clk), .ss_din(ss_din), .ss_addr(ss_addr), .ss_wren(ss_wren), .ss_rst(ss_rst),
		.ss_dout(ss_dout), .live(ss_live), .saved(ss_st), .load(ss_load)
	);
endmodule
