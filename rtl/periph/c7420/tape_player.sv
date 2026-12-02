// Copyright (c) 2026 Jamie Blanks

// C7420 cassette recorder and tape input, at the J2 socket: plays a mounted
// tape image into the IC769 comparator outputs and records CSAVE back into
// it. The REM line gates the tape: nothing moves while the motor is off.
//
//   image (hps_io disk slot) ──512-byte blocks──> buffer ──┬─> byte stream modulator ─┐
//                                                          └─> WAV samples ── high-pass ┤
//   IC766 D0, D1 ──> recorder (the ROM's own byte rules) ──> buffer          window ──> CMP_HI#, CMP_LO#
//                                                                           envelope ─> CASS_DATA (D7)
//
// Image kinds, picked when it is mounted:
//   RIFF WAVE   PCM, 8-bit unsigned or 16-bit signed, first channel, any rate
//               up to 65535, stepped by a phase accumulator
//   0xFF first  raw tape bytes as the ROM writes them, played with its own
//               timing: a 1531 T gap (its 1435 T delay and loop steps, 34006 T
//               a byte), start 1, eight bits LSB first, two stop 0s; a 1 is
//               four 4.8 kHz cycles (2947 T), a 0 2976 T of silence
//   other       silence; a blank (zero-filled) image to record into
//
// CSAVE writes bytes at the tape position while the motor runs, into any
// image but a WAV. Unwritten bytes stay as they were, so a zero-filled image
// holds the recording followed by zeros. Mounting again rewinds.
//
// Front end (boards/c7420.md): the window is +-0.49 V around the bias, with
// sample full scale taken as +-2 V at J2-2. A sample outside the window is
// activity; activity holds ACT_DET for 0.226 ms (ACT_RC climbing back to
// 1.63 V), and D7 rises once ACT_DET has been up 0.35 ms (C855 past 3.0 V;
// the computed 0.46 ms sits 0.1 V from the threshold, so 5% parts swing it)
// and falls with ACT_DET. WAV samples first pass the input coupling
// (C852, a 2.2 kHz high-pass). The byte stream's square tone never sits
// inside the window, so it drives the comparators directly.
//
// Saved: the tape position, the modulator's byte and bit phase, the WAV
// sample phase, the recorder and the front end. The block buffer is not: a
// load empties it, and ss_busy then holds the machine stopped until the
// position's block, the next one and the byte the player wants are back, so
// the machine never runs on a missing block. ss_busy is also high while a
// mount is parsed and while an SD transfer runs. The image description is
// not saved either; it belongs to the mounted image.

module tape_player
	import periph_pkg::*;
#(
	parameter integer SS_BASE   = 416,        // SSW_C7420_TAPE
	parameter bit     SAVESTATE = 1'b1        // 0: no savestate words, ss_busy 0
) (
	input  logic        clk,
	input  logic        ce,             // Z80 CLK rising, 3.547 MHz

	// C7420 J2 side
	input  logic        rem_drv_i,      // IC766 pin 2: motor
	input  logic        save_d1_i,      // IC766 pin 7: MIC weight 2
	input  logic        save_d0_n_i,    // IC766 pin 11: MIC weight 1
	output logic        cmp_hi_n_o,     // IC769 pin 1: 0 = input above the window
	output logic        cmp_lo_n_o,     // IC769 pin 2: 0 = input below the window
	output logic        cass_data_o,    // IC769 pin 14: 1 = signal present

	// hps_io disk slot 0, 512-byte blocks
	input  logic        img_mounted,
	input  logic        img_readonly,
	input  logic [63:0] img_size,
	output logic [31:0] sd_lba,
	output logic [5:0]  sd_blk_cnt,
	output logic        sd_rd,
	output logic        sd_wr,
	input  logic        sd_ack,
	input  logic [13:0] sd_buff_addr,
	input  logic [7:0]  sd_buff_dout,
	output logic [7:0]  sd_buff_din,
	input  logic        sd_buff_wr,

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout,
	output logic        ss_busy         // a load's refill, a mount's parse or an SD transfer
);
	// Times in Z80 clocks.
	localparam logic [10:0] T_GAP   = 11'd1531;     // 1435 T delay plus the byte routine's own steps
	localparam logic [11:0] T_ONE   = 12'd2947;
	localparam logic [11:0] T_ZERO  = 12'd2976;
	localparam logic [8:0]  T_HALF  = 9'd368;
	localparam logic [9:0]  T_HOLD  = 10'd802;
	localparam logic [10:0] T_RISE  = 11'd1240;
	localparam logic [9:0]  T_QUIET = 10'd760;      // 20 polls of D7 = 0
	localparam logic [12:0] T_FIRST = 13'd4450;     // start edge to the middle of bit 0
	localparam logic [12:0] T_CELL  = 13'd2962;
	localparam logic [22:0] F_CE    = 23'd3547000;

	localparam logic signed [7:0]  TONE   = 8'sd96;
	localparam logic signed [17:0] WINDOW = 18'sd1984;  // 31, six fraction bits

	typedef enum logic [1:0] { F_NONE, F_SILENT, F_BYTES, F_WAV } fmt_e;

	logic [31:0] size;
	assign size = (img_size[63:32] != 32'd0) ? 32'hFFFF_FFFF : img_size[31:0];

	//------------------------------------------------------------------
	// Saved state
	//------------------------------------------------------------------

	logic [31:0] pos;                // next byte of the image
	logic [22:0] acc;                // WAV sample phase

	tape_mod_e   mstate;
	logic [3:0]  idx;                // 0 start, 1-8 data, 9-10 stop
	logic [11:0] cell_cnt;
	logic [8:0]  tone_cnt;
	logic        tone_hi;
	logic [7:0]  cur_byte;
	logic        have;               // cur_byte holds the next byte to send

	logic        rec_mode;
	tape_dec_e   dstate;
	logic [9:0]  quiet;
	logic [12:0] dcnt;
	logic [3:0]  dk;
	logic [7:0]  dshift;
	logic        wpend;
	logic [7:0]  wbyte;

	logic signed [17:0] y;           // front end
	logic signed [7:0]  x_prev;
	logic [9:0]         hold;
	logic [10:0]        rise;

	tape_state_t ss_live, ss_st;
	logic        ss_load;

	always_comb begin
		ss_live          = '0;
		ss_live.y        = y;
		ss_live.x_prev   = x_prev;
		ss_live.hold     = hold;
		ss_live.rise     = rise;
		ss_live.wbyte    = wbyte;
		ss_live.wpend    = wpend;
		ss_live.dshift   = dshift;
		ss_live.dk       = dk;
		ss_live.dcnt     = dcnt;
		ss_live.quiet    = quiet;
		ss_live.dstate   = dstate;
		ss_live.rec_mode = rec_mode;
		ss_live.have     = have;
		ss_live.cur_byte = cur_byte;
		ss_live.tone_hi  = tone_hi;
		ss_live.tone_cnt = tone_cnt;
		ss_live.cell_cnt = cell_cnt;
		ss_live.idx      = idx;
		ss_live.mstate   = mstate;
		ss_live.acc      = acc;
		ss_live.pos      = pos;
	end

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (TAPE_PLAYER_SS_BITS),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk     (clk),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (ss_dout),
		.live    (ss_live),
		.saved   (ss_st),
		.load    (ss_load)
	);

	//------------------------------------------------------------------
	// Image description, from the mount (not saved: it belongs to the image)
	//------------------------------------------------------------------

	fmt_e        fmt;
	logic [31:0] data_start, data_end;
	logic [15:0] rate;
	logic [3:0]  align;              // bytes per sample frame
	logic        wide;               // 16-bit samples

	//------------------------------------------------------------------
	// Block buffer: block b of the image sits in half b[0].
	//------------------------------------------------------------------

	typedef enum logic [2:0] {
		P_IDLE, P_MAGIC, P_WAVE, P_CHUNK_ID, P_CHUNK_SIZE, P_FMT, P_SKIP, P_DONE
	} parse_e;
	parse_e      pstate;
	logic        parsing;
	assign parsing = (pstate != P_IDLE);

	logic [22:0] tag [2];
	logic [1:0]  valid, dirty;
	logic [31:0] nblk;
	assign nblk = {9'd0, size[31:9]} + {31'd0, |size[8:0]};

	logic [9:0]  a_addr;
	logic        a_we;
	logic [7:0]  a_wdata, a_q;
	logic        b_half, b_load;
	logic [7:0]  b_q;

	o2_bram_dp #(
		.ADDR_WIDTH (10),
		.DATA_WIDTH (8)
	) u_buf (
		.clk_i     (clk),
		.addr_a_i  (a_addr),
		.wren_a_i  (a_we),
		.wdata_a_i (a_wdata),
		.q_a_o     (a_q),
		.addr_b_i  ({b_half, sd_buff_addr[8:0]}),
		.wren_b_i  (b_load & sd_ack & sd_buff_wr),
		.wdata_b_i (sd_buff_dout),
		.q_b_o     (b_q)
	);

	assign sd_buff_din = b_q;
	assign sd_blk_cnt  = 6'd0;

	// One byte read: the address the player wants and whether it has it.
	logic [31:0] faddr, faddr_q;
	logic        fpres, fpres_q, fok;
	logic [7:0]  fdata;

	function automatic logic holds(input logic [22:0] t, input logic v, input logic [22:0] blk);
		return v && t == blk;
	endfunction

	assign fpres = holds(tag[faddr[9]], valid[faddr[9]], faddr[31:9]) && faddr < size;
	assign fok   = fpres_q && faddr_q == faddr;
	assign fdata = a_q;

	// A recorded byte lands on a ce once its block is in; it takes the port
	// and the read waits a clk. Nothing lands on a WAV.
	logic        wr_go;
	assign wr_go   = ce && wpend && fmt != F_WAV && holds(tag[pos[9]], valid[pos[9]], pos[31:9]) && pos < size;
	assign a_we    = wr_go && !img_readonly;
	assign a_addr  = wr_go ? pos[9:0] : faddr[9:0];
	assign a_wdata = wbyte;

	always_ff @(posedge clk) begin
		faddr_q <= faddr;
		fpres_q <= fpres && !wr_go && !img_mounted;
	end

	// Block manager: keep the position's block and the next one loaded,
	// write dirty halves back before reuse and whenever the motor is off.
	// A load empties the buffer (dirty halves are still written back); no
	// transfer starts while it is under way.
	typedef enum logic [2:0] { B_IDLE, B_RD_REQ, B_RD, B_WR_REQ, B_WR } blk_e;
	blk_e        bstate;
	logic [22:0] cur_blk, nxt_blk;
	logic        h_cur, h_nxt;
	logic        miss_cur, miss_nxt;
	logic [31:0] lba;
	logic        ack_q;
	logic [31:0] ppos;               // the mount parser's byte

	assign cur_blk  = parsing ? ppos[31:9] : pos[31:9];
	assign nxt_blk  = cur_blk + 23'd1;
	assign h_cur    = cur_blk[0];
	assign h_nxt    = nxt_blk[0];
	assign miss_cur = (fmt != F_NONE || parsing) && {9'd0, cur_blk} < nblk && !holds(tag[h_cur], valid[h_cur], cur_blk);
	assign miss_nxt = (fmt != F_NONE || parsing) && {9'd0, nxt_blk} < nblk && !holds(tag[h_nxt], valid[h_nxt], nxt_blk);
	assign sd_lba   = lba;
	assign sd_rd    = (bstate == B_RD_REQ);
	assign sd_wr    = (bstate == B_WR_REQ);
	assign b_load   = (bstate == B_RD);

	always_ff @(posedge clk) begin
		ack_q <= sd_ack;
		if (a_we)
			dirty[pos[9]] <= 1'b1;
		if (img_mounted) begin
			bstate <= B_IDLE;
			valid  <= 2'b00;
			dirty  <= 2'b00;
		end else begin
			case (bstate)
				B_IDLE: if (!ss_rst) begin
					if (miss_cur) begin
						b_half <= h_cur;
						lba    <= dirty[h_cur] ? {9'd0, tag[h_cur]} : {9'd0, cur_blk};
						bstate <= dirty[h_cur] ? B_WR_REQ : B_RD_REQ;
						if (!dirty[h_cur]) begin
							tag[h_cur]   <= cur_blk;
							valid[h_cur] <= 1'b0;
						end else begin
							dirty[h_cur] <= 1'b0;
						end
					end else if (miss_nxt) begin
						b_half <= h_nxt;
						lba    <= dirty[h_nxt] ? {9'd0, tag[h_nxt]} : {9'd0, nxt_blk};
						bstate <= dirty[h_nxt] ? B_WR_REQ : B_RD_REQ;
						if (!dirty[h_nxt]) begin
							tag[h_nxt]   <= nxt_blk;
							valid[h_nxt] <= 1'b0;
						end else begin
							dirty[h_nxt] <= 1'b0;
						end
					end else if (!rem_drv_i && |dirty) begin
						b_half <= dirty[0] ? 1'b0 : 1'b1;
						lba    <= {9'd0, dirty[0] ? tag[0] : tag[1]};
						bstate <= B_WR_REQ;
						if (dirty[0]) dirty[0] <= 1'b0;
						else          dirty[1] <= 1'b0;
					end
				end
				B_RD_REQ: if (sd_ack) bstate <= B_RD;
				B_RD: if (ack_q && !sd_ack) begin
					valid[b_half] <= 1'b1;
					bstate        <= B_IDLE;
				end
				B_WR_REQ: if (sd_ack) bstate <= B_WR;
				B_WR: if (ack_q && !sd_ack) bstate <= B_IDLE;
				default: bstate <= B_IDLE;
			endcase
			if (SAVESTATE && ss_rst)
				valid <= 2'b00;
		end
	end

	//------------------------------------------------------------------
	// Mount: tell the kinds apart and read a WAV's fmt and data chunks.
	//------------------------------------------------------------------

	/* verilator lint_off UNUSEDSIGNAL */
	logic [31:0] pword;              // last four bytes, newest on top
	/* verilator lint_on UNUSEDSIGNAL */
	logic [31:0] chunk_id;
	logic [4:0]  pn;                 // bytes taken in this field
	logic [31:0] field;
	logic [32:0] skip_to, chunk_end;
	logic [15:0] fmt_tag, bits;
	logic        is_data, take;

	assign field     = {fdata, pword[31:8]};
	assign chunk_end = {1'b0, ppos} + 33'd1 + {1'b0, field};
	assign take  = fok && (pstate == P_MAGIC || pstate == P_WAVE || pstate == P_CHUNK_ID ||
	                       pstate == P_CHUNK_SIZE || pstate == P_FMT);

	//------------------------------------------------------------------
	// Byte stream modulator, WAV stepping, recorder (ce) and position
	//------------------------------------------------------------------

	logic        run, play_bytes, play_wav;
	logic        cur_bit;
	logic [11:0] cell_len;
	logic signed [7:0] level;        // the byte stream at J2-2
	logic signed [7:0] sample;       // the WAV at J2-2
	logic        sample_ok;
	logic        rtone;
	logic [23:0] acc_sum;

	assign run        = rem_drv_i && !rec_mode && !rtone && !parsing;
	assign play_bytes = run && fmt == F_BYTES;
	assign play_wav   = run && fmt == F_WAV;
	assign cur_bit    = (mstate == M_BIT) && (idx == 4'd0 || (idx <= 4'd8 && cur_byte[idx[2:0] - 3'd1]));
	assign cell_len   = cur_bit ? T_ONE : T_ZERO;
	assign level      = !play_bytes || !cur_bit ? 8'sd0 : tone_hi ? TONE : -TONE;
	assign rtone      = rem_drv_i && !save_d0_n_i;
	assign acc_sum    = {1'b0, acc} + {8'd0, rate};

	// Byte wanted next: the parser's, the byte stream's, or the WAV sample's
	// high byte.
	always_comb begin
		if (parsing)
			faddr = ppos;
		else if (fmt == F_WAV)
			faddr = pos + {31'd0, wide};
		else
			faddr = pos;
	end

	always_ff @(posedge clk) begin
		if (img_mounted) begin
			pos      <= 32'd0;
			acc      <= 23'd0;
			mstate   <= M_GAP;
			idx      <= 4'd0;
			cell_cnt <= 12'd0;
			tone_cnt <= 9'd0;
			tone_hi  <= 1'b1;
			have     <= 1'b0;
			rec_mode <= 1'b0;
			dstate   <= D_QUIET;
			quiet    <= 10'd0;
			wpend    <= 1'b0;
			fmt      <= F_NONE;
			pstate   <= (img_size != 64'd0) ? P_MAGIC : P_IDLE;
			ppos     <= 32'd0;
			pn       <= 5'd0;
			is_data  <= 1'b0;
			fmt_tag  <= 16'd0;
			bits     <= 16'd0;
			align    <= 4'd0;
			rate     <= 16'd0;
		end else if (ss_load) begin
			pos      <= ss_st.pos;
			acc      <= ss_st.acc;
			mstate   <= ss_st.mstate;
			idx      <= ss_st.idx;
			cell_cnt <= ss_st.cell_cnt;
			tone_cnt <= ss_st.tone_cnt;
			tone_hi  <= ss_st.tone_hi;
			cur_byte <= ss_st.cur_byte;
			have     <= ss_st.have;
			rec_mode <= ss_st.rec_mode;
			dstate   <= ss_st.dstate;
			quiet    <= ss_st.quiet;
			dcnt     <= ss_st.dcnt;
			dk       <= ss_st.dk;
			dshift   <= ss_st.dshift;
			wpend    <= ss_st.wpend;
			wbyte    <= ss_st.wbyte;
		end else if (parsing) begin
			// One byte at a time through the buffer, little-endian fields.
			if (take) begin
				pword <= field;
				pn    <= pn + 5'd1;
				ppos  <= ppos + 32'd1;
				case (pstate)
					P_MAGIC: begin
						if (pn == 5'd0 && fdata != 8'h52) begin                    // not 'R'
							fmt    <= (fdata == 8'hFF) ? F_BYTES : F_SILENT;
							pstate <= P_IDLE;
						end else if (pn == 5'd3) begin
							pn     <= 5'd0;
							pstate <= (field == 32'h4646_4952) ? P_WAVE : P_DONE;  // "RIFF"
						end
					end
					P_WAVE: if (pn == 5'd7) begin                                // size, "WAVE"
						pn     <= 5'd0;
						pstate <= (field == 32'h4556_4157) ? P_CHUNK_ID : P_DONE;
					end
					P_CHUNK_ID: if (pn == 5'd3) begin
						chunk_id <= field;
						pn       <= 5'd0;
						pstate   <= P_CHUNK_SIZE;
					end
					P_CHUNK_SIZE: if (pn == 5'd3) begin
						pn <= 5'd0;
						if (chunk_id == 32'h6174_6164) begin                     // "data"
							data_start <= ppos + 32'd1;
							data_end   <= (chunk_end > {1'b0, size}) ? size : chunk_end[31:0];
							is_data    <= 1'b1;
							pstate     <= P_DONE;
						end else begin
							skip_to <= chunk_end + {32'd0, field[0]};
							pstate  <= (chunk_id == 32'h2074_6D66) ? P_FMT : P_SKIP;  // "fmt "
						end
					end
					P_FMT: begin
						// tag 0-1, channels 2-3, rate 4-7, byte rate 8-11, align 12-13, bits 14-15
						if (pn == 5'd1)  fmt_tag <= field[31:16];
						if (pn == 5'd7)  rate    <= (field[31:16] == 16'd0) ? field[15:0] : 16'd0;
						if (pn == 5'd13) align   <= (field[31:20] == 12'd0) ? field[19:16] : 4'd0;
						if (pn == 5'd15) begin
							bits   <= field[31:16];
							pstate <= P_SKIP;
						end
					end
					default: ;
				endcase
			end
			// A chunk running past the image or backwards ends the search.
			if (pstate == P_SKIP) begin
				pn <= 5'd0;
				if (skip_to[32] || skip_to[31:0] < ppos) begin
					pstate <= P_DONE;
				end else begin
					ppos   <= skip_to[31:0];
					pstate <= P_CHUNK_ID;
				end
			end else if (pstate == P_DONE) begin
				pstate <= P_IDLE;
				// PCM, or WAVE_FORMAT_EXTENSIBLE taken as PCM
				if (is_data && (fmt_tag == 16'd1 || fmt_tag == 16'hFFFE) && (bits == 16'd8 || bits == 16'd16) &&
				    align != 4'd0 && rate != 16'd0) begin
					fmt  <= F_WAV;
					wide <= bits == 16'd16;
				end else begin
					fmt <= F_SILENT;
				end
			end else if (ppos >= size) begin
				fmt    <= F_SILENT;
				pstate <= P_IDLE;
			end
		end else begin
			if (wr_go) begin
				wpend <= 1'b0;
				pos   <= pos + 32'd1;
			end else if (ce && wpend && (pos >= size || fmt == F_WAV)) begin
				wpend <= 1'b0;
			end

			if (ce) begin
				// Recorder: D0 high is tone (0x81, 0x83), low silence (0x80).
				if (!rem_drv_i)
					rec_mode <= 1'b0;
				else if (rtone)
					rec_mode <= 1'b1;
				case (dstate)
					D_QUIET: begin
						if (rtone && quiet == T_QUIET) begin
							dstate <= D_BITS;
							dcnt   <= T_FIRST;
							dk     <= 4'd0;
						end
						quiet <= rtone ? 10'd0 : (quiet == T_QUIET) ? quiet : quiet + 10'd1;
					end
					D_BITS: begin
						if (dcnt != 13'd1) begin
							dcnt <= dcnt - 13'd1;
						end else begin
							dcnt <= T_CELL;
							dk   <= dk + 4'd1;
							if (dk != 4'd8) begin
								dshift <= {rtone, dshift[7:1]};
							end else begin
								dstate <= D_QUIET;
								quiet  <= 10'd0;
								wpend  <= 1'b1;
								wbyte  <= dshift;
							end
						end
					end
					default: dstate <= D_QUIET;
				endcase

				// A recording moves the tape on its own; play restarts at a byte.
				if (rtone && !rec_mode) begin
					mstate   <= M_GAP;
					cell_cnt <= 12'd0;
					have     <= 1'b0;
				end

				if (play_bytes) begin
					if (mstate == M_GAP) begin
						if (!have && fok) begin
							cur_byte <= fdata;
							have     <= 1'b1;
							pos      <= pos + 32'd1;
						end
						if (cell_cnt != {1'b0, T_GAP} - 12'd1) begin
							cell_cnt <= cell_cnt + 12'd1;
						end else if (have) begin
							mstate   <= M_BIT;
							idx      <= 4'd0;
							cell_cnt <= 12'd0;
							tone_cnt <= 9'd0;
							tone_hi  <= 1'b1;
						end
					end else begin
						if (tone_cnt == T_HALF - 9'd1) begin
							tone_cnt <= 9'd0;
							tone_hi  <= !tone_hi;
						end else begin
							tone_cnt <= tone_cnt + 9'd1;
						end
						if (cell_cnt != cell_len - 12'd1) begin
							cell_cnt <= cell_cnt + 12'd1;
						end else begin
							cell_cnt <= 12'd0;
							tone_cnt <= 9'd0;
							tone_hi  <= 1'b1;
							if (idx == 4'd10) begin
								mstate <= M_GAP;
								have   <= 1'b0;
							end else begin
								idx <= idx + 4'd1;
							end
						end
					end
				end

				if (play_wav && pos < data_start) begin
					pos <= data_start;
				end else if (play_wav && pos < data_end) begin
					if (acc_sum >= {1'b0, F_CE}) begin
						acc <= acc_sum[22:0] - F_CE;
						pos <= pos + {28'd0, align};
					end else begin
						acc <= acc_sum[22:0];
					end
				end
			end
		end
	end

	//------------------------------------------------------------------
	// WAV sample: the first channel's top byte at pos.
	//------------------------------------------------------------------

	logic [31:0] sample_pos;

	always_ff @(posedge clk) begin
		if (img_mounted || ss_load) begin
			sample_ok  <= 1'b0;
			sample     <= 8'sd0;
			sample_pos <= 32'd0;
		end else if (fmt == F_WAV && !parsing) begin
			if (sample_pos != pos)
				sample_ok <= 1'b0;
			if (fok && (!sample_ok || sample_pos != pos)) begin
				sample     <= wide ? $signed(fdata) : $signed(fdata ^ 8'h80);
				sample_ok  <= 1'b1;
				sample_pos <= pos;
			end
		end
	end

	//------------------------------------------------------------------
	// ss_busy: an SD transfer, a parse, or a block or the byte the player
	// wants still missing, as after a load. Every one ends without target
	// enables, so a stopped machine waits for it.
	//------------------------------------------------------------------

	logic byte_wait;

	assign byte_wait = !parsing && (fmt == F_BYTES || fmt == F_WAV) && faddr < size &&
	                   (!fok || (fmt == F_WAV && !sample_ok));

	always_ff @(posedge clk)
		ss_busy <= SAVESTATE && (ss_rst || parsing || bstate != B_IDLE || miss_cur || miss_nxt || byte_wait);

	//------------------------------------------------------------------
	// Front end: coupling, window comparators, signal-present envelope.
	//------------------------------------------------------------------

	logic signed [7:0]  x;
	logic               act_hi, act_lo, act, det;

	assign x      = (play_wav && pos >= data_start && pos < data_end) ? sample : 8'sd0;
	assign act_hi = (fmt == F_WAV) ? (y > WINDOW)  : (level > 8'sd31);
	assign act_lo = (fmt == F_WAV) ? (y < -WINDOW) : (level < -8'sd31);
	assign act    = act_hi || act_lo;
	assign det    = act || hold != 10'd0;

	always_ff @(posedge clk) begin
		if (ss_load) begin
			y      <= $signed(ss_st.y);
			x_prev <= $signed(ss_st.x_prev);
			hold   <= ss_st.hold;
			rise   <= ss_st.rise;
		end else if (ce) begin
			// y += 64 (x - x_prev) - y / 256: C852 into about 72 us
			y      <= y + ((18'(x) - 18'(x_prev)) <<< 6) - (y >>> 8);
			x_prev <= x;
			hold   <= act ? T_HOLD : (hold != 10'd0) ? hold - 10'd1 : 10'd0;
			rise   <= !det ? 11'd0 : (rise == T_RISE) ? T_RISE : rise + 11'd1;
		end
	end

	assign cmp_hi_n_o  = !act_hi;
	assign cmp_lo_n_o  = !act_lo;
	assign cass_data_o = (rise == T_RISE);

	/* verilator lint_off UNUSEDSIGNAL */
	logic unused;
	assign unused = ^{save_d1_i, sd_buff_addr[13:9]};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule
