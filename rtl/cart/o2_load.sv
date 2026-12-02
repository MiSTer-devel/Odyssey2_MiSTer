// Copyright (c) 2026 Jamie Blanks

// Board-edge loader: MiSTer file downloads into the cartridge ROM socket and
// the VDC character ROM, and the choice of cartridge board.
//
// ioctl index (low six bits): 0 boot.rom and 1 cartridge; 2 cartridge with
// the XROM board forced (the old "Load XROM" entry, kept for MGLs); 3 VDC
// font, 512 bytes. A .ROM file on index 1 (extension bits 7:6 = 1) also
// forces XROM.
// Bytes past 16 KB are dropped.
//
// A cartridge load runs in four steps while busy_o is high, then pulses
// cold_start_o, since a real cartridge change needs a power cycle:
//
//   1. bytes go into the socket at their file offset; a CRC-32 runs as
//      they arrive
//   2. the CRC and size are looked up in cart_table.svh, and the CRC in
//      the model table (console model and Voice need), one row a clk
//   3. board = OSD choice, else forced XROM, else table row, else size
//      (3K, 6K, 9K, 12K = 3K-bank board; 16K = bank latch; others standard);
//      pin B = OSD choice, else table row, else the board's own wiring
//   4. the socket is rewritten from the top down into the chip image the
//      board reads, and the rest of the chip is set to FF as on an erased
//      EPROM:
//        packed 3K banks   bank n at 4096 n + 0x400, the first 1K of each
//                          page FF (the image a 27128 holds)
//        12K bank latch    a 4K chip at 0x0000 and again at 0x1000, the
//                          8K chip at 0x2000 (latch value = 2K page)
//        anything else     in place
//      Every copy reads below the address it writes, so top-down never
//      reads a byte it has already moved.

module o2_load
	import cart_pkg::*;
(
	input  logic          clk,
	input  logic          ioctl_download,
	/* verilator lint_off UNUSEDSIGNAL */
	input  logic [7:0]    ioctl_index,    // bits 7:6 pick the file extension
	/* verilator lint_on UNUSEDSIGNAL */
	input  logic          ioctl_wr,
	input  logic [24:0]   ioctl_addr,
	input  logic [7:0]    ioctl_dout,
	input  cart_type_e    osd_type_i,     // CART_NONE = detect
	input  logic [1:0]    osd_pin_b_i,    // 1 = grounded, 2 = open, else detect
	output logic [13:0]   rom_wr_addr,
	output logic [7:0]    rom_wr_data,
	output logic          rom_wr_en,
	input  logic [7:0]    rom_rd_data,
	output logic [8:0]    chr_wr_addr,
	output logic [7:0]    chr_wr_data,
	output logic          chr_wr_en,
	output cart_type_e    type_o,
	output logic [1:0]    rom_aw_o,       // fitted chip: 0 = 2K, 1 = 4K, 2 = 8K, 3 = 16K
	output logic          b_gnd_o,
	output logic [14:0]   size_o,         // bytes loaded, at most 16384
	output logic [31:0]   crc_o,          // CRC-32 of the last cart file; 0 before any
	output logic [2:0]    model_o,        // table model (o2_model_e), MT_FALLBACK if none
	output logic [1:0]    voice_o,        // table Voice need, MT_VOICE_NONE if none
	output logic          busy_o,
	output logic          cold_start_o
);
	`include "cart_table.svh"
	`include "model_table.svh"

	localparam int LOOKUP_N = (CART_TABLE_N > MODEL_TABLE_N) ? CART_TABLE_N : MODEL_TABLE_N;

	typedef enum logic [2:0] {
		S_IDLE, S_CART, S_FONT, S_LOOKUP, S_PLAN, S_MOVE, S_WAIT, S_COPY
	} state_e;

	typedef enum logic [1:0] { L_IN_PLACE, L_PAGE3K, L_RALLY12K } layout_e;

	// Values at FPGA configuration; nothing else resets the loader.
	/* verilator lint_off PROCASSINIT */
	state_e      state    = S_IDLE;
	cart_type_e  type_q   = CART_NONE;
	logic [1:0]  aw_q     = 2'd0;
	logic        b_gnd_q  = 1'b0;
	logic [14:0] size_q   = 15'd0;
	logic [31:0] crc_q    = 32'd0;
	logic [2:0]  model_q  = MT_FALLBACK;
	logic [1:0]  voice_q  = MT_VOICE_NONE;
	logic        cold_q   = 1'b0;
	logic        wr_en_q  = 1'b0;
	logic        chr_en_q = 1'b0;
	/* verilator lint_on PROCASSINIT */
	layout_e     layout;
	logic [31:0] crc;
	logic [14:0] size;
	logic        force_xrom;
	logic [9:0]  row;             // shared by both tables
	logic        hit;
	cart_type_e  hit_type;
	logic        hit_b_gnd;
	logic [MODEL_TABLE_DW-1:0] mt_q;
	/* verilator lint_off UNUSEDSIGNAL */
	logic [MODEL_TABLE_DW-1:0] mt_q_b;
	/* verilator lint_on UNUSEDSIGNAL */
	logic        mt_rd;           // mt_q holds model table row (row - 1)
	logic        mt_hit;
	logic [2:0]  mt_model;
	logic [1:0]  mt_voice;
	logic [14:0] dst;             // bit 14 set once the walk passes address 0

	logic [51:0] entry;
	cart_type_e  kind;
	logic [11:0] off;
	logic [1:0]  page;
	logic [14:0] src3k;
	logic [1:0]  chip;

	// CRC-32 (IEEE 802.3, reflected), one byte per call. Unrolled, so each
	// output bit is an XOR of a few input bits.
	function automatic logic [31:0] crc32_step(input logic [31:0] c, input logic [7:0] d);
		logic [31:0] x;
		x = c;
		for (int i = 0; i < 8; i++)
			x = {1'b0, x[31:1]} ^ (32'hEDB8_8320 & {32{x[0] ^ d[i]}});
		return x;
	endfunction

	function automatic cart_type_e size_guess(input logic [14:0] s);
		if (s == 15'd3072 || s == 15'd6144 || s == 15'd9216 || s == 15'd12288)
			return CART_3K;
		if (s == 15'd16384)
			return CART_RALLY;
		return CART_STD;
	endfunction

	// Boards drawn or described with pin B left open.
	function automatic logic board_b_gnd(input cart_type_e t);
		return !(t == CART_RALLY || t == CART_TESTPL || t == CART_C7420);
	endfunction

	function automatic logic [1:0] chip_for(input logic [14:0] s);
		if (s <= 15'd2048) return 2'd0;
		if (s <= 15'd4096) return 2'd1;
		if (s <= 15'd8192) return 2'd2;
		return 2'd3;
	endfunction

	// {crc, model, voice} rows, sorted by CRC; read only.
	o2_bram_dp #(.ADDR_WIDTH(MODEL_TABLE_AW), .DATA_WIDTH(MODEL_TABLE_DW),
		.MEM_INIT_FILE(MODEL_TABLE_MIF), .SIM_INIT_FILE(MODEL_TABLE_MEM)) u_model_table (
		.clk_i(clk), .addr_a_i(row[MODEL_TABLE_AW-1:0]), .wren_a_i(1'b0),
		.wdata_a_i({MODEL_TABLE_DW{1'b0}}), .q_a_o(mt_q),
		.addr_b_i({MODEL_TABLE_AW{1'b0}}), .wren_b_i(1'b0),
		.wdata_b_i({MODEL_TABLE_DW{1'b0}}), .q_b_o(mt_q_b));

	assign entry = cart_table(row[6:0]);
	assign chip  = chip_for(size);
	assign kind  = (osd_type_i != CART_NONE) ? osd_type_i :
	               force_xrom                ? CART_XROM  :
	               hit                       ? hit_type   : size_guess(size);

	// Packed source of a socket byte in a 3K-bank image: 3072 per page.
	assign off   = dst[11:0];
	assign page  = dst[13:12];
	assign src3k = {1'b0, page, 12'd0} - {3'd0, page, 10'd0} + {3'd0, off} - 15'd1024;

	assign busy_o       = (state != S_IDLE);
	assign type_o       = type_q;
	assign rom_aw_o     = aw_q;
	assign b_gnd_o      = b_gnd_q;
	assign size_o       = size_q;
	assign crc_o        = crc_q;
	assign model_o      = model_q;
	assign voice_o      = voice_q;
	assign cold_start_o = cold_q;
	assign rom_wr_en    = wr_en_q;
	assign chr_wr_en    = chr_en_q;

	always_ff @(posedge clk) begin
		wr_en_q      <= 1'b0;
		chr_en_q     <= 1'b0;
		cold_q       <= 1'b0;

		case (state)
			S_IDLE: begin
				if (ioctl_download) begin
					if (ioctl_index[5:0] <= 6'd2) begin
						state      <= S_CART;
						crc        <= 32'hFFFF_FFFF;
						size       <= 15'd0;
						force_xrom <= (ioctl_index[5:0] == 6'd2) || (ioctl_index == 8'h41);
					end else if (ioctl_index[5:0] == 6'd3) begin
						state <= S_FONT;
					end
				end
			end

			S_CART: begin
				if (ioctl_wr) begin
					crc <= crc32_step(crc, ioctl_dout);
					if (ioctl_addr[24:14] == 11'd0) begin
						rom_wr_addr <= ioctl_addr[13:0];
						rom_wr_data <= ioctl_dout;
						wr_en_q     <= 1'b1;
						size        <= {1'b0, ioctl_addr[13:0]} + 15'd1;
					end else begin
						size <= 15'd16384;
					end
				end
				if (!ioctl_download) begin
					state  <= S_LOOKUP;
					row    <= 10'd0;
					hit    <= 1'b0;
					mt_rd  <= 1'b0;
					mt_hit <= 1'b0;
				end
			end

			S_FONT: begin
				if (ioctl_wr && ioctl_addr[24:9] == 16'd0) begin
					chr_wr_addr <= ioctl_addr[8:0];
					chr_wr_data <= ioctl_dout;
					chr_en_q    <= 1'b1;
				end
				if (!ioctl_download)
					state <= S_IDLE;
			end

			// The model table answers a clk late, so the walk runs one row
			// past the longer table.
			S_LOOKUP: begin
				if (row < 10'(CART_TABLE_N) && entry[51:20] == ~crc && entry[19:5] == size) begin
					hit       <= 1'b1;
					hit_type  <= cart_type_e'(entry[4:1]);
					hit_b_gnd <= entry[0];
				end
				mt_rd <= (row < 10'(MODEL_TABLE_N));
				if (mt_rd && mt_q[36:5] == ~crc) begin
					mt_hit   <= 1'b1;
					mt_model <= mt_q[4:2];
					mt_voice <= mt_q[1:0];
				end
				if (row == 10'(LOOKUP_N))
					state <= S_PLAN;
				else
					row <= row + 10'd1;
			end

			S_PLAN: begin
				type_q  <= kind;
				size_q  <= size;
				crc_q   <= ~crc;
				model_q <= mt_hit ? mt_model : MT_FALLBACK;
				voice_q <= mt_hit ? mt_voice : MT_VOICE_NONE;
				b_gnd_q <= (osd_pin_b_i == 2'd1) ? 1'b1 :
				           (osd_pin_b_i == 2'd2) ? 1'b0 :
				           hit                   ? hit_b_gnd : board_b_gnd(kind);
				if (kind == CART_3K && size_guess(size) == CART_3K) begin
					layout   <= L_PAGE3K;
					aw_q     <= (size == 15'd3072) ? 2'd1 : (size == 15'd6144) ? 2'd2 : 2'd3;
					dst      <= (size == 15'd3072) ? 15'h0FFF : (size == 15'd6144) ? 15'h1FFF : 15'h3FFF;
				end else if (kind == CART_RALLY && size == 15'd12288) begin
					layout   <= L_RALLY12K;
					aw_q     <= 2'd3;
					dst      <= 15'h3FFF;
				end else begin
					layout   <= L_IN_PLACE;
					aw_q     <= chip;
					dst      <= {1'b0, chip == 2'd3, chip[1], chip != 2'd0, 11'h7FF};
				end
				state <= S_MOVE;
			end

			// One socket byte per pass, from the top of the chip down.
			S_MOVE: begin
				if (dst[14]) begin
					state  <= S_IDLE;
					cold_q <= 1'b1;
				end else begin
					case (layout)
						L_IN_PLACE: begin
							if (dst < size) begin
								state  <= S_IDLE;
								cold_q <= 1'b1;
							end else begin
								rom_wr_addr <= dst[13:0];
								rom_wr_data <= 8'hFF;
								wr_en_q     <= 1'b1;
								dst         <= dst - 15'd1;
							end
						end
						L_PAGE3K: begin
							if (off < 12'h400 || src3k >= size) begin
								rom_wr_addr <= dst[13:0];
								rom_wr_data <= 8'hFF;
								wr_en_q     <= 1'b1;
								dst         <= dst - 15'd1;
							end else begin
								rom_wr_addr <= src3k[13:0];
								state       <= S_WAIT;
							end
						end
						default: begin
							if (dst < 15'h1000) begin
								state  <= S_IDLE;
								cold_q <= 1'b1;
							end else begin
								rom_wr_addr <= dst[13:0] - 14'h1000;
								state       <= S_WAIT;
							end
						end
					endcase
				end
			end

			S_WAIT: state <= S_COPY;

			S_COPY: begin
				rom_wr_addr <= dst[13:0];
				rom_wr_data <= rom_rd_data;
				wr_en_q     <= 1'b1;
				dst         <= dst - 15'd1;
				state       <= S_MOVE;
			end

			default: state <= S_IDLE;
		endcase
	end
endmodule
