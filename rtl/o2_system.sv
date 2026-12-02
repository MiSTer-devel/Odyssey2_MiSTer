// Copyright (c) 2026 Jamie Blanks

// System top: the four console boards, the cartridge chain, the clock
// enables and the board-edge adapters that stand in for what the FPGA does
// not model (ROM loading, keyboard and pads, colour encoders, audio, the
// savestate path).
//
//   o2_load ──ROM──> cart_slot           o2_bios ──BIOS──> selected 8048
//   o2_clocks ──enables──> selected board, fitted modules
//   board (by model) ──cart_down──> [voice_board] ──> cart_slot | c7010 | c7420
//                    <──cart_up────               <──
//   board ──video──> o2_video     board, voice ──levels──> o2_audio
//   o2_keys <──rows── board ──columns, sticks, RESET──>
//   o2_savestate: ss bus master, park, UI, DDR3
//
// Cold start (FPGA load, model or fit change, cart load, cold_reset, clock
// not ready): hold the machine, copy the BIOS, ss_rst every word to its
// power-on value, then run. While the savestate engine owns the machine,
// the selection inputs hold their last values and cold starts and RESET key
// presses wait until it lets go.

module o2_system
	import o2_pkg::*, cart_pkg::*;
#(
	parameter integer RESET_HOLD   = 0,
	parameter bit     HAS_ODYSSEY3 = 1'b1,
	parameter bit     SAVESTATE    = 1'b1    // 0: no savestate words, regions or engine
) (
	input  logic        clk,
	input  logic        clk_ok,
	input  o2_model_e   model,       // manual model, or the fallback under model_auto
	input  logic        model_auto,  // take the model from the cart table when it names one
	input  logic        voice,       // Voice fitted, unless voice_auto
	input  logic        voice_auto,  // fit the Voice when the cart table says the title uses it
	output o2_model_e   model_eff,   // model the machine runs; the glue's PLL follows it
	output logic        voice_eff,   // the Voice is fitted
	input  logic        c7420_ram32,
	input  cart_type_e  cart_type_osd,
	input  logic [1:0]  pin_b_osd,
	input  logic        cold_reset,
	input  logic        reset_key,
	input  logic        joy_swap,
	input  logic        audio_sep,
	input  logic [1:0]  voice_vol,

	input  logic        ioctl_download,
	input  logic [7:0]  ioctl_index,
	input  logic        ioctl_wr,
	input  logic [24:0] ioctl_addr,
	input  logic [7:0]  ioctl_dout,
	output logic        ioctl_wait,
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
	input  logic [10:0] ps2_key,
	input  logic [31:0] joystick_0,
	input  logic [31:0] joystick_1,
	input  logic [11:0] keypad,          // keys 1-9, 0, CLEAR, ENTER

	input  logic [1:0]  ss_osd_slot,
	input  logic [1:0]  ss_osd_saveload,
	input  logic        ss_to_sd,
	output logic        ss_status_set,
	output logic [1:0]  ss_slot,
	output logic        ss_info_req,
	output logic [7:0]  ss_info,

	output logic        ce_pix,
	output logic [7:0]  vga_r,
	output logic [7:0]  vga_g,
	output logic [7:0]  vga_b,
	output logic        hsync,
	output logic        vsync,
	output logic        hblank,
	output logic        vblank,

	output logic [15:0] audio_l,
	output logic [15:0] audio_r,

	input  logic        ddram_busy,
	output logic [7:0]  ddram_burstcnt,
	output logic [28:0] ddram_addr,
	input  logic [63:0] ddram_dout,
	input  logic        ddram_dout_ready,
	output logic        ddram_rd,
	output logic [63:0] ddram_din,
	output logic [7:0]  ddram_be,
	output logic        ddram_we,

	output logic        dbg_ale,
	output logic        dbg_psen_n,
	output logic        dbg_rd_n,
	output logic        dbg_wr_n,
	output logic [7:0]  dbg_db,
	output logic [3:0]  dbg_p2,
	output logic [3:0]  dbg_rgbl,
	output logic [7:0]  dbg_cart_display
);
	`include "ss_map.svh"
	`include "model_table.svh"

	localparam int B_O2 = 0, B_G7000 = 1, B_G7400 = 2, B_O3 = 3, NB = 4;

	//------------------------------------------------------------------
	// Machine choice
	//------------------------------------------------------------------
	cart_type_e  ld_type;
	logic [1:0]  ld_aw;
	logic        ld_b_gnd, load_busy, load_cold;
	logic [14:0] ld_size;
	logic [31:0] ld_crc;
	logic [2:0]  ld_model;
	logic [1:0]  ld_voice;
	logic        ss_owns;     // the savestate engine owns the machine

	// What the OSD and the cart table ask for: the table decides under Auto
	// when it knows the cart.
	o2_model_e   model_want;
	logic        voice_want;

	assign model_want = (model_auto && ld_model != MT_FALLBACK) ? o2_model_e'(ld_model) : model;
	assign voice_want = voice_auto ? (ld_voice != MT_VOICE_NONE) : voice;

	// The machine runs with these copies of the selection inputs. They hold
	// while the engine owns the machine, so a save or load never sees the
	// model, a fit or the cartridge change under it; the change then starts
	// a cold start.
	/* verilator lint_off PROCASSINIT */
	o2_model_e   mdl        = O2_ODYSSEY2;
	logic        voice_q    = 1'b0;
	logic        ram32_q    = 1'b0;
	cart_type_e  load_type  = CART_NONE;
	logic [1:0]  load_aw    = 2'd0;
	logic        load_b_gnd = 1'b0;
	logic [14:0] load_size  = 15'd0;
	logic [31:0] load_crc   = 32'd0;
	/* verilator lint_on PROCASSINIT */

	always_ff @(posedge clk) begin
		if (!ss_owns) begin
			mdl        <= model_want;
			voice_q    <= voice_want;
			ram32_q    <= c7420_ram32;
			load_type  <= ld_type;
			load_aw    <= ld_aw;
			load_b_gnd <= ld_b_gnd;
			load_size  <= ld_size;
			load_crc   <= ld_crc;
		end
	end

	// A selection input that has not reached its copy yet: no request may
	// start in this clk.
	logic       sel_moved;

	assign sel_moved = (model_want != mdl) || (voice_want != voice_q) || (c7420_ram32 != ram32_q) ||
	                   (ld_type != load_type) || (ld_aw != load_aw) || (ld_b_gnd != load_b_gnd) ||
	                   (ld_size != load_size) || (ld_crc != load_crc);

	logic       plus_model, slot_c7420, slot_c7010, slot_cart, voice_fit, ram32;
	logic [1:0] bsel;
	logic [NB-1:0] bon;

	assign plus_model = (mdl == O2_G7400) || (mdl == O2_JOPAC) || (mdl == O2_ODYSSEY3);
	assign slot_c7420 = (load_type == CART_C7420) && plus_model;
	assign slot_c7010 = (load_type == CART_C7010);
	assign slot_cart  = !slot_c7420 && !slot_c7010;
	assign voice_fit  = voice_q && !slot_c7420;
	assign ram32      = ram32_q && slot_c7420;
	assign model_eff  = mdl;
	assign voice_eff  = voice_fit;

	always_comb begin
		case (mdl)
			O2_G7000, O2_C52:   bsel = 2'(B_G7000);
			O2_G7400, O2_JOPAC: bsel = 2'(B_G7400);
			O2_ODYSSEY3:        bsel = 2'(B_O3);
			default:            bsel = 2'(B_O2);
		endcase
	end

	assign bon = (HAS_ODYSSEY3 || bsel != 2'(B_O3)) ? (4'b0001 << bsel) : 4'b0000;

	//------------------------------------------------------------------
	// Cold start and run gate
	//------------------------------------------------------------------
	typedef enum logic [2:0] { S_WAIT, S_BIOS, S_BIOS_WAIT, S_RST, S_RUN } cold_e;

	/* verilator lint_off PROCASSINIT */
	cold_e      cold_st  = S_WAIT;
	logic [7:0] cfg_q    = 8'd0;
	/* verilator lint_on PROCASSINIT */
	logic [7:0] cfg;
	logic [2:0] rst_cnt;
	logic       bios_start, bios_busy, ss_cold, hold, run;
	logic       ss_stop;
	logic [2:0] cpu_stop;
	logic       cold_req;
	/* verilator lint_off PROCASSINIT */
	logic       cold_pend = 1'b0;   // a cold start asked for while the engine owned the machine
	/* verilator lint_on PROCASSINIT */

	assign cfg      = {mdl, voice_fit, slot_c7010, slot_c7420, ram32, 1'b0};
	assign cold_req = !clk_ok || cold_reset || load_cold || cfg != cfg_q || cold_pend;

	always_ff @(posedge clk) begin
		bios_start <= 1'b0;
		ss_cold    <= 1'b0;
		cfg_q      <= cfg;
		if (ss_owns) begin
			if (cold_req)
				cold_pend <= 1'b1;
		end else if (cold_req) begin
			cold_pend <= 1'b0;
			cold_st   <= S_WAIT;
		end else begin
			case (cold_st)
				S_WAIT:
					if (!load_busy) begin
						cold_st    <= S_BIOS;
						bios_start <= 1'b1;
					end
				S_BIOS:
					cold_st <= S_BIOS_WAIT;
				S_BIOS_WAIT:
					if (!bios_busy) begin
						cold_st <= S_RST;
						ss_cold <= 1'b1;
						rst_cnt <= 3'd0;
					end
				// ss_rst follows for four clk and every ss_reg loads one clk
				// longer; release the machine one idle clk after that.
				S_RST: begin
					rst_cnt <= rst_cnt + 3'd1;
					if (rst_cnt == 3'd6)
						cold_st <= S_RUN;
				end
				default: ;
			endcase
		end
	end

	assign hold = (cold_st != S_RUN) || load_busy;
	assign run  = !hold && !ss_stop;

	//------------------------------------------------------------------
	// Loader, BIOS copy, clocks
	//------------------------------------------------------------------
	logic [13:0] rom_wr_addr;
	logic [7:0]  rom_wr_data, rom_rd_data;
	logic        rom_wr_en;
	logic [8:0]  chr_wr_addr;
	logic [7:0]  chr_wr_data;
	logic        chr_wr_en;

	o2_load u_load (
		.clk            (clk),
		.ioctl_download (ioctl_download),
		.ioctl_index    (ioctl_index),
		.ioctl_wr       (ioctl_wr),
		.ioctl_addr     (ioctl_addr),
		.ioctl_dout     (ioctl_dout),
		.osd_type_i     (cart_type_osd),
		.osd_pin_b_i    (pin_b_osd),
		.rom_wr_addr    (rom_wr_addr),
		.rom_wr_data    (rom_wr_data),
		.rom_wr_en      (rom_wr_en),
		.rom_rd_data    (rom_rd_data),
		.chr_wr_addr    (chr_wr_addr),
		.chr_wr_data    (chr_wr_data),
		.chr_wr_en      (chr_wr_en),
		.type_o         (ld_type),
		.rom_aw_o       (ld_aw),
		.b_gnd_o        (ld_b_gnd),
		.size_o         (ld_size),
		.crc_o          (ld_crc),
		.model_o        (ld_model),
		.voice_o        (ld_voice),
		.busy_o         (load_busy),
		.cold_start_o   (load_cold)
	);

	logic [10:0] bios_wr_addr;
	logic [7:0]  bios_wr_data;
	logic        bios_wr_en;

	o2_bios u_bios (
		.clk         (clk),
		.model       (mdl),
		.start_i     (bios_start),
		.busy_o      (bios_busy),
		.rom_wr_addr (bios_wr_addr),
		.rom_wr_data (bios_wr_data),
		.rom_wr_en   (bios_wr_en)
	);

	// Savestate bus, driven by the engine.
	logic [63:0] ss_din, ss_dout;
	logic [9:0]  ss_addr;
	logic        ss_wren, ss_rst;
	logic [2:0]  ss_mem_type;
	logic [14:0] ss_mem_addr;
	logic [7:0]  ss_mem_din, ss_mem_dout;
	logic        ss_mem_wren;

	logic ce_cpu, ce_cpu_fall, ce_vdc, ce_vdc_fall, ce_xv, ce_xv_fall;
	logic ce_voice, ce_c7010, ce_c7420, ce_c7420_fall;
	logic [63:0] clk_ss;

	o2_clocks u_clocks (
		.clk           (clk),
		.model         (mdl),
		.run           (run),
		.cpu_run       (~cpu_stop),
		.voice_fit     (voice_fit),
		.c7010_fit     (slot_c7010),
		.c7420_fit     (slot_c7420),
		.park          (ss_stop),
		.ce_cpu        (ce_cpu),
		.ce_cpu_fall   (ce_cpu_fall),
		.ce_vdc        (ce_vdc),
		.ce_vdc_fall   (ce_vdc_fall),
		.ce_xv         (ce_xv),
		.ce_xv_fall    (ce_xv_fall),
		.ce_voice      (ce_voice),
		.ce_c7010      (ce_c7010),
		.ce_c7420      (ce_c7420),
		.ce_c7420_fall (ce_c7420_fall),
		.ss_din        (ss_din),
		.ss_addr       (ss_addr),
		.ss_wren       (ss_wren),
		.ss_rst        (ss_rst),
		.ss_dout       (clk_ss)
	);

	//------------------------------------------------------------------
	// Console boards
	//------------------------------------------------------------------
	o2_cart_down_t board_down [NB];
	o2_cart_up_t   board_up;
	o2_video_t     b_video    [NB];
	logic [7:0]    b_kb_row   [NB];
	logic          b_snd      [NB];
	logic [3:0]    b_level    [NB];
	logic [63:0]   b_ss       [NB];
	logic          b_ready    [NB];
	logic          b_window   [NB];
	logic          b_busy     [NB];
	logic [7:0]    b_mem      [NB];
	logic          b_ale      [NB];
	logic          b_rd_n     [NB];
	logic          b_wr_n     [NB];

	logic [7:0] kb_col_n;
	logic [4:0] joy_row0_n, joy_row1_n;
	logic       pad_reset, board_reset_key;
	/* verilator lint_off PROCASSINIT */
	logic       reset_pend = 1'b0;
	/* verilator lint_on PROCASSINIT */

	// A RESET press while the machine is stopped for a savestate would
	// reach no enabled edge; hold it until the CPU's first one afterwards.
	always_ff @(posedge clk) begin
		if ((ss_owns || ss_stop) && (reset_key || pad_reset))
			reset_pend <= 1'b1;
		else if (!ss_owns && ce_cpu)
			reset_pend <= 1'b0;
	end

	assign board_reset_key = reset_key | pad_reset | reset_pend;

	board_odyssey2 #(.RESET_HOLD(RESET_HOLD), .SAVESTATE(SAVESTATE)) u_odyssey2 (
		.clk           (clk),
		.ce_cpu        (ce_cpu      & bon[B_O2]),
		.ce_cpu_fall   (ce_cpu_fall & bon[B_O2]),
		.ce_vdc        (ce_vdc      & bon[B_O2]),
		.ce_vdc_fall   (ce_vdc_fall & bon[B_O2]),
		.ce_xv         (1'b0),
		.ce_xv_fall    (1'b0),
		.opt_sync_tl_i (1'b0),
		.reset_key_i   (board_reset_key),
		.kb_row_n_o    (b_kb_row[B_O2]),
		.kb_col_n_i    (kb_col_n),
		.joy_row0_n_i  (joy_row0_n),
		.joy_row1_n_i  (joy_row1_n),
		.cart_down_o   (board_down[B_O2]),
		.cart_up_i     (board_up),
		.video_o       (b_video[B_O2]),
		.snd_o         (b_snd[B_O2]),
		.snd_level_o   (b_level[B_O2]),
		.bios_wr_addr  (bios_wr_addr),
		.bios_wr_data  (bios_wr_data),
		.bios_wr_en    (bios_wr_en & bon[B_O2]),
		.chr_wr_addr   (chr_wr_addr),
		.chr_wr_data   (chr_wr_data),
		.chr_wr_en     (chr_wr_en),
		.ss_din        (ss_din),
		.ss_addr       (ss_addr),
		.ss_wren       (ss_wren & bon[B_O2]),
		.ss_rst        (ss_rst),
		.ss_dout       (b_ss[B_O2]),
		.ss_ready      (b_ready[B_O2]),
		.ss_window     (b_window[B_O2]),
		.ss_busy       (b_busy[B_O2]),
		.ss_mem_type   (ss_mem_type),
		.ss_mem_addr   (ss_mem_addr),
		.ss_mem_din    (ss_mem_din),
		.ss_mem_wren   (ss_mem_wren & bon[B_O2]),
		.ss_mem_dout   (b_mem[B_O2]),
		.dbg_ale_o     (b_ale[B_O2]),
		.dbg_rd_n_o    (b_rd_n[B_O2]),
		.dbg_wr_n_o    (b_wr_n[B_O2])
	);

	board_g7000 #(.RESET_HOLD(RESET_HOLD), .SAVESTATE(SAVESTATE)) u_g7000 (
		.clk           (clk),
		.ce_cpu        (ce_cpu      & bon[B_G7000]),
		.ce_cpu_fall   (ce_cpu_fall & bon[B_G7000]),
		.ce_vdc        (ce_vdc      & bon[B_G7000]),
		.ce_vdc_fall   (ce_vdc_fall & bon[B_G7000]),
		.ce_xv         (1'b0),
		.ce_xv_fall    (1'b0),
		.opt_sync_tl_i (1'b0),
		.reset_key_i   (board_reset_key),
		.kb_row_n_o    (b_kb_row[B_G7000]),
		.kb_col_n_i    (kb_col_n),
		.joy_row0_n_i  (joy_row0_n),
		.joy_row1_n_i  (joy_row1_n),
		.cart_down_o   (board_down[B_G7000]),
		.cart_up_i     (board_up),
		.video_o       (b_video[B_G7000]),
		.snd_o         (b_snd[B_G7000]),
		.snd_level_o   (b_level[B_G7000]),
		.bios_wr_addr  (bios_wr_addr),
		.bios_wr_data  (bios_wr_data),
		.bios_wr_en    (bios_wr_en & bon[B_G7000]),
		.chr_wr_addr   (chr_wr_addr),
		.chr_wr_data   (chr_wr_data),
		.chr_wr_en     (chr_wr_en),
		.ss_din        (ss_din),
		.ss_addr       (ss_addr),
		.ss_wren       (ss_wren & bon[B_G7000]),
		.ss_rst        (ss_rst),
		.ss_dout       (b_ss[B_G7000]),
		.ss_ready      (b_ready[B_G7000]),
		.ss_window     (b_window[B_G7000]),
		.ss_busy       (b_busy[B_G7000]),
		.ss_mem_type   (ss_mem_type),
		.ss_mem_addr   (ss_mem_addr),
		.ss_mem_din    (ss_mem_din),
		.ss_mem_wren   (ss_mem_wren & bon[B_G7000]),
		.ss_mem_dout   (b_mem[B_G7000]),
		.dbg_ale_o     (b_ale[B_G7000]),
		.dbg_rd_n_o    (b_rd_n[B_G7000]),
		.dbg_wr_n_o    (b_wr_n[B_G7000])
	);

	board_g7400 #(.VARIANT("G7400"), .RESET_HOLD(RESET_HOLD), .SAVESTATE(SAVESTATE)) u_g7400 (
		.clk           (clk),
		.ce_cpu        (ce_cpu      & bon[B_G7400]),
		.ce_cpu_fall   (ce_cpu_fall & bon[B_G7400]),
		.ce_vdc        (1'b0),
		.ce_vdc_fall   (1'b0),
		.ce_xv         (ce_xv       & bon[B_G7400]),
		.ce_xv_fall    (ce_xv_fall  & bon[B_G7400]),
		.opt_sync_tl_i (mdl == O2_JOPAC),
		.reset_key_i   (board_reset_key),
		.kb_row_n_o    (b_kb_row[B_G7400]),
		.kb_col_n_i    (kb_col_n),
		.joy_row0_n_i  (joy_row0_n),
		.joy_row1_n_i  (joy_row1_n),
		.cart_down_o   (board_down[B_G7400]),
		.cart_up_i     (board_up),
		.video_o       (b_video[B_G7400]),
		.snd_o         (b_snd[B_G7400]),
		.snd_level_o   (b_level[B_G7400]),
		.bios_wr_addr  (bios_wr_addr),
		.bios_wr_data  (bios_wr_data),
		.bios_wr_en    (bios_wr_en & bon[B_G7400]),
		.chr_wr_addr   (chr_wr_addr),
		.chr_wr_data   (chr_wr_data),
		.chr_wr_en     (chr_wr_en),
		.ss_din        (ss_din),
		.ss_addr       (ss_addr),
		.ss_wren       (ss_wren & bon[B_G7400]),
		.ss_rst        (ss_rst),
		.ss_dout       (b_ss[B_G7400]),
		.ss_ready      (b_ready[B_G7400]),
		.ss_window     (b_window[B_G7400]),
		.ss_busy       (b_busy[B_G7400]),
		.ss_mem_type   (ss_mem_type),
		.ss_mem_addr   (ss_mem_addr),
		.ss_mem_din    (ss_mem_din),
		.ss_mem_wren   (ss_mem_wren & bon[B_G7400]),
		.ss_mem_dout   (b_mem[B_G7400]),
		.dbg_ale_o     (b_ale[B_G7400]),
		.dbg_rd_n_o    (b_rd_n[B_G7400]),
		.dbg_wr_n_o    (b_wr_n[B_G7400])
	);

	generate
	if (HAS_ODYSSEY3) begin : g_o3
		board_g7400 #(.VARIANT("O3"), .RESET_HOLD(RESET_HOLD), .SAVESTATE(SAVESTATE)) u_odyssey3 (
			.clk           (clk),
			.ce_cpu        (ce_cpu      & bon[B_O3]),
			.ce_cpu_fall   (ce_cpu_fall & bon[B_O3]),
			.ce_vdc        (ce_vdc      & bon[B_O3]),
			.ce_vdc_fall   (ce_vdc_fall & bon[B_O3]),
			.ce_xv         (1'b0),
			.ce_xv_fall    (1'b0),
			.opt_sync_tl_i (1'b0),
			.reset_key_i   (board_reset_key),
			.kb_row_n_o    (b_kb_row[B_O3]),
			.kb_col_n_i    (kb_col_n),
			.joy_row0_n_i  (joy_row0_n),
			.joy_row1_n_i  (joy_row1_n),
			.cart_down_o   (board_down[B_O3]),
			.cart_up_i     (board_up),
			.video_o       (b_video[B_O3]),
			.snd_o         (b_snd[B_O3]),
			.snd_level_o   (b_level[B_O3]),
			.bios_wr_addr  (bios_wr_addr),
			.bios_wr_data  (bios_wr_data),
			.bios_wr_en    (bios_wr_en & bon[B_O3]),
			.chr_wr_addr   (chr_wr_addr),
			.chr_wr_data   (chr_wr_data),
			.chr_wr_en     (chr_wr_en),
			.ss_din        (ss_din),
			.ss_addr       (ss_addr),
			.ss_wren       (ss_wren & bon[B_O3]),
			.ss_rst        (ss_rst),
			.ss_dout       (b_ss[B_O3]),
			.ss_ready      (b_ready[B_O3]),
			.ss_window     (b_window[B_O3]),
			.ss_busy       (b_busy[B_O3]),
			.ss_mem_type   (ss_mem_type),
			.ss_mem_addr   (ss_mem_addr),
			.ss_mem_din    (ss_mem_din),
			.ss_mem_wren   (ss_mem_wren & bon[B_O3]),
			.ss_mem_dout   (b_mem[B_O3]),
			.dbg_ale_o     (b_ale[B_O3]),
			.dbg_rd_n_o    (b_rd_n[B_O3]),
			.dbg_wr_n_o    (b_wr_n[B_O3])
		);
	end else begin : g_no_o3
		assign board_down[B_O3] = O2_CART_DOWN_IDLE;
		assign b_video[B_O3]    = '0;
		assign b_kb_row[B_O3]   = 8'hFF;
		assign b_snd[B_O3]      = 1'b0;
		assign b_level[B_O3]    = 4'd0;
		assign b_ss[B_O3]       = 64'd0;
		assign b_ready[B_O3]    = 1'b1;
		assign b_window[B_O3]   = 1'b0;
		assign b_busy[B_O3]     = 1'b0;
		assign b_mem[B_O3]      = 8'd0;
		assign b_ale[B_O3]      = 1'b0;
		assign b_rd_n[B_O3]     = 1'b1;
		assign b_wr_n[B_O3]     = 1'b1;
	end
	endgenerate

	// The selected board; a model left out by HAS_ODYSSEY3 sees an idle one.
	o2_cart_down_t sel_down;
	o2_video_t     sel_video;
	logic [7:0]    sel_kb_row;
	logic [3:0]    sel_level;
	logic          sel_ready;
	logic          sel_window;
	logic          sel_busy;

	always_comb begin
		sel_down   = O2_CART_DOWN_IDLE;
		sel_video  = '0;
		sel_kb_row = 8'hFF;
		sel_level  = 4'd0;
		sel_ready  = 1'b1;
		sel_window = 1'b0;
		sel_busy   = 1'b0;
		dbg_ale    = 1'b0;
		dbg_rd_n   = 1'b1;
		dbg_wr_n   = 1'b1;
		for (int b = 0; b < NB; b++) begin
			if (bon[b]) begin
				sel_down   = board_down[b];
				sel_video  = b_video[b];
				sel_kb_row = b_kb_row[b];
				sel_level  = b_level[b];
				sel_ready  = b_ready[b];
				sel_window = b_window[b];
				sel_busy   = b_busy[b];
				dbg_ale    = b_ale[b];
				dbg_rd_n   = b_rd_n[b];
				dbg_wr_n   = b_wr_n[b];
			end
		end
	end

	//------------------------------------------------------------------
	// Cartridge chain: board ── [Voice J1 ══ J2] ── slot device
	//------------------------------------------------------------------
	o2_cart_down_t voice_j2_down, slot_down;
	o2_cart_up_t   voice_j1_up, slot_up, cart_up, c7010_up, c7420_up;
	logic [63:0]   voice_ss, cart_ss, c7010_ss, c7420_ss, tape_ss;
	logic [7:0]    c7010_mem, c7420_mem;
	logic          c7010_ready, c7420_ready;
	logic [6:0]    voice_dac;
	logic          voice_dac_ce;
	logic          rem_drv, save_d1, save_d0_n, cmp_hi_n, cmp_lo_n, cass_data;
	logic          ss_busy, tape_busy, video_busy;
	logic [63:0]   audio_ss, video_ss;

	assign slot_down = voice_fit ? voice_j2_down : sel_down;
	assign slot_up   = slot_c7420 ? c7420_up : slot_c7010 ? c7010_up : cart_up;
	assign board_up  = voice_fit ? voice_j1_up : slot_up;

	voice_board #(.SAVESTATE(SAVESTATE)) u_voice (
		.clk          (clk),
		.ce           (ce_voice),
		.j1_down_i    (voice_fit ? sel_down : O2_CART_DOWN_IDLE),
		.j1_up_o      (voice_j1_up),
		.j2_down_o    (voice_j2_down),
		.j2_up_i      (voice_fit ? slot_up : O2_CART_UP_NONE),
		.ss_din       (ss_din),
		.ss_addr      (ss_addr),
		.ss_wren      (ss_wren & voice_fit),
		.ss_rst       (ss_rst),
		.ss_dout      (voice_ss),
		.dac_level_o    (voice_dac),
		.dac_level_ce_o (voice_dac_ce)
	);

	cart_slot #(.SAVESTATE(SAVESTATE)) u_cart (
		.clk           (clk),
		.cart_down_i   (slot_cart ? slot_down : O2_CART_DOWN_IDLE),
		.cart_up_o     (cart_up),
		.type_i        (load_type),
		.rom_aw_i      (load_aw),
		.b_gnd_i       (load_b_gnd),
		.rom_wr_addr   (rom_wr_addr),
		.rom_wr_data   (rom_wr_data),
		.rom_wr_en     (rom_wr_en),
		.rom_rd_data   (rom_rd_data),
		.ss_din        (ss_din),
		.ss_addr       (ss_addr),
		.ss_wren       (ss_wren & slot_cart),
		.ss_rst        (ss_rst),
		.ss_dout       (cart_ss),
		.dbg_display_o (dbg_cart_display)
	);

	c7010 #(.SAVESTATE(SAVESTATE)) u_c7010 (
		.clk         (clk),
		.ce          (ce_c7010),
		.cart_down_i (slot_c7010 ? slot_down : O2_CART_DOWN_IDLE),
		.cart_up_o   (c7010_up),
		.ss_din      (ss_din),
		.ss_addr     (ss_addr),
		.ss_wren     (ss_wren & slot_c7010),
		.ss_rst      (ss_rst),
		.ss_dout     (c7010_ss),
		.ss_ready    (c7010_ready),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren & slot_c7010),
		.ss_mem_dout (c7010_mem)
	);

	c7420 #(.SAVESTATE(SAVESTATE)) u_c7420 (
		.clk         (clk),
		.ce          (ce_c7420),
		.ce_fall     (ce_c7420_fall),
		.ram32_i     (ram32),
		.cart_down_i (slot_c7420 ? slot_down : O2_CART_DOWN_IDLE),
		.cart_up_o   (c7420_up),
		.rem_drv_o   (rem_drv),
		.save_d1_o   (save_d1),
		.save_d0_n_o (save_d0_n),
		.cmp_hi_n_i  (cmp_hi_n),
		.cmp_lo_n_i  (cmp_lo_n),
		.cass_data_i (cass_data),
		.ss_din      (ss_din),
		.ss_addr     (ss_addr),
		.ss_wren     (ss_wren & slot_c7420),
		.ss_rst      (ss_rst),
		.ss_dout     (c7420_ss),
		.ss_ready    (c7420_ready),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren & slot_c7420),
		.ss_mem_dout (c7420_mem)
	);

	tape_player #(.SS_BASE(SSW_C7420_TAPE), .SAVESTATE(SAVESTATE)) u_tape (
		.clk          (clk),
		.ce           (ce_c7420),
		.rem_drv_i    (rem_drv),
		.save_d1_i    (save_d1),
		.save_d0_n_i  (save_d0_n),
		.cmp_hi_n_o   (cmp_hi_n),
		.cmp_lo_n_o   (cmp_lo_n),
		.cass_data_o  (cass_data),
		.img_mounted  (img_mounted),
		.img_readonly (img_readonly),
		.img_size     (img_size),
		.sd_lba       (sd_lba),
		.sd_blk_cnt   (sd_blk_cnt),
		.sd_rd        (sd_rd),
		.sd_wr        (sd_wr),
		.sd_ack       (sd_ack),
		.sd_buff_addr (sd_buff_addr),
		.sd_buff_dout (sd_buff_dout),
		.sd_buff_din  (sd_buff_din),
		.sd_buff_wr   (sd_buff_wr),
		.ss_din       (ss_din),
		.ss_addr      (ss_addr),
		.ss_wren      (ss_wren & slot_c7420),
		.ss_rst       (ss_rst),
		.ss_dout      (tape_ss),
		.ss_busy      (tape_busy)
	);

	assign ioctl_wait = 1'b0;

	//------------------------------------------------------------------
	// Keys, video, audio
	//------------------------------------------------------------------
	o2_keys u_keys (
		.clk          (clk),
		.model        (mdl),
		.ps2_key      (ps2_key),
		.joystick_0   (joystick_0),
		.joystick_1   (joystick_1),
		.joy_swap     (joy_swap),
		.keypad       (keypad),
		.kb_row_n_i   (sel_kb_row),
		.kb_col_n_o   (kb_col_n),
		.joy_row0_n_o (joy_row0_n),
		.joy_row1_n_o (joy_row1_n),
		.reset_key_o  (pad_reset)
	);

	o2_video #(.SAVESTATE(SAVESTATE)) u_video (
		.clk       (clk),
		.model     (mdl),
		.video_i   (sel_video),
		.ce_pix    (ce_pix),
		.r_o       (vga_r),
		.g_o       (vga_g),
		.b_o       (vga_b),
		.hsync_o   (hsync),
		.vsync_o   (vsync),
		.hblank_o  (hblank),
		.vblank_o  (vblank),
		.dbg_idx_o (dbg_rgbl),
		.ss_stop   (ss_stop),
		.ss_busy   (video_busy),
		.ss_din    (ss_din),
		.ss_addr   (ss_addr),
		.ss_wren   (ss_wren),
		.ss_rst    (ss_rst),
		.ss_dout   (video_ss)
	);

	o2_audio #(.SAVESTATE(SAVESTATE)) u_audio (
		.clk         (clk),
		.model       (mdl),
		.vdc_level_i (sel_level),
		.voice_i     (voice_fit),
		.dac_i       (voice_dac),
		.dac_ce_i    (voice_dac_ce),
		.sep_i       (audio_sep),
		.vol_i       (voice_vol),
		.ss_stop     (ss_stop),
		.audio_l     (audio_l),
		.audio_r     (audio_r),
		.ss_din      (ss_din),
		.ss_addr     (ss_addr),
		.ss_wren     (ss_wren),
		.ss_rst      (ss_rst),
		.ss_dout     (audio_ss)
	);

	//------------------------------------------------------------------
	// Savestates
	//------------------------------------------------------------------
	`include "ss_layout.svh"

	assign ss_busy = sel_busy | (slot_c7420 & tape_busy) | video_busy;

	logic [127:0] ident;
	logic [63:0]  id_ss0, id_ss1;
	logic [2:0]   cpu_present, cpu_ready;

	// Identity: word 0 is this build's layout, word 1 the machine and the
	// cartridge (savestate.md). A slot whose words differ is refused.
	assign ident[63:0]   = {SS_MAGIC, SS_LAYOUT};
	assign ident[127:64] = {load_crc, 9'd0, load_size[14:8], 4'd0, load_type,
	                        1'b0, ram32, slot_c7420, slot_c7010, voice_fit, mdl};

	/* verilator lint_off UNUSEDSIGNAL */
	logic [63:0] id_saved0, id_saved1;
	logic        id_load0, id_load1;
	/* verilator lint_on UNUSEDSIGNAL */

	ss_reg #(.ADDR(SSW_SYS_ID), .SAVESTATE(SAVESTATE)) u_ss_id (
		.clk     (clk),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (id_ss0),
		.live    (ident[63:0]),
		.saved   (id_saved0),
		.load    (id_load0)
	);

	ss_reg #(.ADDR(SSW_SYS_CFG), .SAVESTATE(SAVESTATE)) u_ss_cfg (
		.clk     (clk),
		.ss_din  (ss_din),
		.ss_addr (ss_addr),
		.ss_wren (ss_wren),
		.ss_rst  (ss_rst),
		.ss_dout (id_ss1),
		.live    (ident[127:64]),
		.saved   (id_saved1),
		.load    (id_load1)
	);

	// Savestate park window from the selected board: the console VDC's own
	// VBL, past its first line (and the VIN's last display line on G7400).
	logic park_window;

	assign park_window = sel_window;

	assign cpu_present = {slot_c7420, slot_c7010, 1'b1};
	assign cpu_ready   = {c7420_ready & ~ce_c7420 & ~ce_c7420_fall,
	                      c7010_ready & ~ce_c7010,
	                      sel_ready   & ~ce_cpu   & ~ce_cpu_fall};

	generate
	if (SAVESTATE) begin : g_ss
		o2_savestate u_ss (
			.clk            (clk),
			.cold_start     (ss_cold),
			.allow          (!hold && !cold_req && !sel_moved),
			.ident          (ident),
			.to_sd          (ss_to_sd),
			.ss_busy        (ss_busy),
			.busy           (ss_owns),
			.park_window    (park_window),
			.cpu_present    (cpu_present),
			.cpu_ready      (cpu_ready),
			.stop           (ss_stop),
			.cpu_stop       (cpu_stop),
			.ss_din         (ss_din),
			.ss_addr        (ss_addr),
			.ss_wren        (ss_wren),
			.ss_rst         (ss_rst),
			.ss_dout        (ss_dout),
			.ss_mem_type    (ss_mem_type),
			.ss_mem_addr    (ss_mem_addr),
			.ss_mem_din     (ss_mem_din),
			.ss_mem_wren    (ss_mem_wren),
			.ss_mem_dout    (ss_mem_dout),
			.ps2_key        (ps2_key),
			.pad_ss         (joystick_0[16]),
			.pad_dir        (joystick_0[3:0]),
			.osd_slot       (ss_osd_slot),
			.osd_saveload   (ss_osd_saveload),
			.status_set     (ss_status_set),
			.slot           (ss_slot),
			.info_req       (ss_info_req),
			.info           (ss_info),
			.ddr_busy       (ddram_busy),
			.ddr_burstcnt   (ddram_burstcnt),
			.ddr_addr       (ddram_addr),
			.ddr_dout       (ddram_dout),
			.ddr_dout_ready (ddram_dout_ready),
			.ddr_rd         (ddram_rd),
			.ddr_din        (ddram_din),
			.ddr_be         (ddram_be),
			.ddr_we         (ddram_we)
		);
	end else begin : g_no_ss
		// A cold start still holds ss_rst four clk, so every word takes its
		// power-on value.
		/* verilator lint_off PROCASSINIT */
		logic [2:0] cold_n = 3'd0;
		logic       rst_q  = 1'b0;
		/* verilator lint_on PROCASSINIT */

		always_ff @(posedge clk) begin
			rst_q <= ss_cold || (cold_n != 3'd0);
			if (ss_cold)
				cold_n <= 3'd3;
			else if (cold_n != 3'd0)
				cold_n <= cold_n - 3'd1;
		end

		logic unused_ss;
		assign unused_ss      = ^{ss_dout, ss_mem_dout, ss_busy, ss_to_sd, ident, cpu_ready, cpu_present,
		                          park_window, ss_osd_slot, ss_osd_saveload, ddram_busy, ddram_dout,
		                          ddram_dout_ready, cold_req, sel_moved};
		assign ss_stop        = 1'b0;
		assign cpu_stop       = 3'd0;
		assign ss_owns        = 1'b0;
		assign ss_din         = 64'd0;
		assign ss_addr        = 10'd0;
		assign ss_wren        = 1'b0;
		assign ss_rst         = rst_q;
		assign ss_mem_type    = 3'd0;
		assign ss_mem_addr    = 15'd0;
		assign ss_mem_din     = 8'd0;
		assign ss_mem_wren    = 1'b0;
		assign ss_status_set  = 1'b0;
		assign ss_slot        = 2'd0;
		assign ss_info_req    = 1'b0;
		assign ss_info        = 8'd0;
		assign ddram_burstcnt = 8'd0;
		assign ddram_addr     = 29'd0;
		assign ddram_rd       = 1'b0;
		assign ddram_din      = 64'd0;
		assign ddram_be       = 8'd0;
		assign ddram_we       = 1'b0;
	end
	endgenerate

	logic [63:0] sel_ss;
	logic [7:0]  sel_mem;

	always_comb begin
		sel_ss  = 64'd0;
		sel_mem = 8'd0;
		for (int b = 0; b < NB; b++) begin
			if (bon[b]) begin
				sel_ss  = b_ss[b];
				sel_mem = b_mem[b];
			end
		end
	end

	// Readback picks the one owner of the addressed window; an address
	// nobody owns, or an owner not fitted, reads 0.
	always_comb begin
		ss_dout = 64'd0;
		if (ss_addr == 10'(SSW_SYS_ID))
			ss_dout = id_ss0;
		else if (ss_addr == 10'(SSW_SYS_CFG))
			ss_dout = id_ss1;
		else if (ss_addr >= 10'(SSW_CE) && ss_addr < 10'(SSW_CE + SSW_CE_N))
			ss_dout = clk_ss;
		else if (ss_addr >= 10'(SSW_CPU) && ss_addr < 10'(SSW_CART))
			ss_dout = sel_ss;
		else if (ss_addr >= 10'(SSW_CART) && ss_addr < 10'(SSW_CART + SSW_CART_N))
			ss_dout = slot_cart ? cart_ss : 64'd0;
		else if (ss_addr >= 10'(SSW_SP0256) && ss_addr < 10'(SSW_VOICE + SSW_VOICE_N))
			ss_dout = voice_fit ? voice_ss : 64'd0;
		else if (ss_addr >= 10'(SSW_C7010_CPU) && ss_addr < 10'(SSW_C7010_BOARD + SSW_C7010_BOARD_N))
			ss_dout = slot_c7010 ? c7010_ss : 64'd0;
		else if (ss_addr >= 10'(SSW_C7420_CPU) && ss_addr < 10'(SSW_C7420_BOARD + SSW_C7420_BOARD_N))
			ss_dout = slot_c7420 ? c7420_ss : 64'd0;
		else if (ss_addr >= 10'(SSW_C7420_TAPE) && ss_addr < 10'(SSW_C7420_TAPE + SSW_C7420_TAPE_N))
			ss_dout = slot_c7420 ? tape_ss : 64'd0;
		else if (ss_addr >= 10'(SSW_AUDIO) && ss_addr < 10'(SSW_AUDIO + SSW_AUDIO_N))
			ss_dout = audio_ss;
		else if (ss_addr >= 10'(SSW_VIDEO) && ss_addr < 10'(SSW_VIDEO + SSW_VIDEO_N))
			ss_dout = video_ss;
	end

	always_comb begin
		case (ss_mem_type)
			SS_MEM_CPU_RAM, SS_MEM_EXT_RAM, SS_MEM_PLUS_RAM:
				ss_mem_dout = sel_mem;
			SS_MEM_CHESS_RAM:
				ss_mem_dout = slot_c7010 ? c7010_mem : 8'd0;
			SS_MEM_HOME_RAM:
				ss_mem_dout = slot_c7420 ? c7420_mem : 8'd0;
			default:
				ss_mem_dout = 8'd0;
		endcase
	end

	//------------------------------------------------------------------
	// Debug taps
	//------------------------------------------------------------------
	assign dbg_psen_n = sel_down.psen_n;
	assign dbg_db     = sel_down.db;
	assign dbg_p2     = sel_down.a[11:8];

	/* verilator lint_off UNUSEDSIGNAL */
	logic unused;
	assign unused = &{1'b0, b_snd[0], b_snd[1], b_snd[2], b_snd[3], load_size[7:0]};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule
