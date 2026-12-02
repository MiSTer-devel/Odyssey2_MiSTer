// FPGA Odyssey2 core for the MiSTer project
// Copyright (c) 2026 Jamie Blanks

module emu
(
	`include "sys/emu_ports.vh"
);

///////// Default values for ports not used in this core /////////

assign ADC_BUS  = 'Z;
assign USER_OUT = '1;
assign {UART_RTS, UART_TXD, UART_DTR} = 3'b000;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
assign {SDRAM_DQ, SDRAM_A, SDRAM_BA, SDRAM_CLK, SDRAM_CKE, SDRAM_DQML, SDRAM_DQMH, SDRAM_nWE, SDRAM_nCAS, SDRAM_nRAS, SDRAM_nCS} = 'Z;

assign VGA_F1         = 1'b0;
assign VGA_SCALER     = 1'b0;
assign VGA_DISABLE    = 1'b0;
assign HDMI_FREEZE    = 1'b0;
assign HDMI_BLACKOUT  = 1'b0;
assign HDMI_BOB_DEINT = 1'b0;

assign LED_DISK  = 2'b00;
assign LED_POWER = 2'b00;
assign BUTTONS   = 2'b00;


////////////////////////////  HPS I/O  //////////////////////////////////

// Status bits:
//   0      Reset (RESET key)          15-17    System (model)
//   1      unused (old Voice Off/On)  18-19    The Voice
//   2-3    Stereo mix                 20-23    Cart board override
//   4      Voice audio mixed          24-25    Cart pin B override
//   6      C7420 32 KB RAM            26-27    Savestate slot
//   7      Swap joysticks             28       Save state
//   8      Cold reset                 29       Restore state
//   9-11   Scandoubler Fx             32-33    Voice balance
//   12-14  G7200 contrast             34-36    Auto fallback model
//                                     37       Numstick
//                                     121-122  Aspect ratio

`include "build_id.v"
localparam CONF_STR = {
	"ODYSSEY2;SS3E000000:100000;",
	"-;",
	"FS1,BINROM,Load Cartridge;",
	"F3,CHR,Change VDC Font;",
	"D0S0,BASWAV,Mount C7420 Tape;",
	"-;",
	"O[17:15],System,Auto,Videopac G7000,Videopac C52,Videopac+ G7400,Jopac JO7400,Odyssey3,Odyssey2;",
	// Greyed lines naming what Auto picked; menumask shows only the current one
	"H2d2-,  Auto: Odyssey2;",
	"H3d3-,  Auto: Videopac G7000;",
	"H4d4-,  Auto: Videopac C52;",
	"H5d5-,  Auto: Videopac+ G7400;",
	"H6d6-,  Auto: Jopac JO7400;",
	"H7d7-,  Auto: Odyssey3;",
	"H1O[36:34],Auto Fallback,Odyssey2,Videopac G7000,Videopac C52,Videopac+ G7400,Jopac JO7400,Odyssey3;",
	"O[7],Swap Joysticks,No,Yes;",
	"O[37],Numstick,Off,On;",
	"-;",
	"P1,Cartridge Board;",
	"P1-;",
	"P1O[23:20],Board,Auto,Standard,XROM,Rally Bank Latch,3K Banks,Test G7000,Test Videopac+,C7010 Chess,C7420 Computer;",
	"P1O[25:24],Pin B,Auto,Grounded,Open;",
	"D0P1O[6],C7420 RAM,16 KB,32 KB;",
	"P2,Audio & Video;",
	"P2-;",
	"P2O[122:121],Aspect Ratio,Original,Full Screen,[ARC1],[ARC2];",
	"P2O[11:9],Scandoubler FX,None,HQ2x,CRT 25%,CRT 50%,CRT 75%;",
	"P2O[14:12],G7200,Off,Contrast 1,Contrast 2,Contrast 3,Contrast 4,Contrast 5,Contrast 6,Contrast 7;",
	"P2O[19:18],The Voice,Auto,Off,On;",
	"H8d8P2-,  Auto: Off;",
	"H9d9P2-,  Auto: On;",
	"P2O[4],Voice Audio,Right,Mixed;",
	"P2O[33:32],Voice Balance,Normal,Console -6dB,Console -14dB,Voice -6dB;",
	"P2O[3:2],Stereo Mix,None,25%,50%,100%;",
	"P3,Savestates;",
	"P3-;",
	"P3O[27:26],Savestate Slot,1,2,3,4;",
	"P3R[28],Save State (Alt-F1);",
	"P3R[29],Restore State (F1);",
	"P3O[30],Savestates to SD,On,Off;",
	"-;",
	"R[0],Reset;",
	"R[8],Cold Reset;",
	"J,Action,Reset,1,2,3,4,5,6,7,8,9,0,Savestates;",
	// Pad buttons for each J entry when no core map is saved; Savestates gets none
	"jn,A,Select,Start,B,X,Y,L,R,L2,R2,L3,R3;",
	// Info messages for ss_info, counted from 1; 1-4 are unused
	"I,",
	"-,",
	"-,",
	"-,",
	"-,",
	"Slot=L/R Load=U Save=D,",
	"Active Slot 1,",
	"Active Slot 2,",
	"Active Slot 3,",
	"Active Slot 4,",
	"Save to state 1,",
	"Restore state 1,",
	"Save to state 2,",
	"Restore state 2,",
	"Save to state 3,",
	"Restore state 3,",
	"Save to state 4,",
	"Restore state 4,",
	"State refused;",
	"V,v",`BUILD_DATE
};

wire         clk_sys;
wire         forced_scandoubler;
wire   [1:0] buttons;
wire [127:0] status;
wire  [10:0] ps2_key;
wire  [21:0] gamma_bus;
wire  [31:0] joystick_0, joystick_1;
wire  [15:0] joy_l_analog, joy_r_analog;

wire         ioctl_download;
wire  [15:0] ioctl_index;
wire         ioctl_wr;
wire  [26:0] ioctl_addr;
wire   [7:0] ioctl_dout;
wire         ioctl_wait;

wire         img_mounted;
wire         img_readonly;
wire  [63:0] img_size;
wire  [31:0] sd_lba;
wire   [5:0] sd_blk_cnt;
wire         sd_rd;
wire         sd_wr;
wire         sd_ack;
wire  [13:0] sd_buff_addr;
wire   [7:0] sd_buff_dout;
wire   [7:0] sd_buff_din;
wire         sd_buff_wr;

wire         ss_status_set;
wire   [1:0] ss_slot;
wire         ss_info_req;
wire   [7:0] ss_info;

wire       osd_reset       = status[0];
wire [1:0] osd_voice       = status[19:18];
wire       osd_voice_mix   = status[4];
wire [1:0] osd_voice_vol   = status[33:32];
wire       osd_c7420_ram   = status[6];
wire       osd_joy_swap    = status[7];
wire       osd_cold_reset  = status[8];
wire [2:0] osd_scale       = status[11:9];
wire [2:0] osd_contrast    = status[14:12];
wire [2:0] osd_model       = status[17:15];
wire [2:0] osd_fallback    = status[36:34];
wire [3:0] osd_board       = status[23:20];
wire [1:0] osd_pin_b       = status[25:24];
wire [1:0] osd_ss_slot     = status[27:26];
wire [1:0] osd_ss_saveload = status[29:28];
wire       osd_ss_no_sd    = status[30];
wire [1:0] osd_aspect      = status[122:121];
wire       osd_numstick    = status[37];

// System: 0 Auto, 1-5 the o2_model_e codes, 6 Odyssey2, 7 Auto.
// Voice: 0 Auto, 1 Off, 2 On, 3 Auto. Unused values fall back to the defaults.
wire       model_auto = (osd_model == 3'd0) || (osd_model == 3'd7);
wire [2:0] model_man  = (osd_model == 3'd6) ? 3'd0 : osd_model;
wire [2:0] model_fb   = (osd_fallback > 3'd5) ? 3'd0 : osd_fallback;
wire       voice_auto = (osd_voice == 2'd0) || (osd_voice == 2'd3);
wire       voice_on   = (osd_voice == 2'd2);
wire [3:0] board_sel  = (osd_board > 4'd8) ? 4'd0 : osd_board;

o2_pkg::o2_model_e    model, model_eff;
wire                  voice_eff;
cart_pkg::cart_type_e cart_type_osd;

assign model         = o2_pkg::o2_model_e'(model_auto ? model_fb : model_man);
assign cart_type_osd = cart_pkg::cart_type_e'(board_sel);

// G7400, Jopac and Odyssey3 take the C7420
wire vpp_model = (model_eff >= 3'd3);

// Hide bits for the "Auto:" lines: bit n clear shows model n (or Voice off/on)
wire [5:0] auto_model_hide = ~({5'd0, model_auto} << model_eff);
wire [1:0] auto_voice_hide = ~({1'b0, voice_auto} << voice_eff);

hps_io #(.CONF_STR(CONF_STR)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),
	.gamma_bus(gamma_bus),

	.ioctl_download(ioctl_download),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_wait(ioctl_wait),
	.ioctl_index(ioctl_index),

	.img_mounted(img_mounted),
	.img_readonly(img_readonly),
	.img_size(img_size),
	.sd_lba('{sd_lba}),
	.sd_blk_cnt('{sd_blk_cnt}),
	.sd_rd(sd_rd),
	.sd_wr(sd_wr),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din('{sd_buff_din}),
	.sd_buff_wr(sd_buff_wr),

	.forced_scandoubler(forced_scandoubler),

	.buttons(buttons),
	.status(status),
	// The savestate engine writes the slot it picked back into the slot bits
	.status_in({status[127:28], ss_slot, status[25:0]}),
	.status_set(ss_status_set),
	.status_menumask({6'd0, auto_voice_hide, auto_model_hide, ~model_auto, ~vpp_model}),
	.info_req(ss_info_req),
	.info(ss_info),

	.joystick_0(joystick_0),
	.joystick_1(joystick_1),
	// analog -127..+127, Y: [15:8], X: [7:0]
	.joystick_l_analog_0(joy_l_analog),
	.joystick_r_analog_0(joy_r_analog),

	.ps2_key(ps2_key)
);

assign LED_USER = ioctl_download;


///////////////////////  CLOCK/RESET  ///////////////////////////////////

wire        pll_locked;
wire [63:0] reconfig_to_pll;
wire [63:0] reconfig_from_pll;

pll pll
(
	.refclk(CLK_50M),
	.rst(1'b0),
	.outclk_0(),
	.outclk_1(clk_sys),
	.reconfig_to_pll(reconfig_to_pll),
	.reconfig_from_pll(reconfig_from_pll),
	.locked(pll_locked)
);

wire        cfg_waitrequest;
reg         cfg_write;
reg   [5:0] cfg_address;
reg  [31:0] cfg_data;

pll_cfg pll_cfg
(
	.mgmt_clk(CLK_50M),
	.mgmt_reset(1'b0),
	.mgmt_waitrequest(cfg_waitrequest),
	.mgmt_read(1'b0),
	.mgmt_readdata(),
	.mgmt_write(cfg_write),
	.mgmt_address(cfg_address),
	.mgmt_writedata(cfg_data),
	.reconfig_to_pll(reconfig_to_pll),
	.reconfig_from_pll(reconfig_from_pll)
);

// clk_sys per model. VCO = 50 MHz x (M + K / 2^32), clk_sys = VCO / C1.
//   Odyssey2, Odyssey3   M  9  K 7332F2C7  C1 11  42.954528 MHz
//   G7000, G7400         M 11  K 599DD614  C1 16  35.468952 MHz
//   C52                  M 11  K 66516DB1  C1 16  35.624000 MHz
//   Jopac                M 11  K 66666666  C1 16  35.625000 MHz
// C0 is not used.
reg   [2:0] cfg_model = 3'd0;   // rate the PLL is set for; it powers up at the Odyssey2 rate
reg         cfg_ready = 1'b0;   // PLL locked and settled at cfg_model's rate
reg  [31:0] cfg_m, cfg_k, cfg_c0, cfg_c1;

always @(*) begin
	case (cfg_model)
		o2_pkg::O2_G7000, o2_pkg::O2_G7400: begin
			cfg_m = 32'h00020605; cfg_k = 32'h599DD614; cfg_c0 = 32'h00027271; cfg_c1 = 32'h00040808;
		end
		o2_pkg::O2_C52: begin
			cfg_m = 32'h00020605; cfg_k = 32'h66516DB1; cfg_c0 = 32'h00027271; cfg_c1 = 32'h00040808;
		end
		o2_pkg::O2_JOPAC: begin
			cfg_m = 32'h00020605; cfg_k = 32'h66666666; cfg_c0 = 32'h00027271; cfg_c1 = 32'h00040808;
		end
		default: begin
			cfg_m = 32'h00020504; cfg_k = 32'h7332F2C7; cfg_c0 = 32'h00025F5E; cfg_c1 = 32'h00060605;
		end
	endcase
end

// The PLL follows the model o2_system runs, which holds while the savestate
// engine owns the machine. A model change drops cfg_ready, waits a few clocks
// so clk_sys sees it low before cfg_model moves, writes the new settings, then
// raises cfg_ready once the PLL has stayed locked for 2.6 ms.
always @(posedge CLK_50M) begin : cfg_block
	reg  [2:0] model_s1, model_s2, model_s3;
	reg        locked_s1, locked_s2;
	reg  [2:0] step = 3'd0;
	reg [16:0] settle = 17'd0;

	model_s1  <= model_eff;
	model_s2  <= model_s1;
	model_s3  <= model_s2;
	locked_s1 <= pll_locked;
	locked_s2 <= locked_s1;
	cfg_write <= 1'b0;

	if (step == 3'd0) begin
		if (model_s2 == model_s3 && model_s3 != cfg_model) begin
			cfg_ready <= 1'b0;
			settle    <= 17'd0;
			step      <= 3'd1;
		end else if (!locked_s2 || cfg_waitrequest) begin
			settle    <= 17'd0;
		end else if (&settle) begin
			cfg_ready <= 1'b1;
		end else begin
			settle    <= settle + 17'd1;
		end
	end else if (step == 3'd1) begin
		settle <= settle + 17'd1;
		if (settle[3]) begin
			cfg_model <= model_s3;
			step      <= 3'd2;
		end
	end else if (!cfg_waitrequest && !cfg_write) begin
		cfg_write <= 1'b1;
		step      <= step + 3'd1;
		case (step)
			3'd2: begin cfg_address <= 6'd0; cfg_data <= 32'd0;  end   // waitrequest mode
			3'd3: begin cfg_address <= 6'd4; cfg_data <= cfg_m;  end
			3'd4: begin cfg_address <= 6'd5; cfg_data <= cfg_c0; end
			3'd5: begin cfg_address <= 6'd5; cfg_data <= cfg_c1; end
			3'd6: begin cfg_address <= 6'd7; cfg_data <= cfg_k;  end
			default: begin                                          // start
				cfg_address <= 6'd2;
				cfg_data    <= 32'd0;
				step        <= 3'd0;
			end
		endcase
	end
end

// clk_ok drops in the same clk as a model change and stays low until the
// PLL has settled at that model's rate.
reg [2:0] cfg_model_s1, cfg_model_s2;
reg       cfg_ready_s1, cfg_ready_s2;
reg       locked_c1, locked_c2;
reg       reset_s1, reset_s2;

always @(posedge clk_sys) begin
	cfg_model_s1 <= cfg_model;
	cfg_model_s2 <= cfg_model_s1;
	cfg_ready_s1 <= cfg_ready;
	cfg_ready_s2 <= cfg_ready_s1;
	locked_c1    <= pll_locked;
	locked_c2    <= locked_c1;
	reset_s1     <= RESET;
	reset_s2     <= reset_s1;
end

wire clk_ok     = locked_c2 & cfg_ready_s2 & (cfg_model_s2 == model_eff);
wire cold_reset = reset_s2 | osd_cold_reset;
wire reset_key  = osd_reset | buttons[1];


////////////////////////////  SYSTEM  ///////////////////////////////////

wire       ce_pix;
wire [7:0] vid_r, vid_g, vid_b;
wire       hsync, vsync, hblank, vblank;
wire [11:0] numstick_keys;   // from the numstick below

o2_system o2_system
(
	.clk             (clk_sys),
	.clk_ok          (clk_ok),
	.model           (model),
	.model_auto      (model_auto),
	.voice           (voice_on),
	.voice_auto      (voice_auto),
	.model_eff       (model_eff),
	.voice_eff       (voice_eff),
	.c7420_ram32     (osd_c7420_ram),
	.cart_type_osd   (cart_type_osd),
	.pin_b_osd       (osd_pin_b),
	.cold_reset      (cold_reset),
	.reset_key       (reset_key),
	.joy_swap        (osd_joy_swap),
	.audio_sep       (~osd_voice_mix),
	.voice_vol       (osd_voice_vol),

	.ioctl_download  (ioctl_download),
	.ioctl_index     (ioctl_index[7:0]),
	.ioctl_wr        (ioctl_wr),
	.ioctl_addr      (ioctl_addr[24:0]),
	.ioctl_dout      (ioctl_dout),
	.ioctl_wait      (ioctl_wait),
	.img_mounted     (img_mounted),
	.img_readonly    (img_readonly),
	.img_size        (img_size),
	.sd_lba          (sd_lba),
	.sd_blk_cnt      (sd_blk_cnt),
	.sd_rd           (sd_rd),
	.sd_wr           (sd_wr),
	.sd_ack          (sd_ack),
	.sd_buff_addr    (sd_buff_addr),
	.sd_buff_dout    (sd_buff_dout),
	.sd_buff_din     (sd_buff_din),
	.sd_buff_wr      (sd_buff_wr),
	.ps2_key         (ps2_key),
	.joystick_0      (joystick_0),
	.joystick_1      (joystick_1),
	.keypad          (numstick_keys),

	// Savestates: OSD slot and save/load, slot write-back, messages
	.ss_osd_slot     (osd_ss_slot),
	.ss_osd_saveload (osd_ss_saveload),
	.ss_to_sd        (~osd_ss_no_sd),
	.ss_status_set   (ss_status_set),
	.ss_slot         (ss_slot),
	.ss_info_req     (ss_info_req),
	.ss_info         (ss_info),

	.ce_pix          (ce_pix),
	.vga_r           (vid_r),
	.vga_g           (vid_g),
	.vga_b           (vid_b),
	.hsync           (hsync),
	.vsync           (vsync),
	.hblank          (hblank),
	.vblank          (vblank),

	.audio_l         (AUDIO_L),
	.audio_r         (AUDIO_R),

	// Savestate slots in DDR3
	.ddram_busy      (DDRAM_BUSY),
	.ddram_burstcnt  (DDRAM_BURSTCNT),
	.ddram_addr      (DDRAM_ADDR),
	.ddram_dout      (DDRAM_DOUT),
	.ddram_dout_ready(DDRAM_DOUT_READY),
	.ddram_rd        (DDRAM_RD),
	.ddram_din       (DDRAM_DIN),
	.ddram_be        (DDRAM_BE),
	.ddram_we        (DDRAM_WE),

	.dbg_ale         (),
	.dbg_psen_n      (),
	.dbg_rd_n        (),
	.dbg_wr_n        (),
	.dbg_db          (),
	.dbg_p2          (),
	.dbg_rgbl        (),
	.dbg_cart_display()
);

assign DDRAM_CLK = clk_sys;


////////////////////////////  SOUND  ////////////////////////////////////

assign AUDIO_S   = 1'b1;
assign AUDIO_MIX = status[3:2];


////////////////////////////  VIDEO  ////////////////////////////////////

// G7200 monochrome monitor: each contrast setting mixes the colour bits
// differently before they are summed to grey.
reg [7:0] mono_r, mono_g, mono_b;

always @(*) begin
	case (osd_contrast)
		3'd1:    {mono_r, mono_g, mono_b} = {{vid_r[7:1], vid_b[7]},   {vid_g[7],   vid_r[7:1]}, {vid_r[7:1], vid_b[7]}};
		3'd2:    {mono_r, mono_g, mono_b} = {{vid_r[7:2], vid_b[7:6]}, {vid_g[7:6], vid_r[7:2]}, {vid_r[7:2], vid_b[7:6]}};
		3'd3:    {mono_r, mono_g, mono_b} = {{vid_r[7:4], vid_b[7:4]}, {vid_g[7:4], vid_r[7:4]}, {vid_r[7:4], vid_b[7:4]}};
		3'd5:    {mono_r, mono_g, mono_b} = {{vid_b[7:4], vid_r[7:4]}, {vid_g[7:4], vid_b[7:4]}, {vid_b[7:4], vid_r[7:4]}};
		3'd6:    {mono_r, mono_g, mono_b} = {{vid_b[7:2], vid_r[7:6]}, {vid_g[7:6], vid_b[7:2]}, {vid_b[7:2], vid_r[7:6]}};
		3'd7:    {mono_r, mono_g, mono_b} = {{vid_b[7:1], vid_r[7]},   {vid_g[7],   vid_b[7:1]}, {vid_b[7:1], vid_r[7]}};
		default: {mono_r, mono_g, mono_b} = {vid_r, vid_g, vid_b};
	endcase
end

// Y = 0.28 R + 0.56 G + 0.125 B; peaks at 242, so 8 bits hold it
wire [7:0] grey = (mono_r >> 2) + (mono_r >> 5) + (mono_g >> 1) + (mono_g >> 4) + (mono_b >> 4) + (mono_b >> 4);
wire       g7200 = (osd_contrast != 3'd0);

wire [2:0] sl = osd_scale ? osd_scale - 3'd1 : 3'd0;

assign CLK_VIDEO = clk_sys;
assign VGA_SL    = sl[1:0];

// The 50 Hz models are measured against the PAL visible area
wire        pal_model = (model_eff != o2_pkg::O2_ODYSSEY2) && (model_eff != o2_pkg::O2_ODYSSEY3);
wire [11:0] crt_arx, crt_ary;

assign VIDEO_ARX = (osd_aspect == 2'd0) ? {1'b0, crt_arx} : {11'd0, osd_aspect - 2'd1};
assign VIDEO_ARY = (osd_aspect == 2'd0) ? {1'b0, crt_ary} : 13'd0;

// "Original" is the unblanked picture's shape on a 4:3 set
auto_crt_ar crt_ar
(
	.clk    (clk_sys),
	.reset  (reset_s2),
	.ce_pix (ce_pix),
	.use_b  (pal_model),
	.hsync  (hsync),
	.vsync  (vsync),
	.hblank (hblank),
	.vblank (vblank),
	.arx    (crt_arx),
	.ary    (crt_ary)
);

// Keypad popup on the first pad's analog sticks, drawn over the G7200 grey.
// Times are for the 42.95 MHz NTSC clk_sys; the 35.5 MHz PAL models run
// them about 20% longer.
wire [7:0] ns_r, ns_g, ns_b;

numstick #(
	.HOLD_CYCLES      (42954545),   // 1 s
	.PRESS_CYCLES     (6443182),    // 0.15 s
	.RECENTER_CYCLES  (1718182),    // 0.04 s
	.DEFAULT_ACTIVE_W (367),
	.DEFAULT_ACTIVE_H (242),
	.CELL_W           (32)
) numstick
(
	.clk_sys      (clk_sys),
	.ce_pix       (ce_pix),
	.reset        (reset_s2),
	.enable       (osd_numstick),
	.hblank       (hblank),
	.vblank       (vblank),
	.in_r         (g7200 ? grey : vid_r),
	.in_g         (g7200 ? grey : vid_g),
	.in_b         (g7200 ? grey : vid_b),
	.stick_l_x    (joy_l_analog[7:0]),
	.stick_l_y    (joy_l_analog[15:8]),
	.stick_r_x    (joy_r_analog[7:0]),
	.stick_r_y    (joy_r_analog[15:8]),
	.keypad_press (numstick_keys),
	.out_r        (ns_r),
	.out_g        (ns_g),
	.out_b        (ns_b)
);

video_mixer #(.LINE_LENGTH(456)) video_mixer
(
	.CLK_VIDEO(CLK_VIDEO),
	.CE_PIXEL(CE_PIXEL),
	.ce_pix(ce_pix),

	.scandoubler(osd_scale || forced_scandoubler),
	.hq2x(osd_scale == 3'd1),
	.gamma_bus(gamma_bus),

	.R(ns_r),
	.G(ns_g),
	.B(ns_b),

	.HSync(hsync),
	.VSync(vsync),
	.HBlank(hblank),
	.VBlank(vblank),

	.HDMI_FREEZE(HDMI_FREEZE),
	.freeze_sync(),

	.VGA_R(VGA_R),
	.VGA_G(VGA_G),
	.VGA_B(VGA_B),
	.VGA_VS(VGA_VS),
	.VGA_HS(VGA_HS),
	.VGA_DE(VGA_DE)
);

endmodule
