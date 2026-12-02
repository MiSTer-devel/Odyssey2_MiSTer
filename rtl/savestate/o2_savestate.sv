// Copyright (c) 2026 Jamie Blanks

// Savestates: the only master of the savestate bus and region port.
//
//   savestate_ui ──save/load, slot──> request latch ──> savestates ──> ss bus, ss_mem port
//                                                          │    └──> ss_ddr ──> DDR3 slot
//                                                          └ park_req ──> ss_park ──> stop, cpu_stop
//
// Slots are SS3E000000:100000 in the config string: four 1 MB slots at
// DDR3 byte 0x3E000000 + slot * 0x100000. A request made while another is
// running waits for it; a request made while `allow` is low is dropped.
// `busy` is high from a request's start until the machine runs again; the
// system holds resets and configuration changes until it falls.

module o2_savestate #(
	parameter integer PARK_LIMIT    = 1048576,    // clk before a park gives up and the request is refused
	parameter integer RELEASE_LIMIT = 33554432    // clk a release waits for ss_busy before going anyway
) (
	input  logic        clk,
	input  logic        cold_start,      // one clk, only while idle: ss_rst for four clk from the next
	input  logic        allow,           // saves and loads accepted (o2_system: ~hold)
	input  logic [127:0] ident,          // identity words {1, 0}; a slot whose words differ is refused
	input  logic        to_sd,           // 1: a save updates the change counter, so the HPS writes the file
	input  logic        ss_busy,         // OR of every module's unpausable work: holds the park and the release
	output logic        busy,            // a request is running: the engine owns the machine

	// Park; stop and cpu_stop are registers
	input  logic        park_window,     // 1: console VDC in vertical blanking, quiet (board)
	input  logic [2:0]  cpu_present,     // [0] console 8048, [1] NSC800, [2] Z80
	input  logic [2:0]  cpu_ready,       // ss_ready and no own enable this clk
	output logic        stop,            // 1: run low (every target enable withheld)
	output logic [2:0]  cpu_stop,        // 1: that peripheral CPU held at its boundary

	// Savestate bus master
	output logic [63:0] ss_din,
	output logic [9:0]  ss_addr,
	output logic        ss_wren,
	output logic        ss_rst,
	input  logic [63:0] ss_dout,
	output logic [2:0]  ss_mem_type,
	output logic [14:0] ss_mem_addr,
	output logic [7:0]  ss_mem_din,
	output logic        ss_mem_wren,     // 0 unless parked
	input  logic [7:0]  ss_mem_dout,

	// UI
	input  logic [10:0] ps2_key,         // F1-F4 load, Alt+F1-F4 save
	input  logic        pad_ss,          // joystick_0[16]
	input  logic [3:0]  pad_dir,         // joystick_0[3:0]: up, down, left, right
	input  logic [1:0]  osd_slot,
	input  logic [1:0]  osd_saveload,
	output logic        status_set,
	output logic [1:0]  slot,
	output logic        info_req,
	output logic [7:0]  info,

	// DDR3
	input  logic        ddr_busy,
	output logic [7:0]  ddr_burstcnt,
	output logic [28:0] ddr_addr,
	input  logic [63:0] ddr_dout,
	input  logic        ddr_dout_ready,
	output logic        ddr_rd,
	output logic [63:0] ddr_din,
	output logic [7:0]  ddr_be,
	output logic        ddr_we
);
	// Message numbers in the config string's "I," list: savestate_ui uses
	// 5-17; this one follows.
	localparam [7:0] INFO_REFUSED = 8'd18;

	//------------------------------------------------------------------
	// Slot selection and triggers
	//------------------------------------------------------------------
	logic       ui_save, ui_load, ui_info_req;
	logic [7:0] ui_info;

	// The Savestates button is the only chord key, so it stands for both
	// of the donor's chord inputs and Start is not needed.
	savestate_ui u_ui (
		.clk           (clk),
		.ps2_key       (ps2_key),
		.allow_ss      (allow),
		.joySS         (pad_ss),
		.joyRight      (pad_dir[0]),
		.joyLeft       (pad_dir[1]),
		.joyDown       (pad_dir[2]),
		.joyUp         (pad_dir[3]),
		.joyStart      (1'b0),
		.joySaveState  (pad_ss),
		.status_slot   (osd_slot),
		.OSD_saveload  (osd_saveload),
		.ss_save       (ui_save),
		.ss_load       (ui_load),
		.ss_info_req   (ui_info_req),
		.ss_info       (ui_info),
		.statusUpdate  (status_set),
		.selected_slot (slot)
	);

	//------------------------------------------------------------------
	// Request latch: holds a save or load, with the slot chosen for it,
	// until the engine is free
	//------------------------------------------------------------------
	/* verilator lint_off PROCASSINIT */
	logic       save_pend = 1'b0;
	logic       load_pend = 1'b0;
	logic [1:0] save_slot = 2'd0;
	logic [1:0] load_slot = 2'd0;
	logic       go_save   = 1'b0;
	logic       go_load   = 1'b0;
	logic [1:0] go_slot   = 2'd0;
	/* verilator lint_on PROCASSINIT */

	logic eng_idle, ddr_idle, free;

	assign free = eng_idle && ddr_idle && !go_save && !go_load;
	assign busy = !free;

	always_ff @(posedge clk) begin
		go_save <= 1'b0;
		go_load <= 1'b0;
		if (cold_start || !allow) begin
			save_pend <= 1'b0;
			load_pend <= 1'b0;
		end else begin
			if (ui_save) begin
				save_pend <= 1'b1;
				save_slot <= slot;
			end
			if (ui_load) begin
				load_pend <= 1'b1;
				load_slot <= slot;
			end
			if (free && save_pend) begin
				go_save   <= 1'b1;
				go_slot   <= save_slot;
				save_pend <= 1'b0;
			end else if (free && load_pend) begin
				go_load   <= 1'b1;
				go_slot   <= load_slot;
				load_pend <= 1'b0;
			end
		end
	end

	//------------------------------------------------------------------
	// Engine, park, DDR3
	//------------------------------------------------------------------
	logic        park_req, parked, park_failed, refused;
	logic        dreq, drnw, ddone;
	logic [28:0] daddr;
	logic [63:0] ddin, ddout;
	logic [7:0]  dbe;

	savestates #(.RELEASE_LIMIT(RELEASE_LIMIT)) u_engine (
		.clk         (clk),
		.cancel      (cold_start),
		.save        (go_save),
		.load        (go_load),
		.slot        (go_slot),
		.ident       (ident),
		.to_sd       (to_sd),
		.ss_busy     (ss_busy),
		.idle        (eng_idle),
		.refused     (refused),
		.park_req    (park_req),
		.parked      (parked),
		.park_failed (park_failed),
		.ss_din      (ss_din),
		.ss_addr     (ss_addr),
		.ss_wren     (ss_wren),
		.ss_rst      (ss_rst),
		.ss_dout     (ss_dout),
		.ss_mem_type (ss_mem_type),
		.ss_mem_addr (ss_mem_addr),
		.ss_mem_din  (ss_mem_din),
		.ss_mem_wren (ss_mem_wren),
		.ss_mem_dout (ss_mem_dout),
		.ddr_req     (dreq),
		.ddr_rnw     (drnw),
		.ddr_addr    (daddr),
		.ddr_din     (ddin),
		.ddr_be      (dbe),
		.ddr_done    (ddone),
		.ddr_dout    (ddout)
	);

	ss_park #(.LIMIT(PARK_LIMIT)) u_park (
		.clk         (clk),
		.cancel      (cold_start),
		.req         (park_req),
		.window      (park_window),
		.busy        (ss_busy),
		.cpu_present (cpu_present),
		.cpu_ready   (cpu_ready),
		.stop        (stop),
		.cpu_stop    (cpu_stop),
		.parked      (parked),
		.failed      (park_failed)
	);

	ss_ddr u_ddr (
		.clk            (clk),
		.req            (dreq),
		.rnw            (drnw),
		.addr           (daddr),
		.din            (ddin),
		.be             (dbe),
		.done           (ddone),
		.dout           (ddout),
		.idle           (ddr_idle),
		.ddr_busy       (ddr_busy),
		.ddr_burstcnt   (ddr_burstcnt),
		.ddr_addr       (ddr_addr),
		.ddr_dout       (ddr_dout),
		.ddr_dout_ready (ddr_dout_ready),
		.ddr_rd         (ddr_rd),
		.ddr_din        (ddr_din),
		.ddr_be         (ddr_be),
		.ddr_we         (ddr_we)
	);

	//------------------------------------------------------------------
	// Messages: the UI's, or a refusal
	//------------------------------------------------------------------
	/* verilator lint_off PROCASSINIT */
	logic       info_req_q = 1'b0;
	logic [7:0] info_q     = 8'd0;
	/* verilator lint_on PROCASSINIT */

	always_ff @(posedge clk) begin
		info_req_q <= ui_info_req | refused;
		if (refused)
			info_q <= INFO_REFUSED;
		else if (ui_info_req)
			info_q <= ui_info;
	end

	assign info_req = info_req_q;
	assign info     = info_q;
endmodule
