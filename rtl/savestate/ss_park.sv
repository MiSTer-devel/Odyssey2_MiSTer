// Copyright (c) 2026 Jamie Blanks

// Stops the machine at a quiet point for a savestate, and holds it there
// while `req` is high.
//
// The quiet point: the console VDC in vertical blanking (`window`, from the
// board), no unpausable work in flight (`busy` low), every peripheral CPU
// between instructions, and the 8048 at its ready clk. Peripheral CPUs (NSC800, Z80) cannot be relied on to reach a
// boundary in the same clk as the 8048, so once the window opens each one is
// held at its own next boundary (`cpu_stop`); a held CPU stays ready, since
// nothing advances it. `stop` then rises at the 8048's next ready clk, and
// every target enable is withheld from the next clk. The 8048 is never held
// alone. If the window closes first, the holds are dropped until the next.
//
//   req       __/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\___
//   window    __________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\______
//   cpu_stop  _____________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\___   peripherals
//   8048 rdy  _________________/‾\____________________
//   stop      ___________________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\___
//
// A park not reached within LIMIT clk (more than a frame) gives up:
// `failed` pulses and the holds are dropped.

module ss_park #(
	parameter integer LIMIT = 1048576       // clk before giving up
) (
	input  logic       clk,
	input  logic       cancel,               // cold start: drop everything at once
	input  logic       req,                  // level: park and stay parked
	input  logic       window,               // the machine may stop in this clk
	input  logic       busy,                 // a module has unpausable work in flight

	input  logic [2:0] cpu_present,          // [0] console 8048, [1] NSC800, [2] Z80
	input  logic [2:0] cpu_ready,

	output logic       stop,
	output logic [2:0] cpu_stop,
	output logic       parked,               // stop is high: the machine is frozen
	output logic       failed                // one clk: gave up, req should drop
);
	localparam integer  TW     = $clog2(LIMIT + 1);
	localparam [TW-1:0] T_GIVE = LIMIT[TW-1:0];

	/* verilator lint_off PROCASSINIT */
	logic          stop_q    = 1'b0;
	logic [2:1]    hold_q    = 2'd0;
	logic          failed_q  = 1'b0;
	logic          gave_up   = 1'b0;
	logic [TW-1:0] timer     = '0;
	/* verilator lint_on PROCASSINIT */

	logic [2:1] periph_ready;
	logic       quiet;

	assign periph_ready = cpu_ready[2:1] & cpu_present[2:1];
	assign quiet        = window && !busy && &(cpu_ready | ~cpu_present);

	always_ff @(posedge clk) begin
		failed_q <= 1'b0;
		if (cancel || !req) begin
			stop_q  <= 1'b0;
			hold_q  <= 2'd0;
			gave_up <= 1'b0;
			timer   <= '0;
		end else if (!stop_q && !gave_up) begin
			timer <= timer + 1'b1;
			if (timer == T_GIVE) begin
				hold_q   <= 2'd0;
				failed_q <= 1'b1;
				gave_up  <= 1'b1;
			end else if (!window) begin
				hold_q <= 2'd0;
			end else if (quiet) begin
				stop_q <= 1'b1;
			end else begin
				hold_q <= hold_q | periph_ready;
			end
		end
	end

	assign stop     = stop_q;
	assign cpu_stop = {hold_q, 1'b0};
	assign parked   = stop_q;
	assign failed   = failed_q;
endmodule
