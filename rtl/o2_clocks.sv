// Copyright (c) 2026 Jamie Blanks

// Every crystal and divider chain of the console and its modules, as clock
// enables on clk_sys.
//
// Chains driven by the console crystal are counters: clk_sys is an integer
// multiple of the crystal, so they have no jitter. Parts with their own
// crystal use an accumulator: NUM is added each clk and a pulse leaves when
// the sum passes DEN (the model's nominal clk_sys). Two-edge accumulators hand
// alternate pulses to ce and ce_fall, ce first.
//
//   model      clk_sys     cpu          vdc        x696
//   O2, O3     42.954545   /8  (0, 4)   /12 (0, 6)  -
//   G7000, C52 35.47/35.62 /6  (0, 3)   /10 (0, 5)  -
//   G7400, Jo  35.47/35.63 acc 11.822   -           /4 (0, 2)
//
// A chain only moves in a clk where its gate is open; a pulse due in a
// stopped clk waits and fires on the first open one, so a stop freezes the
// machine without losing or adding an edge.
//
// No divider is saved. While `park` is high (the savestate engine holds the
// machine, for a save or over a restore) every chain sits at its park
// phase, so a restored machine resumes on the same edges as the saved one:
//
//   counters      cnt_cpu 2, cnt_vdc 6: where they always are when the
//                 8048 is stopped at its ready clk, as the 8048 cycle is a
//                 whole number of VDC clocks; cnt_xv 0
//   accumulators  acc 0, no pulse due; the 8048 stops just after a rising
//                 edge, so its next edge is a fall; the C7420 Z80 just after
//                 a CLK fall, so its next edge is a rise (own crystals, so a
//                 save moves them by under one crystal edge against the
//                 video). The NSC800 halves its own pulses.
//
// ss_rst alone (a cold start) clears every chain.

module o2_clocks
	import o2_pkg::*;
(
	input  logic       clk,
	input  o2_model_e  model,
	input  logic       run,
	input  logic [2:0] cpu_run,
	input  logic       voice_fit,
	input  logic       c7010_fit,
	input  logic       c7420_fit,
	input  logic       park,

	output logic       ce_cpu,
	output logic       ce_cpu_fall,
	output logic       ce_vdc,
	output logic       ce_vdc_fall,
	output logic       ce_xv,
	output logic       ce_xv_fall,
	output logic       ce_voice,
	output logic       ce_c7010,
	output logic       ce_c7420,
	output logic       ce_c7420_fall,

	/* verilator lint_off UNUSEDSIGNAL */
	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	/* verilator lint_on UNUSEDSIGNAL */
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	// Accumulator channels.
	localparam int A_CPU = 0, A_VOICE = 1, A_C7010 = 2, A_C7420 = 3;

	logic ntsc, plus;
	logic [25:0] den;

	assign ntsc = (model == O2_ODYSSEY2) || (model == O2_ODYSSEY3);
	assign plus = (model == O2_G7400) || (model == O2_JOPAC);

	always_comb begin
		case (model)
			O2_C52:   den = 26'd35_624_000;
			O2_JOPAC: den = 26'd35_625_000;
			O2_G7000,
			O2_G7400: den = 26'd35_468_952;
			default:  den = 26'd42_954_545;
		endcase
	end

	logic [25:0] num [4];
	assign num[A_CPU]   = 26'd11_822_000;
	assign num[A_VOICE] = 26'd3_120_000;
	assign num[A_C7010] = 26'd4_433_619;
	assign num[A_C7420] = 26'd7_094_000;

	logic gate_cpu, gate_vid, gate_voice, gate_c7010, gate_c7420;

	assign gate_cpu   = run & cpu_run[0];
	assign gate_vid   = run;
	assign gate_voice = run & voice_fit;
	assign gate_c7010 = run & cpu_run[1] & c7010_fit;
	assign gate_c7420 = run & cpu_run[2] & c7420_fit;

	logic gate_acc [4];
	assign gate_acc[A_CPU]   = gate_cpu & plus;
	assign gate_acc[A_VOICE] = gate_voice;
	assign gate_acc[A_C7010] = gate_c7010;
	assign gate_acc[A_C7420] = gate_c7420 & (plus | (model == O2_ODYSSEY3));

	// Counter chains: CPU XTAL1, VDC CLK, X696.
	logic [3:0] cnt_cpu, cnt_vdc;
	logic [1:0] cnt_xv;
	logic [3:0] cpu_last, cpu_half, vdc_last, vdc_half;

	assign cpu_last = ntsc ? 4'd7  : 4'd5;
	assign cpu_half = ntsc ? 4'd4  : 4'd3;
	assign vdc_last = ntsc ? 4'd11 : 4'd9;
	assign vdc_half = ntsc ? 4'd6  : 4'd5;

	logic [26:0] acc   [4];
	logic        pulse [4];
	logic        phase [4];   // next pulse is a fall (two-edge channels)

	genvar i;
	generate
	for (i = 0; i < 4; i++) begin : g_acc
		logic [26:0] sum;
		logic        hit;

		assign sum = acc[i] + {1'b0, num[i]};
		assign hit = (sum >= {1'b0, den});

		always_ff @(posedge clk) begin
			if (park) begin
				acc[i]   <= 27'd0;
				pulse[i] <= 1'b0;
				phase[i] <= (i == A_CPU);
			end else if (ss_rst) begin
				acc[i]   <= 27'd0;
				pulse[i] <= 1'b0;
				phase[i] <= 1'b0;
			end else if (gate_acc[i]) begin
				acc[i]   <= hit ? sum - {1'b0, den} : sum;
				pulse[i] <= hit;
				if (pulse[i])
					phase[i] <= ~phase[i];
			end
		end
	end
	endgenerate

	always_ff @(posedge clk) begin
		if (park) begin
			cnt_cpu <= 4'd2;
			cnt_vdc <= 4'd6;
			cnt_xv  <= 2'd0;
		end else if (ss_rst) begin
			cnt_cpu <= 4'd0;
			cnt_vdc <= 4'd0;
			cnt_xv  <= 2'd0;
		end else begin
			if (gate_cpu & ~plus)
				cnt_cpu <= (cnt_cpu == cpu_last) ? 4'd0 : cnt_cpu + 4'd1;
			if (gate_vid & ~plus)
				cnt_vdc <= (cnt_vdc == vdc_last) ? 4'd0 : cnt_vdc + 4'd1;
			if (gate_vid & plus)
				cnt_xv <= cnt_xv + 2'd1;
		end
	end

	always_comb begin
		if (plus) begin
			ce_cpu      = gate_acc[A_CPU] & pulse[A_CPU] & ~phase[A_CPU];
			ce_cpu_fall = gate_acc[A_CPU] & pulse[A_CPU] &  phase[A_CPU];
		end else begin
			ce_cpu      = gate_cpu & (cnt_cpu == 4'd0);
			ce_cpu_fall = gate_cpu & (cnt_cpu == cpu_half);
		end
	end

	assign ce_vdc        = gate_vid & ~plus & (cnt_vdc == 4'd0);
	assign ce_vdc_fall   = gate_vid & ~plus & (cnt_vdc == vdc_half);
	assign ce_xv         = gate_vid &  plus & (cnt_xv == 2'd0);
	assign ce_xv_fall    = gate_vid &  plus & (cnt_xv == 2'd2);
	assign ce_voice      = gate_acc[A_VOICE] & pulse[A_VOICE];
	assign ce_c7010      = gate_acc[A_C7010] & pulse[A_C7010];
	assign ce_c7420      = gate_acc[A_C7420] & pulse[A_C7420] & ~phase[A_C7420];
	assign ce_c7420_fall = gate_acc[A_C7420] & pulse[A_C7420] &  phase[A_C7420];

	assign ss_dout = 64'd0;
endmodule
