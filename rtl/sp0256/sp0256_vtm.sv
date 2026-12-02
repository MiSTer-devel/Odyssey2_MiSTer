// Copyright (c) 2026 Jamie Blanks

// SP0256 vocal tract model: parameter registers, pitch and noise source, the
// 12-pole filter and the pulse-width DAC.
//
// One sample period is 312 OSC1 clocks (10 kHz), cut into six 52-clock slots.
// Slot j runs filter stage j on one shared second-order section:
//
//   s  = s + B*z1 / 512 + 2F*z0 / 512        16-bit wrapping sum
//   z1 = z0,  z0 = s
//
// B and F come from the 8-bit registers through the coefficient table, a sign
// and a 9-bit magnitude (T x 512). Each product is a shift-and-add over the
// magnitude, one bit per clock:
//
//   ph   0      1-9        10      11      12     13-21      22      23
//        B mag  B x z1     sign    s += .  F mag  F x z0     sign    s += .
//                                                                    z1 = z0
//                                                                    z0 = s
//
// The source fires at the start of each period while a frame runs. Voiced:
// an impulse of height A every P periods. Unvoiced (P = 0): +A or -A from a
// 15-bit noise register, with a 64-period count. After R counts the frame
// ends; that period makes no sample and the controller takes over until it
// starts the next frame. AI and PI are added to A and P as each count
// completes, and the next count starts from the new values. Each frame starts
// with a cleared delay line; no GI document says so either way.

module sp0256_vtm #(
	parameter integer SS_BASE   = 300,
	parameter bit     SAVESTATE = 1'b1   // 0: no savestate words
) (
	input  logic        clk,
	input  logic        ce,
	input  logic        reset,

	// controller side
	input  logic        wr_en,
	input  logic [3:0]  wr_idx,
	input  logic [7:0]  wr_data,
	input  logic [15:0] clr_mask,      // zero these registers
	input  logic [3:0]  rd_idx,
	output logic [7:0]  rd_data,
	input  logic        start,         // begin a frame of start_rpt counts
	input  logic [5:0]  start_rpt,
	output logic        busy,
	input  logic        idle,          // sequencer halted: output silence
	output logic        stage_end,     // last clock of a 52-clock slot

	output logic [6:0]  dac,
	output logic        dac_ce,
	output logic        pwm,

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	import sp0256_pkg::*;

	// Register file: 0 A, 1 P, 2 B0, 3 F0, ... 12 B5, 13 F5, 14 AI, 15 PI.
	logic [7:0]  r [16];

	logic [15:0] z0 [6];               // z0[0], z1[0] belong to the stage in progress
	logic [15:0] z1 [6];
	logic [14:0] rng;
	logic [7:0]  cnt;
	logic [5:0]  rpt;
	logic        run;                  // this period makes a sample
	logic [2:0]  stage;
	logic [5:0]  ph;
	logic [15:0] s;
	logic [25:0] macc;
	logic [15:0] out_s;
	logic        out_ready;
	logic [8:0]  mag;                  // coefficient magnitude for the product
	logic        neg;                  // coefficient is negative

	/* verilator lint_off PROCASSINIT */
	logic [6:0]  dac_q    = 7'd64;
	logic [7:0]  pwm_left = 8'd0;
	/* verilator lint_on PROCASSINIT */

	assign rd_data   = r[rd_idx];
	assign stage_end = (ph == 6'd51);
	assign pwm       = (pwm_left != 8'd0);
	assign dac       = dac_q;

	// Coefficient table T x 512 is four straight segments:
	// 8i+1 to 37, 4i+149 to 69, 2i+287 to 97, i+384 to 127.
	function automatic [8:0] coef_mag(input logic [7:0] x);
		logic [6:0] i;
		logic [9:0] i10;
		// Codes with bit 7 set are negative two's complement values.
		i   = x[7] ? 7'(~x[6:0] + 7'd1) : x[6:0];
		i10 = {3'd0, i};
		if (i == 7'd0)
			coef_mag = 9'd0;
		else if (i <= 7'd37)
			coef_mag = 9'((i10 << 3) + 10'd1);
		else if (i <= 7'd69)
			coef_mag = 9'((i10 << 2) + 10'd149);
		else if (i <= 7'd97)
			coef_mag = 9'((i10 << 1) + 10'd287);
		else
			coef_mag = 9'(i10 + 10'd384);
	endfunction

	logic [7:0] rb, rf;
	assign rb = r[{stage, 1'b0} + 4'd2];
	assign rf = r[{stage, 1'b0} + 4'd3];

	// Product, magnitude MSB first. A code with bit 7 clear gives a negative
	// coefficient. Then B / 512 or 2F / 512, rounded down; only the low 16
	// bits reach s.
	logic        mul_b, mul_f;
	logic [3:0]  mbit;
	logic [15:0] mz;
	logic [25:0] macc_base, macc_step;
	logic [15:0] term, s_next;

	assign mul_b     = (ph >= 6'd1)  && (ph <= 6'd9);
	assign mul_f     = (ph >= 6'd13) && (ph <= 6'd21);
	assign mbit      = mul_b ? 4'(6'd9 - ph) : 4'(6'd21 - ph);
	assign mz        = mul_b ? z1[0] : z0[0];
	assign macc_base = (ph == 6'd1 || ph == 6'd13) ? 26'd0 : {macc[24:0], 1'b0};
	assign macc_step = macc_base + ((mag & (9'd1 << mbit)) != 9'd0 ? {{10{mz[15]}}, mz} : 26'd0);
	assign term      = (ph == 6'd11) ? macc[24:9] : macc[23:8];
	assign s_next    = s + term;

	// Source step at the start of each period.
	logic        tick;
	logic        expire;
	logic        nbit;
	logic [14:0] rng_next;
	logic [15:0] exc;

	assign tick     = ce && (stage == 3'd0) && (ph == 6'd0);
	assign expire   = (cnt <= 8'd1);
	assign nbit     = rng[0];
	assign rng_next = {1'b0, rng[14:1]} ^ (nbit ? 15'h4001 : 15'h0000);

	// A count completes here unless the frame has only just started (cnt = 0).
	logic       step;
	logic [7:0] a_now, p_now;
	assign step  = expire && (cnt != 8'd0);
	assign a_now = step ? r[0] + r[14] : r[0];
	assign p_now = step ? r[1] + r[15] : r[1];

	// Amplitude: 5-bit mantissa shifted by a 3-bit exponent.
	logic [11:0] amp;
	assign amp = 12'({7'd0, a_now[4:0]} << a_now[7:5]);

	always_comb begin
		if (p_now == 8'd0)
			exc = nbit ? 16'(-{4'd0, amp}) : {4'd0, amp};
		else if (expire)
			exc = {4'd0, amp};
		else
			exc = 16'd0;
	end

	// DAC code: the top seven bits of the 8-bit clipped output, offset by 64.
	logic [11:0] o12;
	logic [6:0]  out_code;
	assign o12 = out_s[15:4];
	always_comb begin
		if ($signed(o12) > 12'sd127)
			out_code = 7'd127;
		else if ($signed(o12) < -12'sd128)
			out_code = 7'd0;
		else
			out_code = 7'(o12[7:1] + 7'd64);
	end

	// Every register is saved but the one-clk DAC strobe, which is low
	// whenever the chip is stopped.
	sp0256_vtm_state_t ss_live, ss_st;
	logic              ss_load;

	integer k;

	// Slot timer and DAC. These run in reset too: they are the clock chain.
	always_ff @(posedge clk) begin
		dac_ce <= 1'b0;
		if (ss_load) begin
			stage    <= ss_st.stage;
			ph       <= ss_st.ph;
			dac_q    <= ss_st.dac_q;
			pwm_left <= ss_st.pwm_left;
		end else if (ce) begin
			if (ph == 6'd51) begin
				ph    <= 6'd0;
				stage <= (stage == 3'd5) ? 3'd0 : stage + 3'd1;
			end else begin
				ph <= ph + 6'd1;
			end

			if (tick) begin
				if (reset || idle) begin
					dac_q    <= 7'd64;
					dac_ce   <= (dac_q != 7'd64);
					pwm_left <= 8'd128;
				end else if (out_ready) begin
					dac_q    <= out_code;
					dac_ce   <= 1'b1;
					pwm_left <= {out_code, 1'b0};
				end else begin
					pwm_left <= {dac_q, 1'b0};
				end
			end else if (pwm_left != 8'd0) begin
				pwm_left <= pwm_left - 8'd1;
			end
		end
	end

	// Source, filter and parameter registers.
	always_ff @(posedge clk) begin
		if (ss_load) begin
			for (k = 0; k < 16; k = k + 1)
				r[k] <= ss_st.r[k];
			for (k = 0; k < 6; k = k + 1) begin
				z0[k] <= ss_st.z0[k];
				z1[k] <= ss_st.z1[k];
			end
			rng       <= ss_st.rng;
			cnt       <= ss_st.cnt;
			rpt       <= ss_st.rpt;
			busy      <= ss_st.busy;
			run       <= ss_st.run;
			out_ready <= ss_st.out_ready;
			s         <= ss_st.s;
			macc      <= ss_st.macc;
			out_s     <= ss_st.out_s;
			mag       <= ss_st.mag;
			neg       <= ss_st.neg;
		end else if (reset && ce) begin
			for (k = 0; k < 16; k = k + 1) r[k] <= 8'd0;
			for (k = 0; k < 6; k = k + 1) begin
				z0[k] <= 16'd0;
				z1[k] <= 16'd0;
			end
			rng       <= 15'd1;
			cnt       <= 8'd0;
			rpt       <= 6'd0;
			busy      <= 1'b0;
			run       <= 1'b0;
			out_ready <= 1'b0;
		end else if (ce) begin
			// Controller writes land only between frames.
			for (k = 0; k < 16; k = k + 1)
				if (clr_mask[k]) r[k] <= 8'd0;
			if (wr_en)
				r[wr_idx] <= wr_data;

			if (start) begin
				busy <= 1'b1;
				rpt  <= start_rpt;
				cnt  <= 8'd0;
				for (k = 0; k < 6; k = k + 1) begin
					z0[k] <= 16'd0;
					z1[k] <= 16'd0;
				end
			end

			if (tick && out_ready)
				out_ready <= 1'b0;

			if (tick && busy) begin
				rng <= rng_next;
				if (step) begin
					r[0] <= a_now;
					r[1] <= p_now;
				end
				if (expire && rpt == 6'd0) begin
					busy <= 1'b0;
					run  <= 1'b0;
					cnt  <= 8'd0;
				end else begin
					run <= 1'b1;
					s   <= exc;
					if (expire) begin
						cnt <= (p_now != 8'd0) ? p_now : 8'd64;
						rpt <= rpt - 6'd1;
					end else begin
						cnt <= cnt - 8'd1;
					end
				end
			end else if (tick) begin
				run <= 1'b0;
			end

			if (ph == 6'd0 || ph == 6'd12) begin
				mag <= coef_mag((ph == 6'd0) ? rb : rf);
				neg <= ~((ph == 6'd0) ? rb[7] : rf[7]);
			end

			if (run) begin
				if (mul_b || mul_f)
					macc <= macc_step;
				else if ((ph == 6'd10 || ph == 6'd22) && neg)
					macc <= 26'(-macc);

				if (ph == 6'd11) begin
					s <= s_next;
				end else if (ph == 6'd23) begin
					s <= s_next;
					for (k = 0; k < 5; k = k + 1) begin
						z0[k] <= z0[k + 1];
						z1[k] <= z1[k + 1];
					end
					z0[5] <= s_next;
					z1[5] <= z0[0];
				end else if (ph == 6'd24 && stage == 3'd5) begin
					out_s     <= s;
					out_ready <= 1'b1;
				end
			end
		end
	end

	// Savestate words: the state struct from SS_BASE up, low bits first.

	always_comb begin
		ss_live = '0;
		for (int i = 0; i < 16; i++)
			ss_live.r[i] = r[i];
		for (int i = 0; i < 6; i++) begin
			ss_live.z0[i] = z0[i];
			ss_live.z1[i] = z1[i];
		end
		ss_live.rng       = rng;
		ss_live.cnt       = cnt;
		ss_live.rpt       = rpt;
		ss_live.busy      = busy;
		ss_live.run       = run;
		ss_live.out_ready = out_ready;
		ss_live.stage     = stage;
		ss_live.ph        = ph;
		ss_live.s         = s;
		ss_live.macc      = macc;
		ss_live.out_s     = out_s;
		ss_live.mag       = mag;
		ss_live.neg       = neg;
		ss_live.dac_q     = dac_q;
		ss_live.pwm_left  = pwm_left;
	end

	// Power-on: noise register 1, DAC at silence.
	function automatic sp0256_vtm_state_t ss_default();
		ss_default       = '0;
		ss_default.rng   = 15'd1;
		ss_default.dac_q = 7'd64;
	endfunction

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (SP0256_VTM_SS_BITS),
		.DEFAULT   (SP0256_VTM_SS_BITS'(ss_default())),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk(clk), .ss_din(ss_din), .ss_addr(ss_addr), .ss_wren(ss_wren), .ss_rst(ss_rst),
		.ss_dout(ss_dout), .live(ss_live), .saved(ss_st), .load(ss_load)
	);
endmodule
