// Copyright (c) 2026 Jamie Blanks

// One 64-bit DDR3 access at a time for the savestate engine, burst length 1.
//
// A command is held until the controller takes it (busy low), and a read
// then waits for its data however long the HPS keeps the memory. Once
// started, an access always runs to the end, even if the engine has given
// up on it, because the controller cannot take a command back and a read
// must still drain. The engine waits for `idle` before its next request.
//
//   req     _/‾\________________________
//   ddr_rd  ___/‾‾‾‾‾‾‾\________________   held while busy
//   busy    ___/‾‾‾‾\___________________
//   ready   ____________________/‾\_____   any number of clk later
//   done    ______________________/‾\___   dout valid

module ss_ddr (
	input  logic        clk,

	input  logic        req,          // one clk, only while idle
	input  logic        rnw,
	input  logic [28:0] addr,
	input  logic [63:0] din,
	input  logic [7:0]  be,
	output logic        done,         // one clk: write taken, or read data in dout
	output logic [63:0] dout,
	output logic        idle,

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
	typedef enum logic [1:0] { D_IDLE, D_CMD, D_READ } dst_e;

	/* verilator lint_off PROCASSINIT */
	dst_e        st     = D_IDLE;
	logic        rd_q   = 1'b0;
	logic        we_q   = 1'b0;
	logic        done_q = 1'b0;
	logic [28:0] addr_q = 29'd0;
	logic [63:0] din_q  = 64'd0;
	logic [7:0]  be_q   = 8'd0;
	logic [63:0] dout_q = 64'd0;
	/* verilator lint_on PROCASSINIT */

	always_ff @(posedge clk) begin
		done_q <= 1'b0;
		case (st)
			D_IDLE:
				if (req) begin
					addr_q <= addr;
					din_q  <= din;
					be_q   <= rnw ? 8'hFF : be;
					rd_q   <= rnw;
					we_q   <= !rnw;
					st     <= D_CMD;
				end
			// The data beat is taken even in the clk the read is accepted.
			D_CMD:
				if (!ddr_busy) begin
					rd_q <= 1'b0;
					we_q <= 1'b0;
					if (rd_q && !ddr_dout_ready) begin
						st <= D_READ;
					end else begin
						dout_q <= ddr_dout;
						done_q <= 1'b1;
						st     <= D_IDLE;
					end
				end
			D_READ:
				if (ddr_dout_ready) begin
					dout_q <= ddr_dout;
					done_q <= 1'b1;
					st     <= D_IDLE;
				end
			default:
				st <= D_IDLE;
		endcase
	end

	assign done         = done_q;
	assign dout         = dout_q;
	assign idle         = (st == D_IDLE);
	assign ddr_burstcnt = 8'd1;
	assign ddr_addr     = addr_q;
	assign ddr_din      = din_q;
	assign ddr_be       = be_q;
	assign ddr_rd       = rd_q;
	assign ddr_we       = we_q;
endmodule
