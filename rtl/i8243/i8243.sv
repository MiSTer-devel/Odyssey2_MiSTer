// Copyright (c) 2026 Jamie Blanks

// Intel 8243 MCS-48 I/O expander.
//
// Each transfer is one PROG low pulse on the 4-bit P2 bus:
//
//   PROG  ‾‾‾‾\________________/‾‾‾‾
//   P2    =={op,port}=====( data )====    write, OR, AND: 8048 drives data
//   P2    =={op,port}==( port pins )==    read: the 8243 drives P2
//
// The fall latches {P23,P22} = 00 read, 01 write, 10 OR, 11 AND and
// {P21,P20} = port 4-7. A read turns the port into an input at once and
// sends its pins to P2 until PROG rises. A write, OR or AND loads the port
// latch at the rise and turns the port into an output.
//
// Ports 4-7 are true 3-state: a written 1 is driven high, and a read
// leaves the port floating. CS high makes PROG edges do nothing and keeps
// P2 floating.
//
// PROG, P2 and CS are sampled every clk. An edge acts on the P2 and CS
// levels from the sample before it, so a hold time shorter than a clk
// still works.
//
// Only the port latches and drives are saved. A save is taken with PROG
// high; the opcode is latched again at the next PROG fall.

module i8243 #(
	parameter integer SS_BASE   = 128,
	parameter bit     SAVESTATE = 1'b1
) (
	input  logic        clk,

	input  logic [3:0]  p5_i,           // 1 P50, 23 P51, 22 P52, 21 P53
	output logic [3:0]  p5_o,
	output logic        p5_oe,
	input  logic [3:0]  p4_i,           // 2-5 P40-P43
	output logic [3:0]  p4_o,
	output logic        p4_oe,
	input  logic        cs_n_i,         // 6
	input  logic        prog_i,         // 7
	input  logic [3:0]  p2_i,           // 11 P20, 10 P21, 9 P22, 8 P23
	output logic [3:0]  p2_o,
	output logic        p2_oe,
	input  logic [3:0]  p7_i,           // 13-16 P70-P73
	output logic [3:0]  p7_o,
	output logic        p7_oe,
	input  logic [3:0]  p6_i,           // 20 P60, 19 P61, 18 P62, 17 P63
	output logic [3:0]  p6_o,
	output logic        p6_oe,

	input  logic [63:0] ss_din,
	input  logic [9:0]  ss_addr,
	input  logic        ss_wren,
	input  logic        ss_rst,
	output logic [63:0] ss_dout
);
	import i8243_pkg::*;

	localparam [1:0] OP_READ  = 2'd0;
	localparam [1:0] OP_WRITE = 2'd1;
	localparam [1:0] OP_OR    = 2'd2;

	logic [3:0][3:0] port_lat;      // index 0 = port 4
	logic [3:0]      port_drive;
	logic [1:0]      op;
	logic [1:0]      sel;
	logic            in_cycle;      // PROG low, and CS was low when it fell
	logic            prog_q;
	logic [3:0]      p2_q;
	logic            cs_n_q;

	wire prog_fall = prog_q & ~prog_i;
	wire prog_rise = ~prog_q & prog_i;

	logic [3:0] new_lat;
	always_comb begin
		case (op)
			OP_WRITE: new_lat = p2_q;
			OP_OR:    new_lat = port_lat[sel] | p2_q;
			default:  new_lat = port_lat[sel] & p2_q;
		endcase
	end

	i8243_state_t ss_st;
	logic         ss_load;

	ss_state #(
		.ADDR      (SS_BASE),
		.BITS      (I8243_SS_BITS),
		.DEFAULT   ('0),
		.SAVESTATE (SAVESTATE)
	) u_ss (
		.clk(clk), .ss_din(ss_din), .ss_addr(ss_addr), .ss_wren(ss_wren), .ss_rst(ss_rst),
		.ss_dout(ss_dout), .live({port_lat, port_drive}), .saved(ss_st), .load(ss_load)
	);

	always_ff @(posedge clk) begin
		if (ss_load) begin
			port_lat   <= ss_st.port_lat;
			port_drive <= ss_st.port_drive;
			op         <= OP_READ;
			sel        <= 2'd0;
			in_cycle   <= 1'b0;
			prog_q     <= prog_i;
			p2_q       <= p2_i;
			cs_n_q     <= cs_n_i;
		end else begin
			prog_q <= prog_i;
			p2_q   <= p2_i;
			cs_n_q <= cs_n_i;

			if (prog_fall) begin
				in_cycle <= ~cs_n_q;
				if (!cs_n_q) begin
					op  <= p2_q[3:2];
					sel <= p2_q[1:0];
					if (p2_q[3:2] == OP_READ)
						port_drive[p2_q[1:0]] <= 1'b0;
				end
			end else if (prog_rise) begin
				in_cycle <= 1'b0;
				if (in_cycle && !cs_n_q && op != OP_READ) begin
					port_lat[sel]   <= new_lat;
					port_drive[sel] <= 1'b1;
				end
			end
		end
	end

	always_comb begin
		case (sel)
			2'd0:    p2_o = p4_i;
			2'd1:    p2_o = p5_i;
			2'd2:    p2_o = p6_i;
			default: p2_o = p7_i;
		endcase
	end

	assign p2_oe = in_cycle & (op == OP_READ) & ~cs_n_i;

	assign p4_o  = port_lat[0];
	assign p5_o  = port_lat[1];
	assign p6_o  = port_lat[2];
	assign p7_o  = port_lat[3];
	assign p4_oe = port_drive[0];
	assign p5_oe = port_drive[1];
	assign p6_oe = port_drive[2];
	assign p7_oe = port_drive[3];
endmodule
