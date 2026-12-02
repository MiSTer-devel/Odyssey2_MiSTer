// Copyright (c) 2026 Jamie Blanks

// Savestate transfer engine.
//
// Parks the machine, then walks the scalar words (one 64-bit word per bus
// address) and each memory region (a byte at a time through its block RAM's
// second port) to or from one DDR3 slot. Slot layout, in 64-bit words:
//
//   0              [31:0] change counter, [63:32] size in 32-bit words
//   1 .. 512       scalar words 0-511
//   513 ..         regions 0-4 back to back, byte 0 in bits 7:0
//
// Save: the size is zeroed first, so a save cut short leaves a slot that a
// load refuses. Then the payload, the size, and last the change counter,
// each in its own write, so the HPS never sees a new counter over a
// half-written slot. The counter is the slot's old one plus one, so it
// always changes; with `to_sd` low it is left alone and the HPS does not
// write the file. The save then loads the slot it just wrote, so the
// saving machine and any machine that loads the slot later leave the same
// restore.
//
// Load: the size and the two identity words (scalar words 0 and 1) must
// match this build and machine, or the machine resumes untouched. Then ss_rst goes high
// and stays high over every word and region byte: its first clk sets every
// shadow to DEFAULT, and while it is high every saved register follows its
// shadow. ss_rst falls after the last region byte, the registers keep their
// values one clk later, and enables restart after one more idle clk, or
// once `ss_busy` is low if that is later. Work that never ends (an SD card
// that stops answering) holds the release at most RELEASE_LIMIT clk.
//
//   ss_rst  __/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\________
//   load    ___/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_______
//   words   _____X=X=X= ... =X=X=X_________   none in the first clk
//   stop    ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\____   one idle clk after load

module savestates #(
	parameter integer RELEASE_LIMIT = 33554432   // clk the release waits for ss_busy, about 1 s
) (
	input  logic        clk,
	input  logic        cancel,         // cold start: abort, then ss_rst for COLD_RST clk
	input  logic        save,           // one clk, only while idle
	input  logic        load,           // one clk, only while idle
	input  logic [1:0]  slot,           // valid with save or load
	input  logic [127:0] ident,         // {scalar word 1, scalar word 0}
	input  logic        to_sd,          // 1: a save updates the change counter
	input  logic        ss_busy,        // 1: a module has work in flight; hold the release
	output logic        idle,
	output logic        refused,        // one clk: load refused or the park failed

	output logic        park_req,
	input  logic        parked,
	input  logic        park_failed,

	output logic [63:0] ss_din,
	output logic [9:0]  ss_addr,
	output logic        ss_wren,
	output logic        ss_rst,
	input  logic [63:0] ss_dout,
	output logic [2:0]  ss_mem_type,
	output logic [14:0] ss_mem_addr,
	output logic [7:0]  ss_mem_din,
	output logic        ss_mem_wren,
	input  logic [7:0]  ss_mem_dout,

	output logic        ddr_req,
	output logic        ddr_rnw,
	output logic [28:0] ddr_addr,
	output logic [63:0] ddr_din,
	output logic [7:0]  ddr_be,
	input  logic        ddr_done,
	input  logic [63:0] ddr_dout
);
	`include "ss_map.svh"

	localparam [28:0] SLOT0      = 29'(SS_DDR_BASE >> 3);
	localparam [31:0] SIZE       = 32'(SS_STATE_WORDS32);
	localparam [9:0]  LAST_WORD  = 10'(SS_INTERNAL_WORDS - 1);
	localparam [2:0]  LAST_TYPE  = 3'(SS_MEM_COUNT - 1);
	// A cold start holds ss_rst this long, so every edge history has
	// followed its pin before the shadows let go.
	localparam int    COLD_RST   = 4;
	localparam int      RW       = $clog2(RELEASE_LIMIT + 1);
	localparam [RW-1:0] REL_GIVE = RELEASE_LIMIT[RW-1:0];

	function automatic logic [14:0] region_last(input logic [2:0] t);
		case (t)
			SS_MEM_CPU_RAM:   return 15'(SS_MEM_CPU_RAM_SIZE - 1);
			SS_MEM_EXT_RAM:   return 15'(SS_MEM_EXT_RAM_SIZE - 1);
			SS_MEM_PLUS_RAM:  return 15'(SS_MEM_PLUS_RAM_SIZE - 1);
			SS_MEM_CHESS_RAM: return 15'(SS_MEM_CHESS_RAM_SIZE - 1);
			default:          return 15'(SS_MEM_HOME_RAM_SIZE - 1);
		endcase
	endfunction

	typedef enum logic [4:0] {
		E_IDLE,
		E_PARK,      // wait for the park, then read the slot header
		E_HDR,       // header read: save keeps the counter, load checks the size
		E_CLR,       // save: size zeroed
		E_ID,        // load: identity words read and checked
		E_ID2,
		E_SV_GET,    // save: ss_dout of ss_addr sampled, written to DDR3
		E_SV_PUT,
		E_LD_GET,    // load: word read from DDR3, written on the bus
		E_LD_PUT,
		E_SM_GET,    // save: region byte read, eight to a DDR3 write
		E_SM_PUT,
		E_LM_GET,    // load: DDR3 word read, eight region byte writes
		E_LM_PUT,
		E_LM_GAP,
		E_SIZE,      // save: size, then counter
		E_COUNT,
		E_END        // release the park
	} est_e;

	/* verilator lint_off PROCASSINIT */
	est_e        st        = E_IDLE;
	logic        op_load   = 1'b0;
	logic [28:0] base      = 29'd0;
	logic [28:0] dptr      = 29'd0;
	logic [31:0] count     = 32'd0;
	logic [63:0] word      = 64'd0;
	logic [1:0]  wait_n    = 2'd0;
	logic        restore_q = 1'b0;   // holds ss_rst over a restore
	logic [2:0]  cold_n    = 3'd0;   // cold-start ss_rst clk still to come
	logic        park_q    = 1'b0;
	logic        refused_q = 1'b0;
	logic [63:0] din_q     = 64'd0;
	logic [9:0]  addr_q    = 10'd0;
	logic        wren_q    = 1'b0;
	logic        rst_q     = 1'b0;
	logic [2:0]  mtype_q   = 3'd0;
	logic [14:0] maddr_q   = 15'd0;
	logic [7:0]  mdin_q    = 8'd0;
	logic        mwren_q   = 1'b0;
	logic        dreq_q    = 1'b0;
	logic        drnw_q    = 1'b0;
	logic [28:0] daddr_q   = 29'd0;
	logic [63:0] ddin_q    = 64'd0;
	logic [7:0]  dbe_q     = 8'hFF;
	logic [RW-1:0] rel_t   = '0;     // clk the release has waited for ss_busy
	/* verilator lint_on PROCASSINIT */

	logic region_end, last_region;

	assign region_end  = (maddr_q == region_last(mtype_q));
	assign last_region = (mtype_q == LAST_TYPE);

	always_ff @(posedge clk) begin
		wren_q    <= 1'b0;
		mwren_q   <= 1'b0;
		dreq_q    <= 1'b0;
		refused_q <= 1'b0;
		rst_q     <= cancel || restore_q || (cold_n != 3'd0);
		if (cold_n != 3'd0)
			cold_n <= cold_n - 3'd1;

		if (cancel) begin
			cold_n    <= 3'(COLD_RST - 1);
			st        <= E_IDLE;
			restore_q <= 1'b0;
			park_q    <= 1'b0;
			addr_q  <= 10'd0;
			mtype_q <= 3'd0;
			maddr_q <= 15'd0;
		end else begin
			case (st)
				E_IDLE: begin
					rel_t <= '0;
					if (save || load) begin
						op_load <= load;
						base    <= SLOT0 + {10'd0, slot, 17'd0};
						park_q  <= 1'b1;
						st      <= E_PARK;
					end
				end

				E_PARK:
					if (park_failed) begin
						refused_q <= 1'b1;
						st        <= E_END;
					end else if (parked) begin
						dreq_q  <= 1'b1;
						drnw_q  <= 1'b1;
						daddr_q <= base;
						st      <= E_HDR;
					end

				E_HDR:
					if (ddr_done) begin
						dptr <= base + 29'd1;
						if (!op_load) begin
							count  <= ddr_dout[31:0] + 32'd1;
							dreq_q <= 1'b1;
							drnw_q <= 1'b0;
							ddin_q <= 64'd0;
							dbe_q  <= 8'hF0;
							st     <= E_CLR;
						end else if (ddr_dout[63:32] != SIZE) begin
							refused_q <= 1'b1;
							st        <= E_END;
						end else begin
							dreq_q  <= 1'b1;
							daddr_q <= base + 29'd1;
							st      <= E_ID;
						end
					end

				E_ID:
					if (ddr_done) begin
						if (ddr_dout != ident[63:0]) begin
							refused_q <= 1'b1;
							st        <= E_END;
						end else begin
							dreq_q  <= 1'b1;
							daddr_q <= base + 29'd2;
							st      <= E_ID2;
						end
					end

				E_ID2:
					if (ddr_done) begin
						if (ddr_dout != ident[127:64]) begin
							refused_q <= 1'b1;
							st        <= E_END;
						end else begin
							// The first write lands no sooner than the third
							// clk of ss_rst: the DDR3 read takes at least two.
							rst_q     <= 1'b1;
							restore_q <= 1'b1;
							addr_q    <= 10'd0;
							dreq_q  <= 1'b1;
							daddr_q <= dptr;
							st      <= E_LD_GET;
						end
					end

				E_CLR:
					if (ddr_done) begin
						addr_q <= 10'd0;
						st     <= E_SV_GET;
					end

				// Save, scalar words: ss_dout follows ss_addr combinationally.
				E_SV_GET: begin
					dreq_q  <= 1'b1;
					drnw_q  <= 1'b0;
					daddr_q <= dptr;
					ddin_q  <= ss_dout;
					dbe_q   <= 8'hFF;
					st      <= E_SV_PUT;
				end

				E_SV_PUT:
					if (ddr_done) begin
						dptr <= dptr + 29'd1;
						if (addr_q == LAST_WORD) begin
							addr_q  <= 10'd0;
							mtype_q <= 3'd0;
							maddr_q <= 15'd0;
							wait_n  <= 2'd0;
							st      <= E_SM_GET;
						end else begin
							addr_q <= addr_q + 10'd1;
							st     <= E_SV_GET;
						end
					end

				// Load, scalar words.
				E_LD_GET:
					if (ddr_done) begin
						din_q  <= ddr_dout;
						wren_q <= 1'b1;
						st     <= E_LD_PUT;
					end

				E_LD_PUT: begin
					dreq_q  <= 1'b1;
					daddr_q <= dptr + 29'd1;
					dptr    <= dptr + 29'd1;
					if (addr_q == LAST_WORD) begin
						addr_q  <= 10'd0;
						mtype_q <= 3'd0;
						maddr_q <= 15'd0;
						st      <= E_LM_GET;
					end else begin
						addr_q <= addr_q + 10'd1;
						st     <= E_LD_GET;
					end
				end

				// Save, regions: the byte is valid two clk after its address,
				// sampled on the third.
				E_SM_GET: begin
					wait_n <= wait_n + 2'd1;
					if (wait_n == 2'd2) begin
						wait_n <= 2'd0;
						word   <= {ss_mem_dout, word[63:8]};
						if (maddr_q[2:0] == 3'd7) begin
							dreq_q  <= 1'b1;
							drnw_q  <= 1'b0;
							daddr_q <= dptr;
							ddin_q  <= {ss_mem_dout, word[63:8]};
							dbe_q   <= 8'hFF;
							st      <= E_SM_PUT;
						end else begin
							maddr_q <= maddr_q + 15'd1;
						end
					end
				end

				E_SM_PUT:
					if (ddr_done) begin
						dptr <= dptr + 29'd1;
						if (!region_end) begin
							maddr_q <= maddr_q + 15'd1;
							st      <= E_SM_GET;
						end else if (!last_region) begin
							mtype_q <= mtype_q + 3'd1;
							maddr_q <= 15'd0;
							st      <= E_SM_GET;
						end else begin
							mtype_q <= 3'd0;
							maddr_q <= 15'd0;
							dreq_q  <= 1'b1;
							daddr_q <= base;
							ddin_q  <= {SIZE, 32'd0};
							dbe_q   <= 8'hF0;
							st      <= E_SIZE;
						end
					end

				// Load, regions: one byte write every other clk.
				E_LM_GET:
					if (ddr_done) begin
						word    <= {8'd0, ddr_dout[63:8]};
						mdin_q  <= ddr_dout[7:0];
						mwren_q <= 1'b1;
						st      <= E_LM_PUT;
					end

				E_LM_PUT:
					st <= E_LM_GAP;

				E_LM_GAP:
					if (maddr_q[2:0] != 3'd7) begin
						maddr_q <= maddr_q + 15'd1;
						word    <= {8'd0, word[63:8]};
						mdin_q  <= word[7:0];
						mwren_q <= 1'b1;
						st      <= E_LM_PUT;
					end else if (!region_end || !last_region) begin
						if (region_end) begin
							mtype_q <= mtype_q + 3'd1;
							maddr_q <= 15'd0;
						end else begin
							maddr_q <= maddr_q + 15'd1;
						end
						dreq_q  <= 1'b1;
						daddr_q <= dptr + 29'd1;
						dptr    <= dptr + 29'd1;
						st      <= E_LM_GET;
					end else begin
						mtype_q   <= 3'd0;
						maddr_q   <= 15'd0;
						addr_q    <= 10'd0;
						rst_q     <= 1'b0;
						restore_q <= 1'b0;
						st        <= E_END;
					end

				E_SIZE:
					if (ddr_done) begin
						dreq_q <= 1'b1;
						if (to_sd) begin
							ddin_q <= {32'd0, count};
							dbe_q  <= 8'h0F;
							st     <= E_COUNT;
						end else begin
							op_load <= 1'b1;
							drnw_q  <= 1'b1;
							st      <= E_HDR;
						end
					end

				// Read the slot back through the load path.
				E_COUNT:
					if (ddr_done) begin
						op_load <= 1'b1;
						dreq_q  <= 1'b1;
						drnw_q  <= 1'b1;
						st      <= E_HDR;
					end

				// After a restore: ss_rst is low and `load` high in the first
				// clk here; stop falls two clk after the park request drops,
				// leaving at least one idle clk in which block-RAM-backed
				// outputs follow the restored registers. A park that failed
				// never stopped the machine, so it does not wait.
				E_END:
					if (!ss_busy || !parked || rel_t == REL_GIVE) begin
						park_q <= 1'b0;
						st     <= E_IDLE;
					end else begin
						rel_t <= rel_t + 1'b1;
					end

				default:
					st <= E_IDLE;
			endcase
		end
	end

	assign idle        = (st == E_IDLE);
	assign refused     = refused_q;
	assign park_req    = park_q;
	assign ss_din      = din_q;
	assign ss_addr     = addr_q;
	assign ss_wren     = wren_q;
	assign ss_rst      = rst_q;
	assign ss_mem_type = mtype_q;
	assign ss_mem_addr = maddr_q;
	assign ss_mem_din  = mdin_q;
	assign ss_mem_wren = mwren_q;
	assign ddr_req     = dreq_q;
	assign ddr_rnw     = drnw_q;
	assign ddr_addr    = daddr_q;
	assign ddr_din     = ddin_q;
	assign ddr_be      = dbe_q;
endmodule
