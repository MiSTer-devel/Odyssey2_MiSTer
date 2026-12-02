// Copyright (c) 2026 Jamie Blanks

// Board-edge stand-in for the keyboard membrane, the two sticks and the
// RESET key. It models switches only: the 74LS156 row driver and 74LS148
// column encoder are on the board, so priority and masking happen there.
//
// A closed key joins its row and column. The columns returned are every
// column reachable from a row the board pulls low, also through rows that
// float, as on the real membrane (ghosting):
//
//   rows low ──keys──> columns ──keys──> floating rows ──keys──> more columns
//
// The reach is grown one step per clk and starts over whenever the rows or
// the keys change; eight steps cover the 8 x 8 matrix, far inside the time
// the 8048 takes between writing P2 and reading P24-P27.
//
// Key legends: Odyssey2 and G7000 from their service manuals; C52 is taken
// as the G7000 (same QWERTY board). G7400, Jopac and Odyssey3 rows 6 and 7
// and their changes come from MAME's vpp and o3 maps (no drawing exists).

module o2_keys
	import o2_pkg::*;
(
	input  logic        clk,
	input  o2_model_e   model,
	input  logic [10:0] ps2_key,
	/* verilator lint_off UNUSEDSIGNAL */
	input  logic [31:0] joystick_0,
	input  logic [31:0] joystick_1,
	/* verilator lint_on UNUSEDSIGNAL */
	input  logic        joy_swap,
	input  logic [11:0] keypad,         // keys 1-9, 0, CLEAR, ENTER
	input  logic [7:0]  kb_row_n_i,
	output logic [7:0]  kb_col_n_o,
	output logic [4:0]  joy_row0_n_o,
	output logic [4:0]  joy_row1_n_o,
	output logic        reset_key_o
);
	// {mapped, row, col} for a PS/2 set-2 code.
	function automatic logic [6:0] key_pos(input logic vpp, input logic o3,
	                                       input logic ext, input logic [7:0] code);
		logic [6:0] k;
		k = 7'd0;
		case (code)
			8'h45: k = {1'b1, 3'd0, 3'd0};   // 0
			8'h16: k = {1'b1, 3'd0, 3'd1};   // 1
			8'h1E: k = {1'b1, 3'd0, 3'd2};
			8'h26: k = {1'b1, 3'd0, 3'd3};
			8'h25: k = {1'b1, 3'd0, 3'd4};
			8'h2E: k = {1'b1, 3'd0, 3'd5};
			8'h36: k = {1'b1, 3'd0, 3'd6};
			8'h3D: k = {1'b1, 3'd0, 3'd7};   // 7
			8'h3E: k = {1'b1, 3'd1, 3'd0};   // 8
			8'h46: k = {1'b1, 3'd1, 3'd1};   // 9
			8'h29: k = {1'b1, 3'd1, 3'd4};   // space
			8'h4A: k = ext ? {1'b1, 3'd5, 3'd2}    // keypad / = divide
			               : {1'b1, 3'd1, 3'd5};   // / ? = ?
			8'h4B: k = {1'b1, 3'd1, 3'd6};   // L
			8'h4D: k = {1'b1, 3'd1, 3'd7};   // P
			8'h79: k = {1'b1, 3'd2, 3'd0};   // keypad +
			8'h1D: k = {1'b1, 3'd2, 3'd1};   // W
			8'h24: k = {1'b1, 3'd2, 3'd2};   // E
			8'h2D: k = {1'b1, 3'd2, 3'd3};   // R
			8'h2C: k = {1'b1, 3'd2, 3'd4};   // T
			8'h3C: k = {1'b1, 3'd2, 3'd5};   // U
			8'h43: k = {1'b1, 3'd2, 3'd6};   // I
			8'h44: k = {1'b1, 3'd2, 3'd7};   // O
			8'h15: k = {1'b1, 3'd3, 3'd0};   // Q
			8'h1B: k = {1'b1, 3'd3, 3'd1};   // S
			8'h23: k = {1'b1, 3'd3, 3'd2};   // D
			8'h2B: k = {1'b1, 3'd3, 3'd3};   // F
			8'h34: k = {1'b1, 3'd3, 3'd4};   // G
			8'h33: k = {1'b1, 3'd3, 3'd5};   // H
			8'h3B: k = {1'b1, 3'd3, 3'd6};   // J
			8'h42: k = {1'b1, 3'd3, 3'd7};   // K
			8'h1C: k = {1'b1, 3'd4, 3'd0};   // A
			8'h1A: k = {1'b1, 3'd4, 3'd1};   // Z
			8'h22: k = {1'b1, 3'd4, 3'd2};   // X
			8'h21: k = {1'b1, 3'd4, 3'd3};   // C
			8'h2A: k = {1'b1, 3'd4, 3'd4};   // V
			8'h32: k = {1'b1, 3'd4, 3'd5};   // B
			8'h3A: k = {1'b1, 3'd4, 3'd6};   // M
			8'h49: k = {1'b1, 3'd4, 3'd7};   // .
			8'h4E,
			8'h7B: k = {1'b1, 3'd5, 3'd0};   // - and keypad -
			8'h7C: k = {1'b1, 3'd5, 3'd1};   // keypad * = times
			8'h55: k = {1'b1, 3'd5, 3'd3};   // =
			8'h35,
			8'h1F: k = {1'b1, 3'd5, 3'd4};   // Y, left GUI = YES
			8'h31,
			8'h27: k = {1'b1, 3'd5, 3'd5};   // N, right GUI = NO
			8'h66: k = {1'b1, 3'd5, 3'd6};   // backspace = CLEAR
			8'h5A: k = (ext && vpp && !o3) ? {1'b1, 3'd6, 3'd0}   // keypad enter = Ret
			                                : {1'b1, 3'd5, 3'd7};  // ENTER
			default: k = 7'd0;
		endcase

		if (vpp) begin
			case (code)
				8'h58: k = {1'b1, 3'd6, 3'd1};                                      // caps = Lock
				8'h4C: k = o3 ? {1'b1, 3'd6, 3'd3} : {1'b1, 3'd6, 3'd2};            // ; :
				8'h5D: k = o3 ? 7'd0 : {1'b1, 3'd6, 3'd3};                          // \ |
				8'h5B: k = o3 ? {1'b1, 3'd6, 3'd0} : {1'b1, 3'd6, 3'd4};            // ]
				8'h52: k = {1'b1, 3'd6, 3'd5};                                      // '
				8'h41: k = o3 ? {1'b1, 3'd6, 3'd2} : {1'b1, 3'd6, 3'd6};            // ,
				8'h54: k = o3 ? {1'b1, 3'd6, 3'd6} : {1'b1, 3'd6, 3'd7};            // [
				8'h7A: k = (o3 && ext) ? {1'b1, 3'd6, 3'd4} : k;                    // page down
				8'h7D: k = (o3 && ext) ? {1'b1, 3'd6, 3'd7} : k;                    // page up
				8'h12,
				8'h59: k = {1'b1, 3'd7, 3'd0};                                      // shift
				8'h69: k = ext ? {1'b1, 3'd7, 3'd1} : k;                            // end = Break
				8'h14: k = {1'b1, 3'd7, 3'd2};                                      // ctrl
				8'h76: k = {1'b1, 3'd7, 3'd7};                                      // esc
				default: ;
			endcase
		end
		return k;
	endfunction

	logic vpp, o3;
	assign o3  = (model == O2_ODYSSEY3);
	assign vpp = (model == O2_G7400) || (model == O2_JOPAC) || o3;

	// PS/2 key state, one bit per matrix crossing (row * 8 + column).
	/* verilator lint_off PROCASSINIT */
	logic [63:0] ps2_down = '0;
	logic        ps2_tog  = 1'b0;
	/* verilator lint_on PROCASSINIT */
	logic [6:0]  pos;

	assign pos = key_pos(vpp, o3, ps2_key[8], ps2_key[7:0]);

	always_ff @(posedge clk) begin
		ps2_tog <= ps2_key[10];
		if (ps2_tog != ps2_key[10] && pos[6])
			ps2_down[pos[5:0]] <= ps2_key[9];
	end

	// Pads. Pad 1 is held off while its Savestates button is down.
	logic [15:0] pad1, pad2;
	logic [4:0]  pad_r0, pad_r1;
	assign pad1   = joystick_0[16] ? 16'd0 : joystick_0[15:0];
	assign pad2   = joystick_1[15:0];
	assign pad_r0 = joy_swap ? pad2[4:0] : pad1[4:0];
	assign pad_r1 = joy_swap ? pad1[4:0] : pad2[4:0];

	// Pad buttons 1-9, 0 close the number keys (row 0 cols 1-7, row 1 cols 0-1, row 0 col 0).
	// The keypad input adds to them, and closes CLEAR and ENTER (row 5 cols 6-7).
	logic [9:0]  pad_num;
	logic [63:0] keys;
	assign pad_num = pad1[15:6] | pad2[15:6] | keypad[9:0];
	assign keys    = ps2_down | {16'd0, keypad[11:10], 30'd0, 6'd0, pad_num[8:7], pad_num[6:0], pad_num[9]};

	// Reach through the membrane.
	logic [7:0]  rows_low, row_q, rows_r, cols_r;
	logic [63:0] keys_q;
	logic [7:0]  cols_from_rows, rows_from_cols;

	assign rows_low = ~kb_row_n_i;

	always_comb begin
		cols_from_rows = 8'd0;
		rows_from_cols = 8'd0;
		for (int r = 0; r < 8; r++) begin
			if (rows_r[r])
				cols_from_rows = cols_from_rows | keys_q[r*8 +: 8];
			if (|(cols_r & keys_q[r*8 +: 8]))
				rows_from_cols[r] = 1'b1;
		end
	end

	always_ff @(posedge clk) begin
		row_q  <= rows_low;
		keys_q <= keys;
		if (rows_low != row_q || keys != keys_q) begin
			rows_r <= rows_low;
			cols_r <= 8'd0;
		end else begin
			rows_r <= rows_r | rows_from_cols;
			cols_r <= cols_r | cols_from_rows;
		end
		kb_col_n_o <= ~cols_r;

		// Sticks: board order up, right, down, left, action; 0 = closed.
		joy_row0_n_o <= ~{pad_r0[4], pad_r0[1], pad_r0[2], pad_r0[0], pad_r0[3]};
		joy_row1_n_o <= ~{pad_r1[4], pad_r1[1], pad_r1[2], pad_r1[0], pad_r1[3]};
		reset_key_o  <= pad1[5] | pad2[5];
	end
endmodule
