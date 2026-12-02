// Copyright (c) 2026 Jamie Blanks

// 74LS148 8-to-3 priority encoder, all pins active low. The highest active
// input wins. GS is low while enabled and any input is active; EO is low
// when enabled with no input active, which enables the next encoder in a
// chain.

module ttl_74ls148 (
	input  logic [7:0] i_n_i,   // 10 I0, 11, 12, 13, 1, 2, 3, 4 I7
	input  logic       ei_n_i,  // 5
	output logic [2:0] a_n_o,   // 9 A0, 7 A1, 6 A2
	output logic       gs_n_o,  // 14
	output logic       eo_n_o   // 15
);
	logic [2:0] top;
	logic       any;

	always_comb begin
		top = 3'd0;
		for (int i = 1; i < 8; i++)
			if (!i_n_i[i])
				top = 3'(i);
	end

	assign any    = ~&i_n_i;
	assign a_n_o  = (!ei_n_i && any) ? ~top : 3'b111;
	assign gs_n_o = ~(!ei_n_i && any);
	assign eo_n_o = ~(!ei_n_i && !any);
endmodule
