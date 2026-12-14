module en_register_32(input wire [31:0] D, input wire clk, en, output reg [31:0] Q);

	always@(posedge clk) begin
		if (en)
			Q <= D;
	end
	
endmodule
