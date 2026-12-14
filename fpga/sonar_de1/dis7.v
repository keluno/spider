module dis7(
	input [3:0] num,
	output [6:0] seven_seg
);


assign seven_seg[0] = (num[0] & !num[1] & !num[2] & !num[3]) | (!num[0] & !num[1] & num[2] & !num[3]);
assign seven_seg[1] = (num[2] & !num[3]) & (num[0] ^ num[1]);
assign seven_seg[2] = num == 4'b0010;
assign seven_seg[3] = (num == 4'b0100) | (num == 4'b0001) | (num == 4'b0111);
assign seven_seg[4] = (num[0] & !num[3]) | (num == 4'b0100) | (num == 4'b1001);
assign seven_seg[5] = (num[0] & num[1] & !num[3]) | (num == 4'b0001) | (num == 4'b0010);
assign seven_seg[6] = (num == 4'b0111) | (num[3:1] == 3'b000);
endmodule
