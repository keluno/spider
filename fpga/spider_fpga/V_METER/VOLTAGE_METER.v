module VOLTAGE_METER (
      input CLK_50,//CLOCK2_50
		
      //ADC 
      inout              ADC_CS_N,
      output             ADC_DIN,
      input              ADC_DOUT,
      output             ADC_SCLK,
		
		//BCD HEX 
		output [6:0] HEX0,
		output [6:0] HEX1,
		
		//LEVEL LED 
		output [9:0] LED		
);

//***TIME-SCALE
reg 	[7:0] TIME;
always @(posedge CLK_50  ) 	TIME<=TIME+1;

//***ADC
wire [15:0] ADC_D ;
wire        SYS_CLK ;

//***ADC SYSTEM-CLOCK
assign      SYS_CLK =TIME[2];
wire [2:0]CH;
assign CH=3'b000;//
//***ADC CONTROLLER
ADC_CTRL	adc(	// for DE1-SOC , AD7928
					.iCLK(SYS_CLK),
					.iCREG ( {3'b100,CH[2:0],2'b11,2'b00,2'b01,4'b0000} ),//bit5=0, the analog input range extends from 0 V to 2* REFIN 
					                                                      //bit4=1, the output coding from the part is straight binary
					.oADC_D(ADC_D ),
					
					.oDIN (ADC_DIN),
					.oCS_n(ADC_CS_N),
					.oSCLK(ADC_SCLK),
					.iDOUT(ADC_DOUT)
				);

//***SHIFTER
wire [20:0] SH ;
assign  SH = 100 * ADC_D[10:1]   ; // full scale =7.5v 
assign LED = ADC_D[13:4] ;//V_D ;// ADC_D[10:1] ;
//***HEX TO BCD		
wire [7:0]    V_BCD ,V_D; 
assign V_D =  SH[17:10];

//***HEX TO BCD		
HEX2BCD (
	.iCLK_50(CLK_50),
	.iHEX   (V_D),
	.oBCD   (V_BCD),
	.oBCD_V ()
);

//***BCD OUT
SEG7_LUT_V	SE0(  .iDIG( V_BCD[3:0]), .oSEG(HEX0) );
SEG7_LUT_V	SE1(  .iDIG( V_BCD[7:4]), .oSEG(HEX1) );	

//***HEX TO LEVEL LED
LEVEL_MTER v1(
	.iVV   ( V_D),
	.oLEVEL( )//LED[6:0]) 
);

endmodule
