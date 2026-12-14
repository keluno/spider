module  LEVEL_MTER (
 input [7:0]iVV,
 output [6:0] oLEVEL 
);
parameter MAX   =73 ; 
parameter LEVEL =6 ; 

assign oLEVEL =(
(iVV > MAX*6/LEVEL  )?7'h7f :( 
(iVV > MAX*5/LEVEL  )?7'h7e :( 
(iVV > MAX*4/LEVEL  )?7'h7c :( 
(iVV > MAX*3/LEVEL  )?7'h78 :( 
(iVV > MAX*2/LEVEL  )?7'h70 :( 
(iVV > MAX*1/LEVEL  )?7'h60 :( 
(iVV > MAX*0/LEVEL  )?7'h40 : 0
)))))));
endmodule

  
