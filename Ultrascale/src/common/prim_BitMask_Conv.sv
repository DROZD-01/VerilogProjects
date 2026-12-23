`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 21.12.2026 15:27:43
// Design Name: 
// Module Name: prim_BitMask_Conv
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////


module prim_BitMask_Conv
  #(
    parameter int unsigned OUT_W = 32               , // bitmask output width
    parameter int unsigned BIN_W = $clog2(OUT_W + 1)  // binary input width (derived, normally leave default)
  )
  (
    input  logic [BIN_W-1:0] Binary_i , // normal (binary-encoded) input, valid range 0 .. OUT_W-1
    output logic [OUT_W-1:0] BitMask_o  // bitmask output
  );
  
  always_comb 
  begin
    BitMask_o = '0;                       // default: no bit hot -> covers out-of-range bin_in
    for(int i = 0; i < OUT_W; i++) 
    begin  // synthesizes to a plain AND-based decoder
      BitMask_o[i] = (i < Binary_i);
    end
  end
  
endmodule
