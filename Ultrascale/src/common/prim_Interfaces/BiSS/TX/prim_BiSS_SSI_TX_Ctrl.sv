`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company:
// Engineer:
//
// Create Date: 11/26/2026
// Design Name:
// Module Name: prim_BiSS_SSI_TX_Ctrl
// Project Name:
// Target Devices: GOWIN GW1N / GW2A (LUT4-based)
// Tool Versions:
// Description: Control & status block of the BiSS-C/SSI transmitter (slave).
//              Contains all housekeeping that is not frame-format related:
//              - One-shot bookkeeping (Start_i arms a single exchange, consumed
//                by a responded data frame - frames that belong to a running
//                control-communication transaction do not consume it).
//              - Sticky / passthrough error flags and frame / error counters
//                (generate structure mirrors prim_BiSS_SSI_RX).
//              The module intentionally holds no protocol knowledge beyond
//              this. The SET_* settings latching used to live here; it has
//              been moved into the modules that actually consume each
//              setting (MA monitor, serializer, control sequencer, and the
//              baud select at the tick generator in the top), so this block
//              no longer carries any settings infrastructure.
//
// Dependencies:
//
// Revision:
// Revision 0.02 - Settings snapshot registers removed (moved to the using
//                 modules); only one-shot bookkeeping and status remain.
// Revision 0.01 - File Created
// Additional Comments:
//
//////////////////////////////////////////////////////////////////////////////////

module prim_BiSS_SSI_TX_Ctrl
  #(
    parameter bit  EN_ERR_LAT      = 1'b1          , // Enable error latching (reset with "Clear_Status_i")
    parameter bit  EN_STS_CNT      = 1'b1          , // Enable frame and error counters
    parameter int  WIDTH_CNT_FR    = 4             , // Frame counter width [bits]
    parameter int  WIDTH_CNT_ER    = 4               // Error event counter width [bits]
  )
  (
    input  logic                      RST_i                , //
    input  logic                      CLK_i                , //
    input  logic                      Start_i              , // Initiate a single exchange
    // Events
    input  logic                      FR_Rsp_i             , // Pulse: a frame is being responded to
    input  logic                      CDM_Busy_i           , // Level: control-communication transaction active
    input  logic                      FR_End_i             , // Pulse: frame ended (completed or aborted)
    input  logic                      Err_WdExp_i          , // Pulse: MA stalled / frame incomplete at timeout
    input  logic                      Err_Overrun_i        , // Pulse: MA clocked beyond the frame limit
    input  logic                      Err_CDM_i            , // Pulse: control-communication error
    input  logic                      Clear_Status_i       , // Clears frame counter and error flags/counter
    // One-shot status
    output logic                      StartPending_o       , //
    // Status
    output logic [  WIDTH_CNT_FR-1:0] Count_Frame_o        , // Frame transmitted counter
    output logic [  WIDTH_CNT_ER-1:0] Count_Error_o        , // Error event counter
    output logic                      ERR_WdExp_o          , // Error: Frame watchdog (MA stalled mid-frame)
    output logic                      ERR_Overrun_o        , // Error: MA clocked beyond the frame limit
    output logic                      ERR_CDM_o              // Error: Control communication failed
  );

  //--------------------------------------------------------------------
  // One-shot bookkeeping (mirrors prim_BiSS_SSI_RX: a pending exchange is
  // consumed by a responded data frame; frames that carry control-
  // communication bits while a transaction is running do not consume it)
  //--------------------------------------------------------------------

  always_ff @(posedge CLK_i)
  begin
    if(RST_i || (FR_Rsp_i && !CDM_Busy_i))
      StartPending_o <= 1'b0;
    else if(Start_i)
      StartPending_o <= 1'b1;
  end

  //--------------------------------------------------------------------
  // Sticky status / counters
  //--------------------------------------------------------------------

  generate
    if(EN_ERR_LAT)
    begin // Sticky errors
      always_ff @(posedge CLK_i)
      begin
        if(RST_i || Clear_Status_i)
        begin
          ERR_WdExp_o   <= 1'b0;
          ERR_Overrun_o <= 1'b0;
          ERR_CDM_o     <= 1'b0;
        end
        else
        begin
          if(Err_WdExp_i  ) ERR_WdExp_o   <= 1'b1;
          if(Err_Overrun_i) ERR_Overrun_o <= 1'b1;
          if(Err_CDM_i    ) ERR_CDM_o     <= 1'b1;
        end
      end
    end // Pulse errors
    else
    begin
      always_comb
      begin
        ERR_WdExp_o   = Err_WdExp_i  ;
        ERR_Overrun_o = Err_Overrun_i;
        ERR_CDM_o     = Err_CDM_i    ;
      end
    end
  endgenerate

  generate
    if(EN_STS_CNT)
    begin // Counters enabled
      logic Err_AnyErr;
      assign Err_AnyErr = |{Err_WdExp_i, Err_Overrun_i, Err_CDM_i};

      always_ff @(posedge CLK_i)
      begin
        if(RST_i || Clear_Status_i)
        begin
          Count_Frame_o <=  'd0;
          Count_Error_o <=  'd0;
        end
        else
        begin
          if(FR_End_i  ) Count_Frame_o <= Count_Frame_o + 1'd1;
          if(Err_AnyErr) Count_Error_o <= Count_Error_o + 1'd1;
        end
      end
    end // Counters disabled
    else
    begin
      always_comb
      begin
        Count_Frame_o =  'd0;
        Count_Error_o =  'd0;
      end
    end
  endgenerate

endmodule
