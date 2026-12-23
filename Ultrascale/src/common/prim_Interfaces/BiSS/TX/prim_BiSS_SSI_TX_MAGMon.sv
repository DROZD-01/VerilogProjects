`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company:
// Engineer:
//
// Create Date: 11/26/2026
// Design Name:
// Module Name: prim_BiSS_SSI_TX_MAGMon
// Project Name:
// Target Devices: GOWIN GW1N / GW2A (LUT4-based)
// Tool Versions:
// Description: MA physical-layer monitor of the BiSS-C/SSI transmitter (slave).
//              Implements everything the "BiSS C Protocol Description" demands
//              from a slave with respect to the clock input MAI:
//              - Synchronization and edge strobes; the SL launch edge is the MA
//                edge after which MA assumes the "launch" level ('1' = rising
//                edge per protocol, configurable for SSI where data is launched
//                on falling edges).
//              - Frame start recognition: the first launch edge after the slave
//                has re-armed (timeout expiry or reset) is LAT. This covers both
//                the normal "falling edge followed by rising edge" start and the
//                Hold-CDM case where MA is still low when the slave re-arms.
//              - Adaptive timeout measurement: the MA period is measured in
//                oversampling ticks between the first two launch edges of every
//                frame ("measured during the Header phase"); the adaptive
//                timeout is 1.5 x TMA plus a 3-tick sampling margin.
//              - Slave timeout: fires once, TO ticks after the last MA edge. At
//                expiry the CDM bit is sampled (CDM = inverted MA level, per
//                protocol the master holds MA low through the timeout to send
//                CDM='1'). The timeout doubles as the frame watchdog: firing
//                while the serializer is still mid-frame aborts that frame.
//
//              FMAX architecture (optimized for short LUT4 cascades):
//              - The adaptive timeout limit (1.5 x TMA + margin) is computed on
//                a register-to-register path (TO_Limit_q); the previous design
//                cascaded two adders, a decrement and a 16-bit magnitude
//                comparator inside the per-tick decision.
//              - The timeout counter counts DOWN from TO_Limit_q, so the fire
//                condition is an equality-to-constant (1-LUT deep) instead of a
//                variable-operand >= comparison. MA edges reload the counter
//                directly from the TO_Limit_q register (FF-to-FF).
//              - StartArmed_o is a pre-registered "next launch edge starts a
//                frame" flag (Armed AND NOT CDM-release-pending), so the frame
//                serializer's start path does not have to re-AND those terms.
//              - Settings (SET_*) are latched locally at the frame boundary
//                (slave timeout expiry or Start_i).
//
// Dependencies: prim_SyncEdge, prim_FractionalTickGen (tick source, in top)
//
// Revision:
// Revision 0.02 - GOWIN FMAX refactor: registered timeout limit, down-counter
//                 timeout, registered StartArmed export, settings latching
//                 moved into this module.
// Revision 0.01 - File Created
// Additional Comments:
//
//////////////////////////////////////////////////////////////////////////////////

module prim_BiSS_SSI_TX_MAGMon
  #(
    parameter int  OVERSAMPLE     = 32    , // Oversampling ticks per MA period
    parameter int  WIDTH_LIMTTIMO = 16      // Static timeout width [ovs ticks]
  )
  (
    input  logic                      RST_i               , //
    input  logic                      CLK_i               , //
    input  logic                      SS_MA               , // Master -> Slave clock line
    // Tick source
    input  logic                      TickPulse_i         , // Oversampling tick strobe
    // Live settings (latched internally at the frame boundary)
    input  logic                      Start_i             , // Snapshot strobe (single-exchange arm)
    input  logic                      SET_Lvl_LaunchSL_i  , // MA level AFTER the edge the TX launches on
    input  logic                      SET_InterfaceMode_i , // '1' - SSI, '0' - BiSS
    input  logic                      SET_EN_AdaptTO_i    , // '1' - adaptive timeout (1.5 x TMA), '0' - static
    input  logic                      SET_EN_HoldCDM_i    , // '1' - master holds MA low through the timeout until the next frame (Hold-CDM)
    input  logic [WIDTH_LIMTTIMO-1:0] SET_Limit_TickTO_i  , // Static timeout [ovs ticks], 0 = infinite (debug)
    // Events
    output logic                      TO_Expire_o         , // Pulse: slave timeout expired
    output logic                      CDM_Bit_o           , // CDM bit sampled at timeout expiry
    output logic                      MA_LaunchEdge_o     , // Comb strobe: MA edge the TX launches on
    output logic                      MA_OtherEdge_o      , // 
    output logic                      StartArmed_o          // Reg: the next launch edge starts a frame
  );

  // MA period counter: nominal one period = OVERSAMPLE ticks, give room for
  // master/tick-rate mismatch; the adaptive timeout adds 50% plus margin.
  localparam int TMAW   = $clog2(OVERSAMPLE) + 3;
  localparam int TOCNTW = (WIDTH_LIMTTIMO > TMAW+1)? WIDTH_LIMTTIMO : TMAW+1;

  //--------------------------------------------------------------------
  // Settings snapshot (frame boundary)
  //--------------------------------------------------------------------

  logic                      SetR_Lvl_LaunchSL  ; //
  logic                      SetR_InterfaceMode ; // 
  logic                      SetR_EN_AdaptTO    ; //
  logic                      SetR_EN_HoldCDM    ; //
  logic [WIDTH_LIMTTIMO-1:0] SetR_Limit_TickTO  ; //

  always_ff @(posedge CLK_i)
  begin
    if(RST_i)
    begin
      SetR_Lvl_LaunchSL   <= 1'b1;
      SetR_InterfaceMode  <= 1'b0;
      SetR_EN_AdaptTO     <= 1'b1; // Protocol default: every slave supports it
      SetR_EN_HoldCDM     <= 1'b0;
      SetR_Limit_TickTO   <=  'd0;
    end
    else if(TO_Expire_o || Start_i)
    begin
      SetR_Lvl_LaunchSL   <= SET_Lvl_LaunchSL_i ;
      SetR_InterfaceMode  <= SET_InterfaceMode_i;
      SetR_EN_AdaptTO     <= SET_EN_AdaptTO_i   ;
      SetR_EN_HoldCDM     <= SET_EN_HoldCDM_i   ;
      SetR_Limit_TickTO   <= SET_Limit_TickTO_i ;
    end
  end

  //--------------------------------------------------------------------
  // MA synchronization and edge strobes
  //--------------------------------------------------------------------

  logic MA_Sync     ; //
  logic MA_Rise     ; //
  logic MA_Fall     ; //
  logic MA_AnyEdge  ; //

  prim_SyncEdge
  #(
    .RESET_VAL (1'b1)   // MA idles high in BiSS-C and classic SSI
  )
  MA_Synchronizer
  (
    .RST_i  (RST_i    ), //
    .CLK_i  (CLK_i    ), //
    .SIG_i  (SS_MA    ), //
    .SIG_o  (MA_Sync  ), //
    .Rise_o (MA_Rise  ), //
    .Fall_o (MA_Fall  ), //
    .Any_o  (MA_AnyEdge)  //
  );

  // Launch edge: the MA edge after which MA assumes the launch level
  // ('1' = rising edge, the BiSS-C protocol default; '0' = falling edge,
  // classic SSI). Selected directly from the edge strobes so the decision
  // uses the post-edge level, not the delayed synchronized level.
  
  logic [1:0] PosEdge_Count; // rising MA edges seen this frame
  assign MA_LaunchEdge_o = SetR_Lvl_LaunchSL ? MA_Rise : MA_Fall;
  assign MA_OtherEdge_o  = SetR_Lvl_LaunchSL ? MA_Fall : MA_Rise;
  
  always_ff @(posedge CLK_i)
  begin
    if(RST_i || TO_Expire_o)
      PosEdge_Count <= 'h0;
    else if(MA_LaunchEdge_o && Armed)
      PosEdge_Count <= PosEdge_Count + 1'b1;
  end
  
  //--------------------------------------------------------------------
  // CDM-release swallowing: when a master sends CDM='1' it holds MA low
  // through the slave timeout. A Hold-CDM master then keeps MA low until
  // the next frame, so the next rising edge IS that frame's LAT. A master
  // that releases MA to idle instead produces one rising edge (the idle
  // entry) that must not start a frame and must not restart the timeout
  // (its CDM bit was already sampled at the expiry). With
  // SET_EN_HoldCDM_i='0' that edge is swallowed; with '1' it is treated as
  // the next frame's LAT.
  //--------------------------------------------------------------------

  logic SwallowRise ; // Swallow the next rising edge (CDM release to idle)
  logic SwallowedRise; // This cycle's rising edge is being swallowed
  logic Armed       ; // Re-armed: the next launch edge starts a frame
  logic StartGate   ; 
  logic FR_Start    ; // Comb strobe: first launch edge after re-arm (LAT)

  assign SwallowedRise = MA_Rise && SwallowRise;
  assign StartGate     = (SetR_InterfaceMode)? 1'b1 : (PosEdge_Count == 2'd1);
  assign FR_Start      = MA_LaunchEdge_o && Armed && !SwallowRise && StartGate;

  // Pre-registered start gate for the serializer (cuts one AND level off
  // its frame-start path); trails Armed/SwallowRise by one CLK, which is
  // irrelevant because a frame always follows the re-arming timeout by at
  // least one MA period.
  always_ff @(posedge CLK_i)
  begin
    if(RST_i)
      StartArmed_o <= 1'b1;
    else
      StartArmed_o <= Armed && !SwallowRise && StartGate;
  end

  always_ff @(posedge CLK_i)
  begin
    if(RST_i)
    begin
      Armed       <= 1'b1;
      SwallowRise <= 1'b0;
    end
    else
    begin
      if(TO_Expire_o)
      begin
        Armed       <= 1'b1;
        SwallowRise <= (!SetR_EN_HoldCDM) && !MA_Sync; // MA still low: expect the release
      end
      else if(FR_Start)
        Armed <= 1'b0;

      if(SwallowedRise)
        SwallowRise <= 1'b0;
    end
  end

  //--------------------------------------------------------------------
  // Adaptive timeout: measure one MA period in oversampling ticks between
  // the first two launch edges of every frame ("during the Header phase").
  //--------------------------------------------------------------------

  logic [TMAW-1:0] TMA_Cnt  ; // Tick counter since the frame start edge
  logic [TMAW-1:0] TMA_Ticks; // Measured MA period [ovs ticks]
  logic            MeasBusy ; // Measurement running

  always_ff @(posedge CLK_i)
  begin
    if(RST_i)
    begin
      TMA_Cnt   <= TMAW'(OVERSAMPLE); // Nominal period as power-on default
      TMA_Ticks <= TMAW'(OVERSAMPLE);
      MeasBusy  <= 1'b0;
    end
    else
    begin
      if(FR_Start)
      begin
        TMA_Cnt  <= 'd0;
        MeasBusy <= 1'b1;
      end
      else if(MA_LaunchEdge_o && MeasBusy)
      begin
        TMA_Ticks <= TMA_Cnt; // Distance between two launch edges = 1 period
        MeasBusy  <= 1'b0;
      end
      else if(TickPulse_i && MeasBusy && !(&TMA_Cnt))
        TMA_Cnt <= TMA_Cnt + 1'd1;
    end
  end

  //--------------------------------------------------------------------
  // Slave timeout, FMAX form: the effective limit is computed into the
  // TO_Limit_q register (the 1.5 x TMA + margin sum never touches the
  // per-tick path), the counter runs DOWN from that register and the fire
  // condition is a 1-constant compare. Fires once, TO ticks after the
  // last MA edge, then waits for the next edge. At expiry the CDM bit is
  // sampled (CDM = inverted MA level on the wire).
  //--------------------------------------------------------------------

  logic [TOCNTW-1:0] TO_Limit_q ; // Effective timeout [ovs ticks]
  logic              TO_Enable_q; // Timeout armed (static '0' means infinite)
  logic [TOCNTW-1:0] TO_Remain_q; // Ticks remaining until the timeout fires
  logic              TO_Fired   ; // One-shot latch, cleared by the next MA edge

  localparam logic [TOCNTW-1:0] TO_DEFAULT = TOCNTW'(OVERSAMPLE)
                                            + (TOCNTW'(OVERSAMPLE) >> 1)
                                            + TOCNTW'(3);

  always_ff @(posedge CLK_i)
  begin
    if(RST_i)
    begin
      TO_Limit_q  <= TO_DEFAULT;
      TO_Enable_q <= 1'b1;
    end
    else
    begin
      TO_Limit_q  <= SetR_EN_AdaptTO?
                     TOCNTW'(TMA_Ticks) + (TOCNTW'(TMA_Ticks) >> 1) + TOCNTW'(3)
                     : TOCNTW'(SetR_Limit_TickTO);
      TO_Enable_q <= SetR_EN_AdaptTO || (SetR_Limit_TickTO != 'd0);
    end
  end

  always_ff @(posedge CLK_i)
  begin
    if(RST_i)
    begin
      TO_Remain_q <= TO_DEFAULT;
      TO_Fired    <= 1'b0;
      TO_Expire_o <= 1'b0;
      CDM_Bit_o   <= 1'b0;
    end
    else
    begin
      TO_Expire_o <= 1'b0;

      if(MA_AnyEdge && !SwallowedRise)
      begin
        TO_Remain_q <= TO_Limit_q;
        TO_Fired    <= 1'b0;
      end
      else if(TickPulse_i && TO_Enable_q && !TO_Fired)
      begin
        if(TO_Remain_q == TOCNTW'(1))
        begin
          TO_Expire_o <= 1'b1;
          TO_Fired    <= 1'b1;
          CDM_Bit_o   <= ~MA_Sync; // CDM is the inverted MA level
        end
        else
          TO_Remain_q <= TO_Remain_q - 1'd1;
      end
    end
  end

endmodule
