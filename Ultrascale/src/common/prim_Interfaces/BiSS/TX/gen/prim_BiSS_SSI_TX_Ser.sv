`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company:
// Engineer:
//
// Create Date: 11/26/2026
// Design Name:
// Module Name: prim_BiSS_SSI_TX_Ser
// Project Name:
// Target Devices: GOWIN GW1N / GW2A (LUT4-based)
// Tool Versions:
// Description: SL frame engine of the BiSS-C/SSI transmitter (slave).
//              Generates the sensor data frame (SCD frame) of the "BiSS C
//              Protocol Description" on SLO, launched at every MA edge of the
//              configured launch polarity:
//                BiSS: LAT -> ACK='0' -> STR='1' -> CDS -> PDU[MSB..LSB] ->
//                      CRC[MSB..LSB] (inverted) -> STOP='0' at STP -> fill '0'
//                SSI : PDU[MSB..LSB] -> fill '0'   (no header, no CRC)
//
//              FMAX architecture (optimized for short LUT4 cascades):
//              - The SL launch path contains no arithmetic and no wide
//                comparators at all. SS_SL is loaded from a 4:1 mux whose
//                inputs are registers only:
//                  DATA phase -> FrameSR MSB   (direct flip-flop)
//                  HDR  phase -> HdrSR[1]      (direct flip-flop)
//                  IDLE       -> IdleOut_q     (pre-decided idle/first bit)
//                  STOP/FILL  -> constant '0'
//                The only logic on the path is the launch-edge strobe itself
//                (sync FFs -> 1 LUT) driving the clock enable.
//              - No bit-index comparisons anywhere: the frame position is
//                tracked by one-hot phase registers plus down-counters
//                (HdrRemain, DataLeft, PduRemain, OvrRemain) whose terminal
//                conditions are equality-to-constant (1-LUT deep), not
//                variable-operand comparators. Frame geometry (PduTotalLen_q,
//                CrcActive_q) is precomputed in registers off the launch path.
//              - Per-edge strobes are pre-decoded one edge ahead into
//                registers (LatchDue, RspGo_q, IdleOut_q), so the edge cycle
//                only ANDs registered flags with the launch strobe.
//              - The frame word is pre-assembled in the wide FrameSR: the PDU
//                is captured at the CDS launch edge (= LAT + 2T, matching the
//                protocol minimum processing time), the CRC engines run one
//                beat in the background and patch the CRC field into the tail
//                of FrameSR two CLK later, so the CRC math never sits in the
//                launch path.
//              - Settings (SET_*) are latched locally at the frame boundary
//                (slave timeout expiry or Start_i), the same snapshot event
//                the companion master prim_BiSS_SSI_RX uses.
//              Over-clocking beyond STP is answered with '0' (timeout bits)
//              and optionally flagged after "SET_Limit_HalfMA_i" extra clocked
//              bit slots. A timeout while the frame is still incomplete
//              aborts it and raises the frame watchdog error; a frame that
//              never saw a second launch edge (phantom start after a CDM
//              release) is discarded silently, mirroring the reference.
//
// Dependencies: prim_CRC_Calculator
//
// Revision:
// Revision 0.02 - GOWIN FMAX refactor: phase/shift-register launch path,
//                 down-counter bookkeeping, pre-decoded per-edge strobes,
//                 settings latching moved into this module.
// Revision 0.01 - File Created
// Additional Comments:
//
//////////////////////////////////////////////////////////////////////////////////

module prim_BiSS_SSI_TX_Ser
  #(
    parameter int                   MAX_PDUBIT     = 32           , // Widest process-data payload [bits]
    parameter int                   VAL_CRCBIT     = 6            , // BiSS-C CRC width [bits]
    parameter logic [VAL_CRCBIT-1:0] CRC_POLY      = 'h2F         , // Polynome, excluding the x^CRC_WIDTH term
    parameter logic [VAL_CRCBIT-1:0] CRC_INIT      = 'h2A         , // Register seed
    parameter logic [VAL_CRCBIT-1:0] CRC_XOR_OUT   = 'h15         , // Final XOR
    parameter bit                   CRC_TX_INVERT  = 1'b1         , // Official protocol: CRC is inverted before transmission
    parameter int                   WIDTH_PDUBIT   = $clog2(32+1) , // PDU width field width [bits]
    parameter int                   WIDTH_LIMHALFM = 16             // Over-clock tolerance width [h[launch edges]
  )
  (
    input  logic                  RST_i                , //
    input  logic                  CLK_i                , //
    // Live settings (latched internally at the frame boundary)
    input  logic                  Start_i              , // Snapshot strobe (single-exchange arm)
    input  logic                  SET_InterfaceMode_i  , // '1' - SSI, '0' - BiSS
    input  logic                  SET_EN_BiSS_CRC_i    , // BiSS: append CRC
    input  logic                  SET_CRC_InclCDS_i    , // 1: CRC covers CDS bit as well as PDU
    input  logic                  SET_Lvl_SL_Idle_i    , // SL level while idle
    input  logic [WIDTH_PDUBIT-1:0] SET_PDUBits_i      , // PDU width [bits]
    input  logic [WIDTH_LIMHALFM-1:0] SET_Limit_HalfMA_i, // Over-clock tolerance [h[launch edges], 0 = infinite
    input  logic                  SET_FSM_Enable_i     , // Global enable
    input  logic                  SET_FSM_Continuous_i , // Answer every MA burst forever
    input  logic                  StartPending_i       , // One-shot exchange armed
    input  logic                  CDM_Busy_i           , // Control-communication transaction active
    input  logic                  EN_PDUCH_i           , // Process-data channels active (short frame if '0')
    // Process data in
    input  logic [MAX_PDUBIT-1:0] Send_PDUBits_i       , // MSB-justified PDU (first bit on the wire is bit MAX_PDUBIT-1)
    output logic                  Send_Latched_o       , // Pulse: PDU sampled for the running frame
    // Control communication
    input  logic                  CDS_Bit_i            , // CDS bit of this frame (stable from frame start)
    // MA monitor events
    input  logic                  MA_LaunchEdge_i      , // Comb strobe: MA edge the TX launches on
    input  logic                  StartArmed_i         , // Reg: the next launch edge starts a frame (re-armed)
    input  logic                  TO_Expire_i          , // Pulse: slave timeout expired
    // Outputs
    output logic                  FR_Rsp_o             , // Pulse: this frame is being responded to
    output logic                  FR_End_o             , // Pulse: frame ended (completed or aborted)
    output logic                  Err_WdExp_o          , // Pulse: frame incomplete at timeout expiry
    output logic                  Err_Overrun_o        , // Pulse: MA clocked beyond the frame limit
    output logic                  SS_SL                  // Master <- Slave data line
  );

  localparam int SR_W          = MAX_PDUBIT + VAL_CRCBIT;     // Frame shift register width
  localparam int WIDTH_DATALEN = $clog2(SR_W + 1)           ; // Data-phase length counter width

  // One-hot frame phase encoding: direct register bits in all launch-edge
  // strobes (no decoder in the enable paths)
  localparam logic [4:0] PH_IDLE = 5'b00001;
  localparam logic [4:0] PH_HDR  = 5'b00010;
  localparam logic [4:0] PH_DATA = 5'b00100;
  localparam logic [4:0] PH_STOP = 5'b01000;
  localparam logic [4:0] PH_FILL = 5'b10000;
  localparam int PH_IX_IDLE = 0;
  localparam int PH_IX_HDR  = 1;
  localparam int PH_IX_DATA = 2;
  localparam int PH_IX_STOP = 3;
  localparam int PH_IX_FILL = 4;

  //--------------------------------------------------------------------
  // Settings snapshot (frame boundary). Reset defaults follow the
  // official "BiSS C Protocol Description": SL idles at '1'.
  //--------------------------------------------------------------------

  logic                      SetR_SsiMode   ; //
  logic                      SetR_CrcEn     ; //
  logic                      SetR_CrcInclCds; //
  logic                      SetR_IdleLvl   ; //
  logic [WIDTH_PDUBIT-1:0]   SetR_PduLen    ; //
  logic [WIDTH_LIMHALFM-1:0] SetR_OvrLimit  ; //
  logic                      SetR_En        ; //
  logic                      SetR_Continuous; //

  always_ff @(posedge CLK_i)
  begin
    if(RST_i)
    begin
      SetR_SsiMode    <= 1'b0;
      SetR_CrcEn      <= 1'b0;
      SetR_CrcInclCds <= 1'b0;
      SetR_IdleLvl    <= 1'b1;
      SetR_PduLen     <=  'd0;
      SetR_OvrLimit   <=  'd0;
      SetR_En         <= 1'b0;
      SetR_Continuous <= 1'b0;
    end
    else if(TO_Expire_i || Start_i)
    begin
      SetR_SsiMode    <= SET_InterfaceMode_i ;
      SetR_CrcEn      <= SET_EN_BiSS_CRC_i   ;
      SetR_CrcInclCds <= SET_CRC_InclCDS_i   ;
      SetR_IdleLvl    <= SET_Lvl_SL_Idle_i   ;
      SetR_PduLen     <= (SET_PDUBits_i > WIDTH_PDUBIT'(MAX_PDUBIT))?
                         WIDTH_PDUBIT'(MAX_PDUBIT) : SET_PDUBits_i; // clamped
      SetR_OvrLimit   <= SET_Limit_HalfMA_i  ;
      SetR_En         <= SET_FSM_Enable_i    ;
      SetR_Continuous <= SET_FSM_Continuous_i;
    end
  end

  //--------------------------------------------------------------------
  // Precomputed frame geometry and response gate. Free-running registers:
  // every input is a register (or a quasi-static pin), so these paths are
  // shallow and the results settle a full MA period before any launch
  // edge consumes them.
  //--------------------------------------------------------------------

  logic [WIDTH_DATALEN-1:0] PduTotalLen_q; // PDU(+CRC) bits launched from FrameSR in this frame
  logic                     CrcActive_q  ; // CRC appended in this frame
  logic                     RspGo_q      ; // This exchange gets an answer
  logic                     IdleOut_q    ; // SL value for the next launch edge while idle

  always_ff @(posedge CLK_i)
  begin
    if(RST_i)
    begin
      PduTotalLen_q <= 'd0;
      CrcActive_q   <= 1'b0;
      RspGo_q       <= 1'b0;
      IdleOut_q     <= 1'b1;
    end
    else
    begin
      RspGo_q       <= SetR_En && (SetR_Continuous || StartPending_i || CDM_Busy_i);
      IdleOut_q     <= (StartArmed_i && RspGo_q)?
                       (SetR_SsiMode? Send_PDUBits_i[MAX_PDUBIT-1] : 1'b0) : SetR_IdleLvl;
      CrcActive_q   <= !SetR_SsiMode && EN_PDUCH_i && SetR_CrcEn && (SetR_PduLen != 'd0);
      PduTotalLen_q <= SetR_SsiMode? WIDTH_DATALEN'(SetR_PduLen)
                       : (EN_PDUCH_i? WIDTH_DATALEN'(SetR_PduLen)
                                    + WIDTH_DATALEN'(CrcActive_q? VAL_CRCBIT : 0) : 'd0);
    end
  end

  //--------------------------------------------------------------------
  // Frame sequencing state
  //--------------------------------------------------------------------

  logic [4:0]                Phase_q   ; // One-hot frame phase
  logic [1:0]                HdrSR     ; // Header bits, [1] = current edge's bit (STR, then CDS)
  logic [1:0]                HdrRemain ; // Header edges remaining incl. the current one
  logic [SR_W-1:0]           FrameSR   ; // Remaining PDU+CRC bits, MSB = next bit on the wire
  logic [WIDTH_DATALEN-1:0]  DataLeft  ; // FrameSR bits remaining incl. the current edge
  logic [WIDTH_DATALEN-1:0]  PduRemain ; // PDU bits remaining (CRC beat window / patch trigger)
  logic [WIDTH_LIMHALFM-1:0] OvrRemain ; // Extra clocked bit slots before the over-clock error
  logic                      OvrLimOn_q; // Over-clock watchdog armed (limit != 0)
  logic                      OvrErrDone; // Over-clock error already raised in this frame
  logic                      Edge2     ; // >= 2 launch edges consumed in this frame
  logic                      LatchDue  ; // Next launch edge is the BiSS PDU sample edge (CDS edge)
  logic                      PatchPend ; // CRC ready, patch the frame tail on the next CLK

  //--------------------------------------------------------------------
  // Launch-edge strobes: single AND of the (1-LUT) edge strobe with
  // pre-decoded register flags. No arithmetic, no wide compares.
  //--------------------------------------------------------------------

  logic StartEdge  ; // This launch edge starts a frame
  logic LatchStrobe; // This launch edge captures the PDU
  logic ShiftEn    ; // This launch edge shifts FrameSR
  logic PatchSet   ; // This launch edge launched the last PDU beat
  logic CrcPduBeat ; // Serial CRC beat with the PDU bit being launched
  logic CrcCdsBeat ; // Serial CRC beat with the CDS bit (CDS+PDU engine only)
  logic SL_Next    ; // Bit to launch at this edge

  assign StartEdge   = MA_LaunchEdge_i && StartArmed_i && RspGo_q;
  // BiSS: the latch edge is pre-decoded one edge ahead (LatchDue, set at the
  // STR edge). SSI: the latch edge IS the frame start edge, decided from
  // registered terms only (works even when the mode was latched by Start_i
  // after the last timeout, with no intervening timeout to pre-arm a flag).
  assign LatchStrobe = MA_LaunchEdge_i
                       && ((LatchDue && Phase_q[PH_IX_HDR])
                           || (StartArmed_i && RspGo_q && SetR_SsiMode));
  assign ShiftEn     = MA_LaunchEdge_i && Phase_q[PH_IX_DATA] && (DataLeft != 'd0);
  assign PatchSet    = MA_LaunchEdge_i && Phase_q[PH_IX_DATA]
                       && (PduRemain == 'd1) && CrcActive_q;
  assign CrcPduBeat  = ShiftEn && (PduRemain != 'd0) && CrcActive_q;
  assign CrcCdsBeat  = LatchStrobe && CrcActive_q;

  // SL output mux: registers and constants only (SSI live MSB enters through
  // the registered IdleOut_q pre-decode)
  always_comb
  begin
    if(Phase_q[PH_IX_DATA] && (DataLeft != 'd0))
      SL_Next = FrameSR[SR_W-1];   // PDU + CRC bit stream
    else if(Phase_q[PH_IX_HDR])
      SL_Next = HdrSR[1];          // STR / CDS
    else if(Phase_q[PH_IX_IDLE])
      SL_Next = IdleOut_q;         // Idle level, or ACK / live PDU MSB at LAT
    else
      SL_Next = 1'b0;              // STOP at STP and timeout fill
  end

  //--------------------------------------------------------------------
  // CRC engines (serial 1-bit beats, MSB first)
  //--------------------------------------------------------------------

  logic [VAL_CRCBIT-1:0] CRC_PDU    ; // CRC over PDU only
  logic [VAL_CRCBIT-1:0] CRC_CDS    ; // CRC over CDS + PDU
  logic [VAL_CRCBIT-1:0] CRC_Sel    ; // Selected raw CRC
  logic [VAL_CRCBIT-1:0] CRC_Wire   ; // CRC as transmitted on the wire
  logic                  CRC_Clear  ; // Per-frame reseed of the engines

  assign CRC_Sel   = SetR_CrcInclCds? CRC_CDS : CRC_PDU;
  assign CRC_Wire  = (CRC_TX_INVERT)? ~CRC_Sel : CRC_Sel;
  // Reseed at every frame start so that an aborted frame (timeout mid-
  // frame) can never leave a partial fold in the engines
  assign CRC_Clear = RST_i || PatchPend || FR_Rsp_o;

  prim_CRC_Calculator
  #(
    .CRC_WIDTH   (VAL_CRCBIT       ), // CRC Width
    .DATA_WIDTH  (1                ), // One bit per beat (follows the shift register)
    .CRC_POLY    (CRC_POLY         ), // Polynome, excluding the x^CRC_WIDTH term
    .CRC_INIT    (CRC_INIT         ), // Register seed
    .CRC_XOR_OUT (CRC_XOR_OUT      )  // Final XOR
  )
  CRC_Engine_PDU
  (
    .CLK_i      (CLK_i            ), // System clock
    .RST_i      (CRC_Clear        ), // Synchronous active-high reset
    .DataValid_i(CrcPduBeat       ), // Data beat valid
    .Data_i     (FrameSR[SR_W-1]  ), // Data beat: the PDU bit being launched
    .CRC_o      (CRC_PDU          )  // Running/Final CRC
  );

  prim_CRC_Calculator
  #(
    .CRC_WIDTH   (VAL_CRCBIT       ), // CRC Width
    .DATA_WIDTH  (1                ), // One bit per beat
    .CRC_POLY    (CRC_POLY         ), // Polynome, excluding the x^CRC_WIDTH term
    .CRC_INIT    (CRC_INIT         ), // Register seed
    .CRC_XOR_OUT (CRC_XOR_OUT      )  // Final XOR
  )
  CRC_Engine_CDS
  (
    .CLK_i      (CLK_i                     ), // System clock
    .RST_i      (CRC_Clear                 ), // Synchronous active-high reset
    .DataValid_i(CrcPduBeat || CrcCdsBeat  ), // Data beat valid
    .Data_i     (CrcCdsBeat? CDS_Bit_i : FrameSR[SR_W-1]), // CDS bit, then the PDU bits
    .CRC_o      (CRC_CDS                   )  // Running/Final CRC
  );

  //--------------------------------------------------------------------
  // SL output register and frame FSM
  //--------------------------------------------------------------------

  always_ff @(posedge CLK_i)
  begin
    if(RST_i)
    begin
      Phase_q    <= PH_IDLE;
      HdrSR      <= 2'd0;
      HdrRemain  <= 2'd0;
      DataLeft   <= 'd0;
      PduRemain  <= 'd0;
      OvrRemain  <= 'd0;
      OvrLimOn_q <= 1'b0;
      OvrErrDone <= 1'b0;
      Edge2      <= 1'b0;
      LatchDue   <= 1'b0;
      SS_SL      <= 1'b1; // Protocol idle level
      FR_Rsp_o   <= 1'b0;
      FR_End_o   <= 1'b0;
      Send_Latched_o <= 1'b0;
      Err_WdExp_o  <= 1'b0;
      Err_Overrun_o <= 1'b0;
    end
    else
    begin
      FR_Rsp_o      <= 1'b0;
      FR_End_o      <= 1'b0;
      Send_Latched_o <= 1'b0;
      Err_WdExp_o   <= 1'b0;
      Err_Overrun_o <= 1'b0;

      // PDU sample pulse (frame word load happens in the datapath block)
      if(LatchStrobe)
        Send_Latched_o <= 1'b1;

      // Over-clock watchdog limit flag (limit registered at the snapshot)
      OvrLimOn_q <= (SetR_OvrLimit != 'd0);

      //--------------------------------------------------------------
      // Slave timeout: frame boundary. SL returns to the idle level
      // (rising edge indicates the expired timeout to the master).
      // A frame that is still incomplete means MA stalled -> frame
      // watchdog error. Exception: a "frame" that never saw a second
      // launch edge is the phantom start a master creates when it
      // releases MA to idle right after a CDM='1' timeout instead of
      // holding it until the next frame (see "BiSS C Protocol
      // Description", Hold-CDM); it is discarded silently.
      //--------------------------------------------------------------
      if(TO_Expire_i)
      begin
        SS_SL    <= SetR_IdleLvl;
        Phase_q  <= PH_IDLE;
        LatchDue <= 1'b0;

        if(!Phase_q[PH_IX_IDLE] && !Phase_q[PH_IX_FILL] && Edge2)
        begin
          FR_End_o   <= 1'b1;
          Err_WdExp_o <= 1'b1;
        end
      end
      //--------------------------------------------------------------
      // Launch-edge sequencing
      //--------------------------------------------------------------
      else if(MA_LaunchEdge_i)
      begin
        // SL output: shallow mux of registered bit sources only
        SS_SL <= SL_Next;

        // Pre-decode the PDU sample edge for the NEXT launch edge
        LatchDue <= Phase_q[PH_IX_HDR] && (HdrRemain == 2'd2);

        if(StartEdge && Phase_q[PH_IX_IDLE])
        begin
          // LAT: first launch edge of a frame
          Edge2      <= 1'b0;
          OvrErrDone <= 1'b0;
          OvrRemain  <= SetR_OvrLimit;
          FR_Rsp_o   <= 1'b1;
          if(SetR_SsiMode)
          begin
            // SSI: this edge launches the live MSB (through IdleOut_q),
            // the remaining bits follow from FrameSR
            Phase_q   <= PH_DATA;
            DataLeft  <= (PduTotalLen_q > 1'd1)? (PduTotalLen_q - 1'd1) : 'd0;
            PduRemain <= SetR_PduLen;
          end
          else
          begin
            // BiSS: ACK ('0') now, STR and CDS from the header shift
            // register at the next two launch edges
            Phase_q   <= PH_HDR;
            HdrSR     <= {1'b1, CDS_Bit_i};
            HdrRemain <= 2'd2;
          end
        end
        else
        begin
          if(Phase_q[PH_IX_HDR])
          begin
            // STR edge, then CDS edge
            HdrSR <= {HdrSR[0], 1'b0};
            if(HdrRemain != 2'd0)
              HdrRemain <= HdrRemain - 2'd1;
            if(HdrRemain == 2'd1)
            begin
              // CDS edge: data phase begins (STOP directly on a short frame)
              Phase_q   <= (PduTotalLen_q != 'd0)? PH_DATA : PH_STOP;
              DataLeft  <= PduTotalLen_q;
              PduRemain <= SetR_PduLen;
            end
          end
          else if(Phase_q[PH_IX_DATA])
          begin
            if(DataLeft != 'd0)
            begin
              DataLeft <= DataLeft - 1'd1;
              if(PduRemain != 'd0)
                PduRemain <= PduRemain - 1'd1;
              if(DataLeft == 1'd1)
              begin
                // Last FrameSR bit launched at this edge
                if(SetR_SsiMode)
                begin
                  Phase_q  <= PH_FILL; // SSI: no stop bit
                  FR_End_o <= 1'b1;
                end
                else
                  Phase_q  <= PH_STOP; // BiSS: STOP at STP comes next
              end
            end
            // DataLeft == 0 (degenerate 0/1-bit SSI frame): stay in DATA,
            // answer '0'; the watchdog closes the frame like the reference
          end
          else if(Phase_q[PH_IX_STOP])
          begin
            // STOP bit launched at STP
            Phase_q  <= PH_FILL;
            FR_End_o <= 1'b1;
          end
          else if(Phase_q[PH_IX_FILL])
          begin
            // Over-clock watchdog: one down-counter, terminal detect only
            if(!OvrErrDone)
            begin
              if(OvrRemain != 'd0)
                OvrRemain <= OvrRemain - 1'd1;
              else if(OvrLimOn_q)
              begin
                Err_Overrun_o <= 1'b1;
                OvrErrDone    <= 1'b1;
              end
            end
          end

          // Second launch edge of the frame seen (phantom-start filter)
          if(!Phase_q[PH_IX_IDLE])
            Edge2 <= 1'b1;
        end
      end
    end
  end

  //--------------------------------------------------------------------
  // Frame shift register: loaded at the PDU sample edge (fixed shift, PDU
  // MSB lands on the register MSB; SSI pre-shifts by one because the
  // sample edge IS the first data edge). The CRC patch replaces the tail
  // one CLK after the last PDU beat, still a full MA period before those
  // bits reach the launch edge.
  //--------------------------------------------------------------------

  always_ff @(posedge CLK_i)
  begin
    if(RST_i)
    begin
      FrameSR   <= 'd0;
      PatchPend <= 1'b0;
    end
    else
    begin
      if(LatchStrobe)
        FrameSR <= {Send_PDUBits_i, {VAL_CRCBIT{1'b0}}}
                   << ((SetR_SsiMode)? 1'd1 : 1'd0);
      else if(PatchPend)
      begin
        FrameSR[SR_W-1 -: VAL_CRCBIT] <= CRC_Wire;
        PatchPend <= 1'b0;
      end
      else if(ShiftEn)
        FrameSR <= FrameSR << 1;

      if(PatchSet)
        PatchPend <= 1'b1;
    end
  end

endmodule
