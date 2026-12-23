`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 11/18/2026 08:28:26 PM
// Design Name: 
// Module Name: prim_BiSS_SSI_CDMCtrl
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

module prim_BiSS_SSI_RX_CDMCtrl
  #(
    parameter int MAX_CDSBIT   = 1   , // CDS field width [bits]; BiSS-C control channel: 1
    parameter int WIDTH_CDADDR = 7   , // register address width [bits]
    parameter int WIDTH_CDDATA = 8   , // register data payload bits
    parameter int SLAVE_ID     = 0   , // BiSS Slave ID addressed by register frames
    parameter int MAX_BUSY_CYC = 64    // start-bit repetition budget [frames]
  )
  (
    input  logic                    RST_i               , // synchronous active-high reset
    input  logic                    CLK_i               , // system clock
    input  logic                    SET_FSM_Enable_i    , // global enable
    // Register access / command request (pulse; sampled when idle)
    input  logic                    COMM_Request_i      , // pulse: start a control data frame (latched: a pulse during an active access or its '0'-run is executed when idle again)
    input  logic [             1:0] COMM_Type_i         , // 00 single-byte read, 01 single-byte write, 10 command, 11 broadcast command
    input  logic [WIDTH_CDADDR-1:0] COMM_Addr_i         , // register address (read/write frames)
    input  logic [WIDTH_CDDATA-1:0] COMM_Data_i         , // register write data (write frames)
    input  logic [             7:0] COMM_IDSel_i        , // command frame: linear-select slave-ID mask (bit 7 = IDS0, first on the wire)
    input  logic [             1:0] COMM_Cmd_i          , // command frame: command code (bit 1 = CMD1, first on the wire)
    // Frame events from the frame controller
    input  logic                    FR_Load_i           , // pulse: a frame was accepted
    input  logic                    FR_IsCDM_i          , // level: the accepted frame carries our CDM bit
    input  logic                    FR_Abort_i          , // pulse: frame aborted by the frame controller
    input  logic                    FR_End_i            , // pulse: frame finished (or aborted); the stream advances at FR_Load
    // RX result of the finished frame (latched by the RX before frame_end)
    input  logic [  MAX_CDSBIT-1:0] Recv_CDSBits_i      , // received CDS field of the previous frame
    // Towards the frame controller
    output logic                    REQ_CDM_o           , // level: request frames while an access is running
    output logic                    CDM_Bit_o           , // CDM bit encoded into the timeout slot of the next frame
    // Status
    output logic                    CDM_Busy_o          , // control access in progress
    output logic                    COMM_Reply_o        , // pulse: COMM_Data_o valid (read data / IDA mask)
    output logic [WIDTH_CDDATA-1:0] COMM_Data_o         , // read data byte or command IDA acknowledge mask
    output logic                    Err_CDM_o             // pulse: access rejected, timed out or aborted
  );

  initial
  begin
    if(MAX_CDSBIT != 1)
      $error("[prim_BiSS_SSI_CDMCtrl]: the BiSS-C control channel uses a 1-bit CDS field (MAX_CDSBIT must be 1)");
    if(WIDTH_CDADDR != 7)
      $error("[prim_BiSS_SSI_CDMCtrl]: the BiSS-C register frame addresses 7 register bits (WIDTH_CDADDR must be 7)");
    if(WIDTH_CDDATA != 8)
      $error("[prim_BiSS_SSI_CDMCtrl]: the BiSS-C control frame carries one data byte (WIDTH_CDDATA must be 8)");
    if(SLAVE_ID < 0 || SLAVE_ID > 7)
      $error("[prim_BiSS_SSI_CDMCtrl]: SLAVE_ID must address one of the eight BiSS Slave IDs");
    if(MAX_BUSY_CYC < 1)
      $error("[prim_BiSS_SSI_CDMCtrl]: MAX_BUSY_CYC must be >= 1");
  end

  //------------------------------------------------------------------------------------------
  // Types and locals
  //------------------------------------------------------------------------------------------

  // request types
  typedef enum logic [1:0]
  {
    CT_RD    = 2'd0, // single-byte register read frame
    CT_WR    = 2'd1, // single-byte register write frame
    CT_CMD   = 2'd2, // command frame addressed through the IDS mask
    CT_BCAST = 2'd3  // broadcast command frame (IDS forced to zero)
  } cc_type_e;

  // sequencer states
  typedef enum logic [3:0] 
  {
    CC_IDLE  = 4'd0, // wait for a request; track the CDM='0' idle run
    CC_PRE   = 4'd1, // transmit CDM='0' frames until the slave-reset run is complete
    CC_HEAD  = 4'd2, // frame header: S, CTS, addressing, inverted CRC-4 (16 bits)
    CC_RW    = 4'd3, // register frames: R and W bits
    CC_START = 4'd4, // start bit S, repeated while the slave reports busy
    CC_WDATA = 4'd5, // write: DATA7..0, inverted CRC-4, stop bit P
    CC_RDATA = 4'd6, // read: don't-care frames while DATA, CRC and P return
    CC_CWAIT = 4'd7, // command: S followed by 7 idle cycles (IDA0..7 return)
    CC_EXEC  = 4'd8, // command: execute bit EX
    CC_TAIL  = 4'd9, // write: one drain frame until the P echo is readable
    CC_ABRT  = 4'd10 // post-error CDM='0' run (>= RUN_REQ) before returning to idle
  } cc_state_e;

  localparam logic [3:0]       RUN_REQ    = 4'd14; // consecutive CDM='0' frames required by the slave reset
  localparam logic [3:0]       RUN_REQ_M1 = 4'd13; // RUN_REQ - 1: the run value that completes the reset run
  localparam int               BUS_W      = (MAX_BUSY_CYC > 1) ? $clog2(MAX_BUSY_CYC) : 1;
  localparam logic [BUS_W-1:0] BUSY_LIM   = BUS_W'(MAX_BUSY_CYC-1); // last unconfirmed-S count before the abort

  cc_type_e   Type    ; // latched request type
  cc_state_e  Main_SM ; // sequencer state
  logic [3:0] Idx     ; // stream position of the bit encoded into the next frame
  cc_state_e  ChkPhase; // phase of the bit whose CDS response is readable now
  logic [3:0] ChkIdx  ; // stream position of that bit

  logic [WIDTH_CDDATA-1:0] Data       ; // latched write data byte
  logic [            11:0] Hdr        ; // {S, CTS, addressing[9:0]} of the current frame header
  logic [            11:0] Echo       ; // write: echoes of DATA + CRC received so far
  logic [WIDTH_CDDATA-1:0] DataRX     ; // read: received data byte
  logic [             3:0] CRCSr      ; // read: received (inverted) CRC bits
  logic [             7:0] IDA        ; // command: received IDA acknowledge bits
  logic [       BUS_W-1:0] Busy       ; // unconfirmed start-bit responses
  logic [             3:0] ZeroRun    ; // consecutive CDM='0' frames (saturating)

  logic                    ReqPending ; // request pulse latched until idle
  logic [             1:0] ReqType    ; // request arguments, latched at the pulse
  logic [WIDTH_CDADDR-1:0] ReqAddr    ; // register address, latched at the pulse
  logic [WIDTH_CDDATA-1:0] ReqData    ; // register write data, latched at the pulse
  logic [             7:0] ReqIDSel   ; // command frame IDS mask, latched at the pulse
  logic [             1:0] ReqCmd     ; // command code, latched at the pulse

  logic                    CDM_Bit    ; // CDM bit for the next frame
  logic                    Req_Delay  ; // frame request, delayed until CDM_Bit is settled
  logic [             3:0] CRCTX      ; // transmit CRC-4 check value (header / write data)
  logic [             3:0] CRCRX      ; // receive CRC-4 check value (read data)

  //------------------------------------------------------------------------------------------
  // Combinational: request decoding and stream events
  //------------------------------------------------------------------------------------------

  logic FrmCmt    ; // this cycle commits one CDM bit into a frame
  logic ReqAccept ; // idle sequencer consumes a latched request
  logic Rbit      ; // R bit of the current register frame
  logic Wbit      ; // W bit of the current register frame
  logic S_Conf    ; // start-bit echo: the slave confirmed the start bit
  logic S_Busy    ; // start-bit echo: the slave asks for processing time
  logic BusyTO    ; // busy budget exhausted (too many unconfirmed start bits)
  logic RW_Err    ; // R/W echo mismatch (access rejected)
  logic W_Vfy     ; // write echo verification: the P echo is readable now
  logic W_Err     ; // write echo verification failed
  logic W_Done    ; // write echo verification passed
  logic R_Vfy     ; // read verification: the stop bit P is readable now
  logic R_Err     ; // read verification failed (CRC or stop bit)
  logic R_Done    ; // read verification passed
  logic X_Done    ; // command frame completed

  always_comb
  begin
    FrmCmt    = (FR_Load_i && FR_IsCDM_i);
    Rbit      = (Type == CT_RD);
    Wbit      = (Type == CT_WR);
    ReqAccept = ((Main_SM == CC_IDLE) && SET_FSM_Enable_i && ReqPending);
    
    // Start-bit handshake: the response to an S bit transmitted one frame earlier is
    // readable now; '1' confirms the slave, '0' asks for processing time.
    S_Conf    = (FrmCmt && (Main_SM == CC_START) && (ChkPhase == CC_START) &&  Recv_CDSBits_i[0]);
    S_Busy    = (FrmCmt && (Main_SM == CC_START) && (ChkPhase == CC_START) && ~Recv_CDSBits_i[0]);
    BusyTO    = (S_Busy && (Busy >= BUSY_LIM));
    
    // Register frame supervision: the slave must mirror R and W identically; an
    // inverted W bit signals an unavailable address or a denied operation.
    RW_Err    = (FrmCmt && (ChkPhase == CC_RW) &&
                 ((ChkIdx == 4'd0) ? (Recv_CDSBits_i[0] != Rbit) :
                                     (Recv_CDSBits_i[0] != Wbit)));
    
    // Write verification: the P echo becomes readable one frame after the stop bit.
    W_Vfy     = (FrmCmt && (Main_SM == CC_TAIL) && (ChkPhase == CC_WDATA) && (ChkIdx == 4'd12));
    W_Err     = (W_Vfy && ((Echo != {Data, ~CRCTX}) ||
                           (Recv_CDSBits_i[0] != 1'b0)));
    W_Done    = (W_Vfy && ~W_Err);
    
    // Read verification: the response readable together with the last don't-care
    // bit is the slave's stop bit P; the CRC check value has been collected before.
    R_Vfy     = (FrmCmt && (Main_SM == CC_RDATA) && (Idx == 4'd12));
    R_Err     = (R_Vfy && ((CRCSr != ~CRCRX) ||
                           (Recv_CDSBits_i[0] != 1'b0)));
    R_Done    = (R_Vfy && ~R_Err);
    
    // Command frame completed: the execute bit was committed (broadcast replies 0).
    X_Done    = (FrmCmt && (Main_SM == CC_EXEC) && (Idx == 4'd0));
  end

  //------------------------------------------------------------------------------------------
  // Combinational: next sequencer state / stream position
  //------------------------------------------------------------------------------------------
  
  cc_state_e  Main_SM_Next; // next sequencer state
  logic [3:0] Idx_Next    ; // next stream position
  
  always_comb
  begin
    Main_SM_Next = Main_SM;
    Idx_Next     = Idx;

    // request accept while idle: a control frame may start immediately if the
    // CDM='0' idle run is already long enough
    if(ReqAccept)
      Main_SM_Next = (ZeroRun >= RUN_REQ) ? CC_HEAD : CC_PRE;

    if(FrmCmt)
    begin
      if(RW_Err || W_Err || R_Err || BusyTO)
      begin
        // rejected / failed access: cancel through the CDM='0' reset run
        Main_SM_Next = CC_ABRT;
        Idx_Next     = 4'd0;
      end
      else
      begin
        case(Main_SM)
          CC_PRE, CC_ABRT :
          begin
            // the '0' run is complete when this commit reaches RUN_REQ frames.
            // CC_ABRT needs one extra frame: its first '0' cancels a slave
            // that is still inside a transaction (start-bit wait), and only
            // the following frames rebuild the slave's timeout run.
            if(Main_SM == CC_PRE)
            begin
              if(ZeroRun >= RUN_REQ_M1)
              begin
                Main_SM_Next = CC_HEAD;
                Idx_Next     = 4'd0;
              end
            end
            else
            begin
              if(ZeroRun >= RUN_REQ + 4'd1)
              begin
                Main_SM_Next = CC_IDLE;
                Idx_Next     = 4'd0;
              end
            end
          end

          CC_HEAD :
          begin
            if(Idx == 4'd15)
            begin
              Main_SM_Next = (Type[1]) ? CC_CWAIT : CC_RW;
              Idx_Next     = 4'd0;
            end
            else
              Idx_Next = Idx + 4'd1;
          end

          CC_RW :
          begin
            if(Idx == 4'd1)
            begin
              Main_SM_Next = CC_START;
              Idx_Next     = 4'd0;
            end
            else
              Idx_Next = Idx + 4'd1;
          end

          CC_START :
          begin
            // S is repeated (Idx saturates) until the slave confirms on CDS
            if(S_Conf)
            begin
              Main_SM_Next = (Type == CT_RD) ? CC_RDATA : CC_WDATA;
              Idx_Next     = 4'd0;
            end
            else if(Idx < 4'd15)
              Idx_Next = Idx + 4'd1;
          end

          CC_WDATA :
          begin
            if(Idx == 4'd12)
            begin
              Main_SM_Next = CC_TAIL;
              Idx_Next     = 4'd0;
            end
            else
              Idx_Next = Idx + 4'd1;
          end

          CC_RDATA :
          begin
            if(Idx == 4'd12)
            begin
              Main_SM_Next = CC_IDLE;
              Idx_Next     = 4'd0;
            end
            else
              Idx_Next = Idx + 4'd1;
          end

          CC_CWAIT :
          begin
            // broadcast: S is immediately followed by EX; addressed: S + 7 cycles
            if(Idx == ((Type == CT_BCAST) ? 4'd0 : 4'd7))
            begin
              Main_SM_Next = CC_EXEC;
              Idx_Next     = 4'd0;
            end
            else
              Idx_Next = Idx + 4'd1;
          end

          CC_EXEC :
          begin
            if(Idx == 4'd0)
            begin
              Main_SM_Next = CC_IDLE;
              Idx_Next     = 4'd0;
            end
          end

          CC_TAIL :
          begin
            if(Idx == 4'd0)
            begin
              Main_SM_Next = CC_IDLE;
              Idx_Next     = 4'd0;
            end
          end

          default: ;
        endcase
      end
    end
  end
  
  //------------------------------------------------------------------------------------------
  // Combinational: CDM bit encoded into the timeout slot of the next frame
  //------------------------------------------------------------------------------------------
  
  logic TXBit; // CDM bit encoded into the timeout slot of the next frame
  
  always_comb
  begin
    case(Main_SM)
      CC_HEAD  : TXBit = (Idx < 4'd12) ? Hdr[4'd11 - Idx] : ~CRCTX[4'd15 - Idx];
      CC_RW    : TXBit = (Idx == 4'd0) ? Rbit : Wbit;
      CC_START : TXBit = 1'b1;
      CC_WDATA : TXBit = (Idx < 4'd8) ? Data[4'd7 - Idx] :
                         (Idx < 4'd12) ? ~CRCTX[4'd11 - Idx] : 1'b0;
      CC_CWAIT : TXBit = (Idx == 4'd0) ? 1'b1 : 1'b0;
      CC_EXEC  : TXBit = 1'b1;
      default  : TXBit = 1'b0; // CC_IDLE, CC_PRE, CC_RDATA, CC_TAIL, CC_ABRT
    endcase
  end

  //------------------------------------------------------------------------------------------
  // CRC-4 (polynomial 0x13 = x^4+x+1) for the transmitted header / write data and
  // for the received read data. Both instances run serially: one bit is folded per
  // committed frame, CRC_o holds the running check value and the wire image of a
  // protected field is the inverted MSB-first CRC_o.
  //------------------------------------------------------------------------------------------
  
  logic TXC_Feed; // this cycle folds one bit into the transmit CRC
  logic TXC_Rst ; // this cycle re-seeds the transmit CRC
  logic RXC_Feed; // this cycle folds one bit into the receive CRC
  logic RXC_Rst ; // this cycle re-seeds the receive CRC
  
  always_comb
  begin
    TXC_Feed = (FrmCmt &&
                ( ((Main_SM == CC_HEAD)  && (Idx >= 4'd1) && (Idx <= 4'd11)) ||
                  ((Main_SM == CC_WDATA) && (Idx <= 4'd7)) ));
    
    // the transmit CRC is re-seeded when a header or the write payload starts
    TXC_Rst  = ( ((Main_SM == CC_IDLE) && ReqAccept && (ZeroRun >= RUN_REQ)) ||
                 ((Main_SM == CC_PRE)  && FrmCmt   && (ZeroRun >= RUN_REQ_M1)) ||
                 ( S_Conf && (Type == CT_WR)) );
    
    RXC_Feed = (FrmCmt && (Main_SM == CC_RDATA) && (Idx <= 4'd7));
    RXC_Rst  = (S_Conf && (Type == CT_RD));
  end
  
  prim_CRC_Calculator
  #(
    .CRC_WIDTH   (4      ),
    .DATA_WIDTH  (1      ),
    .CRC_POLY    (4'h03  ),                          // x^4 + x + 1 (0x13)
    .CRC_INIT    ('0     ),
    .CRC_XOR_OUT ('0     ),
    .REFIN       (1'b0   ),
    .REFOUT      (1'b0   ),
    .LSB_FIRST   (1'b0   )
  )
  TX_CRC_Calc
  (
    .CLK_i       (CLK_i           ),
    .RST_i       (RST_i | TXC_Rst ),
    .DataValid_i (TXC_Feed        ),
    .Data_i      (CDM_Bit         ),
    .CRC_o       (CRCTX           )
  );
  
  prim_CRC_Calculator
  #(
    .CRC_WIDTH   (4      ),
    .DATA_WIDTH  (1      ),
    .CRC_POLY    (4'h03  ),                          // x^4 + x + 1 (0x13)
    .CRC_INIT    ('0     ),
    .CRC_XOR_OUT ('0     ),
    .REFIN       (1'b0   ),
    .REFOUT      (1'b0   ),
    .LSB_FIRST   (1'b0   )
  )
  RX_CRC_Calc
  (
    .CLK_i       (CLK_i             ),
    .RST_i       (RST_i | RXC_Rst   ),
    .DataValid_i (RXC_Feed          ),
    .Data_i      (Recv_CDSBits_i[0] ),
    .CRC_o       (CRCRX             )
  );
  
  //------------------------------------------------------------------------------------------
  // Sequencer
  //------------------------------------------------------------------------------------------
  
  always_ff @(posedge CLK_i)
  begin
    if(RST_i)
    begin
      Main_SM      <= CC_IDLE;
      Type         <= CT_RD;
      Idx          <= 4'd0;
      ChkPhase     <= CC_IDLE;
      ChkIdx       <= 4'd0;
      Hdr          <= 12'h000;
      Data         <= 'd0;
      Echo         <= 12'h000;
      DataRX       <= 'd0;
      CRCSr        <= 4'h0;
      IDA          <= 8'h00;
      Busy         <= 'd0;
      ZeroRun      <= 4'd0;
      CDM_Bit      <= 1'b0;
      COMM_Reply_o <= 1'b0;
      COMM_Data_o  <= 'd0;
      Err_CDM_o    <= 1'b0;
      ReqPending   <= 1'b0;
      ReqType      <= 2'd0;
      ReqAddr      <= 'd0;
      ReqData      <= 'd0;
      ReqIDSel     <= 8'h00;
      ReqCmd       <= 2'd0;
    end
    else
    begin
      // one-cycle pulses
      COMM_Reply_o <= 1'b0;
      Err_CDM_o    <= 1'b0;
      
      if(FR_Abort_i && (Main_SM != CC_IDLE) && (Main_SM != CC_ABRT))
      begin
        // the frame controller gave up: cancel the control data frame
        Err_CDM_o <= 1'b1;
        Main_SM   <= CC_ABRT;
        Idx       <= 4'd0;
        Busy      <= 'd0;
        ZeroRun   <= 4'd0; // the slave restarts its timeout run after the cancel
      end
      else
      begin
        if(COMM_Request_i)
        begin
          ReqPending <= 1'b1;
          ReqType    <= COMM_Type_i;
          ReqAddr    <= COMM_Addr_i;
          ReqData    <= COMM_Data_i;
          ReqIDSel   <= COMM_IDSel_i;
          ReqCmd     <= COMM_Cmd_i;
        end
        
        case(Main_SM)
          CC_IDLE  :
          begin
            if(ReqAccept)
            begin
              if(!COMM_Request_i)
                ReqPending <= 1'b0; // a pulse in the accept cycle re-arms
              
              // sample the request and build the frame header:
              //   {S, CTS, addressing[9:0]}
              //   register frames : CTS=1, addressing = {slave ID, register address}
              //   command frames  : CTS=0, addressing = {IDS mask (broadcast: 0), command}
              Type <= cc_type_e'(ReqType);
              Data <= ReqData;
              Busy <= 'd0;
              Hdr  <= (ReqType[1]) ? {1'b1, 1'b0, ((ReqType == 2'd3) ? 8'h00 : ReqIDSel), ReqCmd}
                                   : {1'b1, 1'b1, 3'(SLAVE_ID), ReqAddr};
            end
          end
          
          CC_START :
          begin
            if(S_Busy)
              Busy <= Busy + 1'b1; // one more unconfirmed S echo
            if(S_Conf)
              Busy <= 'd0;         // slave ready: restart for the next access
          end
          
          default: ;
        endcase
        
        if(FrmCmt)
        begin
          // -------- response-side collection, keyed on the phase of the bit
          //          whose CDS response is readable in this cycle --------
          // write payload echo (DATA + CRC; the P echo is checked directly)
          if(ChkPhase == CC_WDATA)
            Echo <= {Echo[10:0], Recv_CDSBits_i[0]};

          // read data byte, inverted CRC bits
          if(Main_SM == CC_RDATA)
          begin
            if(Idx <= 4'd7)
              DataRX <= {DataRX[WIDTH_CDDATA-2:0], Recv_CDSBits_i[0]};
            else if(Idx <= 4'd11)
              CRCSr  <= {CRCSr[2:0], Recv_CDSBits_i[0]};
          end
          
          // command IDA acknowledge bits (addressed command frames only)
          if((Type == CT_CMD) &&
             ( ((Main_SM == CC_CWAIT) && (Idx >= 4'd1)) || (Main_SM == CC_EXEC) ))
            IDA <= {IDA[6:0], Recv_CDSBits_i[0]};
          
          // -------- completions --------
          if(R_Done)
          begin
            COMM_Reply_o <= 1'b1;
            COMM_Data_o  <= DataRX;
          end
          if(W_Done)
          begin
            COMM_Reply_o <= 1'b1;
            COMM_Data_o  <= 'd0;
          end
          if(X_Done)
          begin
            COMM_Reply_o <= 1'b1;
            COMM_Data_o  <= (Type == CT_CMD) ? {IDA[6:0], Recv_CDSBits_i[0]} : 'd0;
          end
          if(RW_Err || W_Err || R_Err || BusyTO)
            Err_CDM_o <= 1'b1;
          
          // -------- check-phase tracking: the bit committed in this cycle --------
          ChkPhase <= Main_SM;
          ChkIdx   <= Idx;
        end
        
        // -------- transmit-stream advance (frame commits and request accept) --------
        Main_SM <= Main_SM_Next;
        Idx     <= Idx_Next;
        
        // CDM='0' idle-run bookkeeping.  The slave restarts its own timeout
        // counter when a transaction completes or is cancelled, so the master
        // must mirror both restarts: after a completion/abort the next access
        // always needs a full RUN_REQ '0' run (CC_PRE) before its header.
        if(R_Done || W_Done || X_Done || RW_Err || W_Err || R_Err || BusyTO)
          ZeroRun <= 4'd0;
        else if(FR_Load_i)
        begin
          if(REQ_CDM_o && CDM_Bit)
            ZeroRun <= 4'd0;
          else if(ZeroRun != 4'd15)
            ZeroRun <= ZeroRun + 4'd1;
        end
      end
      
      // CDM bit for the timeout slot of the next accepted frame (registered
      // image of the current stream position; settles one clock after a commit)
      CDM_Bit <= TXBit;
    end
  end
  
  //------------------------------------------------------------------------------------------
  // Outputs
  //------------------------------------------------------------------------------------------
  
  always_ff @(posedge CLK_i)
  begin
    if(RST_i)
      Req_Delay <= 1'b0;
    else
      Req_Delay <= (Main_SM != CC_IDLE);
  end
  
  always_comb
  begin
    CDM_Busy_o = (Main_SM != CC_IDLE);
    REQ_CDM_o  = Req_Delay; // rises one clock after the accept, when CDM_Bit is valid
    CDM_Bit_o  = CDM_Bit;
  end
  
endmodule