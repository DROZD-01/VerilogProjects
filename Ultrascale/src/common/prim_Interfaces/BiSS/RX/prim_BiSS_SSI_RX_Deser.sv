`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 11/13/2026 08:28:26 PM
// Design Name: 
// Module Name: prim_BiSS_SSI_DeserRX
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


module prim_BiSS_SSI_RX_Deser
  #(
    parameter  int MAX_PDUBIT     = 32  , // Widest process-data payload [bits]
    parameter  int VAL_CRCBIT     = 6   , // BiSS-C CRC width [bits]
    
    localparam int MAX_FRAMEBIT   = 1 + 1 + MAX_PDUBIT + VAL_CRCBIT, // 
    localparam int WIDTH_PDUBIT   = $clog2(MAX_PDUBIT   + 1) , // 
    localparam int WIDTH_FRAMEBIT = $clog2(MAX_FRAMEBIT + 1)   // 
  )
  (
    input  logic                      RST_i               , // 
    input  logic                      CLK_i               , // 
    // Controls
    input  logic                      SET_InterfaceMode_i , // '1' - SSI, '0' - BiSS
    input  logic                      SET_EN_AutoLD_i     , // per-frame automatic line-delay tracking
    input  logic                      SET_EN_BiSS_CRC_i   , // 
    input  logic                      SET_CRC_InclCDS_i   , // 
    input  logic                      SET_SSI_LenMode_i   , // 
    input  logic [  WIDTH_PDUBIT-1:0] SET_PDUBits_i       , // 
    input  logic [WIDTH_FRAMEBIT-1:0] SET_FrameBits_i     , // 
    // Events
    input  logic                      FR_Launch_i         , // frame start pulse (tick-aligned)
    input  logic                      FR_Active_i         , // TX-side frame in progress
    input  logic                      Meas_Error_i        , // line-delay measurement finished
    input  logic                      Meas_Done_i         , // line-delay measurement failed
    // Input
    input  logic                      SL_Sample_i         , // one strobe per SL bit, at bit center
    input  logic                      SL_Synched_i        , // SL line value at the strobe
    // Output
    output logic                      RX_FrameDone_o      , // RX completed the frame
    output logic                      Recv_Valid_o        , // 
    output logic [    MAX_PDUBIT-1:0] Recv_PDUBits_o      , // process data (right-aligned)
    output logic [  WIDTH_PDUBIT-1:0] Recv_PDULength_o    , // effective PDU length
    output logic [  WIDTH_PDUBIT-1:0] Recv_SSIPadding_o   , // SSI-AUTO leading pad zeros
    output logic                      Recv_CDSBits_o      , // received CDS bits
    // Status
    output logic                      Err_NoStart_o       , // 
    output logic                      Err_NoMarker_o      , // 
    output logic                      Err_BadCRC_o          // 
  );
  
  
  typedef enum logic [2:0] 
  {
    RX_IDLE       = 3'd0,
    RX_WAIT_MEAS  = 3'd1,  // BiSS+auto: wait for the ACK-referenced measurement
    RX_SEARCH     = 3'd2,  // BiSS: hunt the START bit; SSI: first strobe = bit 0
    RX_RUN        = 3'd3,  // shift / count / CRC feed (+ SSI-AUTO marker logic)
    RX_M1         = 3'd4,  // SSI-PROG: expect the monoflop marker '1'
    RX_M2         = 3'd5,  // SSI-PROG: expect the line low again after the marker
    RX_DONE       = 3'd6   // results latched; wait for frame_active to drop
  } rx_state_e;
  
  (* syn_encoding = "onehot" *) rx_state_e Main_SM          ; // 
  logic [  MAX_FRAMEBIT-1:0] RX_ShiftReg      ; // left-shift receive barrel, MSB first
  logic [WIDTH_FRAMEBIT-1:0] RX_Bit_Count     ; // bits shifted so far this frame
  logic [  WIDTH_PDUBIT-1:0] RX_Padding_Count ; // SSI-AUTO leading zeros
  logic                      RX_MSB_Detected  ; // SSI-AUTO: data MSB seen
  logic                      RX_PrevBit       ; // SSI-AUTO: previous sampled bit
  logic                      RX_Done          ; // results latched for this frame
  logic [               1:0] RX_Skip_Count    ; // preamble bits to skip (BiSS manual)
  
  
  //--------------------------------------------------------------------
  // Optimization fixtures
  //--------------------------------------------------------------------
  
  logic [WIDTH_FRAMEBIT-1:0] SET_FrameBits_m1 ; // 
  logic [WIDTH_FRAMEBIT-1:0] RX_CRC_CntStart  ; // 
  logic [WIDTH_FRAMEBIT-1:0] RX_CRC_CntEnd    ; // 
  logic                      RX_CRC_Mode      ; // 
  logic [WIDTH_FRAMEBIT-1:0] RX_IndexCDS      ; // 
  logic [    MAX_PDUBIT-1:0] RX_PDU_Mask_c    ; // 
  logic [    MAX_PDUBIT-1:0] RX_PDU_Mask      ; // 
  
  // n-bit all-ones masks, n <= field width (n == width saturates)
  prim_BitMask_Conv
  #(
    .OUT_W (MAX_PDUBIT  ), // bitmask output width
    .BIN_W (WIDTH_PDUBIT)  // binary input width (derived, normally leave default)
  )
  PDU_Mask
  (
    .Binary_i  (SET_PDUBits_i), // normal (binary-encoded) input, valid range 0 .. OUT_W-1
    .BitMask_o (RX_PDU_Mask_c)  // bitmask output
  );
  
  always_ff @(posedge CLK_i) 
  begin
    if(RST_i)
    begin
      SET_FrameBits_m1 <=  'd0;
      RX_CRC_CntStart  <=  'd0;
      RX_CRC_CntEnd    <=  'd0;
      RX_CRC_Mode      <= 1'b0;
      RX_IndexCDS      <=  'd0;
      RX_PDU_Mask      <=  'd0;
    end
    else if((Main_SM == RX_IDLE) && FR_Launch_i) 
    begin
      SET_FrameBits_m1 <= SET_FrameBits_i - 1'd1;
      RX_CRC_CntStart  <= SET_PDUBits_i + 1'd1;
      RX_CRC_CntEnd    <= (SET_CRC_InclCDS_i)? 'd1 : 'd2;
      RX_CRC_Mode      <= ~SET_InterfaceMode_i && SET_EN_BiSS_CRC_i;
      RX_IndexCDS      <= WIDTH_FRAMEBIT'(((~SET_InterfaceMode_i && SET_EN_BiSS_CRC_i)? WIDTH_FRAMEBIT'(VAL_CRCBIT) : 'd0) + SET_PDUBits_i);
      RX_PDU_Mask      <= RX_PDU_Mask_c;
    end
  end
  
  logic [MAX_PDUBIT-1:0] Mux_CRC0;
  logic [MAX_PDUBIT-1:0] Mux_CRC6;
  
  always_comb
  begin
    Mux_CRC0 = RX_ShiftReg[           MAX_PDUBIT-1:0         ];
    Mux_CRC6 = RX_ShiftReg[MAX_PDUBIT+VAL_CRCBIT-1:VAL_CRCBIT];
  end
  
  
  //--------------------------------------------------------------------
  // CRC-6, fed with CDS?+PDU bits (START and the CRC field never fed).
  // One line bit per beat (DATA_WIDTH = 1). With CRC_INIT = 0, XOR_OUT = 0
  // and no reflection, CRC_o is the plain running register value.
  //--------------------------------------------------------------------
  logic                  CRC_Valid;
  logic [VAL_CRCBIT-1:0] CRC_Out  ;

  assign CRC_Valid  = (Main_SM == RX_RUN) && SL_Sample_i && RX_CRC_Mode && (RX_Bit_Count >= RX_CRC_CntEnd) && (RX_Bit_Count <= RX_CRC_CntStart);

  prim_CRC_Calculator 
  #(
    .CRC_WIDTH  (VAL_CRCBIT ), // 
    .DATA_WIDTH (1          ), // 
    .CRC_POLY   (6'h03      ), // 
    .CRC_INIT   ('0         ), // 
    .CRC_XOR_OUT('0         ), // 
    .REFIN      (1'b0       ), // 
    .REFOUT     (1'b0       ), // 
    .LSB_FIRST  (1'b0       )  // 
  ) 
  BiSS_CRC_Calc
  (
    .CLK_i       (CLK_i                 ),
    .RST_i       (RST_i | FR_Launch_i   ),
    .DataValid_i (CRC_Valid             ),
    .Data_i      (SL_Synched_i          ),
    .CRC_o       (CRC_Out               )
  );
  
  
  
  always_ff @(posedge CLK_i) 
  begin
    if(RST_i) 
    begin
      Main_SM           <= RX_IDLE;
      RX_Bit_Count      <=  'd0;
      RX_Padding_Count  <=  'd0;
      RX_MSB_Detected   <= 1'b0;
      RX_PrevBit        <= 1'b0;
      RX_Done           <= 1'b0;
      RX_Skip_Count     <=  'd0;
      RX_FrameDone_o    <= 1'b0;
      Recv_Valid_o      <= 1'b0;
      Recv_PDUBits_o    <=  'd0;
      Recv_PDULength_o  <=  'd0;
      Recv_SSIPadding_o <=  'd0;
      Recv_CDSBits_o    <=  'd0;
      Err_NoStart_o     <= 1'b0;
      Err_NoMarker_o    <= 1'b0;
      Err_BadCRC_o      <= 1'b0;
    end 
    else
    begin
      RX_FrameDone_o    <= 1'b0;
      Recv_Valid_o      <= 1'b0;
      Err_NoStart_o     <= 1'b0;
      Err_NoMarker_o    <= 1'b0;
      Err_BadCRC_o      <= 1'b0;
      
      case(Main_SM)
        RX_IDLE       :
        begin
          if(FR_Launch_i)
          begin
            RX_Bit_Count      <=  'd0;
            RX_Padding_Count  <=  'd0;
            RX_MSB_Detected   <= 1'b0;
            RX_PrevBit        <= 1'b0;
            RX_Done           <= 1'b0;
            
            // Manual BiSS mode has no ACK anchoring: skip the fixed
            // frame-sync preamble (activation bit + ACK) before the START
            // search, so the deserializer cannot mis-lock on it. Auto mode
            // skips it implicitly: RX_WAIT_MEAS ends at the ACK, after the
            // preamble bit has passed.
            case({SET_InterfaceMode_i, SET_EN_AutoLD_i})
              2'b00: // BiSS-C, manual line delay
              begin
                RX_Skip_Count <= 2'd2;
                Main_SM       <= RX_SEARCH;
              end
              2'b01: // BiSS-C, automatic line delay
              begin
                RX_Skip_Count <= 2'd0;
                Main_SM       <= RX_WAIT_MEAS;
              end
              2'b10: // SSI, manual line delay
              begin
                RX_Skip_Count <= 2'd0;
                Main_SM       <= RX_SEARCH;
              end
              2'b11: // SSI, automatic line delay
              begin
                RX_Skip_Count <= 2'd0;
                Main_SM       <= RX_SEARCH;
              end
            endcase
          end
        end
        
        RX_WAIT_MEAS  :
        begin
          if(~FR_Active_i)
          begin
            Err_NoStart_o     <= 1'b1; // TX gave up before the ACK
            Main_SM           <= RX_IDLE;
          end
          else if(Meas_Done_i || Meas_Error_i)
          begin
            Main_SM    <= RX_SEARCH   ; // old tap kept on meas_err
            RX_PrevBit <= Meas_Error_i; // 
          end
        end
        
        RX_SEARCH     :
        begin
          if(~FR_Active_i)
          begin
            // no START bit within TX margin
            Err_NoStart_o     <= 1'b1;
            Main_SM           <= RX_IDLE;
          end
          else if(SL_Sample_i)
          begin
            if(RX_Skip_Count != 'd0)
            begin
              RX_Skip_Count <= RX_Skip_Count - 1'd1; // BiSS manual: skip preamble+ACK
              RX_PrevBit    <= SL_Synched_i        ; // ...but the ACK gate must see them
            end
            else if(~SET_InterfaceMode_i)
            begin
              if(SL_Synched_i && ~RX_PrevBit) // START ('1') locked after the ACK ('0')
              begin
                Main_SM           <= RX_RUN;
                RX_Bit_Count      <=  'd1;
              end
              else
                RX_PrevBit        <= SL_Synched_i; // ACK low phase / keep hunting
            end
            else
            begin
              // SSI: no START bit, the first sampled bit is bit 0
              RX_Bit_Count      <=  'd1;
              RX_PrevBit        <= SL_Synched_i;
              if(SET_SSI_LenMode_i)
              begin
                if(SL_Synched_i)
                  RX_MSB_Detected   <= 1'b1;
                else
                  RX_Padding_Count  <=  'd1;
              end
              
              // single-bit frames jump directly to the marker check
              Main_SM <= (SET_FrameBits_i == 'd1)? RX_DONE : RX_RUN;
            end
          end
        end
        
        RX_RUN        :
        begin
          if(~FR_Active_i)
          begin
            // frame truncated after lock
            Err_NoMarker_o    <= 1'b1;
            Main_SM           <= RX_IDLE;
          end
          else if(SL_Sample_i)
          begin
            if(~SET_InterfaceMode_i)
            begin
              RX_Bit_Count      <= RX_Bit_Count + 1'd1;
              if(RX_Bit_Count == SET_FrameBits_m1) Main_SM <= RX_DONE;
            end
            else if(~SET_SSI_LenMode_i)
            begin
              RX_Bit_Count      <= RX_Bit_Count + 1'd1;
              RX_PrevBit        <= SL_Synched_i;
              if(RX_Bit_Count == SET_FrameBits_m1) Main_SM <= RX_DONE;
            end
            else
            begin
              // ---- SSI AUTO: monoflop marker = '1' followed by '0' ----
              if(RX_Bit_Count >= WIDTH_FRAMEBIT'(MAX_FRAMEBIT))
              begin
                Err_NoMarker_o    <= 1'b1; // barrel full, no marker found
                Main_SM           <= RX_DONE;
              end
              else
              begin // SSI AUTO
                RX_Bit_Count      <= RX_Bit_Count + 1'd1;
                RX_PrevBit        <= SL_Synched_i;
                
                if(RX_Bit_Count == SET_FrameBits_m1) 
                begin
                  Main_SM <= RX_DONE;
                end
                else if(~RX_MSB_Detected)
                begin
                  if(SL_Synched_i)
                    RX_MSB_Detected   <= 1'b1;
                  else
                    RX_Padding_Count  <= RX_Padding_Count + 1'd1;
                end
              end
            end
          end
        end
        
        RX_M1         : // SSI-PROG: expect the monoflop end-of-data marker '1'
        begin
          if(~FR_Active_i)
          begin
            Err_NoMarker_o    <= 1'b1;
            Main_SM           <= RX_IDLE;
          end
          else if(SL_Sample_i)
          begin
            if(SL_Synched_i)
              Main_SM         <= RX_M2;
            else
            begin
              Err_NoMarker_o  <= 1'b1; // marker missing
              Main_SM         <= RX_DONE; // still complete: TX may stop
            end
          end
        end
        
        RX_M2         : // SSI-PROG: expect the line back at '0' after the marker
        begin
          if(~FR_Active_i)
          begin
            Err_NoMarker_o    <= 1'b1;
            Main_SM           <= RX_IDLE;
          end
          else if(SL_Sample_i)
          begin
            if(SL_Synched_i)
              Err_NoMarker_o  <= 1'b1; // stuck high: not a monoflop
            
            Main_SM           <= RX_DONE;
          end
        end
        
        RX_DONE       :
        begin
          if(!RX_Done)
          begin
            // 'rx_sr' settled in the previous cycle -> latch results now
            RX_Done           <= 1'b1;
            RX_FrameDone_o    <= 1'b1;
            Recv_Valid_o      <= 1'b1;
            
            if(~SET_InterfaceMode_i)
            begin // BiSS
              Recv_PDUBits_o    <= ((RX_CRC_Mode)? Mux_CRC6 : Mux_CRC0) & RX_PDU_Mask;
              Recv_PDULength_o  <= SET_PDUBits_i;
              Recv_SSIPadding_o <= 'd0;
              Recv_CDSBits_o    <= RX_ShiftReg[RX_IndexCDS];
              
              if(SET_EN_BiSS_CRC_i && (~RX_ShiftReg[VAL_CRCBIT-1:0] != CRC_Out))
                Err_BadCRC_o <= 1'b1;
            end
            else if(~SET_SSI_LenMode_i)
            begin
              Recv_PDUBits_o    <= RX_ShiftReg[MAX_PDUBIT-1:0] & RX_PDU_Mask;
              Recv_PDULength_o  <= SET_PDUBits_i;
              Recv_SSIPadding_o <= 'd0;
              Recv_CDSBits_o    <= 'd0;
            end
            else
            begin
              // SSI AUTO: drop the marker bit (last shifted '1'), strip the
              // leading pad zeros; everything in between is the payload.
              Recv_PDUBits_o    <= RX_ShiftReg[MAX_PDUBIT-1:0] & RX_PDU_Mask;
              Recv_PDULength_o  <= SET_PDUBits_i - RX_Padding_Count;
              Recv_SSIPadding_o <= RX_Padding_Count;
              Recv_CDSBits_o    <= 'd0;
            end
          end
          else if (~FR_Active_i)
            Main_SM <= RX_IDLE;
        end
        
        default       : Main_SM <= RX_IDLE;
      endcase
    end
  end
  
  typedef struct
  {
    logic                    R     ;
    logic                    CE    ;
    logic                    L     ;
    logic                    SLI   ;
    logic                    SRI   ;
    logic                    LEFT  ;
    logic [MAX_FRAMEBIT-1:0] D     ;
    logic [MAX_FRAMEBIT-1:0] Q     ;
  } sregi_t;
  sregi_t RX_SR;
  
  always_comb
  begin
    case(Main_SM)
      RX_SEARCH : 
      begin
        casex({FR_Active_i, SL_Sample_i, (RX_Skip_Count == 'd0), SET_InterfaceMode_i, SL_Synched_i})
          5'b11101: RX_SR.CE = 1'b1;
          5'b1111X: RX_SR.CE = 1'b1;
          default : RX_SR.CE = 1'b0;
        endcase
      end
      
      RX_RUN:
      begin
        casex({FR_Active_i, SL_Sample_i, SET_InterfaceMode_i})
          3'b110  : RX_SR.CE = 1'b1;
          3'b111  : RX_SR.CE = 1'b1;
          default : RX_SR.CE = 1'b0;
        endcase
      end
      default   : RX_SR.CE = 1'b0;
    endcase
    
    RX_SR.R     = RST_i;
    RX_SR.L     = FR_Launch_i && (Main_SM == RX_IDLE);
    RX_SR.SLI   = SL_Synched_i;
    RX_SR.SRI   = 1'b0;
    RX_SR.LEFT  = 1'b1;
    RX_SR.D     = '{default:0};
    RX_ShiftReg = RX_SR.Q;
  end
  
  prim_SRxRLED
  #(
    .DATA_W  (MAX_FRAMEBIT), // Shift register length
    .RST_POL (1'b0        ), // Default value of shift register
    .CLK_POL (1'b0        )  // '0' - posedge, '1' - negedge
  )
  RX_SReg
  (
    .C    (CLK_i            ), // Clock
    .R    (RX_SR.R          ), // Reset
    .CE   (RX_SR.CE         ), // Clock Enable
    .L    (RX_SR.L          ), // Load Enable
    .SLI  (RX_SR.SLI        ), // Shift-left  IN
    .SRI  (RX_SR.SRI        ), // Shift-right IN
    .LEFT (RX_SR.LEFT       ), // Left('1', Qx <- Q0) / Right('0', Qx -> Q0)
    .D    (RX_SR.D          ), // Parallel Input
    .Q    (RX_SR.Q          ), // Parallel Output
    .SLO  (                 ), // Shift-left  OUT
    .SRO  (                 )  // Shift-right OUT
  );
  
endmodule
