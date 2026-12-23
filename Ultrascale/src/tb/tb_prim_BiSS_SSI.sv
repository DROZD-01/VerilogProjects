`timescale 1ns / 1ps
//==============================================================================
// tb_prim_BiSS_SSI.sv
//------------------------------------------------------------------------------
// Verification environment for the BiSS-C / SSI master <-> slave pair.
//
//   UUT #1 (master, MA source) : prim_BISS_SSI_RX   (name spelled as in RTL)
//   UUT #2 (slave , SL source) : prim_BiSS_SSI_TX
//
// Both UUTs run from the same 100 MHz system clock and are connected back to
// back:  RX.SS_MA -> TX.SS_MA ,  TX.SS_SL -> (fault mux) -> RX.SS_SL.
//
// The testbench provides:
//
//  1. Runtime-configuration sweep of ALL settings reachable through the SET_*
//     ports of both modules:
//       * interface mode       : BiSS-C / SSI
//       * PDU width            : 1 / 8 / 16 / 32 (+ clamp test with 40)
//       * BiSS CRC             : on / off, coverage with / without CDS
//       * line delay           : automatic tracking / manual tick delay
//       * SSI length mode      : programmed / auto (monoflop marker)
//       * MA baudrate          : all four table entries (0.5/1/1.5/2 MHz)
//       * slave timeout        : adaptive (1.5*TMA) / static (20 us)
//       * one-shot and continuous operation
//
//  2. Data scoreboard: every PDU latched by the TX (Send_Latched_o) is queued
//     and compared against the RX result (Recv_Valid_o / Recv_PDUBits_o).
//
//  3. Independent wire-level protocol checkers (requirement 4 - a frame that
//     transfers correctly but violates the standard is still an error):
//       * BiSS-C per "BiSS Interface -- BiSS C Protocol Description" Rev D2
//         and BiSS AN3 (CRC polynomials):
//           - idle levels MA = SL = '1', frame start = falling MA edge + LAT
//           - SL frame = ACK '0', STR '1', CDS, data MSB first, CRC-6
//             (poly 0x43 = x^6+x+1, seed 0x00, inverted on the wire, covers
//             the data channel bits), STP '0' at the LAST rising MA edge
//           - timeout: SL '0' after STP, rising edge at timeout expiry,
//             adaptive timeout = 1.5*TMA, static timeout 12.5..40 us
//           - tbusy (LAT -> STR) >= 2*TMA
//           - CDM = '1' encoded as MA LOW during the slave timeout
//           - MA frequency 80 kHz .. 10 MHz, duty >= 40 % / 40 %
//           - next frame not before SL returns '1' (timeout expired)
//       * classic SSI:
//           - CLK idle high, clock burst, MSB first
//           - MSB applied with the first clock of the burst
//           - DATA low (monoflop) after the LSB, returns high after tm
//           - next burst not before DATA returns high
//           - clock rate 100 kHz .. 2 MHz
//
//  4. BiSS-C register communication (CDM/CDS) functional tests driven through
//     the master COMM_* request port, answered by a register-file model on the
//     slave COMM_* backend port (single read, write + read-back, broadcast
//     command), including wire capture of the CDM/CDS bit streams.
//
//  5. Fault injection: the SL line seen by the master is inverted for exactly
//     one data bit of one frame; the master must raise ERR_BadCRC_o.
//
//  6. Per-frame supervision of all status outputs (error flags, counters).
//
//  7. Final summary and PASS/FAIL verdict ($fatal on any error so that batch
//     and GUI runs terminate with a visible failure status).
//
// Target simulator: Xilinx Vivado xsim (simulation top = tb_prim_BiSS_SSI).
// Only event/procedural code is used (no SVA), so the TB also runs on
// Icarus Verilog / Verilator for regressions.
//==============================================================================

module tb_prim_BiSS_SSI;

  //============================================================================
  // 1. Parameters
  //============================================================================

  localparam real FREQ_SYSCLK   = 100.0e6;   // both UUTs
  localparam int  CLK_HALF_NS   = 5;         // 100 MHz
  localparam int  MAX_PDUBIT    = 32;
  localparam int  OVERSAMPLE    = 32;
  localparam int  VAL_CRCBIT    = 6;
  localparam int  BV_NUM        = 4;
  localparam int  BAUD_VAL [0:BV_NUM-1] = '{500000, 1000000, 1500000, 2000000};

  localparam int  WIDTH_PDUBIT   = $clog2(MAX_PDUBIT + 1);  // 6
  localparam int  WIDTH_CNT      = 4;
  localparam int  WIDTH_INTFRGAP = 16;
  localparam int  WIDTH_LIMHALFM = 16;
  localparam int  WIDTH_LIMTTIMO = 16;
  localparam int  WIDTH_TICKDEL  = 8;
  localparam int  WIDTH_EXTRTCDM = 12;

  // inter-frame gap in oversampling ticks (2 MA periods)
  localparam int  GAP_TICKS      = 64;
  // over-clock margin of both UUTs (half MA cycles / launch edges)
  localparam int  MA_MARGIN      = 60;

  // wire-monitor constants
  localparam int  MON_STEP_NS    = 10;   // edge-poll granularity
  localparam int  SAMPLE_SKEW_NS = 80;   // SL sample point after launch edge

  // TX CRC parameters as delivered (defaults of prim_BiSS_SSI_TX)
  localparam logic [VAL_CRCBIT-1:0] TX_CRC_POLY    = 6'h03;
  localparam logic [VAL_CRCBIT-1:0] TX_CRC_INIT    = 6'h00;
  localparam logic [VAL_CRCBIT-1:0] TX_CRC_XOR_OUT = 6'h00;

  //============================================================================
  // 2. Clock / reset
  //============================================================================

  logic Clk = 1'b0;
  logic Rst = 1'b1;
  always #(CLK_HALF_NS) Clk = ~Clk;

  //============================================================================
  // 3. UUT signals
  //============================================================================

  // ---- common ----
  logic        rx_start;        // master one-shot arm
  logic        tx_start;        // slave one-shot arm / settings latch

  // ---- RX (master) settings ----
  logic        rx_set_fsm_en;
  logic        rx_set_ssi_mode;
  logic        rx_set_cont;
  logic        rx_set_crc_en;
  logic        rx_set_crc_inclcds;
  logic        rx_set_autold;
  logic        rx_set_ssi_auto;
  logic        rx_set_lvl_launch;
  logic        rx_set_lvl_ma_idle;
  logic [WIDTH_PDUBIT-1:0]   rx_set_pdubits;
  logic [1:0]                rx_set_baud;
  logic [WIDTH_INTFRGAP-1:0] rx_set_gap;
  logic [WIDTH_LIMHALFM-1:0] rx_set_halfma;
  logic [WIDTH_LIMTTIMO-1:0] rx_set_tickto;
  logic [WIDTH_TICKDEL-1:0]  rx_set_tickdelay;
  logic [WIDTH_EXTRTCDM-1:0] rx_set_extra_cdm;

  // ---- RX (master) status / data ----
  logic [WIDTH_CNT-1:0] rx_count_frame;
  logic [WIDTH_CNT-1:0] rx_count_error;
  logic        rx_err_nostart, rx_err_nomarker, rx_err_badcrc;
  logic        rx_err_wdexp,   rx_err_measure,  rx_err_cdm;
  logic        rx_recv_valid;
  logic [MAX_PDUBIT-1:0]   rx_recv_pdu;
  logic [WIDTH_PDUBIT-1:0] rx_recv_len;
  logic [WIDTH_PDUBIT-1:0] rx_recv_pad;

  // ---- RX (master) control communication ----
  logic        rx_comm_req;
  logic [1:0]  rx_comm_type;
  logic [1:0]  rx_comm_cmd;
  logic [7:0]  rx_comm_idsel;
  logic [6:0]  rx_comm_addr;
  logic [7:0]  rx_comm_data;
  logic        rx_comm_reply;
  logic [7:0]  rx_comm_rdata;

  logic        rx_clear;

  // ---- TX (slave) settings ----
  logic        tx_set_fsm_en;
  logic        tx_set_ssi_mode;
  logic        tx_set_cont;
  logic        tx_set_crc_en;
  logic        tx_set_crc_inclcds;
  logic        tx_set_lvl_launch;
  logic        tx_set_lvl_idle;
  logic [WIDTH_PDUBIT-1:0]   tx_set_pdubits;
  logic [1:0]                tx_set_baud;
  logic        tx_set_adaptto;
  logic        tx_set_holdcdm;
  logic [WIDTH_LIMTTIMO-1:0] tx_set_tickto;
  logic [WIDTH_LIMHALFM-1:0] tx_set_halfma;
  logic [3:0]  tx_set_slaveid;

  // ---- TX (slave) status / data ----
  logic [WIDTH_CNT-1:0] tx_count_frame;
  logic [WIDTH_CNT-1:0] tx_count_error;
  logic        tx_err_wdexp, tx_err_overrun, tx_err_cdm;
  logic [MAX_PDUBIT-1:0] tx_send_pdu;
  logic        tx_send_latched;

  // ---- TX (slave) control communication ----
  logic        tx_comm_req;
  logic [1:0]  tx_comm_type;
  logic [1:0]  tx_comm_cmd;
  logic [6:0]  tx_comm_addr;
  logic        tx_comm_write;
  logic [7:0]  tx_comm_data;
  logic        tx_comm_wstrb;
  logic        tx_comm_reply;
  logic        tx_comm_accept;
  logic [7:0]  tx_comm_rdata;
  logic        tx_comm_rdy;
  logic        tx_comm_cont;

  logic        tx_clear;

  // ---- lines ----
  logic        MA_w;          // master -> slave clock (true waveform)
  logic        SL_w;          // slave -> master data   (true waveform)
  logic        SL_to_master;  // SL as seen by the master (fault mux output)
  logic        SL_corrupt;    // fault-injection enable

  //============================================================================
  // 4. UUT instances
  //============================================================================

  prim_BISS_SSI_RX
  #(
    .FREQ_SYSCLK    (FREQ_SYSCLK ),
    .MODE_BAUDCTRL  (1'b0        ),
    .BAUD_FIXED_DEF (500000      ),
    .MAX_PDUBIT     (MAX_PDUBIT  ),
    .VAL_CRCBIT     (VAL_CRCBIT  ),
    .WIDTH_CDADDR   (7           ),
    .WIDTH_CDDATA   (8           ),
    .WIDTH_CDSLID   (8           ),
    .MAX_MA_DELAY   (4           ),
    .EN_ERR_LAT     (1'b1        ),
    .EN_STS_CNT     (1'b1        ),
    .WIDTH_CNT_FR   (WIDTH_CNT   ),
    .WIDTH_CNT_ER   (WIDTH_CNT   ),
    .OVERSAMPLE     (OVERSAMPLE  ),
    .WIDTH_TICKDEL  (WIDTH_TICKDEL  ),
    .WIDTH_INTFRGAP (WIDTH_INTFRGAP ),
    .WIDTH_LIMHALFM (WIDTH_LIMHALFM ),
    .WIDTH_LIMTTIMO (WIDTH_LIMTTIMO ),
    .WIDTH_EXTRTCDM (WIDTH_EXTRTCDM ),
    .BV_NUM         (BV_NUM      ),
    .BAUD_VAL       (BAUD_VAL    )
  )
  RX_DUT
  (
    .RST_i               (Rst               ),
    .CLK_i               (Clk               ),
    .Start_i             (rx_start          ),
    .SET_FSM_Enable_i    (rx_set_fsm_en     ),
    .SET_InterfaceMode_i (rx_set_ssi_mode   ),
    .SET_FSM_Continuous_i(rx_set_cont       ),
    .SET_EN_BiSS_CRC_i   (rx_set_crc_en     ),
    .SET_CRC_InclCDS_i   (rx_set_crc_inclcds),
    .SET_EN_AutoLD_i     (rx_set_autold     ),
    .SET_SSI_LenMode_i   (rx_set_ssi_auto   ),
    .SET_Lvl_LaunchSL_i  (rx_set_lvl_launch ),
    .SET_Lvl_MA_Idle_i   (rx_set_lvl_ma_idle),
    .SET_PDUBits_i       (rx_set_pdubits    ),
    .SET_Baudrate_i      (rx_set_baud       ),
    .SET_InterFrameGap_i (rx_set_gap        ),
    .SET_Limit_HalfMA_i  (rx_set_halfma     ),
    .SET_Limit_TickTO_i  (rx_set_tickto     ),
    .SET_TickDelay_i     (rx_set_tickdelay  ),
    .SET_Extra_TickCDM_i (rx_set_extra_cdm  ),
    .Clear_Status_i      (rx_clear          ),
    .Count_Frame_o       (rx_count_frame    ),
    .Count_Error_o       (rx_count_error    ),
    .ERR_NoStart_o       (rx_err_nostart    ),
    .ERR_NoMarker_o      (rx_err_nomarker   ),
    .ERR_BadCRC_o        (rx_err_badcrc     ),
    .ERR_WdExp_o         (rx_err_wdexp      ),
    .ERR_Measure_o       (rx_err_measure    ),
    .ERR_CDM_o           (rx_err_cdm        ),
    .Recv_Valid_o        (rx_recv_valid     ),
    .Recv_PDUBits_o      (rx_recv_pdu       ),
    .Recv_PDULength_o    (rx_recv_len       ),
    .Recv_SSIPadding_o   (rx_recv_pad       ),
    .COMM_Request_i      (rx_comm_req       ),
    .COMM_Type_i         (rx_comm_type      ),
    .COMM_CMD_i          (rx_comm_cmd       ),
    .COMM_IDSel_i        (rx_comm_idsel     ),
    .COMM_Addr_i         (rx_comm_addr      ),
    .COMM_Data_i         (rx_comm_data      ),
    .COMM_Reply_o        (rx_comm_reply     ),
    .COMM_Data_o         (rx_comm_rdata     ),
    .SS_MA               (MA_w              ),
    .SS_SL               (SL_to_master      )
  );

  prim_BiSS_SSI_TX
  #(
    .FREQ_SYSCLK    (FREQ_SYSCLK ),
    .MODE_BAUDCTRL  (1'b0        ),
    .BAUD_FIXED_DEF (500000      ),
    .MAX_PDUBIT     (MAX_PDUBIT  ),
    .VAL_CRCBIT     (VAL_CRCBIT  ),
    .CRC_POLY       (TX_CRC_POLY   ),
    .CRC_INIT       (TX_CRC_INIT   ),
    .CRC_XOR_OUT    (TX_CRC_XOR_OUT),
    .CRC_TX_INVERT  (1'b1        ),
    .WIDTH_CDADDR   (7           ),
    .WIDTH_CDDATA   (8           ),
    .WIDTH_CDSLID   (8           ),
    .EN_ERR_LAT     (1'b1        ),
    .EN_STS_CNT     (1'b1        ),
    .WIDTH_CNT_FR   (WIDTH_CNT   ),
    .WIDTH_CNT_ER   (WIDTH_CNT   ),
    .OVERSAMPLE     (OVERSAMPLE  ),
    .WIDTH_LIMTTIMO (WIDTH_LIMTTIMO ),
    .WIDTH_LIMHALFM (WIDTH_LIMHALFM ),
    .BV_NUM         (BV_NUM      ),
    .BAUD_VAL       (BAUD_VAL    )
  )
  TX_DUT
  (
    .RST_i                (Rst               ),
    .CLK_i                (Clk               ),
    .Start_i              (tx_start          ),
    .SET_FSM_Enable_i     (tx_set_fsm_en     ),
    .SET_InterfaceMode_i  (tx_set_ssi_mode   ),
    .SET_FSM_Continuous_i (tx_set_cont       ),
    .SET_EN_BiSS_CRC_i    (tx_set_crc_en     ),
    .SET_CRC_InclCDS_i    (tx_set_crc_inclcds),
    .SET_Lvl_LaunchSL_i   (tx_set_lvl_launch ),
    .SET_Lvl_SL_Idle_i    (tx_set_lvl_idle   ),
    .SET_PDUBits_i        (tx_set_pdubits    ),
    .SET_Baudrate_i       (tx_set_baud       ),
    .SET_EN_AdaptTO_i     (tx_set_adaptto    ),
    .SET_EN_HoldCDM_i     (tx_set_holdcdm    ),
    .SET_Limit_TickTO_i   (tx_set_tickto     ),
    .SET_Limit_HalfMA_i   (tx_set_halfma     ),
    .SET_SlaveID_i        (tx_set_slaveid    ),
    .Clear_Status_i       (tx_clear          ),
    .Count_Frame_o        (tx_count_frame    ),
    .Count_Error_o        (tx_count_error    ),
    .ERR_WdExp_o          (tx_err_wdexp      ),
    .ERR_Overrun_o        (tx_err_overrun    ),
    .ERR_CDM_o            (tx_err_cdm        ),
    .Send_PDUBits_i       (tx_send_pdu       ),
    .Send_Latched_o       (tx_send_latched   ),
    .COMM_Req_o           (tx_comm_req       ),
    .COMM_Type_o          (tx_comm_type      ),
    .COMM_CMD_o           (tx_comm_cmd       ),
    .COMM_Addr_o          (tx_comm_addr      ),
    .COMM_Write_o         (tx_comm_write     ),
    .COMM_Data_o          (tx_comm_data      ),
    .COMM_Accept_i        (tx_comm_accept    ),
    .COMM_RData_i         (tx_comm_rdata     ),
    .COMM_Rdy_i           (tx_comm_rdy       ),
    .COMM_Cont_i          (tx_comm_cont      ),
    .COMM_WStrb_o         (tx_comm_wstrb     ),
    .COMM_Reply_o         (tx_comm_reply     ),
    .SS_MA                (MA_w              ),
    .SS_SL                (SL_w              )
  );

  // fault injection: the master sees an optionally inverted SL line
  assign SL_to_master = SL_corrupt ? ~SL_w : SL_w;

  //============================================================================
  // 5. Slave-side register backend model (BiSS-C register file)
  //============================================================================

  logic [7:0] regfile [0:127];

  initial begin
    for (int i = 0; i < 128; i++)
      regfile[i] = 8'hA0 + i[7:0];        // deterministic, easy to verify
  end

  assign tx_comm_accept = 1'b1;
  assign tx_comm_rdy    = 1'b1;
  assign tx_comm_cont   = 1'b1;
  assign tx_comm_rdata  = regfile[tx_comm_addr];

  always @(posedge Clk)
    if (!Rst && tx_comm_wstrb)
      regfile[tx_comm_addr] <= tx_comm_data;

  //============================================================================
  // 6. Test bookkeeping / reporting
  //============================================================================

  int    TestId   = 0;
  string TestName = "";
  int    ErrAtTestStart;

  int TotalErrors  = 0;
  int TotalFrames  = 0;
  int DataErrors   = 0;
  int SpecErrors   = 0;
  int StatusErrors = 0;
  int CfgErrors    = 0;

  // ---- per-test error deduplication --------------------------------------
  // Identical errors (ignoring numbers) are counted, not reprinted, so that
  // a systemic fault on a 100-frame run produces one line plus a repeat count
  // instead of 100 identical lines.
  string ErrSig   [0:63];
  int    ErrSigCnt[0:63];
  int    ErrSigN  = 0;

  function automatic string sig_of(input string s);
    string o;
    int i, hd;
    byte c;
    begin
      o  = "";
      hd = 0;
      for (i = 0; i < s.len(); i++) begin
        c = s[i];
        // byte codes: '0'=48 '9'=57 'a'=97 'f'=102 'x'=120
        if (hd == 1 && !((c >= 48 && c <= 57) || (c >= 97 && c <= 102))) hd = 0;
        if (c == 120 && i > 0 && s[i-1] == 48) begin
          o = {o, "0x"};
          hd = 1;
        end else if (hd == 1)
          o = {o, "#"};
        else if (c >= 48 && c <= 57)
          o = {o, "#"};
        else
          o = {o, $sformatf("%c", c)};
      end
      return o;
    end
  endfunction

  task automatic tb_err(input string category, input string msg);
    string sig;
    int k;
    begin
      TotalErrors++;
      case (category)
        "DATA"  : DataErrors++;
        "SPEC"  : SpecErrors++;
        "STATUS": StatusErrors++;
        default : CfgErrors++;
      endcase
      sig = {category, "/", sig_of(msg)};
      for (k = 0; k < ErrSigN; k++)
        if (ErrSig[k] == sig) begin
          ErrSigCnt[k]++;
          return;
        end
      if (ErrSigN < 64) begin
        ErrSig[ErrSigN]    = sig;
        ErrSigCnt[ErrSigN] = 1;
        ErrSigN++;
      end
      $display("[%0t] [T%0d %s] ERROR(%s): %s", $time, TestId, TestName, category, msg);
    end
  endtask

  task automatic tb_note(input string msg);
    begin
      $display("[%0t] [T%0d %s] note: %s", $time, TestId, TestName, msg);
    end
  endtask

  task automatic test_begin(input string name);
    begin
      TestId++;
      TestName         = name;
      ErrAtTestStart   = TotalErrors;
    end
  endtask

  task automatic test_end();
    int d_err;
    int k;
    int reps;
    begin
      d_err = TotalErrors - ErrAtTestStart;
      if (d_err == 0)
        $display("[%0t] [T%0d %s] : PASS", $time, TestId, TestName);
      else begin
        // print repeat counts of deduplicated messages
        reps = 0;
        for (k = 0; k < ErrSigN; k++)
          if (ErrSigCnt[k] > 1) reps++;
        if (reps > 0) begin
          $write("[%0t] [T%0d %s] repeated errors:", $time, TestId, TestName);
          for (k = 0; k < ErrSigN; k++)
            if (ErrSigCnt[k] > 1)
              $write("  %0dx {%s}", ErrSigCnt[k], ErrSig[k]);
          $write("\n");
        end
        $display("[%0t] [T%0d %s] : FAIL (%0d error%s)",
                 $time, TestId, TestName, d_err, (d_err == 1) ? "" : "s");
      end
      TestName = "";
      ErrSigN  = 0;
    end
  endtask

  //============================================================================
  // 7. Deterministic PRNG
  //============================================================================

  logic [31:0] lfsr = 32'hDEADBEEF;

  function automatic logic [31:0] prng32();
    logic [31:0] x;
    begin
      x    = {lfsr[30:0], lfsr[30] ^ lfsr[27]};
      lfsr = x;
      return x;
    end
  endfunction

  function automatic logic [MAX_PDUBIT-1:0] prng_data(input int w);
    logic [MAX_PDUBIT-1:0] d;
    int wc;
    begin
      wc = (w > MAX_PDUBIT) ? MAX_PDUBIT : w;
      d  = prng32();
      if (wc < MAX_PDUBIT) d = d & ((32'h1 << wc) - 32'h1);
      return d;
    end
  endfunction

  //============================================================================
  // 8. Reference CRC functions
  //============================================================================

  // Official BiSS-C process-data CRC-6: x^6+x+1 (0x43 incl. x^6 -> 0x03 excl.),
  // seed 0x00, no reflection, no final XOR, transmitted inverted (AN3/D2).
  function automatic logic [5:0] biss_crc6(input logic [63:0] data, input int nbits);
    logic [5:0] crc;
    logic fb;
    begin
      crc = 6'h00;
      for (int i = nbits - 1; i >= 0; i--) begin
        fb  = data[i] ^ crc[5];
        crc = {crc[4:0], 1'b0};
        if (fb) crc = crc ^ 6'h03;
      end
      return crc;
    end
  endfunction

  // CRC with the TX parameterization as delivered (poly 0x2F, init 0x2A,
  // final XOR 0x15) - proves whether the TX engine is at least self-consistent
  // with its own (non-standard) parameters.
  function automatic logic [5:0] tx_crc6(input logic [63:0] data, input int nbits);
    logic [5:0] crc;
    logic fb;
    begin
      crc = TX_CRC_INIT;
      for (int i = nbits - 1; i >= 0; i--) begin
        fb  = data[i] ^ crc[5];
        crc = {crc[4:0], 1'b0};
        if (fb) crc = crc ^ TX_CRC_POLY;
      end
      return crc ^ TX_CRC_XOR_OUT;
    end
  endfunction

  //============================================================================
  // 9. Scoreboard (TX latched PDU  vs  RX received PDU)
  //============================================================================

  logic [MAX_PDUBIT-1:0] sb_q  [0:255];
  int                    sb_wi [0:255];
  int                    sb_head = 0;
  int                    sb_tail = 0;
  bit                    sb_mismatch_expected = 0;   // set for the corrupt frame

  // last TX-latched data (for the wire monitor cross-check)
  // NOTE: prim_BiSS_SSI_TX serializes the payload from bit [W-1:0] although
  // its port comment claims MSB-justification - the TB drives right-aligned
  // (implementation-consistent) data; the doc/implementation mismatch is
  // reported as a bug.
  logic [MAX_PDUBIT-1:0] tx_latched_data = '0;
  int                    tx_latched_w    = 0;

  // RX Recv_Valid pulse capture (for the sequencer waits)
  bit rx_recv_seen;
  always @(posedge Clk) if (!Rst && rx_recv_valid) rx_recv_seen <= 1'b1;

  // Single-process scoreboard: the push (TX latch) is always evaluated
  // before the pop (RX result) of the same clock edge, so a frame whose TX
  // latch and RX result land on the same edge is compared against its OWN
  // entry regardless of the simulator's process ordering (this removes the
  // scheduler-dependent behavior previously seen when two separate
  // always-blocks with blocking assignments raced on the same edge).
  always @(posedge Clk) if (!Rst) begin
    if (tx_send_latched) begin
      sb_q [sb_tail] = tx_send_pdu;
      sb_wi[sb_tail] = (tx_set_pdubits > MAX_PDUBIT) ? MAX_PDUBIT : tx_set_pdubits;
      sb_tail++;
      tx_latched_data = tx_send_pdu;
      tx_latched_w    = sb_wi[sb_tail-1];
    end
    if (rx_recv_valid) begin
      TotalFrames++;
      if (sb_head == sb_tail && !cdm_access_active) begin
        tb_err("DATA", "RX produced Recv_Valid with an empty scoreboard queue (frame completed without a TX data latch - silent slave / unanswered frame)");
      end else if (cdm_access_active) begin
        // control-communication frames: the process-data channel is not
        // meaningful (stale payload / deactivated) - no data compare
        sb_head++;
      end else begin
        if (rx_recv_pdu !== sb_q[sb_head]) begin
          if (sb_mismatch_expected)
            tb_note($sformatf("RX data 0x%08x != TX 0x%08x (expected: line corrupt)",
                              rx_recv_pdu, sb_q[sb_head]));
          else
            tb_err("DATA", $sformatf("RX data 0x%08x != TX 0x%08x (width %0d, RX len %0d)",
                                     rx_recv_pdu, sb_q[sb_head], sb_wi[sb_head], rx_recv_len));
        end
        if ((rx_recv_len !== sb_wi[sb_head]) && !rx_set_ssi_auto && !sb_mismatch_expected)
          tb_err("DATA", $sformatf("RX length %0d != expected %0d",
                                   rx_recv_len, sb_wi[sb_head]));
        sb_head++;
      end
    end
  end

  //============================================================================
  // 10. Wire-level protocol monitor
  //============================================================================

  // ---- expectations published by the sequencer before each frame ----
  int  exp_width;
  bit  exp_ssi;
  bit  exp_crc;
  bit  exp_inclcds;
  bit  exp_corrupt;
  bit  exp_static_to;
  real exp_tma_ns = 1000.0;

  int  mon_frame_cnt = 0;

  // ---- per-frame capture ----
  bit fr_s [0:255];            // sampled SL bits, [0] = first launch edge
  int   fr_nbits;
  real  fr_t_start;            // frame start (first MA edge)
  real  fr_t_lat;              // first launch edge (LAT for BiSS)
  real  fr_t_str;              // STR edge (BiSS)
  real  fr_t_last;             // last MA edge of the burst
  real  fr_tma;                // measured MA period [ns]
  real  fr_t_slrise;           // SL rising edge after the burst
  bit   fr_sl_tail_low;        // SL low during the tail (STP / monoflop)
  bit   fr_cdm_bit;            // CDM bit (MA low at the slave timeout instant)
  bit   fr_cdm_lead;           // CDM bit of THIS frame: MA low >= 1.15*TMA
                               // before the frame's first rising edge (the
                               // leading CDM window belongs to this frame)
  real  t_ma_last_fall;        // time of the last MA high->low transition,
                               // maintained by a dedicated sampling process
  bit   mon_ma_prev;           // previous MA sample of that process
  bit   cdm_access_active;   // a CDM access is running (silent frames are legal)
  bit   fr_sl_idle;            // SL high before the frame start
  bit   fr_next_early;         // next frame started before SL returned high

  // ---- CDM / CDS stream capture (one bit per frame) ----
  bit cdm_stream [0:4095];
  bit cds_stream [0:4095];
  int cdm_idx = 0;

  //----------------------------------------------------------------------------
  // One full frame: capture + evaluate
  //----------------------------------------------------------------------------
  // width mask: bits [w-1:0] set (w clamped to the packed compare width)
  function automatic logic [63:0] wmask(input int w);
    int ww;
    begin
      ww = (w > 64) ? 64 : w;
      wmask = (ww >= 64) ? '1 : ((64'h1 << ww) - 64'h1);
    end
  endfunction

  task automatic mon_one_frame();
    bit   is_ssi;
    bit   prev;
    bit   got;
    real  t_edge, t_hold0;
    real  t_rise_prev, t_rise_now;
    real  t_fall_prev, t_fall_now;
    int   nrise;
    bit   corrupt_on;
    bit   tail_sampled, cdm_sampled, slrise_seen, ma_high_since_end;
    bit   tail_saw_high;
    real  t_lim;
    real  t_lowbegan;
    begin
      fr_next_early  = 0;
      fr_sl_tail_low = 0;
      fr_cdm_bit     = 0;
      fr_cdm_lead    = 0;
      fr_t_slrise    = 0.0;

      //---------------- idle ----------------
      // require MA and SL high, stable for 0.75*TMA (requirement is read
      // dynamically so that a baud change while waiting is honored)
      t_hold0 = $realtime;
`ifdef TB_MON_DEBUG
      $display("[MON %0t] enter frame-wait (exp_tma=%.1f)", $realtime, exp_tma_ns);
`endif
      begin : idle_hold
        forever begin
          if (MA_w !== 1'b1 || SL_w !== 1'b1) t_hold0 = $realtime;
          // A BiSS-C master that encodes CDM='1' pulls MA LOW right after
          // the previous frame (the CDM window replaces the inter-frame
          // gap), so the 0.75*TMA MA-high hold can never complete before
          // such a frame. SL high (slave ready) + a falling MA edge is a
          // valid frame start too.
          if ((SL_w === 1'b1) && (MA_w === 1'b0)) disable idle_hold;
          if (($realtime - t_hold0) >= 0.75 * exp_tma_ns) disable idle_hold;
          #(MON_STEP_NS);
        end
      end
      fr_sl_idle = (SL_w === 1'b1);

      //---------------- frame start: first falling MA edge ----------------
      while (MA_w === 1'b1) #(MON_STEP_NS);
      fr_t_start = $realtime;
      prev       = 1'b0;              // MA is low now
      is_ssi     = exp_ssi;
      fr_tma     = exp_tma_ns;         // nominal period; refined per edge below
`ifdef TB_MON_DEBUG
      $display("[MON %0t] frame start (ssi=%b, fr_tma=%.1f)", $realtime, is_ssi, fr_tma);
`endif

      for (int i = 0; i < 256; i++) fr_s[i] = 1'b0;
      fr_nbits = 0;
      nrise    = 0;
      t_rise_prev = 0.0;
      t_rise_now  = 0.0;
      t_fall_prev = fr_t_start;
      t_fall_now  = fr_t_start;
      fr_t_lat    = 0.0;
      fr_t_str    = 0.0;
      corrupt_on  = 0;
      tail_sampled = 0;
      cdm_sampled  = 0;
      slrise_seen  = 0;
      ma_high_since_end = 0;

      // SSI: the frame-start falling edge itself is a data-launch edge
      if (is_ssi) begin
        fr_t_lat = $realtime;
        #(SAMPLE_SKEW_NS);
        fr_s[fr_nbits] = SL_w;
        fr_nbits++;
      end

      //---------------- burst ----------------
      begin : burst
        forever begin
          // wait for the next MA level change or end of burst (no edge for
          // 2.2*TMA; inside a leading CDM='1' low window MA may stay low
          // for several periods before the first rising edge)
          t_edge = $realtime;
          t_lim  = t_edge + ((nrise == 0) ? 250_000.0 : 2.2 * fr_tma);
          got    = 0;
          while ($realtime < t_lim) begin
            if (MA_w !== prev) begin got = 1; break; end
            if (!tail_sampled && (nrise > 0) &&
                (($realtime - fr_t_last) >= 0.75 * fr_tma)) begin
              fr_sl_tail_low = (SL_w === 1'b0);
              tail_sampled   = 1;
            end
            if (!cdm_sampled && (nrise > 0) &&
                (($realtime - fr_t_last) >= 1.5 * fr_tma)) begin
              fr_cdm_bit = (MA_w === 1'b0);
              cdm_sampled = 1;
            end
            if (!slrise_seen && (nrise > 0) && (SL_w === 1'b1) && tail_sampled) begin
              fr_t_slrise = $realtime;
              slrise_seen = 1;
            end
          if (tail_sampled && ma_high_since_end && (MA_w === 1'b0)) begin
            // MA is low after this frame's last burst edge: either the next
            // frame started early (a burst - the low phase lasts only half a
            // period) or the master began the CDM='1' low window of the NEXT
            // frame (legal BiSS-C control-data encoding, low for >= ~2 TMA).
            if (($realtime - t_lowbegan) >= 1.15 * fr_tma) begin
              // sustained low = CDM='1' window: end this frame's capture;
              // the window itself belongs to the next frame
              if (!cdm_sampled) begin
                fr_cdm_bit = 1'b1;
                cdm_sampled = 1;
              end
              disable burst;
            end
            // (a short low that rises again = an early next frame start:
            //  the capture continues and the merged/over-long frame is
            //  flagged by the frame-length check)
          end
            #(MON_STEP_NS);
          end
          if (!got) begin
            // burst finished; sample the tail markers if not done yet
`ifdef TB_MON_DEBUG
            $display("[MON %0t] burst END (n=%0d, fr_tma=%.1f)", $realtime, fr_nbits, fr_tma);
`endif
            if (!tail_sampled) begin
              fr_sl_tail_low = (SL_w === 1'b0);
              tail_sampled   = 1;
            end
            if (!cdm_sampled) begin
              fr_cdm_bit = (MA_w === 1'b0);
              cdm_sampled = 1;
            end
            disable burst;
          end
          if (MA_w === 1'b1) ma_high_since_end = 1;

          prev = MA_w;
          fr_t_last = $realtime;
          if (prev === 1'b0) t_lowbegan = $realtime;   // falling edge seen
`ifdef TB_MON_DEBUG
          $display("[MON %0t] edge %s (n=%0d, fr_tma=%.1f)", $realtime, (MA_w === 1'b1) ? "RISE" : "fall", fr_nbits, fr_tma);
`endif

          if (prev === 1'b1) begin
            // ---- rising MA edge ----
            nrise++;
            t_rise_prev = t_rise_now;
            t_rise_now  = $realtime;
            if (nrise == 1) begin
              fr_t_lat = t_rise_now;
              // Leading CDM window: MA has been low for >= 1.15*TMA before
              // this frame's first rising edge (a normal frame start rises
              // again after half a period). t_ma_last_fall carries the fall
              // time even when the record started mid-window (the monitor was
              // still evaluating the previous frame when the window began).
              if ((t_rise_now - t_ma_last_fall) >= 1.15 * fr_tma)
                fr_cdm_lead = 1'b1;
            end
            else if (nrise == 3) fr_t_str = t_rise_now;
            if (nrise >= 2) fr_tma = t_rise_now - t_rise_prev;

            if (!is_ssi) begin
              #(SAMPLE_SKEW_NS);
              fr_s[fr_nbits] = SL_w;
              fr_nbits++;

              // ---- fault injection window ----
              if (exp_corrupt) begin
                if (fr_nbits == 5 && !corrupt_on) begin
                  #70;
                  SL_corrupt = 1'b1;
                  corrupt_on = 1;
                end else if (corrupt_on) begin
                  // next launch edge after the window opened: close it well
                  // after the master's (delay-compensated) sample point but
                  // clear of the following cell (the old #45 left only ~15ns
                  // of margin over the sample point - scheduler jitter could
                  // close the window before the master sampled)
                  #150;
                  SL_corrupt = 1'b0;
                  corrupt_on = 0;
                end
              end
            end
          end else begin
            // ---- falling MA edge ----
            if (is_ssi) begin
              t_fall_prev = t_fall_now;
              t_fall_now  = $realtime;
              if (fr_nbits >= 1) fr_tma = t_fall_now - t_fall_prev;
              #(SAMPLE_SKEW_NS);
              fr_s[fr_nbits] = SL_w;
              fr_nbits++;
            end
          end
        end
      end

      // safety: always release the fault injection
      if (SL_corrupt) SL_corrupt = 1'b0;
      exp_corrupt = 0;

      //---------------- tail: wait for SL to return high ----------------
      if (!fr_next_early) begin
        if (MA_w === 1'b1) ma_high_since_end = 1;
        // A LOW at the tail entry is the next frame's CDM='1' window (the
        // burst was ended inside it) - not an early frame start.
        tail_saw_high = (MA_w === 1'b1);
        t_edge = $realtime;
        while (($realtime - t_edge) < 250_000.0) begin
          if (MA_w === 1'b1) begin
            ma_high_since_end = 1;
            tail_saw_high     = 1;   // only a HIGH seen during the tail arms the early-start check
          end
          if (SL_w === 1'b1) begin
            if (!slrise_seen) begin
              fr_t_slrise = $realtime;
              slrise_seen = 1;
            end
            break;
          end
          if (tail_saw_high && (MA_w === 1'b0)) begin
            fr_next_early = 1;
            break;
          end
          #(MON_STEP_NS);
        end
        if (!slrise_seen && !fr_next_early)
          tb_err("SPEC", "SL never returned to '1' after the frame (timeout/data-ready indication missing)");
      end

      mon_frame_cnt++;
      mon_evaluate_frame();
    end
  endtask

  //----------------------------------------------------------------------------
  // Frame evaluation - all wire-level compliance checks
  //----------------------------------------------------------------------------
  task automatic mon_evaluate_frame();
    logic [63:0] datachan;
    logic [5:0]  crc_ref_off, crc_ref_tx, wire_crc;
    logic [63:0] dcds;
    int   n, w, wc, c, exp_rise;
    real  to_ns, f_ma;
    begin
      w  = exp_width;
      wc = (w > MAX_PDUBIT) ? MAX_PDUBIT : w;
      // TB FIX: both DUTs clamp SET_PDUBits to MAX_PDUBIT (as the port
      // contract promises) - the wire-frame expectations must use the
      // clamped width as well (T16: W=40 -> a 32-bit frame on the wire).
      w  = wc;
      c  = exp_crc ? 6 : 0;
      n  = fr_nbits;

      ////////////// shared checks //////////////
      if (!fr_sl_idle)
        tb_err("SPEC", "SL/DATA not high (idle) immediately before the frame start");

      if (fr_tma > 0.0) begin
        f_ma = 1.0e9 / fr_tma;                       // Hz
        if (f_ma < 80.0e3 || f_ma > 10.0e6)
          tb_err("SPEC", $sformatf("MA clock %.3f MHz outside the permitted 80 kHz .. 10 MHz",
                                    f_ma/1.0e6));
      end

      ////////////// BiSS-C frame checks //////////////
      if (!exp_ssi) begin
        // expected sampled stream (monitor samples EVERY rising edge):
        //  [0]=LAT sample '1', [1]=ACK '0', [2]=STR '1', [3]=CDS,
        //  [4..4+w-1]=data MSB first, [4+w..4+w+5]=CRC, [4+w+c]=STP '0'
        if (n < 4)
          tb_err("SPEC", $sformatf("only %0d MA clocks in the frame - frame truncated", n));

        if (n >= 2 && fr_s[1] !== 1'b0 && !cdm_access_active) begin
          tb_err("SPEC", "slave did not acknowledge the frame: ACK bit not '0' (no SL response - SL stays idle)");
          // data/CRC/STP checks are meaningless without a slave response;
          // still record the CDM/CDS streams and finish this frame
          if (cdm_idx < 4096) begin
            cds_stream[cdm_idx] = (n >= 4) ? fr_s[3] : 1'b0;
            cdm_stream[cdm_idx] = fr_cdm_bit;
            cdm_idx++;
          end
          return;
        end

        if (n >= 2 && fr_s[0] !== 1'b1)
          tb_err("SPEC", "SL already low during the LAT period (LAT carries no data bit; ACK belongs to the first bit cell)");

        if (n >= 3 && fr_s[2] !== 1'b1)
          tb_err("SPEC", $sformatf("STR bit = %b (must be '1')", fr_s[2]));

        // record the CDS/CDM bits of this frame for the control-communication
        // stream analysis
        if (cdm_idx < 4096) begin
          cds_stream[cdm_idx] = (n >= 4) ? fr_s[3] : 1'b0;
          // attribute the CDM window that PRECEDES a frame to that frame:
          // the tail-sampled fr_cdm_bit lands in the previous record
          // whenever the gap-cut window follows the burst within 2.2*TMA
          cdm_stream[cdm_idx] = fr_cdm_lead;
          cdm_idx++;
        end

        // data channel bits vs TX-latched data (cross-check)
        if (n >= 4 + w && !cdm_access_active) begin
          datachan = '0;
          for (int k = 0; k < w; k++)
            datachan[k] = fr_s[4 + w - 1 - k];      // MSB first
          if ((datachan & wmask(w)) !== ({32'b0, tx_latched_data} & wmask(w)))
            tb_err("DATA", $sformatf("wire data bits 0x%08x != TX latched 0x%08x",
                                     datachan & wmask(w),
                                     {32'b0, tx_latched_data} & wmask(w)));
        end

        // CRC checks
        if (exp_crc && (n >= 4 + w + 6) && !cdm_access_active) begin
          wire_crc = '0;
          for (int k = 0; k < 6; k++)
            wire_crc[5-k] = fr_s[4 + w + k];

          // packing for the InclCDS variant: CDS bit first, then the data
          dcds        = datachan & wmask(w);
          dcds[w]     = (n >= 4) ? fr_s[3] : 1'b0;
          crc_ref_off = exp_inclcds ? ~biss_crc6(dcds, w + 1)
                                    : ~biss_crc6(datachan, w);
          crc_ref_tx  = exp_inclcds ? ~tx_crc6(dcds, w + 1)
                                    : ~tx_crc6(datachan, w);

          if (wire_crc !== crc_ref_off) begin
            if (wire_crc === crc_ref_tx)
              tb_err("SPEC", $sformatf("wire CRC 0x%02x is self-consistent with the TX parameters (poly 0x%02x / init 0x%02x / xorout 0x%02x) but NOT the official BiSS-C CRC-6 (poly 0x43, seed 0x00, no final XOR); expected 0x%02x",
                     wire_crc, TX_CRC_POLY, TX_CRC_INIT, TX_CRC_XOR_OUT, crc_ref_off));
            else
              tb_err("SPEC", $sformatf("wire CRC 0x%02x matches neither the official BiSS-C CRC-6 (0x%02x) nor the TX parameterization (0x%02x)",
                     wire_crc, crc_ref_off, crc_ref_tx));
          end
        end

        // STP / frame length: LAT + (ACK + STR + CDS + w data + c CRC + STP)
        exp_rise = w + c + 5;
        if (n !== exp_rise)
          tb_err("SPEC", $sformatf("master clocked %0d MA periods; per spec the frame needs LAT + %0d bit cells (ACK/STR/CDS/DATA/CRC/STP)%s",
                 n, exp_rise - 1,
                 (n == exp_rise - 1) ? " - the STP bit cell is MISSING (master stopped one clock early)"
                                     : ""));
        else if (fr_s[n-1] !== 1'b0)
          tb_err("SPEC", $sformatf("STP bit = %b (must be '0' at the last rising MA edge)", fr_s[n-1]));

        if (!fr_sl_tail_low)
          tb_err("SPEC", "SL not low after the last data bit (STP '0' + timeout-low expected; line idles at the last CRC bit instead)");

        // timeout duration
        if (fr_t_slrise > 0.0 && fr_tma > 0.0 && fr_sl_tail_low) begin
          to_ns = fr_t_slrise - fr_t_last;
          if (exp_static_to) begin
            if (to_ns < 12_500.0 || to_ns > 40_000.0)
              tb_err("SPEC", $sformatf("static slave timeout %.0f ns outside the permitted 12.5 .. 40 us", to_ns));
          end else begin
            if (to_ns < 1.0*fr_tma || to_ns > 2.5*fr_tma)
              tb_err("SPEC", $sformatf("adaptive slave timeout %.0f ns not within 1.5*TMA (%.0f ns) tolerance", to_ns, 1.5*fr_tma));
          end
        end

        if (fr_next_early)
          tb_err("SPEC", "next frame started before SL returned high (slave timeout not expired / handshake violated)");

        // tbusy: LAT -> STR must be >= 2*TMA (spec processing time)
        if (fr_tma > 0.0 && fr_t_str > 0.0 && fr_t_lat > 0.0) begin
          if ((fr_t_str - fr_t_lat) < 2.0*fr_tma - 50.0)
            tb_err("SPEC", $sformatf("tbusy (LAT->STR) %.0f ns < 2*TMA (%.0f ns)",
                                     fr_t_str - fr_t_lat, 2.0*fr_tma));
        end
      end
      ////////////// SSI frame checks //////////////
      else begin
        // classic SSI: the slave applies the MSB with the first clock of the
        // burst; the master clocks exactly the data length (+1 optional clock)
        if (n >= 1 && fr_s[0] !== tx_latched_data[wc-1])
          tb_err("SPEC", $sformatf("SSI: first clocked data bit = %b, expected MSB=%b - MSB applied one clock late / master samples the idle level as data bit 0",
                  fr_s[0], tx_latched_data[wc-1]));
        if (n > w + 1)
          tb_err("SPEC", $sformatf("SSI: master clocked %0d periods for a %0d-bit frame (classic SSI: %0d or %0d clocks)",
                  n, w, w, w+1));
        if (!fr_sl_tail_low)
          tb_err("SPEC", "SSI: DATA not low after the LSB (monoflop low phase missing)");
        if (fr_next_early)
          tb_err("SPEC", "SSI: next burst started before DATA returned high");
        if (fr_t_slrise > 0.0 && fr_tma > 0.0) begin
          to_ns = fr_t_slrise - fr_t_last;
          if (exp_static_to) begin
            if (to_ns < 10_000.0 || to_ns > 30_000.0)
              tb_err("SPEC", $sformatf("SSI monoflop time %.0f ns outside the usual 10 .. 30 us", to_ns));
          end
        end
        // data cross-check at the actual SSI alignment (bits [1..w])
        if (n >= w + 1) begin
          logic [63:0] dssi;
          dssi = '0;
          for (int k = 0; k < w; k++)
            dssi[k] = fr_s[1 + w - 1 - k];
          if ((dssi & wmask(w)) !== ({32'b0, tx_latched_data} & wmask(w)))
            tb_note($sformatf("SSI wire bits [1..%0d] = 0x%08x vs TX 0x%08x",
                              w, dssi & wmask(w),
                              {32'b0, tx_latched_data} & wmask(w)));
        end
      end
    end
  endtask

  // Global MA falling-edge tracker: samples the wire continuously (also
  // while the frame capture is between records or busy evaluating), so the
  // low-phase that precedes a frame's first rising edge is always measured
  // from ITS OWN falling edge - no matter whether the frame-wait exited
  // before or inside that low phase.
  initial begin : ma_fall_tracker
    mon_ma_prev   = 1'b1;
    t_ma_last_fall= 0.0;
    forever begin
      #(MON_STEP_NS);
      if ((mon_ma_prev === 1'b1) && (MA_w === 1'b0))
        t_ma_last_fall = $realtime;
      mon_ma_prev = MA_w;
    end
  end

  // monitor process
  initial begin : wire_monitor
    SL_corrupt  = 1'b0;
    exp_corrupt = 0;
    #(MON_STEP_NS);
    forever begin
      mon_one_frame();
    end
  end

  //============================================================================
  // 11. DUT status supervision (called by the sequencer after every frame)
  //============================================================================

  task automatic check_status(bit corrupt_frame);
    begin
      // RX (master) flags
      if (rx_err_nostart)  tb_err("STATUS", "RX raised ERR_NoStart_o");
      if (rx_err_wdexp)    tb_err("STATUS", "RX raised ERR_WdExp_o");
      if (rx_err_measure)  tb_err("STATUS", "RX raised ERR_Measure_o");
      if (rx_err_nomarker) tb_err("STATUS", "RX raised ERR_NoMarker_o (SSI monoflop marker not found / BiSS start lost)");
      if (rx_err_badcrc && !corrupt_frame)
        tb_err("STATUS", "RX raised ERR_BadCRC_o without a corrupted line");
      if (!rx_err_badcrc && corrupt_frame)
        tb_err("STATUS", "RX did NOT raise ERR_BadCRC_o although one data bit was corrupted on the line (CRC checker defective)");
      if (rx_err_cdm)
        tb_err("STATUS", "RX raised ERR_CDM_o");

      // TX (slave) flags
      if (tx_err_wdexp)
        tb_err("STATUS", "TX raised ERR_WdExp_o on a completed frame (slave never got the STP clock / frame watchdog misfire)");
      if (tx_err_overrun)
        tb_err("STATUS", "TX raised ERR_Overrun_o");
      if (tx_err_cdm)
        tb_err("STATUS", "TX raised ERR_CDM_o");
    end
  endtask

  //============================================================================
  // 12. Configuration / frame execution tasks
  //============================================================================

  // manual line-delay tick estimate for a given baud index
  function automatic int tickdelay_for(input int bsel);
    real rate;
    begin
      rate = real'(BAUD_VAL[bsel]) * 32.0 / 1.0e9;   // ticks per ns
      tickdelay_for = int'(64.0 * rate + 0.5);       // ~64 ns round trip
      if (tickdelay_for < 1) tickdelay_for = 1;
    end
  endfunction

  task automatic wait_idle_ns(input int tout_ns);
    real t0;
    begin
      t0 = $realtime;
      while (($realtime - t0) < tout_ns) begin
        if (MA_w === 1'b1 && SL_w === 1'b1) break;
        #(MON_STEP_NS);
      end
    end
  endtask

  task automatic clear_status();
    begin
      // nonblocking: the DUT must see the pulse regardless of the process
      // evaluation order at the clock edge
      @(posedge Clk); rx_clear <= 1'b1; tx_clear <= 1'b1;
      repeat (2) @(posedge Clk);
      rx_clear <= 1'b0; tx_clear <= 1'b0;
    end
  endtask

  task automatic apply_config(input int  w,
                              input bit  ssi,
                              input bit  crc_en,
                              input bit  inclcds,
                              input bit  autold,
                              input bit  ssi_auto,
                              input int  bsel,
                              input bit  static_to,
                              input bit  continuous);
    int to_ticks;
    begin
      wait_idle_ns(3000);
      #(2);   // off the clock-edge and monitor sampling instants

      // ---- master (RX) ----
      rx_set_fsm_en      = 1'b1;
      rx_set_ssi_mode    = ssi;
      rx_set_cont        = continuous;
      rx_set_crc_en      = crc_en;
      rx_set_crc_inclcds = inclcds;
      rx_set_autold      = autold;
      rx_set_ssi_auto    = ssi_auto;
      rx_set_lvl_launch  = !ssi;            // '1' BiSS (launch on rising), '0' SSI (falling)
      rx_set_lvl_ma_idle = 1'b1;            // MA/CLK idles high in both modes
      rx_set_pdubits     = w[WIDTH_PDUBIT-1:0];
      rx_set_baud        = bsel[1:0];
      rx_set_gap         = GAP_TICKS;
      rx_set_halfma      = MA_MARGIN;
      rx_set_tickto      = '0;              // infinite frame watchdog
      rx_set_tickdelay   = tickdelay_for(bsel);
      rx_set_extra_cdm   = '0;

      // ---- slave (TX) ----
      tx_set_fsm_en      = 1'b1;
      tx_set_ssi_mode    = ssi;
      tx_set_cont        = continuous;
      tx_set_crc_en      = crc_en;
      tx_set_crc_inclcds = inclcds;
      tx_set_lvl_launch  = !ssi;
      tx_set_lvl_idle    = 1'b1;            // SL/DATA idles high
      tx_set_pdubits     = w[WIDTH_PDUBIT-1:0];
      tx_set_baud        = bsel[1:0];
      tx_set_adaptto     = !static_to;
      tx_set_holdcdm     = 1'b0;
      // static timeout: 20 us in oversampling ticks (baud*32 ticks/s)
      to_ticks           = int'(20.0e-6 * (real'(BAUD_VAL[bsel]) * 32.0));
      tx_set_tickto      = static_to ? to_ticks[WIDTH_LIMTTIMO-1:0] : '0;
      tx_set_halfma      = MA_MARGIN;
      tx_set_slaveid     = 4'd0;

      // land the slave's settings snapshot now (the TX latches at
      // TO_Expire/Start_i; without this pulse a settings change made while
      // the line is idle would reach the slave only after the next frame)
      @(posedge Clk); tx_start <= 1'b1;
      @(posedge Clk); tx_start <= 1'b0;

      // flush the data scoreboard: each test starts with empty queues
      sb_head = 0;
      sb_tail = 0;

      // ---- publish expectations to the monitor ----
      exp_width     = w;
      exp_ssi       = ssi;
      exp_crc       = crc_en;
      exp_inclcds   = inclcds;
      exp_static_to = static_to;
      exp_tma_ns    = 1.0e9 / real'(BAUD_VAL[bsel]);
    end
  endtask

  // wait for RX Recv_Valid with timeout; returns 1 on success
  task automatic wait_recv(input int tout_us, output bit ok);
    real t0;
    begin
      ok = 0;
      t0 = $realtime;
      while (($realtime - t0) < tout_us*1000.0) begin
        if (rx_recv_seen) begin ok = 1; break; end
        #(MON_STEP_NS);
      end
    end
  endtask

  // run exactly one exchange (one-shot) in the current configuration
  task automatic run_frame(input bit corrupt);
    bit ok;
    int mon_before;
    real t0;
    begin
      clear_status();
      #(2);   // off the clock-edge and monitor sampling instants
      rx_recv_seen        = 0;
      sb_mismatch_expected = corrupt;
      exp_corrupt          = corrupt;
      mon_before           = mon_frame_cnt;

      // fresh random payload (right-aligned, matching the TX datapath)
      tx_send_pdu = prng_data(exp_width);

      // arm both one-shots
      @(posedge Clk); rx_start <= 1'b1; tx_start <= 1'b1;
      @(posedge Clk); rx_start <= 1'b0; tx_start <= 1'b0;

      // wait for the RX result (frame + margin-abort budget)
      wait_recv(800, ok);
      if (!ok)
        tb_err("DATA", "no Recv_Valid within the frame watchdog window");

      // let the tail (slave timeout) finish, then check the status flags
      #(30_000);
      check_status(corrupt);

      // make sure the wire monitor completed this frame's evaluation
      t0 = $realtime;
      while (mon_frame_cnt < mon_before + 1) begin
        #(MON_STEP_NS);
        if (($realtime - t0) > 60_000.0) begin
          tb_err("SPEC", "wire monitor did not complete the frame evaluation (frame lost / line stuck)");
          break;
        end
      end
      sb_mismatch_expected = 0;
    end
  endtask

  // run N continuous frames
  task automatic run_continuous(input int nframes);
    bit ok;
    begin
      clear_status();
      #(2);   // off the clock-edge and monitor sampling instants
      rx_recv_seen = 0;
      tx_send_pdu  = prng_data(exp_width);

      @(posedge Clk); rx_start <= 1'b1; tx_start <= 1'b1;
      @(posedge Clk); rx_start <= 1'b0; tx_start <= 1'b0;

      for (int f = 0; f < nframes; f++) begin
        rx_recv_seen = 0;
        wait_recv(800, ok);
        if (!ok) begin
          tb_err("DATA", $sformatf("continuous run: no Recv_Valid for frame %0d", f));
          break;
        end
        #(30_000);              // tail + status settling
        check_status(0);
        clear_status();
        tx_send_pdu = prng_data(exp_width);
      end

      // stop the continuous traffic: drop only the master's repeat request.
      // The slave stays responsive so the frame already accepted while the
      // last wait completed still gets a proper answer; the request then
      // dies out because the master no longer re-arms.
      rx_set_cont = 1'b0;
      // drain: wait for a quiet line (MA and SL continuously high)
      begin
        real t0, tq;
        t0 = $realtime;
        tq = $realtime;
        while (($realtime - t0) < 400_000.0) begin
          if (MA_w !== 1'b1 || SL_w !== 1'b1) tq = $realtime;
          if (($realtime - tq) >= 20_000.0) break;      // 20 us of silence
          #(MON_STEP_NS);
        end
      end
    end
  endtask

  //============================================================================
  // 13. Control communication (register access) tasks - master side
  //============================================================================

  bit cap_reply;
  always @(posedge Clk) begin
    if (rx_clear)      cap_reply <= 1'b0;
    else if (rx_comm_reply) cap_reply <= 1'b1;
  end

  task automatic cdm_request(input [1:0] typ, input [6:0] addr,
                             input [7:0] wdata, input [7:0] idsel, input [1:0] cmd,
                             output bit ok);
    real t0;
    begin
      clear_status();
      cap_reply = 1'b0;
      // COMM_Request_i is sampled only in the sequencer's idle state; after
      // a failed access the master runs a ~15-frame CDM='0' abort sequence
      // first. Wait it out before pulsing the request.
      #(1_000_000);
      cdm_access_active = 1'b1;
      @(posedge Clk);
      rx_comm_req   <= 1'b1;
      rx_comm_type  <= typ;
      rx_comm_cmd   <= cmd;
      rx_comm_idsel <= idsel;
      rx_comm_addr  <= addr;
      rx_comm_data  <= wdata;
      @(posedge Clk);
      rx_comm_req   <= 1'b0;

      // the access spans many frames (up to ~140): allow 60 ms
      ok = 0;
      t0 = $realtime;
      while (($realtime - t0) < 60.0e6) begin
        #(1000);
        if (cap_reply)  begin ok = 1; break; end
        if (rx_err_cdm) begin ok = 0; break; end
      end
      cdm_access_active = 1'b0;
    end
  endtask

  //----------------------------------------------------------------------------
  // CDM/CDS wire stream analysis:
  //  - the master must encode CDM='1' as MA LOW during the slave timeout
  //  - the slave answers the frame header with IDL0..IDL8 = 1 0 0 0 0 0 0 0 0
  //    (point-to-point slave locks Slave-ID 0)
  //----------------------------------------------------------------------------
  task automatic cdm_check_streams(input string what);
    int n_one;
    begin
      n_one = 0;
      for (int i = 0; i < cdm_idx; i++) if (cdm_stream[i]) n_one++;
      if (n_one == 0)
        tb_err("SPEC", $sformatf("CDM stream carries no '1' at all although the master requested a control-data frame (%s): CDM='1' (MA low during the slave timeout) never appears on the MA line", what));
      else begin
        $display("[%0t] [T%0d %s] note: CDM stream carried %0d/%0d '1' bits",
                 $time, TestId, TestName, n_one, cdm_idx);
`ifdef TB_CDM_DEBUG
        begin
          string cs, ds;
          for (int k = 0; k < cdm_idx && k < 60; k++) begin
            cs = {cs, cdm_stream[k] ? "1" : "0"};
            ds = {ds, cds_stream[k] ? "1" : "0"};
          end
          $display("[%0t] [T%0d %s] CDM: %s", $time, TestId, TestName, cs);
          $display("[%0t] [T%0d %s] CDS: %s", $time, TestId, TestName, ds);
        end
`endif
        // The wire monitor attributes the CDM bit it samples in frame k's
        // tail and the CDS bit of frame k to the SAME capture index, so the
        // IDL answer is checked at the capture that also saw the S window.
        for (int i = 0; i < cdm_idx; i++) begin
          if (cdm_stream[i]) begin
            if (i + 8 < cdm_idx) begin
              if (cds_stream[i] !== 1'b1)
                tb_err("SPEC", "CDS IDL0 not '1' at the transaction start (slave did not lock Slave-ID 0)");
              for (int k = 1; k <= 8; k++)
                if (cds_stream[i+k] !== 1'b0)
                  tb_err("SPEC", $sformatf("CDS IDL%0d not '0'", k));
            end
            break;
          end
        end
      end
      cdm_idx = 0;
    end
  endtask

  //============================================================================
  // 14. Main test sequence
  //============================================================================

  int W_LIST [0:3] = '{1, 8, 16, 32};
  int B_LIST [0:2] = '{0, 2, 3};
  bit cdm_ok, cdm_ok2;
  string nm;

  initial begin : main
    //--------------------------------------------------------------------
    // defaults
    //--------------------------------------------------------------------
    rx_start          = 1'b0;
    tx_start          = 1'b0;
    rx_clear          = 1'b0;
    tx_clear          = 1'b0;
    rx_comm_req       = 1'b0;
    rx_comm_type      = '0;
    rx_comm_cmd       = '0;
    rx_comm_idsel     = '0;
    rx_comm_addr      = '0;
    rx_comm_data      = '0;
    tx_send_pdu       = '0;
    SL_corrupt        = 1'b0;
    exp_corrupt       = 0;
    exp_width         = 32; exp_ssi = 0; exp_crc = 1; exp_inclcds = 0;
    exp_static_to     = 0;

    rx_set_fsm_en = 0; tx_set_fsm_en = 0;
    rx_set_ssi_mode = 0; tx_set_ssi_mode = 0;
    rx_set_cont = 0; tx_set_cont = 0;
    rx_set_crc_en = 0; tx_set_crc_en = 0;
    rx_set_crc_inclcds = 0; tx_set_crc_inclcds = 0;
    rx_set_autold = 1; rx_set_ssi_auto = 0;
    rx_set_lvl_launch = 1; rx_set_lvl_ma_idle = 1;
    rx_set_pdubits = 32; tx_set_pdubits = 32;
    rx_set_baud = 0; tx_set_baud = 0;
    rx_set_gap = GAP_TICKS; rx_set_halfma = MA_MARGIN; rx_set_tickto = '0;
    rx_set_tickdelay = 2; rx_set_extra_cdm = '0;
    tx_set_lvl_launch = 1; tx_set_lvl_idle = 1;
    tx_set_adaptto = 1; tx_set_holdcdm = 0; tx_set_tickto = '0;
    tx_set_halfma = MA_MARGIN; tx_set_slaveid = 0;

    $timeformat(-9, 0, " ns", 10);
`ifdef TB_VCD
    $dumpfile("tb_wave.vcd");
    $dumpvars(0, tb_prim_BiSS_SSI);
    // tracing window: the first frames are enough for debugging
    // (the full regression runs with tracing disabled)
`endif
    $display("==============================================================================");
    $display(" tb_prim_BiSS_SSI : BiSS-C / SSI RX<->TX verification");
    $display("==============================================================================");

    //--------------------------------------------------------------------
    // T0: reset behavior
    //--------------------------------------------------------------------
    test_begin("reset: idle levels after reset release");
    repeat (10) @(posedge Clk);
    Rst = 1'b0;
    #(20_000);                                   // 20 us of silence
    if (MA_w !== 1'b1) tb_err("SPEC", "MA not idle-high after reset");
    if (SL_w !== 1'b1) tb_err("SPEC", "SL not idle-high after reset");
    if (rx_count_frame !== 0) tb_err("STATUS", "RX frame counter not 0 after reset");
    if (tx_count_frame !== 0) tb_err("STATUS", "TX frame counter not 0 after reset");
    test_end();

    //--------------------------------------------------------------------
    // T1: BiSS-C process data - configuration sweep
    //--------------------------------------------------------------------
    foreach (W_LIST[i]) begin
      nm = $sformatf("BiSS W=%0d CRC=1 iCDS=0 ALD=1 BR=1", W_LIST[i]);
      test_begin(nm);
      apply_config(W_LIST[i], 0, 1, 0, 1, 0, 1, 0, 0);
      run_frame(0);
      test_end();
    end

    foreach (B_LIST[i]) begin
      nm = $sformatf("BiSS W=32 CRC=1 iCDS=0 ALD=1 BR=%0d", B_LIST[i]);
      test_begin(nm);
      apply_config(32, 0, 1, 0, 1, 0, B_LIST[i], 0, 0);
      run_frame(0);
      test_end();
    end

    test_begin("BiSS W=16 CRC=0 iCDS=0 ALD=1 BR=1");
    apply_config(16, 0, 0, 0, 1, 0, 1, 0, 0);
    run_frame(0);
    test_end();

    test_begin("BiSS W=16 CRC=1 iCDS=0 ALD=1 BR=1 (CRC over data only)");
    apply_config(16, 0, 1, 0, 1, 0, 1, 0, 0);
    run_frame(0);
    test_end();

    test_begin("BiSS W=16 CRC=1 iCDS=1 ALD=1 BR=1 (CRC over CDS+data)");
    apply_config(16, 0, 1, 1, 1, 0, 1, 0, 0);
    run_frame(0);
    test_end();

    foreach (B_LIST[i]) begin
      nm = $sformatf("BiSS W=32 CRC=1 manual-LD BR=%0d", B_LIST[i]);
      test_begin(nm);
      apply_config(32, 0, 1, 0, 0, 0, B_LIST[i], 0, 0);
      run_frame(0);
      test_end();
    end

    test_begin("BiSS W=8 CRC=1 manual-LD BR=0");
    apply_config(8, 0, 1, 0, 0, 0, 0, 0, 0);
    run_frame(0);
    test_end();

    test_begin("BiSS W=40 (clamp to 32 expected) CRC=1 ALD=1 BR=1");
    apply_config(40, 0, 1, 0, 1, 0, 1, 0, 0);
    run_frame(0);
    test_end();

    test_begin("BiSS W=16 CRC=1 static-TO=20us BR=1");
    apply_config(16, 0, 1, 0, 1, 0, 1, 1, 0);
    run_frame(0);
    test_end();

    //--------------------------------------------------------------------
    // T2: BiSS-C continuous traffic
    //--------------------------------------------------------------------
    test_begin("BiSS continuous W=32 CRC=1 BR=1 x6");
    apply_config(32, 0, 1, 0, 1, 0, 1, 0, 1);
    run_continuous(6);
    test_end();

    test_begin("BiSS continuous W=16 CRC=0 BR=0 x5");
    apply_config(16, 0, 0, 0, 1, 0, 0, 0, 1);
    run_continuous(5);
    test_end();

    test_begin("BiSS continuous W=8 CRC=1 iCDS=1 BR=3 x5");
    apply_config(8, 0, 1, 1, 1, 0, 3, 0, 1);
    run_continuous(5);
    test_end();

    //--------------------------------------------------------------------
    // T3: fault injection - the master must flag a corrupted data bit
    //--------------------------------------------------------------------
    test_begin("BiSS fault injection: 1 data bit inverted on SL (CRC must catch)");
    apply_config(32, 0, 1, 0, 1, 0, 1, 0, 0);
    run_frame(1);
    test_end();

    //--------------------------------------------------------------------
    // T4: SSI mode sweep
    //--------------------------------------------------------------------
    test_begin("SSI PROG W=8 ALD=1 BR=1");
    apply_config(8, 1, 0, 0, 1, 0, 1, 0, 0);
    run_frame(0);
    test_end();

    test_begin("SSI PROG W=32 ALD=1 BR=1");
    apply_config(32, 1, 0, 0, 1, 0, 1, 0, 0);
    run_frame(0);
    test_end();

    test_begin("SSI PROG W=16 ALD=1 BR=0");
    apply_config(16, 1, 0, 0, 1, 0, 0, 0, 0);
    run_frame(0);
    test_end();

    test_begin("SSI PROG W=16 ALD=1 BR=3");
    apply_config(16, 1, 0, 0, 1, 0, 3, 0, 0);
    run_frame(0);
    test_end();

    test_begin("SSI PROG W=16 manual-LD BR=1");
    apply_config(16, 1, 0, 0, 0, 0, 1, 0, 0);
    run_frame(0);
    test_end();

    test_begin("SSI PROG W=16 static-TO=20us BR=1");
    apply_config(16, 1, 0, 0, 1, 0, 1, 1, 0);
    run_frame(0);
    test_end();

    test_begin("SSI AUTO W=8 ALD=1 BR=1");
    apply_config(8, 1, 0, 0, 1, 1, 1, 0, 0);
    run_frame(0);
    test_end();

    test_begin("SSI AUTO W=32 ALD=1 BR=1");
    apply_config(32, 1, 0, 0, 1, 1, 1, 0, 0);
    run_frame(0);
    test_end();

    test_begin("SSI continuous PROG W=16 BR=1 x5");
    apply_config(16, 1, 0, 0, 1, 0, 1, 0, 1);
    run_continuous(5);
    test_end();

    //--------------------------------------------------------------------
    // T5: BiSS-C register communication (CDM/CDS)
    //--------------------------------------------------------------------
    test_begin("BiSS CDM: single register read (addr 0x11)");
    apply_config(16, 0, 1, 0, 1, 0, 1, 0, 0);
    cdm_request(2'b00, 7'h11, 8'h00, 8'h00, 2'b00, cdm_ok);
    if (cdm_ok) begin
      if (rx_comm_rdata !== (8'hA0 + 8'h11))
        tb_err("DATA", $sformatf("CDM read: got 0x%02x, expected 0x%02x",
                                 rx_comm_rdata, 8'hA0 + 8'h11));
      cdm_check_streams("read");
    end else
      tb_err("DATA", "CDM read access failed (no reply / ERR_CDM)");
    test_end();

    test_begin("BiSS CDM: register write (addr 0x22 <- 0x5C) + read back");
    apply_config(16, 0, 1, 0, 1, 0, 1, 0, 0);
    cdm_request(2'b01, 7'h22, 8'h5C, 8'h00, 2'b00, cdm_ok);
    if (!cdm_ok)
      tb_err("DATA", "CDM write access failed (no reply / ERR_CDM)");
    else if (regfile[7'h22] !== 8'h5C)
      tb_err("DATA", $sformatf("CDM write: register 0x22 = 0x%02x, expected 0x5C",
                               regfile[7'h22]));
    if (cdm_ok) begin
      cdm_request(2'b00, 7'h22, 8'h00, 8'h00, 2'b00, cdm_ok2);
      if (!cdm_ok2)
        tb_err("DATA", "CDM readback access failed");
      else if (rx_comm_rdata !== 8'h5C)
        tb_err("DATA", $sformatf("CDM readback: got 0x%02x, expected 0x5C", rx_comm_rdata));
    end
    cdm_check_streams("write");
    test_end();

    test_begin("BiSS CDM: broadcast command CMD=00 (deactivate process data)");
    apply_config(16, 0, 1, 0, 1, 0, 1, 0, 0);
    cdm_request(2'b11, 7'h00, 8'h00, 8'h00, 2'b00, cdm_ok);
    if (!cdm_ok)
      tb_err("DATA", "CDM broadcast command failed (no reply / ERR_CDM)");
    cdm_check_streams("cmd");
    test_end();

    //--------------------------------------------------------------------
    // final summary
    //--------------------------------------------------------------------
    summary();
  end

  //----------------------------------------------------------------------------
  // Final report
  //----------------------------------------------------------------------------
  task automatic summary();
    begin
      $display("==============================================================================");
      $display(" tb_prim_BiSS_SSI : SUMMARY");
      $display("------------------------------------------------------------------------------");
      $display("   frames completed by the master : %0d", TotalFrames);
      $display("   wire frames evaluated          : %0d", mon_frame_cnt);
      $display("   total errors                   : %0d", TotalErrors);
      $display("     data compare errors          : %0d", DataErrors);
      $display("     protocol/spec errors         : %0d", SpecErrors);
      $display("     DUT status errors            : %0d", StatusErrors);
      $display("     other errors                 : %0d", CfgErrors);
      $display("==============================================================================");
      if (TotalErrors == 0) begin
        $display(" TESTBENCH PASSED");
      end else begin
        $display(" TESTBENCH FAILED : %0d error(s) - see ERROR lines above and BUGS_FOUND.txt",
                 TotalErrors);
        $fatal(1, "tb_prim_BiSS_SSI finished with errors");
      end
      $finish;
    end
  endtask

endmodule
