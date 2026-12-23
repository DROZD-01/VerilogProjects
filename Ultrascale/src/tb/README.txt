================================================================================
 BiSS-C / SSI  RX <-> TX  verification package
--------------------------------------------------------------------------------
 UUTs under test:
   * prim_BiSS_SSI_RX  (BiSS-C / SSI master, MA source)   [module name is
     spelled prim_BISS_SSI_RX in the source!]
   * prim_BiSS_SSI_TX  (BiSS-C / SSI slave, SL source)

 Testbench: tb_prim_BiSS_SSI.sv  (Xilinx Vivado xsim, simulation top =
 tb_prim_BiSS_SSI).  A Verilator-compatible open-source flow was used during
 development to produce the attached logs; the testbench itself uses only
 portable SystemVerilog (no SVA).

--------------------------------------------------------------------------------
 CONTENTS
--------------------------------------------------------------------------------
 tb_prim_BiSS_SSI.sv     the testbench (single file, self-contained).
                         REV 3: the wire monitor now attributes each frame's
                         CDM window to that frame (leading-window capture via
                         a dedicated MA falling-edge tracker) - required with
                         the gap-cut CDM windows of the BUG-14 fix; the T21
                         fault-injection window was widened (it closed only
                         ~15 ns after the master's sample point); and the
                         scheduler-dependent constructs were removed (single-
                         process scoreboard, nonblocking DUT-visible pulses,
                         write groups placed off the sampling instants).
                         See PART B items 5-7 of BUGS_FOUND.txt.
 rtl/                    all DUT sources. REV 3: your v2 delivery
                         (NewFiles_v2.zip) with the four fixes of
                         BUGS_FOUND.txt Rev 3 ALREADY APPLIED as a verified
                         reference:
                           BUG-17  prim_BiSS_SSI_DeserRX.sv   (start-bit hunt)
                           BUG-19  prim_BiSS_SSI_DeserRX.sv   (SSI AUTO barrel)
                           BUG-20  prim_BiSS_SSI_TX_Ser.sv    (answer gate)
                           BUG-18  prim_BiSS_SSI_CDMCtrl_GEN.sv (request latch)
                         Diff against your own tree to see the exact changes;
                         every fix is also spelled out with code and placement
                         in BUGS_FOUND.txt.
 vivado/create_project.tcl  creates a Vivado simulation project and adds all
                         files with the correct compile order
 vivado/run_xsim.sh      standalone xvlog/xelab/xsim batch flow
 BUGS_FOUND.txt          REV 3: BUG-01..16 are closed (removed from the list;
                         one cosmetic residual note kept). Open items with
                         verified fixes: BUG-17, BUG-18, BUG-19 (new - the T28/
                         T29 SSI AUTO regression), BUG-20 (new - the T32/T33
                         silent reset-run frames). PART B lists the testbench
                         errata, PART C documents how every failure of
                         log_dump.txt was resolved.
 sim_log_v1_0.txt        v1.0 regression transcript (original delivery)
 sim_log_v2_1.txt        transcript after applying the BUG-13..16 fixes
                         locally: T1..T31 PASS, T32/T33 open
 sim_log_v3_0.txt        REV 3 reference transcript: T1..T33 PASS,
                         228 master frames, 227 wire frames, 0 errors
                         (v2 delivery + the fixes of BUGS_FOUND.txt Rev 3)

--------------------------------------------------------------------------------
 HOW TO RUN (Vivado)
--------------------------------------------------------------------------------
 1) Project flow:
      cd vivado
      vivado -mode batch -source create_project.tcl
    (or source the script inside the Vivado GUI, then click "Run Simulation")
    The project appears as ../biss_ssi_sim; simulation top = tb_prim_BiSS_SSI.

 2) Batch flow without a project:
      cd vivado
      ./run_xsim.sh          (needs settings64.sh sourced first)

 3) Manual:
      xvlog -sv rtl/prim_FractionalTickGen_pkg.sv  (package must come first)
      xvlog -sv rtl/*.sv tb_prim_BiSS_SSI.sv
      xelab -debug typical tb_prim_BiSS_SSI -s tb_sim
      xsim tb_sim -runall

 Runtime: the complete regression needs roughly 11.3 ms of simulated time
 (~1.2 million clock cycles at 100 MHz) and finishes in a few minutes.
 The testbench ends with a summary block and fails with $fatal if any error
 was logged, so the run status is visible in the Vivado console/messages.

 Optional plusargs / defines:
   +define+TB_VCD        dump tb_wave.vcd (full hierarchy; large file)
   +define+TB_MON_DEBUG  print the wire monitor's frame tracking (debugging)
   +define+TB_CDM_DEBUG  print the decoded CDM/CDS bit streams per CDM test

--------------------------------------------------------------------------------
 WHAT THE TESTBENCH DOES
--------------------------------------------------------------------------------
 Both UUTs are instantiated back to back on a 100 MHz clock:
   RX.SS_MA -> TX.SS_MA,   TX.SS_SL -> (fault-injection mux) -> RX.SS_SL
 A slave-side register backend model (128-byte register file) answers the TX
 COMM_* backend port; the master-side COMM_* request port is driven by the
 control-communication tests.

 Test groups (see the log for the individual test IDs T1..T33):
   T1     reset behavior (idle levels MA=SL='1', counters zero)
   T2-17  BiSS-C process data, one-shot frames, full runtime-settings sweep:
          PDU width 1/8/16/32 (+40 clamp test), CRC on/off, CRC coverage
          with/without CDS, automatic + manual line delay, all four MA rates
          (0.5/1/1.5/2 MHz), adaptive + static (20 us) slave timeout
   T18-20 BiSS-C continuous traffic (three configurations)
   T21    fault injection: one data bit inverted on the SL line seen by the
          master - the master must raise ERR_BadCRC_o
   T22-29 SSI mode: programmed and AUTO length mode, all widths/rates,
          manual line delay, static monoflop
   T30    SSI continuous traffic
   T31-33 BiSS-C register communication (CDM/CDS): single read, write +
          read-back, broadcast command; includes wire capture of the
          CDM/CDM bit streams

 Checking layers:
   1. Data scoreboard: every PDU latched by the TX (Send_Latched_o) is
      compared against the RX result (Recv_Valid_o / Recv_PDUBits_o).
   2. Independent wire-level protocol checker (samples the true MA/SL lines):
      BiSS-C per "BiSS C Protocol Description" Rev D2 + AN3 (idle levels,
      LAT/ACK '0'/STR '1'/CDS header, data MSB-first, CRC-6 = poly 0x43,
      seed 0x00, inverted, data-only coverage, STP '0' at the last rising
      edge, timeout-low + SL rising at timeout expiry, adaptive timeout
      1.5*TMA / static 12.5..40 us, tbusy >= 2*TMA, CDM='1' = MA low during
      the slave timeout, MA 80 kHz..10 MHz, next frame only after SL high);
      classic SSI (CLK idle high, MSB with the first clock, W or W+1 clocks,
      DATA low after the LSB, monoflop 10..30 us, next burst after DATA high).
   3. Status supervision: all error flags and counters of both UUTs are
      checked after every frame.
   4. Fault injection for the CRC error detector.

--------------------------------------------------------------------------------
 RESULTS OF THE REFERENCE RUN (sim_log_v3_0.txt)
--------------------------------------------------------------------------------
 With the rtl/ reference sources of this package the complete regression
 PASSES: T1..T33, 228 master frames, 227 wire frames evaluated, 0 errors.
   * BiSS-C process data: correct in every tested configuration and standard-
     compliant on the wire (CRC-6 poly 0x43 / seed 0x00 / inverted).
   * SSI: programmed and AUTO length discovery correct, MSB with the first
     clock, exact burst lengths, monoflop/timeout timing compliant.
   * BiSS-C register communication: read, write + read-back and broadcast
     command all work end-to-end; the CDM='1' window encoding, the IDL0..IDL8
     answer, the start-bit handshake and the data phases are verified on the
     wire.
 Running the testbench against the UNFIXED v2 delivery (log_dump.txt)
 reproduces the failures analyzed in BUGS_FOUND.txt Rev 3 (T28/T29/T32/T33,
 66 errors).

--------------------------------------------------------------------------------
 NOTE FOR OPEN-SOURCE SIMULATOR USERS
--------------------------------------------------------------------------------
 The v2 delivery fixed the declaration-order issue in
 prim_BiSS_SSI_TX_MAGMon.sv (former BUG-11), so the sources in rtl/ now
 compile under Verilator as well; the reference log was produced with
 Verilator 5.032. The known testbench fragility (blocking assignments in the
 scoreboard processes, BUGS_FOUND.txt PART B item 5) is scheduler-dependent
 but not hit by the delivered build.
================================================================================
