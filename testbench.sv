// Code your testbench here
// or browse Examples
`timescale 1ns/1ps
// =============================================================================
// tb_cim.sv  --  vector-replay testbench for cim_macro
//
// Reads vectors.mem (made by gen_cim_test.py), loads the weights of each case,
// streams the input words (MSB first), and checks every result against the
// expected value from the script.  Also checks:
//   * out_valid timing   (1b/1b: 1 cycle after the last input bit, else 3 cycles)
//   * no spurious / missing out_valid pulses
//   * unused outputs (sets that do not exist for this weight width) read 0
//   * weight read-back through the SRAM read port
//   * reset in the middle of a word (directed test at the end)
//
// Put on the testbench side:  tb_cim.sv
// Put on the design side:     cim_*.sv  vectors.mem  tb_params.vh
// Prints "ALL PASS" or "<n> FAILED".
// =============================================================================
`include "tb_params.vh"

module tb_cim;
  localparam ROWS = 64, COLS = 64, OUT_W = 24;
  localparam SB_DEPTH = 64;
  localparam LAT_MULTI = 3, LAT_1B = 1;      // expected latencies (cycles after the last input bit)

  // ---------------------------------------------------------------- DUT
  reg                    clk = 0, rst_n = 0;
  reg  [3:0]             cfg_in_bits = 1, cfg_w_bits = 1;
  reg                    cfg_signed = 0;
  reg                    wr_en = 0;
  reg  [5:0]             wr_row = 0;
  reg  [COLS-1:0]        wr_data = 0;
  reg  [5:0]             rd_row = 0;
  wire [COLS-1:0]        rd_data;
  reg                    in_valid = 0;
  reg  [COLS-1:0]        in_bits = 0;
  reg                    in_sign = 0;
  wire                   out_valid;
  wire [ROWS*OUT_W-1:0]  out_data;

  cim_macro dut (
    .clk(clk), .rst_n(rst_n),
    .cfg_in_bits(cfg_in_bits), .cfg_w_bits(cfg_w_bits), .cfg_signed(cfg_signed),
    .wr_en(wr_en), .wr_row(wr_row), .wr_data(wr_data),
    .rd_row(rd_row), .rd_data(rd_data),
    .in_valid(in_valid), .in_bits(in_bits), .in_sign(in_sign),
    .out_valid(out_valid), .out_data(out_data)
  );

  always #5 clk = ~clk;

  // ---------------------------------------------------------------- vectors
  reg [63:0] vec [0:`NUM_WORDS-1];
  initial $readmemh("vectors.mem", vec);

  // ---------------------------------------------------------------- bookkeeping
  integer errors = 0, checks = 0, cases_done = 0, outputs_checked = 0;
  integer drv_cyc = 0, mon_cyc = 0;

  // scoreboard of results that are still in flight
  integer sb_due   [0:SB_DEPTH-1];
  integer sb_exp   [0:SB_DEPTH-1];     // index in vec[] of the expected words
  integer sb_nsets [0:SB_DEPTH-1];
  integer sb_case  [0:SB_DEPTH-1];
  integer sb_word  [0:SB_DEPTH-1];
  integer sb_cfg   [0:SB_DEPTH-1];     // {M, N, signed}
  integer sb_head = 0, sb_tail = 0, sb_count = 0;

  // simple deterministic random numbers (same on every simulator)
  reg [31:0] rng = 32'h1BADB002;
  function [31:0] rnd;
    input dummy;
    begin
      rng = rng ^ (rng << 13);
      rng = rng ^ (rng >> 17);
      rng = rng ^ (rng << 5);
      rnd = rng;
    end
  endfunction

  task report_error;
    input [8*40-1:0] what;
    input integer    cid;
    input integer    cfg;
    begin
      errors = errors + 1;
      if (errors <= 25)
        $display("FAIL [%0s] case %0d (M=%0d N=%0d signed=%0d) at cycle %0d",
                 what, cid, (cfg >> 8) & 15, (cfg >> 4) & 15, cfg & 1, mon_cyc);
    end
  endtask

  // ---------------------------------------------------------------- output monitor
  integer mk, mi;
  reg [OUT_W-1:0]      mtmp;
  reg signed [63:0]    mgot, mexp;
  always @(negedge clk) begin
    mon_cyc = mon_cyc + 1;
    if (out_valid) begin
      if (sb_count == 0) begin
        report_error("spurious out_valid", -1, 0);
      end else begin
        if (sb_due[sb_head] != mon_cyc) begin
          report_error("out_valid at wrong cycle", sb_case[sb_head], sb_cfg[sb_head]);
          if (errors <= 25) $display("       expected cycle %0d, got %0d", sb_due[sb_head], mon_cyc);
        end
        for (mk = 0; mk < ROWS; mk = mk + 1) begin
          mtmp = out_data[mk*OUT_W +: OUT_W];
          mgot = {{(64-OUT_W){mtmp[OUT_W-1]}}, mtmp};
          if (mk < sb_nsets[sb_head]) begin
            mexp = vec[sb_exp[sb_head] + mk];
            checks = checks + 1;
            if (mgot !== mexp) begin
              report_error("wrong result", sb_case[sb_head], sb_cfg[sb_head]);
              if (errors <= 25) $display("       word %0d set %0d: got %0d expected %0d", sb_word[sb_head], mk, mgot, mexp);
            end
          end else begin
            checks = checks + 1;
            if (mgot !== 64'sd0) begin
              report_error("unused output not 0", sb_case[sb_head], sb_cfg[sb_head]);
              if (errors <= 25) $display("       word %0d set %0d: got %0d expected 0", sb_word[sb_head], mk, mgot);
            end
          end
        end
        outputs_checked = outputs_checked + 1;
        sb_head  = (sb_head + 1) % SB_DEPTH;
        sb_count = sb_count - 1;
      end
    end else if (sb_count > 0 && sb_due[sb_head] <= mon_cyc) begin
      report_error("missing out_valid", sb_case[sb_head], sb_cfg[sb_head]);
      sb_head  = (sb_head + 1) % SB_DEPTH;
      sb_count = sb_count - 1;
    end
  end

  // ---------------------------------------------------------------- driver helpers
  task tick;                       // advance one clock (inputs are changed just after a falling edge)
    begin
      @(negedge clk);
      drv_cyc = drv_cyc + 1;
    end
  endtask

  task idle;                       // idle cycles: in_valid = 0, random garbage on the other inputs
    input integer n;
    integer q;
    begin
      for (q = 0; q < n; q = q + 1) begin
        in_valid = 0;
        in_bits  = {rnd(0), rnd(0)};
        in_sign  = rnd(0) & 1;
        tick;
      end
    end
  endtask

  task wait_drain;                 // all results back, pipeline quiet
    begin
      in_valid = 0;
      while (sb_count != 0) tick;
      idle(4);
    end
  endtask

  integer hM, hN, hS, hK, hG, hID;
  task read_header;
    input integer base;
    reg [63:0] h;
    begin
      h   = vec[base];
      hM  = h[63:56];  hN = h[55:48];  hS = h[47:40];
      hK  = h[39:32];  hG = h[31:24];  hID = h[23:0];
    end
  endtask

  task load_weights;               // write the 64 rows, then read them back
    input integer base;
    integer r;
    begin
      for (r = 0; r < ROWS; r = r + 1) begin
        wr_en = 1; wr_row = r; wr_data = vec[base + 1 + r];
        tick;
      end
      wr_en = 0; wr_data = {rnd(0), rnd(0)};
      for (r = 0; r < ROWS; r = r + 1) begin
        rd_row = r;
        #1;
        checks = checks + 1;
        if (rd_data !== vec[base + 1 + r]) begin
          report_error("weight read-back", hID, (hM << 8) | (hN << 4) | hS);
          if (errors <= 25) $display("       row %0d: got %h expected %h", r, rd_data, vec[base + 1 + r]);
        end
        tick;
      end
    end
  endtask

  task push_result;
    input integer due, expidx, nsets, cid, word, cfg;
    begin
      sb_due[sb_tail]   = due;
      sb_exp[sb_tail]   = expidx;
      sb_nsets[sb_tail] = nsets;
      sb_case[sb_tail]  = cid;
      sb_word[sb_tail]  = word;
      sb_cfg[sb_tail]   = cfg;
      sb_tail  = (sb_tail + 1) % SB_DEPTH;
      sb_count = sb_count + 1;
    end
  endtask

  // drive one input word (M bit-planes, MSB first)
  task drive_word;
    input integer base, w, ep, nsets;     // ep = index of the first expected word of the case
    integer b, lat;
    begin
      lat = (hM == 1 && hN == 1) ? LAT_1B : LAT_MULTI;
      if (hG != 0 && w > 0) idle(rnd(0) % 4);                 // gap between words
      for (b = 0; b < hM; b = b + 1) begin
        if (hG == 2 && b > 0 && (rnd(0) % 3) == 0) idle(1 + rnd(0) % 3);   // gap inside a word
        in_valid = 1;
        in_sign  = (b == 0);
        in_bits  = vec[base + 1 + ROWS + w*hM + b];
        if (b == hM - 1)
          push_result(drv_cyc + lat, ep + w*nsets, nsets, hID, w, (hM << 8) | (hN << 4) | hS);
        tick;
      end
      in_valid = 0;
      in_bits  = {rnd(0), rnd(0)};
      in_sign  = rnd(0) & 1;
    end
  endtask

  integer next_base;
  task run_case;
    input integer base;
    integer w, nsets, ep;
    begin
      read_header(base);
      wait_drain;
      cfg_in_bits = hM; cfg_w_bits = hN; cfg_signed = hS;
      nsets = ROWS / hN;
      ep    = base + 1 + ROWS + hK * hM;
      tick;
      load_weights(base);
      for (w = 0; w < hK; w = w + 1) drive_word(base, w, ep, nsets);
      next_base = ep + hK * nsets;
      cases_done = cases_done + 1;
    end
  endtask

  // ---------------------------------------------------------------- directed: reset in the middle of a word
  task reset_mid_word_test;
    integer b, errs_before, nsets, ep;
    begin
      read_header(0);
      if (hM >= 2) begin
        $display("directed test: reset in the middle of a word (case 0 config M=%0d N=%0d)", hM, hN);
        wait_drain;
        cfg_in_bits = hM; cfg_w_bits = hN; cfg_signed = hS;
        nsets = ROWS / hN;
        ep    = 1 + ROWS + hK * hM;
        tick;
        load_weights(0);
        for (b = 0; b < hM/2; b = b + 1) begin                 // first half of word 0
          in_valid = 1; in_sign = (b == 0); in_bits = vec[1 + ROWS + b];
          tick;
        end
        rst_n = 0; in_valid = 0; tick; tick; tick;             // reset in the middle of the word
        rst_n = 1;
        errs_before = errors;
        idle(8);                                               // no result may appear
        if (errors == errs_before) $display("  no output after the aborted word: OK");
        tick;
        load_weights(0);                                       // reset cleared the array: reload
        drive_word(0, 0, ep, nsets);                           // now a complete word must be correct
        wait_drain;
      end
    end
  endtask

  // ---------------------------------------------------------------- main
  integer base;
  initial begin
    $display("tb_cim: %0d cases, %0d vector words", `NUM_CASES, `NUM_WORDS);
    repeat (3) tick;              // tick (not a bare @) so driver and monitor cycle counts stay aligned
    rst_n = 1;
    tick; tick;
    base = 0;
    while (cases_done < `NUM_CASES) begin
      run_case(base);
      base = next_base;
      if (cases_done % 64 == 0) $display("  ... %0d / %0d cases done, errors so far %0d", cases_done, `NUM_CASES, errors);
    end
    wait_drain;
    reset_mid_word_test;
    wait_drain;
    $display("----------------------------------------------------------------");
    $display("cases run: %0d   results checked: %0d   individual checks: %0d", cases_done, outputs_checked, checks);
    if (errors == 0) $display("ALL PASS");
    else             $display("%0d FAILED", errors);
    $finish;
  end

  // ---------------------------------------------------------------- watchdog
  initial begin
    #(`TB_TIMEOUT_CYCLES * 10);
    $display("TIMEOUT: testbench stuck (errors so far: %0d)", errors);
    $finish;
  end
endmodule