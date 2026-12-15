// ISA smoke test for the mt_seq proxy (iverilog -DSIM). Runs the program from
// tb_mt_seq_gen.py under three slot tables: default (threads 8 cycles apart),
// T0/T1 alternating (same thread every 2 cycles: kill + bypass paths) and
// T0 only (back-to-back).
`timescale 1ns/1ps
`default_nettype none
module tb_mt_seq;
  reg clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  reg wr = 0; reg [5:0] waddr = 0; reg [7:0] wdata = 0;
  wire [7:0] rdata;
  wire men, wen, ren; wire [9:0] addr; wire [15:0] din; reg [15:0] q;
  reg [15:0] mem [0:1023];
  always @(posedge clk) if (men) begin if (wen) mem[addr] <= din; else if (ren) q <= mem[addr]; end

  wire [31:0] act, mov_data; wire [1:0] act_kit, cfg_tgt; wire [3:0] flag_idx, mov_port;
  wire flag_clr, mov_we, mov_pop, pin_we, bank_we, bank_val, cfg_wr, irq;
  wire [11:0] pin_val; wire [7:0] cfg_waddr, cfg_wdata;
  mt_seq #(.T(6), .K(4)) u (
      .clk(clk), .rst_n(rst_n), .wr(wr), .waddr(waddr), .wdata(wdata), .raddr(6'd0), .rdata(rdata),
      .imem_men(men), .imem_wen(wen), .imem_ren(ren), .imem_addr(addr), .imem_din(din), .imem_q(q),
      .kit_flags(96'd0), .kit_rx(128'd0), .kit_sh(128'd0), .kit_st(128'd0),
      .act(act), .act_kit(act_kit), .flag_clr(flag_clr), .flag_idx(flag_idx),
      .mov_we(mov_we), .mov_pop(mov_pop), .mov_port(mov_port), .mov_data(mov_data),
      .pin_we(pin_we), .pin_val(pin_val), .bank_we(bank_we), .bank_val(bank_val),
      .cfg_wr(cfg_wr), .cfg_tgt(cfg_tgt), .cfg_waddr(cfg_waddr), .cfg_wdata(cfg_wdata), .irq(irq));

  task hw(input [5:0] a, input [7:0] d);
    begin @(negedge clk); wr = 1; waddr = a; wdata = d; @(negedge clk); wr = 0; end
  endtask
  task load(input [9:0] a, input [15:0] w);
    begin hw(6'h18, a[7:0]); hw(6'h19, {6'd0, a[9:8]}); hw(6'h1A, w[7:0]); hw(6'h1B, w[15:8]);
          repeat (10) @(posedge clk); end
  endtask

  function [15:0] R(input integer t, input integer r);
    case (t * 4 + r)
      0: R = u.g_rf[0].q;  1: R = u.g_rf[1].q;  2: R = u.g_rf[2].q;  3: R = u.g_rf[3].q;
      4: R = u.g_rf[4].q;  5: R = u.g_rf[5].q;  6: R = u.g_rf[6].q;  7: R = u.g_rf[7].q;
      default: R = 16'hxxxx;
    endcase
  endfunction

  integer errs = 0;
  task chk(input integer t, input integer r, input [15:0] exp);
    if (R(t, r) !== exp) begin
      $display("  FAIL T%0d R%0d = %h, expected %h", t, r, R(t, r), exp); errs = errs + 1;
    end
  endtask

  task run(input [23:0] tbl, input both, input [8*12-1:0] name);
    begin
      rst_n = 0; repeat (4) @(posedge clk); rst_n = 1; repeat (2) @(posedge clk);
      u.g_rf[0].q = 16'hDEAD; u.g_rf[1].q = 16'hDEAD; u.g_rf[2].q = 16'hDEAD; u.g_rf[3].q = 16'hDEAD;
      u.g_rf[4].q = 16'hDEAD; u.g_rf[5].q = 16'hDEAD; u.g_rf[6].q = 16'hDEAD; u.g_rf[7].q = 16'hDEAD;
      `include "tb_mt_seq_prog.vh"
      hw(6'h09, 8'd1);                          // thread 1 base = 16
      hw(6'h02, tbl[7:0]); hw(6'h03, tbl[15:8]); hw(6'h04, tbl[23:16]); hw(6'h05, 8'd1);
      repeat (10) @(posedge clk);
      hw(6'h00, both ? 8'h3C : 8'h3E);          // run T0 (and T1)
      repeat (600) @(posedge clk);
      $display("%0s: halt=%b sig=%b", name, u.halt, u.sig);
      chk(0, 0, 16'h0000); chk(0, 1, 16'd15); chk(0, 2, 16'h1234); chk(0, 3, 16'h0123);
      if (u.halt[0] !== 1'b1) begin $display("  FAIL T0 not halted"); errs = errs + 1; end
      if (both) begin
        chk(1, 0, 16'h0007); chk(1, 1, 16'h0070); chk(1, 2, 16'h0042); chk(1, 3, 16'h7007);
        hw(6'h10, 8'h07); repeat (20) @(posedge clk);   // host debug read of T1 R3
        if (u.dq !== 16'h7007) begin $display("  FAIL debug read = %h", u.dq); errs = errs + 1; end
        if (u.sig[0] !== 1'b0) begin $display("  FAIL sig0 not cleared by WAIT"); errs = errs + 1; end
        if (u.halt[1] !== 1'b1) begin $display("  FAIL T1 not halted"); errs = errs + 1; end
      end
    end
  endtask

  integer i;
  initial begin
    for (i = 0; i < 1024; i = i + 1) mem[i] = 16'hFFFF;   // erased IMEM halts
    run(24'o76543210, 1, "default");
    run(24'o10101010, 1, "alternating");
    run(24'o00000000, 0, "T0 only");
    if (errs == 0) $display("PASS"); else $display("FAILED: %0d", errs);
    $finish;
  end
endmodule
