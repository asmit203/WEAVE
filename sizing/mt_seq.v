/*
 * SPDX-License-Identifier: Apache-2.0
 * M2 SIZING PROXY ONLY: shared multithreaded sequencer (barrel core).
 *
 *   T thread contexts (PC + fetch PC 8 bit, R0..R3 x 16, 2 compare flags,
 *   kit binding, 6-bit IMEM base in 16-word steps), one decoder/ALU, one
 *   IMEM (1024x16). The sticky event flags live in the kits (32 per kit);
 *   the thread reads its kit's flags and clears one with WAIT.
 *   Register file: 2 read ports, 1 write port.
 *   An 8-entry slot table picks who uses each cycle: thread 0..5, 6 = HOST
 *   (pending IMEM write), 7 = IDLE. Host writes a shadow table; it is
 *   committed at the table boundary.
 *   Pipeline: S0 fetch address (flop into the macro) -> S1 macro read ->
 *   S2 IR register (the macro's clock-to-q is 7.7 ns slow corner) -> S3
 *   execute + write back. Fetch is pc+1 predicted; a taken jump or a
 *   repeating WAIT redirects the thread and kills its in-flight fetch.
 *
 * Host bytes: 0x00 halt mask, 0x01 step mask, 0x02-0x04 shadow table (8x3),
 * 0x05 commit, 0x06-0x07 kit bind (6x2), 0x08-0x0D bases,
 * 0x18-0x19 IMEM addr, 0x1A data lo, 0x1B data hi + queue write,
 * 0x20 + t: thread t PC readback.
 */
`default_nettype none

module mt_seq #(
    parameter T = 6,
    parameter K = 4
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          wr,
    input  wire [5:0]    waddr,
    input  wire [7:0]    wdata,
    input  wire [5:0]    raddr,
    output reg  [7:0]    rdata,
    // IMEM macro
    output reg           imem_men,
    output reg           imem_wen,
    output reg           imem_ren,
    output reg  [9:0]    imem_addr,
    output reg  [15:0]   imem_din,
    input  wire [15:0]   imem_q,
    // kits
    input  wire [32*K-1:0] kit_flags,
    input  wire [32*K-1:0] kit_mov_a,
    input  wire [32*K-1:0] kit_mov_b,
    output reg  [31:0]   act,
    output reg  [1:0]    act_kit,
    output reg           flag_clr,
    output reg  [4:0]    flag_idx,
    output reg  [31:0]   mov_data,
    output reg           mov_to_fifo,
    output reg           mov_to_shift,
    output reg           cfg_wr,
    output reg  [7:0]    cfg_waddr,
    output reg  [7:0]    cfg_wdata,
    output reg           irq
);

  // ------------------------------------------------------------ host regs
  reg [T-1:0]   halt, step;
  reg [23:0]    tbl, tbl_sh;
  reg           commit;
  reg [15:0]    kit;
  reg [6*T-1:0] base;
  reg [9:0]     h_addr;
  reg [7:0]     h_lo;
  reg [15:0]    h_data;
  reg           h_pend;
  reg [2:0]     cnt;

  // ------------------------------------------------------------ contexts
  reg [8*T-1:0]  pc;       // architectural PC
  reg [8*T-1:0]  fpc;      // fetch PC
  reg [2*T-1:0]  cf;       // compare flags {lt, eq}
  wire [16*4*T-1:0] rf;    // register file, 2R1W, gated clock per register, no reset

  // ------------------------------------------------------------ S0 fetch
  wire [2:0] s0      = tbl[cnt*3 +: 3];
  wire [2:0] tf      = s0 % T;
  wire       s0_thr  = (s0 < T) && (!halt[tf] || step[tf]);
  wire       s0_host = (s0 == 3'd6) || (halt == {T{1'b1}});

  reg        v1, v2, v3;
  reg [2:0]  t1, t2, t3;
  reg [7:0]  p1, p2, p3;
  reg [15:0] ir;
  // S2 -> S3 thread window: the executing thread's R0..R3, kit binding and
  // compare flags, picked by t2 one stage early (keeps the 4T:1 read off the ALU path)
  reg [63:0] win;
  reg [1:0]  kb3;
  reg [1:0]  cf3;

  // ------------------------------------------------------------ S2 execute
  wire [3:0]  op  = ir[15:12];
  wire [1:0]  rd  = ir[11:10];
  wire [1:0]  rs  = ir[9:8];
  wire [7:0]  imm = ir[7:0];
  wire [2:0]  te  = t3 % T;
  wire [15:0] ra  = win[rd*16 +: 16];
  wire [15:0] rb  = win[rs*16 +: 16];
  wire [1:0]  kb  = kb3;
  wire [31:0] fl  = {kit_flags[(kb % K)*32 + 6 +: 26], cf3, kit_flags[(kb % K)*32 +: 4]};
  wire [31:0] ma  = kit_mov_a[(kb % K)*32 +: 32];
  wire [31:0] mb  = kit_mov_b[(kb % K)*32 +: 32];
  wire [16:0] sum = {1'b0, ra} + {1'b0, (op == 4'h7) ? {8'd0, imm} : rb};
  wire [16:0] dif = {1'b0, ra} - {1'b0, rb};
  wire        fhit = fl[ir[4:0]];

  reg take;
  always @(*) begin
    case (ir[11:9])
      3'd0: take = 1'b1;
      3'd1: take = fhit;
      3'd2: take = (rb == 16'd0);
      3'd3: take = (rb != 16'd0);
      3'd4: take = ~fhit;
      3'd5: take = cf3[1];
      default: take = 1'b0;
    endcase
  end

  reg [7:0] npc;
  always @(*) begin
    case (op)
      4'h2: npc = fhit ? p3 + 8'd1 : p3;                  // WAIT repeats until the flag
      4'h3: npc = take ? imm : p3 + 8'd1;
      4'h4: npc = imm + ra[7:0];
      4'h8: npc = (ra == 16'd1) ? p3 + 8'd1 : imm;
      4'hF: npc = p3;
      default: npc = p3 + 8'd1;
    endcase
  end
  wire redirect = v3 && (npc != p3 + 8'd1);

  // single register write port
  reg        we;
  reg [15:0] wv;
  always @(*) begin
    we = v3; wv = sum[15:0];
    case (op)
      4'h5: wv = ir[5] ? ma[15:0] : mb[15:0];
      4'h7: wv = sum[15:0];
      4'h8: wv = ra - 16'd1;
      4'h9: wv = {8'd0, imm};
      default: we = 1'b0;
    endcase
    if (op == 4'h5 && !(ir[5] | ir[4])) we = 1'b0;
  end

  genvar gi;
  generate for (gi = 0; gi < 4*T; gi = gi + 1) begin : g_rf
    wire rwe = v3 && we && (te*4 + rd == gi);
    reg [15:0] q;
`ifdef SIM
    always @(posedge clk) if (rwe) q <= wv;
`else
    wire gclk;
    sg13cmos5l_lgcp_1 u_icg (.GATE(rwe), .CLK(clk), .GCLK(gclk));
    always @(posedge gclk) q <= wv;
`endif
    assign rf[gi*16 +: 16] = q;
  end endgenerate

  wire [2:0]  t2m   = t2 % T;
  wire [63:0] rf_t2 = rf[t2m*64 +: 64];
  wire        byp   = v3 && we && te == t2m;
  wire [63:0] win_n;
  genvar wi;
  generate for (wi = 0; wi < 4; wi = wi + 1) begin : g_win
    assign win_n[wi*16 +: 16] = (byp && rd == wi) ? wv : rf_t2[wi*16 +: 16];
  end endgenerate

  wire [7:0] fp = (redirect && te == tf) ? npc : fpc[tf*8 +: 8];

  always @(posedge clk) begin
    if (!rst_n) begin
      halt <= {T{1'b1}}; step <= {T{1'b0}}; tbl <= 24'o76543210; tbl_sh <= 24'd0; commit <= 1'b0;
      kit <= 16'd0; base <= {6*T{1'b0}}; h_pend <= 1'b0; cnt <= 3'd0;
      v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; t1 <= 3'd0; t2 <= 3'd0; t3 <= 3'd0;
      p1 <= 8'd0; p2 <= 8'd0; p3 <= 8'd0; ir <= 16'd0;
      win <= 64'd0; kb3 <= 2'd0; cf3 <= 2'd0;
      imem_men <= 1'b0; imem_wen <= 1'b0; imem_ren <= 1'b0; imem_addr <= 10'd0; imem_din <= 16'd0;
      act <= 32'd0; act_kit <= 2'd0; flag_clr <= 1'b0; flag_idx <= 5'd0;
      mov_data <= 32'd0; mov_to_fifo <= 1'b0; mov_to_shift <= 1'b0;
      cfg_wr <= 1'b0; cfg_waddr <= 8'd0; cfg_wdata <= 8'd0; irq <= 1'b0;
      pc <= {8*T{1'b0}}; fpc <= {8*T{1'b0}}; cf <= {2*T{1'b0}};
    end else begin
      // ---------------- host
      step <= {T{1'b0}};
      if (wr) case (waddr)
        6'h00: halt <= wdata[T-1:0];
        6'h01: step <= wdata[T-1:0];
        6'h02: tbl_sh[7:0]   <= wdata;
        6'h03: tbl_sh[15:8]  <= wdata;
        6'h04: tbl_sh[23:16] <= wdata;
        6'h05: commit <= 1'b1;
        6'h06: kit[7:0] <= wdata;
        6'h07: kit[15:8] <= wdata;
        6'h18: h_addr[7:0] <= wdata;
        6'h19: h_addr[9:8] <= wdata[1:0];
        6'h1A: h_lo <= wdata;
        6'h1B: begin h_data <= {wdata, h_lo}; h_pend <= 1'b1; end
        default: if (waddr >= 6'h08 && waddr < 6'h08 + T) base[(waddr - 6'h08)*6 +: 6] <= wdata[5:0];
      endcase

      // ---------------- slot table
      cnt <= cnt + 3'd1;
      if (cnt == 3'd7 && commit) begin tbl <= tbl_sh; commit <= 1'b0; end

      // ---------------- S0: drive the macro (all inputs are flops)
      imem_men  <= s0_thr | (s0_host & h_pend);
      imem_ren  <= s0_thr;
      imem_wen  <= ~s0_thr & s0_host & h_pend;
      imem_din  <= h_data;
      imem_addr <= s0_thr ? {base[tf*6 +: 6], 4'd0} + {2'd0, fp} : h_addr;
      if (!s0_thr && s0_host && h_pend) h_pend <= 1'b0;
      if (s0_thr) fpc[tf*8 +: 8] <= fp + 8'd1;

      // ---------------- S1
      v1 <= s0_thr; t1 <= s0; p1 <= fp;

      // ---------------- S2/S3 (kill the in-flight fetches of a redirected thread)
      v2 <= v1 && !(redirect && t1 == t3);
      t2 <= t1; p2 <= p1;
      v3 <= v2 && !(redirect && t2 == t3);
      t3 <= t2; p3 <= p2; ir <= imem_q;
      win <= win_n;
      kb3 <= kit[t2m*2 +: 2];
      cf3 <= (v3 && op == 4'hA && te == t2m) ? {dif[16], dif[15:0] == 16'd0} : cf[t2m*2 +: 2];

      act <= 32'd0; mov_to_fifo <= 1'b0; mov_to_shift <= 1'b0; cfg_wr <= 1'b0; irq <= 1'b0;
      flag_clr <= v3 && op == 4'h2 && fhit;
      flag_idx <= ir[4:0];
      act_kit  <= kb;
      if (v3) begin
        pc[te*8 +: 8] <= npc;
        if (redirect && te != tf) fpc[te*8 +: 8] <= npc;
        case (op)
          4'h1: begin act[ir[4:0]] <= 1'b1; act[ir[9:5]] <= 1'b1; end
          4'h5: begin
            mov_data     <= (ir[7:6] == 2'd0) ? ma : (ir[7:6] == 2'd1) ? mb : {rb, ra};
            mov_to_fifo  <= ir[3];
            mov_to_shift <= ir[2];
          end
          4'h6: begin cfg_wr <= 1'b1; cfg_waddr <= imm; cfg_wdata <= ra[7:0]; end
          4'hA: cf[te*2 +: 2] <= {dif[16], dif[15:0] == 16'd0};
          4'hB: irq <= 1'b1;
          4'hF: halt[te] <= 1'b1;
          default: ;
        endcase
      end
    end
  end

  always @(posedge clk) begin
    if (raddr >= 6'h20 && raddr < 6'h20 + T) rdata <= pc[(raddr - 6'h20)*8 +: 8];
    else if (raddr >= 6'h28 && raddr < 6'h28 + 4*T) rdata <= rf[(raddr - 6'h28)*16 +: 8] ^ rf[(raddr - 6'h28)*16 + 8 +: 8];
    else case (raddr)
      6'h00: rdata <= {{(8-T){1'b0}}, halt};
      6'h02: rdata <= tbl[7:0];
      6'h03: rdata <= tbl[15:8];
      6'h04: rdata <= tbl[23:16];
      6'h06: rdata <= kit[7:0];
      default: rdata <= {cf[7:0]};
    endcase
  end

endmodule
