/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE sequencer: shared multithreaded barrel core decoding the frozen ISA
 * (isa/weave_isa.yaml -> src/weave_isa.vh, architecture.md D14-D20).
 *
 *   T thread contexts (PC + fetch PC 8 bit, R0..R3 x 16, eq/lt flags,
 *   kit binding, 6-bit IMEM base in 16-word steps, host doorbell), one
 *   decoder/ALU, one IMEM (1024x16). Sticky kit event flags (0-15) live in the
 *   kits; live kit flags 16-23 come straight from the kit; signals 24-27, eq/lt,
 *   doorbell and 'one' live here.
 *   Register file: 2 read ports, 1 write port, gated clock per register.
 *   An 8-entry slot table picks who uses each cycle: thread 0..5, 6 = HOST
 *   (pending IMEM write), 7 = IDLE. Host writes a shadow table; it is
 *   committed at the table boundary.
 *   Pipeline: S0 fetch address (flop into the macro) -> S1 macro read ->
 *   S2 IR register + thread window (the thread's R0..R3, kit, flags picked
 *   by t2) -> S3 execute + write back. Fetch is pc+1 predicted; a taken jump
 *   or a repeating WAIT redirects the thread and kills its in-flight fetches.
 *
 * Host registers: isa/weave_cfg.yaml `seq.regs` (single source -> src/weave_cfg.vh).
 * Register debug select {t[2:0], r[1:0]} is captured in a slot where no
 * instruction is in S2 (e.g. the halted thread's own slot).
 */
`default_nettype none

module weave_seq #(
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
    input  wire [24*K-1:0] kit_flags,  // 0-15 sticky (in the kit), 16-23 live
    input  wire [32*K-1:0] kit_rx,     // RX FIFO head
    input  wire [32*K-1:0] kit_sh,     // aligned shift register
    input  wire [32*K-1:0] kit_st,     // {pool result 16, 2'b0, bit count 6, levels 4, pins 4}
    output reg  [31:0]   act,
    output reg  [1:0]    act_kit,
    output reg           flag_clr,
    output reg  [3:0]    flag_idx,
    output reg           mov_we,
    output reg           mov_pop,
    output reg  [3:0]    mov_port,
    output reg  [31:0]   mov_data,
    output reg           pin_we,
    output reg  [11:0]   pin_val,      // {mask, oe, out}
    output reg           bank_we,
    output reg           bank_val,
    output reg           cfg_wr,
    output reg  [1:0]    cfg_tgt,
    output reg  [7:0]    cfg_waddr,
    output reg  [7:0]    cfg_wdata,
    output reg           irq
);

`include "weave_isa.vh"
`include "weave_cfg.vh"

  // ------------------------------------------------------------ host regs
  reg [T-1:0]   halt, step, db;
  reg [23:0]    tbl, tbl_sh;
  reg           commit;
  reg [15:0]    kit;
  reg [6*T-1:0] base;
  reg [9:0]     h_addr;
  reg [7:0]     h_lo;
  reg [15:0]    h_data;
  reg           h_pend;
  reg [2:0]     cnt;
  reg [3:0]     sig;
  reg [7:0]     irqc;
  reg [31:0]    tsc, tsl;
  reg [4:0]     dsel;
  reg [15:0]    dq;

  // ------------------------------------------------------------ contexts
  reg [8*T-1:0]  pc;       // architectural PC
  reg [8*T-1:0]  fpc;      // fetch PC
  reg [2*T-1:0]  cf;       // {lt, eq}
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
  // S2 -> S3 thread window
  reg [63:0] win;
  reg [1:0]  kb3;
  reg [K-1:0] ks3;   // one-hot copy of kb3: readback select without a decode tree
  reg [1:0]  cf3;
  reg        db3;

  // ------------------------------------------------------------ S3 decode
  wire [3:0]  op   = ir[`ISA_F_OP];
  wire [1:0]  rd   = ir[`ISA_F_RD];
  wire [1:0]  rs   = ir[`ISA_F_RS];
  wire [7:0]  imm  = ir[`ISA_F_IMM8];
  wire [3:0]  sub  = ir[`ISA_F_SUB];
  wire [3:0]  fn   = ir[`ISA_F_ALUFN];
  wire [3:0]  sham = ir[`ISA_F_SHAM];
  wire [1:0]  f2   = ir[9:8];               // jcond / jtw / ldm / aluif / ctgt
  wire [3:0]  port = ir[`ISA_F_MPORT];
  wire [2:0]  te   = t3 % T;
  wire [15:0] ra   = win[rd*16 +: 16];
  wire [15:0] rb   = win[rs*16 +: 16];
  wire [31:0] rpair = {win[{rd[1], 1'b1}*16 +: 16], win[{rd[1], 1'b0}*16 +: 16]};
  wire [1:0]  kb   = kb3;
  // Bound-kit readback as an AND-OR mux on the registered one-hot select.
  // Same function as indexing by kb3 % K (setup path kb3 -> MOV -> register file).
  reg  [23:0] kf;
  reg  [31:0] krx, ksh, kst;
  integer ki;
  always @(*) begin
    kf = 24'd0; krx = 32'd0; ksh = 32'd0; kst = 32'd0;
    for (ki = 0; ki < K; ki = ki + 1) begin
      kf  = kf  | ({24{ks3[ki]}} & kit_flags[ki*24 +: 24]);
      krx = krx | ({32{ks3[ki]}} & kit_rx[ki*32 +: 32]);
      ksh = ksh | ({32{ks3[ki]}} & kit_sh[ki*32 +: 32]);
      kst = kst | ({32{ks3[ki]}} & kit_st[ki*32 +: 32]);
    end
  end
  wire [31:0] fl   = {1'b1, db3, cf3[1], cf3[0], sig, kf};
  wire        fa   = fl[ir[`ISA_F_FLAG]];
  wire        fb   = fl[ir[`ISA_F_FLAGB]];

  wire is_sys  = op == OP_SYS;
  wire is_alu  = op == OP_ALU;
  wire is_alui = op == OP_ALUI;

  // WAIT
  wire       pol  = ir[`ISA_F_WPOL];
  wire       ha   = fa == pol;
  wire       whit = ha | (fb == pol);

  // ALU
  wire [15:0] opb  = is_alui ? {8'd0, imm} : rb;
  wire        dosub = (is_alu && (fn == ALU_SUB || fn == ALU_CMP)) || (is_alui && f2 == ALUI_CMPI);
  wire [16:0] as   = dosub ? {1'b0, ra} - {1'b0, opb} : {1'b0, ra} + {1'b0, opb};
  // one rotator for SHL / SHR / ROR: SHL n = rotate right by 16 - n, then mask
  wire [4:0]  amt  = fn == ALU_SHL ? 5'd16 - {1'b0, sham} : {1'b0, sham};
  wire [31:0] rr   = {rb, rb} >> amt;
  reg  [15:0] ar;
  reg         aw, arith;
  integer bi;
  always @(*) begin
    ar = as[15:0]; aw = 1'b1; arith = 1'b0;
    if (is_alui) case (f2)
      ALUI_ADDI: arith = 1'b1;
      ALUI_ANDI: ar = ra & opb;
      ALUI_ORI:  ar = ra | opb;
      default:   begin arith = 1'b1; aw = 1'b0; end
    endcase
    else case (fn)
      ALU_ADD, ALU_SUB: arith = 1'b1;
      ALU_CMP:  begin arith = 1'b1; aw = 1'b0; end
      ALU_AND:  ar = ra & rb;
      ALU_OR:   ar = ra | rb;
      ALU_XOR:  ar = ra ^ rb;
      ALU_MOVR: ar = rb;
      ALU_NOT:  ar = ~rb;
      ALU_SHL:  ar = rr[15:0] & (16'hFFFF << sham);
      ALU_SHR:  ar = rr[15:0] & (16'hFFFF >> sham);
      ALU_ROR:  ar = rr[15:0];
      ALU_REV:  begin ar = 16'd0; for (bi = 0; bi < 8; bi = bi + 1) ar[bi] = rb[7 - bi]; end
      ALU_TST:  begin ar = ra & rb; aw = 1'b0; end
      default:  aw = 1'b0;
    endcase
  end
  wire alu_set = is_alui || (is_alu && fn <= ALU_TST);

  // JMP / JF / JNF / JTAB
  wire [15:0] dec  = ra - 16'd1;
  reg take;
  always @(*) begin
    case (f2)
      JC_ALWAYS: take = 1'b1;
      JC_Z:      take = ra == 16'd0;
      JC_NZ:     take = ra != 16'd0;
      default:   take = dec != 16'd0;
    endcase
  end
  wire [7:0] nxt  = p3 + 8'd1;
  wire [7:0] rel  = nxt + {ir[11], ir[`ISA_F_REL7]};
  wire [7:0] jmsk = f2 == 2'd0 ? 8'h01 : f2 == 2'd1 ? 8'h03 : f2 == 2'd2 ? 8'h0F : 8'hFF;

  reg [7:0] decoded_pc;
  always @(*) begin
    case (op)
      OP_WAIT:   decoded_pc = whit ? nxt : p3;
      OP_JMP:    decoded_pc = take ? imm : nxt;
      OP_JF:     decoded_pc = fa ? rel : nxt;
      OP_JNF:    decoded_pc = fa ? nxt : rel;
      OP_JTAB:   decoded_pc = imm + (ra[7:0] & jmsk);
      OP_RSVD_F: decoded_pc = p3;
      OP_SYS:    decoded_pc = sub == SYS_HALT ? p3 : nxt;
      default:   decoded_pc = nxt;
    endcase
  end

  wire [7:0] npc;
  weave_seq_direct_jump u_direct_jump (
      .op(op), .condition(f2), .target(imm), .decoded(decoded_pc), .npc(npc));
  wire redirect = v3 && (npc != nxt);

  // MOV read value
  reg [15:0] mv;
  always @(*) begin
    case (port)
      MR_RX_LO, MR_RX_POP: mv = krx[15:0];
      MR_RX_HI:   mv = krx[31:16];
      MR_SH_LO:   mv = ksh[15:0];
      MR_SH_HI:   mv = ksh[31:16];
      MR_BCNT:    mv = {10'd0, kst[13:8]};
      MR_POOL_LO: mv = kst[31:16];
      MR_TS_LO:   mv = tsl[15:0];
      MR_TS_HI:   mv = tsl[31:16];
      MR_PINS:    mv = {8'd0, kst[7:0]};
      default:    mv = 16'd0;
    endcase
  end
  wire mov_rd = op == OP_MOV && !ir[`ISA_F_MDIR];

  // single register write port
  reg        we;
  reg [15:0] wv;
  always @(*) begin
    we = 1'b0; wv = ar;
    case (op)
      OP_LDI: begin
        we = 1'b1;
        case (f2)
          LDI_LO:  wv = {8'd0, imm};
          LDI_HI:  wv = {imm, ra[7:0]};
          LDI_SX:  wv = {{8{imm[7]}}, imm};
          default: wv = {imm, 8'hFF};
        endcase
      end
      OP_ALU, OP_ALUI: we = aw;
      OP_JMP: begin we = f2 == JC_DJNZ; wv = dec; end
      OP_MOV: begin we = mov_rd; wv = mv; end
      default: ;
    endcase
    we = we & v3;
  end

  // flag clear: WAIT (wclr, the flag that fired) or SYS CLRF
  wire       wclr  = v3 && op == OP_WAIT && whit && ir[`ISA_F_WCLR];
  wire       sclr  = v3 && is_sys && sub == SYS_CLRF;
  wire [4:0] cidx  = sclr ? imm[4:0] : ha ? ir[`ISA_F_FLAG] : ir[`ISA_F_FLAGB];
  wire       clr   = (wclr | sclr) && FL_CLEARABLE[cidx];

  genvar gi;
  generate for (gi = 0; gi < 4*T; gi = gi + 1) begin : g_rf
    wire rwe = we && (te*4 + rd == gi);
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
  wire [2:0]  t2w   = v2 ? t2m : dsel[4:2];   // host debug read borrows empty S2 slots
  wire [63:0] rf_t2 = rf[t2w*64 +: 64];
  wire        byp   = we && te == t2m;
  wire [63:0] win_n;
  genvar wi;
  generate for (wi = 0; wi < 4; wi = wi + 1) begin : g_win
    assign win_n[wi*16 +: 16] = (byp && rd == wi) ? wv : rf_t2[wi*16 +: 16];
  end endgenerate
  wire       cf_w = v3 && alu_set;
  wire [1:0] cf_n = {arith & as[16], ar == 16'd0};

  wire [7:0] fp = (redirect && te == tf) ? npc : fpc[tf*8 +: 8];
  wire       do_cfg = v3 && op == OP_CFG;

  always @(posedge clk) begin
    if (!rst_n) begin
      halt <= {T{1'b1}}; step <= {T{1'b0}}; db <= {T{1'b0}};
      tbl <= 24'o76543210; tbl_sh <= 24'd0; commit <= 1'b0;
      kit <= 16'd0; base <= {6*T{1'b0}}; h_pend <= 1'b0; cnt <= 3'd0;
      sig <= 4'd0; irqc <= 8'd0; tsc <= 32'd0; tsl <= 32'd0; dsel <= 5'd0;
      v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; t1 <= 3'd0; t2 <= 3'd0; t3 <= 3'd0;
      p1 <= 8'd0; p2 <= 8'd0; p3 <= 8'd0; ir <= 16'd0;
      win <= 64'd0; kb3 <= 2'd0; ks3 <= {{(K-1){1'b0}}, 1'b1}; cf3 <= 2'd0; db3 <= 1'b0;
      imem_men <= 1'b0; imem_wen <= 1'b0; imem_ren <= 1'b0; imem_addr <= 10'd0; imem_din <= 16'd0;
      act <= 32'd0; act_kit <= 2'd0; flag_clr <= 1'b0; flag_idx <= 4'd0;
      mov_we <= 1'b0; mov_pop <= 1'b0; mov_port <= 4'd0; mov_data <= 32'd0;
      pin_we <= 1'b0; pin_val <= 12'd0; bank_we <= 1'b0; bank_val <= 1'b0;
      cfg_wr <= 1'b0; cfg_tgt <= 2'd0; cfg_waddr <= 8'd0; cfg_wdata <= 8'd0; irq <= 1'b0;
      pc <= {8*T{1'b0}}; fpc <= {8*T{1'b0}}; cf <= {2*T{1'b0}};
    end else begin
      tsc <= tsc + 32'd1;
      // ---------------- host
      step <= {T{1'b0}};
      if (wr) case (waddr)
        CF_SEQ_R_HALT_RW:   halt <= wdata[T-1:0];
        CF_SEQ_R_STEP_W:    step <= wdata[T-1:0];
        CF_SEQ_R_TBL_RW:     tbl_sh[7:0]   <= wdata;
        CF_SEQ_R_TBL_RW + 1: tbl_sh[15:8]  <= wdata;
        CF_SEQ_R_TBL_RW + 2: tbl_sh[23:16] <= wdata;
        CF_SEQ_R_COMMIT_W:  commit <= 1'b1;
        CF_SEQ_R_KIT_RW:     kit[7:0] <= wdata;
        CF_SEQ_R_KIT_RW + 1: kit[15:8] <= wdata;
        CF_SEQ_R_DSEL_W:    dsel <= wdata[4:0];
        CF_SEQ_R_IMEM_A_W:     h_addr[7:0] <= wdata;
        CF_SEQ_R_IMEM_A_W + 1: h_addr[9:8] <= wdata[1:0];
        CF_SEQ_R_IMEM_D_W:     h_lo <= wdata;
        CF_SEQ_R_IMEM_D_W + 1: begin h_data <= {wdata, h_lo}; h_pend <= 1'b1; end
        default: if (waddr >= CF_SEQ_R_BASE_W && waddr < CF_SEQ_R_BASE_W + T) base[(waddr - CF_SEQ_R_BASE_W)*6 +: 6] <= wdata[5:0];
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

      // ---------------- S2 (kill the in-flight fetches of a redirected thread)
      v2 <= v1 && !(redirect && t1 == t3);
      t2 <= t1; p2 <= p1;
      v3 <= v2 && !(redirect && t2 == t3);
      t3 <= t2; p3 <= p2; ir <= imem_q;
      win <= win_n;
      if (!v2) dq <= rf_t2[dsel[1:0]*16 +: 16];
      kb3 <= kit[t2m*2 +: 2];
      ks3 <= {{(K-1){1'b0}}, 1'b1} << (kit[t2m*2 +: 2] % K);
      cf3 <= (cf_w && te == t2m) ? cf_n : cf[t2m*2 +: 2];
      db3 <= db[t2m] & ~(clr && cidx == FL_HOST && te == t2m);

      // ---------------- S3 execute
      act <= 32'd0; mov_we <= 1'b0; mov_pop <= 1'b0; pin_we <= 1'b0; bank_we <= 1'b0;
      cfg_wr <= do_cfg; irq <= 1'b0;
      flag_clr <= clr && cidx < 5'd16;
      flag_idx <= cidx[3:0];
      act_kit  <= kb;
      mov_port <= port;
      mov_data <= MOV_WIDE_MASK[port] ? rpair : {16'd0, ra};
      // The inactive sequencer shares a config mux with the host. Keep its
      // payload defined even while the SRAM or register outputs are unknown.
      {cfg_tgt, cfg_waddr, cfg_wdata} <= do_cfg ? {f2, imm, ra[7:0]} : 18'd0;
      pin_val  <= ir[11:0];
      bank_val <= imm[0];
      if (wr && waddr == CF_SEQ_R_DB_W) db <= db | wdata[T-1:0];
      if (clr && cidx[4:2] == 3'd6) sig[cidx[1:0]] <= 1'b0;
      if (clr && cidx == FL_HOST) db[te] <= 1'b0;
      if (v3) begin
        pc[te*8 +: 8] <= npc;
        // Only an actual same-thread fetch has already consumed the redirect.
        if (redirect && !(s0_thr && te == tf)) fpc[te*8 +: 8] <= npc;
        if (alu_set) cf[te*2 +: 2] <= cf_n;
        case (op)
          OP_ACT:  act <= {22'd0, ir[`ISA_F_AMASK]} << (ir[`ISA_F_AGRP] * 10);
          OP_MOV:  begin mov_we <= ir[`ISA_F_MDIR]; mov_pop <= mov_rd && port == MR_RX_POP; end
          OP_SETP: pin_we <= 1'b1;
          OP_RSVD_F: halt[te] <= 1'b1;
          OP_SYS: case (sub)
            SYS_HALT:  halt[te] <= 1'b1;
            SYS_IRQ:   begin irq <= 1'b1; irqc <= imm; end
            SYS_SIG:   sig[imm[1:0]] <= 1'b1;
            SYS_BANK:  bank_we <= 1'b1;
            SYS_TSLAT: tsl <= tsc;
            SYS_WDOG:  act[ACT_WDOG_KICK] <= 1'b1;
            default: ;
          endcase
          default: ;
        endcase
      end
    end
  end

  always @(posedge clk) begin
    if (raddr >= CF_SEQ_R_PC_R && raddr < CF_SEQ_R_PC_R + T) rdata <= pc[(raddr - CF_SEQ_R_PC_R)*8 +: 8];
    else case (raddr)
      CF_SEQ_R_HALT_RW:    rdata <= {{(8-T){1'b0}}, halt};
      CF_SEQ_R_TBL_RW:     rdata <= tbl[7:0];
      CF_SEQ_R_TBL_RW + 1: rdata <= tbl[15:8];
      CF_SEQ_R_TBL_RW + 2: rdata <= tbl[23:16];
      CF_SEQ_R_KIT_RW:     rdata <= kit[7:0];
      CF_SEQ_R_KIT_RW + 1: rdata <= kit[15:8];
      CF_SEQ_R_IRQC_R:     rdata <= irqc;
      CF_SEQ_R_SIGS_R:     rdata <= {db[3:0], sig};
      CF_SEQ_R_DQ_R:       rdata <= dq[7:0];
      CF_SEQ_R_DQ_R + 1:   rdata <= dq[15:8];
      default: rdata <= cf[7:0];
    endcase
  end

endmodule

// Keep an unconditional jump independent of the register operands used by
// conditional jumps and table jumps when the next-PC logic is mapped.
(* keep_hierarchy *) module weave_seq_direct_jump (
    input wire [3:0] op,
    input wire [1:0] condition,
    input wire [7:0] target, decoded,
    output wire [7:0] npc
);
`include "weave_isa.vh"
  assign npc = (op == OP_JMP && condition == JC_ALWAYS) ? target : decoded;
endmodule
