/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE line-coder pool (architecture.md D2, D21): CRC, bit stuffer, NRZI,
 * biphase, pulse codec, fault injector (+ a second one), symbol LUT.
 *
 * Every unit has an owner kit and an enable. An enabled unit joins its
 * owner's coder chain at a fixed position, so one kit can use any subset:
 *
 *   TX: kit shift -> CRC -> stuffer -> NRZI | biphase | pulse -> FI -> FI2 -> pin
 *   RX: pin -> kit sampler | biphase | pulse -> NRZI -> destuffer -> CRC -> kit shift
 *
 * The TX chain is paced by one "take" strobe per bit (`adv` to the kit, which
 * shifts on it): the kit timer tick, or the biphase / pulse coder's own take
 * when one of them is in the chain; the stuffer holds the take while it
 * inserts a stuff bit. Pool actions (ISA 10-19) come from the owner kit.
 * MOV pool_in (16 bit) from a kit: data[15:14] = 0 pulse symbol data[1:0],
 * 1 LUT index data[4:0], 2 result select data[1:0] (0 CRC lo, 1 CRC hi,
 * 2 pulse {lvl, valid, width}, 3 LUT), 3 biphase violation (preamble).
 * Not supported: stuffer and biphase in one chain (biphase takes bits
 * before the stuffer output updates).
 *
 * Kit -> pool, 32 bits per kit: [0] TX bit (shift sout[0]), [1] timer tick,
 *   [2] RX line, [3] sampled bit, [4] sample valid, [14:5] actions 10-19,
 *   [15] MOV pool_in strobe, [31:16] MOV data.
 * Pool -> kit, 32 bits per kit: [0] TX line, [1] take (shift), [2] TX chain
 *   on, [3] RX bit, [4] RX valid, [5] RX chain on, [6] timer hold, [7] timer
 *   kick, [14:8] events {code_err, fi_done, pulse_rx, pulse_done, stuff_err,
 *   crc_bad, crc_ok}, [15] TX FIFO duplicate request, [31:16] result.
 *
 * Config fields and page registers (unit config, FI seed load, LUT table,
 * FI2 config): isa/weave_cfg.yaml (single source -> src/weave_cfg.vh).
 */
`default_nettype none

module weave_pool #(
    parameter L        = 4,
    parameter WITH_LUT = 1,
    parameter FI2      = 1
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          wr,
    input  wire [6:0]    waddr,
    input  wire [7:0]    wdata,
    input  wire [6:0]    raddr,
    output reg  [7:0]    rdata,
    input  wire [32*L-1:0] from_kits,
    output wire [32*L-1:0] to_kits
);

`include "weave_cfg.vh"

  localparam NB = CF_POOL_NB;
  wire [NB-1:0] cfg;
  cfg_store #(.NB(NB), .AW(7)) u_cfg (.clk(clk), .wr(wr && waddr < CF_POOL_NBYTES), .waddr(waddr),
                                      .wdata(wdata), .q(cfg));

  // ------------------------------------------------------------ field map (isa/weave_cfg.yaml)
  wire [5:0]    crc_w     = cfg[CF_POOL_CRC_W_LSB +: CF_POOL_CRC_W_W];
  wire [31:0]   crc_poly  = cfg[CF_POOL_CRC_POLY_LSB +: CF_POOL_CRC_POLY_W];
  wire [31:0]   crc_init  = cfg[CF_POOL_CRC_INIT_LSB +: CF_POOL_CRC_INIT_W];
  wire [31:0]   crc_xo    = cfg[CF_POOL_CRC_XO_LSB +: CF_POOL_CRC_XO_W];
  wire [31:0]   crc_chk   = cfg[CF_POOL_CRC_CHK_LSB +: CF_POOL_CRC_CHK_W];
  wire          crc_ref   = cfg[CF_POOL_CRC_REF_LSB];
  wire [1:0]    nz_cfg    = cfg[CF_POOL_NZ_CFG_LSB +: CF_POOL_NZ_CFG_W];
  wire [1:0]    bp_mode   = cfg[CF_POOL_BP_MODE_LSB +: CF_POOL_BP_MODE_W];
  wire          bp_pol    = cfg[CF_POOL_BP_POL_LSB];
  wire [7:0]    bp_vpat   = cfg[CF_POOL_BP_VPAT_LSB +: CF_POOL_BP_VPAT_W];
  wire          bp_idle   = cfg[CF_POOL_BP_IDLE_LSB];
  wire          st_rx     = cfg[CF_POOL_ST_RX_LSB];
  wire [3:0]    st_n      = cfg[CF_POOL_ST_N_LSB +: CF_POOL_ST_N_W];
  wire          st_val    = cfg[CF_POOL_ST_VAL_LSB];
  wire          st_any    = cfg[CF_POOL_ST_ANY_LSB];
  wire [159:0]  pc_seg    = cfg[CF_POOL_PC_SEG_LSB +: CF_POOL_PC_SEG_W];
  wire [2:0]    pc_misc   = cfg[CF_POOL_PC_MISC_LSB +: CF_POOL_PC_MISC_W];
  wire [9:0]    pc_thr0   = cfg[CF_POOL_PC_THR0_LSB +: CF_POOL_PC_THR0_W];
  wire [9:0]    pc_thr1   = cfg[CF_POOL_PC_THR1_LSB +: CF_POOL_PC_THR1_W];
  wire [9:0]    pc_thr2   = cfg[CF_POOL_PC_THR2_LSB +: CF_POOL_PC_THR2_W];
  wire [9:0]    pc_min    = cfg[CF_POOL_PC_MIN_LSB +: CF_POOL_PC_MIN_W];
  wire [9:0]    pc_max    = cfg[CF_POOL_PC_MAX_LSB +: CF_POOL_PC_MAX_W];
  wire [9:0]    pc_idle   = cfg[CF_POOL_PC_IDLE_LSB +: CF_POOL_PC_IDLE_W];
  wire [2:0]    fi_type   = cfg[CF_POOL_FI_TYPE_LSB +: CF_POOL_FI_TYPE_W];
  wire [7:0]    fi_pos    = cfg[CF_POOL_FI_POS_LSB +: CF_POOL_FI_POS_W];
  wire [7:0]    fi_mag    = cfg[CF_POOL_FI_MAG_LSB +: CF_POOL_FI_MAG_W];
  wire [7:0]    fi_len    = cfg[CF_POOL_FI_LEN_LSB +: CF_POOL_FI_LEN_W];
  wire [3:0]    fi_rep    = cfg[CF_POOL_FI_REP_LSB +: CF_POOL_FI_REP_W];
  wire          fi_rand   = cfg[CF_POOL_FI_RAND_LSB];
  wire [7:0]    fi_rmask  = cfg[CF_POOL_FI_RMASK_LSB +: CF_POOL_FI_RMASK_W];
  wire [15:0]   fi_seed   = cfg[CF_POOL_FI_SEED_LSB +: CF_POOL_FI_SEED_W];
  wire          fi_idle   = cfg[CF_POOL_FI_IDLE_LSB];
  wire          fi_byp    = cfg[CF_POOL_FI_BYP_LSB];
  wire          lut_rev   = cfg[CF_POOL_LUT_REV_LSB];
  wire [7:0]    lut_mask  = cfg[CF_POOL_LUT_MASK_LSB +: CF_POOL_LUT_MASK_W];
  wire [1:0]    crc_o     = cfg[CF_POOL_CRC_O_LSB +: CF_POOL_CRC_O_W];
  wire          crc_en    = cfg[CF_POOL_CRC_EN_LSB];
  wire          crc_rx    = cfg[CF_POOL_CRC_RX_LSB];
  wire [1:0]    st_o      = cfg[CF_POOL_ST_O_LSB +: CF_POOL_ST_O_W];
  wire          st_en     = cfg[CF_POOL_ST_EN_LSB];
  wire [1:0]    nz_o      = cfg[CF_POOL_NZ_O_LSB +: CF_POOL_NZ_O_W];
  wire          nz_en     = cfg[CF_POOL_NZ_EN_LSB];
  wire          nz_rx     = cfg[CF_POOL_NZ_RX_LSB];
  wire [1:0]    bp_o      = cfg[CF_POOL_BP_O_LSB +: CF_POOL_BP_O_W];
  wire          bp_en     = cfg[CF_POOL_BP_EN_LSB];
  wire          bp_rx     = cfg[CF_POOL_BP_RX_LSB];
  wire [1:0]    pc_o      = cfg[CF_POOL_PC_O_LSB +: CF_POOL_PC_O_W];
  wire          pc_tx     = cfg[CF_POOL_PC_TX_LSB];
  wire          pc_rxc    = cfg[CF_POOL_PC_RXC_LSB];
  wire [1:0]    fi_o      = cfg[CF_POOL_FI_O_LSB +: CF_POOL_FI_O_W];
  wire          fi_en     = cfg[CF_POOL_FI_EN_LSB];
  wire [1:0]    lt_o      = cfg[CF_POOL_LT_O_LSB +: CF_POOL_LT_O_W];
  wire         seed_ld = wr && waddr == CF_POOL_R_FI_SEED_LOAD_W;

  // ------------------------------------------------------------ kit buses
  wire [L-1:0] k_txb, k_tick, k_rxl, k_rxb, k_rxv, k_mw;
  wire [10*L-1:0] k_act;
  wire [16*L-1:0] k_md;
  genvar g;
  generate for (g = 0; g < L; g = g + 1) begin : g_in
    assign k_txb[g]  = from_kits[g*32 + 0];
    assign k_tick[g] = from_kits[g*32 + 1];
    assign k_rxl[g]  = from_kits[g*32 + 2];
    assign k_rxb[g]  = from_kits[g*32 + 3];
    assign k_rxv[g]  = from_kits[g*32 + 4];
    assign k_act[g*10 +: 10] = from_kits[g*32 + 5 +: 10];
    assign k_mw[g]   = from_kits[g*32 + 15];
    assign k_md[g*16 +: 16] = from_kits[g*32 + 16 +: 16];
  end endgenerate

  // action a (ISA 10 + a) of kit o
  function act_of(input [10*L-1:0] v, input [1:0] o, input integer a);
    act_of = v[(o % L) * 10 + a];
  endfunction
  localparam A_CRC_INIT = 0, A_CRC_OUT = 1, A_CRC_CHECK = 2, A_STUFF_ON = 3, A_STUFF_OFF = 4,
             A_PULSE_START = 5, A_PULSE_STOP = 6, A_FI_ARM = 7, A_FI_FIRE = 8, A_CODER_RESET = 9;

  // chain membership
  wire crc_tx_in = crc_en & ~crc_rx, crc_rx_in = crc_en & crc_rx;
  wire st_tx_in  = st_en  & ~st_rx,  st_rx_in  = st_en  & st_rx;
  wire nz_tx_in  = nz_en  & ~nz_rx,  nz_rx_in  = nz_en  & nz_rx;
  wire bp_tx_in  = bp_en  & ~bp_rx,  bp_rx_in  = bp_en  & bp_rx;

  // ------------------------------------------------------------ TX pacing
  wire bp_need, pc_rdy, st_stall;
  reg  pc_run, st_on;
  wire bp_take = k_tick[bp_o % L] & bp_need;          // biphase: half strobe at a bit start
  wire pc_take = pc_run & pc_rdy;                     // pulse: next symbol when idle
  reg  [L-1:0] bt, stall;
  integer k;
  always @(*) begin
    for (k = 0; k < L; k = k + 1) begin
      bt[k]    = (bp_tx_in && bp_o == k) ? bp_take :
                 (pc_tx    && pc_o == k) ? pc_take : k_tick[k];
      stall[k] = st_tx_in && st_o == k && st_on && st_stall;
    end
  end
  wire [L-1:0] adv = bt & ~stall;

  // ------------------------------------------------------------ CRC
  reg  crc_mode;                                      // TX: shifting the CRC out
  wire crc_act_init  = act_of(k_act, crc_o, A_CRC_INIT) | act_of(k_act, crc_o, A_CODER_RESET);
  wire [31:0] crc, crc_out;
  wire        crc_bit, crc_ok;
  wire        r3_bit, r3_v;                           // RX stream after the destuffer
  always @(posedge clk)
    if (!rst_n || crc_act_init) crc_mode <= 1'b0;
    else if (act_of(k_act, crc_o, A_CRC_OUT)) crc_mode <= 1'b1;
  wire crc_in  = crc_tx_in ? k_txb[crc_o % L] : r3_bit;
  wire crc_val = crc_tx_in ? adv[crc_o % L] & ~crc_mode : crc_rx_in & r3_v;
  blk_crc u_crcb (.clk(clk), .rst_n(rst_n), .clear(crc_act_init), .bit_in(crc_in), .bit_valid(crc_val),
                  .shift_out(crc_tx_in & crc_mode & adv[crc_o % L]), .cfg_width(crc_w), .cfg_poly(crc_poly),
                  .cfg_init(crc_init), .cfg_xorout(crc_xo), .cfg_check(crc_chk), .cfg_refout(crc_ref),
                  .crc(crc), .crc_out(crc_out), .bit_out(crc_bit), .crc_ok(crc_ok));
  reg ev_crc_ok, ev_crc_bad;
  always @(posedge clk) begin
    ev_crc_ok  <= crc_en & act_of(k_act, crc_o, A_CRC_CHECK) & crc_ok;
    ev_crc_bad <= crc_en & act_of(k_act, crc_o, A_CRC_CHECK) & ~crc_ok;
  end

  // stream 1 (TX, per kit): kit bit, or the CRC while it is shifted out
  reg [L-1:0] s1;
  always @(*)
    for (k = 0; k < L; k = k + 1)
      s1[k] = (crc_tx_in && crc_o == k && crc_mode) ? crc_bit : k_txb[k];

  // ------------------------------------------------------------ stuffer
  // stuffing window: stuff_on .. stuff_off (TX and RX)
  wire st_clr = act_of(k_act, st_o, A_CODER_RESET);
  always @(posedge clk)
    if (!rst_n || st_clr || act_of(k_act, st_o, A_STUFF_OFF)) st_on <= 1'b0;
    else if (act_of(k_act, st_o, A_STUFF_ON)) st_on <= 1'b1;
  wire st_bit, st_v, st_err, fi_inh, f2_inh, f2_en;
  wire [1:0] f2_o;
  wire r2_bit, r2_v;                                  // RX stream after NRZI
  blk_stuff u_st (.clk(clk), .rst_n(rst_n), .clear(st_clr | ~st_on),
                  .bit_in(st_rx ? r2_bit : s1[st_o % L]),
                  .bit_valid(st_rx ? r2_v : bt[st_o % L]),
                  .inhibit((fi_inh & fi_en & (fi_o == st_o)) | (f2_inh & f2_en & (f2_o == st_o))),
                  .cfg_rx(st_rx), .cfg_n(st_n),
                  .cfg_val(st_val), .cfg_any(st_any),
                  .bit_out(st_bit), .out_valid(st_v), .stall(st_stall), .stuff_err(st_err));

  // stream 2 (TX, per kit): after the stuffer, with its valid
  reg [L-1:0] s2, s2v;
  reg [L-1:0] bt_d;
  always @(posedge clk) bt_d <= bt;
  always @(*)
    for (k = 0; k < L; k = k + 1)
      if (st_tx_in && st_o == k && st_on) begin s2[k] = st_bit; s2v[k] = st_v; end
      else begin s2[k] = s1[k]; s2v[k] = bt[k]; end

  // ------------------------------------------------------------ RX source
  wire bp_bit, bp_v, bp_cv, bp_lvl;
  wire [1:0] pc_sym;
  wire       pc_rv;
  // RX source of kit k: biphase decoder, pulse decoder or the kit sampler
  reg [L-1:0] rs_bit, rs_v;
  always @(*)
    for (k = 0; k < L; k = k + 1)
      if (bp_rx_in && bp_o == k)  begin rs_bit[k] = bp_bit;    rs_v[k] = bp_v;  end
      else if (pc_rxc && pc_o == k) begin rs_bit[k] = pc_sym[0]; rs_v[k] = pc_rv; end
      else begin rs_bit[k] = k_rxb[k]; rs_v[k] = k_rxv[k]; end

  // ------------------------------------------------------------ NRZI
  wire nz_lvl, nz_bit, nz_v;
  blk_nrzi u_nz (.clk(clk), .rst_n(rst_n), .clear(act_of(k_act, nz_o, A_CODER_RESET)),
                 .bit_in(nz_rx ? rs_bit[nz_o % L] : s2[nz_o % L]),
                 .bit_valid(nz_en & (nz_rx ? rs_v[nz_o % L] : s2v[nz_o % L])),
                 .cfg_toggle_on(nz_cfg[0]), .cfg_idle(nz_cfg[1]), .level(nz_lvl), .bit_out(nz_bit),
                 .out_valid(nz_v));

  // RX streams for the CRC / kit, per kit
  reg [L-1:0] r2b, r2vv, r3b, r3vv;
  always @(*)
    for (k = 0; k < L; k = k + 1) begin
      if (nz_rx_in && nz_o == k) begin r2b[k] = nz_bit; r2vv[k] = nz_v; end
      else begin r2b[k] = rs_bit[k]; r2vv[k] = rs_v[k]; end
      if (st_rx_in && st_o == k && st_on) begin r3b[k] = st_bit; r3vv[k] = st_v; end
      else begin r3b[k] = r2b[k]; r3vv[k] = r2vv[k]; end
    end
  assign r2_bit = r2b[st_o % L];
  assign r2_v   = r2vv[st_o % L];
  assign r3_bit = r3b[crc_o % L];
  assign r3_v   = r3vv[crc_o % L];

  // ------------------------------------------------------------ biphase
  wire bp_hc, bp_hv;
  reg  bp_vreq;
  blk_biphase u_bp (.clk(clk), .rst_n(rst_n), .clear(act_of(k_act, bp_o, A_CODER_RESET)),
                    .half(k_tick[bp_o % L] & bp_en), .bit_in(s1[bp_o % L]), .viol(bp_vreq),
                    .level(bp_lvl), .need_bit(bp_need), .line_in(k_rxb[bp_o % L]),
                    .bit_out(bp_bit), .out_valid(bp_v), .code_viol(bp_cv), .hc_out(bp_hc), .hc_valid(bp_hv),
                    .cfg_mode(bp_mode), .cfg_pol(bp_pol), .cfg_vpat(bp_vpat), .cfg_idle(bp_idle));

  // ------------------------------------------------------------ pulse codec
  wire       pc_done, pc_lvl, pc_err, pc_idle_o, pc_wl, pc_wv;
  wire [9:0] pc_w;
  wire       pc_mw  = k_mw[pc_o % L] && k_md[(pc_o % L)*16 + 14 +: 2] == 2'd0;
  wire       pc_clr = act_of(k_act, pc_o, A_CODER_RESET);
  always @(posedge clk)
    if (!rst_n || pc_clr || act_of(k_act, pc_o, A_PULSE_STOP)) pc_run <= 1'b0;
    else if (act_of(k_act, pc_o, A_PULSE_START)) pc_run <= pc_tx;
  blk_pulse u_pc (.clk(clk), .rst_n(rst_n), .clear(pc_clr), .tick(k_tick[pc_o % L]),
                  .sym_in(pc_take ? {1'b0, k_txb[pc_o % L]} : k_md[(pc_o % L)*16 +: 2]),
                  .sym_valid(pc_take | pc_mw), .ready(pc_rdy), .sym_done(pc_done), .level(pc_lvl),
                  .line_in(k_rxl[pc_o % L]), .sym_out(pc_sym), .rx_valid(pc_rv), .pulse_err(pc_err),
                  .idle(pc_idle_o), .width(pc_w), .width_lvl(pc_wl), .width_valid(pc_wv),
                  .cfg_seg(pc_seg), .cfg_symw(pc_misc[0]), .cfg_idle(pc_misc[1]), .cfg_cls_lvl(pc_misc[2]),
                  .cfg_thr0(pc_thr0), .cfg_thr1(pc_thr1), .cfg_thr2(pc_thr2),
                  .cfg_min(pc_min), .cfg_max(pc_max), .cfg_idle_t(pc_idle));

  // coder line per kit (before the fault injectors)
  reg [L-1:0] cl;
  always @(*)
    for (k = 0; k < L; k = k + 1)
      if (nz_tx_in && nz_o == k)      cl[k] = nz_lvl;
      else if (bp_tx_in && bp_o == k) cl[k] = bp_lvl;
      else if (pc_tx && pc_o == k)    cl[k] = pc_lvl;
      else                            cl[k] = s2[k];

  // ------------------------------------------------------------ fault injectors
  wire fi_line, fi_hold, fi_kick, fi_dup, fi_act, fi_done;
  blk_fault u_fi (.clk(clk), .rst_n(rst_n), .arm(fi_en & act_of(k_act, fi_o, A_FI_ARM)),
                  .trig(fi_en & act_of(k_act, fi_o, A_FI_FIRE)), .bit_tick(bt[fi_o % L]),
                  .line_in(cl[fi_o % L]), .line_out(fi_line), .tmr_hold(fi_hold), .tmr_kick(fi_kick),
                  .stuff_inh(fi_inh), .dup(fi_dup), .active(fi_act), .fault_done(fi_done),
                  .cfg_type(fi_type), .cfg_pos(fi_pos), .cfg_mag(fi_mag), .cfg_len(fi_len),
                  .cfg_repeat(fi_rep), .cfg_rand(fi_rand), .cfg_rmask(fi_rmask), .cfg_seed(fi_seed),
                  .cfg_seed_load(seed_ld), .cfg_idle(fi_idle), .cfg_bypass(fi_byp));
  reg [L-1:0] l1;
  always @(*)
    for (k = 0; k < L; k = k + 1) l1[k] = (fi_en && fi_o == k) ? fi_line : cl[k];

  wire       f2_line, f2_hold, f2_kick, f2_dup, f2_done;
  generate if (FI2) begin : g_fi2
    wire [63:0] c2;
    cfg_store #(.NB(CF_FI2_NB), .AW(3)) u_cfg2 (.clk(clk), .wr(wr && (waddr >> 3) == (CF_POOL_R_FI2_W >> 3)), .waddr(waddr[2:0]),
                                         .wdata(wdata), .q(c2));
    assign f2_o  = c2[CF_FI2_OWNER_LSB +: CF_FI2_OWNER_W];
    assign f2_en = c2[CF_FI2_EN_LSB];
    wire f_act;
    blk_fault u_fi2 (.clk(clk), .rst_n(rst_n), .arm(f2_en & act_of(k_act, f2_o, A_FI_ARM)),
                     .trig(f2_en & act_of(k_act, f2_o, A_FI_FIRE)), .bit_tick(bt[f2_o % L]),
                     .line_in(l1[f2_o % L]), .line_out(f2_line), .tmr_hold(f2_hold), .tmr_kick(f2_kick),
                     .stuff_inh(f2_inh), .dup(f2_dup), .active(f_act), .fault_done(f2_done),
                     .cfg_type(c2[CF_FI2_TYPE_LSB +: CF_FI2_TYPE_W]), .cfg_pos(c2[CF_FI2_POS_LSB +: CF_FI2_POS_W]),
                     .cfg_mag(c2[CF_FI2_MAG_LSB +: CF_FI2_MAG_W]), .cfg_len(c2[CF_FI2_LEN_LSB +: CF_FI2_LEN_W]),
                     .cfg_repeat(c2[CF_FI2_REP_LSB +: CF_FI2_REP_W]), .cfg_rand(c2[CF_FI2_RAND_LSB]),
                     .cfg_rmask(c2[CF_FI2_RMASK_LSB +: CF_FI2_RMASK_W]), .cfg_seed(c2[CF_FI2_SEED_LSB +: CF_FI2_SEED_W]),
                     .cfg_seed_load(wr && waddr == CF_POOL_R_FI2_W + 7), .cfg_idle(c2[CF_FI2_IDLE_LSB]),
                     .cfg_bypass(c2[CF_FI2_BYP_LSB]));
    wire _unused_f2 = &{f_act, c2[61:59], 1'b0};
  end else begin : g_nofi2
    assign f2_line = 1'b0; assign f2_hold = 1'b0; assign f2_kick = 1'b0; assign f2_done = 1'b0;
    assign f2_inh = 1'b0; assign f2_dup = 1'b0;
    assign f2_o = 2'd0; assign f2_en = 1'b0;
  end endgenerate

  // ------------------------------------------------------------ symbol LUT
  wire [7:0] lt_out;
  wire       lt_v, lt_miss;
  wire       lt_mw = k_mw[lt_o % L] && k_md[(lt_o % L)*16 + 14 +: 2] == 2'd1;
  generate if (WITH_LUT) begin : g_lut
    blk_lut u_lt_i (.clk(clk), .rst_n(rst_n), .wr(wr && (waddr >> 5) == (CF_POOL_R_LUT_W >> 5)), .waddr(waddr[4:0]),
                    .wdata(wdata), .in(k_md[(lt_o % L)*16 +: 5]), .valid(lt_mw), .cfg_miss7(lut_rev),
                    .cfg_mask(lut_mask), .out(lt_out), .out_valid(lt_v), .lut_miss(lt_miss));
  end else begin : g_nolut
    assign lt_out = 8'd0; assign lt_v = 1'b0; assign lt_miss = 1'b0;
  end endgenerate

  // biphase violation request (MOV pool_in target 3 from the biphase owner)
  always @(posedge clk)
    bp_vreq <= k_mw[bp_o % L] && k_md[(bp_o % L)*16 + 14 +: 2] == 2'd3;

  // ------------------------------------------------------------ per-kit results
  reg [1:0] rsel [0:L-1];
  integer j;
  always @(posedge clk)
    for (j = 0; j < L; j = j + 1)
      if (!rst_n) rsel[j] <= 2'd0;
      else if (k_mw[j] && k_md[j*16 + 14 +: 2] == 2'd2) rsel[j] <= k_md[j*16 +: 2];

  generate for (g = 0; g < L; g = g + 1) begin : g_out
    wire own_crc = crc_en && crc_o == g;
    wire own_st  = st_en  && st_o  == g;
    wire own_bp  = bp_en  && bp_o  == g;
    wire own_pc  = (pc_tx || pc_rxc) && pc_o == g;
    wire own_fi  = fi_en  && fi_o  == g;
    wire own_f2  = f2_en  && f2_o  == g;
    wire own_lt  = lt_o == g;
    wire txon = (crc_tx_in && crc_o == g) || (st_tx_in && st_o == g) || (nz_tx_in && nz_o == g) ||
                (bp_tx_in && bp_o == g) || (pc_tx && pc_o == g) || own_fi || own_f2;
    wire rxon = (crc_rx_in && crc_o == g) || (st_rx_in && st_o == g) || (nz_rx_in && nz_o == g) ||
                (bp_rx_in && bp_o == g) || (pc_rxc && pc_o == g);
    wire line = own_f2 ? f2_line : l1[g];
    wire [6:0] ev = {(own_bp & bp_cv) | (own_pc & pc_err) | (own_lt & lt_miss),
                     (own_fi & fi_done) | (own_f2 & f2_done),
                     own_pc & pc_rv, own_pc & pc_done, own_st & st_err,
                     own_crc & ev_crc_bad, own_crc & ev_crc_ok};
    reg [15:0] res;
    always @(*)
      case (rsel[g])
        2'd0: res = crc_out[15:0];
        2'd1: res = crc_out[31:16];
        2'd2: res = {pc_wl, pc_wv, 4'd0, pc_w};
        default: res = {lt_v, 7'd0, lt_out};
      endcase
    assign to_kits[g*32 +: 32] = {res, (own_fi & fi_dup) | (own_f2 & f2_dup), ev,
        (own_fi & fi_kick) | (own_f2 & f2_kick), (own_fi & fi_hold) | (own_f2 & f2_hold),
        rxon, r3vv[g], r3b[g], txon, adv[g], line};
  end endgenerate

  // ------------------------------------------------------------ status readback
  always @(posedge clk) begin
    case (raddr[3:0])
      4'h0: rdata <= crc_out[7:0];
      4'h1: rdata <= crc_out[15:8];
      4'h2: rdata <= crc_out[23:16];
      4'h3: rdata <= crc_out[31:24] ^ crc[31:24];
      4'h4: rdata <= pc_w[7:0];
      4'h5: rdata <= {pc_wl, pc_wv, 4'd0, pc_w[9:8]};
      4'h6: rdata <= lt_out;
      default: rdata <= {st_bit, nz_bit, bp_bit, fi_line, pc_lvl, bp_lvl, nz_lvl, crc_ok};
    endcase
  end

  wire _unused = &{bp_hc, bp_hv, fi_act, pc_idle_o, s2v, bt_d, cfg[NB-1:NB-2], 1'b0};

endmodule
