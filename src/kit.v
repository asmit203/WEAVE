/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE protocol kit (architecture.md D15). A kit is what a protocol needs at minimum: 1 timer, 2 edge detectors,
 * sampler, bit counter, 1 shift register (with the right-align barrel),
 * TX + RX FIFO (2 x 32), 16 registered 8:1 source muxes. A second timer,
 * a second shift register and the pattern matcher come from the extras pool
 * (x_in / to_x); line coders from the line-coder pool (pool_in / to_pool).
 * The sequencer is shared (weave_seq): actions arrive with act_kit.
 *
 * Actions, flags and MOV ports follow the frozen ISA (src/weave_isa.vh).
 * Config fields, page registers, source-mux candidates and roles:
 * isa/weave_cfg.yaml (single source; tools/gen_cfg.py -> src/weave_cfg.vh).
 * Config is write-only and has no reset. Source mux m (smx[m]) picks
 * cand[(3m + sel) % 16], sel = route[3m +: 3] (bank A, or B after SYS BANK 1).
 * With a pool TX chain on, the shift register and bit counter advance on the
 * pool's take strobe; with an RX chain on, they take the decoded RX bits (D21).
 */
`default_nettype none

module weave_kit #(
    parameter ID  = 0,
    parameter FAW = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        wr,
    input  wire [4:0]  waddr,
    input  wire [7:0]  wdata,
    input  wire [4:0]  raddr,
    output reg  [7:0]  rdata,
    // shared sequencer
    input  wire [31:0] act_in,
    input  wire [1:0]  act_kit,
    input  wire [31:0] mov_data,
    input  wire        mov_we,
    input  wire        mov_pop,
    input  wire [3:0]  mov_port,
    input  wire        pin_we,
    input  wire [11:0] pin_val,
    input  wire        bank_we,
    input  wire        bank_val,
    input  wire        flag_clr,
    input  wire [3:0]  flag_idx,
    output wire [23:0] flags,
    output wire [31:0] mov_a,     // RX FIFO head
    output wire [31:0] mov_b,     // aligned shift register
    output wire [31:0] mov_c,     // status word (MOV bcnt / pins / pool)
    // pins / pools
    input  wire [3:0]  lane_in,
    input  wire [31:0] pool_in,   // pool -> kit (pool.v header)
    input  wire [7:0]  x_in,
    output wire [3:0]  lane_out,
    output wire [3:0]  lane_oe,
    output wire [31:0] to_pool,   // kit -> pool
    output wire [7:0]  to_x,
    output wire        rx_push,
    output wire        irq
);

`include "weave_isa.vh"
`include "weave_cfg.vh"

  localparam NB = CF_KIT_NB;               // field map: isa/weave_cfg.yaml
  wire [NB-1:0] cfg;
  reg  [23:0]   tx_stage;
  cfg_store #(.NB(NB), .AW(5)) u_cfg (.clk(clk), .wr(wr && waddr < CF_KIT_NBYTES), .waddr(waddr),
                                      .wdata(wdata), .q(cfg));
  always @(posedge clk)
    if (wr && waddr >= CF_KIT_R_TX_STAGE_W && waddr <= CF_KIT_R_TX_STAGE_W + 2)
      tx_stage[(waddr - CF_KIT_R_TX_STAGE_W)*8 +: 8] <= wdata;

  wire [23:0] div0   = cfg[CF_KIT_DIV_LSB +: CF_KIT_DIV_W];
  wire [23:0] phase0 = {cfg[CF_KIT_PHASE_LSB +: CF_KIT_PHASE_W], 8'd0};
  wire [1:0]  emode0 = cfg[CF_KIT_EMODE0_LSB +: CF_KIT_EMODE0_W];
  wire [1:0]  emode1 = cfg[CF_KIT_EMODE1_LSB +: CF_KIT_EMODE1_W];
  wire        maj    = cfg[CF_KIT_MAJ_LSB];
  wire [5:0]  bcn    = cfg[CF_KIT_BCN_LSB +: CF_KIT_BCN_W];
  wire [1:0]  bps    = cfg[CF_KIT_BPS_LSB +: CF_KIT_BPS_W];
  wire        msb    = cfg[CF_KIT_MSB_LSB];
  wire [5:0]  len    = cfg[CF_KIT_LEN_LSB +: CF_KIT_LEN_W];
  wire        rxdir  = cfg[CF_KIT_RXDIR_LSB];   // shift register used for RX
  reg         bank;
  wire [47:0] route  = bank ? cfg[CF_KIT_ROUTE_B_LSB +: CF_KIT_ROUTE_B_W]     // 16 source muxes x 3, 2 banks
                            : cfg[CF_KIT_ROUTE_A_LSB +: CF_KIT_ROUTE_A_W];
  wire [7:0]  rmisc  = cfg[CF_KIT_MISC_LSB +: CF_KIT_MISC_W];
  wire        tick0, edg0, edg1, sbit, sval, bdone;
  reg         stopped;
  wire        efr     = rmisc[CF_KIT_MISC_EDGE_FRAME];   // edge frame (see the timer below)
  wire        e_start = efr & stopped & edg0;

  // actions for this kit, registered (the sequencer is shared and far away)
  reg [31:0] acts;
  reg        mw, mp;
  reg [3:0]  mport, sp_out, sp_oe;
  reg [31:0] md;
  wire       me = act_kit == ID;
  always @(posedge clk) begin
    if (!rst_n) begin
      acts <= 32'd0; mw <= 1'b0; mp <= 1'b0; stopped <= efr; bank <= 1'b0;   // edge frame: armed
      sp_out <= 4'd0; sp_oe <= 4'd0;
    end else begin
      acts <= me ? act_in : 32'd0;
      mw   <= me & mov_we;
      mp   <= me & mov_pop;
      if (acts[ACT_TMR_STOP] | (efr & bdone)) stopped <= 1'b1;
      else if (acts[ACT_TMR_RESTART] | e_start) stopped <= 1'b0;
      if (me && bank_we) bank <= bank_val;
      if (me && pin_we) begin
        sp_oe  <= (sp_oe  & ~pin_val[11:8]) | (pin_val[7:4] & pin_val[11:8]);
        sp_out <= (sp_out & ~pin_val[11:8]) | (pin_val[3:0] & pin_val[11:8]);
      end
    end
    md <= mov_data; mport <= mov_port;
  end
  wire mw_tx = mw && mport == MW_TX_PUSH;
  wire mw_sh = mw && mport == MW_SH_LOAD;
  wire mw_rx = mw && mport == MW_RX_PUSH;

  wire [5:0]  bcount;
  wire [7:0]  sout;
  wire [31:0] raw;
  wire [31:0] txf_dout, rxf_dout;
  wire        txf_empty, txf_full, rxf_empty, rxf_full;
  wire [FAW:0] txf_level, rxf_level;

  // line-coder pool (D21)
  wire        p_line = pool_in[0], p_adv = pool_in[1], p_txon = pool_in[2];
  wire        p_rxb  = pool_in[3], p_rxv = pool_in[4], p_rxon = pool_in[5];
  wire        p_hold = pool_in[6], p_kick = pool_in[7];
  wire [6:0]  p_ev   = pool_in[14:8];
  wire [15:0] p_res  = pool_in[31:16];
  wire        rxb    = p_rxon ? p_rxb : sbit;     // RX bit stream into the shift register
  wire        rxv    = p_rxon ? p_rxv : sval;

  // lane_in at 6-9: reachable by both edge inputs (smx0: 0-7, smx1: 3-10)
  // and the sampler (smx2: 6-13)
  wire [15:0] cand = `CF_KIT_CAND;           // order: kit.candidates in isa/weave_cfg.yaml
  reg  [15:0] smx;
  integer m;
  always @(posedge clk)
    for (m = 0; m < 16; m = m + 1)
      smx[m] <= cand[(m * 3 + route[m*3 +: 3]) % 16];

  // Edge frame (misc edge_frame): while the timer is stopped, edge 0 restarts it
  // (start bit; fixed latency, no sequencer in the loop) and bdone stops it again.
  blk_baud u_b0 (.clk(clk), .rst_n(rst_n), .en(rmisc[CF_KIT_MISC_TMR_ON] & (~stopped | acts[ACT_TMR_RESTART] | e_start) & ~p_hold),
                 .restart(acts[ACT_TMR_RESTART] | e_start | p_kick | (smx[15] & rmisc[CF_KIT_MISC_SMX15_RESTART])),
                 .cfg_div(div0), .cfg_phase(phase0), .tick(tick0));
  blk_edge u_e0 (.clk(clk), .rst_n(rst_n), .din(smx[0]), .cfg_mode(emode0), .edge_o(edg0));
  blk_edge u_e1 (.clk(clk), .rst_n(rst_n), .din(smx[1]), .cfg_mode(emode1), .edge_o(edg1));
  blk_sampler u_s (.clk(clk), .rst_n(rst_n), .din(smx[2]), .tick(tick0), .cfg_maj(maj),
                   .bit_out(sbit), .bit_valid(sval));
  blk_bitcnt u_bc (.clk(clk), .rst_n(rst_n), .clear(acts[ACT_BC_CLEAR]), .inc((rxdir ? rxv : p_txon ? p_adv : sval) | (smx[14] & rmisc[CF_KIT_MISC_BC_SMX14])),
                   .cfg_n(bcn), .count(bcount), .done(bdone));

  wire txf_pop = acts[ACT_SH_LOAD_TX] & ~txf_empty;
  wire [31:0] aligned;
  blk_shift u_sh (.clk(clk), .rst_n(rst_n), .load(txf_pop | mw_sh | acts[ACT_SH_CLEAR]),
                  .load_data(mw_sh ? md : acts[ACT_SH_CLEAR] ? 32'd0 : txf_dout),
                  .shift(acts[ACT_SH_STEP] | (rxdir ? rxv : p_txon ? p_adv : tick0 & rmisc[CF_KIT_MISC_TX_SHIFT_TICK])),
                  .sin({smx[3], smx[4], smx[5], smx[6], smx[7], smx[8], smx[9], rxb}),
                  .cfg_bps(bps), .cfg_msb_first(msb), .cfg_len(len),
                  .sout(sout), .par_out(aligned), .raw(raw));

  blk_fifo #(.WIDTH(32), .AW(FAW)) u_txf (
      .clk(clk), .rst_n(rst_n), .flush(acts[ACT_TX_FLUSH]),
      .push((wr && waddr == CF_KIT_R_TX_PUSH_W) | mw_tx), .din(mw_tx ? md : {tx_stage, wdata}),
      .pop(txf_pop), .dout(txf_dout), .empty(txf_empty), .full(txf_full), .level(txf_level));
  blk_fifo #(.WIDTH(32), .AW(FAW)) u_rxf (
      .clk(clk), .rst_n(rst_n), .flush(acts[ACT_RX_FLUSH]),
      .push(bdone | mw_rx | acts[ACT_RX_COMMIT]), .din(mw_rx ? md : aligned),
      .pop((wr && waddr == CF_KIT_R_RX_POP_W) | mp), .dout(rxf_dout), .empty(rxf_empty), .full(rxf_full), .level(rxf_level));

  // ISA flags 0-15: sticky events (cleared by the bound thread), 16-23: live levels
  wire [15:0] events = {p_ev[6], x_in[2:0], p_ev[5:0], x_in[3], bdone, sval, edg1, edg0, tick0};
  reg  [15:0] sticky;
  always @(posedge clk)
    if (!rst_n) sticky <= 16'd0;
    else sticky <= (sticky | events) & ~((16'd1 << flag_idx) & {16{flag_clr && me}});  // AND, not a
                                         // shifted enable: an X index with no clear stays a no-op in sim
  assign flags = {lane_in, rxf_full, rxf_empty, txf_full, txf_empty, sticky};

  assign mov_a    = rxf_dout;
  assign mov_b    = aligned;
  assign mov_c    = {p_res, 2'b00, bcount, txf_level[FAW:0], rxf_level[FAW:0], lane_in};
  assign lane_out = rmisc[CF_KIT_MISC_SEQ_PINS] ? sp_out : smx[13:10];
  assign lane_oe  = rmisc[CF_KIT_MISC_SEQ_PINS] ? sp_oe : ({smx[12:11], smx[13], smx[10]} | {4{rmisc[CF_KIT_MISC_OE_ALL]}});
  assign to_pool  = {md[15:0], mw && mport == MW_POOL_IN, acts[ACT_CODER_RESET:ACT_CRC_INIT],
                     sval, sbit, smx[2], tick0, sout[0]};
  assign to_x     = {acts[ACT_XTMR1_RESTART], acts[ACT_XSH1_LOAD], acts[ACT_XSH1_STEP], acts[ACT_PAT_ARM],
                     sval, sbit, tick0, smx[15]};
  assign rx_push  = bdone;
  assign irq      = ~rxf_empty & rmisc[CF_KIT_MISC_RX_IRQ];

  always @(posedge clk) begin
    case (raddr)   // status only: config is write-only (host keeps a shadow)
      CF_KIT_R_STATUS_R:      rdata <= {2'b0, txf_empty, txf_full, rxf_empty, rxf_full, bdone, sval};
      CF_KIT_R_RX_WORD_R:     rdata <= rxf_dout[7:0];
      CF_KIT_R_RX_WORD_R + 1: rdata <= rxf_dout[15:8];
      CF_KIT_R_RX_WORD_R + 2: rdata <= rxf_dout[23:16];
      CF_KIT_R_RX_WORD_R + 3: rdata <= rxf_dout[31:24];
      CF_KIT_R_SH_CHECK_R:    rdata <= raw[7:0] ^ raw[15:8] ^ raw[23:16] ^ raw[31:24] ^ sout;
      CF_KIT_R_BCOUNT_R:      rdata <= {bcount, edg0, edg1};
      default: rdata <= {txf_level[FAW:0], rxf_level[FAW:0]};
    endcase
  end

endmodule
