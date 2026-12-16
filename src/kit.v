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
 * Config bytes: 0x00-0x19 config (208 bits, write-only; bits 61-80 unused,
 * 160-207 = route bank B, D7), 0x1A-0x1C TX stage, 0x1D TX push, 0x1E RX pop.
 *
 * Config fields: [23:0] timer divider (1/256 cycle units), [39:24] timer
 * phase (x256), [41:40]/[43:42] edge modes, [44] sampler majority, [50:45]
 * bit count N, [52:51] bits per shift, [53] MSB first, [59:54] RX word
 * length, [60] shift register is RX, [128:81] route bank A, [136:129] misc:
 * {7 -, 6 sequencer pins drive lane_out, 5 RX IRQ, 4 all lane OE on,
 *  3 TX shift on tick, 2 bit counter counts smx[14], 1 smx[15] restarts timer,
 *  0 timer on}, [207:160] route bank B.
 * Source mux m (smx[m]) picks cand[(3m + sel) % 16], sel = route[3m +: 3];
 * cand[15:0] = {x_in[7:4], pool line, tick, lane_in[3:0], pool RX valid,
 *               sout[0], RX bit, sampled bit, sout[0], pool line}.
 * smx: 0/1 edge inputs, 2 sampler input, 3-9 shift sin[7:1], 10-13 lane_out,
 *      14 bit counter increment, 15 timer restart.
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

  localparam NB = 208;
  wire [NB-1:0] cfg;
  reg  [23:0]   tx_stage;
  cfg_store #(.NB(NB), .AW(5)) u_cfg (.clk(clk), .wr(wr && waddr < 5'd26), .waddr(waddr),
                                      .wdata(wdata), .q(cfg));
  always @(posedge clk)
    if (wr && waddr >= 5'd26 && waddr <= 5'd28) tx_stage[(waddr - 5'd26)*8 +: 8] <= wdata;

  wire [23:0] div0   = cfg[23:0];
  wire [23:0] phase0 = {cfg[39:24], 8'd0};
  wire [1:0]  emode0 = cfg[41:40];
  wire [1:0]  emode1 = cfg[43:42];
  wire        maj    = cfg[44];
  wire [5:0]  bcn    = cfg[50:45];
  wire [1:0]  bps    = cfg[52:51];
  wire        msb    = cfg[53];
  wire [5:0]  len    = cfg[59:54];
  wire        rxdir  = cfg[60];          // shift register used for RX
  reg         bank;
  wire [47:0] route  = bank ? cfg[207:160] : cfg[128:81];   // 16 source muxes x 3, 2 banks
  wire [7:0]  rmisc  = cfg[136:129];

  // actions for this kit, registered (the sequencer is shared and far away)
  reg [31:0] acts;
  reg        mw, mp, stopped;
  reg [3:0]  mport, sp_out, sp_oe;
  reg [31:0] md;
  wire       me = act_kit == ID;
  always @(posedge clk) begin
    if (!rst_n) begin
      acts <= 32'd0; mw <= 1'b0; mp <= 1'b0; stopped <= 1'b0; bank <= 1'b0;
      sp_out <= 4'd0; sp_oe <= 4'd0;
    end else begin
      acts <= me ? act_in : 32'd0;
      mw   <= me & mov_we;
      mp   <= me & mov_pop;
      if (acts[ACT_TMR_STOP]) stopped <= 1'b1;
      else if (acts[ACT_TMR_RESTART]) stopped <= 1'b0;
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

  wire        tick0, edg0, edg1, sbit, sval, bdone;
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
  wire [15:0] cand = {x_in[7:4], p_line, tick0, lane_in, p_rxv, sout[0], rxb, sbit,
                      sout[0], p_line};
  reg  [15:0] smx;
  integer m;
  always @(posedge clk)
    for (m = 0; m < 16; m = m + 1)
      smx[m] <= cand[(m * 3 + route[m*3 +: 3]) % 16];

  blk_baud u_b0 (.clk(clk), .rst_n(rst_n), .en(rmisc[0] & (~stopped | acts[ACT_TMR_RESTART]) & ~p_hold), .restart(acts[ACT_TMR_RESTART] | p_kick | (smx[15] & rmisc[1])),
                 .cfg_div(div0), .cfg_phase(phase0), .tick(tick0));
  blk_edge u_e0 (.clk(clk), .rst_n(rst_n), .din(smx[0]), .cfg_mode(emode0), .edge_o(edg0));
  blk_edge u_e1 (.clk(clk), .rst_n(rst_n), .din(smx[1]), .cfg_mode(emode1), .edge_o(edg1));
  blk_sampler u_s (.clk(clk), .rst_n(rst_n), .din(smx[2]), .tick(tick0), .cfg_maj(maj),
                   .bit_out(sbit), .bit_valid(sval));
  blk_bitcnt u_bc (.clk(clk), .rst_n(rst_n), .clear(acts[ACT_BC_CLEAR]), .inc((rxdir ? rxv : p_txon ? p_adv : sval) | (smx[14] & rmisc[2])),
                   .cfg_n(bcn), .count(bcount), .done(bdone));

  wire txf_pop = acts[ACT_SH_LOAD_TX] & ~txf_empty;
  wire [31:0] aligned;
  blk_shift u_sh (.clk(clk), .rst_n(rst_n), .load(txf_pop | mw_sh | acts[ACT_SH_CLEAR]),
                  .load_data(mw_sh ? md : acts[ACT_SH_CLEAR] ? 32'd0 : txf_dout),
                  .shift(acts[ACT_SH_STEP] | (rxdir ? rxv : p_txon ? p_adv : tick0 & rmisc[3])),
                  .sin({smx[3], smx[4], smx[5], smx[6], smx[7], smx[8], smx[9], rxb}),
                  .cfg_bps(bps), .cfg_msb_first(msb), .cfg_len(len),
                  .sout(sout), .par_out(aligned), .raw(raw));

  blk_fifo #(.WIDTH(32), .AW(FAW)) u_txf (
      .clk(clk), .rst_n(rst_n), .flush(acts[ACT_TX_FLUSH]),
      .push((wr && waddr == 5'd29) | mw_tx), .din(mw_tx ? md : {tx_stage, wdata}),
      .pop(txf_pop), .dout(txf_dout), .empty(txf_empty), .full(txf_full), .level(txf_level));
  blk_fifo #(.WIDTH(32), .AW(FAW)) u_rxf (
      .clk(clk), .rst_n(rst_n), .flush(acts[ACT_RX_FLUSH]),
      .push(bdone | mw_rx | acts[ACT_RX_COMMIT]), .din(mw_rx ? md : aligned),
      .pop((wr && waddr == 5'd30) | mp), .dout(rxf_dout), .empty(rxf_empty), .full(rxf_full), .level(rxf_level));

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
  assign lane_out = rmisc[6] ? sp_out : smx[13:10];
  assign lane_oe  = rmisc[6] ? sp_oe : ({smx[12:11], smx[13], smx[10]} | {4{rmisc[4]}});
  assign to_pool  = {md[15:0], mw && mport == MW_POOL_IN, acts[ACT_CODER_RESET:ACT_CRC_INIT],
                     sval, sbit, smx[2], tick0, sout[0]};
  assign to_x     = {acts[ACT_XTMR1_RESTART], acts[ACT_XSH1_LOAD], acts[ACT_XSH1_STEP], acts[ACT_PAT_ARM],
                     sval, sbit, tick0, smx[15]};
  assign rx_push  = bdone;
  assign irq      = ~rxf_empty & rmisc[5];

  always @(posedge clk) begin
    case (raddr)   // status only: config is write-only (host keeps a shadow)
      5'd20: rdata <= {2'b0, txf_empty, txf_full, rxf_empty, rxf_full, bdone, sval};
      5'd24: rdata <= rxf_dout[7:0];
      5'd25: rdata <= rxf_dout[15:8];
      5'd26: rdata <= rxf_dout[23:16];
      5'd27: rdata <= rxf_dout[31:24];
      5'd28: rdata <= raw[7:0] ^ raw[15:8] ^ raw[23:16] ^ raw[31:24] ^ sout;
      5'd29: rdata <= {bcount, edg0, edg1};
      default: rdata <= {txf_level[FAW:0], rxf_level[FAW:0]};
    endcase
  end

endmodule
