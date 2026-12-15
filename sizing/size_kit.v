/*
 * SPDX-License-Identifier: Apache-2.0
 * M2 SIZING PROXY: one protocol kit for the shared-sequencer option.
 * A kit is what a protocol needs at minimum: 1 timer, 2 edge detectors,
 * sampler, bit counter, 1 shift register (with the right-align barrel),
 * TX + RX FIFO (2 x 32), 16 registered 8:1 source muxes. A second timer,
 * a second shift register and the pattern matcher come from the extras pool
 * (x_in / to_x); line coders from the line-coder pool (pool_in / to_pool).
 * The sequencer is shared (mt_seq): actions arrive with act_kit.
 *
 * Config bytes: 0x00-0x13 config (160 bits), 0x14-0x16 TX stage,
 * 0x17 TX push, 0x18 RX pop.
 */
`default_nettype none

module size_kit #(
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
    input  wire        mov_to_fifo,
    input  wire        mov_to_shift,
    input  wire        flag_clr,
    input  wire [4:0]  flag_idx,
    output reg  [31:0] flags,
    output wire [31:0] mov_a,
    output wire [31:0] mov_b,
    // pins / pools
    input  wire [3:0]  lane_in,
    input  wire [7:0]  pool_in,
    input  wire [7:0]  x_in,
    output wire [3:0]  lane_out,
    output wire [3:0]  lane_oe,
    output wire [7:0]  to_pool,
    output wire [7:0]  to_x,
    output wire        rx_push,
    output wire        irq
);

  localparam NB = 160;
  wire [NB-1:0] cfg;
  reg  [23:0]   tx_stage;
  cfg_store #(.NB(NB), .AW(5)) u_cfg (.clk(clk), .wr(wr && waddr < 5'd20), .waddr(waddr),
                                      .wdata(wdata), .q(cfg));
  always @(posedge clk)
    if (wr && waddr >= 5'd20 && waddr <= 5'd22) tx_stage[(waddr - 5'd20)*8 +: 8] <= wdata;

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
  wire [19:0] evmask = cfg[80:61];
  wire [47:0] route  = cfg[128:81];      // 16 source muxes x 3
  wire [7:0]  rmisc  = cfg[136:129];

  // actions for this kit, registered (the sequencer is shared and far away)
  reg [31:0] acts;
  reg        mf, ms;
  reg [31:0] md;
  always @(posedge clk) begin
    if (!rst_n) begin acts <= 32'd0; mf <= 1'b0; ms <= 1'b0; end
    else begin
      acts <= (act_kit == ID) ? act_in : 32'd0;
      mf   <= (act_kit == ID) & mov_to_fifo;
      ms   <= (act_kit == ID) & mov_to_shift;
    end
    md <= mov_data;
  end

  wire        tick0, edg0, edg1, sbit, sval, bdone;
  wire [5:0]  bcount;
  wire [7:0]  sout;
  wire [31:0] raw;
  wire [31:0] txf_dout, rxf_dout;
  wire        txf_empty, txf_full, rxf_empty, rxf_full;
  wire [FAW:0] txf_level, rxf_level;

  wire [15:0] cand = {x_in[7:4], pool_in[4], tick0, sout[0], sbit,
                      pool_in[3:0], lane_in};
  reg  [15:0] smx;
  integer m;
  always @(posedge clk)
    for (m = 0; m < 16; m = m + 1)
      smx[m] <= cand[(m * 3 + route[m*3 +: 3]) % 16];

  blk_baud u_b0 (.clk(clk), .rst_n(rst_n), .en(rmisc[0]), .restart(acts[0] | (smx[15] & rmisc[1])),
                 .cfg_div(div0), .cfg_phase(phase0), .tick(tick0));
  blk_edge u_e0 (.clk(clk), .rst_n(rst_n), .din(smx[0]), .cfg_mode(emode0), .edge_o(edg0));
  blk_edge u_e1 (.clk(clk), .rst_n(rst_n), .din(smx[1]), .cfg_mode(emode1), .edge_o(edg1));
  blk_sampler u_s (.clk(clk), .rst_n(rst_n), .din(smx[2]), .tick(tick0), .cfg_maj(maj),
                   .bit_out(sbit), .bit_valid(sval));
  blk_bitcnt u_bc (.clk(clk), .rst_n(rst_n), .clear(acts[2]), .inc(sval | (smx[14] & rmisc[2])),
                   .cfg_n(bcn), .count(bcount), .done(bdone));

  wire txf_pop = acts[3] & ~txf_empty;
  shift_nb_proxy u_sh (.clk(clk), .rst_n(rst_n), .load(txf_pop | ms | acts[5]),
                       .load_data(ms ? md : acts[5] ? 32'd0 : txf_dout),
                       .shift(acts[4] | (rxdir ? sval : tick0 & rmisc[3])),
                       .sin({smx[3], smx[4], smx[5], smx[6], smx[7], smx[8], smx[9], sbit}),
                       .cfg_bps(bps), .cfg_msb_first(msb), .sout(sout), .raw(raw));
  wire [5:0]  rsh     = 6'd32 - len;
  wire [31:0] aligned = msb ? raw : (len == 6'd0 ? 32'd0 : raw >> rsh[4:0]);

  blk_fifo #(.WIDTH(32), .AW(FAW)) u_txf (
      .clk(clk), .rst_n(rst_n), .flush(acts[6]),
      .push(wr && waddr == 5'd23), .din({tx_stage, wdata}),
      .pop(txf_pop), .dout(txf_dout), .empty(txf_empty), .full(txf_full), .level(txf_level));
  blk_fifo #(.WIDTH(32), .AW(FAW)) u_rxf (
      .clk(clk), .rst_n(rst_n), .flush(acts[6]),
      .push(bdone | mf), .din(mf ? md : aligned),
      .pop(wr && waddr == 5'd24), .dout(rxf_dout), .empty(rxf_empty), .full(rxf_full), .level(rxf_level));

  wire [31:0] events = {pool_in, x_in[3:0], txf_level[0], rxf_level[0], bcount[1:0],
                   edg0, edg1, tick0, 1'b0, sval, bdone, 1'b0, txf_empty,
                   rxf_full, rxf_empty, txf_full, lane_in, bdone} & {12'hFFF, evmask};
  // sticky event flags for the thread bound to this kit
  always @(posedge clk)
    if (!rst_n) flags <= 32'd0;
    else flags <= (flags | events) & ~({31'd0, flag_clr && act_kit == ID} << flag_idx);

  assign mov_a    = rxf_dout;
  assign mov_b    = raw;
  assign lane_out = smx[13:10];
  assign lane_oe  = {smx[12:11], smx[13], smx[10]} | {4{rmisc[4]}};
  assign to_pool  = {acts[7], acts[8], acts[9], bdone, sval, sbit, tick0, sout[0]};
  assign to_x     = {acts[10], acts[11], acts[12], acts[13], sval, sbit, tick0, smx[15]};
  assign rx_push  = bdone;
  assign irq      = ~rxf_empty & rmisc[5];

  always @(posedge clk) begin
    if (raddr < 5'd20) rdata <= cfg[raddr*8 +: 8];
    else case (raddr)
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
