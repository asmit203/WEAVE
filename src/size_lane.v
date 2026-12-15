/*
 * SPDX-License-Identifier: Apache-2.0
 * M2 SIZING PROXY: one WEAVE lane at real widths. Not functional RTL: the
 * wiring is representative (bounded source muxes, config table, sequencer,
 * FIFOs, all per-lane blocks) so that place & route gives real area, hold
 * buffer and congestion numbers. Everything is observable from the host, so
 * synthesis keeps it.
 *
 * Config (byte offsets): 0x00-0x21 bank A (272 bits), 0x22-0x2B bank B of
 * the 80-bit route word, 0x2C ctrl ([0] flip bank, [1] halt, [2] step),
 * 0x2D-0x30 TX word (push on 0x30), 0x31 RX pop, 0x38-0x3B IMEM write
 * (addr, lo, hi, write).
 */
`default_nettype none

module size_lane #(
    parameter FAW = 2           // FIFO depth = 2**FAW
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        wr,
    input  wire [5:0]  waddr,
    input  wire [7:0]  wdata,
    input  wire [5:0]  raddr,
    output reg  [7:0]  rdata,
    // IMEM macro (outside, so its instance name is simple)
    output reg         imem_men,
    output reg         imem_wen,
    output reg         imem_ren,
    output reg  [7:0]  imem_addr,
    output reg  [15:0] imem_din,
    input  wire [15:0] imem_q,
    // pins / pool
    input  wire [3:0]  lane_in,
    input  wire [7:0]  pool_in,
    output wire [3:0]  lane_out,
    output wire [3:0]  lane_oe,
    output wire [7:0]  to_pool,
    output wire        irq
);

  // ------------------------------------------------------------ config
  localparam NB = 272;
  wire [NB-1:0] cfg;      // bank A (no reset: the host loads it)
  wire [79:0]   bankb;    // bank B of the route word
  reg           live, halt, step;
  reg  [23:0]   tx_stage;
  wire          seq_flip;

  cfg_store #(.NB(NB), .AW(6)) u_cfga (.clk(clk), .wr(wr && waddr < 6'h22), .waddr(waddr),
                                       .wdata(wdata), .q(cfg));
  cfg_store #(.NB(80), .AW(6)) u_cfgb (.clk(clk), .wr(wr && waddr >= 6'h22 && waddr < 6'h2C),
                                       .waddr(waddr - 6'h22), .wdata(wdata), .q(bankb));
  always @(posedge clk)
    if (wr && waddr >= 6'h2D && waddr <= 6'h2F) tx_stage[(waddr - 6'h2D)*8 +: 8] <= wdata;

  always @(posedge clk) begin
    if (!rst_n) begin
      live <= 1'b0; halt <= 1'b1; step <= 1'b0;
    end else begin
      step <= 1'b0;
      if (wr && waddr == 6'h2C) begin
        if (wdata[0]) live <= ~live;
        halt <= wdata[1];
        step <= wdata[2];
      end else if (seq_flip) live <= ~live;
    end
  end

  wire [79:0] route = live ? bankb : cfg[271:192];

  wire [23:0] div0   = cfg[23:0];
  wire [23:0] phase0 = cfg[47:24];
  wire [23:0] div1   = cfg[71:48];
  wire [1:0]  emode0 = cfg[77:76];
  wire [1:0]  emode1 = cfg[79:78];
  wire        maj    = cfg[80];
  wire [5:0]  bcn    = cfg[86:81];
  wire [1:0]  bps0   = cfg[88:87];
  wire        msb0   = cfg[89];
  wire [1:0]  bps1   = cfg[91:90];
  wire        msb1   = cfg[92];
  wire [5:0]  len    = cfg[98:93];
  wire [31:0] pval   = cfg[130:99];
  wire [31:0] pmask  = cfg[162:131];
  wire        pfill  = cfg[163];
  wire [1:0]  slot   = cfg[171:170];
  wire [19:0] evmask = cfg[191:172];

  // ------------------------------------------------------------ blocks
  wire        tick0, tick1, edg0, edg1, sbit, sval, bdone, pmatch;
  wire [5:0]  bcount;
  wire [7:0]  sout0, sout1;
  wire [31:0] raw0, raw1, pwin;
  wire [31:0] txf_dout, rxf_dout;
  wire        txf_empty, txf_full, rxf_empty, rxf_full;
  wire [FAW:0] txf_level, rxf_level;
  wire [31:0] acts;
  wire [31:0] mov_data;
  wire        mov_to_fifo, mov_to_shift, seq_cfg_wr, seq_irq;
  wire [7:0]  seq_cfg_waddr, seq_cfg_wdata, dbg_pc;
  wire [9:0]  seq_imem_addr;

  // bounded source muxes: 24 inputs, each 1 of 8 candidates, registered
  wire [15:0] cand = {pmatch, acts[31], pool_in[4], tick1, tick0, sout1[0], sout0[0], sbit,
                      pool_in[3:0], lane_in};
  reg  [23:0] smx;
  integer m;
  always @(posedge clk)
    for (m = 0; m < 24; m = m + 1)
      smx[m] <= cand[(m * 3 + route[m*3 +: 3]) % 16];

  blk_baud u_b0 (.clk(clk), .rst_n(rst_n), .en(route[72]), .restart(acts[0] | (smx[22] & route[73])),
                 .cfg_div(div0), .cfg_phase(phase0), .tick(tick0));
  blk_baud u_b1 (.clk(clk), .rst_n(rst_n), .en(route[74]), .restart(acts[1]),
                 .cfg_div(div1), .cfg_phase(24'd0), .tick(tick1));
  blk_edge u_e0 (.clk(clk), .rst_n(rst_n), .din(smx[0]), .cfg_mode(emode0), .edge_o(edg0));
  blk_edge u_e1 (.clk(clk), .rst_n(rst_n), .din(smx[1]), .cfg_mode(emode1), .edge_o(edg1));
  blk_sampler u_s (.clk(clk), .rst_n(rst_n), .din(smx[2]), .tick(tick0), .cfg_maj(maj),
                   .bit_out(sbit), .bit_valid(sval));
  blk_bitcnt u_bc (.clk(clk), .rst_n(rst_n), .clear(acts[2]), .inc(sval | (smx[23] & route[75])),
                   .cfg_n(bcn), .count(bcount), .done(bdone));

  // TX shift register: loads from the TX FIFO or the sequencer
  wire txf_pop = acts[3] & ~txf_empty;
  shift_nb_proxy u_sh0 (.clk(clk), .rst_n(rst_n), .load(txf_pop | mov_to_shift),
                        .load_data(mov_to_shift ? mov_data : txf_dout),
                        .shift(acts[4] | (tick0 & route[76])), .sin({7'd0, smx[3]}),
                        .cfg_bps(bps0), .cfg_msb_first(msb0), .sout(sout0), .raw(raw0));
  // RX shift register
  shift_nb_proxy u_sh1 (.clk(clk), .rst_n(rst_n), .load(acts[5]), .load_data(32'd0),
                        .shift(sval), .sin({smx[4], smx[5], smx[6], smx[7], smx[8], smx[9], smx[10], sbit}),
                        .cfg_bps(bps1), .cfg_msb_first(msb1), .sout(sout1), .raw(raw1));
  // one right-align barrel per lane (LSB-first words of N bits), at the RX FIFO input
  wire [5:0]  rsh     = 6'd32 - len;
  wire [31:0] aligned = msb1 ? raw1 : (len == 6'd0 ? 32'd0 : raw1 >> rsh[4:0]);

  blk_fifo #(.WIDTH(32), .AW(FAW)) u_txf (
      .clk(clk), .rst_n(rst_n), .flush(acts[6]),
      .push(wr && waddr == 6'h30), .din({tx_stage, wdata}),
      .pop(txf_pop), .dout(txf_dout), .empty(txf_empty), .full(txf_full), .level(txf_level));
  blk_fifo #(.WIDTH(32), .AW(FAW)) u_rxf (
      .clk(clk), .rst_n(rst_n), .flush(acts[6]),
      .push(bdone | mov_to_fifo), .din(mov_to_fifo ? mov_data : aligned),
      .pop(wr && waddr == 6'h31), .dout(rxf_dout), .empty(rxf_empty), .full(rxf_full), .level(rxf_level));

  blk_pattern u_pm (.clk(clk), .rst_n(rst_n), .clear(acts[7]), .bit_in(sbit), .bit_valid(sval),
                    .cfg_val(pval), .cfg_mask(pmask), .cfg_fill(pfill), .window(pwin), .match(pmatch));

  // ------------------------------------------------------------ sequencer
  wire [31:0] events = {pool_in, 4'd0, txf_level[0], rxf_level[0], bcount[1:0],
                        edg0, edg1, tick0, tick1, sval, bdone, pmatch, txf_empty,
                        rxf_full, rxf_empty, txf_full, lane_in, bdone} & {12'hFFF, evmask};

  seq_proxy u_seq (
      .clk(clk), .rst_n(rst_n), .halt(halt), .step(step), .slot(slot),
      .imem_addr(seq_imem_addr), .imem_q(imem_q), .events(events),
      .mov_src_a(rxf_dout), .mov_src_b(raw0), .actions(acts), .mov_data(mov_data),
      .mov_to_fifo(mov_to_fifo), .mov_to_shift(mov_to_shift),
      .cfg_wr(seq_cfg_wr), .cfg_waddr(seq_cfg_waddr), .cfg_wdata(seq_cfg_wdata),
      .irq(seq_irq), .dbg_pc(dbg_pc));
  assign seq_flip = seq_cfg_wr & (seq_cfg_waddr == 8'hFF) & seq_cfg_wdata[0];

  // IMEM port: host writes while halted, otherwise the sequencer fetches.
  // Every macro input is a flop.
  reg [7:0] im_a;
  reg [7:0] im_lo;
  always @(posedge clk) begin
    if (!rst_n) begin
      imem_men <= 1'b0; imem_wen <= 1'b0; imem_ren <= 1'b0;
      imem_addr <= 8'd0; imem_din <= 16'd0; im_a <= 8'd0; im_lo <= 8'd0;
    end else begin
      if (wr && waddr == 6'h38) im_a  <= wdata;
      if (wr && waddr == 6'h39) im_lo <= wdata;
      if (halt) begin
        imem_men  <= wr && waddr == 6'h3B;
        imem_wen  <= wr && waddr == 6'h3B;
        imem_ren  <= 1'b0;
        imem_addr <= im_a;
        imem_din  <= {wdata, im_lo};
      end else begin
        imem_men  <= 1'b1;
        imem_wen  <= 1'b0;
        imem_ren  <= 1'b1;
        imem_addr <= seq_imem_addr[7:0];
      end
    end
  end

  // ------------------------------------------------------------ outputs
  assign lane_out = smx[14:11];
  assign lane_oe  = smx[18:15] | {4{route[77]}};
  assign to_pool  = {smx[21:19], bdone, sval, sbit, tick0, sout0[0]};
  assign irq      = seq_irq | (~rxf_empty & route[78]);

  always @(posedge clk) begin
    if (raddr < 6'h22)       rdata <= cfg[raddr[5:0]*8 +: 8];
    else if (raddr < 6'h2C)  rdata <= bankb[(raddr - 6'h22)*8 +: 8];
    else case (raddr)
      6'h2C: rdata <= {live, halt, txf_empty, txf_full, rxf_empty, rxf_full, bdone, pmatch};
      6'h31: rdata <= rxf_dout[7:0];
      6'h32: rdata <= rxf_dout[15:8];
      6'h33: rdata <= rxf_dout[23:16];
      6'h34: rdata <= rxf_dout[31:24];
      6'h35: rdata <= pwin[7:0] ^ pwin[15:8] ^ pwin[23:16] ^ pwin[31:24];
      6'h36: rdata <= dbg_pc;
      6'h37: rdata <= {txf_level[FAW:0], rxf_level[FAW:0]} ;
      6'h3C: rdata <= raw0[7:0] ^ raw0[15:8] ^ raw0[23:16] ^ raw0[31:24] ^ sout1;
      6'h3D: rdata <= {bcount, edg0, edg1};
      default: rdata <= 8'd0;
    endcase
  end

endmodule
