/*
 * SPDX-License-Identifier: Apache-2.0
 * M2 SIZING TOP (branch m2-sizing-*, never on main). Hardens L lanes, each
 * with its own IMEM macro, plus P pool copies, the pin router and the real
 * host bridge, to measure area, hold buffers, congestion and timing.
 * Lines tagged "// L4" are removed for the 3-lane variant.
 */
`default_nettype none

module tt_um_asmit203_weave (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

  localparam L   = 3;
  localparam FAW = 1;

  reg [1:0] rst_s;
  always @(posedge clk) rst_s <= {rst_s[0], rst_n};
  wire rstn = rst_s[1];

  wire [15:0] a;
  wire [7:0]  wd;
  wire        wr, rd, pop;
  wire [7:0]  bus_rdata;
  wire        miso;
  host_bridge u_host (
      .clk(clk), .rst_n(rstn),
      .cs_n_in(ui_in[7]), .sck_in(ui_in[6]), .mosi_in(ui_in[5]), .miso(miso),
      .bus_addr(a), .bus_wdata(wd), .bus_wr(wr), .bus_rd(rd), .bus_pop(pop),
      .bus_rdata(bus_rdata));

  // ------------------------------------------------------------ lanes + IMEMs
  wire [4*L-1:0] lane_out, lane_oe, lane_in;
  wire [8*L-1:0] to_pool, pool_ret0, pool_ret1;
  wire [7:0]     lrd [0:3];
  wire [L-1:0]   irq;

`define SZ_LANE(N) \
  wire        im``N``_men, im``N``_wen, im``N``_ren; \
  wire [7:0]  im``N``_addr; \
  wire [15:0] im``N``_din, im``N``_q; \
  size_lane #(.FAW(FAW)) u_lane``N ( \
      .clk(clk), .rst_n(rstn), .wr(wr && a[15:8] == 8'd``N + 8'd1), .waddr(a[5:0]), .wdata(wd), \
      .raddr(a[5:0]), .rdata(lrd[N]), \
      .imem_men(im``N``_men), .imem_wen(im``N``_wen), .imem_ren(im``N``_ren), .imem_addr(im``N``_addr), \
      .imem_din(im``N``_din), .imem_q(im``N``_q), \
      .lane_in(lane_in[N*4 +: 4]), .pool_in(pool_ret0[N*8 +: 8] ^ pool_ret1[N*8 +: 8]), \
      .lane_out(lane_out[N*4 +: 4]), .lane_oe(lane_oe[N*4 +: 4]), .to_pool(to_pool[N*8 +: 8]), .irq(irq[N])); \
  RM_IHPSG13_1P_256x16_c2_bm_bist imem``N ( \
      .A_CLK(clk), .A_MEN(im``N``_men), .A_WEN(im``N``_wen), .A_REN(im``N``_ren), .A_ADDR(im``N``_addr), \
      .A_DIN(im``N``_din), .A_DLY(1'b1), .A_DOUT(im``N``_q), .A_BM(16'hFFFF), \
      .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), \
      .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0));

  `SZ_LANE(0)
  `SZ_LANE(1)
  `SZ_LANE(2)
  assign lrd[3] = 8'd0; // L3

  // ------------------------------------------------------------ pool (2 copies)
  wire [7:0] prd0, prd1;
  size_pool #(.L(L), .WITH_LUT(1)) u_pool0 (
      .clk(clk), .rst_n(rstn), .wr(wr && a[15:8] == 8'h10), .waddr(a[6:0]), .wdata(wd),
      .raddr(a[6:0]), .rdata(prd0), .from_lanes(to_pool), .to_lanes(pool_ret0));
  size_pool #(.L(L), .WITH_LUT(0)) u_pool1 (
      .clk(clk), .rst_n(rstn), .wr(wr && a[15:8] == 8'h11), .waddr(a[6:0]), .wdata(wd),
      .raddr(a[6:0]), .rdata(prd1), .from_lanes(to_pool), .to_lanes(pool_ret1));

  // ------------------------------------------------------------ router
  wire [183:0] rcfg;
  cfg_store #(.NB(184), .AW(5)) u_rcfg (.clk(clk), .wr(wr && a[15:8] == 8'h20), .waddr(a[4:0]),
                                        .wdata(wd), .q(rcfg));

  wire [5:0] r_uo;
  router_proxy #(.L(L)) u_rt (
      .clk(clk), .rst_n(rstn), .lane_out(lane_out), .lane_oe(lane_oe),
      .ui(ui_in[4:0]), .uio_in(uio_in), .uo(r_uo), .uio_out(uio_out), .uio_oe(uio_oe),
      .lane_in(lane_in),
      .cfg_osel(rcfg[55:0]), .cfg_omode(rcfg[83:56]), .cfg_isel(rcfg[84 +: 16*L]),
      .cfg_iinv(rcfg[148 +: 4*L]), .cfg_filt(rcfg[164 +: 13]));

  // ------------------------------------------------------------ readback
  reg [3:0] rsel;
  always @(posedge clk) if (rd) rsel <= a[15:8] == 8'h10 ? 4'd8 : a[15:8] == 8'h11 ? 4'd9 :
                                       a[15:8] == 8'h20 ? 4'd10 : {1'b0, a[10:8]};
  assign bus_rdata = rsel == 4'd8  ? prd0 :
                     rsel == 4'd9  ? prd1 :
                     rsel == 4'd10 ? rcfg[a[4:0]*8 +: 8] :
                     rsel == 4'd0  ? 8'h57 :
                     lrd[(rsel[2:0] - 3'd1) & 3'd3];

  assign uo_out = {miso, |irq, r_uo};

  wire _unused = &{ena, pop, 1'b0};

endmodule
