/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE: configurable protocol datapath + sequencer + fault injector.
 * One 6-thread barrel sequencer with an 8-slot table and one 1024x16 IMEM, 4 protocol
 * kits, extras pool, line-coder pool (+ 2nd fault injector), 512x32 packet
 * buffer, pin router, host bridge.
 *
 * Pins (BUILD_INSTRUCTIONS.md 4.9):
 *   ui_in[7] HOST_CS_N, ui_in[6] HOST_SCK, ui_in[5] HOST_MOSI, uo_out[7] HOST_MISO
 *   uo_out[6] IRQ; ui_in[4:0], uo_out[5:0], uio[7:0]: protocol pins (router)
 *
 * Host address map, global / packet-buffer registers and every config field:
 * isa/weave_cfg.yaml (single source -> src/weave_cfg.vh). Global 0x0003
 * (gctl) resets to 0: bit 0 enables the protocol pin outputs, bit 1 the
 * sequencer IRQ, bits 2-5 the IRQ of kit 0-3. Config flops have no reset, so
 * the host writes every block, pulses reset, then sets gctl.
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

  localparam K   = 4;
  localparam T   = 6;
  localparam FAW = 1;

`include "weave_cfg.vh"

  reg [1:0] rst_s;
  always @(posedge clk) rst_s <= {rst_s[0], rst_n};
  wire rstn = rst_s[1];

  // Reset tree: one registered copy per block, so no single flop drives
  // ~10k reset loads through a long buffer chain (was the slow-corner
  // critical path, 1.5 ns slew).
  reg r_seq, r_pool, r_x, r_top;
  reg [K-1:0] r_kit;
  always @(posedge clk) begin
    r_seq <= rstn; r_pool <= rstn; r_x <= rstn; r_top <= rstn; r_kit <= {K{rstn}};
  end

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

  // ------------------------------------------------------------ global control
  reg [5:0] gctl;
  always @(posedge clk)
    if (!r_top) gctl <= 6'd0;
    else if (wr && a[15:8] == CF_PAGE_GLOBAL && a[7:0] == CF_GLOBAL_R_GCTL_RW) gctl <= wd[5:0];

  // ------------------------------------------------------------ sequencer + IMEM
  wire        im_men, im_wen, im_ren;
  wire [9:0]  im_addr;
  wire [15:0] im_din, im_q;
  wire [24*K-1:0] kfl;
  wire [32*K-1:0] kma, kmb, kmc;
  wire        fclr;
  wire [3:0]  fidx, mov_port;
  wire [31:0] act, mov_data;
  wire [1:0]  act_kit, scfg_t;
  wire        mov_we, mov_pop, pin_we, bank_we, bank_val, scfg_wr, sirq;
  wire [11:0] pin_val;
  wire [7:0]  scfg_a, scfg_d, srd;

  weave_seq #(.T(T), .K(K)) u_seq (
      .clk(clk), .rst_n(r_seq), .wr(wr && a[15:8] == CF_PAGE_SEQ), .waddr(a[5:0]), .wdata(wd),
      .raddr(a[5:0]), .rdata(srd),
      .imem_men(im_men), .imem_wen(im_wen), .imem_ren(im_ren), .imem_addr(im_addr),
      .imem_din(im_din), .imem_q(im_q),
      .kit_flags(kfl), .kit_rx(kma), .kit_sh(kmb), .kit_st(kmc),
      .act(act), .act_kit(act_kit), .flag_clr(fclr), .flag_idx(fidx),
      .mov_we(mov_we), .mov_pop(mov_pop), .mov_port(mov_port), .mov_data(mov_data),
      .pin_we(pin_we), .pin_val(pin_val), .bank_we(bank_we), .bank_val(bank_val),
      .cfg_wr(scfg_wr), .cfg_tgt(scfg_t), .cfg_waddr(scfg_a), .cfg_wdata(scfg_d), .irq(sirq));

  // SRAM inputs go through a fixed delay cell: the macro's hold requirement
  // in the fast corner is larger than a flop -> pin path gives, and hold
  // repair does not fix paths that end on macro pins (M3: 7 violations, -61 ps).
  wire [28:0] im_d;
  sram_dly #(.N(29)) u_imdly (.a({im_men, im_wen, im_ren, im_addr, im_din}), .x(im_d));

  RM_IHPSG13_1P_1024x16_c2_bm_bist imem (
      .A_CLK(clk), .A_MEN(im_d[28]), .A_WEN(im_d[27]), .A_REN(im_d[26]), .A_ADDR(im_d[25:16]),
      .A_DIN(im_d[15:0]), .A_DLY(1'b1), .A_DOUT(im_q), .A_BM(16'hFFFF),
      .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0),
      .A_BIST_ADDR(10'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0));

  // sequencer CFG writes become host-style byte writes (ISA cfg_targets:
  // own kit, line-coder pool, extras pool, router); they win a same-cycle clash
  wire [7:0]  spage = scfg_t == 2'd0 ? CF_PAGE_KIT + {6'd0, act_kit} : scfg_t == 2'd1 ? CF_PAGE_POOL :
                      scfg_t == 2'd2 ? CF_PAGE_XPOOL : CF_PAGE_ROUTER;
  wire        kwr  = wr | scfg_wr;
  wire [15:0] ka   = scfg_wr ? {spage, scfg_a} : a;
  wire [7:0]  kwd  = scfg_wr ? scfg_d : wd;

  // ------------------------------------------------------------ kits
  wire [4*K-1:0] lane_out, lane_oe, lane_in;
  wire [32*K-1:0] to_pool, pool_ret;
  wire [8*K-1:0]  to_x, x_ret;
  wire [4*K-1:0]  sync_links;
  wire [7:0]     krd [0:K-1];
  wire [K-1:0]   kirq, kpush;

  genvar g;
  generate for (g = 0; g < K; g = g + 1) begin : g_kit
    wire [1:0] sync_peer;
    weave_kit #(.ID(g), .FAW(FAW)) u_kit (
        .clk(clk), .rst_n(r_kit[g]), .wr(kwr && ka[15:8] == CF_PAGE_KIT + g), .waddr(ka[4:0]), .wdata(kwd),
        .raddr(a[4:0]), .rdata(krd[g]),
        .act_in(act), .act_kit(act_kit), .mov_data(mov_data), .mov_we(mov_we), .mov_pop(mov_pop),
        .mov_port(mov_port), .pin_we(pin_we), .pin_val(pin_val), .bank_we(bank_we), .bank_val(bank_val),
        .flag_clr(fclr), .flag_idx(fidx), .flags(kfl[g*24 +: 24]), .mov_a(kma[g*32 +: 32]),
        .mov_b(kmb[g*32 +: 32]), .mov_c(kmc[g*32 +: 32]),
        .lane_in(lane_in[g*4 +: 4]), .pool_in(pool_ret[g*32 +: 32]), .x_in(x_ret[g*8 +: 8]),
        .sync_in(sync_links[(sync_peer % K)*4 +: 4]), .sync_peer(sync_peer), .sync_out(sync_links[g*4 +: 4]),
        .lane_out(lane_out[g*4 +: 4]), .lane_oe(lane_oe[g*4 +: 4]),
        .to_pool(to_pool[g*32 +: 32]), .to_x(to_x[g*8 +: 8]), .rx_push(kpush[g]), .irq(kirq[g]));
  end endgenerate

  // ------------------------------------------------------------ pools
  wire [7:0] prd, xrd;
  weave_pool #(.L(K), .WITH_LUT(1), .FI2(1)) u_pool0 (
      .clk(clk), .rst_n(r_pool), .wr(kwr && ka[15:8] == CF_PAGE_POOL), .waddr(ka[6:0]), .wdata(kwd),
      .raddr(a[6:0]), .rdata(prd), .from_kits(to_pool), .to_kits(pool_ret));
  weave_xpool #(.K(K)) u_xpool (
      .clk(clk), .rst_n(r_x), .wr(kwr && ka[15:8] == CF_PAGE_XPOOL), .waddr(ka[4:0]), .wdata(kwd),
      .raddr(a[4:0]), .rdata(xrd), .from_kits(to_x), .to_kits(x_ret));

  // ------------------------------------------------------------ packet buffer (512x32)
  // The selected kit's aligned RX word is sampled with its auto-commit strobe.
  // Capture wins a port collision; the host's read waits for a free cycle.
  reg  [1:0]  pb_own;
  reg         pb_capture;
  reg  [8:0]  pb_wp, pb_ra;
  reg         pb_men, pb_wen, pb_ren;
  reg  [8:0]  pb_addr;
  reg  [31:0] pb_din;
  wire [31:0] pb_q;
  reg  [31:0] pb_hold;
  reg         pb_rd1, pb_rpend;
  wire        pb_wr = wr && a[15:8] == CF_PAGE_PBUF;
  wire        pb_read = pb_rpend || (pb_wr && a[7:0] == CF_PBUF_R_RD_W);
  wire        pb_append = pb_capture && kpush[pb_own];
  always @(posedge clk) begin
    if (!r_top) begin
      pb_own <= 2'd0; pb_capture <= 1'b0; pb_wp <= 9'd0; pb_ra <= 9'd0;
      pb_men <= 1'b0; pb_wen <= 1'b0; pb_ren <= 1'b0; pb_addr <= 9'd0; pb_din <= 32'd0;
      pb_rd1 <= 1'b0; pb_rpend <= 1'b0;
    end else begin
      if (pb_wr && a[7:0] == CF_PBUF_R_OWNER_W) begin
        pb_own <= wd[CF_PBUF_R_OWNER_KIT_LSB +: 2];
        pb_capture <= wd[CF_PBUF_R_OWNER_CAPTURE];
      end
      if (pb_wr && a[7:0] == CF_PBUF_R_RADDR_W) pb_ra[7:0] <= wd;
      if (pb_wr && a[7:0] == CF_PBUF_R_RADDR_W + 1) pb_ra[8] <= wd[0];
      // pb_ren is the registered macro command. Its output updates at this edge.
      pb_rd1 <= pb_ren;
      pb_rpend <= pb_append && pb_read;
      if (pb_append) begin
        pb_men <= 1'b1; pb_wen <= 1'b1; pb_ren <= 1'b0; pb_addr <= pb_wp;
        pb_din <= kmb[pb_own*32 +: 32]; pb_wp <= pb_wp + 9'd1;
      end else begin
        pb_men <= pb_read; pb_wen <= 1'b0; pb_ren <= pb_read; pb_addr <= pb_ra;
      end
    end
    if (pb_rd1) pb_hold <= pb_q;
  end

  wire [43:0] pb_d;
  sram_dly #(.N(44)) u_pbdly (.a({pb_men, pb_wen, pb_ren, pb_addr, pb_din}), .x(pb_d));

  RM_IHPSG13_1P_512x32_c2_bm_bist pbuf (
      .A_CLK(clk), .A_MEN(pb_d[43]), .A_WEN(pb_d[42]), .A_REN(pb_d[41]), .A_ADDR(pb_d[40:32]),
      .A_DIN(pb_d[31:0]), .A_DLY(1'b1), .A_DOUT(pb_q), .A_BM(32'hFFFFFFFF),
      .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0),
      .A_BIST_ADDR(9'd0), .A_BIST_DIN(32'd0), .A_BIST_BM(32'd0));

  // ------------------------------------------------------------ router
  wire [CF_ROUTER_NB-1:0] rcfg;
  cfg_store #(.NB(CF_ROUTER_NB), .AW(5)) u_rcfg (.clk(clk), .wr(kwr && ka[15:8] == CF_PAGE_ROUTER), .waddr(ka[4:0]),
                                        .wdata(kwd), .q(rcfg));
  wire [5:0] r_uo;
  weave_router #(.L(K)) u_rt (
      .clk(clk), .rst_n(r_top), .out_en(gctl[0]), .lane_out(lane_out), .lane_oe(lane_oe),
      .ui(ui_in[4:0]), .uio_in(uio_in), .uo(r_uo), .uio_out(uio_out), .uio_oe(uio_oe),
      .lane_in(lane_in),
      .cfg_osel(rcfg[CF_ROUTER_OSEL_LSB +: CF_ROUTER_OSEL_W]), .cfg_omode(rcfg[CF_ROUTER_OMODE_LSB +: CF_ROUTER_OMODE_W]),
      .cfg_isel(rcfg[CF_ROUTER_ISEL_LSB +: 16*K]), .cfg_iinv(rcfg[CF_ROUTER_IINV_LSB +: 4*K]),
      .cfg_filt(rcfg[CF_ROUTER_FILT_LSB +: CF_ROUTER_FILT_W]));

  // ------------------------------------------------------------ write checksum
  // Config is write-only (the host keeps a shadow copy); the host checks its
  // SPI writes against this running checksum of {address, data} instead.
  reg [15:0] wsum;
  always @(posedge clk)
    if (!rstn) wsum <= 16'hFFFF;
    else if (wr) wsum <= {wsum[14:0], wsum[15]} ^ {a[7:0] ^ a[15:8], wd};

  // ------------------------------------------------------------ readback
  reg [3:0] rsel;
  reg [1:0] pbb;
  always @(posedge clk) if (rd) begin
    rsel <= a[15:8] == CF_PAGE_SEQ ? 4'd8 : a[15:8] == CF_PAGE_POOL ? 4'd9 : a[15:8] == CF_PAGE_XPOOL ? 4'd10 :
            a[15:8] == CF_PAGE_PBUF ? 4'd11 : a[15:8] == CF_PAGE_ROUTER ? 4'd12 : {1'b0, a[10:8]};
    pbb  <= a[1:0];
  end
  assign bus_rdata = rsel == 4'd8  ? srd :
                     rsel == 4'd9  ? prd :
                     rsel == 4'd10 ? xrd :
                     rsel == 4'd11 ? pb_hold[pbb*8 +: 8] :
                     rsel == 4'd0  ? (a[1:0] == 2'd1 ? wsum[7:0] : a[1:0] == 2'd2 ? wsum[15:8] :
                                     a[1:0] == 2'd3 ? {2'd0, gctl} : 8'h57) :
                     krd[(rsel[2:0] - 3'd1) & 3'd3];

  assign uo_out = {miso, |(gctl[1+K:2] & kirq) | (gctl[1] & sirq), r_uo};

  wire _unused = &{ena, pop, 1'b0};

endmodule

// One delay cell per SRAM input pin (see the IMEM comment above).
module sram_dly #(parameter N = 1) (input wire [N-1:0] a, output wire [N-1:0] x);
`ifdef SIM
  assign x = a;
`else
  genvar i;
  generate for (i = 0; i < N; i = i + 1) begin : g
    (* keep *) sg13cmos5l_dlygate4sd3_1 u (.A(a[i]), .X(x[i]));
  end endgenerate
`endif
endmodule
