/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE extras pool (architecture.md D15). 2 timers,
 * 2 shift registers, 1 bit counter, 1 pattern matcher; each unit has an
 * owner kit (2 bits), reads that kit's to_x and returns 8 bits to it.
 *
 * Config bytes: 0x00-0x15 (176 bits).
 */
`default_nettype none

module weave_xpool #(
    parameter K = 4
) (
    input  wire           clk,
    input  wire           rst_n,
    input  wire           wr,
    input  wire [4:0]     waddr,
    input  wire [7:0]     wdata,
    input  wire [4:0]     raddr,
    output reg  [7:0]     rdata,
    input  wire [8*K-1:0] from_kits,
    output wire [8*K-1:0] to_kits
);

`include "weave_cfg.vh"

  localparam NB = CF_XPOOL_NB;               // field map: isa/weave_cfg.yaml
  wire [NB-1:0] cfg;
  cfg_store #(.NB(NB), .AW(5)) u_cfg (.clk(clk), .wr(wr && waddr < CF_XPOOL_NBYTES), .waddr(waddr),
                                      .wdata(wdata), .q(cfg));

  wire [23:0] div0  = cfg[CF_XPOOL_DIV0_LSB +: CF_XPOOL_DIV0_W];
  wire [15:0] ph0   = cfg[CF_XPOOL_PH0_LSB +: CF_XPOOL_PH0_W];
  wire [23:0] div1  = cfg[CF_XPOOL_DIV1_LSB +: CF_XPOOL_DIV1_W];
  wire [15:0] ph1   = cfg[CF_XPOOL_PH1_LSB +: CF_XPOOL_PH1_W];
  wire [2:0]  sh0c  = cfg[CF_XPOOL_SH0C_LSB +: CF_XPOOL_SH0C_W];
  wire [2:0]  sh1c  = cfg[CF_XPOOL_SH1C_LSB +: CF_XPOOL_SH1C_W];
  wire [5:0]  bcn   = cfg[CF_XPOOL_BCN_LSB +: CF_XPOOL_BCN_W];
  wire [31:0] pval  = cfg[CF_XPOOL_PVAL_LSB +: CF_XPOOL_PVAL_W];
  wire [31:0] pmask = cfg[CF_XPOOL_PMASK_LSB +: CF_XPOOL_PMASK_W];
  wire        pfill = cfg[CF_XPOOL_PFILL_LSB];
  wire [11:0] owner = cfg[CF_XPOOL_OWNER_LSB +: CF_XPOOL_OWNER_W];

  function [7:0] pick(input [8*K-1:0] v, input [1:0] o);
    pick = v[(o % K) * 8 +: 8];
  endfunction
  wire [7:0] s_t0 = pick(from_kits, owner[1:0]);
  wire [7:0] s_t1 = pick(from_kits, owner[3:2]);
  wire [7:0] s_h0 = pick(from_kits, owner[5:4]);
  wire [7:0] s_h1 = pick(from_kits, owner[7:6]);
  wire [7:0] s_bc = pick(from_kits, owner[9:8]);
  wire [7:0] s_pm = pick(from_kits, owner[11:10]);

  // from_kits bits: [0] routed line [1] tick [2] bit [3] valid [4..7] action strobes
  wire tk0, tk1;
  blk_baud u_t0 (.clk(clk), .rst_n(rst_n), .en(1'b1), .restart(s_t0[7] | s_t0[0]),
                 .cfg_scale4(1'b0), .cfg_div(div0), .cfg_phase({ph0, 8'd0}), .tick(tk0));
  blk_baud u_t1 (.clk(clk), .rst_n(rst_n), .en(1'b1), .restart(s_t1[7] | s_t1[0]),
                 .cfg_scale4(1'b0), .cfg_div(div1), .cfg_phase({ph1, 8'd0}), .tick(tk1));

  wire [7:0]  so0, so1;
  wire [31:0] rw0, rw1;
  wire [31:0] pa0, pa1;
  blk_shift u_h0 (.clk(clk), .rst_n(rst_n), .load(s_h0[6]), .load_data({24'd0, so1}),
                  .shift(s_h0[3] | s_h0[1]), .sin({7'd0, s_h0[2]}),
                  .cfg_bps(sh0c[1:0]), .cfg_msb_first(sh0c[2]), .cfg_len(6'd32),
                  .sout(so0), .par_out(pa0), .raw(rw0));
  blk_shift u_h1 (.clk(clk), .rst_n(rst_n), .load(s_h1[6]), .load_data(rw0),
                  .shift(s_h1[3] | s_h1[1]), .sin({7'd0, s_h1[2]}),
                  .cfg_bps(sh1c[1:0]), .cfg_msb_first(sh1c[2]), .cfg_len(6'd32),
                  .sout(so1), .par_out(pa1), .raw(rw1));
  wire _unused_pa = &{pa0, pa1, 1'b0};

  wire [5:0] bc;
  wire       bdone;
  blk_bitcnt u_bc (.clk(clk), .rst_n(rst_n), .clear(s_bc[5]), .inc(s_bc[3]),
                   .cfg_n(bcn), .count(bc), .done(bdone));

  wire [31:0] pwin;
  wire        pmatch;
  blk_pattern u_pm (.clk(clk), .rst_n(rst_n), .clear(s_pm[4]), .bit_in(s_pm[2]), .bit_valid(s_pm[3]),
                    .cfg_val(pval), .cfg_mask(pmask), .cfg_fill(pfill), .window(pwin), .match(pmatch));

  wire [7:0] o_t0 = {tk0, 7'd0};
  wire [7:0] o_t1 = {1'b0, tk1, 6'd0};
  wire [7:0] o_h0 = {2'd0, so0[0], 5'd0};
  wire [7:0] o_h1 = {3'd0, so1[0], 4'd0};
  wire [7:0] o_bc = {4'd0, bdone, bc[1:0], 1'b0};
  wire [7:0] o_pm = {7'd0, pmatch};

  genvar g;
  generate for (g = 0; g < K; g = g + 1) begin : g_ret
    assign to_kits[g*8 +: 8] =
        ({8{owner[1:0] == g}} & o_t0) ^ ({8{owner[3:2]   == g}} & o_t1) ^
        ({8{owner[5:4] == g}} & o_h0) ^ ({8{owner[7:6]   == g}} & o_h1) ^
        ({8{owner[9:8] == g}} & o_bc) ^ ({8{owner[11:10] == g}} & o_pm);
  end endgenerate

  always @(posedge clk) begin
    case (raddr)   // status only: config is write-only
      5'd24: rdata <= rw0[7:0] ^ rw0[15:8] ^ rw0[23:16] ^ rw0[31:24];
      5'd25: rdata <= rw1[7:0] ^ rw1[15:8] ^ rw1[23:16] ^ rw1[31:24];
      5'd26: rdata <= pwin[7:0] ^ pwin[15:8] ^ pwin[23:16] ^ pwin[31:24];
      default: rdata <= {so0[3:0], so1[3:0]};
    endcase
  end

endmodule
