/*
 * SPDX-License-Identifier: Apache-2.0
 * M2 SIZING PROXIES ONLY. Stand-ins at real widths for parts whose final
 * design is M3 work: the 2-bank config table, the block source muxes and
 * the pin router.
 */
`default_nettype none

// Config table slice: NB config bits, 2 banks (A/B). The host writes the
// bank that is not live (or any bank while the lane is halted); CFG bank /
// commit flips `live` atomically. The sequencer has its own write port.
module cfg_bank_proxy #(
    parameter NB = 256
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          wr,
    input  wire [7:0]    waddr,     // byte address (NB/8 bytes)
    input  wire [7:0]    wdata,
    input  wire          seq_wr,
    input  wire [7:0]    seq_waddr,
    input  wire [7:0]    seq_wdata,
    input  wire          flip,
    input  wire [7:0]    raddr,
    output wire [7:0]    rdata,
    output wire [NB-1:0] cfg
);
  reg [NB-1:0] a, b;
  reg          live;
  integer i;
  always @(posedge clk) begin
    if (!rst_n) begin
      a <= {NB{1'b0}}; b <= {NB{1'b0}}; live <= 1'b0;
    end else begin
      if (flip) live <= ~live;
      for (i = 0; i < NB / 8; i = i + 1) begin
        if (wr && waddr == i) begin
          if (live) a[i*8 +: 8] <= wdata; else b[i*8 +: 8] <= wdata;
        end
        if (seq_wr && seq_waddr == i) begin
          if (live) b[i*8 +: 8] <= seq_wdata; else a[i*8 +: 8] <= seq_wdata;
        end
      end
    end
  end
  assign cfg   = live ? b : a;
  wire [NB-1:0] shadow = live ? a : b;
  assign rdata = shadow[raddr[$clog2(NB/8)-1:0]*8 +: 8];
endmodule

// One-bank variant (for comparison: what the second bank costs).
module cfg_bank1_proxy #(
    parameter NB = 256
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          wr,
    input  wire [7:0]    waddr,
    input  wire [7:0]    wdata,
    input  wire [7:0]    raddr,
    output wire [7:0]    rdata,
    output reg  [NB-1:0] cfg
);
  integer i;
  always @(posedge clk) begin
    if (!rst_n) cfg <= {NB{1'b0}};
    else for (i = 0; i < NB / 8; i = i + 1)
      if (wr && waddr == i) cfg[i*8 +: 8] <= wdata;
  end
  assign rdata = cfg[raddr[$clog2(NB/8)-1:0]*8 +: 8];
endmodule

// M bounded source muxes, each picking 1 of 8 single-bit sources, registered
// (all block inputs are flop-to-flop).
module srcmux_proxy #(
    parameter M = 32
) (
    input  wire           clk,
    input  wire [8*M-1:0] src,
    input  wire [3*M-1:0] sel,
    output reg  [M-1:0]   q
);
  integer i;
  always @(posedge clk)
    for (i = 0; i < M; i = i + 1) q[i] <= src[i*8 + sel[i*3 +: 3]];
endmodule

// Pin router for L lanes x 4 output signals (+4 OE) onto 14 output-capable
// pins (uo[5:0], uio[7:0]), and 13 input pins (ui[4:0], uio) with 2-flop sync
// + 3-tap glitch filter onto L lanes x 4 inputs. Per-pin mode: push-pull,
// open-drain, invert.
module router_proxy #(
    parameter L = 4
) (
    input  wire           clk,
    input  wire           rst_n,
    input  wire [4*L-1:0] lane_out,
    input  wire [4*L-1:0] lane_oe,
    input  wire [4:0]     ui,
    input  wire [7:0]     uio_in,
    output reg  [5:0]     uo,
    output reg  [7:0]     uio_out,
    output reg  [7:0]     uio_oe,
    output reg  [4*L-1:0] lane_in,
    input  wire [14*4-1:0] cfg_osel,   // per output pin: source 0..15
    input  wire [14*2-1:0] cfg_omode,  // 0 off, 1 push-pull, 2 open-drain, 3 pp-inverted
    input  wire [4*L*4-1:0] cfg_isel,  // per lane input: pin 0..12
    input  wire [4*L-1:0] cfg_iinv,
    input  wire [12:0]    cfg_filt
);
  reg [12:0] s1, s2, s3, s4;
  wire [12:0] pins = {uio_in, ui};
  wire [12:0] filt = (s2 & s3) | (s2 & s4) | (s3 & s4);
  wire [12:0] pin_s = (cfg_filt & filt) | (~cfg_filt & s2);
  integer i;
  always @(posedge clk) begin
    if (!rst_n) begin
      s1 <= 13'h1FFF; s2 <= 13'h1FFF; s3 <= 13'h1FFF; s4 <= 13'h1FFF;
      uo <= 6'd0; uio_out <= 8'd0; uio_oe <= 8'd0; lane_in <= {4*L{1'b1}};
    end else begin
      s1 <= pins; s2 <= s1; s3 <= s2; s4 <= s3;
      for (i = 0; i < 14; i = i + 1) begin : o
        // per-pin mode
        if (i < 6) uo[i] <= (cfg_omode[i*2 +: 2] == 2'd3) ? ~lane_out[cfg_osel[i*4 +: 4] % (4*L)]
                                                          :  lane_out[cfg_osel[i*4 +: 4] % (4*L)];
        else begin
          uio_out[i-6] <= (cfg_omode[i*2 +: 2] == 2'd2) ? 1'b0 :
                          (cfg_omode[i*2 +: 2] == 2'd3) ? ~lane_out[cfg_osel[i*4 +: 4] % (4*L)]
                                                        :  lane_out[cfg_osel[i*4 +: 4] % (4*L)];
          uio_oe[i-6]  <= (cfg_omode[i*2 +: 2] == 2'd0) ? 1'b0 :
                          (cfg_omode[i*2 +: 2] == 2'd2) ? ~lane_out[cfg_osel[i*4 +: 4] % (4*L)]
                                                        :  lane_oe[cfg_osel[i*4 +: 4] % (4*L)];
        end
      end
      for (i = 0; i < 4*L; i = i + 1)
        lane_in[i] <= pin_s[cfg_isel[i*4 +: 4] % 13] ^ cfg_iinv[i];
    end
  end
endmodule
