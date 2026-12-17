/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE pin router.
 */
`default_nettype none

// Pin router for L lanes x 4 output signals (+4 OE) onto 14 output-capable
// pins (uo[5:0], uio[7:0]), and 13 input pins (ui[4:0], uio) with 2-flop sync
// + 3-tap glitch filter onto L lanes x 4 inputs. Per-pin mode: push-pull,
// open-drain, invert.
module weave_router #(
    parameter L = 4
) (
    input  wire           clk,
    input  wire           rst_n,
    input  wire           out_en,     // 0 after reset: all outputs low, all OE off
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
  // Lane inputs keep their reset level until the synchronizer and filter hold
  // pin samples (4 clocks): an inverted input that idles low must not show a
  // falling edge at reset release.
  reg [2:0]  warm;
  wire [12:0] pins = {uio_in, ui};
  wire [12:0] filt = (s2 & s3) | (s2 & s4) | (s3 & s4);
  wire [12:0] pin_s = (cfg_filt & filt) | (~cfg_filt & s2);
  integer i;
  always @(posedge clk) begin
    if (!rst_n) begin
      s1 <= 13'h1FFF; s2 <= 13'h1FFF; s3 <= 13'h1FFF; s4 <= 13'h1FFF;
      uo <= 6'd0; uio_out <= 8'd0; uio_oe <= 8'd0; lane_in <= {4*L{1'b1}}; warm <= 3'd0;
    end else begin
      s1 <= pins; s2 <= s1; s3 <= s2; s4 <= s3;
      if (!warm[2]) warm <= warm + 3'd1;
      if (!out_en) begin uo <= 6'd0; uio_out <= 8'd0; uio_oe <= 8'd0; end else
      for (i = 0; i < 14; i = i + 1) begin : o
        // per-pin mode
        if (i < 6) uo[i] <= (cfg_omode[i*2 +: 2] == 2'd0) ? 1'b0 :
                            (cfg_omode[i*2 +: 2] == 2'd3) ? ~lane_out[cfg_osel[i*4 +: 4] % (4*L)]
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
      if (warm[2])
        for (i = 0; i < 4*L; i = i + 1)
          lane_in[i] <= pin_s[cfg_isel[i*4 +: 4] % 13] ^ cfg_iinv[i];
    end
  end
endmodule
