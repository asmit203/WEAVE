/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group A: baud / timer generator.
 *
 * Fractional divider in 16.8 fixed point: on average one `tick` every
 * cfg_div / 256 timer units. A unit is one clock, or four with cfg_scale4.
 * `restart` loads the phase accumulator with cfg_phase, so the first tick
 * comes (cfg_div - cfg_phase) / 256 units later. That aligns the bit
 * clock to an edge (mid-bit sampling, clock recovery).
 */
`default_nettype none

module blk_baud (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire        restart,
    input  wire        cfg_scale4,
    input  wire [23:0] cfg_div,
    input  wire [23:0] cfg_phase,
    output reg         tick
);

  reg  [23:0] acc;
  wire [24:0] step = cfg_scale4 ? 25'd64 : 25'd256;
  wire [24:0] nxt = {1'b0, acc} + step;
  wire        wrap = nxt >= {1'b0, cfg_div};

  always @(posedge clk) begin
    if (!rst_n || !en) begin
      acc  <= 24'd0;
      tick <= 1'b0;
    end else if (restart) begin
      acc  <= cfg_phase;
      tick <= 1'b0;
    end else begin
      acc  <= wrap ? (nxt[23:0] - cfg_div) : nxt[23:0];
      tick <= wrap;
    end
  end

endmodule
