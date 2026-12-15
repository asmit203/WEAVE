/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group A: edge detector. cfg_mode: 01 rising, 10 falling, 11 both.
 * `edge_o` is a registered one-cycle pulse, one cycle after the edge on din.
 */
`default_nettype none

module blk_edge (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       din,
    input  wire [1:0] cfg_mode,
    output reg        edge_o
);

  reg prev;

  always @(posedge clk) begin
    if (!rst_n) begin
      prev   <= 1'b1;
      edge_o <= 1'b0;
    end else begin
      prev   <= din;
      edge_o <= (cfg_mode[0] & din & ~prev) | (cfg_mode[1] & ~din & prev);
    end
  end

endmodule
