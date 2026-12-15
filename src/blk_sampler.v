/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group A: sampler. On each `tick` it outputs one bit: din, or the
 * majority of the last 3 clock samples of din (cfg_maj), which rejects a
 * one-cycle glitch at the sample point. Phase alignment (clock recovery)
 * is done by restarting the baud generator that drives `tick`.
 */
`default_nettype none

module blk_sampler (
    input  wire clk,
    input  wire rst_n,
    input  wire din,
    input  wire tick,
    input  wire cfg_maj,
    output reg  bit_out,
    output reg  bit_valid
);

  reg [1:0] hist;
  wire      maj = (din & hist[0]) | (din & hist[1]) | (hist[0] & hist[1]);

  always @(posedge clk) begin
    if (!rst_n) begin
      hist      <= 2'b11;
      bit_out   <= 1'b1;
      bit_valid <= 1'b0;
    end else begin
      hist      <= {hist[0], din};
      bit_valid <= tick;
      if (tick) bit_out <= cfg_maj ? maj : din;
    end
  end

endmodule
