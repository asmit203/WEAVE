/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group A: bit counter. Counts `inc` strobes; `done` pulses (registered)
 * on the strobe that makes the count reach cfg_n, and the count restarts.
 */
`default_nettype none

module blk_bitcnt (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clear,
    input  wire       inc,
    input  wire [5:0] cfg_n,
    output reg  [5:0] count,
    output reg        done
);

  wire last = (count + 6'd1) == cfg_n;

  always @(posedge clk) begin
    if (!rst_n || clear) begin
      count <= 6'd0;
      done  <= 1'b0;
    end else begin
      done <= inc & last;
      if (inc) count <= last ? 6'd0 : count + 6'd1;
    end
  end

endmodule
