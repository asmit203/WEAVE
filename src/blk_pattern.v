/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group B: pattern matcher. A 32-bit window shifts in `bit_in` on
 * every `bit_valid` (newest bit at [0]). `match` is a registered pulse on
 * the cycle after a shift that makes (window ^ cfg_val) & cfg_mask == 0.
 * The mask sets the length: start bit, SYNC, SFD, an I2C address...
 * `clear` empties the window to all ones (idle line) or zeros (cfg_fill).
 */
`default_nettype none

module blk_pattern (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        bit_in,
    input  wire        bit_valid,
    input  wire [31:0] cfg_val,
    input  wire [31:0] cfg_mask,
    input  wire        cfg_fill,
    output reg  [31:0] window,
    output reg         match
);

  wire [31:0] nxt = {window[30:0], bit_in};

  always @(posedge clk) begin
    if (!rst_n || clear) begin
      window <= {32{cfg_fill}};
      match  <= 1'b0;
    end else begin
      match <= bit_valid & (((nxt ^ cfg_val) & cfg_mask) == 32'd0);
      if (bit_valid) window <= nxt;
    end
  end

endmodule
