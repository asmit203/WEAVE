/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group C: NRZI encode / decode, one bit per `bit_valid`.
 *   cfg_toggle_on: the data value that makes the line toggle
 *                  (0 for USB, 1 for NRZI-M / NRZI-S variants)
 *   enc: `level` is the line level to drive (registered)
 *   dec: `bit_out` = (level changed) ? cfg_toggle_on : ~cfg_toggle_on
 * `clear` sets the reference level to cfg_idle.
 */
`default_nettype none

module blk_nrzi (
    input  wire clk,
    input  wire rst_n,
    input  wire clear,
    input  wire bit_in,
    input  wire bit_valid,
    input  wire cfg_toggle_on,
    input  wire cfg_idle,
    output reg  level,       // encoder output
    output reg  bit_out,     // decoder output
    output reg  out_valid
);

  reg prev;  // decoder: last line sample

  always @(posedge clk) begin
    if (!rst_n || clear) begin
      level     <= cfg_idle;
      prev      <= cfg_idle;
      bit_out   <= 1'b0;
      out_valid <= 1'b0;
    end else begin
      out_valid <= bit_valid;
      if (bit_valid) begin
        if (bit_in == cfg_toggle_on) level <= ~level;
        bit_out <= (bit_in != prev) ? cfg_toggle_on : ~cfg_toggle_on;
        prev    <= bit_in;
      end
    end
  end

endmodule
