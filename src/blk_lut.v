/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group C: symbol LUT, 32 entries x 8 bits (4b5b, GCR, small custom
 * codes). out = table[in[4:0]] & cfg_mask, one registered result per
 * `valid` strobe.
 * Decoding uses the same lookup with an inverse table: e.g. 4b5b decode
 * indexes by the 5-bit code and stores the 4-bit value, with bit 7 set on
 * entries that are not legal codes. cfg_miss7 makes bit 7 drive `lut_miss`.
 * (M2: a reverse CAM search cost 28k um2; the inverse table costs nothing.)
 * The table is written through the config bus (wr/waddr/wdata).
 */
`default_nettype none

module blk_lut (
    input  wire       clk,
    input  wire       rst_n,
    // table write port
    input  wire       wr,
    input  wire [4:0] waddr,
    input  wire [7:0] wdata,
    // datapath
    input  wire [4:0] in,
    input  wire       valid,
    input  wire       cfg_miss7,
    input  wire [7:0] cfg_mask,
    output reg  [7:0] out,
    output reg        out_valid,
    output reg        lut_miss
);

  wire [255:0] tab;
  cfg_store #(.NB(256), .AW(5)) u_tab (.clk(clk), .wr(wr), .waddr(waddr), .wdata(wdata), .q(tab));

  wire [7:0] e = tab[in*8 +: 8];

  always @(posedge clk) begin
    if (!rst_n) begin
      out       <= 8'd0;
      out_valid <= 1'b0;
      lut_miss  <= 1'b0;
    end else begin
      out_valid <= valid;
      lut_miss  <= valid & cfg_miss7 & e[7];
      if (valid) out <= e & cfg_mask;
    end
  end

endmodule
