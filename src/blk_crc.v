/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group C: serial CRC / parity, any polynomial up to 32 bits.
 *
 *   cfg_width  1..32 (0 is treated as 32). Register bits above it stay 0.
 *   cfg_poly   polynomial without the top term, normal (MSB-first) form
 *   cfg_init   value loaded by `clear`
 *   cfg_xorout XORed onto the register for `crc_out` and for the check
 *   cfg_check  `crc_ok` = (crc ^ xorout) == check after the last bit
 *              (residue check: run the received CRC through too)
 *   cfg_refout `crc_out` bit-reversed within cfg_width
 * Bit order on the wire is set by the shift register feeding `bit_in`, so a
 * serial CRC has no separate reflect-in.
 *
 * `bit_valid` clocks one data bit in. `shift_out` sends the CRC itself:
 * `bit_out` is the top bit of (crc ^ xorout) and the register shifts left
 * by one with zero fill, so a TX lane can append the CRC bit by bit.
 */
`default_nettype none

module blk_crc (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        bit_in,
    input  wire        bit_valid,
    input  wire        shift_out,
    input  wire [5:0]  cfg_width,
    input  wire [31:0] cfg_poly,
    input  wire [31:0] cfg_init,
    input  wire [31:0] cfg_xorout,
    input  wire [31:0] cfg_check,
    input  wire        cfg_refout,
    output reg  [31:0] crc,
    output wire [31:0] crc_out,
    output wire        bit_out,
    output reg         crc_ok
);

  wire [4:0]  top  = cfg_width[4:0] - 5'd1;          // width 32 -> 0-1 = 31
  wire [31:0] mask = (cfg_width == 6'd0 || cfg_width >= 6'd32) ? 32'hFFFF_FFFF
                                                               : ((32'd1 << cfg_width) - 32'd1);
  wire [31:0] fin  = (crc ^ cfg_xorout) & mask;
  wire        msb  = crc[top];
  wire        fb   = bit_in ^ msb;
  wire [31:0] upd  = ({crc[30:0], 1'b0} ^ (fb ? cfg_poly : 32'd0)) & mask;

  // bit-reverse within width: reverse all 32, then shift down by 32 - width
  reg [31:0] rev;
  integer i;
  always @(*) for (i = 0; i < 32; i = i + 1) rev[i] = fin[31-i];
  wire [5:0] rsh = 6'd32 - ((cfg_width == 6'd0) ? 6'd32 : cfg_width);
  assign crc_out = cfg_refout ? (rev >> rsh) : fin;
  assign bit_out = fin[top];

  always @(posedge clk) begin
    if (!rst_n) begin
      crc    <= 32'd0;
      crc_ok <= 1'b0;
    end else if (clear) begin
      crc    <= cfg_init & mask;
      crc_ok <= 1'b0;
    end else begin
      if (bit_valid)      crc <= upd;
      else if (shift_out) crc <= {crc[30:0], 1'b0} & mask;
      crc_ok <= (fin == (cfg_check & mask));
    end
  end

endmodule
