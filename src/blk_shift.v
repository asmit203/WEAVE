/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group B: 32-bit shift register, 1/2/4/8 bits per shift.
 *
 *   cfg_bps: 0 = 1, 1 = 2, 2 = 4, 3 = 8 bits per shift
 *   LSB first (cfg_msb_first = 0): shifts right, `sout` = low bits, `sin`
 *     enters at the top. After N bits in, `par_out` = the N bits right-aligned
 *     (cfg_len = N).
 *   MSB first: shifts left, `sout` = bits [31 -: bps], `sin` enters at the
 *     bottom, so received bits are right-aligned already.
 *   `load` takes priority over `shift`.
 */
`default_nettype none

module blk_shift (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        load,
    input  wire [31:0] load_data,
    input  wire        shift,
    input  wire [7:0]  sin,
    input  wire [1:0]  cfg_bps,
    input  wire        cfg_msb_first,
    input  wire [5:0]  cfg_len,
    output wire [7:0]  sout,
    output wire [31:0] par_out,
    output wire [31:0] raw
);

  reg [31:0] sh;
  assign raw = sh;

  reg [31:0] nxt;
  always @(*) begin
    if (!cfg_msb_first) begin
      case (cfg_bps)
        2'd0: nxt = {sin[0], sh[31:1]};
        2'd1: nxt = {sin[1:0], sh[31:2]};
        2'd2: nxt = {sin[3:0], sh[31:4]};
        default: nxt = {sin[7:0], sh[31:8]};
      endcase
    end else begin
      case (cfg_bps)
        2'd0: nxt = {sh[30:0], sin[0]};
        2'd1: nxt = {sh[29:0], sin[1:0]};
        2'd2: nxt = {sh[27:0], sin[3:0]};
        default: nxt = {sh[23:0], sin[7:0]};
      endcase
    end
  end

  always @(posedge clk) begin
    if (!rst_n) sh <= 32'd0;
    else if (load) sh <= load_data;
    else if (shift) sh <= nxt;
  end

  reg [7:0] sout_msb;
  always @(*) begin
    case (cfg_bps)
      2'd0: sout_msb = {7'd0, sh[31]};
      2'd1: sout_msb = {6'd0, sh[31:30]};
      2'd2: sout_msb = {4'd0, sh[31:28]};
      default: sout_msb = sh[31:24];
    endcase
  end
  assign sout = cfg_msb_first ? sout_msb : sh[7:0];

  wire [5:0] rshift = 6'd32 - cfg_len;
  assign par_out = cfg_msb_first ? sh : (cfg_len == 6'd0 ? 32'd0 : sh >> rshift[4:0]);

endmodule
