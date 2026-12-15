/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group C: bit stuffer / destuffer.
 * After cfg_n equal bits of value cfg_val (or of either value, cfg_any: CAN),
 * one stuff bit of the opposite value goes in (TX) or comes out (RX).
 *
 *   TX (cfg_rx=0): bit_in/bit_valid -> bit_out/out_valid. When a stuff bit is
 *     due, `stall` is high: the source must hold its next bit, and the next
 *     `bit_valid` strobe sends the stuff bit instead of bit_in.
 *   RX (cfg_rx=1): a bit after the run is dropped (no out_valid). If it is not
 *     the complement, `stuff_err` pulses (USB: bit-stuff error / EOP; CAN: error frame).
 *   inhibit: the fault injector forces the next due stuff bit to be skipped
 *     (TX) - a deliberate stuffing violation.
 */
`default_nettype none

module blk_stuff (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clear,
    input  wire       bit_in,
    input  wire       bit_valid,
    input  wire       inhibit,
    input  wire       cfg_rx,
    input  wire [3:0] cfg_n,
    input  wire       cfg_val,
    input  wire       cfg_any,
    output reg        bit_out,
    output reg        out_valid,
    output wire       stall,
    output reg        stuff_err
);

  reg [3:0] run;
  reg       last;
  reg       inh;
  wire      due  = (run == cfg_n) && (cfg_n != 4'd0);
  assign    stall = due & ~cfg_rx & ~inh;

  wire      tx_stuff = due & ~inh;
  wire      b        = (~cfg_rx & tx_stuff) ? ~last : bit_in;
  wire      counts   = cfg_any | (b == cfg_val);

  always @(posedge clk) begin
    if (!rst_n || clear) begin
      run       <= 4'd0;
      last      <= ~cfg_val;
      inh       <= 1'b0;
      bit_out   <= 1'b1;
      out_valid <= 1'b0;
      stuff_err <= 1'b0;
    end else begin
      out_valid <= 1'b0;
      stuff_err <= 1'b0;
      if (inhibit) inh <= 1'b1;
      if (bit_valid) begin
        if (cfg_rx && due) begin
          // stuffed bit: drop it, check it
          stuff_err <= (bit_in == last);
          run       <= (cfg_any | (bit_in == cfg_val)) ? 4'd1 : 4'd0;
          last      <= bit_in;
        end else begin
          bit_out   <= b;
          out_valid <= 1'b1;
          if (due) inh <= 1'b0;
          run  <= (counts && (b == last || run == 4'd0)) ? ((run == 4'd15) ? run : run + 4'd1)
                                                         : (counts ? 4'd1 : 4'd0);
          last <= b;
        end
      end
    end
  end

endmodule
