/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group B: synchronous FIFO in flops, first-word fall-through:
 * `dout` is the head whenever !empty. Push when full and pop when empty
 * are ignored. `flush` empties it.
 */
`default_nettype none

module blk_fifo #(
    parameter WIDTH = 32,
    parameter AW    = 3          // depth = 2**AW
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             flush,
    input  wire             push,
    input  wire [WIDTH-1:0] din,
    input  wire             pop,
    output wire [WIDTH-1:0] dout,
    output wire             empty,
    output wire             full,
    output wire [AW:0]      level
);

  reg [WIDTH-1:0] mem [0:(1<<AW)-1];
  reg [AW:0]      wp, rp;

  assign level = wp - rp;
  assign empty = (wp == rp);
  assign full  = (level == (1 << AW));
  assign dout  = mem[rp[AW-1:0]];

  wire do_push = push & ~full;
  wire do_pop  = pop & ~empty;

  always @(posedge clk) begin
    if (!rst_n || flush) begin
      wp <= 0;
      rp <= 0;
    end else begin
      if (do_push) wp <= wp + 1'b1;
      if (do_pop)  rp <= rp + 1'b1;
    end
  end

  always @(posedge clk) begin
    if (do_push) mem[wp[AW-1:0]] <= din;
  end

endmodule
