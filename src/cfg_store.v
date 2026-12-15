/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE config storage: NB bits, written a byte at a time. No reset (the
 * host loads the table after reset; enable bits that must be off at reset
 * live elsewhere).
 *
 * Each byte is a bank of 8 plain flops on its own gated clock (one IHP
 * integrated clock-gate cell per byte), so a config bit costs a flop and no
 * enable mux: about 52 um2 instead of 69 (M2 sizing, docs/architecture.md).
 * Under SIM the clock gate is modelled with a write enable instead.
 */
`default_nettype none

module cfg_store #(
    parameter NB = 64,              // bits, multiple of 8
    parameter AW = 8
) (
    input  wire          clk,
    input  wire          wr,
    input  wire [AW-1:0] waddr,     // byte index
    input  wire [7:0]    wdata,
    output wire [NB-1:0] q
);

  localparam NBY = NB / 8;

  genvar i;
  generate for (i = 0; i < NBY; i = i + 1) begin : g_byte
    wire  we = wr && (waddr == i);
    reg [7:0] r;
`ifdef SIM
    always @(posedge clk) if (we) r <= wdata;
`else
    wire gclk;
    sg13cmos5l_lgcp_1 u_icg (.GATE(we), .CLK(clk), .GCLK(gclk));
    always @(posedge gclk) r <= wdata;
`endif
    assign q[i*8 +: 8] = r;
  end endgenerate

endmodule
