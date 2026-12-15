`default_nettype none
// config slice without sync reset (host loads after reset), 1 bank
module cfg_nr_proxy #(parameter NB = 256) (
    input wire clk, input wire wr, input wire [7:0] waddr, input wire [7:0] wdata,
    input wire [7:0] raddr, output wire [7:0] rdata, output reg [NB-1:0] cfg);
  integer i;
  always @(posedge clk) for (i = 0; i < NB/8; i = i + 1) if (wr && waddr == i) cfg[i*8 +: 8] <= wdata;
  assign rdata = cfg[raddr[$clog2(NB/8)-1:0]*8 +: 8];
endmodule
// same, write-only (no host readback)
module cfg_wo_proxy #(parameter NB = 256) (
    input wire clk, input wire wr, input wire [7:0] waddr, input wire [7:0] wdata, output reg [NB-1:0] cfg);
  integer i;
  always @(posedge clk) for (i = 0; i < NB/8; i = i + 1) if (wr && waddr == i) cfg[i*8 +: 8] <= wdata;
endmodule
// shift register without the LSB-first right-align barrel shifter
module shift_nb_proxy (
    input wire clk, input wire rst_n, input wire load, input wire [31:0] load_data,
    input wire shift, input wire [7:0] sin, input wire [1:0] cfg_bps, input wire cfg_msb_first,
    output wire [7:0] sout, output wire [31:0] raw);
  reg [31:0] sh; assign raw = sh; reg [31:0] nxt;
  always @(*) case ({cfg_msb_first, cfg_bps})
    3'd0: nxt = {sin[0], sh[31:1]};   3'd1: nxt = {sin[1:0], sh[31:2]};
    3'd2: nxt = {sin[3:0], sh[31:4]}; 3'd3: nxt = {sin[7:0], sh[31:8]};
    3'd4: nxt = {sh[30:0], sin[0]};   3'd5: nxt = {sh[29:0], sin[1:0]};
    3'd6: nxt = {sh[27:0], sin[3:0]}; default: nxt = {sh[23:0], sin[7:0]};
  endcase
  always @(posedge clk) if (!rst_n) sh <= 0; else if (load) sh <= load_data; else if (shift) sh <= nxt;
  assign sout = cfg_msb_first ? (cfg_bps==0 ? {7'd0,sh[31]} : cfg_bps==1 ? {6'd0,sh[31:30]} : cfg_bps==2 ? {4'd0,sh[31:28]} : sh[31:24]) : sh[7:0];
endmodule
