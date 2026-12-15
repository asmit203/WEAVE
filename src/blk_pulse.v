/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group C: pulse codec. Covers the pulse-width protocols (WS2812,
 * DShot, IR NEC / SIRC / RC-5 timing, 1-Wire, SENT, ARINC 429, CEC, Joybus,
 * J1850 VPW, IRIG-B, Wiegand, IrDA SIR...).
 *
 * Time unit: one `tick` (from a baud/timer block).
 *
 * TX: a symbol (cfg_symw = 0: 1 bit, 1: 2 bits) picks a list of up to 4
 *   segments: segment j of symbol s is cfg_seg[(s*4+j)*SEGW +: SEGW] =
 *   {last, level, duration[DW-1:0]} (duration in ticks, 0 = 2**DW).
 *   `sym_valid` with `sym_in` starts a symbol when idle (`ready` high);
 *   `sym_done` pulses when its last segment ends; `level` is the line.
 *   Between symbols the line holds cfg_idle.
 * RX: measures the time between edges of `line_in` in ticks (CW bits,
 *   saturating; a pulse held for W ticks reads W). On each edge that ends a pulse of level cfg_cls_lvl it
 *   classifies the width: sym = number of cfg_thr[k] (k = 0..2) it exceeds,
 *   so 4 classes. A width < cfg_min or > cfg_max gives `pulse_err` instead.
 *   Every pulse (both levels) is also reported raw in `width`/`width_lvl`/
 *   `width_valid` so the sequencer can measure anything (SENT nibbles, PWM).
 *   `idle` pulses once when the line stays still for cfg_idle_t ticks.
 */
`default_nettype none

module blk_pulse #(
    parameter DW   = 8,          // segment duration bits (ticks; 0 = 2**DW)
    parameter CW   = 10,         // RX width counter / threshold bits
    parameter SEGW = DW + 2
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              clear,
    input  wire              tick,
    // TX
    input  wire [1:0]        sym_in,
    input  wire              sym_valid,
    output wire              ready,
    output reg               sym_done,
    output reg               level,
    // RX
    input  wire              line_in,
    output reg  [1:0]        sym_out,
    output reg               rx_valid,
    output reg               pulse_err,
    output reg               idle,
    output reg  [CW-1:0]     width,
    output reg               width_lvl,
    output reg               width_valid,
    // config
    input  wire [16*SEGW-1:0] cfg_seg,
    input  wire              cfg_symw,
    input  wire              cfg_idle,
    input  wire              cfg_cls_lvl,
    input  wire [CW-1:0]     cfg_thr0,
    input  wire [CW-1:0]     cfg_thr1,
    input  wire [CW-1:0]     cfg_thr2,
    input  wire [CW-1:0]     cfg_min,
    input  wire [CW-1:0]     cfg_max,
    input  wire [CW-1:0]     cfg_idle_t
);

  // ------------------------------------------------------------- TX
  reg        busy;
  reg  [1:0] sym;
  reg  [1:0] seg;
  reg  [DW-1:0] left;
  assign ready = ~busy;

  wire [3:0]      idx   = {sym & {1'b1, cfg_symw}, seg};
  wire [SEGW-1:0] cur   = cfg_seg[idx*SEGW +: SEGW];
  wire [3:0]      idx0  = {sym_in & {1'b1, cfg_symw}, 2'd0};
  wire [SEGW-1:0] first = cfg_seg[idx0*SEGW +: SEGW];
  wire [3:0]      idxn  = {sym & {1'b1, cfg_symw}, seg + 2'd1};
  wire [SEGW-1:0] nxt   = cfg_seg[idxn*SEGW +: SEGW];

  always @(posedge clk) begin
    if (!rst_n || clear) begin
      busy     <= 1'b0;
      sym      <= 2'd0;
      seg      <= 2'd0;
      left     <= {DW{1'b0}};
      level    <= cfg_idle;
      sym_done <= 1'b0;
    end else begin
      sym_done <= 1'b0;
      if (!busy) begin
        if (sym_valid) begin
          busy  <= 1'b1;
          sym   <= sym_in;
          seg   <= 2'd0;
          level <= first[DW];
          left  <= first[DW-1:0] - 1'b1;
        end
      end else if (tick) begin
        if (left != {DW{1'b0}}) begin
          left <= left - 1'b1;
        end else if (cur[DW+1] || seg == 2'd3) begin
          busy     <= 1'b0;
          sym_done <= 1'b1;
          level    <= cfg_idle;
        end else begin
          seg   <= seg + 2'd1;
          level <= nxt[DW];
          left  <= nxt[DW-1:0] - 1'b1;
        end
      end
    end
  end

  // ------------------------------------------------------------- RX
  reg  [CW-1:0] cnt;
  reg         prev;
  reg         idled;
  wire        edge_seen = (line_in != prev);

  always @(posedge clk) begin
    if (!rst_n || clear) begin
      cnt         <= {CW{1'b0}};
      prev        <= cfg_idle;
      idled       <= 1'b1;
      sym_out     <= 2'd0;
      rx_valid    <= 1'b0;
      pulse_err   <= 1'b0;
      idle        <= 1'b0;
      width       <= {CW{1'b0}};
      width_lvl   <= 1'b0;
      width_valid <= 1'b0;
    end else begin
      rx_valid    <= 1'b0;
      pulse_err   <= 1'b0;
      idle        <= 1'b0;
      width_valid <= 1'b0;
      prev        <= line_in;
      if (edge_seen) begin
        cnt <= {{(CW-1){1'b0}}, tick};   // this tick belongs to the new pulse
        if (!idled) begin
          width       <= cnt;
          width_lvl   <= prev;
          width_valid <= 1'b1;
          if (prev == cfg_cls_lvl) begin
            if (cnt < cfg_min || cnt > cfg_max) pulse_err <= 1'b1;
            else begin
              rx_valid <= 1'b1;
              sym_out  <= (cnt > cfg_thr2) ? 2'd3 : (cnt > cfg_thr1) ? 2'd2 :
                          (cnt > cfg_thr0) ? 2'd1 : 2'd0;
            end
          end
        end
        idled <= 1'b0;
      end else if (tick) begin
        if (cnt != {CW{1'b1}}) cnt <= cnt + 1'b1;
        if (!idled && cnt == cfg_idle_t) begin
          idle  <= 1'b1;
          idled <= 1'b1;
        end
      end
    end
  end

endmodule
