/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group E: fault injector (headline feature). Sits between a lane's
 * line-level output and the pin router, so it works on every protocol.
 *
 * Arming: `arm` (sequencer/host action) arms it. While armed, a `trig`
 *   strobe (an event picked by the source mux: bit counter, pattern match,
 *   timestamp compare, response rule...) starts the fault. After it ends,
 *   `fault_done` pulses and it re-arms cfg_repeat more times (0 = once).
 *
 * Position: the fault starts after cfg_pos `bit_tick` strobes from the
 *   trigger (cfg_pos = 0: at once). In random mode (cfg_rand) the position
 *   is lfsr & cfg_rmask instead, and magnitudes take random low bits.
 *
 * cfg_type:
 *   0 FLIP      invert the line for cfg_mag bit times   (flip bit N; corrupt CRC = flip in the CRC field)
 *   1 GLITCH    invert the line for cfg_mag clock cycles (w-cycle glitch)
 *   2 SKEW      delay the line by 8 + k clocks, k = signed cfg_mag[3:0], for cfg_len bit times (jitter / skew +-k)
 *   3 STRETCH   `tmr_hold` high for cfg_mag cycles: the lane's bit timer pauses, so one bit is longer
 *   4 SHORTEN   `tmr_kick` pulse: the lane's bit timer ends the bit early (restarted with phase)
 *   5 NOSTUFF   `stuff_inh` pulse: the open TX stuffer window on the owner lane
 *               latches the inhibit and skips its next due stuff bit
 *   6 DROP      force the line to cfg_idle until the next `trig` (drop a frame)
 *   7 DUP       `dup` pulse: keep the owner lane's current TX FIFO head for
 *               one extra transfer. The first pop request on or after the
 *               pulse consumes the inhibit; loading/shifting proceeds normally.
 *               The next transfer reads the same head and pops it normally.
 *               An empty FIFO ignores the pulse, even with a simultaneous push.
 *               Reset or TX flush clears the inhibit. FI and FI2 act on their
 *               own lanes; requests sharing one pending inhibit coalesce.
 * Every path through the injector has the same 8-cycle base delay (the SKEW
 * tap centre), so enabling it does not move edges by itself. FLIP, GLITCH
 * and DROP act on the input side of the delay line, so they line up with
 * the bit times the trigger and `bit_tick` refer to. cfg_bypass removes the
 * delay line when the injector is not used.
 * GLITCH / STRETCH widths count clocks: cfg_mag = 0 means 256.
 */
`default_nettype none

module blk_fault (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        arm,
    input  wire        trig,
    input  wire        bit_tick,
    input  wire        line_in,
    output wire        line_out,
    output reg         tmr_hold,
    output reg         tmr_kick,
    output reg         stuff_inh,
    output reg         dup,
    output reg         active,
    output reg         fault_done,
    // config
    input  wire [2:0]  cfg_type,
    input  wire [7:0]  cfg_pos,
    input  wire [7:0]  cfg_mag,
    input  wire [7:0]  cfg_len,
    input  wire [3:0]  cfg_repeat,
    input  wire        cfg_rand,
    input  wire [7:0]  cfg_rmask,
    input  wire [15:0] cfg_seed,
    input  wire        cfg_seed_load,
    input  wire        cfg_idle,
    input  wire        cfg_bypass
);

  // 16-bit Galois LFSR (x^16 + x^14 + x^13 + x^11 + 1)
  reg  [15:0] lfsr;
  wire [15:0] lfsr_n = lfsr[0] ? ((lfsr >> 1) ^ 16'hB400) : (lfsr >> 1);

  // delay line: tap 8 is the base delay
  reg  [15:0] dl;
  wire [3:0]  k     = cfg_rand ? lfsr[3:0] : cfg_mag[3:0];
  wire [3:0]  tap   = 4'd8 - k;                      // k signed: -8..+7 -> taps 16..1
  reg         skew_on;
  wire        base  = dl[7];
  wire        skewd = dl[tap - 4'd1];

  localparam S_IDLE = 2'd0, S_ARMED = 2'd1, S_WAIT = 2'd2, S_RUN = 2'd3;
  reg  [1:0]  st;
  reg  [7:0]  pos;
  reg  [7:0]  run;
  reg  [3:0]  reps;
  reg         flip, drop;

  wire [7:0]  mag = cfg_rand ? ((lfsr[15:8] & cfg_rmask) | 8'd1) : cfg_mag;

  wire        lin = drop ? cfg_idle : (line_in ^ flip);
  assign line_out = cfg_bypass ? line_in : (skew_on ? skewd : base);

  always @(posedge clk) begin
    if (!rst_n) begin
      lfsr <= 16'hACE1;
      dl   <= 16'hFFFF;
    end else begin
      dl   <= {dl[14:0], lin};
      if (cfg_seed_load) lfsr <= (cfg_seed == 16'd0) ? 16'hACE1 : cfg_seed;
      else               lfsr <= lfsr_n;
    end
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      st <= S_IDLE; pos <= 8'd0; run <= 8'd0; reps <= 4'd0;
      flip <= 1'b0; drop <= 1'b0; skew_on <= 1'b0;
      tmr_hold <= 1'b0; tmr_kick <= 1'b0; stuff_inh <= 1'b0; dup <= 1'b0;
      active <= 1'b0; fault_done <= 1'b0;
    end else begin
      tmr_kick   <= 1'b0;
      stuff_inh  <= 1'b0;
      dup        <= 1'b0;
      fault_done <= 1'b0;
      case (st)
        S_IDLE: if (arm) begin st <= S_ARMED; reps <= cfg_repeat; end
        S_ARMED: if (trig) begin
          pos <= cfg_rand ? (lfsr[7:0] & cfg_rmask) : cfg_pos;
          st  <= S_WAIT;
        end
        S_WAIT: begin
          if (pos == 8'd0) begin
            st     <= S_RUN;
            active <= 1'b1;
            case (cfg_type)
              3'd0: begin flip <= 1'b1;     run <= mag; end
              3'd1: begin flip <= 1'b1;     run <= mag - 8'd1; end
              3'd2: begin skew_on <= 1'b1;  run <= cfg_len; end
              3'd3: begin tmr_hold <= 1'b1; run <= mag - 8'd1; end
              3'd4: begin tmr_kick <= 1'b1; run <= 8'd0; end
              3'd5: begin stuff_inh <= 1'b1; run <= 8'd0; end
              3'd6: begin drop <= 1'b1;     run <= 8'd1; end
              default: begin dup <= 1'b1;   run <= 8'd0; end
            endcase
          end else if (bit_tick) pos <= pos - 8'd1;
        end
        default: begin // S_RUN
          // FLIP / SKEW count bit times, GLITCH / STRETCH count clocks, DROP waits for trig
          if (cfg_type == 3'd6) begin
            if (trig) run <= 8'd0;
          end else if (cfg_type == 3'd1 || cfg_type == 3'd3) begin
            if (run != 8'd0) run <= run - 8'd1;
          end else if (bit_tick && run != 8'd0) run <= run - 8'd1;
          if (run == 8'd0 || (cfg_type == 3'd6 && trig)) begin
            flip <= 1'b0; drop <= 1'b0; skew_on <= 1'b0; tmr_hold <= 1'b0;
            active     <= 1'b0;
            fault_done <= 1'b1;
            if (reps != 4'd0) begin reps <= reps - 4'd1; st <= S_ARMED; end
            else st <= S_IDLE;
          end
        end
      endcase
    end
  end

endmodule
