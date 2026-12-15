/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE Group C: biphase family encoder / decoder.
 *
 * Works in half-bit cells. `half` is a strobe at 2x the bit rate (from a
 * baud/timer block).
 *   cfg_mode 0 Manchester  (cfg_pol=0: G.E. Thomas 1 = high-low; 1: IEEE 802.3 1 = low-high)
 *            1 Biphase-mark  (BMC / FM1: S/PDIF, LTC, USB PD) - transition every bit, mid-bit for 1
 *            2 Biphase-space (FM0)                            - transition every bit, mid-bit for 0
 *            3 Miller / MFM  - mid-bit transition for 1, boundary transition between two 0s
 *
 * TX: at the first half cell of each bit it takes `bit_in` (`need_bit`
 *   pulses one cycle before, so a shift register can present the next bit).
 *   `viol` (pulse) instead sends the 8 half cells of cfg_vpat as raw
 *   transitions (1 = toggle the line at the start of that half cell), LSB
 *   first: preambles (S/PDIF B/M/W), 1553 sync, deliberate code violations.
 * RX: `half` strobes sample the line (one sample per half cell, from a
 *   sampler at 2x). Every second cell gives `bit_out`/`out_valid`.
 *   `code_viol` pulses on a cell pair that is not a legal code; the decoder
 *   then slips by one half cell to re-align. `hc_out`/`hc_valid` stream the
 *   raw half cells, so a pattern matcher can find preambles.
 */
`default_nettype none

module blk_biphase (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clear,
    input  wire       half,
    // TX
    input  wire       bit_in,
    input  wire       viol,
    output reg        level,
    output wire       need_bit,
    // RX
    input  wire       line_in,
    output reg        bit_out,
    output reg        out_valid,
    output reg        code_viol,
    output reg        hc_out,
    output reg        hc_valid,
    // config
    input  wire [1:0] cfg_mode,
    input  wire       cfg_pol,
    input  wire [7:0] cfg_vpat,
    input  wire       cfg_idle
);

  // ------------------------------------------------------------- TX
  reg       tphase;      // 0: next half cell is a bit's first half
  reg       tbit;        // bit being sent
  reg       tprev;       // previous bit (Miller)
  reg [3:0] vcnt;        // violation cells left
  reg [7:0] vsh;
  reg       vpend;

  assign need_bit = ~tphase & (vcnt == 4'd0) & ~vpend;

  reg first_lvl, second_lvl;
  always @(*) begin
    case (cfg_mode)
      2'd0: begin first_lvl = bit_in ^ cfg_pol;  second_lvl = ~first_lvl; end
      2'd1: begin first_lvl = ~level;            second_lvl = bit_in ? ~first_lvl : first_lvl; end
      2'd2: begin first_lvl = ~level;            second_lvl = bit_in ? first_lvl : ~first_lvl; end
      default: begin
        first_lvl  = (~bit_in & ~tprev) ? ~level : level;
        second_lvl = bit_in ? ~first_lvl : first_lvl;
      end
    endcase
  end

  // second half for the bit latched at the first half
  reg second_q;

  always @(posedge clk) begin
    if (!rst_n || clear) begin
      level  <= cfg_idle;
      tphase <= 1'b0;
      tbit   <= 1'b0;
      tprev  <= 1'b0;
      vcnt   <= 4'd0;
      vsh    <= 8'd0;
      vpend  <= 1'b0;
      second_q <= 1'b0;
    end else begin
      if (viol) vpend <= 1'b1;
      if (half) begin
        if (vcnt != 4'd0) begin
          level <= level ^ vsh[0];
          vsh   <= vsh >> 1;
          vcnt  <= vcnt - 4'd1;
        end else if (!tphase && vpend) begin
          vpend <= 1'b0;
          level <= level ^ cfg_vpat[0];
          vsh   <= cfg_vpat >> 1;
          vcnt  <= 4'd7;
        end else if (!tphase) begin
          level    <= first_lvl;
          second_q <= second_lvl;
          tbit     <= bit_in;
          tphase   <= 1'b1;
        end else begin
          level  <= second_q;
          tprev  <= tbit;
          tphase <= 1'b0;
        end
      end
    end
  end

  // ------------------------------------------------------------- RX
  reg rphase;    // 0: next sample is a first half
  reg rfirst;    // first-half sample
  reg rlast;     // previous second-half sample

  reg dbit, dbad;
  always @(*) begin
    case (cfg_mode)
      2'd0: begin dbit = rfirst ^ cfg_pol; dbad = (rfirst == line_in); end
      2'd1: begin dbit = (rfirst != line_in); dbad = (rfirst == rlast); end
      2'd2: begin dbit = (rfirst == line_in); dbad = (rfirst == rlast); end
      default: begin dbit = (rfirst != line_in); dbad = 1'b0; end
    endcase
  end

  always @(posedge clk) begin
    if (!rst_n || clear) begin
      rphase    <= 1'b0;
      rfirst    <= cfg_idle;
      rlast     <= cfg_idle;
      bit_out   <= 1'b0;
      out_valid <= 1'b0;
      code_viol <= 1'b0;
      hc_out    <= cfg_idle;
      hc_valid  <= 1'b0;
    end else begin
      out_valid <= 1'b0;
      code_viol <= 1'b0;
      hc_valid  <= half;
      if (half) begin
        hc_out <= line_in;
        if (!rphase) begin
          rfirst <= line_in;
          rphase <= 1'b1;
        end else if (dbad) begin
          // not a legal pair: report and slip one half cell
          code_viol <= 1'b1;
          rfirst    <= line_in;
          rlast     <= rfirst;
        end else begin
          bit_out   <= dbit;
          out_valid <= 1'b1;
          rlast     <= line_in;
          rphase    <= 1'b0;
        end
      end
    end
  end

endmodule
