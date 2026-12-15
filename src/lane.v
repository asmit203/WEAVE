/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE lane (M1: UART datapath proof).
 *
 * The datapath is built only from generic blocks:
 *   TX: TX FIFO -> shift register (LSB first) -> pin;  baud gen + bit counter pace it
 *   RX: pin -> sync -> edge detector + sampler (baud gen restarted on the start
 *       edge = mid-bit alignment) -> shift register -> bit counter -> RX FIFO
 * The two small FSMs below stand in for the lane sequencer, which replaces
 * them in M3 (they only issue block actions: load/shift/clear/push/pop).
 *
 * Registers (byte offsets in the lane window):
 *   0x00-0x02 BAUD_DIV  16.8 fixed point clocks per bit (reset 0x0208D5 = 115200 Bd @ 60 MHz)
 *   0x03 FRAME   [3:0] data bits (5..9)  [4] 2 stop bits  [5] parity on  [6] odd parity
 *                [7] RX 3-sample majority (reset 0x88: 8N1, majority on)
 *   0x04 TXPIN   [4:0] pin (0x00-0x05 uo_out[n], 0x08-0x0F uio[n-8], other = none)  [5] invert
 *   0x05 RXPIN   [4:0] pin (0x00-0x04 ui_in[n], 0x08-0x0F uio[n-8], other = idle)  [5] invert
 *                [6] internal loopback (RX listens to this lane's TX)
 *   0x06 CTRL    [0] TX enable  [1] RX enable  [2] IRQ when RX FIFO not empty
 *                [7] flush both FIFOs (write 1, self-clearing)
 *   0x07 STATUS  [0] TX FIFO empty [1] TX FIFO full [2] RX FIFO empty [3] RX FIFO full
 *                [4] frame error [5] parity error [6] RX overrun   (4..6 sticky, write 1 to clear)
 *                [7] TX busy
 *   0x08 TXLVL, 0x09 RXLVL (read only)
 *   0x10 TXDATA0 write pushes {TXSTAGE, data};  0x11-0x13 TXSTAGE bytes 1..3
 *   0x14 RXDATA0 read pops (head[7:0]);         0x15-0x17 the popped word's bytes 1..3
 *        RX word: [8:0] data  [16] frame error  [17] parity error
 */
`default_nettype none

module lane (
    input  wire        clk,
    input  wire        rst_n,
    // byte bus (lane window, already decoded)
    input  wire        sel,
    input  wire [4:0]  addr,
    input  wire [7:0]  wdata,
    input  wire        wr,
    input  wire        rd,
    input  wire        pop,
    output reg  [7:0]  rdata,
    // pins
    input  wire [4:0]  pin_ui,      // ui_in[4:0]
    input  wire [7:0]  pin_uio_in,
    output wire [5:0]  pin_uo,      // uo_out[5:0]
    output wire [7:0]  pin_uio_out,
    output wire [7:0]  pin_uio_oe,
    output wire        irq
);

  // ---------------------------------------------------------------- config
  reg [23:0] cfg_div;
  reg [7:0]  cfg_frame;
  reg [5:0]  cfg_txpin;
  reg [6:0]  cfg_rxpin;
  reg [2:0]  cfg_ctrl;
  reg [23:0] tx_stage;
  reg [23:0] rx_stage;
  reg        st_ferr, st_perr, st_ovr;

  wire [3:0] nbits    = (cfg_frame[3:0] < 4'd5) ? 4'd5 : (cfg_frame[3:0] > 4'd9) ? 4'd9 : cfg_frame[3:0];
  wire       stop2    = cfg_frame[4];
  wire       par_en   = cfg_frame[5];
  wire       par_odd  = cfg_frame[6];
  wire       maj_en   = cfg_frame[7];
  wire       tx_en    = cfg_ctrl[0];
  wire       rx_en    = cfg_ctrl[1];

  wire w = sel & wr;
  wire flush = w & (addr == 5'h06) & wdata[7];

  // ---------------------------------------------------------------- FIFOs
  wire [31:0] txf_dout, rxf_dout;
  wire        txf_empty, txf_full, rxf_empty, rxf_full;
  wire [3:0]  txf_level, rxf_level;
  wire        txf_pop;
  reg         rxf_push;
  reg  [31:0] rxf_din;
  wire        host_push = w & (addr == 5'h10);
  wire        host_pop  = sel & pop & (addr == 5'h14);

  blk_fifo #(.WIDTH(32), .AW(3)) u_txf (
      .clk(clk), .rst_n(rst_n), .flush(flush),
      .push(host_push), .din({tx_stage, wdata}),
      .pop(txf_pop), .dout(txf_dout),
      .empty(txf_empty), .full(txf_full), .level(txf_level));

  blk_fifo #(.WIDTH(32), .AW(3)) u_rxf (
      .clk(clk), .rst_n(rst_n), .flush(flush),
      .push(rxf_push), .din(rxf_din),
      .pop(host_pop), .dout(rxf_dout),
      .empty(rxf_empty), .full(rxf_full), .level(rxf_level));

  // ---------------------------------------------------------------- TX path
  reg         tx_run;
  wire        tx_tick, tx_done;
  wire [7:0]  tx_sout;
  wire [8:0]  tx_mask  = ~(9'h1FF << nbits);
  wire [8:0]  tx_data  = txf_dout[8:0] & tx_mask;
  wire        tx_par   = (^tx_data) ^ par_odd;
  wire [5:0]  tx_len   = 6'd1 + {2'd0, nbits} + {5'd0, par_en} + (stop2 ? 6'd2 : 6'd1);
  // frame, LSB first: start(0), data, [parity], stop bits; fill with 1s (idle)
  wire [31:0] tx_ones  = 32'hFFFF_FFFF << (6'd1 + {2'd0, nbits} + {5'd0, par_en});
  wire [31:0] tx_frame = tx_ones | ({31'd0, par_en & tx_par} << (6'd1 + {2'd0, nbits})) | ({23'd0, tx_data} << 1);
  wire        tx_start = tx_en & ~tx_run & ~txf_empty;
  assign      txf_pop  = tx_start;

  blk_baud u_txbaud (
      .clk(clk), .rst_n(rst_n), .en(tx_run | tx_start), .restart(tx_start),
      .cfg_div(cfg_div), .cfg_phase(24'd0), .tick(tx_tick));

  blk_shift u_txsh (
      .clk(clk), .rst_n(rst_n),
      .load(tx_start), .load_data(tx_frame),
      .shift(tx_tick & tx_run), .sin(8'hFF),
      .cfg_bps(2'd0), .cfg_msb_first(1'b0), .cfg_len(6'd32),
      .sout(tx_sout), .par_out(), .raw());

  blk_bitcnt u_txcnt (
      .clk(clk), .rst_n(rst_n), .clear(tx_start), .inc(tx_tick & tx_run),
      .cfg_n(tx_len), .count(), .done(tx_done));

  always @(posedge clk) begin
    if (!rst_n || !tx_en) tx_run <= 1'b0;
    else if (tx_start) tx_run <= 1'b1;
    else if (tx_done) tx_run <= 1'b0;
  end

  wire tx_line = tx_run ? tx_sout[0] : 1'b1;
  wire tx_pin  = tx_line ^ cfg_txpin[5];

  // ---------------------------------------------------------------- pins
  wire [4:0] tp = cfg_txpin[4:0];
  wire [4:0] rp = cfg_rxpin[4:0];
  assign pin_uo      = (tx_en && tp <= 5'h05) ? ({5'd0, tx_pin} << tp[2:0]) : 6'd0;
  wire   tx_on_uio   = tx_en && tp[4:3] == 2'b01;
  assign pin_uio_out = tx_on_uio ? ({7'd0, tx_pin} << tp[2:0]) : 8'd0;
  assign pin_uio_oe  = tx_on_uio ? (8'd1 << tp[2:0]) : 8'd0;

  reg rx_raw;
  always @(*) begin
    if (cfg_rxpin[6])               rx_raw = tx_line;
    else if (rp <= 5'h04)           rx_raw = pin_ui[rp[2:0]];
    else if (rp[4:3] == 2'b01)      rx_raw = pin_uio_in[rp[2:0]];
    else                            rx_raw = 1'b1;
  end

  reg [1:0] rx_sync;
  always @(posedge clk) begin
    if (!rst_n) rx_sync <= 2'b11;
    else rx_sync <= {rx_sync[0], cfg_rxpin[6] ? rx_raw : rx_raw ^ cfg_rxpin[5]};
  end
  wire rx_in = rx_sync[1];

  // ---------------------------------------------------------------- RX path
  localparam RX_IDLE = 2'd0, RX_START = 2'd1, RX_DATA = 2'd2, RX_STOP = 2'd3;
  reg  [1:0]  rx_st;
  wire        rx_fall, rx_tick, rx_bit, rx_bvalid, rx_cnt_done;
  wire [31:0] rx_par;
  wire        rx_go     = (rx_st == RX_IDLE) & rx_en & rx_fall;
  wire [5:0]  rx_len    = {2'd0, nbits} + {5'd0, par_en};
  // first tick in the middle of the start bit; +2 cycles for the edge detector
  wire [23:0] rx_phase  = {1'b0, cfg_div[23:1]} + 24'd512;

  blk_edge u_rxedge (
      .clk(clk), .rst_n(rst_n), .din(rx_in), .cfg_mode(2'b10), .edge_o(rx_fall));

  blk_baud u_rxbaud (
      .clk(clk), .rst_n(rst_n), .en(rx_en & ((rx_st != RX_IDLE) | rx_go)), .restart(rx_go),
      .cfg_div(cfg_div), .cfg_phase(rx_phase), .tick(rx_tick));

  blk_sampler u_rxsamp (
      .clk(clk), .rst_n(rst_n), .din(rx_in), .tick(rx_tick), .cfg_maj(maj_en),
      .bit_out(rx_bit), .bit_valid(rx_bvalid));

  wire rx_shift = rx_bvalid & (rx_st == RX_DATA);

  blk_shift u_rxsh (
      .clk(clk), .rst_n(rst_n),
      .load(rx_go), .load_data(32'd0),
      .shift(rx_shift), .sin({7'd0, rx_bit}),
      .cfg_bps(2'd0), .cfg_msb_first(1'b0), .cfg_len(rx_len),
      .sout(), .par_out(rx_par), .raw());

  blk_bitcnt u_rxcnt (
      .clk(clk), .rst_n(rst_n), .clear(rx_go), .inc(rx_shift),
      .cfg_n(rx_len), .count(), .done(rx_cnt_done));

  wire [8:0] rx_data   = rx_par[8:0] & tx_mask;
  wire       rx_pbit   = rx_par[{1'b0, nbits}];
  wire       rx_perr   = par_en & ((^rx_data) ^ par_odd ^ rx_pbit);

  always @(posedge clk) begin
    rxf_push <= 1'b0;
    if (!rst_n || !rx_en) begin
      rx_st   <= RX_IDLE;
      rxf_din <= 32'd0;
    end else begin
      case (rx_st)
        RX_IDLE:  if (rx_go) rx_st <= RX_START;
        RX_START: if (rx_bvalid) rx_st <= rx_bit ? RX_IDLE : RX_DATA;   // false start -> idle
        RX_DATA:  if (rx_cnt_done) rx_st <= RX_STOP;
        default:  if (rx_bvalid) begin                                // stop bit (2nd stop bit not checked)
                    rx_st    <= RX_IDLE;
                    rxf_push <= 1'b1;
                    rxf_din  <= {14'd0, rx_perr, ~rx_bit, 7'd0, rx_data};
                  end
      endcase
    end
  end

  // ---------------------------------------------------------------- registers
  wire rx_ferr_ev = rxf_push & rxf_din[16];
  wire rx_perr_ev = rxf_push & rxf_din[17];
  wire rx_ovr_ev  = rxf_push & rxf_full;

  always @(posedge clk) begin
    if (!rst_n) begin
      cfg_div   <= 24'h0208D5;
      cfg_frame <= 8'h88;
      cfg_txpin <= 6'h1F;
      cfg_rxpin <= 7'h1F;
      cfg_ctrl  <= 3'd0;
      tx_stage  <= 24'd0;
      rx_stage  <= 24'd0;
      st_ferr   <= 1'b0;
      st_perr   <= 1'b0;
      st_ovr    <= 1'b0;
    end else begin
      if (w) begin
        case (addr)
          5'h00: cfg_div[7:0]    <= wdata;
          5'h01: cfg_div[15:8]   <= wdata;
          5'h02: cfg_div[23:16]  <= wdata;
          5'h03: cfg_frame       <= wdata;
          5'h04: cfg_txpin       <= wdata[5:0];
          5'h05: cfg_rxpin       <= wdata[6:0];
          5'h06: cfg_ctrl        <= wdata[2:0];
          5'h11: tx_stage[7:0]   <= wdata;
          5'h12: tx_stage[15:8]  <= wdata;
          5'h13: tx_stage[23:16] <= wdata;
          default: ;
        endcase
      end
      if (host_pop) rx_stage <= rxf_empty ? 24'd0 : rxf_dout[31:8];
      st_ferr <= rx_ferr_ev | (st_ferr & ~(w & addr == 5'h07 & wdata[4]));
      st_perr <= rx_perr_ev | (st_perr & ~(w & addr == 5'h07 & wdata[5]));
      st_ovr  <= rx_ovr_ev  | (st_ovr  & ~(w & addr == 5'h07 & wdata[6]));
    end
  end

  wire [7:0] status = {tx_run, st_ovr, st_perr, st_ferr, rxf_full, rxf_empty, txf_full, txf_empty};

  always @(posedge clk) begin
    if (!rst_n) rdata <= 8'd0;
    else if (sel & rd) begin
      case (addr)
        5'h00: rdata <= cfg_div[7:0];
        5'h01: rdata <= cfg_div[15:8];
        5'h02: rdata <= cfg_div[23:16];
        5'h03: rdata <= cfg_frame;
        5'h04: rdata <= {2'd0, cfg_txpin};
        5'h05: rdata <= {1'b0, cfg_rxpin};
        5'h06: rdata <= {5'd0, cfg_ctrl};
        5'h07: rdata <= status;
        5'h08: rdata <= {4'd0, txf_level};
        5'h09: rdata <= {4'd0, rxf_level};
        5'h11: rdata <= tx_stage[7:0];
        5'h12: rdata <= tx_stage[15:8];
        5'h13: rdata <= tx_stage[23:16];
        5'h14: rdata <= rxf_empty ? 8'd0 : rxf_dout[7:0];
        5'h15: rdata <= rx_stage[7:0];
        5'h16: rdata <= rx_stage[15:8];
        5'h17: rdata <= rx_stage[23:16];
        default: rdata <= 8'd0;
      endcase
    end
  end

  assign irq = cfg_ctrl[2] & ~rxf_empty;

endmodule
