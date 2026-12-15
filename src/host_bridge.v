/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE host bridge: SPI target (mode 0, MSB first) -> internal byte bus.
 *
 * SCK, MOSI and CS_N are oversampled with clk through 2-flop synchronisers,
 * so host SCK must be <= clk / 8 (7.5 MHz at 60 MHz). MISO changes right
 * after the detected rising edge of SCK (the host samples on rising edges).
 *
 * Frame (CS_N low):
 *   byte 0: command  0x02 write, 0x03 read          (address auto-increments)
 *                    0x0A write, 0x0B read          (fixed address: FIFO streams)
 *   byte 1, 2: address [15:8], [7:0]
 *   write: data bytes follow.
 *   read:  one dummy byte, then data bytes.
 * Any other command is ignored until CS_N rises.
 *
 * Bus side (all strobes registered, one cycle wide):
 *   bus_wr  : write bus_wdata to bus_addr
 *   bus_rd  : peek bus_addr (no side effect); data is taken from bus_rdata
 *             RD_LAT cycles later
 *   bus_pop : the byte at bus_addr has been sent to the host (side effects,
 *             e.g. FIFO pop). Issued at the first SCK edge of the next byte,
 *             so a byte the host never clocks out is never popped.
 */
`default_nettype none

module host_bridge #(
    parameter RD_LAT = 4
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        cs_n_in,
    input  wire        sck_in,
    input  wire        mosi_in,
    output wire        miso,
    output reg  [15:0] bus_addr,
    output reg  [7:0]  bus_wdata,
    output reg         bus_wr,
    output reg         bus_rd,
    output reg         bus_pop,
    input  wire [7:0]  bus_rdata
);

  // Synchronisers
  reg [1:0] cs_s, sck_s, mosi_s;
  reg       sck_q;
  always @(posedge clk) begin
    if (!rst_n) begin
      cs_s   <= 2'b11;
      sck_s  <= 2'b00;
      mosi_s <= 2'b00;
      sck_q  <= 1'b0;
    end else begin
      cs_s   <= {cs_s[0], cs_n_in};
      sck_s  <= {sck_s[0], sck_in};
      mosi_s <= {mosi_s[0], mosi_in};
      sck_q  <= sck_s[1];
    end
  end
  wire cs_n = cs_s[1];
  wire rise = sck_s[1] & ~sck_q;

  reg  [2:0]  bitcnt;
  reg  [7:0]  rx_sh;
  reg  [7:0]  tx_sh;
  reg  [1:0]  phase;      // 0 cmd, 1 addr hi, 2 addr lo, 3 data
  reg  [7:0]  cmd;
  reg  [15:0] addr;
  reg  [7:0]  rd_buf;
  reg  [2:0]  rd_wait;
  reg         pend_pop;
  reg         peek_req;

  wire [7:0]  byte_in   = {rx_sh[6:0], mosi_s[1]};
  wire        byte_done = rise & (bitcnt == 3'd7);
  wire        cmd_ok    = (cmd[7:4] == 4'd0) & (cmd[2:1] == 2'b01);
  wire        is_read   = cmd[0];
  wire        fixed     = cmd[3];
  wire [15:0] addr_nxt  = fixed ? addr : addr + 16'd1;

  assign miso = ~cs_n & tx_sh[7];

  always @(posedge clk) begin
    bus_wr  <= 1'b0;
    bus_rd  <= 1'b0;
    bus_pop <= 1'b0;
    if (!rst_n || cs_n) begin
      bitcnt   <= 3'd0;
      rx_sh    <= 8'd0;
      tx_sh    <= 8'd0;
      phase    <= 2'd0;
      cmd      <= 8'd0;
      addr     <= 16'd0;
      rd_wait  <= 3'd0;
      pend_pop <= 1'b0;
      peek_req <= 1'b0;
      if (!rst_n) begin
        rd_buf    <= 8'd0;
        bus_addr  <= 16'd0;
        bus_wdata <= 8'd0;
      end
    end else begin
      // read data capture
      if (rd_wait != 3'd0) begin
        rd_wait <= rd_wait - 3'd1;
        if (rd_wait == 3'd1) rd_buf <= bus_rdata;
      end
      // peek the next read address (one cycle after a pop)
      if (peek_req) begin
        peek_req <= 1'b0;
        bus_rd   <= 1'b1;
        bus_addr <= addr;
        rd_wait  <= RD_LAT[2:0];
      end

      if (rise) begin
        rx_sh  <= byte_in;
        bitcnt <= bitcnt + 3'd1;
        // first edge of a byte: the previous read byte is now committed
        if (bitcnt == 3'd0 && pend_pop) begin
          pend_pop <= 1'b0;
          bus_pop  <= 1'b1;
          bus_addr <= addr;
          addr     <= addr_nxt;
          peek_req <= 1'b1;
        end
        if (!byte_done) begin
          tx_sh <= {tx_sh[6:0], 1'b0};
        end else begin
          tx_sh <= 8'd0;
          case (phase)
            2'd0: begin
              cmd   <= byte_in;
              phase <= 2'd1;
            end
            2'd1: begin
              addr[15:8] <= byte_in;
              phase      <= 2'd2;
            end
            2'd2: begin
              addr[7:0] <= byte_in;
              phase     <= 2'd3;
              if (cmd_ok && is_read) begin
                bus_rd   <= 1'b1;
                bus_addr <= {addr[15:8], byte_in};
                rd_wait  <= RD_LAT[2:0];
              end
            end
            default: begin
              if (cmd_ok && !is_read) begin
                bus_wr    <= 1'b1;
                bus_addr  <= addr;
                bus_wdata <= byte_in;
                addr      <= addr_nxt;
              end
              if (cmd_ok && is_read) begin
                tx_sh    <= rd_buf;
                pend_pop <= 1'b1;
              end
            end
          endcase
        end
      end
    end
  end

endmodule
