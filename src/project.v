/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE: configurable protocol datapath + sequencer + fault injector.
 *
 * M1 top: host SPI bridge -> byte bus -> {global regs, lane 0 (UART from
 * blocks), SRAM (future sequencer IMEM)}.
 *
 * Pins (BUILD_INSTRUCTIONS.md 4.9):
 *   ui_in[7] HOST_CS_N, ui_in[6] HOST_SCK, ui_in[5] HOST_MOSI, uo_out[7] HOST_MISO
 *   uo_out[6] IRQ
 *   ui_in[4:0], uo_out[5:0], uio[7:0]: protocol pins (lane pin router)
 *
 * Address map:
 *   0x0000 ID (0x57 'W')   0x0001 VERSION   0x0002 SCRATCH (rw)   0x0003 LANES
 *   0x0100-0x011F lane 0 (see lane.v)
 *   0x1000-0x11FF SRAM, byte addressed (word = addr[8:1], little-endian)
 */
`default_nettype none

module tt_um_asmit203_weave (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  localparam [7:0] ID      = 8'h57;
  localparam [7:0] VERSION = 8'h01;

  // ---------------------------------------------------------------- reset sync
  reg [1:0] rst_s;
  always @(posedge clk) rst_s <= {rst_s[0], rst_n};
  wire rstn = rst_s[1];

  // ---------------------------------------------------------------- host bridge
  wire [15:0] bus_addr;
  wire [7:0]  bus_wdata;
  wire        bus_wr, bus_rd, bus_pop;
  wire [7:0]  bus_rdata;
  wire        miso;

  host_bridge u_host (
      .clk(clk), .rst_n(rstn),
      .cs_n_in(ui_in[7]), .sck_in(ui_in[6]), .mosi_in(ui_in[5]), .miso(miso),
      .bus_addr(bus_addr), .bus_wdata(bus_wdata),
      .bus_wr(bus_wr), .bus_rd(bus_rd), .bus_pop(bus_pop),
      .bus_rdata(bus_rdata));

  wire sel_glb  = bus_addr[15:8] == 8'h00;
  wire sel_lane = bus_addr[15:5] == 11'h008;          // 0x0100-0x011F
  wire sel_sram = bus_addr[15:9] == 7'h08;            // 0x1000-0x11FF

  // ---------------------------------------------------------------- global regs
  reg [7:0] scratch;
  reg [7:0] glb_rdata;
  always @(posedge clk) begin
    if (!rstn) begin
      scratch   <= 8'd0;
      glb_rdata <= 8'd0;
    end else begin
      if (bus_wr && sel_glb && bus_addr[7:0] == 8'h02) scratch <= bus_wdata;
      if (bus_rd && sel_glb) begin
        case (bus_addr[7:0])
          8'h00: glb_rdata <= ID;
          8'h01: glb_rdata <= VERSION;
          8'h02: glb_rdata <= scratch;
          8'h03: glb_rdata <= 8'h01;
          default: glb_rdata <= 8'h00;
        endcase
      end
    end
  end

  // ---------------------------------------------------------------- lane 0
  wire [7:0] lane_rdata;
  wire [5:0] lane_uo;
  wire [7:0] lane_uio_out, lane_uio_oe;
  wire       lane_irq;

  lane u_lane0 (
      .clk(clk), .rst_n(rstn),
      .sel(sel_lane), .addr(bus_addr[4:0]), .wdata(bus_wdata),
      .wr(bus_wr), .rd(bus_rd), .pop(bus_pop), .rdata(lane_rdata),
      .pin_ui(ui_in[4:0]), .pin_uio_in(uio_in),
      .pin_uo(lane_uo), .pin_uio_out(lane_uio_out), .pin_uio_oe(lane_uio_oe),
      .irq(lane_irq));

  // ---------------------------------------------------------------- SRAM
  // Every macro input comes from a flop (IHP SRAM integration rule).
  reg        sram_men, sram_wen, sram_ren;
  reg [7:0]  sram_addr;
  reg [7:0]  sram_din;
  reg        sram_hi;
  wire [15:0] sram_dout;

  always @(posedge clk) begin
    if (!rstn) begin
      sram_men  <= 1'b0;
      sram_wen  <= 1'b0;
      sram_ren  <= 1'b0;
      sram_addr <= 8'd0;
      sram_din  <= 8'd0;
      sram_hi   <= 1'b0;
    end else begin
      sram_men <= sel_sram & (bus_wr | bus_rd);
      sram_wen <= sel_sram & bus_wr;
      sram_ren <= sel_sram & bus_rd;
      if (sel_sram & (bus_wr | bus_rd)) begin
        sram_addr <= bus_addr[8:1];
        sram_hi   <= bus_addr[0];
        sram_din  <= bus_wdata;
      end
    end
  end

  // The instance name ("sram") is referenced by MACROS and PDN_MACRO_CONNECTIONS in src/config.json
  RM_IHPSG13_1P_256x16_c2_bm_bist sram (
      .A_CLK      (clk),
      .A_MEN      (sram_men),
      .A_WEN      (sram_wen),
      .A_REN      (sram_ren),
      .A_ADDR     (sram_addr),
      .A_DIN      ({sram_din, sram_din}),
      .A_DLY      (1'b1),               // must be tied high (see the macro datasheet)
      .A_DOUT     (sram_dout),
      .A_BM       (sram_hi ? 16'hFF00 : 16'h00FF),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // ---------------------------------------------------------------- read mux
  // The bridge takes bus_rdata RD_LAT (4) cycles after bus_rd: register data
  // is ready after 1 cycle, SRAM data after 2. Remember which one was read.
  reg [1:0] rd_src;   // 0 global, 1 lane, 2 SRAM
  always @(posedge clk) begin
    if (!rstn) rd_src <= 2'd0;
    else if (bus_rd) rd_src <= sel_sram ? 2'd2 : sel_lane ? 2'd1 : 2'd0;
  end
  assign bus_rdata = (rd_src == 2'd2) ? (sram_hi ? sram_dout[15:8] : sram_dout[7:0]) :
                     (rd_src == 2'd1) ? lane_rdata : glb_rdata;

  // ---------------------------------------------------------------- pins
  assign uo_out  = {miso, lane_irq, lane_uo};
  assign uio_out = lane_uio_out;
  assign uio_oe  = lane_uio_oe;

  wire _unused = &{ena, 1'b0};

endmodule
