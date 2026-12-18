/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE protocol kit (architecture.md D15). A kit is what a protocol needs at minimum: 1 timer, 2 edge detectors,
 * sampler, bit counter, 1 shift register (with the right-align barrel),
 * TX + RX FIFO (2 x 32), 16 registered 8:1 source muxes. A second timer,
 * a second shift register and the pattern matcher come from the extras pool
 * (x_in / to_x); line coders from the line-coder pool (pool_in / to_pool).
 * The sequencer is shared (weave_seq): actions arrive with act_kit.
 *
 * Actions, flags and MOV ports follow the frozen ISA (src/weave_isa.vh).
 * Config fields, page registers, source-mux candidates and roles:
 * isa/weave_cfg.yaml (single source; tools/gen_cfg.py -> src/weave_cfg.vh).
 * Config is write-only and has no reset. Source mux m (smx[m]) picks
 * cand[(3m + sel) % 16], sel = route[3m +: 3] (bank A, or B after SYS BANK 1).
 * With a pool TX chain on, the shift register and bit counter advance on the
 * pool's take strobe; with an RX chain on, they take the decoded RX bits (D21).
 */
`default_nettype none

module weave_kit #(
    parameter ID  = 0,
    parameter FAW = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        wr,
    input  wire [4:0]  waddr,
    input  wire [7:0]  wdata,
    input  wire [4:0]  raddr,
    output reg  [7:0]  rdata,
    // shared sequencer
    input  wire [31:0] act_in,
    input  wire [1:0]  act_kit,
    input  wire [31:0] mov_data,
    input  wire        mov_we,
    input  wire        mov_pop,
    input  wire [3:0]  mov_port,
    input  wire        pin_we,
    input  wire [11:0] pin_val,
    input  wire        bank_we,
    input  wire        bank_val,
    input  wire        flag_clr,
    input  wire [3:0]  flag_idx,
    output wire [23:0] flags,
    output wire [31:0] mov_a,     // RX FIFO head
    output wire [31:0] mov_b,     // aligned shift register
    output wire [31:0] mov_c,     // status word (MOV bcnt / pins / pool)
    // pins / pools
    input  wire [3:0]  lane_in,
    input  wire [31:0] pool_in,   // pool -> kit (pool.v header)
    input  wire [7:0]  x_in,
    input  wire [3:0]  sync_in,
    output wire [1:0]  sync_peer,
    output wire [3:0]  sync_out,
    output wire [3:0]  lane_out,
    output wire [3:0]  lane_oe,
    output wire [31:0] to_pool,   // kit -> pool
    output wire [7:0]  to_x,
    output wire        rx_push,
    output wire        irq
);

`include "weave_isa.vh"
`include "weave_cfg.vh"

  localparam NB = CF_KIT_NB;               // field map: isa/weave_cfg.yaml
  wire [NB-1:0] cfg;
  reg  [23:0]   tx_stage;
  cfg_store #(.NB(NB), .AW(5)) u_cfg (.clk(clk), .wr(wr && waddr < CF_KIT_NBYTES), .waddr(waddr),
                                      .wdata(wdata), .q(cfg));
  always @(posedge clk)
    if (wr && waddr >= CF_KIT_R_TX_STAGE_W && waddr <= CF_KIT_R_TX_STAGE_W + 2)
      tx_stage[(waddr - CF_KIT_R_TX_STAGE_W)*8 +: 8] <= wdata;

  wire [23:0] div0   = cfg[CF_KIT_DIV_LSB +: CF_KIT_DIV_W];
  wire [23:0] phase0 = {cfg[CF_KIT_PHASE_LSB +: CF_KIT_PHASE_W], 8'd0};
  wire [1:0]  emode0 = cfg[CF_KIT_EMODE0_LSB +: CF_KIT_EMODE0_W];
  wire [1:0]  emode1 = cfg[CF_KIT_EMODE1_LSB +: CF_KIT_EMODE1_W];
  wire        maj    = cfg[CF_KIT_MAJ_LSB];
  wire [5:0]  bcn    = cfg[CF_KIT_BCN_LSB +: CF_KIT_BCN_W];
  wire [1:0]  bps    = cfg[CF_KIT_BPS_LSB +: CF_KIT_BPS_W];
  wire        msb    = cfg[CF_KIT_MSB_LSB];
  wire [5:0]  len    = cfg[CF_KIT_LEN_LSB +: CF_KIT_LEN_W];
  wire        rxdir  = cfg[CF_KIT_RXDIR_LSB];   // shift register used for RX
  wire        clocked_shift = cfg[CF_KIT_CLOCKED_SHIFT_LSB];
  wire [1:0]  sync_mode = cfg[CF_KIT_SYNC_MODE_LSB +: CF_KIT_SYNC_MODE_W];
  wire        sync_tx = sync_mode == 2'd1, sync_rx = sync_mode == 2'd2;
  wire        sync_target = sync_mode == 2'd3;
  wire        sync_phase = cfg[CF_KIT_SYNC_PHASE_LSB];
  wire        sync_polarity = cfg[CF_KIT_SYNC_POLARITY_LSB];
  wire [3:0]  sync_delay = cfg[CF_KIT_SYNC_DELAY_LSB +: CF_KIT_SYNC_DELAY_W];
  assign sync_peer = cfg[CF_KIT_SYNC_PEER_LSB +: CF_KIT_SYNC_PEER_W];
  reg         bank;
  wire [47:0] route  = bank ? cfg[CF_KIT_ROUTE_B_LSB +: CF_KIT_ROUTE_B_W]     // 16 source muxes x 3, 2 banks
                            : cfg[CF_KIT_ROUTE_A_LSB +: CF_KIT_ROUTE_A_W];
  wire [7:0]  rmisc  = cfg[CF_KIT_MISC_LSB +: CF_KIT_MISC_W];
  wire        tick0, edg0, edg1, sbit, sval, bdone;
  reg         stopped;
  wire        efr     = rmisc[CF_KIT_MISC_EDGE_FRAME];   // edge frame (see the timer below)
  wire        e_start = efr & ~clocked_shift & stopped & edg0;

  // actions for this kit, registered (the sequencer is shared and far away)
  reg [31:0] acts;
  reg        mw, mp;
  reg [3:0]  mport, sp_out, sp_oe;
  reg [31:0] md;
  wire       me = act_kit == ID;
  always @(posedge clk) begin
    if (!rst_n) begin
      acts <= 32'd0; mw <= 1'b0; mp <= 1'b0; stopped <= efr | clocked_shift; bank <= 1'b0;
      sp_out <= 4'd0; sp_oe <= 4'd0;
    end else begin
      acts <= me ? act_in : 32'd0;
      mw   <= me & mov_we;
      mp   <= me & mov_pop;
      if (acts[ACT_TMR_STOP] | ((efr | clocked_shift) & bdone)) stopped <= 1'b1;
      else if (acts[ACT_TMR_RESTART] | e_start) stopped <= 1'b0;
      if (me && bank_we) bank <= bank_val;
      if (me && pin_we) begin
        sp_oe  <= (sp_oe  & ~pin_val[11:8]) | (pin_val[7:4] & pin_val[11:8]);
        sp_out <= (sp_out & ~pin_val[11:8]) | (pin_val[3:0] & pin_val[11:8]);
      end
    end
    md <= mov_data; mport <= mov_port;
  end
  wire mw_tx = mw && mport == MW_TX_PUSH;
  wire mw_sh = mw && mport == MW_SH_LOAD;
  wire mw_rx = mw && mport == MW_RX_PUSH;

  wire [5:0]  bcount;
  wire [7:0]  sout;
  wire [31:0] raw;
  wire [31:0] txf_dout, rxf_dout;
  wire        txf_empty, txf_full, rxf_empty, rxf_full;
  wire [FAW:0] txf_level, rxf_level;

  // line-coder pool (D21)
  wire        p_line = pool_in[0], p_adv = pool_in[1], p_txon = pool_in[2];
  wire        p_rxb  = pool_in[3], p_rxv = pool_in[4], p_rxon = pool_in[5];
  wire        p_hold = pool_in[6], p_kick = pool_in[7];
  wire [6:0]  p_ev   = pool_in[14:8];
  wire        p_dup  = pool_in[15];
  wire [15:0] p_res  = pool_in[31:16];
  wire        rxb    = p_rxon ? p_rxb : sbit;     // RX bit stream into the shift register
  wire        rxv    = p_rxon ? p_rxv : sval;

  // Both kits use the same clock. Send edge strobes across the link and let
  // the receiving kit align them with its synchronized inputs. The link also
  // returns RX space so the controller can reserve room before starting a word.
  localparam [1:0] SYNC_IDLE = 0, SYNC_ARMED = 1, SYNC_CLOCK = 2, SYNC_DRAIN = 3;
  localparam SYNC_MAX_DELAY = 12;
  reg [1:0] sync_state;
  reg [3:0] sync_drain;
  reg sync_selected, sync_reload;
  reg [SYNC_MAX_DELAY-1:0] sync_samples;
  wire sync_abort = sync_tx & acts[ACT_TMR_STOP];
  wire sync_start = sync_tx & (sync_state == SYNC_ARMED) & ~sync_abort & ~txf_empty & ~sync_in[2];
  wire sync_running = sync_tx & (sync_state == SYNC_CLOCK) & ~sync_abort;
  wire sync_finish = sync_tx & (sync_state == SYNC_DRAIN) & (sync_drain == 0) & ~sync_abort;
  wire sync_clear = sync_rx & sync_in[1];
  wire [15:0] sync_taps = {4'b0, sync_samples};
  wire sync_capture = sync_rx & ~sync_clear & sync_taps[sync_delay - 4'd1];

  reg         shift_clock;
  wire count_done;
  // The target works on already synchronized router inputs. Advancing the
  // shared shifter on the sample edge captures RX and prepares the next TX
  // bit. The sampler flop holds the visible TX bit until its launch edge.
  wire target_select = sync_target & ~lane_in[1];
  wire target_sck = lane_in[0] ^ sync_polarity;
  wire target_start = target_select & ~sync_selected;
  wire target_edge = target_select & sync_selected & (target_sck ^ shift_clock);
  wire target_sample = target_edge & (shift_clock == sync_phase);
  wire target_launch = target_edge & (shift_clock != sync_phase);
  wire target_load = target_start | (target_select & count_done);
  wire target_first = ~txf_empty & (msb ? txf_dout[31] : txf_dout[0]);
  // A preload only peeks at TX. Pop once the first bit is actually sampled,
  // including when the controller delivers several words under one select.
  wire target_pop = target_sample & (bcount == 0) & sync_reload;

  wire sync_edge = tick0 & sync_running;
  wire sync_trailing = sync_edge & shift_clock;
  wire sync_last = (bcount + 6'd1) == bcn;
  wire sync_boundary = sync_trailing & sync_last;
  // At a boundary the current word may still be in the RX pipeline. Reserve
  // both slots if it is, by allowing another word only when the FIFO is empty.
  // The preceding word has already drained (at least 4 beats x 4 core clocks).
  wire sync_continue = sync_boundary & ~txf_empty & sync_in[3];
  wire sync_load = sync_start | (sync_continue & ~sync_phase) | (sync_running & sync_reload);
  wire sync_advance = sync_edge & (sync_phase ? ~shift_clock & (bcount != 0) : shift_clock & ~sync_last);
  assign sync_out = {rxf_empty, rxf_full, sync_start | sync_abort, sync_edge & (shift_clock == sync_phase)};

  always @(posedge clk) begin
    if (!rst_n) begin
      sync_selected <= 1'b0;
      sync_reload <= 1'b0;
    end else if (sync_target) begin
      sync_selected <= target_select;
      if (!target_select) sync_reload <= 1'b0;
      else if (target_load) sync_reload <= ~txf_empty;
    end else begin
      sync_selected <= sync_tx & ~sync_abort & ((sync_state == SYNC_CLOCK) | (sync_state == SYNC_DRAIN));
      sync_reload <= sync_continue & sync_phase;
    end
    if (!rst_n || !sync_tx || sync_abort) begin
      sync_state <= SYNC_IDLE;
      sync_drain <= 4'd0;
    end else begin
      case (sync_state)
        SYNC_IDLE: if (acts[ACT_TMR_RESTART]) sync_state <= SYNC_ARMED;
        SYNC_ARMED: if (sync_start) sync_state <= SYNC_CLOCK;
        SYNC_CLOCK: if (sync_boundary && !sync_continue) begin
          sync_state <= SYNC_DRAIN;
          sync_drain <= SYNC_MAX_DELAY;
        end
        SYNC_DRAIN: if (sync_finish) sync_state <= SYNC_IDLE;
                    else sync_drain <= sync_drain - 4'd1;
      endcase
    end
    if (!rst_n || !sync_rx || sync_clear) sync_samples <= 0;
    else sync_samples <= {sync_samples[SYNC_MAX_DELAY-2:0], sync_in[0]};
  end

  // Clocked transfer: one timer tick per half-period, one shift per full period.
  // Shift one core cycle after the trailing edge is generated. The input
  // pipeline gets one more cycle, and MOSI still changes in the idle half.
  wire        stop_clock = ~clocked_shift | stopped | acts[ACT_TMR_STOP] | acts[ACT_TMR_RESTART];
  wire        clock_step = tick0 & ~stop_clock & ~bdone;
  wire        clock_shift = sval & ~shift_clock & ~stop_clock & ~bdone;
  wire        timer_out = sync_tx ? shift_clock ^ sync_polarity : clocked_shift ? shift_clock : tick0;
  always @(posedge clk)
    if (!rst_n) shift_clock <= 1'b0;
    else if (sync_target) shift_clock <= target_sck;
    else if (sync_tx ? !sync_running : stop_clock) shift_clock <= 1'b0;
    else if (sync_tx ? sync_edge : clock_step) shift_clock <= ~shift_clock;

  // lane_in at 6-9: reachable by both edge inputs (smx0: 0-7, smx1: 3-10)
  // and the sampler (smx2: 6-13)
  wire [15:0] cand = `CF_KIT_CAND;           // order: kit.candidates in isa/weave_cfg.yaml
  reg  [15:0] smx;
  integer m;
  always @(posedge clk)
    for (m = 0; m < 16; m = m + 1)
      smx[m] <= cand[(m * 3 + route[m*3 +: 3]) % 16];

  // Edge frame (misc edge_frame): while the timer is stopped, edge 0 restarts it
  // (start bit; fixed latency, no sequencer in the loop) and bdone stops it again.
  wire baud_en = sync_tx ? sync_start | sync_running :
                 rmisc[CF_KIT_MISC_TMR_ON] & (~stopped | acts[ACT_TMR_RESTART] | e_start) & ~p_hold;
  wire baud_restart = sync_tx ? sync_start :
                      acts[ACT_TMR_RESTART] | e_start | p_kick | (smx[15] & rmisc[CF_KIT_MISC_SMX15_RESTART]);
  blk_baud u_b0 (.clk(clk), .rst_n(rst_n), .en(baud_en), .restart(baud_restart),
                 .cfg_scale4(cfg[CF_KIT_TIMER_SCALE4_LSB]),
                 .cfg_div(div0), .cfg_phase(phase0), .tick(tick0));
  blk_edge u_e0 (.clk(clk), .rst_n(rst_n), .din(smx[0]), .cfg_mode(emode0), .edge_o(edg0));
  blk_edge u_e1 (.clk(clk), .rst_n(rst_n), .din(smx[1]), .cfg_mode(emode1), .edge_o(edg1));
  blk_sampler u_s (.clk(clk), .rst_n(rst_n),
                   .din(sync_target ? (target_start ? target_first : sout[0]) : smx[2]),
                   .tick(sync_target ? (target_start | target_launch) : clocked_shift ? clock_step : tick0),
                   .cfg_maj(maj & ~sync_target),
                   .bit_out(sbit), .bit_valid(sval));
  wire count_step = (rxdir ? rxv : p_txon ? p_adv : sval) | (smx[14] & rmisc[CF_KIT_MISC_BC_SMX14]);
  wire shift_step = rxdir ? rxv : p_txon ? p_adv : tick0 & rmisc[CF_KIT_MISC_TX_SHIFT_TICK];
  assign bdone = sync_tx ? sync_finish : count_done;
  blk_bitcnt u_bc (.clk(clk), .rst_n(rst_n), .clear(acts[ACT_BC_CLEAR] | sync_start | sync_clear | target_start),
                   .inc(sync_tx ? sync_trailing : sync_rx ? sync_capture : sync_target ? target_sample :
                        clocked_shift ? clock_shift : count_step),
                   .cfg_n(bcn), .count(bcount), .done(count_done));

  wire sh_load_tx = (acts[ACT_SH_LOAD_TX] & ~txf_empty) | sync_load;
  wire auto_commit = count_done & ~sync_tx & ~sync_clear & ~cfg[CF_KIT_MANUAL_RX_COMMIT_LSB];
  wire sh_clear = acts[ACT_SH_CLEAR] | sync_clear | (sync_rx & auto_commit) | (target_load & txf_empty);
  wire sin0 = sync_target ? lane_in[2] : (clocked_shift | sync_rx) ? smx[2] : rxb;
  // Linked dual/quad receive samples the synchronized router lanes together.
  wire [7:0] shift_in = (sync_rx && bps != 0) ? {4'b0, lane_in} :
                        {smx[3], smx[4], smx[5], smx[6], smx[7], smx[8], smx[9], sin0};
  wire [31:0] aligned;
  blk_shift u_sh (.clk(clk), .rst_n(rst_n), .load(sh_load_tx | mw_sh | sh_clear | target_load),
                  .load_data(mw_sh ? md : sh_clear ? 32'd0 : txf_dout),
                  .shift(acts[ACT_SH_STEP] | (sync_tx ? sync_advance : sync_rx ? sync_capture :
                         sync_target ? target_sample : clocked_shift ? clock_shift : shift_step)),
                  .sin(shift_in),
                  .cfg_bps(bps), .cfg_msb_first(msb), .cfg_len(len),
                  .sout(sout), .par_out(aligned), .raw(raw));

  wire tx_fifo_pop;
  weave_tx_dup u_tx_dup (.clk(clk), .rst_n(rst_n), .flush(acts[ACT_TX_FLUSH]),
                         .empty(txf_empty), .request(p_dup), .pop(sh_load_tx | target_pop),
                         .fifo_pop(tx_fifo_pop));
  blk_fifo #(.WIDTH(32), .AW(FAW)) u_txf (
      .clk(clk), .rst_n(rst_n), .flush(acts[ACT_TX_FLUSH]),
      .push((wr && waddr == CF_KIT_R_TX_PUSH_W) | mw_tx), .din(mw_tx ? md : {tx_stage, wdata}),
      .pop(tx_fifo_pop), .dout(txf_dout), .empty(txf_empty), .full(txf_full), .level(txf_level));
  blk_fifo #(.WIDTH(32), .AW(FAW)) u_rxf (
      .clk(clk), .rst_n(rst_n), .flush(acts[ACT_RX_FLUSH]),
      .push(auto_commit | mw_rx | acts[ACT_RX_COMMIT]), .din(mw_rx ? md : aligned),
      .pop((wr && waddr == CF_KIT_R_RX_POP_W) | mp), .dout(rxf_dout), .empty(rxf_empty), .full(rxf_full), .level(rxf_level));

  // ISA flags 0-15: sticky events (cleared by the bound thread), 16-23: live levels
  wire [15:0] events = {p_ev[6], x_in[2:0], p_ev[5:0], x_in[3], bdone, sval, edg1, edg0, tick0};
  reg  [15:0] sticky;
  always @(posedge clk)
    if (!rst_n) sticky <= 16'd0;
    else sticky <= (sticky | events) & ~((16'd1 << flag_idx) & {16{flag_clr && me}});  // AND, not a
                                         // shifted enable: an X index with no clear stays a no-op in sim
  assign flags = {lane_in, rxf_full, rxf_empty, txf_full, txf_empty, sticky};

  assign mov_a    = rxf_dout;
  assign mov_b    = aligned;
  assign mov_c    = {p_res, 2'b00, bcount, txf_level[FAW:0], rxf_level[FAW:0], lane_in};
  assign lane_out = sync_tx ? {smx[13:11], ~sync_selected} : sync_target ? {2'b00, sbit, 1'b0} :
                    rmisc[CF_KIT_MISC_SEQ_PINS] ? sp_out : smx[13:10];
  wire seq_oe = rmisc[CF_KIT_MISC_SEQ_PINS] | (sync_tx & cfg[CF_KIT_SYNC_SEQ_OE_LSB]);
  assign lane_oe  = sync_target ? {2'b00, sync_selected, 1'b0} : seq_oe ? sp_oe :
                    ({smx[12:11], smx[13], smx[10]} | {4{rmisc[CF_KIT_MISC_OE_ALL]}});
  assign to_pool  = {md[15:0], mw && mport == MW_POOL_IN, acts[ACT_CODER_RESET:ACT_CRC_INIT],
                     sval, sbit, smx[2], tick0, sout[0]};
  assign to_x     = {acts[ACT_XTMR1_RESTART], acts[ACT_XSH1_LOAD], acts[ACT_XSH1_STEP], acts[ACT_PAT_ARM],
                     sval, sbit, tick0, smx[15]};
  assign rx_push  = auto_commit;
  assign irq      = ~rxf_empty & rmisc[CF_KIT_MISC_RX_IRQ];

  always @(posedge clk) begin
    case (raddr)   // status only: config is write-only (host keeps a shadow)
      CF_KIT_R_STATUS_R:      rdata <= {2'b0, txf_empty, txf_full, rxf_empty, rxf_full, bdone, sval};
      CF_KIT_R_RX_WORD_R:     rdata <= rxf_dout[7:0];
      CF_KIT_R_RX_WORD_R + 1: rdata <= rxf_dout[15:8];
      CF_KIT_R_RX_WORD_R + 2: rdata <= rxf_dout[23:16];
      CF_KIT_R_RX_WORD_R + 3: rdata <= rxf_dout[31:24];
      CF_KIT_R_SH_CHECK_R:    rdata <= raw[7:0] ^ raw[15:8] ^ raw[23:16] ^ raw[31:24] ^ sout;
      CF_KIT_R_BCOUNT_R:      rdata <= {bcount, edg0, edg1};
      default: rdata <= {txf_level[FAW:0], rxf_level[FAW:0]};
    endcase
  end

endmodule

// Preserve the replay gate as a synthesis boundary. Flattening it into the
// FIFO control allowed X values to reach the mapped FIFO during configuration.
(* keep_hierarchy *) module weave_tx_dup (
    input wire clk, rst_n, flush, empty, request, pop,
    output wire fifo_pop
);
  reg pending;
  wire retain = pending | request;

  assign fifo_pop = pop & ~retain;
  always @(posedge clk)
    if (!rst_n || flush || empty || pop) pending <= 1'b0;
    else pending <= retain;
endmodule
