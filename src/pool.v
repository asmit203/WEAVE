/*
 * SPDX-License-Identifier: Apache-2.0
 * WEAVE line-coder pool, WIRING v0: one copy of the shared pool (CRC, NRZI, biphase,
 * stuffer, pulse codec, fault injector, + symbol LUT when WITH_LUT) with its
 * config table and the lane-allocation muxes. Each unit has an owner lane
 * (2 bits); it takes that lane's 8 `to_pool` bits and drives that lane's
 * `pool_in` bits. The unit outputs are XORed onto the owner's 8 bits, which
 * only works with one unit per kit: the M3 pool interface replaces this.
 *
 * Config bytes: 0x00-0x3F unit config (512 bits), 0x40-0x5F LUT table.
 */
`default_nettype none

module weave_pool #(
    parameter L        = 4,
    parameter WITH_LUT = 1,
    parameter FI2      = 1,    // second fault injector (own 64-bit config at 0x60-0x67)
    parameter CFG_RB   = 1     // 0: config is write-only (status readback only)
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         wr,
    input  wire [6:0]   waddr,
    input  wire [7:0]   wdata,
    input  wire [6:0]   raddr,
    output reg  [7:0]   rdata,
    input  wire [8*L-1:0] from_lanes,
    output wire [8*L-1:0] to_lanes
);

  localparam NB = 464;
  wire [NB-1:0] cfg;
  cfg_store #(.NB(NB), .AW(7)) u_cfg (.clk(clk), .wr(wr && waddr < 7'd58), .waddr(waddr),
                                      .wdata(wdata), .q(cfg));

  // field map
  wire [5:0]   crc_w    = cfg[5:0];
  wire [31:0]  crc_poly = cfg[37:6];
  wire [31:0]  crc_init = cfg[69:38];
  wire [31:0]  crc_xo   = cfg[101:70];
  wire [31:0]  crc_chk  = cfg[133:102];
  wire         crc_ref  = cfg[134];
  wire [1:0]   nz_cfg   = cfg[136:135];
  wire [1:0]   bp_mode  = cfg[138:137];
  wire         bp_pol   = cfg[139];
  wire [7:0]   bp_vpat  = cfg[147:140];
  wire         bp_idle  = cfg[148];
  wire         st_rx    = cfg[149];
  wire [3:0]   st_n     = cfg[153:150];
  wire         st_val   = cfg[154];
  wire         st_any   = cfg[155];
  wire [159:0] pc_seg   = cfg[315:156];
  wire [2:0]   pc_misc  = cfg[318:316];
  wire [9:0]   pc_thr0  = cfg[328:319];
  wire [9:0]   pc_thr1  = cfg[338:329];
  wire [9:0]   pc_thr2  = cfg[348:339];
  wire [9:0]   pc_min   = cfg[358:349];
  wire [9:0]   pc_max   = cfg[368:359];
  wire [9:0]   pc_idle  = cfg[378:369];
  wire [2:0]   fi_type  = cfg[381:379];
  wire [7:0]   fi_pos   = cfg[389:382];
  wire [7:0]   fi_mag   = cfg[397:390];
  wire [7:0]   fi_len   = cfg[405:398];
  wire [3:0]   fi_rep   = cfg[409:406];
  wire         fi_rand  = cfg[410];
  wire [7:0]   fi_rmask = cfg[418:411];
  wire [15:0]  fi_seed  = cfg[434:419];
  wire         fi_idle  = cfg[435];
  wire         fi_byp   = cfg[436];
  wire         lut_rev  = cfg[437];
  wire [7:0]   lut_mask = cfg[445:438];
  wire [13:0]  owner    = cfg[459:446];   // 7 units x 2 bits
  wire         seed_ld  = wr && waddr == 7'h3F;

  // lane allocation: unit u listens to lane owner[u]
  function [7:0] pick(input [8*L-1:0] v, input [1:0] o);
    pick = v[(o % L) * 8 +: 8];
  endfunction
  wire [7:0] s_crc = pick(from_lanes, owner[1:0]);
  wire [7:0] s_nz  = pick(from_lanes, owner[3:2]);
  wire [7:0] s_bp  = pick(from_lanes, owner[5:4]);
  wire [7:0] s_st  = pick(from_lanes, owner[7:6]);
  wire [7:0] s_pc  = pick(from_lanes, owner[9:8]);
  wire [7:0] s_fi  = pick(from_lanes, owner[11:10]);
  wire [7:0] s_lt  = pick(from_lanes, owner[13:12]);

  // units  (to_pool bits: [0] data bit [1] tick [2] sampled bit [3] valid
  //         [4] done [5..7] sequencer-routed strobes)
  wire [31:0] crc, crc_out;
  wire        crc_bit, crc_ok;
  blk_crc u_crcb (.clk(clk), .rst_n(rst_n), .clear(s_crc[5]), .bit_in(s_crc[2]), .bit_valid(s_crc[3]),
                  .shift_out(s_crc[6]), .cfg_width(crc_w), .cfg_poly(crc_poly), .cfg_init(crc_init),
                  .cfg_xorout(crc_xo), .cfg_check(crc_chk), .cfg_refout(crc_ref),
                  .crc(crc), .crc_out(crc_out), .bit_out(crc_bit), .crc_ok(crc_ok));

  wire nz_lvl, nz_bit, nz_v;
  blk_nrzi u_nz (.clk(clk), .rst_n(rst_n), .clear(s_nz[5]), .bit_in(s_nz[0]), .bit_valid(s_nz[3]),
                 .cfg_toggle_on(nz_cfg[0]), .cfg_idle(nz_cfg[1]), .level(nz_lvl), .bit_out(nz_bit), .out_valid(nz_v));

  wire bp_lvl, bp_need, bp_bit, bp_v, bp_cv, bp_hc, bp_hv;
  blk_biphase u_bp (.clk(clk), .rst_n(rst_n), .clear(s_bp[5]), .half(s_bp[1]), .bit_in(s_bp[0]),
                    .viol(s_bp[6]), .level(bp_lvl), .need_bit(bp_need), .line_in(s_bp[2]),
                    .bit_out(bp_bit), .out_valid(bp_v), .code_viol(bp_cv), .hc_out(bp_hc), .hc_valid(bp_hv),
                    .cfg_mode(bp_mode), .cfg_pol(bp_pol), .cfg_vpat(bp_vpat), .cfg_idle(bp_idle));

  wire st_bit, st_v, st_stall, st_err, fi_inh;
  blk_stuff u_st (.clk(clk), .rst_n(rst_n), .clear(s_st[5]), .bit_in(s_st[0]), .bit_valid(s_st[3]),
                  .inhibit(fi_inh), .cfg_rx(st_rx), .cfg_n(st_n), .cfg_val(st_val), .cfg_any(st_any),
                  .bit_out(st_bit), .out_valid(st_v), .stall(st_stall), .stuff_err(st_err));

  wire       pc_rdy, pc_done, pc_lvl, pc_rv, pc_err, pc_idle_o, pc_wl, pc_wv;
  wire [1:0] pc_sym;
  wire [9:0] pc_w;
  blk_pulse u_pc (.clk(clk), .rst_n(rst_n), .clear(s_pc[5]), .tick(s_pc[1]),
                  .sym_in(s_pc[7:6]), .sym_valid(s_pc[3]), .ready(pc_rdy), .sym_done(pc_done), .level(pc_lvl),
                  .line_in(s_pc[2]), .sym_out(pc_sym), .rx_valid(pc_rv), .pulse_err(pc_err), .idle(pc_idle_o),
                  .width(pc_w), .width_lvl(pc_wl), .width_valid(pc_wv),
                  .cfg_seg(pc_seg), .cfg_symw(pc_misc[0]), .cfg_idle(pc_misc[1]), .cfg_cls_lvl(pc_misc[2]),
                  .cfg_thr0(pc_thr0), .cfg_thr1(pc_thr1), .cfg_thr2(pc_thr2),
                  .cfg_min(pc_min), .cfg_max(pc_max), .cfg_idle_t(pc_idle));

  wire fi_line, fi_hold, fi_kick, fi_dup, fi_act, fi_done;
  blk_fault u_fi (.clk(clk), .rst_n(rst_n), .arm(s_fi[5]), .trig(s_fi[4]), .bit_tick(s_fi[1]),
                  .line_in(s_fi[0]), .line_out(fi_line), .tmr_hold(fi_hold), .tmr_kick(fi_kick),
                  .stuff_inh(fi_inh), .dup(fi_dup), .active(fi_act), .fault_done(fi_done),
                  .cfg_type(fi_type), .cfg_pos(fi_pos), .cfg_mag(fi_mag), .cfg_len(fi_len),
                  .cfg_repeat(fi_rep), .cfg_rand(fi_rand), .cfg_rmask(fi_rmask), .cfg_seed(fi_seed),
                  .cfg_seed_load(seed_ld), .cfg_idle(fi_idle), .cfg_bypass(fi_byp));

  wire [7:0] lt_out;
  wire       lt_v, lt_miss;
  generate if (WITH_LUT) begin : g_lut
    reg [4:0] lsh;
    always @(posedge clk) if (s_lt[3]) lsh <= {lsh[3:0], s_lt[0]};
    blk_lut u_lt_i (.clk(clk), .rst_n(rst_n), .wr(wr && waddr[6:5] == 2'b10), .waddr(waddr[4:0]),
                    .wdata(wdata), .in(lsh), .valid(s_lt[4]), .cfg_miss7(lut_rev), .cfg_mask(lut_mask),
                    .out(lt_out), .out_valid(lt_v), .lut_miss(lt_miss));
  end else begin : g_nolut
    assign lt_out = 8'd0; assign lt_v = 1'b0; assign lt_miss = 1'b0;
  end endgenerate

  // optional second fault injector
  wire [7:0] o_fi2;
  wire [1:0] fi2_own;
  generate if (FI2) begin : g_fi2
    wire [63:0] c2;
    cfg_store #(.NB(64), .AW(3)) u_cfg2 (.clk(clk), .wr(wr && waddr[6:3] == 4'b1100), .waddr(waddr[2:0]),
                                         .wdata(wdata), .q(c2));
    wire [7:0] s_fi2 = pick(from_lanes, c2[63:62]);
    wire f_line, f_hold, f_kick, f_inh, f_dup, f_act, f_done;
    blk_fault u_fi2 (.clk(clk), .rst_n(rst_n), .arm(s_fi2[5]), .trig(s_fi2[4]), .bit_tick(s_fi2[1]),
                     .line_in(s_fi2[0]), .line_out(f_line), .tmr_hold(f_hold), .tmr_kick(f_kick),
                     .stuff_inh(f_inh), .dup(f_dup), .active(f_act), .fault_done(f_done),
                     .cfg_type(c2[2:0]), .cfg_pos(c2[10:3]), .cfg_mag(c2[18:11]), .cfg_len(c2[26:19]),
                     .cfg_repeat(c2[30:27]), .cfg_rand(c2[31]), .cfg_rmask(c2[39:32]), .cfg_seed(c2[55:40]),
                     .cfg_seed_load(wr && waddr == 7'h67), .cfg_idle(c2[56]), .cfg_bypass(c2[57]));
    assign o_fi2 = {f_line, f_hold, f_kick, f_dup, f_act, f_done, f_inh, 1'b0};
    assign fi2_own = c2[63:62];
  end else begin : g_nofi2
    assign o_fi2 = 8'd0; assign fi2_own = 2'd0;
  end endgenerate

  // unit outputs back to their owner lane (8 bits per lane)
  wire [7:0] o_crc = {crc_ok, crc_bit, 6'd0};
  wire [7:0] o_nz  = {2'd0, nz_lvl, nz_bit, nz_v, 3'd0};
  wire [7:0] o_bp  = {bp_hc, bp_hv, bp_cv, bp_lvl, bp_need, bp_bit, bp_v, 1'b0};
  wire [7:0] o_st  = {st_err, st_stall, st_bit, st_v, 4'd0};
  wire [7:0] o_pc  = {pc_sym, pc_rv, pc_err, pc_idle_o, pc_lvl, pc_rdy, pc_done};
  wire [7:0] o_fi  = {fi_line, fi_hold, fi_kick, fi_dup, fi_act, fi_done, 2'd0};
  wire [7:0] o_lt  = {lt_v, lt_miss, lt_out[5:0]};

  genvar g;
  generate for (g = 0; g < L; g = g + 1) begin : g_ret
    assign to_lanes[g*8 +: 8] =
        ({8{owner[1:0]   == g}} & o_crc) ^ ({8{owner[3:2]   == g}} & o_nz) ^
        ({8{owner[5:4]   == g}} & o_bp)  ^ ({8{owner[7:6]   == g}} & o_st) ^
        ({8{owner[9:8]   == g}} & o_pc)  ^ ({8{owner[11:10] == g}} & o_fi) ^
        ({8{owner[13:12] == g}} & o_lt)  ^ ({8{fi2_own == g}} & o_fi2);
  end endgenerate

  always @(posedge clk) begin
    if (CFG_RB && raddr < 7'd58) rdata <= cfg[raddr[5:0]*8 +: 8];
    else case (raddr[3:0])
      4'h0: rdata <= crc_out[7:0];
      4'h1: rdata <= crc_out[15:8];
      4'h2: rdata <= crc_out[23:16];
      4'h3: rdata <= crc_out[31:24] ^ crc[31:24];
      4'h4: rdata <= pc_w[7:0];
      4'h5: rdata <= {pc_wl, pc_wv, 4'd0, pc_w[9:8]};
      4'h6: rdata <= lt_out;
      default: rdata <= {st_bit, nz_bit, bp_bit, fi_line, pc_lvl, bp_lvl, nz_lvl, crc_ok};
    endcase
  end

endmodule
