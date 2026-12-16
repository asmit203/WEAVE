# SPDX-License-Identifier: Apache-2.0
"""Cycle-accurate Python model of one WEAVE protocol kit (src/kit.v with
blk_baud, blk_edge, blk_sampler, blk_bitcnt, blk_shift, 2 x blk_fifo).

step(**inputs) advances one clock; outputs() gives the kit's combinational
outputs from the current state and inputs. Names follow the RTL. Flops the
RTL does not reset (config, TX stage, FIFO memories, md/mport) start at 0:
tests initialise them.

Inputs: rst_n, wr, waddr, wdata, raddr, act_in, act_kit, mov_data, mov_we,
mov_pop, mov_port, pin_we, pin_val, bank_we, bank_val, flag_clr, flag_idx,
lane_in, pool_in, x_in.
"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "isa"))
import weave_isa as I  # noqa: E402

A = I.ACTIONS
MW = I.MOV_WRITE
M32 = 0xFFFFFFFF
INPUTS = ("rst_n", "wr", "waddr", "wdata", "raddr", "act_in", "act_kit", "mov_data", "mov_we",
          "mov_pop", "mov_port", "pin_we", "pin_val", "bank_we", "bank_val", "flag_clr", "flag_idx",
          "lane_in", "pool_in", "x_in")


def b(v, lo, n=1):
    return (v >> lo) & ((1 << n) - 1)


class Fifo:
    def __init__(self, aw):
        self.aw = aw
        self.mem = [0] * (1 << aw)
        self.wp = self.rp = 0

    def reset(self):
        self.wp = self.rp = 0

    @property
    def level(self):
        return (self.wp - self.rp) & ((2 << self.aw) - 1)

    @property
    def empty(self):
        return int(self.wp == self.rp)

    @property
    def full(self):
        return int(self.level == (1 << self.aw))

    @property
    def dout(self):
        return self.mem[self.rp & ((1 << self.aw) - 1)]

    def next(self, rst_n, flush, push, din, pop):
        """Returns a commit function (all reads use the current state)."""
        do_push = push and not self.full
        do_pop = pop and not self.empty
        wp, rp, m = self.wp, self.rp, (2 << self.aw) - 1

        def commit():
            if do_push:
                self.mem[wp & ((1 << self.aw) - 1)] = din & M32
            if not rst_n or flush:
                self.wp = self.rp = 0
            else:
                self.wp = (wp + 1) & m if do_push else wp
                self.rp = (rp + 1) & m if do_pop else rp
        return commit


class KitModel:
    NB = 208

    def __init__(self, kid=0, faw=1):
        self.id, self.faw = kid, faw
        self.cfg = 0
        self.tx_stage = 0
        self.md = self.mport = 0
        self.txf, self.rxf = Fifo(faw), Fifo(faw)
        self.rdata = 0
        self.reset()

    def reset(self):
        self.acts = self.mw = self.mp = self.stopped = self.bank = 0
        self.sp_out = self.sp_oe = 0
        self.smx = 0                                   # smx flops have no reset
        self.acc = self.tick0 = 0                      # blk_baud
        self.prev0 = self.prev1 = 1                    # blk_edge
        self.edg0 = self.edg1 = 0
        self.hist, self.sbit, self.sval = 3, 1, 0      # blk_sampler
        self.bcount = self.bdone = 0                   # blk_bitcnt
        self.sh = 0                                    # blk_shift
        self.sticky = 0
        self.txf.reset()
        self.rxf.reset()

    # ------------------------------------------------------------------ config fields
    def f(self, lo, n=1):
        return b(self.cfg, lo, n)

    @property
    def route(self):
        return self.f(160, 48) if self.bank else self.f(81, 48)

    def sout(self):
        bps, msb, sh = self.f(51, 2), self.f(53), self.sh
        if msb:
            return sh >> (32 - (1, 2, 4, 8)[bps])
        return sh & 0xFF

    def aligned(self):
        msb, ln, sh = self.f(53), self.f(54, 6), self.sh
        if msb:
            return sh
        if ln == 0:
            return 0
        return sh >> ((32 - ln) & 0x1F)

    # ------------------------------------------------------------------ outputs
    def comb(self, i):
        """Combinational values from state + inputs (dict)."""
        c = {}
        pool = i["pool_in"]
        c["p_line"], c["p_adv"], c["p_txon"] = b(pool, 0), b(pool, 1), b(pool, 2)
        c["p_rxb"], c["p_rxv"], c["p_rxon"] = b(pool, 3), b(pool, 4), b(pool, 5)
        c["p_hold"], c["p_kick"], c["p_ev"], c["p_res"] = b(pool, 6), b(pool, 7), b(pool, 8, 7), b(pool, 16, 16)
        c["rxb"] = c["p_rxb"] if c["p_rxon"] else self.sbit
        c["rxv"] = c["p_rxv"] if c["p_rxon"] else self.sval
        c["sout"] = self.sout()
        c["aligned"] = self.aligned()
        return c

    def outputs(self, i):
        c = self.comb(i)
        rm, smx, acts, md = self.f(129, 8), self.smx, self.acts, self.md
        lane_in = i["lane_in"]
        o = {}
        o["flags"] = (lane_in << 20) | (self.rxf.full << 19) | (self.rxf.empty << 18) | \
                     (self.txf.full << 17) | (self.txf.empty << 16) | self.sticky
        o["mov_a"] = self.rxf.dout
        o["mov_b"] = c["aligned"]
        lw = self.faw + 1
        o["mov_c"] = (c["p_res"] << 16) | (self.bcount << 8) | (self.txf.level << (4 + lw)) | \
                     (self.rxf.level << 4) | lane_in
        if b(rm, 6):
            o["lane_out"], o["lane_oe"] = self.sp_out, self.sp_oe
        else:
            o["lane_out"] = b(smx, 10, 4)
            o["lane_oe"] = ((b(smx, 11, 2) << 2) | (b(smx, 13) << 1) | b(smx, 10)) | (0xF if b(rm, 4) else 0)
        o["to_pool"] = ((md & 0xFFFF) << 16) | (int(self.mw and self.mport == MW["pool_in"]) << 15) | \
                       (b(acts, A["crc_init"], 10) << 5) | (self.sval << 4) | (self.sbit << 3) | \
                       (b(smx, 2) << 2) | (self.tick0 << 1) | (c["sout"] & 1)
        o["to_x"] = (b(acts, A["xtmr1_restart"]) << 7) | (b(acts, A["xsh1_load"]) << 6) | \
                    (b(acts, A["xsh1_step"]) << 5) | (b(acts, A["pat_arm"]) << 4) | \
                    (self.sval << 3) | (self.sbit << 2) | (self.tick0 << 1) | b(smx, 15)
        o["rx_push"] = self.bdone
        o["irq"] = int(not self.rxf.empty) & b(rm, 5)
        o["rdata"] = self.rdata
        return o

    # ------------------------------------------------------------------ one clock
    def step(self, **i):
        for k in INPUTS:
            i.setdefault(k, 0)
        rst_n = i["rst_n"]
        c = self.comb(i)
        acts, smx, rm, md, mport = self.acts, self.smx, self.f(129, 8), self.md, self.mport
        me = i["act_kit"] == self.id
        mw_tx = self.mw and mport == MW["tx_push"]
        mw_sh = self.mw and mport == MW["sh_load"]
        mw_rx = self.mw and mport == MW["rx_push"]
        act = lambda n: b(acts, A[n])  # noqa: E731
        rxdir, p_txon = self.f(60), c["p_txon"]

        # cand / source muxes
        lane_in, x_in = i["lane_in"], i["x_in"]
        cand = (b(x_in, 4, 4) << 12) | (c["p_line"] << 11) | (self.tick0 << 10) | (lane_in << 6) | \
               (c["p_rxv"] << 5) | ((c["sout"] & 1) << 4) | (c["rxb"] << 3) | (self.sbit << 2) | \
               ((c["sout"] & 1) << 1) | c["p_line"]
        route = self.route
        smx_n = sum(b(cand, (m * 3 + b(route, 3 * m, 3)) % 16) << m for m in range(16))

        # blk_baud
        en = b(rm, 0) and (not self.stopped or act("tmr_restart")) and not c["p_hold"]
        restart = act("tmr_restart") or c["p_kick"] or (b(smx, 15) and b(rm, 1))
        div, phase = self.f(0, 24), self.f(24, 16) << 8
        if not rst_n or not en:
            acc_n, tick_n = 0, 0
        elif restart:
            acc_n, tick_n = phase, 0
        else:
            nxt = self.acc + 256
            wrap = nxt >= div
            acc_n = ((nxt & 0xFFFFFF) - div) & 0xFFFFFF if wrap else nxt & 0xFFFFFF
            tick_n = int(wrap)

        # blk_edge x2
        def edge(din, prev, mode):
            return int((b(mode, 0) and din and not prev) or (b(mode, 1) and not din and prev))
        d0, d1 = b(smx, 0), b(smx, 1)
        edg0_n, edg1_n = edge(d0, self.prev0, self.f(40, 2)), edge(d1, self.prev1, self.f(42, 2))

        # blk_sampler
        din, h = b(smx, 2), self.hist
        maj = (din & h) | (din & (h >> 1)) | ((h & 1) & (h >> 1))
        maj &= 1
        hist_n = ((h << 1) | din) & 3
        sval_n = self.tick0
        sbit_n = ((maj if self.f(44) else din) if self.tick0 else self.sbit)

        # blk_bitcnt
        inc = (c["rxv"] if rxdir else (c["p_adv"] if p_txon else self.sval)) or (b(smx, 14) and b(rm, 2))
        last = ((self.bcount + 1) & 0x3F) == self.f(45, 6)
        if not rst_n or act("bc_clear"):
            bc_n, bd_n = 0, 0
        else:
            bd_n = int(bool(inc and last))
            bc_n = (0 if last else (self.bcount + 1) & 0x3F) if inc else self.bcount

        # blk_shift
        txf_pop = act("sh_load_tx") and not self.txf.empty
        load = txf_pop or mw_sh or act("sh_clear")
        load_data = md if mw_sh else (0 if act("sh_clear") else self.txf.dout)
        shift = act("sh_step") or (c["rxv"] if rxdir else (c["p_adv"] if p_txon else (self.tick0 and b(rm, 3))))
        sin = (b(smx, 3) << 7) | (b(smx, 4) << 6) | (b(smx, 5) << 5) | (b(smx, 6) << 4) | \
              (b(smx, 7) << 3) | (b(smx, 8) << 2) | (b(smx, 9) << 1) | c["rxb"]
        nb = (1, 2, 4, 8)[self.f(51, 2)]
        if self.f(53):
            sh_nxt = ((self.sh << nb) | (sin & ((1 << nb) - 1))) & M32
        else:
            sh_nxt = ((sin & ((1 << nb) - 1)) << (32 - nb)) | (self.sh >> nb)
        if not rst_n:
            sh_n = 0
        elif load:
            sh_n = load_data & M32
        elif shift:
            sh_n = sh_nxt
        else:
            sh_n = self.sh

        # FIFOs
        wr, waddr, wdata = i["wr"], i["waddr"], i["wdata"]
        tx_commit = self.txf.next(rst_n, act("tx_flush"), (wr and waddr == 29) or mw_tx,
                                  md if mw_tx else (self.tx_stage << 8) | wdata, txf_pop)
        rx_commit = self.rxf.next(rst_n, act("rx_flush"), self.bdone or mw_rx or act("rx_commit"),
                                  md if mw_rx else c["aligned"], (wr and waddr == 30) or self.mp)

        # sticky flags
        pe = c["p_ev"]
        events = (b(pe, 6) << 15) | (b(x_in, 0, 3) << 12) | (b(pe, 0, 6) << 6) | (b(x_in, 3) << 5) | \
                 (self.bdone << 4) | (self.sval << 3) | (self.edg1 << 2) | (self.edg0 << 1) | self.tick0
        clrm = ((int(bool(i["flag_clr"] and me)) << i["flag_idx"]) & 0xFFFF)
        sticky_n = 0 if not rst_n else (self.sticky | events) & ~clrm & 0xFFFF

        # rdata (registered status read)
        ra = i["raddr"]
        if ra == 20:
            rd_n = (self.txf.empty << 5) | (self.txf.full << 4) | (self.rxf.empty << 3) | \
                   (self.rxf.full << 2) | (self.bdone << 1) | self.sval
        elif 24 <= ra <= 27:
            rd_n = b(self.rxf.dout, (ra - 24) * 8, 8)
        elif ra == 28:
            r = self.sh
            rd_n = (r ^ (r >> 8) ^ (r >> 16) ^ (r >> 24) ^ c["sout"]) & 0xFF
        elif ra == 29:
            rd_n = (self.bcount << 2) | (self.edg0 << 1) | self.edg1
        else:
            rd_n = (self.txf.level << (self.faw + 1)) | self.rxf.level

        # config / TX stage (no reset)
        cfg_n, txs_n = self.cfg, self.tx_stage
        if wr and waddr < 26:
            cfg_n = (cfg_n & ~(0xFF << (8 * waddr))) | (wdata << (8 * waddr))
        if wr and 26 <= waddr <= 28:
            s = 8 * (waddr - 26)
            txs_n = (txs_n & ~(0xFF << s)) | (wdata << s)

        # ---------------- commit
        if not rst_n:
            self.reset()
        else:
            self.acts = i["act_in"] if me else 0
            self.mw = int(bool(me and i["mov_we"]))
            self.mp = int(bool(me and i["mov_pop"]))
            if act("tmr_stop"):
                self.stopped = 1
            elif act("tmr_restart"):
                self.stopped = 0
            if me and i["bank_we"]:
                self.bank = i["bank_val"] & 1
            if me and i["pin_we"]:
                pv = i["pin_val"]
                mask = b(pv, 8, 4)
                self.sp_oe = (self.sp_oe & ~mask & 0xF) | (b(pv, 4, 4) & mask)
                self.sp_out = (self.sp_out & ~mask & 0xF) | (b(pv, 0, 4) & mask)
            self.acc, self.tick0 = acc_n, tick_n
            self.prev0, self.prev1, self.edg0, self.edg1 = d0, d1, edg0_n, edg1_n
            self.hist, self.sbit, self.sval = hist_n, sbit_n, sval_n
            self.bcount, self.bdone = bc_n, bd_n
            self.sh = sh_n
            self.sticky = sticky_n
        tx_commit()                        # FIFO pointers reset inside; memory writes are not gated
        rx_commit()
        self.smx = smx_n
        self.md, self.mport = i["mov_data"] & M32, i["mov_port"]
        self.cfg, self.tx_stage = cfg_n, txs_n
        self.rdata = rd_n
