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
import weave_cfg as C  # noqa: E402
import weave_isa as I  # noqa: E402

KF = C.BLOCKS["kit"]["fields"]                 # name -> (lsb, width, array)
MISC = C.BLOCKS["kit"]["bits_of"]["misc"]      # misc bit names

A = I.ACTIONS
MW = I.MOV_WRITE
M32 = 0xFFFFFFFF
INPUTS = ("rst_n", "wr", "waddr", "wdata", "raddr", "act_in", "act_kit", "mov_data", "mov_we",
          "mov_pop", "mov_port", "pin_we", "pin_val", "bank_we", "bank_val", "flag_clr", "flag_idx",
          "lane_in", "pool_in", "x_in", "sync_in")

SYNC_IDLE, SYNC_ARMED, SYNC_CLOCK, SYNC_DRAIN = range(4)
SYNC_MAX_DELAY = 12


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
        self.acc = self.tick0 = self.shift_clock = 0   # blk_baud and clocked shift
        self.sync_state = SYNC_IDLE
        self.sync_selected = self.sync_reload = self.sync_drain = self.sync_samples = 0
        self.prev0 = self.prev1 = 1                    # blk_edge
        self.edg0 = self.edg1 = 0
        self.hist, self.sbit, self.sval = 3, 1, 0      # blk_sampler
        self.bcount = self.bdone = 0                   # blk_bitcnt
        self.sh = 0                                    # blk_shift
        self.sticky = 0
        self.tx_dup_pending = 0
        self.txf.reset()
        self.rxf.reset()

    # ------------------------------------------------------------------ config fields
    def f(self, name):
        lo, n, _ = KF[name]
        return b(self.cfg, lo, n)

    def misc(self, name):
        return b(self.f("misc"), MISC[name])

    @property
    def route(self):
        return self.f("route_b") if self.bank else self.f("route_a")

    def sout(self):
        bps, msb, sh = self.f("bps"), self.f("msb"), self.sh
        if msb:
            return sh >> (32 - (1, 2, 4, 8)[bps])
        return sh & 0xFF

    def aligned(self):
        msb, ln, sh = self.f("msb"), self.f("len"), self.sh
        if msb:
            return sh
        if ln == 0:
            return 0
        return sh >> ((32 - ln) & 0x1F)

    # ------------------------------------------------------------------ outputs
    def sync_controls(self, link):
        mode = self.f("sync_mode")
        abort = mode == 1 and b(self.acts, A["tmr_stop"])
        start = mode == 1 and self.sync_state == SYNC_ARMED and not (abort or self.txf.empty or b(link, 2))
        edge = mode == 1 and self.sync_state == SYNC_CLOCK and not abort and self.tick0
        finish = mode == 1 and self.sync_state == SYNC_DRAIN and not (self.sync_drain or abort)
        return abort, start, edge, finish

    def sync_link(self, room):
        abort, start, edge, _ = self.sync_controls(room)
        return (self.rxf.empty << 3) | (self.rxf.full << 2) | (int(start or abort) << 1) | \
               int(edge and self.shift_clock == self.f("sync_phase"))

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
        smx, acts, md = self.smx, self.acts, self.md
        lane_in = i["lane_in"]
        o = {}
        o["flags"] = (lane_in << 20) | (self.rxf.full << 19) | (self.rxf.empty << 18) | \
                     (self.txf.full << 17) | (self.txf.empty << 16) | self.sticky
        o["mov_a"] = self.rxf.dout
        o["mov_b"] = c["aligned"]
        lw = self.faw + 1
        o["mov_c"] = (c["p_res"] << 16) | (self.bcount << 8) | (self.txf.level << (4 + lw)) | \
                     (self.rxf.level << 4) | lane_in
        if self.misc("seq_pins"):
            o["lane_out"], o["lane_oe"] = self.sp_out, self.sp_oe
        else:
            o["lane_out"] = b(smx, 10, 4)
            o["lane_oe"] = ((b(smx, 11, 2) << 2) | (b(smx, 13) << 1) | b(smx, 10)) | (0xF if self.misc("oe_all") else 0)
        sync_mode = self.f("sync_mode")
        if sync_mode == 1:
            o["lane_out"] = (b(smx, 10, 4) & 0xE) | int(not self.sync_selected)
            if self.f("sync_seq_oe"):
                o["lane_oe"] = self.sp_oe
        elif sync_mode == 3:
            o["lane_out"], o["lane_oe"] = self.sbit << 1, self.sync_selected << 1
        o["to_pool"] = ((md & 0xFFFF) << 16) | (int(self.mw and self.mport == MW["pool_in"]) << 15) | \
                       (b(acts, A["crc_init"], 10) << 5) | (self.sval << 4) | (self.sbit << 3) | \
                       (b(smx, 2) << 2) | (self.tick0 << 1) | (c["sout"] & 1)
        o["to_x"] = (b(acts, A["xtmr1_restart"]) << 7) | (b(acts, A["xsh1_load"]) << 6) | \
                    (b(acts, A["xsh1_step"]) << 5) | (b(acts, A["pat_arm"]) << 4) | \
                    (self.sval << 3) | (self.sbit << 2) | (self.tick0 << 1) | b(smx, 15)
        o["rx_push"] = self.bdone and sync_mode != 1 and not self.f("manual_rx_commit") and \
                       not (sync_mode == 2 and b(i.get("sync_in", 0), 1))
        o["irq"] = int(not self.rxf.empty) & self.misc("rx_irq")
        o["rdata"] = self.rdata
        return o

    # ------------------------------------------------------------------ one clock
    def step(self, **i):
        for k in INPUTS:
            i.setdefault(k, 0)
        rst_n = i["rst_n"]
        c = self.comb(i)
        acts, smx, md, mport = self.acts, self.smx, self.md, self.mport
        misc = self.misc
        me = i["act_kit"] == self.id
        mw_tx = self.mw and mport == MW["tx_push"]
        mw_sh = self.mw and mport == MW["sh_load"]
        mw_rx = self.mw and mport == MW["rx_push"]
        act = lambda n: b(acts, A[n])  # noqa: E731
        rxdir, p_txon = self.f("rxdir"), c["p_txon"]
        clocked_shift = self.f("clocked_shift")
        sync_mode, sync_phase = self.f("sync_mode"), self.f("sync_phase")
        sync_tx, sync_rx = sync_mode == 1, sync_mode == 2
        sync_target = sync_mode == 3
        target_select = sync_target and not b(i["lane_in"], 1)
        target_sck = b(i["lane_in"], 0) ^ self.f("sync_polarity")
        target_start = target_select and not self.sync_selected
        target_edge = target_select and self.sync_selected and target_sck != self.shift_clock
        target_sample = target_edge and self.shift_clock == sync_phase
        target_launch = target_edge and self.shift_clock != sync_phase
        target_load = target_start or (target_select and self.bdone)
        target_pop = target_sample and self.bcount == 0 and self.sync_reload
        abort, start, clk_edge, finish = self.sync_controls(i["sync_in"])
        running = sync_tx and self.sync_state == SYNC_CLOCK and not abort
        sync_clear = sync_rx and b(i["sync_in"], 1)
        delay = self.f("sync_delay")
        capture = sync_rx and not sync_clear and 1 <= delay <= SYNC_MAX_DELAY and b(self.sync_samples, delay - 1)
        last = ((self.bcount + 1) & 0x3F) == self.f("bcn")
        trailing = clk_edge and self.shift_clock
        boundary = trailing and last
        advance = clk_edge and ((not self.shift_clock and self.bcount != 0) if sync_phase else (self.shift_clock and not last))
        more = boundary and not self.txf.empty and b(i["sync_in"], 3)
        sync_load = start or (more and not sync_phase) or (running and self.sync_reload)
        done = int(finish) if sync_tx else self.bdone
        stop_clock = not clocked_shift or self.stopped or act("tmr_stop") or act("tmr_restart")
        clock_step = self.tick0 and not stop_clock and not done
        clock_shift = self.sval and not self.shift_clock and not stop_clock and not done

        # cand / source muxes
        lane_in, x_in = i["lane_in"], i["x_in"]
        src = {"pool_line": c["p_line"], "pool_line_b": c["p_line"], "sout": c["sout"] & 1,
               "sout_b": c["sout"] & 1, "sbit": self.sbit, "rx_bit": c["rxb"], "pool_rxv": c["p_rxv"],
               "tick": self.shift_clock ^ self.f("sync_polarity") if sync_tx else
                       self.shift_clock if clocked_shift else self.tick0}
        src.update({f"lane_in{j}": b(lane_in, j) for j in range(4)})
        src.update({f"x{j}": b(x_in, j) for j in range(4, 8)})
        cand = sum(src[n] << k for k, n in enumerate(C.KIT_CAND))
        route = self.route
        smx_n = sum(b(cand, (m * 3 + b(route, 3 * m, 3)) % 16) << m for m in range(16))

        # blk_baud
        efr = misc("edge_frame")                       # edge frame: stopped timer restarts on edge 0
        e_start = efr and not clocked_shift and self.stopped and self.edg0
        en = misc("tmr_on") and (not self.stopped or act("tmr_restart") or e_start) and not c["p_hold"]
        restart = act("tmr_restart") or e_start or c["p_kick"] or (b(smx, 15) and misc("smx15_restart"))
        if sync_tx:
            en, restart = start or running, start
        div, phase = self.f("div"), self.f("phase") << 8
        if not rst_n or not en:
            acc_n, tick_n = 0, 0
        elif restart:
            acc_n, tick_n = phase, 0
        else:
            nxt = self.acc + (64 if self.f("timer_scale4") else 256)
            wrap = nxt >= div
            acc_n = ((nxt & 0xFFFFFF) - div) & 0xFFFFFF if wrap else nxt & 0xFFFFFF
            tick_n = int(wrap)

        # blk_edge x2
        def edge(din, prev, mode):
            return int((b(mode, 0) and din and not prev) or (b(mode, 1) and not din and prev))
        d0, d1 = b(smx, 0), b(smx, 1)
        edg0_n, edg1_n = edge(d0, self.prev0, self.f("emode0")), edge(d1, self.prev1, self.f("emode1"))

        # blk_sampler
        din = b(smx, 2)
        sampler_input = din
        if sync_target:
            sampler_input = (b(self.txf.dout, 31 if self.f("msb") else 0) & ~self.txf.empty
                             if target_start else c["sout"] & 1)
        h = self.hist
        maj = (din & h) | (din & (h >> 1)) | ((h & 1) & (h >> 1))
        maj &= 1
        hist_n = ((h << 1) | sampler_input) & 3
        sval_n = int(bool(target_start or target_launch)) if sync_target else (int(bool(clock_step)) if clocked_shift else self.tick0)
        sbit_n = ((maj if self.f("maj") and not sync_target else sampler_input) if sval_n else self.sbit)

        # blk_bitcnt
        inc = (c["rxv"] if rxdir else (c["p_adv"] if p_txon else self.sval)) or (b(smx, 14) and misc("bc_smx14"))
        if clocked_shift:
            inc = clock_shift
        if sync_tx:
            inc = trailing
        elif sync_rx:
            inc = capture
        elif sync_target:
            inc = target_sample
        if not rst_n or act("bc_clear") or start or sync_clear or target_start:
            bc_n, bd_n = 0, 0
        else:
            bd_n = int(bool(inc and last))
            bc_n = (0 if last else (self.bcount + 1) & 0x3F) if inc else self.bcount

        # blk_shift
        sh_load_tx = (act("sh_load_tx") and not self.txf.empty) or sync_load
        auto_commit = self.bdone and not sync_tx and not sync_clear and not self.f("manual_rx_commit")
        sh_clear = act("sh_clear") or sync_clear or (sync_rx and auto_commit) or (target_load and self.txf.empty)
        load = sh_load_tx or mw_sh or sh_clear or target_load
        load_data = md if mw_sh else (0 if sh_clear else self.txf.dout)
        shift_step = c["rxv"] if rxdir else c["p_adv"] if p_txon else (self.tick0 and misc("tx_shift_tick"))
        shift = act("sh_step") or (advance if sync_tx else capture if sync_rx else target_sample if sync_target else
                                  clock_shift if clocked_shift else shift_step)
        sin0 = b(i["lane_in"], 2) if sync_target else din if clocked_shift or sync_rx else c["rxb"]
        sin = (b(smx, 3) << 7) | (b(smx, 4) << 6) | (b(smx, 5) << 5) | (b(smx, 6) << 4) | \
              (b(smx, 7) << 3) | (b(smx, 8) << 2) | (b(smx, 9) << 1) | sin0
        if sync_rx and self.f("bps"):
            sin = i["lane_in"]
        nb = (1, 2, 4, 8)[self.f("bps")]
        if self.f("msb"):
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
        tx_pop = sh_load_tx or target_pop
        tx_retain = self.tx_dup_pending or b(i["pool_in"], 15)
        self.tx_dup_pending = int(tx_retain and rst_n and not (act("tx_flush") or self.txf.empty or tx_pop))
        tx_commit = self.txf.next(rst_n, act("tx_flush"), (wr and waddr == 29) or mw_tx,
                                  md if mw_tx else (self.tx_stage << 8) | wdata, tx_pop and not tx_retain)
        rx_commit = self.rxf.next(rst_n, act("rx_flush"), auto_commit or mw_rx or act("rx_commit"),
                                  md if mw_rx else c["aligned"], (wr and waddr == 30) or self.mp)

        # sticky flags
        pe = c["p_ev"]
        events = (b(pe, 6) << 15) | (b(x_in, 0, 3) << 12) | (b(pe, 0, 6) << 6) | (b(x_in, 3) << 5) | \
                 (done << 4) | (self.sval << 3) | (self.edg1 << 2) | (self.edg0 << 1) | self.tick0
        clrm = ((int(bool(i["flag_clr"] and me)) << i["flag_idx"]) & 0xFFFF)
        sticky_n = 0 if not rst_n else (self.sticky | events) & ~clrm & 0xFFFF

        # rdata (registered status read)
        ra = i["raddr"]
        if ra == 20:
            rd_n = (self.txf.empty << 5) | (self.txf.full << 4) | (self.rxf.empty << 3) | \
                   (self.rxf.full << 2) | (done << 1) | self.sval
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
            self.stopped = efr | clocked_shift
        else:
            self.acts = i["act_in"] if me else 0
            self.mw = int(bool(me and i["mov_we"]))
            self.mp = int(bool(me and i["mov_pop"]))
            if act("tmr_stop") or ((efr or clocked_shift) and done):
                self.stopped = 1
            elif act("tmr_restart") or e_start:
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
        if not rst_n:
            self.shift_clock = 0
        elif sync_target:
            self.shift_clock = target_sck
        elif not running if sync_tx else stop_clock:
            self.shift_clock = 0
        elif clk_edge if sync_tx else clock_step:
            self.shift_clock ^= 1
        if not rst_n:
            self.sync_selected = self.sync_reload = 0
        elif sync_target:
            self.sync_selected = int(target_select)
            if not target_select or target_load:
                self.sync_reload = int(target_select and not self.txf.empty)
        else:
            self.sync_selected = int(sync_tx and not abort and self.sync_state in (SYNC_CLOCK, SYNC_DRAIN))
            self.sync_reload = int(bool(more and sync_phase))
        if not rst_n or not sync_tx or abort:
            self.sync_state = SYNC_IDLE
            self.sync_drain = 0
        else:
            if self.sync_state == SYNC_IDLE and act("tmr_restart"):
                self.sync_state = SYNC_ARMED
            elif start:
                self.sync_state = SYNC_CLOCK
            elif boundary and not more:
                self.sync_state = SYNC_DRAIN
                self.sync_drain = SYNC_MAX_DELAY
            elif self.sync_state == SYNC_DRAIN:
                if finish:
                    self.sync_state = SYNC_IDLE
                else:
                    self.sync_drain -= 1
        if not rst_n or not sync_rx or sync_clear:
            self.sync_samples = 0
        else:
            self.sync_samples = ((self.sync_samples << 1) | b(i["sync_in"], 0)) & ((1 << SYNC_MAX_DELAY) - 1)
        tx_commit()                        # FIFO pointers reset inside; memory writes are not gated
        rx_commit()
        self.smx = smx_n
        self.md, self.mport = i["mov_data"] & M32, i["mov_port"]
        self.cfg, self.tx_stage = cfg_n, txs_n
        self.rdata = rd_n
