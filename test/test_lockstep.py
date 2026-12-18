# SPDX-License-Identifier: Apache-2.0
"""Lockstep: the RTL sequencer against sw/model/seq_model.py, every cycle.

Random programs on all 6 threads (full ISA except kit-state reads) plus
random host traffic (halt / step / doorbell / slot table / debug select)
through the real SPI bridge. The model takes the sequencer's own inputs
(host bus, kit buses) from the RTL and must reproduce every register,
pipeline stage and output. RTL only: it reads internal signals."""
import os
import pathlib
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sw" / "model"))
sys.path.insert(0, str(ROOT / "sw" / "asm"))
sys.path.insert(0, str(ROOT / "isa"))
import weave_cfg as C  # noqa: E402
import weave_isa as I  # noqa: E402
from seq_model import SeqModel  # noqa: E402
from kit_model import INPUTS as KIT_INPUTS, KitModel  # noqa: E402
from pool_model import INPUTS as POOL_INPUTS, PoolModel  # noqa: E402
from xpool_model import ROUTER_INPUTS, XPOOL_INPUTS, RouterModel, XPoolModel  # noqa: E402
from top_model import TopModel  # noqa: E402
from weave_asm import assemble, encode  # noqa: E402
from test import (GCTL, POOL, ROUTER, XPOOL, SEQ, Pins, R, init_config, kit_cfg, kit_page,  # noqa: E402
                  load_program, rd, rd1, start, uo_bit, wr)

PR, PBR, GR = C.REGS["pool"], C.REGS["pbuf"], C.REGS["global"]
PBUF = C.PAGES["pbuf"]
T, PROG = 6, 48          # threads, words per thread (thread t at word 64 * t)
SAFE_READS = [I.MOV_READ[p] for p in ("ts_lo", "ts_hi", "pool_hi", "x_lo")] + [12, 13, 14, 15]
SEQ_FLAGS = list(range(24, 32))  # sequencer-side flags (kit flags need the kit model)
KIT_OUTS = ("flags", "mov_a", "mov_b", "mov_c", "lane_out", "lane_oe", "to_pool", "to_x", "rx_push",
            "irq", "rdata")
KIT_STATE = {"acts": "acts", "mw": "mw", "mp": "mp", "stopped": "stopped", "bank": "bank",
             "shift_clock": "shift_clock",
             "sp_out": "sp_out", "sp_oe": "sp_oe", "smx": "smx", "cfg": "cfg", "tx_stage": "tx_stage",
             "acc": "u_b0.acc", "tick0": "tick0", "edg0": "edg0", "edg1": "edg1", "prev0": "u_e0.prev",
             "prev1": "u_e1.prev", "hist": "u_s.hist", "sbit": "sbit", "sval": "sval", "bcount": "bcount",
             "bdone": "count_done", "sh": "u_sh.sh", "sticky": "sticky", "md": "md", "mport": "mport",
             "sync_state": "sync_state", "sync_drain": "sync_drain", "sync_selected": "sync_selected",
             "sync_reload": "sync_reload", "sync_samples": "sync_samples",
             "tx_dup_pending": "u_tx_dup.pending"}

STATE = ("halt", "sig", "db", "tbl", "cnt", "v1", "v2", "v3", "t1", "t2", "t3", "p1", "p2", "p3",
         "ir", "kb3", "cf3", "db3", "irqc", "tsl", "tsc", "dsel", "commit", "tbl_sh", "h_pend")
PER_THREAD = {"pc": 8, "fpc": 8, "cf": 2}

# pool state: RTL path -> model path
POOL_STATE = {n: n for n in ("cfg", "crc_mode", "st_on", "pc_run", "ev_crc_ok", "ev_crc_bad", "bp_vreq")}
POOL_STATE["g_fi2.u_cfg2.q"] = "c2"
for _u, _m, _regs in (
        ("u_crcb", "crc", "crc crc_ok"),
        ("u_st", "st", "run last inh bit_out out_valid stuff_err"),
        ("u_nz", "nz", "level prev bit_out out_valid"),
        ("u_bp", "bp", "level tphase tbit tprev vcnt vsh vpend second_q rphase rfirst rlast bit_out "
                       "out_valid code_viol hc_out hc_valid"),
        ("u_pc", "pc", "busy sym seg left level sym_done cnt prev idled sym_out rx_valid pulse_err idle "
                       "width width_lvl width_valid"),
        ("u_fi", "fi", "lfsr dl st pos run reps flip drop skew_on tmr_hold tmr_kick stuff_inh dup active "
                       "fault_done"),
        ("g_fi2.u_fi2", "f2", "lfsr dl st pos run reps flip drop skew_on tmr_hold tmr_kick stuff_inh dup "
                              "active fault_done"),
        ("g_lut.u_lt_i", "lt", "out out_valid lut_miss")):
    for _r in _regs.split():
        POOL_STATE[f"{_u}.{_r}"] = f"{_m}.{_r}"
POOL_STATE["g_lut.u_lt_i.tab"] = "lt.tab"

XPOOL_STATE = {"cfg": "cfg", "rdata": "rdata", "u_t0.acc": "t0.acc", "u_t0.tick": "t0.tick",
               "u_t1.acc": "t1.acc", "u_t1.tick": "t1.tick", "u_h0.sh": "h0.sh", "u_h1.sh": "h1.sh",
               "u_bc.count": "bc.count", "u_bc.done": "bc.done", "u_pm.window": "pm.window",
               "u_pm.match": "pm.match"}
ROUTER_STATE = ("s1", "s2", "s3", "s4", "uo", "uio_out", "uio_oe", "lane_in", "warm")
TOP_STATE = ("rst_s", "r_top", "gctl", "wsum", "rsel", "pbb", "pb_own", "pb_capture", "pb_wp", "pb_ra",
             "pb_men", "pb_wen", "pb_ren", "pb_addr", "pb_din", "pb_rd1", "pb_rpend", "pb_hold", "pb_q")
HB_STATE = ("cs_s", "sck_s", "mosi_s", "sck_q", "bitcnt", "rx_sh", "tx_sh", "phase", "cmd", "addr", "rd_buf",
            "rd_wait", "pend_pop", "peek_req", "bus_addr", "bus_wdata", "bus_wr", "bus_rd", "bus_pop")


def path(h, p):
    for part in p.split("."):
        h = getattr(h, part)
    return h


def rand_prog(rng, flags=SEQ_FLAGS, reads=SAFE_READS, cfg_tgts=(0, 1, 2, 3), act_w=3, wait_w=2, movp_w=0):
    """One thread's program: register prologue, random body, JMP back to the body."""
    p = []
    for r in range(4):
        v = rng.randrange(1 << 16)
        p += [encode("LDI", rd=r, ldm=0, imm8=v & 0xFF), encode("LDI", rd=r, ldm=1, imm8=v >> 8)]
    body0 = len(p)
    while len(p) < PROG - 1:
        pc = len(p)
        k = rng.choices(["ldi", "alui", "alu", "jmp", "jf", "jtab", "wait", "sys", "act", "mov",
                         "cfg", "setp", "rsvd", "movp"],
                        [8, 8, 14, 5, 5, 2, wait_w, 8, act_w, 4, 2, 2, 1, movp_w])[0]
        r, imm = rng.randrange(4), rng.randrange(256)
        if k == "ldi":
            w = encode("LDI", rd=r, ldm=rng.randrange(4), imm8=imm)
        elif k == "alui":
            w = encode("ALUI", rd=r, aluif=rng.randrange(4), imm8=imm)
        elif k == "alu":
            w = encode("ALU", rd=r, rs=rng.randrange(4), alufn=rng.randrange(16), sham=rng.randrange(16))
        elif k == "jmp":
            w = encode("JMP", rd=r, jcond=rng.randrange(4), addr8=rng.randrange(body0, PROG))
        elif k == "jf":
            lo, hi = max(body0, pc - 60), min(PROG - 1, pc + 60)
            rel = rng.randrange(lo, hi + 1) - (pc + 1)
            w = encode(rng.choice(["JF", "JNF"]), rel7=rel & 0x7F, flag=rng.choice(flags))
        elif k == "jtab":
            sz = rng.choice([2, 4])
            w = encode("JTAB", rd=r, jtw=I.JTAB_SIZES[sz], addr8=rng.randrange(body0, PROG - sz))
        elif k == "wait":
            w = encode("WAIT", wpol=rng.randrange(2), wclr=rng.randrange(2),
                       flagb=rng.choice(flags), flag=rng.choice(flags))
        elif k == "sys":
            sub = rng.choices(list(I.SYS.values()), [6, 1, 2, 4, 3, 2, 2, 2])[0]
            w = encode("SYS", sub=sub, imm8=imm)
        elif k == "act":
            g = rng.choice([0, 1, 2, 3, 1, 1]) if act_w > 3 else rng.randrange(4)
            mask = rng.randrange(1 << 10) if rng.randrange(2) else 1 << rng.randrange(10)
            if g == 0 and rng.randrange(8):
                mask &= ~(1 << I.ACTIONS["tmr_stop"])        # keep kit timers mostly running
            w = encode("ACT", agrp=g, amask=mask)
        elif k == "mov":
            if rng.randrange(2):
                w = encode("MOV", rd=r, mdir=0, mport=rng.choice(reads))
            else:
                w = encode("MOV", rd=r, mdir=1, mport=rng.randrange(16))
        elif k == "cfg":
            w = encode("CFG", rd=r, ctgt=rng.choice(cfg_tgts), imm8=imm)
        elif k == "setp":
            w = encode("SETP", pmask=rng.randrange(16), poe=rng.randrange(16), pout=rng.randrange(16))
        elif k == "movp":                        # MOV pool_in: data[15:14] = pulse / LUT / rsel / bp viol
            if len(p) < PROG - 2:
                p.append(encode("LDI", rd=r, ldm=1, imm8=rng.randrange(256)))
            w = encode("MOV", rd=r, mdir=1, mport=I.MOV_WRITE["pool_in"])
        else:
            w = rng.choice([0xD, 0xE, 0xF]) << 12 | rng.randrange(1 << 12)
        p.append(w)
    p.append(encode("JMP", rd=0, jcond=0, addr8=body0))
    return p + [encode("JMP", rd=0, jcond=0, addr8=body0)] * (64 - len(p))


def to_int(v):
    """LogicArray -> (int with X/Z as 0, mask of known bits)."""
    s = str(v)
    val = int("".join(c if c in "01" else "0" for c in s), 2)
    known = int("".join("1" if c in "01" else "0" for c in s), 2)
    return val, known


class Lockstep:
    def __init__(self, dut, kits=False, pool=False, xr=False):
        self.dut, self.s = dut, dut.user_project.u_seq
        self.m = SeqModel(T=T, K=4)
        # The instruction SRAM persists across cocotb tests in one simulator.
        imem = dut.user_project.imem.i_SRAM_1P_behavioral_bm_bist
        self.m.mem = [to_int(imem.memory[i].value)[0] for i in range(len(self.m.mem))]
        self.kh = [dut.user_project.g_kit[k].u_kit for k in range(4)] if kits else []
        self.km = [KitModel(kid=k) for k in range(len(self.kh))]
        self.kev = [0] * len(self.kh)          # sticky events seen per kit
        self.ph = dut.user_project.u_pool0 if pool else None
        self.pm = PoolModel() if pool else None
        self.pev = 0                           # pool event bits seen (OR over kits)
        self.pcov = {}                         # pool unit activity: cycles each was busy
        up = dut.user_project
        self.xh, self.xm = (up.u_xpool, XPoolModel()) if xr else (None, None)
        self.rh, self.rm = (up.u_rt, RouterModel()) if xr else (None, None)
        self.xcov = {}                         # extras pool / router activity
        self.tm = TopModel() if xr else None   # top glue: host bridge, gctl, wsum, packet buffer, readback
        self.full = os.environ.get("FULL", "0") == "1"
        self.xcheck = False                    # X checks on inputs before full compare starts
        self.cycles = self.checked = 0
        self.retired = [0] * T
        self.ops = set()
        self.synced = False

    def cmp(self, name, h, mval):
        v, known = to_int(h.value)
        if (v ^ mval) & known:
            raise AssertionError(f"cycle {self.cycles}: {name} RTL {v:#x} (known {known:#x}) model {mval:#x}"
                                 f"\n  model last step: {getattr(self.m, 'dbg', None)}"
                                 f"\n  RTL pc {to_int(self.s.pc.value)[0]:#x} model pc {self.m.pc} "
                                 f"kit_flags {to_int(self.s.kit_flags.value)} kb3 {self.m.kb3} kit {self.m.kit:#x}")
        self.checked += 1

    async def run(self):
        s, m = self.s, self.m
        while True:
            await RisingEdge(self.dut.clk)
            await ReadOnly()
            self.cycles += 1
            if self.synced and to_int(s.rst_n.value)[0]:
                for o in SeqModel.OUTS:
                    self.cmp(o, getattr(s, o), getattr(m, o))
                if self.full:
                    for n in STATE:
                        self.cmp(n, getattr(s, n), getattr(m, n))
                    for n, w in PER_THREAD.items():
                        self.cmp(n, getattr(s, n), sum(x << (w * i) for i, x in enumerate(getattr(m, n))))
                    self.cmp("win", s.win, sum(x << (16 * i) for i, x in enumerate(m.win)))
                    for t in range(T):
                        for r in range(4):
                            self.cmp(f"R{r}.T{t}", s.g_rf[t * 4 + r].q, m.rf[t][r])
                    self.cmp("imem_q", s.imem_q, m.imem_q)
                    for k, (h, km) in enumerate(zip(self.kh, self.km)):
                        self.check_kit(k, h, km)
                    if self.pm:
                        self.check_pool()
                    if self.xm:
                        self.check_xr()
                    if self.tm:
                        self.check_top()
                    if m.v3:
                        self.retired[m.t3 % T] += 1
                        self.ops.add(m.ir >> 12)
            rst = to_int(s.rst_n.value)[0]
            ins = {}
            for k in ("wr", "waddr", "wdata", "kit_flags", "kit_rx", "kit_sh", "kit_st"):
                v, known = to_int(getattr(s, k).value)
                if self.kh and (self.full or self.xcheck) and rst and known != (1 << len(getattr(s, k).value)) - 1:
                    extra = ""
                    if self.pm:
                        extra = (f"\n  pool to_kits {self.ph.to_kits.value}\n  kit pool_in "
                                 f"{[str(h.pool_in.value) for h in self.kh]}\n  kit x_in "
                                 f"{[str(h.x_in.value) for h in self.kh]}")
                    for kk, h in enumerate(self.kh):
                        bad = [n for n, pth in KIT_STATE.items() if "x" in str(path(h, pth).value).lower()
                               or "z" in str(path(h, pth).value).lower()]
                        extra += f"\n  kit{kk} X state {bad} sticky {h.sticky.value}"
                    raise AssertionError(f"cycle {self.cycles}: seq.{k} has X bits "
                                         f"{getattr(s, k).value}{extra}")
                ins[k] = v
            m.step(rst, **ins)
            for k, (h, km) in enumerate(zip(self.kh, self.km)):
                kin = {}
                for n in KIT_INPUTS:
                    v, known = to_int(getattr(h, n).value)
                    w = len(getattr(h, n).value)
                    if (self.full or self.xcheck) and n in ("lane_in", "pool_in", "x_in", "act_in", "act_kit") \
                            and known != (1 << w) - 1:
                        xp = self.dut.user_project.u_xpool
                        raise AssertionError(f"cycle {self.cycles}: kit{k}.{n} has X bits "
                                             f"(known {known:#x}): environment X, the model sees 0\n"
                                             f"  xpool t0 acc {xp.u_t0.acc.value} restart {xp.u_t0.restart.value} "
                                             f"div {xp.div0.value} owner {xp.owner.value} from_kits {xp.from_kits.value}")
                    kin[n] = v
                km.step(**kin)
            if self.pm:
                pin = {}
                for n in POOL_INPUTS:
                    v, known = to_int(getattr(self.ph, n).value)
                    need = (1 << len(getattr(self.ph, n).value)) - 1
                    if n == "from_kits":           # MOV data only matters with its strobe
                        need = sum((0xFFFF | (0xFFFF0000 if (v >> (32 * g + 15)) & 1 else 0)) << (32 * g)
                                   for g in range(4))
                    if (self.full or self.xcheck) and known & need != need:
                        raise AssertionError(f"cycle {self.cycles}: pool.{n} has X bits (known {known:#x})\n"
                                             f"  kit md {[str(h.md.value) for h in self.kh]}\n"
                                             f"  seq mov_data {self.s.mov_data.value} we {self.s.mov_we.value} "
                                             f"rf {[str(self.s.g_rf[i].q.value) for i in range(24)]}")
                    pin[n] = v
                self.pm.step(**pin)
            if self.xm:
                self.xm.step(**self.inputs(self.xh, XPOOL_INPUTS, "xpool"))
                rin = self.inputs(self.rh, ROUTER_INPUTS, "router")
                rc = self.dut.user_project.u_rcfg
                rw = {n: to_int(getattr(rc, n).value)[0] for n in ("wr", "waddr", "wdata")}
                self.rm.step(**rin)
                self.rm.write(rw["wr"], rw["waddr"], rw["wdata"])
            if self.tm:
                self.tm.step(**self.top_inputs())
            if not rst:
                self.adopt_unreset()
                self.synced = True

    def adopt_unreset(self):
        """Flops without a reset keep whatever the RTL holds (X in a fresh sim, the previous
        test's values when tests share a sim): copy them into the models during reset."""
        s, m = self.s, self.m
        for n in ("h_addr", "h_lo", "h_data", "dq", "imem_q"):   # imem_q: macro output register
            setattr(m, n, to_int(getattr(s, n).value)[0])
        for t in range(T):
            for r in range(4):
                m.rf[t][r] = to_int(s.g_rf[t * 4 + r].q.value)[0]
        for h, km in zip(self.kh, self.km):
            km.cfg = to_int(h.cfg.value)[0]
            km.tx_stage = to_int(h.tx_stage.value)[0]
            km.md, km.mport, km.smx = (to_int(getattr(h, n).value)[0] for n in ("md", "mport", "smx"))
            for fh, fm in ((h.u_txf, km.txf), (h.u_rxf, km.rxf)):
                for j in range(len(fm.mem)):
                    fm.mem[j] = to_int(fh.mem[j].value)[0]
        if self.pm:
            ph, pm = self.ph, self.pm
            pm.cfg = to_int(ph.cfg.value)[0]
            pm.c2 = to_int(ph.g_fi2.u_cfg2.q.value)[0]
            pm.lt.tab = to_int(ph.g_lut.u_lt_i.tab.value)[0]
            pm.ev_crc_ok, pm.ev_crc_bad, pm.bp_vreq = (to_int(getattr(ph, n).value)[0]
                                                      for n in ("ev_crc_ok", "ev_crc_bad", "bp_vreq"))
        if self.tm:
            up, tm = self.dut.user_project, self.tm
            tm.rst_s, tm.r_top = to_int(up.rst_s.value)[0], to_int(up.r_top.value)[0]
            tm.pb_hold, tm.pb_q = to_int(up.pb_hold.value)[0], to_int(up.pb_q.value)[0]
            tm.rsel, tm.pbb = to_int(up.rsel.value)[0], to_int(up.pbb.value)[0]   # readback select: no reset
        if self.xm:
            self.xm.cfg = to_int(self.xh.cfg.value)[0]
            self.rm.cfg = to_int(self.dut.user_project.rcfg.value)[0]

    def inputs(self, h, names, tag):
        ins = {}
        for n in names:
            v, known = to_int(getattr(h, n).value)
            if (self.full or self.xcheck) and known != (1 << len(getattr(h, n).value)) - 1:
                raise AssertionError(f"cycle {self.cycles}: {tag}.{n} has X bits {getattr(h, n).value}")
            ins[n] = v
        return ins

    def top_inputs(self):
        up = self.dut.user_project
        i = {"rst_n": to_int(self.dut.rst_n.value)[0], "ui_in": to_int(self.dut.ui_in.value)[0],
             "krd": sum(to_int(h.rdata.value)[0] << (8 * k) for k, h in enumerate(self.kh))}
        for n in ("srd", "prd", "xrd", "kpush", "kmb", "kirq", "sirq", "r_uo"):
            i[n] = to_int(getattr(up, n).value)[0]
        return i

    def check_top(self):
        up, tm = self.dut.user_project, self.tm
        self.cmp("uo_out", self.dut.uo_out, tm.outputs(self.top_inputs())["uo_out"])
        for n in HB_STATE:
            self.cmp(f"host.{n}", getattr(up.u_host, n), getattr(tm.hb, n))
        for n in TOP_STATE:
            self.cmp(f"top.{n}", getattr(up, n), getattr(tm, n))
        for n, v in (("pb_write", tm.pb_men and tm.pb_wen), ("pb_read", tm.pb_rd1),
                     ("pb_collision", tm.pb_rpend), ("host_rd", tm.hb.bus_rd)):
            if v:
                self.xcov[n] = self.xcov.get(n, 0) + 1

    def check_xr(self):
        xh, xm, rh, rm = self.xh, self.xm, self.rh, self.rm
        out = xm.outputs()
        self.cmp("xpool.to_kits", xh.to_kits, out["to_kits"])
        for rp, mp in XPOOL_STATE.items():
            self.cmp(f"xpool.{rp}", path(xh, rp), path(xm, mp))
        self.cmp("router.cfg", self.dut.user_project.rcfg, rm.cfg)
        for n in ROUTER_STATE:
            self.cmp(f"router.{n}", getattr(rh, n), getattr(rm, n))
        for n, v in (("t0", xm.t0.tick), ("t1", xm.t1.tick), ("bc_done", xm.bc.done), ("pmatch", xm.pm.match),
                     ("h0", xm.h0.sh != 0), ("h1", xm.h1.sh != 0), ("x_to_kits", out["to_kits"] != 0),
                     ("uio_oe", rm.uio_oe != 0), ("uo", rm.uo != 0), ("lane_in_low", rm.lane_in != 0xFFFF)):
            if v:
                self.xcov[n] = self.xcov.get(n, 0) + 1

    def check_pool(self):
        ph, pm = self.ph, self.pm
        fk = to_int(ph.from_kits.value)[0]
        out = pm.outputs(fk)
        self.cmp("pool.to_kits", ph.to_kits, out["to_kits"])
        self.cmp("pool.rdata", ph.rdata, out["rdata"])
        for rp, mp in POOL_STATE.items():
            self.cmp(f"pool.{rp}", path(ph, rp), path(pm, mp))
        for j in range(4):
            self.cmp(f"pool.rsel{j}", ph.rsel[j], pm.rsel[j])
        for g in range(4):
            self.pev |= (out["to_kits"] >> (32 * g + 8)) & 0x7F
        for n, v in (("mov_pool", any((fk >> (32 * g + 15)) & 1 for g in range(4))), ("crc_mode", pm.crc_mode), ("st_on", pm.st_on), ("st_v", pm.st.out_valid),
                     ("nz_v", pm.nz.out_valid), ("bp_tx", pm.bp.tphase), ("bp_v", pm.bp.out_valid),
                     ("pc_busy", pm.pc.busy), ("pc_rx", pm.pc.rx_valid), ("pc_w", pm.pc.width_valid), ("fi_run", pm.fi.st == 3),
                     ("f2_run", pm.f2.st == 3), ("lt_v", pm.lt.out_valid)):
            if v:
                self.pcov[n] = self.pcov.get(n, 0) + 1


    def check_kit(self, k, h, km):
        ins = {n: to_int(getattr(h, n).value)[0] for n in ("lane_in", "pool_in", "x_in", "sync_in")}
        for n, v in km.outputs(ins).items():
            self.cmp(f"kit{k}.{n}", getattr(h, n), v)
        for n, path in KIT_STATE.items():
            hh = h
            for part in path.split("."):
                hh = getattr(hh, part)
            self.cmp(f"kit{k}.{n}", hh, getattr(km, n))
        for f in ("txf", "rxf"):
            fh, fm = getattr(h, "u_" + f), getattr(km, f)
            self.cmp(f"kit{k}.{f}.wp", fh.wp, fm.wp)
            self.cmp(f"kit{k}.{f}.rp", fh.rp, fm.rp)
        self.kev[k] |= km.sticky              # sticky bits ever set (coverage)


async def write_slots(pins, slots):
    table, nbytes = C.REGS["seq"][("tbl", "rw")]
    value = sum(slot << (3 * i) for i, slot in enumerate(slots))
    await wr(pins, SEQ + table, value.to_bytes(nbytes, "little"))
    await wr(pins, SEQ + R("seq", "commit"), 1)


async def check_non_thread_slot_redirect(dut, thread, alias_slot, other_slot):
    pins = await start(dut)
    await init_config(pins)
    await load_program(pins, 0, assemble("""
    loop: jmp branch
          halt
          halt
          halt
    branch: jf one, loop
    """))
    # Either thread slot can fetch first. Both retire during the aliasing slot.
    await write_slots(pins, [thread, other_slot, other_slot, alias_slot] * 2)
    seq = dut.user_project.u_seq

    async def retirements():
        trace = []
        for _ in range(400):
            await RisingEdge(dut.clk)
            await ReadOnly()
            if int(seq.v3.value):
                assert int(seq.t3.value) == thread
                trace.append((int(seq.p3.value), int(seq.s0.value)))
                if len(trace) == 6:
                    break
        return trace

    trace = cocotb.start_soon(retirements())
    await wr(pins, SEQ + R("seq", "halt", "rw"), ((1 << C.THREADS) - 1) ^ (1 << thread))
    expected = [(0, alias_slot), (4, alias_slot)] * 3
    actual = await trace
    assert actual == expected, f"(execute PC, fetch slot) RTL {actual}, expected {expected}"


@cocotb.test()
async def test_host_slot_keeps_thread_zero_redirect(dut):
    await check_non_thread_slot_redirect(dut, 0, C.THREADS, C.THREADS + 1)


@cocotb.test()
async def test_idle_slot_keeps_thread_one_redirect(dut):
    await check_non_thread_slot_redirect(dut, 1, C.THREADS + 1, C.THREADS)


async def start_fault_lockstep(dut):
    pins = await start(dut)
    ls = Lockstep(dut, kits=True, pool=True)
    for h in ls.kh:
        for fifo in (h.u_txf, h.u_rxf):
            for j in range(2):
                fifo.mem[j].value = 0
    cocotb.start_soon(ls.run())
    await init_config(pins)
    await ClockCycles(dut.clk, 10)
    ls.full = True
    return pins, ls


async def push_tx(pins, lane, word):
    data = word.to_bytes(4, "little")
    await wr(pins, kit_page(lane) + R("kit", "tx_stage"), data[1:] + data[:1])


@cocotb.test()
async def test_dup_lockstep(dut):
    """FI on kit 0 coincides with a load. FI2 on kit 1 precedes its load."""
    pins, ls = await start_fault_lockstep(dut)
    await wr(pins, POOL, C.pack("pool", fi_en=1, fi_o=0, fi_type=7, fi_byp=1))
    await wr(pins, POOL + R("pool", "fi2"), C.pack("fi2", en=1, owner=1, type=7, byp=1))
    await wr(pins, SEQ + R("seq", "kit", "rw"), [4, 0])  # thread 1 -> kit 1
    for lane, delay in enumerate(("", "nop")):
        program = assemble(f"""
            act fi_arm
            act fi_fire
            wait fi_done
            wait tx_full
            act sh_load_tx
            act fi_arm
            act fi_fire
            nop
            {delay}
            act sh_load_tx
            act sh_load_tx
            halt
        """)
        await load_program(pins, 64 * lane, program)
        await wr(pins, SEQ + R("seq", "base") + lane, 4 * lane)
    for lane in (0, 1):
        await write_slots(pins, [lane] * 8)
        await wr(pins, SEQ + R("seq", "halt", "rw"), 0x3F ^ (1 << lane))
        await ClockCycles(dut.clk, 50)  # injector fires while the FIFO is empty
        kit = ls.kh[lane]
        assert ls.km[lane].tx_dup_pending == 0

        async def loads():
            trace, requests = [], []
            popping = False
            for _ in range(1600):
                await RisingEdge(dut.clk)
                await ReadOnly()
                if popping:
                    trace.append((int(kit.raw.value), int(kit.txf_level.value)))
                    if len(trace) == 3:
                        return trace, requests
                popping = bool(kit.u_tx_dup.pop.value)
                mask = sum(int(h.p_dup.value) << k for k, h in enumerate(ls.kh))
                if mask:
                    requests.append((mask, int(popping)))
            raise AssertionError(f"kit {lane}: timed out waiting for TX loads")

        capture = cocotb.start_soon(loads())
        await push_tx(pins, lane, 0x12345678)
        await push_tx(pins, lane, 0xA5A50000 + lane)
        trace, requests = await capture
        assert requests == [(1 << lane, int(lane == 0))]
        assert trace == [(0x12345678, 1), (0xA5A50000 + lane, 1), (0xA5A50000 + lane, 0)]
        await ClockCycles(dut.clk, 10)


@cocotb.test()
async def test_fi2_nostuff_lockstep(dut):
    """Exercise the top-level TX stuffer. Shipped stuffer users only destuff RX."""
    pins, ls = await start_fault_lockstep(dut)
    program = assemble("""
        act tmr_stop
        act coder_reset
        act stuff_on
        act fi_arm
        act fi_fire
        nop
        act tmr_restart, sh_load_tx
        wait sig3
    """)
    for k in (0, 1):
        await wr(pins, kit_page(k), kit_cfg(div=64 * 256, rmisc=0x11,
                                          smx12=C.mux_sel(12, "pool_line_b")))
        await load_program(pins, 64 * k, program)

    for lane, owner, expected in ((0, 1, [0, 0, 0, 1, 0, 0]),
                                  (0, 0, [0, 0, 0, 0, 0, 1]),
                                  (1, 1, [0, 0, 0, 0, 0, 1])):
        await wr(pins, SEQ + R("seq", "halt", "rw"), 0x3F)
        await wr(pins, POOL, C.pack("pool", st_en=1, st_o=lane, st_n=3))
        await wr(pins, POOL + R("pool", "fi2"), C.pack("fi2", en=1, owner=owner, type=5, byp=1))
        router = [0] * C.BLOCKS["router"]["nbytes"]
        router[0], router[7] = 4 * lane + 2, 1
        await wr(pins, ROUTER, router)
        ls.full = False
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 10)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 10)
        ls.full = True
        await wr(pins, SEQ + R("seq", "base") + 1, 4)
        await wr(pins, SEQ + R("seq", "kit", "rw"), [4, 0])
        await write_slots(pins, [0, 1] * 4)
        await wr(pins, GCTL, 1)
        await push_tx(pins, lane, 0xFFFFFFE0)

        async def sample_stuffer():
            bits = []
            for _ in range(1500):
                await RisingEdge(dut.clk)
                await ReadOnly()
                if int(ls.ph.u_st.out_valid.value):
                    await ClockCycles(dut.clk, 8)
                    await ReadOnly()
                    bits.append(uo_bit(dut, 0))
                    if len(bits) == len(expected):
                        return bits
            raise AssertionError("timed out waiting for TX stuffer pin output")

        capture = cocotb.start_soon(sample_stuffer())
        await wr(pins, SEQ + R("seq", "halt", "rw"), 0x3C)
        assert await capture == expected, f"stuffer kit {lane}, FI2 kit {owner}"
        await ClockCycles(dut.clk, 1)


async def host_traffic(pins, rng, rounds):
    for _ in range(rounds):
        await ClockCycles(pins.dut.clk, rng.randrange(50, 400))
        k = rng.choices(["halt", "step", "db", "tbl", "dsel"], [3, 2, 3, 2, 2])[0]
        if k == "halt":
            await wr(pins, SEQ + 0x00, rng.choice([0, 0, rng.randrange(64)]))
        elif k == "step":
            await wr(pins, SEQ + 0x01, rng.randrange(64))
        elif k == "db":
            await wr(pins, SEQ + 0x0E, rng.randrange(64))
        elif k == "tbl":
            slots = [C.THREADS, C.THREADS + 1] + [rng.randrange(8) for _ in range(6)]
            rng.shuffle(slots)
            await write_slots(pins, slots)
        else:
            await wr(pins, SEQ + 0x10, rng.randrange(32))


@cocotb.test()
async def test_seq_lockstep(dut):
    seed = int(os.environ.get("SEED", random.randrange(1 << 30)))
    rounds = int(os.environ.get("ROUNDS", "40"))
    dut._log.info(f"lockstep seed {seed}")
    rng = random.Random(seed)
    cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())
    dut.ena.value = 1
    pins = Pins(dut)
    dut.rst_n.value = 0
    ls = Lockstep(dut)
    cocotb.start_soon(ls.run())
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
    await init_config(pins)
    progs = [rand_prog(rng) for _ in range(T)]
    for t, p in enumerate(progs):              # burst: address once, then data pairs
        for i, w in enumerate(p):
            a = 64 * t + i
            await wr(pins, SEQ + 0x18, [a & 0xFF, a >> 8, w & 0xFF, w >> 8])
        await wr(pins, SEQ + 0x08 + t, 4 * t)  # base in 16-word steps
    await wr(pins, SEQ + 0x06, [rng.randrange(256), rng.randrange(256)])   # kit binding
    ls.full = True
    await wr(pins, SEQ + 0x00, 0x00)           # run all threads
    await host_traffic(pins, rng, rounds)
    await ClockCycles(dut.clk, 500)
    dut._log.info(f"lockstep OK: {ls.cycles} cycles, {ls.checked} comparisons, retired per thread "
                  f"{ls.retired}, opcodes {sorted(ls.ops)}")
    assert sum(ls.retired) > 1000, "too few instructions retired"


async def kit_traffic(pins, rng, stop):
    """Random host access to kit pages: TX stage + push, RX pop, config rewrites, status reads."""
    while not stop[0]:
        await ClockCycles(pins.dut.clk, rng.randrange(30, 300))
        k = rng.randrange(4)
        a = kit_page(k)
        op = rng.choices(["push", "pop", "cfg", "read"], [4, 3, 2, 3])[0]
        if op == "push":
            await wr(pins, a + 0x1A, [rng.randrange(256) for _ in range(4)])   # stage 3 bytes + push
        elif op == "pop":
            await wr(pins, a + 0x1E, 0)
        elif op == "cfg":
            await wr(pins, a + rng.randrange(26), rng.randrange(256))
        else:
            await rd1(pins, a + rng.choice([20, 24, 25, 26, 27, 28, 29, 21]))


async def pin_wiggle(pins, rng, stop):
    """Random levels on ui[4:0] (every lane input reads ui[0] with the zeroed router; the
    sampler / edge detectors see it through the 2-flop sync + filter)."""
    while not stop[0]:
        await ClockCycles(pins.dut.clk, rng.choice([1, 2, 3, 8, 20, 60]))
        pins.set_ui(rng.randrange(5), rng.randrange(2))


def rand_cfg(rng, block, **over):
    """Random bits for a whole config block, with named fields overridden (lists for arrays)."""
    v = rng.getrandbits(C.BLOCKS[block]["bits"])
    for name, val in over.items():
        lo, w, arr = C.field(block, name)
        if isinstance(val, list):
            val = sum(x << (k * arr[1]) for k, x in enumerate(val))
        m = ((1 << w) - 1) << lo
        v = v & ~m | (val << lo) & m
    return list(v.to_bytes(C.BLOCKS[block]["nbytes"], "little"))


def rand_kit_cfg(rng):
    """Random config, biased to an active kit: timer on, short bit periods, edges armed."""
    d1 = rng.choice([2, 4, 8, rng.randrange(256)])
    e = rng.choice([1, 2, 3])
    misc = rng.randrange(256)
    if rng.randrange(5):
        misc |= 1 << C.BLOCKS["kit"]["bits_of"]["misc"]["tmr_on"]
    return rand_cfg(rng, "kit", div=rng.choice([0, 0, 0, 1]) << 16 | d1 << 8 | rng.randrange(256),
                    phase=rng.randrange(256) << 8 | rng.choice([0, d1 // 2, rng.randrange(256)]),
                    emode0=e | rng.randrange(4), emode1=e | rng.randrange(4), misc=misc)


@cocotb.test()
async def test_kit_lockstep(dut):
    """Sequencer + all 4 kits against their models: full-ISA programs (kit flags, kit MOV
    reads), random kit configs, pin activity and host kit traffic."""
    seed = int(os.environ.get("SEED", random.randrange(1 << 30)))
    rounds = int(os.environ.get("ROUNDS", "40"))
    dut._log.info(f"kit lockstep seed {seed}")
    rng = random.Random(seed)
    cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())
    dut.ena.value = 1
    pins = Pins(dut)
    dut.rst_n.value = 0
    ls = Lockstep(dut, kits=True)
    for h in ls.kh:                            # FIFO memories have no reset: start them at 0
        for f in (h.u_txf, h.u_rxf):
            for j in range(2):
                f.mem[j].value = 0
    cocotb.start_soon(ls.run())
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
    await init_config(pins)                    # ends with a second reset: clean state, config kept
    for k in range(4):
        await wr(pins, kit_page(k), rand_kit_cfg(rng))
        await wr(pins, kit_page(k) + 0x1A, [0, 0, 0])            # TX stage
    all_flags = list(range(32))
    all_reads = list(range(16))
    # CFG only to kits / router: pool units have unreset state that would put X on pool_in
    cfg_tgts = (I.CFG_TARGETS["KIT"], I.CFG_TARGETS["ROUTE"])
    progs = [rand_prog(rng, all_flags, all_reads, cfg_tgts) for _ in range(T)]
    for t, p in enumerate(progs):
        for i, w in enumerate(p):
            a = 64 * t + i
            await wr(pins, SEQ + 0x18, [a & 0xFF, a >> 8, w & 0xFF, w >> 8])
        await wr(pins, SEQ + 0x08 + t, 4 * t)
    await wr(pins, SEQ + 0x06, [rng.randrange(256), rng.randrange(256)])
    ls.full = True
    stop = [False]
    cocotb.start_soon(pin_wiggle(pins, rng, stop))
    await wr(pins, SEQ + 0x00, 0x00)
    cocotb.start_soon(kit_traffic(pins, rng, stop))
    await host_traffic(pins, rng, rounds)
    stop[0] = True
    await ClockCycles(dut.clk, 500)
    dut._log.info(f"kit lockstep OK: {ls.cycles} cycles, {ls.checked} comparisons, retired "
                  f"{ls.retired}, opcodes {sorted(ls.ops)}, sticky events seen per kit "
                  f"{[hex(e) for e in ls.kev]}")
    assert sum(ls.retired) > 1000, "too few instructions retired"


def rand_pool_cfg(rng):
    """Random line-coder pool config: random chains (owner / enable / direction per unit),
    real-ish CRC widths, short stuffing runs and pulse segments, faults that fire soon."""
    pick = rng.choice
    main = rand_cfg(
        rng, "pool", crc_w=pick([5, 8, 15, 16, 17, 24, 32, rng.randrange(64)]),
        st_n=pick([0, 3, 4, 5, 6, rng.randrange(16)]),
        pc_seg=[rng.randrange(4) << 8 | pick([0, 1, 2, 3, 5, rng.randrange(256)]) for _ in range(16)],
        **{n: pick([1, 2, 4, 8, 20, rng.randrange(1024)])
           for n in ("pc_thr0", "pc_thr1", "pc_thr2", "pc_min", "pc_max", "pc_idle")},
        fi_pos=pick([0, 1, 3, rng.randrange(256)]), fi_mag=pick([1, 2, 5, rng.randrange(256)]),
        fi_len=pick([1, 4, rng.randrange(256)]), fi_rmask=pick([3, 15, rng.randrange(256)]),
        fi_byp=int(rng.randrange(6) == 0),
        **{n: int(rng.randrange(4) > 0) for n in ("crc_en", "st_en", "nz_en", "bp_en", "fi_en")})
    lut = [rng.randrange(256) for _ in range(C.REGS["pool"][("lut", "w")][1])]
    c2 = rand_cfg(rng, "fi2", en=int(rng.randrange(4) > 0), byp=0)
    return main, lut, c2


async def pool_traffic(pins, rng, stop):
    """Random host access to the pool: config byte rewrites, FI seed loads, LUT writes, reads."""
    while not stop[0]:
        await ClockCycles(pins.dut.clk, rng.randrange(100, 600))
        op = rng.choices(["cfg", "own", "seed", "lut", "fi2", "read"], [3, 3, 1, 1, 1, 3])[0]
        if op == "own":                          # owners / enables / directions
            lo = C.field("pool", "crc_o")[0] // 8
            hi = sum(C.field("pool", "lt_o")[:2]) // 8
            await wr(pins, POOL + rng.randrange(lo, hi + 1), rng.randrange(256))
        elif op == "cfg":
            await wr(pins, POOL + rng.randrange(C.BLOCKS["pool"]["nbytes"]), rng.randrange(256))
        elif op == "seed":                       # FI1 seed load, or the FI2 byte that also loads its seed
            await wr(pins, POOL + rng.choice([PR[("fi_seed_load", "w")][0], PR[("fi2", "w")][0] + 7]), 0)
        elif op == "lut":
            await wr(pins, POOL + PR[("lut", "w")][0] + rng.randrange(PR[("lut", "w")][1]), rng.randrange(256))
        elif op == "fi2":
            await wr(pins, POOL + PR[("fi2", "w")][0] + rng.randrange(PR[("fi2", "w")][1]), rng.randrange(256))
        else:
            await rd1(pins, POOL + rng.randrange(16))


async def pool_reconfig(pins, rng, stop):
    """Whole new pool configs now and then: different chains, owners and coder modes."""
    while not stop[0]:
        await ClockCycles(pins.dut.clk, rng.randrange(4000, 12000))
        main, lut, c2 = rand_pool_cfg(rng)
        await wr(pins, POOL, main)
        await wr(pins, POOL + PR[("lut", "w")][0], lut + c2)


def rand_xpool_cfg(rng):
    """Extras pool: short timer periods, random shift / counter / pattern setup, random owners."""
    div = lambda: rng.choice([256, 512, 1024, 1536, 4096, rng.randrange(1 << 24)])  # noqa: E731
    return rand_cfg(rng, "xpool", div0=div(), div1=div(),
                    pmask=rng.choice([0xF, 0xFF, rng.randrange(1 << 32)]))


def rand_router_cfg(rng):
    """Router: random output sources / modes, lane inputs from random pins, inversion, filters."""
    return rand_cfg(rng, "router", isel=[rng.randrange(13) for _ in range(16)])


async def xr_traffic(pins, rng, stop):
    """Host writes to the extras pool / router, gctl toggles, status reads, uio pin activity."""
    while not stop[0]:
        await ClockCycles(pins.dut.clk, rng.randrange(100, 800))
        op = rng.choices(["x", "xall", "r", "rall", "gctl", "read", "uio", "pbo", "pbr", "glob"],
                         [3, 1, 3, 1, 1, 2, 4, 1, 3, 1])[0]
        if op == "x":
            await wr(pins, XPOOL + rng.randrange(22), rng.randrange(256))
        elif op == "xall":
            await wr(pins, XPOOL, rand_xpool_cfg(rng))
        elif op == "r":
            await wr(pins, ROUTER + rng.randrange(23), rng.randrange(256))
        elif op == "rall":
            await wr(pins, ROUTER, rand_router_cfg(rng))
        elif op == "gctl":
            await wr(pins, GR[("gctl", "rw")][0], rng.choice([1, 1, 1, 0]) | rng.randrange(32) << 1)
        elif op == "read":
            await rd1(pins, XPOOL + rng.choice([24, 25, 26, 0]))
        elif op == "pbo":                        # packet buffer owner kit
            bits = C.REG_BITS["pbuf_owner"]
            value = (rng.randrange(C.KITS) << bits["kit_lsb"]) | (rng.randrange(2) << bits["capture"])
            await wr(pins, PBUF + PBR[("owner", "w")][0], value)
        elif op == "pbr":                        # read address, strobe, read the word back
            ra = rng.randrange(16)
            await wr(pins, PBUF + PBR[("raddr", "w")][0], [ra & 0xFF, ra >> 8])
            await wr(pins, PBUF + PBR[("rd", "w")][0], 0)
            await rd(pins, PBUF + PBR[("word", "r")][0], 4)
        elif op == "glob":                       # ID, write checksum, control readback
            await rd(pins, 0x0000, 4)
        else:
            pins.uio = rng.randrange(256)
            pins.apply()


@cocotb.test()
async def test_system_lockstep(dut):
    """Every model at once (sequencer, 4 kits, line-coder pool, extras pool, router) against
    the RTL: random programs (pool actions, MOV pool_in, CFG to every target), random kit /
    pool / extras-pool / router configs, pin activity on ui and uio, host traffic to all."""
    seed = int(os.environ.get("SEED", random.randrange(1 << 30)))
    rounds = int(os.environ.get("ROUNDS", "40"))
    dut._log.info(f"system lockstep seed {seed}")
    rng = random.Random(seed)
    cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())
    dut.ena.value = 1
    pins = Pins(dut)
    dut.rst_n.value = 0
    ls = Lockstep(dut, kits=True, pool=True, xr=True)
    sram = dut.user_project.pbuf.i_SRAM_1P_behavioral_bm_bist   # packet buffer: no reset, start at 0
    for j in range(512):
        sram.memory[j].value = 0
    sram.dr_r.value = 0
    for h in ls.kh:                            # unreset: FIFO memories, MOV data to the pool
        h.md.value = 0
        for f in (h.u_txf, h.u_rxf):
            for j in range(2):
                f.mem[j].value = 0
    cocotb.start_soon(ls.run())
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
    await init_config(pins)                    # ends with a second reset: clean state, config kept
    for k in range(4):
        await wr(pins, kit_page(k), rand_kit_cfg(rng))
        await wr(pins, kit_page(k) + 0x1A, [0, 0, 0])
    main, lut, c2 = rand_pool_cfg(rng)
    await wr(pins, POOL, main)
    await wr(pins, POOL + PR[("lut", "w")][0], lut + c2)
    await wr(pins, XPOOL, rand_xpool_cfg(rng))
    await wr(pins, ROUTER, rand_router_cfg(rng))
    await wr(pins, 0x0003, 1)                  # protocol pins on
    ls.xcheck = True
    progs = [rand_prog(rng, list(range(32)), list(range(16)), (0, 1, 2, 3), act_w=12, wait_w=1,
                       movp_w=6)
             for _ in range(T)]
    for t, p in enumerate(progs):
        for i, w in enumerate(p):
            a = 64 * t + i
            await wr(pins, SEQ + 0x18, [a & 0xFF, a >> 8, w & 0xFF, w >> 8])
        await wr(pins, SEQ + 0x08 + t, 4 * t)
    await wr(pins, SEQ + 0x06, [rng.randrange(256), rng.randrange(256)])
    ls.full = True
    stop = [False]
    cocotb.start_soon(pin_wiggle(pins, rng, stop))
    await wr(pins, SEQ + 0x00, 0x00)
    for co in (kit_traffic, pool_traffic, pool_reconfig, xr_traffic):
        cocotb.start_soon(co(pins, rng, stop))
    await host_traffic(pins, rng, rounds)
    stop[0] = True
    await ClockCycles(dut.clk, 500)
    dut._log.info(f"system lockstep OK: {ls.cycles} cycles, {ls.checked} comparisons, retired "
                  f"{ls.retired}, pool events seen {ls.pev:#x}, pool activity {ls.pcov}, "
                  f"xpool/router activity {ls.xcov}")
    assert sum(ls.retired) > 1000, "too few instructions retired"
