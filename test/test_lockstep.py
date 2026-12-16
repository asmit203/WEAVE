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
import weave_isa as I  # noqa: E402
from seq_model import SeqModel  # noqa: E402
from kit_model import INPUTS as KIT_INPUTS, KitModel  # noqa: E402
from weave_asm import encode  # noqa: E402
from test import SEQ, Pins, init_config, kit_page, rd1, wr  # noqa: E402

T, PROG = 6, 48          # threads, words per thread (thread t at word 64 * t)
SAFE_READS = [I.MOV_READ[p] for p in ("ts_lo", "ts_hi", "pool_hi", "x_lo")] + [12, 13, 14, 15]
SEQ_FLAGS = list(range(24, 32))  # sequencer-side flags (kit flags need the kit model)
KIT_OUTS = ("flags", "mov_a", "mov_b", "mov_c", "lane_out", "lane_oe", "to_pool", "to_x", "rx_push",
            "irq", "rdata")
KIT_STATE = {"acts": "acts", "mw": "mw", "mp": "mp", "stopped": "stopped", "bank": "bank",
             "sp_out": "sp_out", "sp_oe": "sp_oe", "smx": "smx", "cfg": "cfg", "tx_stage": "tx_stage",
             "acc": "u_b0.acc", "tick0": "tick0", "edg0": "edg0", "edg1": "edg1", "prev0": "u_e0.prev",
             "prev1": "u_e1.prev", "hist": "u_s.hist", "sbit": "sbit", "sval": "sval", "bcount": "bcount",
             "bdone": "bdone", "sh": "u_sh.sh", "sticky": "sticky", "md": "md", "mport": "mport"}

STATE = ("halt", "sig", "db", "tbl", "cnt", "v1", "v2", "v3", "t1", "t2", "t3", "p1", "p2", "p3",
         "ir", "kb3", "cf3", "db3", "irqc", "tsl", "tsc", "dsel", "commit", "tbl_sh", "h_pend")
PER_THREAD = {"pc": 8, "fpc": 8, "cf": 2}


def rand_prog(rng, flags=SEQ_FLAGS, reads=SAFE_READS, cfg_tgts=(0, 1, 2, 3)):
    """One thread's program: register prologue, random body, JMP back to the body."""
    p = []
    for r in range(4):
        v = rng.randrange(1 << 16)
        p += [encode("LDI", rd=r, ldm=0, imm8=v & 0xFF), encode("LDI", rd=r, ldm=1, imm8=v >> 8)]
    body0 = len(p)
    while len(p) < PROG - 1:
        pc = len(p)
        k = rng.choices(["ldi", "alui", "alu", "jmp", "jf", "jtab", "wait", "sys", "act", "mov",
                         "cfg", "setp", "rsvd"],
                        [8, 8, 14, 5, 5, 2, 2, 8, 3, 4, 2, 2, 1])[0]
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
            g, mask = rng.randrange(4), rng.randrange(1 << 10)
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
    def __init__(self, dut, kits=False):
        self.dut, self.s = dut, dut.user_project.u_seq
        self.m = SeqModel(T=T, K=4)
        self.kh = [dut.user_project.g_kit[k].u_kit for k in range(4)] if kits else []
        self.km = [KitModel(kid=k) for k in range(len(self.kh))]
        self.kev = [0] * len(self.kh)          # sticky events seen per kit
        self.full = os.environ.get("FULL", "0") == "1"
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
                    if m.v3:
                        self.retired[m.t3 % T] += 1
                        self.ops.add(m.ir >> 12)
            rst = to_int(s.rst_n.value)[0]
            ins = {k: to_int(getattr(s, k).value)[0]
                   for k in ("wr", "waddr", "wdata", "kit_flags", "kit_rx", "kit_sh", "kit_st")}
            m.step(rst, **ins)
            for k, (h, km) in enumerate(zip(self.kh, self.km)):
                kin = {}
                for n in KIT_INPUTS:
                    v, known = to_int(getattr(h, n).value)
                    w = len(getattr(h, n).value)
                    if self.full and n in ("lane_in", "pool_in", "x_in", "act_in", "act_kit") \
                            and known != (1 << w) - 1:
                        xp = self.dut.user_project.u_xpool
                        raise AssertionError(f"cycle {self.cycles}: kit{k}.{n} has X bits "
                                             f"(known {known:#x}): environment X, the model sees 0\n"
                                             f"  xpool t0 acc {xp.u_t0.acc.value} restart {xp.u_t0.restart.value} "
                                             f"div {xp.div0.value} owner {xp.owner.value} from_kits {xp.from_kits.value}")
                    kin[n] = v
                km.step(**kin)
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


    def check_kit(self, k, h, km):
        ins = {n: to_int(getattr(h, n).value)[0] for n in ("lane_in", "pool_in", "x_in")}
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
            slots = [rng.randrange(8) for _ in range(8)]
            v = sum(x << (3 * i) for i, x in enumerate(slots))
            await wr(pins, SEQ + 0x02, [v & 0xFF, (v >> 8) & 0xFF, v >> 16, 1])   # + commit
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


def rand_kit_cfg(rng):
    """Random config, biased to an active kit: timer on, short bit periods, edges armed."""
    c = [rng.randrange(256) for _ in range(26)]
    c[1] = rng.choice([2, 4, 8, rng.randrange(256)])        # divider [15:8]: 2..255 cycles
    c[2] = rng.choice([0, 0, 0, 1])                         # divider [23:16]
    c[3] = rng.choice([0, c[1] // 2, rng.randrange(256)])   # phase
    c[5] |= rng.choice([0x5, 0xA, 0xF])                     # both edge detectors armed
    if rng.randrange(5):
        c[16] |= 0x02                                       # rmisc[0] = cfg[129]: timer on
    return c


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
    await init_config(pins)
    # second reset: config has no reset and survives, while counters / accumulators that ran
    # on X config before init_config (e.g. extras-pool timers) restart from known values
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 4)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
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
