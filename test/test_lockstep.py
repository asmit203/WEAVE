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
from weave_asm import encode  # noqa: E402
from test import SEQ, Pins, init_config, wr  # noqa: E402

T, PROG = 6, 48          # threads, words per thread (thread t at word 64 * t)
SAFE_READS = [I.MOV_READ[p] for p in ("ts_lo", "ts_hi", "pool_hi", "x_lo")] + [12, 13, 14, 15]
FLAG_SET = list(range(24, 32))   # sequencer-side flags (kit flags depend on kit state)

STATE = ("halt", "sig", "db", "tbl", "cnt", "v1", "v2", "v3", "t1", "t2", "t3", "p1", "p2", "p3",
         "ir", "kb3", "cf3", "db3", "irqc", "tsl", "tsc", "dsel", "commit", "tbl_sh", "h_pend")
PER_THREAD = {"pc": 8, "fpc": 8, "cf": 2}


def rand_prog(rng):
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
            w = encode(rng.choice(["JF", "JNF"]), rel7=rel & 0x7F, flag=rng.choice(FLAG_SET))
        elif k == "jtab":
            sz = rng.choice([2, 4])
            w = encode("JTAB", rd=r, jtw=I.JTAB_SIZES[sz], addr8=rng.randrange(body0, PROG - sz))
        elif k == "wait":
            w = encode("WAIT", wpol=rng.randrange(2), wclr=rng.randrange(2),
                       flagb=rng.choice(FLAG_SET), flag=rng.choice(FLAG_SET))
        elif k == "sys":
            sub = rng.choices(list(I.SYS.values()), [6, 1, 2, 4, 3, 2, 2, 2])[0]
            w = encode("SYS", sub=sub, imm8=imm)
        elif k == "act":
            w = encode("ACT", agrp=rng.randrange(4), amask=rng.randrange(1 << 10))
        elif k == "mov":
            if rng.randrange(2):
                w = encode("MOV", rd=r, mdir=0, mport=rng.choice(SAFE_READS))
            else:
                w = encode("MOV", rd=r, mdir=1, mport=rng.randrange(16))
        elif k == "cfg":
            w = encode("CFG", rd=r, ctgt=rng.randrange(4), imm8=imm)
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
    def __init__(self, dut):
        self.dut, self.s = dut, dut.user_project.u_seq
        self.m = SeqModel(T=T, K=4)
        self.full = os.environ.get("FULL", "0") == "1"
        self.cycles = self.checked = 0
        self.retired = [0] * T
        self.ops = set()
        self.synced = False

    def cmp(self, name, h, mval):
        v, known = to_int(h.value)
        if (v ^ mval) & known:
            raise AssertionError(f"cycle {self.cycles}: {name} RTL {v:#x} (known {known:#x}) model {mval:#x}")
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
                    if m.v3:
                        self.retired[m.t3 % T] += 1
                        self.ops.add(m.ir >> 12)
            rst = to_int(s.rst_n.value)[0]
            ins = {k: to_int(getattr(s, k).value)[0]
                   for k in ("wr", "waddr", "wdata", "kit_flags", "kit_rx", "kit_sh", "kit_st")}
            m.step(rst, **ins)
            if not rst:
                self.synced = True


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
