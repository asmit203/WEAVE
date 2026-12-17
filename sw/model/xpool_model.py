# SPDX-License-Identifier: Apache-2.0
"""Cycle-accurate models of src/xpool.v (extras pool) and src/router.v (pin router).

Same conventions as the other models: `outputs()` gives the outputs for the
current state (and inputs, where the RTL is combinational), `step(...)`
advances one clock from the pre-edge state."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "isa"))
import weave_cfg as C  # noqa: E402

M32 = 0xFFFFFFFF


def bits(v, lo, n):
    return (v >> lo) & ((1 << n) - 1)


def put_byte(v, a, d):
    return v & ~(0xFF << (8 * a)) | d << (8 * a)


class Baud:
    """blk_baud: fractional accumulator, tick on wrap."""

    def __init__(self):
        self.acc = self.tick = 0

    def step(self, rst_n, en, restart, div, phase):
        if not rst_n or not en:
            self.acc, self.tick = 0, 0
        elif restart:
            self.acc, self.tick = phase, 0
        else:
            nxt = self.acc + 256
            wrap = int(nxt >= div)
            self.acc = ((nxt & 0xFFFFFF) - div) & 0xFFFFFF if wrap else nxt & 0xFFFFFF
            self.tick = wrap


class Shift:
    """blk_shift: 32-bit shift register, 1/2/4/8 bits per shift, LSB or MSB first."""

    def __init__(self):
        self.sh = 0

    def sout(self, bps, msb):
        if not msb:
            return self.sh & 0xFF
        n = 1 << bps
        return self.sh >> (32 - n)

    def step(self, rst_n, load, load_data, shift, sin, bps, msb):
        if not rst_n:
            self.sh = 0
        elif load:
            self.sh = load_data & M32
        elif shift:
            n = 1 << bps
            s = sin & ((1 << n) - 1)
            if not msb:
                self.sh = (s << (32 - n)) | (self.sh >> n)
            else:
                self.sh = ((self.sh << n) | s) & M32


class BitCnt:
    def __init__(self):
        self.count = self.done = 0

    def step(self, rst_n, clear, inc, n):
        if not rst_n or clear:
            self.count, self.done = 0, 0
            return
        last = int(((self.count + 1) & 63) == n)
        self.done = inc & last
        if inc:
            self.count = 0 if last else (self.count + 1) & 63


class Pattern:
    def __init__(self):
        self.window = self.match = 0

    def step(self, rst_n, clear, bit_in, bit_valid, val, mask, fill):
        if not rst_n or clear:
            self.window, self.match = (M32 if fill else 0), 0
            return
        nxt = ((self.window << 1) | bit_in) & M32
        self.match = bit_valid & int(((nxt ^ val) & mask) == 0)
        if bit_valid:
            self.window = nxt


XPOOL_INPUTS = ("rst_n", "wr", "waddr", "wdata", "raddr", "from_kits")


class XPoolModel:
    """weave_xpool: 2 timers, 2 shift registers, bit counter, pattern matcher, each owned by a kit."""
    K = 4

    def __init__(self):
        self.cfg = 0              # 176 bits, write-only
        self.t0, self.t1 = Baud(), Baud()
        self.h0, self.h1 = Shift(), Shift()
        self.bc, self.pm = BitCnt(), Pattern()
        self.rdata = 0

    def dec(self):
        f = {n: bits(self.cfg, lo, w) for n, (lo, w, _) in C.BLOCKS["xpool"]["fields"].items()}
        f["sh0"], f["sh1"] = f["sh0c"], f["sh1c"]
        f["owner"] = [bits(f["owner"], 2 * i, 2) for i in range(6)]     # t0 t1 h0 h1 bc pm
        return f

    def outputs(self, from_kits=0):
        f = self.dec()
        o = [self.t0.tick << 7, self.t1.tick << 6,
             (self.h0.sout(f["sh0"] & 3, f["sh0"] >> 2) & 1) << 5,
             (self.h1.sout(f["sh1"] & 3, f["sh1"] >> 2) & 1) << 4,
             self.bc.done << 3 | (self.bc.count & 3) << 1, self.pm.match]
        to_kits = 0
        for g in range(self.K):
            v = 0
            for u in range(6):
                if f["owner"][u] == g:
                    v ^= o[u]
            to_kits |= v << (8 * g)
        return {"to_kits": to_kits, "rdata": self.rdata}

    def step(self, rst_n=1, wr=0, waddr=0, wdata=0, raddr=0, from_kits=0):
        f = self.dec()
        s = [bits(from_kits, 8 * (o % self.K), 8) for o in f["owner"]]
        b = lambda v, i: (v >> i) & 1  # noqa: E731
        so0 = self.h0.sout(f["sh0"] & 3, f["sh0"] >> 2)
        so1 = self.h1.sout(f["sh1"] & 3, f["sh1"] >> 2)
        rw0, rw1, pwin = self.h0.sh, self.h1.sh, self.pm.window
        fold = lambda v: (v ^ v >> 8 ^ v >> 16 ^ v >> 24) & 0xFF  # noqa: E731
        rd = {24: fold(rw0), 25: fold(rw1), 26: fold(pwin)}.get(raddr, (so0 & 15) << 4 | (so1 & 15))

        self.t0.step(rst_n, 1, b(s[0], 7) | b(s[0], 0), f["div0"], f["ph0"] << 8)
        self.t1.step(rst_n, 1, b(s[1], 7) | b(s[1], 0), f["div1"], f["ph1"] << 8)
        self.h0.step(rst_n, b(s[2], 6), so1, b(s[2], 3) | b(s[2], 1), b(s[2], 2), f["sh0"] & 3, f["sh0"] >> 2)
        self.h1.step(rst_n, b(s[3], 6), rw0, b(s[3], 3) | b(s[3], 1), b(s[3], 2), f["sh1"] & 3, f["sh1"] >> 2)
        self.bc.step(rst_n, b(s[4], 5), b(s[4], 3), f["bcn"])
        self.pm.step(rst_n, b(s[5], 4), b(s[5], 2), b(s[5], 3), f["pval"], f["pmask"], f["pfill"])
        self.rdata = rd
        if wr and waddr < C.BLOCKS["xpool"]["nbytes"]:
            self.cfg = put_byte(self.cfg, waddr, wdata)


ROUTER_INPUTS = ("rst_n", "out_en", "lane_out", "lane_oe", "ui", "uio_in")


class RouterModel:
    """weave_router (L 4) plus its config store (project.v u_rcfg, 184 bits)."""
    L = 4

    def __init__(self):
        self.cfg = 0
        self.s1 = self.s2 = self.s3 = self.s4 = 0x1FFF
        self.uo = self.uio_out = self.uio_oe = 0
        self.lane_in = 0xFFFF
        self.warm = 0                 # RTL: lane_in held until the sync holds pin samples

    def write(self, wr, waddr, wdata):
        """Config store write (separate port: project-level byte bus)."""
        if wr and waddr < C.BLOCKS["router"]["nbytes"]:
            self.cfg = put_byte(self.cfg, waddr, wdata)

    def step(self, rst_n=1, out_en=0, lane_out=0, lane_oe=0, ui=0, uio_in=0):
        c, n = self.cfg, 4 * self.L
        F = C.BLOCKS["router"]["fields"]
        el = lambda name, i: bits(c, F[name][0] + F[name][2][1] * i, F[name][2][1])  # noqa: E731
        if not rst_n:
            self.s1 = self.s2 = self.s3 = self.s4 = 0x1FFF
            self.uo = self.uio_out = self.uio_oe = 0
            self.lane_in = (1 << n) - 1
            self.warm = 0
            return
        filt = (self.s2 & self.s3) | (self.s2 & self.s4) | (self.s3 & self.s4)
        cf = bits(c, F["filt"][0], F["filt"][1])
        pin_s = (cf & filt) | (~cf & self.s2 & 0x1FFF)
        if not out_en:
            uo = uio_out = uio_oe = 0
        else:
            uo, uio_out, uio_oe = self.uo, self.uio_out, self.uio_oe
            for i in range(14):
                src = el("osel", i) % n
                mode = el("omode", i)
                lo, oe = (lane_out >> src) & 1, (lane_oe >> src) & 1
                if i < 6:
                    v = 0 if mode == 0 else (1 - lo) if mode == 3 else lo
                    uo = uo & ~(1 << i) | v << i
                else:
                    j = i - 6
                    v = 0 if mode == 2 else (1 - lo) if mode == 3 else lo
                    e = 0 if mode == 0 else (1 - lo) if mode == 2 else oe
                    uio_out = uio_out & ~(1 << j) | v << j
                    uio_oe = uio_oe & ~(1 << j) | e << j
        lane_in = self.lane_in
        if self.warm >= 4:
            lane_in = 0
            for i in range(n):
                lane_in |= (((pin_s >> (el("isel", i) % 13)) & 1) ^ el("iinv", i)) << i
        else:
            self.warm += 1
        self.s4, self.s3, self.s2, self.s1 = self.s3, self.s2, self.s1, ((uio_in & 0xFF) << 5 | (ui & 0x1F))
        self.uo, self.uio_out, self.uio_oe, self.lane_in = uo, uio_out, uio_oe, lane_in
