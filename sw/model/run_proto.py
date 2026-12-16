# SPDX-License-Identifier: Apache-2.0
"""make proto step 2: run a protocol's `test:` section on the whole-chip Python model
(chip_model.ChipModel), pins only, with the same bench as test/test_proto.py:
host SPI loads the weavec image, loopback wires with per-frame jitter, bench devices,
output capture, oracles, RX pops. Evidence level L1 (PROTOCOLS.md).

  python3 sw/model/run_proto.py uart [-D period=48] [--seed 1]

Bench timing follows cocotb: at each clock edge the bench reads the pins as they were
before the edge and its drives take effect at the next edge."""
import argparse
import collections
import pathlib
import random
import sys
import types

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
for p in (HERE, ROOT / "isa", ROOT / "sw" / "weavec", ROOT / "test"):
    sys.path.insert(0, str(p))
import weave_cfg as C  # noqa: E402
import weavec  # noqa: E402
from chip_model import ChipModel  # noqa: E402


def _oracles():
    """Oracles live in test/test_proto.py; without cocotb (outside the container) import
    it behind a stub. To be replaced by a cocotb-free shared bench module."""
    try:
        import cocotb  # noqa: F401
    except ImportError:
        class Any(types.ModuleType):
            def __getattr__(self, n):
                return Any(n)

            def __call__(self, *a, **k):          # decorators pass through, factories give stubs
                return a[0] if a and callable(a[0]) else Any("stub")
        for n in ("cocotb", "cocotb.clock", "cocotb.triggers"):
            sys.modules[n] = Any(n)
    import test_proto
    return test_proto.ORACLES


ORACLES = _oracles()
SCK_HALF = 4                                  # host SPI: as test/test.py
KIT_STATUS = C.REGS["kit"][("status", "r")][0]
KIT_TXSTAGE = C.REGS["kit"][("tx_stage", "w")][0]
KIT_RXWORD = C.REGS["kit"][("rx_word", "r")][0]
KIT_RXPOP = C.REGS["kit"][("rx_pop", "w")][0]
SB = C.REG_BITS["kit_status"]
TXF_FULL, RXF_EMPTY = 1 << SB["txf_full"], 1 << SB["rxf_empty"]


class Bench:
    """Pin state + a set of per-clock generator processes (one `yield` = one clock)."""

    def __init__(self, chip):
        self.chip = chip
        self.ui, self.uio, self.rst_n = 0x80, 0xFF, 0
        self.procs = []
        self.trace = []                       # per clock: (rst_n, ui, uio, uo, uio_out, uio_oe) before the edge

    def pin(self, p):
        """Level of a compiled output pin (uo0-5 / uio0-7)."""
        i = p["index"]
        return (self.chip.uo_out >> i) & 1 if i < 6 else (self.chip.uio_out >> (i - 6)) & 1

    def drive(self, p, v):
        i = p["index"]
        if i < 5:
            self.ui = (self.ui & ~(1 << i)) | (int(v) << i)
        else:
            self.uio = (self.uio & ~(1 << (i - 5))) | (int(v) << (i - 5))

    def set_ui(self, bit, v):
        self.ui = (self.ui & ~(1 << bit)) | (int(v) << bit)

    def start(self, gen):
        self.procs.append(gen)

    def clock(self):
        c = self.chip
        self.trace.append((self.rst_n, self.ui, self.uio, c.uo_out, c.uio_out, c.uio_oe))
        for g in list(self.procs):
            try:
                next(g)
            except StopIteration:
                self.procs.remove(g)
        c.step(self.ui, self.uio, self.rst_n)

    def run(self, main):
        """Clock until the main process ends; returns its value."""
        while True:
            try:
                next(main)
            except StopIteration as e:
                return e.value
            self.clock()

    # host SPI (processes: use with `yield from`)
    def cycles(self, n):
        for _ in range(n):
            yield

    def xfer(self, out_bytes):
        got = []
        self.set_ui(7, 0)
        yield from self.cycles(SCK_HALF)
        for b in out_bytes:
            v = 0
            for i in range(7, -1, -1):
                self.set_ui(5, (b >> i) & 1)
                yield from self.cycles(SCK_HALF)
                v = (v << 1) | (self.chip.uo_out >> 7) & 1
                self.set_ui(6, 1)
                yield from self.cycles(SCK_HALF)
                self.set_ui(6, 0)
            got.append(v)
        yield from self.cycles(SCK_HALF)
        self.set_ui(7, 1)
        yield from self.cycles(2 * SCK_HALF)
        return got

    def wr(self, addr, data):
        data = [data] if isinstance(data, int) else list(data)
        yield from self.xfer([0x02, addr >> 8, addr & 0xFF] + data)

    def rd(self, addr, n=1):
        got = yield from self.xfer([0x03, addr >> 8, addr & 0xFF, 0] + [0] * n)
        return got[4:]


def spi_target(b, sigs, dev, replies, got):
    """Mode-0 SPI target, as test/test_proto.py spi_target."""
    cs, sck, mosi, miso = (sigs[dev[k]] for k in ("cs", "sck", "mosi", "miso"))
    n, prev_cs, prev_sck, rx, nb, tx, active = 0, 1, 0, 0, 0, 0, False
    b.drive(miso, 1)
    while True:
        yield
        c, k = b.pin(cs), b.pin(sck)
        if c:
            active = True
        if prev_cs and not c and active:
            tx = replies[n] if n < len(replies) else 0xFF
            rx, nb = 0, 0
            b.drive(miso, (tx >> 7) & 1)
        elif not c and prev_sck and not k:
            tx = (tx << 1) & 0xFF
            b.drive(miso, (tx >> 7) & 1)
        if not c and not prev_sck and k:
            rx, nb = (rx << 1) | b.pin(mosi), nb + 1
        if not prev_cs and c and nb:
            got.append(rx if nb == 8 else (rx, nb))
            n += 1
            nb = 0
            b.drive(miso, 1)
        prev_cs, prev_sck = c, k


def run(name, overrides=None, seed=1, log=print):
    """Run protocols/<name>.yaml's test on the model. Returns (errors, bench)."""
    comp = weavec.load(ROOT / "protocols" / f"{name}.yaml", overrides or {})
    t = comp.spec.get("test") or {}
    params, sigs, lanes = comp.params, comp.pins, comp.lanes
    log(f"protocol {name}: " + "; ".join(comp.report))
    b = Bench(ChipModel())
    ev = weavec.evaluate
    jit = int(t.get("loopback_jitter", 8))
    rng = random.Random(seed)

    def wire(po, pi):
        hist = collections.deque([1] * 64, maxlen=64)
        d = 0
        while True:
            yield
            hist.append(b.pin(po))
            if len(set(list(hist)[-32:])) == 1:
                d = rng.randrange(max(jit, 1))
            b.drive(pi, hist[-1 - d])

    samples = {sig: [] for sig, p in sigs.items() if p["dir"] == "out"}

    def cap():
        while True:
            yield
            for sig, buf in samples.items():
                buf.append(b.pin(sigs[sig]))

    data = t.get("data") or []
    dev, dev_got = t.get("device"), []
    snd, rcv = t.get("send"), t.get("receive")
    got_rx = []

    def pop_rx(lane):
        page = C.KIT_PAGES[lanes[lane]["kit"]]
        while not (yield from b.rd(page + KIT_STATUS))[0] & RXF_EMPTY:
            w = yield from b.rd(page + KIT_RXWORD, 4)
            yield from b.wr(page + KIT_RXPOP, 0)
            got_rx.append(ev(rcv["word"], {**params, "w": w[0] | w[1] << 8 | w[2] << 16 | w[3] << 24},
                             "test.receive.word"))

    def main():
        # tests/test.py start(): 10 clocks of reset, 10 out of reset
        yield from b.cycles(10)
        b.rst_n = 1
        yield from b.cycles(10)
        for o, i in (t.get("loopback") or {}).items():
            b.start(wire(sigs[o], sigs[i]))
        if dev:
            assert dev["model"] == "spi_target", f"unknown device model {dev['model']}"
            replies = [ev(dev.get("reply", "0xFF"), {**params, "d": d}, "test.device.reply") for d in data]
            b.start(spi_target(b, sigs, dev, replies, dev_got))
        for s in comp.image:
            if s["op"] == "reset":
                b.rst_n = 0
                yield from b.cycles(2)
                b.rst_n = 1
                yield from b.cycles(2)
            else:
                yield from b.wr(s["addr"], s["data"])
        b.start(cap())
        yield from b.cycles(100)
        if snd:
            page = C.KIT_PAGES[lanes[snd["lane"]]["kit"]]
            for d in data:
                w = ev(snd["word"], {**params, "d": d}, "test.send.word")
                while (yield from b.rd(page + KIT_STATUS))[0] & TXF_FULL:
                    if rcv:
                        yield from pop_rx(rcv["lane"])
                yield from b.wr(page + KIT_TXSTAGE, [(w >> 8) & 0xFF, (w >> 16) & 0xFF, (w >> 24) & 0xFF, w & 0xFF])
                if rcv:
                    yield from pop_rx(rcv["lane"])
        yield from b.cycles(int(t.get("drain_cycles", 2000)))
        if rcv:
            yield from pop_rx(rcv["lane"])

    b.run(main())
    errs = []
    dec = t.get("decode")
    if dec:
        kw = {k: v for k, v in dec.items() if k != "oracle"}
        try:
            got = ORACLES[dec["oracle"]](samples, params, **kw)
        except AssertionError as e:
            got = f"error: {e}"
        if got != data:
            errs.append(f"decode ({dec['oracle']} oracle): {got if isinstance(got, str) else [hex(x) for x in got]}")
        else:
            log(f"decode ({dec['oracle']} oracle): {len(got)} values match")
    if dev:
        if dev_got != data:
            errs.append(f"device {dev['model']} received {[hex(x) if isinstance(x, int) else x for x in dev_got]}")
        else:
            log(f"device {dev['model']}: received {len(dev_got)} values, all match")
    if rcv:
        exp = [ev(rcv.get("expect", "d"), {**params, "d": d}, "test.receive.expect") for d in data]
        if got_rx != exp:
            errs.append(f"receive {rcv['lane']}: {[hex(x) for x in got_rx]}, expected {[hex(x) for x in exp]}")
        else:
            log(f"receive {rcv['lane']}: {len(got_rx)} values match")
    log(f"{name}: {b.chip.cycles} model clocks")
    return errs, b


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("proto")
    ap.add_argument("-D", action="append", default=[], help="param override, name=value")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args(argv)
    ov = {}
    for d in a.D:
        k, _, v = d.partition("=")
        ov[k] = int(v, 0)
    errs, _ = run(a.proto, ov, a.seed)
    for e in errs:
        print(f"FAIL {e}")
    print(f"{a.proto}: L1 (model) {'FAIL' if errs else 'PASS'}")
    return 1 if errs else 0


if __name__ == "__main__":
    sys.exit(main())
