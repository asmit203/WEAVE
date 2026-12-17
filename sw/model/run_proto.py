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

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
for p in (HERE, ROOT / "isa", ROOT / "sw" / "weavec"):
    sys.path.insert(0, str(p))
import weave_cfg as C  # noqa: E402
import bench  # noqa: E402  (oracles + bench devices, shared with test/test_proto.py)
import weavec  # noqa: E402
from chip_model import ChipModel  # noqa: E402


SCK_HALF = 4                                  # host SPI: as test/test.py
KIT_STATUS = C.REGS["kit"][("status", "r")][0]
KIT_TXSTAGE = C.REGS["kit"][("tx_stage", "w")][0]
KIT_RXWORD = C.REGS["kit"][("rx_word", "r")][0]
KIT_RXPOP = C.REGS["kit"][("rx_pop", "w")][0]
SEQ_IRQC = C.PAGES["seq"] + C.REGS["seq"][("irqc", "r")][0]
SB = C.REG_BITS["kit_status"]
TXF_FULL, RXF_EMPTY, TXF_EMPTY = 1 << SB["txf_full"], 1 << SB["rxf_empty"], 1 << SB["txf_empty"]


class Bench:
    """Pin state + a set of per-clock generator processes (one `yield` = one clock)."""

    def __init__(self, chip):
        self.chip = chip
        self.ui, self.uio, self.rst_n = 0x80, 0xFF, 0
        self.procs = []
        self.trace = []                       # per clock: (rst_n, ui, uio, uo, uio_out, uio_oe) before the edge

    def pin(self, p):
        """Level of a compiled output pin (uo0-5 / uio0-7); open-drain pins read the bus (uio_in)."""
        i = p["index"]
        if p.get("mode") == "open_drain":
            return (self.uio >> (i - 6)) & 1
        return (self.chip.uo_out >> i) & 1 if i < 6 else (self.chip.uio_out >> (i - 6)) & 1

    def chip_level(self, p):
        """The chip's own level on an output signal: open drain 0 while pulling low (uio_oe), else 1."""
        if p.get("mode") != "open_drain":
            return self.pin(p)
        return 0 if (self.chip.uio_oe >> (p["index"] - 6)) & 1 else 1

    def drive(self, p, v):
        i = p["index"]
        if i < 5:
            self.ui = (self.ui & ~(1 << i)) | (int(v) << i)
        else:
            self.uio = (self.uio & ~(1 << (i - 5))) | (int(v) << (i - 5))

    def drive_sig(self, p, v):
        """An input signal's pin, or the uio pin of an open-drain output (the resolved bus)."""
        if p["dir"] == "out":
            b = p["index"] - 6
            self.uio = (self.uio & ~(1 << b)) | (int(v) << b)
        else:
            self.drive(p, v)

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


def run_device(b, sigs, dev):
    """Clock a bench.py device: chip output levels in, pin drives out, every clock."""
    outs = [s for s, p in sigs.items() if p["dir"] == "out"]
    observe_oe = getattr(dev, "oe_signals", ())
    for s, v in dev.initial().items():
        b.drive_sig(sigs[s], v)
    pending = {}
    while True:
        yield
        # Match cocotb: a reply driven after the observed clock edge is
        # visible to the chip at the following edge.
        for s, v in pending.items():
            b.drive_sig(sigs[s], v)
        levels = {s: b.chip_level(sigs[s]) for s in outs}
        levels.update({f"{s}.oe": (b.chip.uio_oe >> (sigs[s]["index"] - 6)) & 1 for s in observe_oe})
        pending = dev.step(levels)


def run(name, overrides=None, seed=1, log=print, *, fault=None, control=False):
    """Run protocols/<name>.yaml's test on the model. Returns (errors, bench)."""
    comp = weavec.load(ROOT / "protocols" / f"{name}.yaml", overrides or {}, fault, control=control)
    t = comp.spec.get("test") or {}
    params, sigs, lanes = comp.params, comp.pins, comp.lanes
    log(f"protocol {name}: " + "; ".join(comp.report))
    b = Bench(ChipModel())
    ev = weavec.evaluate
    # loopback delay 0..jitter-1, redrawn once per idle stretch (loopback_idle cycles at one level)
    jit = max(int(t.get("loopback_jitter", 8)), 1)
    idle = int(ev(t.get("loopback_idle", 32), params, "test.loopback_idle"))
    assert idle >= jit, "test.loopback_idle must be >= loopback_jitter"
    rng = random.Random(seed)
    loopbacks = [(sigs[o], sigs[i], o) for o, i in (t.get("loopback") or {}).items()]
    idle_high = t.get("loopback_idle_high", False) or "loopback_idle_level" in t
    idle_level = int(t.get("loopback_idle_level", 1))   # wire level at idle (0: inverted line)

    def wire(po, pi):
        hist = collections.deque([idle_level] * jit, maxlen=jit)
        d, run = rng.randrange(jit) if idle_high else 0, idle
        while True:
            yield
            v = b.pin(po)
            run = run + 1 if v == hist[-1] else 1
            hist.append(v)
            if run == idle:
                d = rng.randrange(jit)
            b.drive(pi, hist[-1 - d])

    samples = {sig: [] for sig, p in sigs.items() if p["dir"] == "out"}
    inputs = {s: sigs[s]["index"] for s in t.get("observe", [])}
    input_samples = {s: [] for s in inputs}

    def cap():
        while True:
            yield
            for sig, buf in samples.items():
                buf.append(b.pin(sigs[sig]))
            for sig, i in inputs.items():
                input_samples[sig].append(((b.ui >> i) if i < 5 else (b.uio >> (i - 5))) & 1)

    vec = bench.Vectors(t, params, ev)
    data = vec.tx
    dev = t.get("device")
    device = bench.make_device(dev, params, data, ev) if dev else None
    master = bench.SpiMaster(t["master"], params, data, ev) if t.get("master") else None
    snd, rcv = t.get("send"), t.get("receive")

    def rx_expect():
        if fault is not None:
            return bench.rx_expected(rcv, params, vec, ev)
        if rcv.get("expect_list"):
            return rcv["expect_list"]
        if "expect" in rcv:
            return [ev(rcv["expect"], {**params, "d": d}, "test.receive.expect") for d in vec.line]
        return list(vec.line)
    got_rx, n_inv = [], [0]
    master_bits = []
    errs = []

    def pop_rx(lane):
        page = C.KIT_PAGES[lanes[lane]["kit"]]
        while not (yield from b.rd(page + KIT_STATUS))[0] & RXF_EMPTY:
            r = yield from b.rd(page + KIT_RXWORD, 4)
            w = r[0] | r[1] << 8 | r[2] << 16 | r[3] << 24
            yield from b.wr(page + KIT_RXPOP, 0)
            value = bench.rx_fifo_data(rcv, params, w, ev)
            if value is None:
                n_inv[0] += 1                       # e.g. framing error: counted, not compared
                log(f"receive {rcv['lane']}: invalid word {w:#x}")
                continue
            got_rx.append(value)

    def main():
        if master:
            for name, level in master.levels(1, 0, 0).items():
                b.drive_sig(sigs[name], level)
        yield from b.cycles(10)                     # test/test.py start(): 10 clocks of reset, 10 out
        b.rst_n = 1
        yield from b.cycles(10)
        for po, pi, _ in loopbacks:
            if idle_high:
                b.drive(pi, idle_level)
            else:
                b.start(wire(po, pi))
        if device:
            b.start(run_device(b, sigs, device))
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
        if idle_high:
            for po, pi, o in loopbacks:
                assert b.pin(po) == idle_level, f"loopback output {o} did not reach its idle level"
                b.start(wire(po, pi))
        if snd:
            page = C.KIT_PAGES[lanes[snd["lane"]]["kit"]]
            for index, d in enumerate(data):
                if isinstance(d, bench.Idle):             # silent interval: drain, then wait
                    while not (yield from b.rd(page + KIT_STATUS))[0] & TXF_EMPTY:
                        if rcv:
                            yield from pop_rx(rcv["lane"])
                    # Keep popping RX during the gap: replies arrive in it, and the
                    # RX FIFO is only two words deep.
                    end = b.chip.cycles + bench.idle_cycles(d, params)
                    while (left := end - b.chip.cycles) > 0:
                        yield from b.cycles(min(left, 500))
                        if rcv:
                            yield from pop_rx(rcv["lane"])
                    continue
                w = bench.tx_fifo_word(snd, params, d, ev)
                while (yield from b.rd(page + KIT_STATUS))[0] & TXF_FULL:
                    if rcv:
                        yield from pop_rx(rcv["lane"])
                yield from b.wr(page + KIT_TXSTAGE, [(w >> 8) & 0xFF, (w >> 16) & 0xFF, (w >> 24) & 0xFF, w & 0xFF])
                if rcv:
                    yield from pop_rx(rcv["lane"])
                if snd.get("wait_rx"):
                    for _ in range(200):
                        if len(got_rx) > index:
                            break
                        yield from b.cycles(20)
                        yield from pop_rx(rcv["lane"])
                    else:
                        raise AssertionError("timed out waiting for the reply before queuing another word")
        if device and callable(getattr(device, "start", None)):
            device.start()

        if master:
            miso = sigs[master.miso]
            oe = 1 << (miso["index"] - 6)
            for drives, clocks, capture in master.steps():
                for name, level in drives.items():
                    b.drive_sig(sigs[name], level)
                yield from b.cycles(clocks)
                if capture == "released":
                    if b.chip.uio_oe & oe:
                        errs.append("SPI target drove MISO while deselected")
                elif capture is not None:
                    master_bits.append(b.pin(miso) << capture)
                    if not b.chip.uio_oe & oe:
                        errs.append("SPI target disabled MISO at a sample edge")
            replies = [sum(master_bits[i:i + master.bits]) for i in range(0, len(master_bits), master.bits)]
            if replies != master.expected:
                errs.append(f"SPI target sent {replies}, expected {master.expected}")
            else:
                log(f"SPI target sent {len(replies)} words, all match")
        if rcv:                                     # wait for every expected RX word
            n_exp = len(rx_expect())
            left = ev(t.get("timeout_cycles", 2_000_000), params, "test.timeout_cycles")
            while len(got_rx) < n_exp and left > 0:
                yield from b.cycles(500)
                left -= 500
                yield from pop_rx(rcv["lane"])
        yield from b.cycles(ev(t.get("drain_cycles", 2000), params, "test.drain_cycles"))
        if rcv:
            yield from pop_rx(rcv["lane"])
        if t.get("fi_done"):
            code = (yield from b.rd(SEQ_IRQC))[0]
            if code != weavec.FAULT_DONE_CODE:
                errs.append(f"fi_done was not reported (sequencer IRQ code {code:#x})")

    b.run(main())
    samples.update(input_samples)
    dec = t.get("decode")
    if dec and fault is not None:
        errs += bench.fault_decode_errors(dec, samples, params, vec, log)
    elif dec:
        try:
            got, exp = bench.run_oracle(dec, samples, params, vec)
            exp = data if exp is None else exp
        except AssertionError as e:
            got, exp = f"error: {e}", data
        if got != exp:
            errs.append(f"decode ({dec['oracle']} oracle): {got}, expected {exp}")
        else:
            log(f"decode ({dec['oracle']} oracle): {len(got)} values match")
    errs += bench.run_sigrok(t.get("sigrok"), samples, params, log, vec)
    if dev:
        exp = t.get("device_expect", vec.device if vec.device is not None else data)
        if device.got != exp:
            errs.append(f"device {dev['model']} received {device.got}, expected {exp}")
        else:
            log(f"device {dev['model']}: received {len(device.got)} values, all match")
    if rcv and fault is not None:
        errs += bench.fault_rx_errors(rcv, got_rx, n_inv[0], rx_expect())
    elif rcv:
        exp = rx_expect()
        max_inv = int(rcv.get("max_invalid", 0))
        if got_rx != exp:
            errs.append(f"receive {rcv['lane']}: {[hex(x) for x in got_rx]}, expected {[hex(x) for x in exp]}")
        elif n_inv[0] > max_inv:
            errs.append(f"receive {rcv['lane']}: {n_inv[0]} invalid words (max {max_inv})")
        else:
            log(f"receive {rcv['lane']}: {len(got_rx)} values match, {n_inv[0]} invalid")
    errs += bench.run_spec_oracle(t, samples, params, vec, log)
    if control:
        errs += bench.fault_control_errors(comp, samples, vec, got_rx, n_inv[0], device, ev, log)
    log(f"{name}: {b.chip.cycles} model clocks")
    return errs, b


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("proto")
    ap.add_argument("-D", action="append", default=[], help="param override, name=value")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--fault", metavar="NAME", help="run a fault profile and its unfaulted control")
    a = ap.parse_args(argv)
    ov = {}
    for d in a.D:
        k, _, v = d.partition("=")
        ov[k] = int(v, 0)
    if a.fault is not None:
        control_errs, _ = run(a.proto, ov, a.seed, fault=a.fault, control=True)
        errs, _ = run(a.proto, ov, a.seed, fault=a.fault)
        errs = [f"unfaulted control: {e}" for e in control_errs] + errs
    else:
        errs, _ = run(a.proto, ov, a.seed)
    for e in errs:
        print(f"FAIL {e}")
    print(f"{a.proto}: L1 (model) {'FAIL' if errs else 'PASS'}")
    return 1 if errs else 0


if __name__ == "__main__":
    sys.exit(main())
