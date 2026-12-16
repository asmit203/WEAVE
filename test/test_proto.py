# SPDX-License-Identifier: Apache-2.0
# Generic protocol test: compiles protocols/$PROTO.yaml with weavec, loads the
# image through the host SPI port (pins only, so it also runs at gate level),
# then runs the protocol's `test:` section:
#   loopback: {OUT_SIG: IN_SIG}     bench wires an output pin to an input pin
#   loopback_jitter: 8              random per-frame loopback delay 0..7 cycles (default 8)
#   loopback_idle: expr             cycles at one level before the delay is redrawn (default 32)
#   timeout_cycles / drain_cycles   wait for all RX words (default 2M) / then idle (2000)
#   data: [...]                     values d to send
#   send:    {lane, word: expr(d)}  host pushes each 32-bit word into the lane's TX FIFO
#   device:  {model: spi_target, cs, sck, mosi, miso, reply: expr(d)}  bench device, or
#            {model: i2c_target, scl, sda, addr, reply: [...]} (also resolves the OD bus)
#   device_expect: [...]            what the device must have received (default: data)
#   decode:  {oracle, <pins>, ..., expect_list}  oracle on captured pins == expect_list / data
#   receive: {lane, word: expr(w), expect: expr(d) | expect_list: [...]}  host pops RX words;
#            optional valid: expr(w) (0 = drop and count, e.g. framing error), max_invalid (default 0)
# Run: make proto P=uart [D="period=48"]  (PROTO / PROTO_D env for cocotb)

import collections
import os
import pathlib
import random
import sys

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from test import C, Pins, rd, rd1, start, wr  # noqa: E402,F401

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sw" / "weavec"))
import weavec  # noqa: E402
import bench  # noqa: E402  (oracles + bench devices, shared with sw/model/run_proto.py)
from bench import ORACLES, uart_decode  # noqa: E402,F401  (re-exported for older importers)

KIT_STATUS = C.REGS["kit"][("status", "r")][0]
KIT_TXSTAGE = C.REGS["kit"][("tx_stage", "w")][0]
KIT_RXWORD = C.REGS["kit"][("rx_word", "r")][0]
KIT_RXPOP = C.REGS["kit"][("rx_pop", "w")][0]
SB = C.REG_BITS["kit_status"]
TXF_FULL, RXF_EMPTY = 1 << SB["txf_full"], 1 << SB["rxf_empty"]


def chip_level(dut, p):
    """The chip's own level on an output signal: push-pull pins read the pin,
    open-drain pins 0 while pulling low (uio_oe set), else 1 (released)."""
    if p.get("mode") != "open_drain":
        return pin_value(dut, p)
    v = dut.uio_oe.value[p["index"] - 6]
    try:
        return 0 if int(v) else 1
    except ValueError:
        return 1


def drive_sig(pins, p, v):
    """Drive a bench level onto a signal's pin: an input signal's pin, or the
    uio pin of an open-drain output signal (the resolved bus)."""
    if p["dir"] == "out":
        b = p["index"] - 6
        pins.uio = (pins.uio & ~(1 << b)) | (int(v) << b)
        pins.apply()
    else:
        drive_in(pins, p, v)


async def run_device(dut, pins, sigs, dev):
    """Clock a bench.py device: chip output levels in, pin drives out, every clock."""
    outs = [s for s, p in sigs.items() if p["dir"] == "out"]
    for s, v in dev.initial().items():
        drive_sig(pins, sigs[s], v)
    while True:
        await RisingEdge(dut.clk)
        for s, v in dev.step({s: chip_level(dut, sigs[s]) for s in outs}).items():
            drive_sig(pins, sigs[s], v)


def pin_value(dut, p):
    """Current level of a compiled output pin (uo0-5 / uio0-7); X/Z reads 1.
    Open-drain pins read the bus (uio_in, resolved by the bench device)."""
    i = p["index"]
    if p.get("mode") == "open_drain":
        v = dut.uio_in.value[i - 6]
    else:
        v = dut.uo_out.value[i] if i < 6 else dut.uio_out.value[i - 6]
    try:
        return int(v)
    except ValueError:
        return 1


def drive_in(pins, p, v):
    i = p["index"]
    if i < 5:
        pins.set_ui(i, v)
    else:
        pins.uio = (pins.uio & ~(1 << (i - 5))) | (int(v) << (i - 5))
        pins.apply()


async def load_image(pins, image):
    dut = pins.dut
    for s in image:
        if s["op"] == "reset":
            dut.rst_n.value = 0
            await ClockCycles(dut.clk, 2)
            dut.rst_n.value = 1
            await ClockCycles(dut.clk, 2)
        else:
            await wr(pins, s["addr"], s["data"])


@cocotb.test()
async def test_proto(dut):
    await run_proto(dut)


async def run_proto(dut):
    name = os.environ.get("PROTO", "uart")
    ov = {}
    for d in os.environ.get("PROTO_D", "").split():           # "period=48 lat=12"
        k, _, v = d.partition("=")
        ov[k] = int(v, 0)
    comp = weavec.load(ROOT / "protocols" / f"{name}.yaml", ov)
    t = comp.spec.get("test") or {}
    params, sigs, lanes = comp.params, comp.pins, comp.lanes
    dut._log.info(f"protocol {name}: " + "; ".join(comp.report))
    pins = await start(dut)

    # Loopback with a random delay of 0..jitter-1 cycles, redrawn only after the line
    # has been at one level for `loopback_idle` cycles (expression of params; set it
    # longer than any constant run inside a frame, or bits get stretched / cut):
    # frames start at random phases to the sequencer slots, as from an async device.
    jit = max(int(t.get("loopback_jitter", 8)), 1)
    idle = int(weavec.evaluate(t.get("loopback_idle", 32), params, "test.loopback_idle"))
    assert idle >= jit, "test.loopback_idle must be >= loopback_jitter"
    rng = random.Random(int(os.environ.get("SEED", "1")))
    redraws = collections.Counter()
    for o, i in (t.get("loopback") or {}).items():
        po, pi = sigs[o], sigs[i]

        async def wire(po=po, pi=pi, o=o):
            hist = collections.deque([1] * jit, maxlen=jit)
            d, run = 0, idle
            while True:
                await RisingEdge(dut.clk)
                v = pin_value(dut, po)
                run = run + 1 if v == hist[-1] else 1
                hist.append(v)
                if run == idle:                       # once per idle stretch
                    d = rng.randrange(jit)
                    redraws[o] += 1
                drive_in(pins, pi, hist[-1 - d])
        cocotb.start_soon(wire())

    samples = {}
    for sig, p in sigs.items():
        if p["dir"] == "out":
            samples[sig] = []

    async def cap():
        while True:
            await RisingEdge(dut.clk)
            for sig, buf in samples.items():
                buf.append(pin_value(dut, sigs[sig]))

    data = t.get("data") or []
    dev = t.get("device")
    if dev:
        device = bench.make_device(dev, params, data, weavec.evaluate)
        cocotb.start_soon(run_device(dut, pins, sigs, device))

    await load_image(pins, comp.image)
    cocotb.start_soon(cap())
    await ClockCycles(dut.clk, 100)

    snd, rcv = t.get("send"), t.get("receive")
    got_rx, n_invalid = [], 0

    async def pop_rx(lane):
        nonlocal n_invalid
        page = C.KIT_PAGES[lanes[lane]["kit"]]
        while not (await rd1(pins, page + KIT_STATUS)) & RXF_EMPTY:
            b = await rd(pins, page + KIT_RXWORD, 4)
            w = b[0] | b[1] << 8 | b[2] << 16 | b[3] << 24
            await wr(pins, page + KIT_RXPOP, 0)
            if "valid" in rcv and not weavec.evaluate(rcv["valid"], {**params, "w": w}, "test.receive.valid"):
                n_invalid += 1                    # e.g. framing error: counted, not compared
                dut._log.info(f"receive {rcv['lane']}: invalid word {w:#x}")
                continue
            got_rx.append(weavec.evaluate(rcv["word"], {**params, "w": w}, "test.receive.word"))

    if snd:
        page = C.KIT_PAGES[lanes[snd["lane"]]["kit"]]
        for d in data:
            w = weavec.evaluate(snd["word"], {**params, "d": d}, "test.send.word")
            while (await rd1(pins, page + KIT_STATUS)) & TXF_FULL:
                if rcv:
                    await pop_rx(rcv["lane"])      # the 2-deep RX FIFO must not overflow
            await wr(pins, page + KIT_TXSTAGE, [(w >> 8) & 0xFF, (w >> 16) & 0xFF, (w >> 24) & 0xFF, w & 0xFF])
            if rcv:
                await pop_rx(rcv["lane"])
    if rcv:                                           # wait for every expected RX word
        n_exp = len(rcv.get("expect_list") or data)
        left = int(t.get("timeout_cycles", 2_000_000))
        while len(got_rx) < n_exp and left > 0:
            await ClockCycles(dut.clk, 500)
            left -= 500
            await pop_rx(rcv["lane"])
    await ClockCycles(dut.clk, int(t.get("drain_cycles", 2000)))
    if rcv:
        await pop_rx(rcv["lane"])

    if redraws:
        dut._log.info(f"loopback: delay redrawn {dict(redraws)} times (jitter {jit}, idle {idle})")
    dec = t.get("decode")
    if dec:
        got, exp = bench.run_oracle(dec, samples, params)
        exp = data if exp is None else exp
        assert got == exp, f"{dec['oracle']} oracle: {got}, expected {exp}"
        dut._log.info(f"decode ({dec['oracle']} oracle): {len(got)} values match")
    if dev:
        dev_got = device.got
        exp = t.get("device_expect", data)
        assert dev_got == exp, f"{dev['model']} received {dev_got}, expected {exp}"
        dut._log.info(f"device {dev['model']}: received {len(dev_got)} values, all match")
    if rcv:
        exp = rcv.get("expect_list") or \
            [weavec.evaluate(rcv.get("expect", "d"), {**params, "d": d}, "test.receive.expect") for d in data]
        assert got_rx == exp, f"RX lane {rcv['lane']}: {[hex(x) for x in got_rx]}, expected {[hex(x) for x in exp]}"
        max_inv = int(rcv.get("max_invalid", 0))
        assert n_invalid <= max_inv, f"RX lane {rcv['lane']}: {n_invalid} invalid words (max {max_inv})"
        dut._log.info(f"receive {rcv['lane']}: {len(got_rx)} values match, {n_invalid} invalid")
