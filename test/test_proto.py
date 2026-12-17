# SPDX-License-Identifier: Apache-2.0
# Generic protocol test: compiles protocols/$PROTO.yaml with weavec, loads the
# image through the host SPI port (pins only, so it also runs at gate level),
# then runs the protocol's `test:` section:
#   loopback: {OUT_SIG: IN_SIG}     bench wires an output pin to an input pin
#   loopback_jitter: 8              random per-frame loopback delay 0..7 cycles (default 8)
#   loopback_idle: expr             cycles at one level before the delay is redrawn (default 32)
#   loopback_idle_high: true       hold loopback inputs high through setup, then connect
#   loopback_idle_level: 0          same, for a line that idles low (inverted UART)
#   timeout_cycles / drain_cycles   wait for all RX words (default 2M) / then idle (2000)
#   observe: [IN_SIG, ...]          capture bench-driven inputs alongside outputs
#   data: [...]                     values d (or parameter expressions) to send
#   send:    {lane, word: expr(d)}  host pushes each 32-bit word into the lane's TX FIFO
#            use codec: uart in place of word/valid for the UART host FIFO format
#   device:  {model: spi_target, cs, sck, mosi, miso, reply: expr(d)}  bench device, or
#            {model: i2c_target, scl, sda, addr, reply: [...]} (also resolves the OD bus)
#   device_expect: [...]            what the device must have received (default: data)
#   decode:  {oracle, <pins>, ..., expect_list}  oracle on captured pins == expect_list / data
#   receive: {lane, word: expr(w), expect: expr(d) | expect_list: [...]}  host pops RX words;
#            optional valid: expr(w) (0 = drop and count, e.g. framing error), max_invalid (default 0)
# Run: make proto P=uart [D="period=48"]  (PROTO / PROTO_D env for cocotb)
# Fault profiles: [{name, type, lane, pos, mag, len, repeat, rand: {mask, seed},
#                   injector, fire_at, expect: {receive: {min_invalid, max_invalid},
#                   decode: {reject: REGEX}, device_expect, fi_done}}]
# fire_at defaults to fault_fire. Optional params and test overrides are shared
# with the unfaulted control. fi_done: true requires a done_at program label.
# Run: make proto-fault P=uart [F=parity_flip] [GATES=yes]

import collections
import os
import pathlib
import random
import sys

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge, Timer
from cocotb.utils import get_sim_time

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
SEQ_IRQC = C.PAGES["seq"] + C.REGS["seq"][("irqc", "r")][0]
SB = C.REG_BITS["kit_status"]
TXF_FULL, RXF_EMPTY, TXF_EMPTY = 1 << SB["txf_full"], 1 << SB["rxf_empty"], 1 << SB["txf_empty"]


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
    observe_oe = getattr(dev, "oe_signals", ())
    for s, v in dev.initial().items():
        drive_sig(pins, sigs[s], v)
    while True:
        await RisingEdge(dut.clk)
        levels = {s: chip_level(dut, sigs[s]) for s in outs}
        levels.update({f"{s}.oe": int(dut.uio_oe.value[sigs[s]["index"] - 6]) for s in observe_oe})
        for s, v in dev.step(levels).items():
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


async def run_proto(dut, name=None, overrides=None, *, fault=None, control=False):
    if name is None:
        name = os.environ.get("PROTO", "uart")
    if overrides is None:
        overrides = {}
        for d in os.environ.get("PROTO_D", "").split():       # "period=48 lat=12"
            k, _, v = d.partition("=")
            overrides[k] = int(v, 0)
    comp = weavec.load(ROOT / "protocols" / f"{name}.yaml", overrides, fault, control=control)
    t = comp.spec.get("test") or {}
    params, sigs, lanes = comp.params, comp.pins, comp.lanes
    dut._log.info(f"protocol {name}: " + "; ".join(comp.report))
    core_ps = 16_666 if t.get("master") else 16_000
    pins = await start(dut, period_ps=core_ps)

    # Loopback with a random delay of 0..jitter-1 cycles, redrawn only after the line
    # has been at one level for `loopback_idle` cycles (expression of params; set it
    # longer than any constant run inside a frame, or bits get stretched / cut):
    # frames start at random phases to the sequencer slots, as from an async device.
    jit = max(int(t.get("loopback_jitter", 8)), 1)
    idle = int(weavec.evaluate(t.get("loopback_idle", 32), params, "test.loopback_idle"))
    assert idle >= jit, "test.loopback_idle must be >= loopback_jitter"
    rng = random.Random(int(os.environ.get("SEED", "1")))
    redraws = collections.Counter()
    loopbacks = [(sigs[o], sigs[i], o) for o, i in (t.get("loopback") or {}).items()]
    idle_high = t.get("loopback_idle_high", False) or "loopback_idle_level" in t
    idle_level = int(t.get("loopback_idle_level", 1))   # wire level at idle (0: inverted line)

    async def wire(po, pi, o):
        hist = collections.deque([idle_level] * jit, maxlen=jit)
        d, run = rng.randrange(jit) if idle_high else 0, idle
        while True:
            await RisingEdge(dut.clk)
            v = pin_value(dut, po)
            run = run + 1 if v == hist[-1] else 1
            hist.append(v)
            if run == idle:                       # once per idle stretch
                d = rng.randrange(jit)
                redraws[o] += 1
            drive_in(pins, pi, hist[-1 - d])

    for po, pi, o in loopbacks:
        if idle_high:
            drive_in(pins, pi, idle_level)
        else:
            cocotb.start_soon(wire(po, pi, o))

    samples = {}
    for sig, p in sigs.items():
        if p["dir"] == "out":
            samples[sig] = []
    inputs = {s: sigs[s]["index"] for s in t.get("observe", [])}
    input_samples = {s: [] for s in inputs}

    async def cap():
        while True:
            await RisingEdge(dut.clk)
            for sig, buf in samples.items():
                buf.append(pin_value(dut, sigs[sig]))
            for sig, i in inputs.items():
                pin = dut.ui_in.value[i] if i < 5 else dut.uio_in.value[i - 5]
                input_samples[sig].append(int(pin))

    vec = bench.Vectors(t, params, weavec.evaluate)
    data = vec.tx
    master = bench.SpiMaster(t["master"], params, data, weavec.evaluate) if t.get("master") else None
    if master:
        for name, level in master.levels(1, 0, 0).items():
            drive_sig(pins, sigs[name], level)
    dev = t.get("device")
    if dev:
        device = bench.make_device(dev, params, data, weavec.evaluate)
        cocotb.start_soon(run_device(dut, pins, sigs, device))

    await load_image(pins, comp.image)
    cocotb.start_soon(cap())
    await ClockCycles(dut.clk, 100)
    if idle_high:
        for po, pi, o in loopbacks:
            assert pin_value(dut, po) == idle_level, f"loopback output {o} did not reach its idle level"
            cocotb.start_soon(wire(po, pi, o))

    snd, rcv = t.get("send"), t.get("receive")

    def rx_expect():
        if fault is not None:
            return bench.rx_expected(rcv, params, vec, weavec.evaluate)
        if rcv.get("expect_list"):
            return rcv["expect_list"]
        if "expect" in rcv:
            return [weavec.evaluate(rcv["expect"], {**params, "d": d}, "test.receive.expect") for d in vec.line]
        return list(vec.line)
    got_rx, n_invalid = [], 0

    async def pop_rx(lane):
        nonlocal n_invalid
        page = C.KIT_PAGES[lanes[lane]["kit"]]
        while not (await rd1(pins, page + KIT_STATUS)) & RXF_EMPTY:
            b = await rd(pins, page + KIT_RXWORD, 4)
            w = b[0] | b[1] << 8 | b[2] << 16 | b[3] << 24
            await wr(pins, page + KIT_RXPOP, 0)
            value = bench.rx_fifo_data(rcv, params, w, weavec.evaluate)
            if value is None:
                n_invalid += 1                    # e.g. framing error: counted, not compared
                dut._log.info(f"receive {rcv['lane']}: invalid word {w:#x}")
                continue
            got_rx.append(value)

    if snd:
        page = C.KIT_PAGES[lanes[snd["lane"]]["kit"]]
        for index, d in enumerate(data):
            if isinstance(d, bench.Idle):                 # silent interval: drain, then wait
                while not (await rd1(pins, page + KIT_STATUS)) & TXF_EMPTY:
                    if rcv:
                        await pop_rx(rcv["lane"])
                # Keep popping RX during the gap: replies arrive in it, and the RX
                # FIFO is only two words deep.
                end = get_sim_time("ps") + bench.idle_cycles(d, params) * core_ps
                while (left := int(end - get_sim_time("ps")) // core_ps) > 0:
                    await ClockCycles(dut.clk, min(left, 500))
                    if rcv:
                        await pop_rx(rcv["lane"])
                continue
            w = bench.tx_fifo_word(snd, params, d, weavec.evaluate)
            while (await rd1(pins, page + KIT_STATUS)) & TXF_FULL:
                if rcv:
                    await pop_rx(rcv["lane"])      # the 2-deep RX FIFO must not overflow
            await wr(pins, page + KIT_TXSTAGE, [(w >> 8) & 0xFF, (w >> 16) & 0xFF, (w >> 24) & 0xFF, w & 0xFF])
            if rcv:
                await pop_rx(rcv["lane"])
            if snd.get("wait_rx"):
                for _ in range(200):
                    if len(got_rx) > index:
                        break
                    await ClockCycles(dut.clk, 20)
                    await pop_rx(rcv["lane"])
                else:
                    raise AssertionError("timed out waiting for the reply before queuing another word")
    if dev and callable(getattr(device, "start", None)):
        device.start()

    if master:
        await Timer(params["phase_ps"], unit="ps")
        miso = sigs[master.miso]
        oe = miso["index"] - 6
        bits = []
        for drives, clocks, capture in master.steps():
            for name, level in drives.items():
                drive_sig(pins, sigs[name], level)
            await Timer(clocks * core_ps, unit="ps")
            if capture == "released":
                assert not int(dut.uio_oe.value[oe]), "SPI target drove MISO while deselected"
            elif capture is not None:
                assert int(dut.uio_oe.value[oe]), "SPI target disabled MISO at a sample edge"
                bits.append(pin_value(dut, miso) << capture)
        replies = [sum(bits[i:i + master.bits]) for i in range(0, len(bits), master.bits)]
        assert replies == master.expected, f"SPI target sent {replies}, expected {master.expected}"
        dut._log.info(f"SPI target sent {len(replies)} words, all match")
    if rcv:                                           # wait for every expected RX word
        n_exp = len(rx_expect())
        left = weavec.evaluate(t.get("timeout_cycles", 2_000_000), params, "test.timeout_cycles")
        while len(got_rx) < n_exp and left > 0:
            await ClockCycles(dut.clk, 500)
            left -= 500
            await pop_rx(rcv["lane"])
    await ClockCycles(dut.clk, weavec.evaluate(t.get("drain_cycles", 2000), params, "test.drain_cycles"))
    if rcv:
        await pop_rx(rcv["lane"])
    if t.get("fi_done"):
        code = await rd1(pins, SEQ_IRQC)
        assert code == weavec.FAULT_DONE_CODE, f"fi_done was not reported (sequencer IRQ code {code:#x})"

    if redraws:
        dut._log.info(f"loopback: delay redrawn {dict(redraws)} times (jitter {jit}, idle {idle})")
    samples.update(input_samples)
    dec = t.get("decode")
    if dec and fault is not None:
        errors = bench.fault_decode_errors(dec, samples, params, vec, dut._log.info)
        assert not errors, "; ".join(errors)
    elif dec:
        got, exp = bench.run_oracle(dec, samples, params, vec)
        exp = data if exp is None else exp
        assert got == exp, f"{dec['oracle']} oracle: {got}, expected {exp}"
        dut._log.info(f"decode ({dec['oracle']} oracle): {len(got)} values match")
    sig_errs = bench.run_sigrok(t.get("sigrok"), samples, params, dut._log.info, vec)
    assert not sig_errs, "; ".join(sig_errs)
    if dev:
        dev_got = device.got
        exp = t.get("device_expect", vec.device if vec.device is not None else data)
        assert dev_got == exp, f"{dev['model']} received {dev_got}, expected {exp}"
        dut._log.info(f"device {dev['model']}: received {len(dev_got)} values, all match")
    if rcv and fault is not None:
        errors = bench.fault_rx_errors(rcv, got_rx, n_invalid, rx_expect())
        assert not errors, "; ".join(errors)
        dut._log.info(f"receive {rcv['lane']}: {len(got_rx)} values match, {n_invalid} invalid")
    elif rcv:
        exp = rx_expect()
        assert got_rx == exp, f"RX lane {rcv['lane']}: {[hex(x) for x in got_rx]}, expected {[hex(x) for x in exp]}"
        max_inv = int(rcv.get("max_invalid", 0))
        assert n_invalid <= max_inv, f"RX lane {rcv['lane']}: {n_invalid} invalid words (max {max_inv})"
        dut._log.info(f"receive {rcv['lane']}: {len(got_rx)} values match, {n_invalid} invalid")
    spec_errs = bench.run_spec_oracle(t, samples, params, vec, dut._log.info)
    assert not spec_errs, "; ".join(spec_errs)
    if control:
        errors = bench.fault_control_errors(comp, samples, vec, got_rx, n_invalid,
                                           device if dev else None, weavec.evaluate, dut._log.info)
        assert not errors, "; ".join(errors)
