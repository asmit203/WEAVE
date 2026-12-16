# SPDX-License-Identifier: Apache-2.0
# Generic protocol test: compiles protocols/$PROTO.yaml with weavec, loads the
# image through the host SPI port (pins only, so it also runs at gate level),
# then runs the protocol's `test:` section:
#   loopback: {OUT_SIG: IN_SIG}     bench wires an output pin to an input pin
#   loopback_jitter: 8              random per-frame loopback delay 0..7 cycles (default 8)
#   data: [...]                     values d to send
#   send:    {lane, word: expr(d)}  host pushes each 32-bit word into the lane's TX FIFO
#   decode:  {pin: SIG, oracle, ...} captured pin decoded by an oracle must equal data
#   receive: {lane, word: expr(w)}  host pops RX words; expr(w) must equal data
# Run: make proto P=uart [D="period=48"]  (PROTO / PROTO_D env for cocotb)

import collections
import os
import pathlib
import random
import sys

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from test import C, Pins, rd, rd1, start, uart_decode, wr  # noqa: E402,F401

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sw" / "weavec"))
import weavec  # noqa: E402

KIT_STATUS = C.REGS["kit"][("status", "r")][0]
KIT_TXSTAGE = C.REGS["kit"][("tx_stage", "w")][0]
KIT_RXWORD = C.REGS["kit"][("rx_word", "r")][0]
KIT_RXPOP = C.REGS["kit"][("rx_pop", "w")][0]
SB = C.REG_BITS["kit_status"]
TXF_FULL, RXF_EMPTY = 1 << SB["txf_full"], 1 << SB["rxf_empty"]


def uart_oracle(samples, params, bits=8, period=None):
    return uart_decode(samples, params["period"] if period is None else period, bits)


ORACLES = {"uart": uart_oracle}


def pin_value(dut, p):
    """Current level of a compiled output pin (uo0-5 / uio0-7)."""
    i = p["index"]
    if i < 6:
        return int(dut.uo_out.value[i])
    return int(dut.uio_out.value[i - 6])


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

    # Loopback with a random delay of 0..jitter-1 cycles, redrawn while the line is
    # idle (last 32 samples equal): frames start at random phases to the sequencer
    # slots, as they would from an asynchronous device.
    jit = int(t.get("loopback_jitter", 8))
    rng = random.Random(int(os.environ.get("SEED", "1")))
    for o, i in (t.get("loopback") or {}).items():
        po, pi = sigs[o], sigs[i]

        async def wire(po=po, pi=pi):
            hist = collections.deque([1] * 64, maxlen=64)
            d = 0
            while True:
                await RisingEdge(dut.clk)
                hist.append(pin_value(dut, po))
                if len(set(list(hist)[-32:])) == 1:
                    d = rng.randrange(max(jit, 1))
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

    await load_image(pins, comp.image)
    cocotb.start_soon(cap())
    await ClockCycles(dut.clk, 100)

    data = t.get("data") or []
    snd, rcv = t.get("send"), t.get("receive")
    got_rx = []

    async def pop_rx(lane):
        page = C.KIT_PAGES[lanes[lane]["kit"]]
        while not (await rd1(pins, page + KIT_STATUS)) & RXF_EMPTY:
            b = await rd(pins, page + KIT_RXWORD, 4)
            w = b[0] | b[1] << 8 | b[2] << 16 | b[3] << 24
            await wr(pins, page + KIT_RXPOP, 0)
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
    await ClockCycles(dut.clk, int(t.get("drain_cycles", 2000)))
    if rcv:
        await pop_rx(rcv["lane"])

    dec = t.get("decode")
    if dec:
        kw = {k: v for k, v in dec.items() if k not in ("pin", "oracle")}
        got = ORACLES[dec["oracle"]](samples[dec["pin"]], params, **kw)
        assert got == data, f"{dec['oracle']} oracle on {dec['pin']}: {[hex(x) for x in got]}"
        dut._log.info(f"decode {dec['pin']}: {len(got)} values match")
    if rcv:
        assert got_rx == data, f"RX lane {rcv['lane']}: {[hex(x) for x in got_rx]}"
        dut._log.info(f"receive {rcv['lane']}: {len(got_rx)} values match")
