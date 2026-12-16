# SPDX-License-Identifier: Apache-2.0
# Generic protocol test: compiles protocols/$PROTO.yaml with weavec, loads the
# image through the host SPI port (pins only, so it also runs at gate level),
# then runs the protocol's `test:` section:
#   loopback: {OUT_SIG: IN_SIG}     bench wires an output pin to an input pin
#   loopback_jitter: 8              random per-frame loopback delay 0..7 cycles (default 8)
#   timeout_cycles / drain_cycles   wait for all RX words (default 2M) / then idle (2000)
#   data: [...]                     values d to send
#   send:    {lane, word: expr(d)}  host pushes each 32-bit word into the lane's TX FIFO
#   device:  {model: spi_target, cs, sck, mosi, miso, reply: expr(d)}  bench device, or
#            {model: i2c_target, scl, sda, addr, reply: [...]} (also resolves the OD bus)
#   device_expect: [...]            what the device must have received (default: data)
#   decode:  {oracle, <pins>, ..., expect_list}  oracle on captured pins == expect_list / data
#   receive: {lane, word: expr(w), expect: expr(d) | expect_list: [...]}  host pops RX words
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


# Oracles decode captured output pins (dict signal -> per-clock samples).
def uart_oracle(cap, params, pin, bits=8, period=None):
    return uart_decode(cap[pin], params["period"] if period is None else period, bits)


def spi_oracle(cap, params, cs, sck, mosi, bits=8, cpol=0, cpha=0, msb=1):
    """Bytes on MOSI per CS-low window, sampled on the leading (cpha 0) or trailing SCK edge."""
    out, cur, n = [], [], len(cap[cs])
    for i in range(1, n):
        if cap[cs][i] == 1 and cap[cs][i - 1] == 0 and cur:
            raise AssertionError(f"SPI: CS rose after {len(cur)} bits")
        if cap[cs][i]:
            continue
        a, b = cap[sck][i - 1] ^ cpol, cap[sck][i] ^ cpol          # 0 -> 1: leading edge
        if (cpha == 0 and a == 0 and b == 1) or (cpha == 1 and a == 1 and b == 0):
            cur.append(cap[mosi][i])
            if len(cur) == bits:
                v = sum(x << (bits - 1 - k if msb else k) for k, x in enumerate(cur))
                out.append(v)
                cur = []
    return out


def i2c_oracle(cap, params, scl, sda):
    """Transactions [addr, rw, [bytes]] from bus samples: START / repeated START,
    9-bit frames (8 data + ACK), STOP. Data bytes of a transaction follow the address."""
    out, cur, bits = [], None, []
    c, d = cap[scl], cap[sda]
    for i in range(1, len(c)):
        if c[i] and c[i - 1] and d[i - 1] != d[i]:
            if d[i] == 0:                                        # START / repeated START
                if cur:
                    out.append(cur)
                cur, bits = [None, None, []], []
            else:                                                # STOP
                if cur:
                    out.append(cur)
                cur, bits = None, []
        elif c[i] and not c[i - 1] and cur is not None:          # SCL rises: sample
            bits.append(d[i])
            if len(bits) == 9:
                v = sum(b << (7 - k) for k, b in enumerate(bits[:8]))
                if cur[0] is None:
                    cur[0], cur[1] = v >> 1, v & 1
                else:
                    cur[2].append(v)
                bits = []
    return out


ORACLES = {"uart": uart_oracle, "spi": spi_oracle, "i2c": i2c_oracle}


def _uio_bit(dut, sig, name):
    v = getattr(dut, name).value[sig["index"] - 6]
    try:
        return int(v)
    except ValueError:
        return None


async def i2c_target(dut, pins, sigs, dev, got):
    """Wired-AND I2C bus with pull-ups (resolves the chip's open-drain SCL / SDA
    and drives the result into uio_in) plus a target at dev['addr'] (optionally
    stretching SCL for dev['stretch'] cycles before each ACK slot): ACKs its
    address and written bytes, answers reads from dev['reply'], stops sending on
    the controller's NACK. Records [addr, rw, [bytes]] per addressed transaction."""
    scl, sda = sigs[dev["scl"]], sigs[dev["sda"]]
    addr, replies = dev["addr"], list(dev.get("reply", []))
    stretch = int(dev.get("stretch", 0))     # hold SCL low this long after each byte's 8th bit
    t_sda, t_scl_until, cyc = 1, 0, 0
    p_scl = p_sda = 1
    mode, idx, byte, mack, cur, rw, matched = None, 0, 0, 1, None, 0, False

    def bit_to_uio(sig, v):
        b = sig["index"] - 6
        pins.uio = (pins.uio & ~(1 << b)) | (int(v) << b)
        pins.apply()
    while True:
        await RisingEdge(dut.clk)
        oe_c, oe_d = _uio_bit(dut, scl, "uio_oe"), _uio_bit(dut, sda, "uio_oe")
        cyc += 1
        b_scl = (0 if oe_c else 1) & (1 if cyc >= t_scl_until else 0)
        b_sda = (0 if oe_d else 1) & t_sda
        bit_to_uio(scl, b_scl)
        bit_to_uio(sda, b_sda)
        if b_scl and p_scl and p_sda != b_sda:
            if b_sda == 0:                          # START / repeated START
                if cur and matched:
                    got.append(cur)
                mode, idx, byte, cur, matched, t_sda = "addr", 0, 0, None, False, 1
            else:                                   # STOP
                if cur and matched:
                    got.append(cur)
                mode, cur, matched, t_sda = None, None, False, 1
        elif mode and b_scl and not p_scl:          # SCL rises
            idx += 1
            if idx <= 8 and mode in ("addr", "write"):
                byte = (byte << 1) | b_sda
            elif idx == 9 and mode == "read":
                mack = b_sda
        elif mode and not b_scl and p_scl:          # SCL falls
            if idx == 8:
                if stretch and (mode != "addr" or (byte >> 1) == addr):
                    t_scl_until = cyc + stretch     # clock stretching before the ACK slot
                if mode == "addr":
                    matched, rw = (byte >> 1) == addr, byte & 1
                    t_sda = 0 if matched else 1     # ACK our address
                    if matched:
                        cur = [addr, rw, []]
                elif mode == "write":
                    t_sda = 0
                    cur[2].append(byte)
                else:
                    t_sda = 1                       # controller ACKs
            elif idx == 9:
                idx, byte, t_sda = 0, 0, 1
                if mode == "addr":
                    mode = ("read" if rw else "write") if matched else "ignore"
                    if mode == "read":
                        cur[2].append(replies.pop(0) if replies else 0xFF)
                        t_sda = (cur[2][-1] >> 7) & 1
                elif mode == "read":
                    if mack == 0:
                        cur[2].append(replies.pop(0) if replies else 0xFF)
                        t_sda = (cur[2][-1] >> 7) & 1
                    else:
                        mode = "ignore"
            elif mode == "read" and 0 < idx < 8:
                t_sda = (cur[2][-1] >> (7 - idx)) & 1
        p_scl, p_sda = b_scl, b_sda


async def spi_target(dut, pins, sigs, dev, replies, got):
    """Mode-0 SPI target: MISO = reply MSB first, next bit after each SCK falling
    edge; MOSI sampled on SCK rising edges; a byte per CS-low window."""
    cs, sck, mosi, miso = (sigs[dev[k]] for k in ("cs", "sck", "mosi", "miso"))
    n, prev_cs, prev_sck, rx, nb, tx, active = 0, 1, 0, 0, 0, 0, False
    drive_in(pins, miso, 1)
    while True:
        await RisingEdge(dut.clk)
        c, k = pin_value(dut, cs), pin_value(dut, sck)
        if c:
            active = True                                   # CS low before config is not a transfer
        if prev_cs and not c and active:                    # CS falls: first bit out
            tx = replies[n] if n < len(replies) else 0xFF
            rx, nb = 0, 0
            drive_in(pins, miso, (tx >> 7) & 1)
        elif not c and prev_sck and not k:
            tx = (tx << 1) & 0xFF                           # SCK falls: next bit
            drive_in(pins, miso, (tx >> 7) & 1)
        if not c and not prev_sck and k:                    # SCK rises: sample MOSI
            rx, nb = (rx << 1) | pin_value(dut, mosi), nb + 1
        if not prev_cs and c and nb:                        # CS rises after a transfer
            got.append(rx if nb == 8 else (rx, nb))
            n += 1
            nb = 0
            drive_in(pins, miso, 1)
        prev_cs, prev_sck = c, k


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

    data = t.get("data") or []
    dev, dev_got = t.get("device"), []
    if dev and dev["model"] == "spi_target":
        replies = [weavec.evaluate(dev.get("reply", "0xFF"), {**params, "d": d}, "test.device.reply")
                   for d in data]
        cocotb.start_soon(spi_target(dut, pins, sigs, dev, replies, dev_got))
    elif dev and dev["model"] == "i2c_target":
        cocotb.start_soon(i2c_target(dut, pins, sigs, dev, dev_got))
    elif dev:
        raise AssertionError(f"unknown device model {dev['model']}")

    await load_image(pins, comp.image)
    cocotb.start_soon(cap())
    await ClockCycles(dut.clk, 100)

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

    dec = t.get("decode")
    if dec:
        kw = {k: v for k, v in dec.items() if k not in ("oracle", "expect_list")}
        got = ORACLES[dec["oracle"]](samples, params, **kw)
        exp = dec.get("expect_list", data)
        assert got == exp, f"{dec['oracle']} oracle: {got}, expected {exp}"
        dut._log.info(f"decode ({dec['oracle']} oracle): {len(got)} values match")
    if dev:
        exp = t.get("device_expect", data)
        assert dev_got == exp, f"{dev['model']} received {dev_got}, expected {exp}"
        dut._log.info(f"device {dev['model']}: received {len(dev_got)} values, all match")
    if rcv:
        exp = rcv.get("expect_list") or \
            [weavec.evaluate(rcv.get("expect", "d"), {**params, "d": d}, "test.receive.expect") for d in data]
        assert got_rx == exp, f"RX lane {rcv['lane']}: {[hex(x) for x in got_rx]}, expected {[hex(x) for x in exp]}"
        dut._log.info(f"receive {rcv['lane']}: {len(got_rx)} values match")
