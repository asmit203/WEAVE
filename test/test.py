# SPDX-License-Identifier: Apache-2.0
# WEAVE M1 tests: host SPI bridge, SRAM through the bridge, UART TX/RX built
# from blocks. Pins only (no internal signals), so the same tests run on the
# RTL and on the gate-level netlist.

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

LANE0 = 0x0100
R_DIV, R_FRAME, R_TXPIN, R_RXPIN, R_CTRL, R_STATUS, R_TXLVL, R_RXLVL = 0, 3, 4, 5, 6, 7, 8, 9
R_TXDATA, R_RXDATA = 0x10, 0x14
SRAM = 0x1000

SCK_HALF = 4  # clk cycles per SCK half period -> SCK = clk / 8


class Pins:
    """Shared ui_in / uio_in drive state, so SPI and UART drivers can run together."""

    def __init__(self, dut):
        self.dut = dut
        self.ui = 0x80  # CS_N high
        self.uio = 0xFF
        self.apply()

    def set_ui(self, bit, val):
        self.ui = (self.ui & ~(1 << bit)) | (int(val) << bit)
        self.apply()

    def apply(self):
        self.dut.ui_in.value = self.ui
        self.dut.uio_in.value = self.uio


def uo_bit(dut, bit):
    return (dut.uo_out.value.to_unsigned() >> bit) & 1


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())
    dut.ena.value = 1
    pins = Pins(dut)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return pins


async def spi_xfer(pins, out_bytes):
    dut = pins.dut
    got = []
    pins.set_ui(7, 0)  # CS_N low
    await ClockCycles(dut.clk, SCK_HALF)
    for b in out_bytes:
        v = 0
        for i in range(7, -1, -1):
            pins.set_ui(5, (b >> i) & 1)  # MOSI
            await ClockCycles(dut.clk, SCK_HALF)
            v = (v << 1) | uo_bit(dut, 7)  # sample MISO at the rising edge
            pins.set_ui(6, 1)
            await ClockCycles(dut.clk, SCK_HALF)
            pins.set_ui(6, 0)
        got.append(v)
    await ClockCycles(dut.clk, SCK_HALF)
    pins.set_ui(7, 1)
    await ClockCycles(dut.clk, 2 * SCK_HALF)
    return got


async def wr(pins, addr, data, fixed=False):
    if isinstance(data, int):
        data = [data]
    await spi_xfer(pins, [0x0A if fixed else 0x02, addr >> 8, addr & 0xFF] + list(data))


async def rd(pins, addr, n=1, fixed=False):
    got = await spi_xfer(pins, [0x0B if fixed else 0x03, addr >> 8, addr & 0xFF, 0] + [0] * n)
    return got[4:]


async def rd1(pins, addr):
    return (await rd(pins, addr))[0]


def div_bytes(div):
    v = int(round(div * 256))
    return [v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF]


def frame_byte(nbits=8, stop2=False, parity=None, maj=True):
    v = nbits
    if stop2:
        v |= 0x10
    if parity is not None:
        v |= 0x20 | (0x40 if parity == "odd" else 0)
    if maj:
        v |= 0x80
    return v


def uart_bits(data, nbits=8, stop2=False, parity=None):
    bits = [0] + [(data >> i) & 1 for i in range(nbits)]
    if parity is not None:
        p = bin(data & ((1 << nbits) - 1)).count("1") & 1
        bits.append(p ^ (1 if parity == "odd" else 0))
    bits += [1, 1] if stop2 else [1]
    return bits


def uart_decode(samples, period, nbits=8, stop2=False, parity=None):
    """Reference UART decoder (oracle) over a per-clock sample list."""
    out = []
    i = 1
    n = len(samples)
    while i < n:
        if samples[i - 1] == 1 and samples[i] == 0:
            vals = []
            nb = 1 + nbits + (parity is not None) + (2 if stop2 else 1)
            for k in range(nb):
                t = int(i + (k + 0.5) * period)
                if t >= n:
                    return out
                vals.append(samples[t])
            assert vals[0] == 0, "start bit"
            d = sum(vals[1 + k] << k for k in range(nbits))
            if parity is not None:
                p = bin(d).count("1") & 1
                exp = p ^ (1 if parity == "odd" else 0)
                assert vals[1 + nbits] == exp, f"parity of {d:#x}"
            for s in vals[nb - (2 if stop2 else 1):]:
                assert s == 1, "stop bit"
            out.append(d)
            i = int(i + (nb - 0.5) * period)
        i += 1
    return out


async def capture(dut, fn, cycles):
    s = []
    for _ in range(cycles):
        await RisingEdge(dut.clk)
        s.append(fn())
    return s


async def drive_uart(dut, pins, bit, frames, period, nbits=8, stop2=False, parity=None,
                     bad_stop=False, flip_parity=False, gap=3):
    for d in frames:
        bits = uart_bits(d, nbits, stop2, parity)
        if flip_parity and parity is not None:
            bits[1 + nbits] ^= 1
        if bad_stop:
            bits[-1] = 0
        t = 0.0
        for b in bits:
            pins.set_ui(bit, b)
            t += period
            await ClockCycles(dut.clk, int(round(t)) - int(round(t - period)))
        pins.set_ui(bit, 1)
        await ClockCycles(dut.clk, gap)


async def rx_pop_words(pins, n):
    """Pop n RX words; returns (data, frame_err, parity_err) tuples."""
    out = []
    for _ in range(n):
        b = await rd(pins, LANE0 + R_RXDATA, 4)  # pop + the popped word's bytes 1..3
        w = b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24)
        out.append((w & 0x1FF, (w >> 16) & 1, (w >> 17) & 1))
    return out


# ---------------------------------------------------------------------------


@cocotb.test()
async def test_regs(dut):
    pins = await start(dut)
    assert await rd(pins, 0x0000, 4) == [0x57, 0x01, 0x00, 0x01]
    await wr(pins, 0x0002, 0xA5)
    assert await rd1(pins, 0x0002) == 0xA5
    # lane defaults: 115200 Bd @ 60 MHz, 8N1 + majority, TX/RX off, FIFOs empty
    assert await rd(pins, LANE0, 10) == [0xD5, 0x08, 0x02, 0x88, 0x1F, 0x1F, 0x00, 0x05, 0x00, 0x00]
    await wr(pins, LANE0, [0x34, 0x12, 0x00, 0x27, 0x09, 0x48, 0x02])
    assert await rd(pins, LANE0, 7) == [0x34, 0x12, 0x00, 0x27, 0x09, 0x48, 0x02]
    # unused outputs stay low with TX disabled
    assert dut.uo_out.value.to_unsigned() & 0x3F == 0
    assert dut.uio_oe.value.to_unsigned() == 0


@cocotb.test()
async def test_sram_burst(dut):
    pins = await start(dut)
    random.seed(7)
    data = [random.randrange(256) for _ in range(64)]
    await wr(pins, SRAM + 0x20, data)
    assert await rd(pins, SRAM + 0x20, 64) == data
    # last bytes of the window and byte lanes of one word
    await wr(pins, SRAM + 0x1FE, [0x11, 0x22])
    await wr(pins, SRAM + 0x1FF, 0x33)
    assert await rd(pins, SRAM + 0x1FE, 2) == [0x11, 0x33]
    assert await rd(pins, SRAM + 0x20, 2) == data[:2]
    # fixed-address burst re-reads one byte
    assert await rd(pins, SRAM + 0x21, 3, fixed=True) == [data[1]] * 3


async def setup_tx(pins, div, frame, txpin, ctrl=0x01):
    await wr(pins, LANE0, div_bytes(div) + [frame, txpin])
    await wr(pins, LANE0 + R_CTRL, ctrl)


@cocotb.test()
async def test_uart_tx_8n1(dut):
    pins = await start(dut)
    period = 16.0
    await setup_tx(pins, period, frame_byte(), 0x00)  # TX on uo_out[0]
    msg = list(b"Hi!\x00\xff")
    cap = cocotb.start_soon(capture(dut, lambda: uo_bit(dut, 0), 2600))
    await wr(pins, LANE0 + R_TXDATA, msg, fixed=True)
    samples = await cap
    assert uart_decode(samples, period) == msg
    st = await rd1(pins, LANE0 + R_STATUS)
    assert st & 0x81 == 0x01, f"status {st:#x}: TX FIFO empty, not busy"


@cocotb.test()
async def test_uart_tx_formats(dut):
    pins = await start(dut)
    random.seed(11)
    cases = [
        (13.5, dict(nbits=7, parity="even")),
        (10.25, dict(nbits=8, parity="odd", stop2=True)),
        (12.0, dict(nbits=9)),
        (20.0, dict(nbits=5, stop2=True)),
    ]
    for period, fmt in cases:
        frame = frame_byte(fmt.get("nbits", 8), fmt.get("stop2", False), fmt.get("parity"))
        await setup_tx(pins, period, frame, 0x09)  # TX on uio[1], output enabled
        assert dut.uio_oe.value.to_unsigned() == 0x02
        n = fmt.get("nbits", 8)
        msg = [random.randrange(1 << n) for _ in range(4)]
        cap = cocotb.start_soon(capture(dut, lambda: (dut.uio_out.value.to_unsigned() >> 1) & 1,
                                        int(period * 13 * 4 + 4 * 1100 + 500)))
        for d in msg:  # 9-bit data: bit 8 goes through TXSTAGE byte 1
            await wr(pins, LANE0 + 0x11, d >> 8)
            await wr(pins, LANE0 + R_TXDATA, d & 0xFF)
        samples = await cap
        assert uart_decode(samples, period, **fmt) == msg, f"{period} {fmt}"
        await wr(pins, LANE0 + 0x11, 0)


async def setup_rx(pins, div, frame, rxpin=0x00, ctrl=0x02):
    await wr(pins, LANE0, div_bytes(div) + [frame, 0x1F, rxpin])
    await wr(pins, LANE0 + R_CTRL, ctrl)


@cocotb.test()
async def test_uart_rx(dut):
    pins = await start(dut)
    pins.set_ui(0, 1)
    await setup_rx(pins, 16.0, frame_byte(), 0x00, ctrl=0x06)  # RX from ui_in[0], IRQ on
    assert uo_bit(dut, 6) == 0
    # host clock 3% fast and 3% slow
    for period in (15.52, 16.48):
        msg = [0x55, 0x00, 0xFF, 0xA3]
        await drive_uart(dut, pins, 0, msg, period)
        await ClockCycles(dut.clk, 20)
        assert uo_bit(dut, 6) == 1, "IRQ: RX FIFO not empty"
        assert await rd1(pins, LANE0 + R_RXLVL) == 4
        assert await rx_pop_words(pins, 4) == [(d, 0, 0) for d in msg]
        assert uo_bit(dut, 6) == 0
    # frame error (stop bit low)
    await drive_uart(dut, pins, 0, [0x3C], 16.0, bad_stop=True, gap=40)
    assert await rx_pop_words(pins, 1) == [(0x3C, 1, 0)]
    assert (await rd1(pins, LANE0 + R_STATUS)) & 0x10
    await wr(pins, LANE0 + R_STATUS, 0x10)
    assert not (await rd1(pins, LANE0 + R_STATUS)) & 0x10
    # parity error (8E1)
    await setup_rx(pins, 16.0, frame_byte(parity="even"), 0x00)
    await drive_uart(dut, pins, 0, [0x81, 0x7E], 16.0, parity="even", flip_parity=False)
    await drive_uart(dut, pins, 0, [0x42], 16.0, parity="even", flip_parity=True)
    await ClockCycles(dut.clk, 20)
    assert await rx_pop_words(pins, 3) == [(0x81, 0, 0), (0x7E, 0, 0), (0x42, 0, 1)]
    assert (await rd1(pins, LANE0 + R_STATUS)) & 0x20


@cocotb.test()
async def test_uart_rx_glitch_and_uio(dut):
    pins = await start(dut)
    # RX on uio[2] (input: OE stays 0), inverted line (idle low)
    pins.uio = 0x00
    pins.apply()
    await setup_rx(pins, 16.0, frame_byte(), 0x0A | 0x20)
    assert dut.uio_oe.value.to_unsigned() == 0
    # a 1-cycle glitch on the idle line must not start a frame (majority filter)
    pins.uio = 0x04
    pins.apply()
    await ClockCycles(dut.clk, 1)
    pins.uio = 0x00
    pins.apply()
    await ClockCycles(dut.clk, 200)
    assert await rd1(pins, LANE0 + R_RXLVL) == 0

    async def drive_inverted(frames):
        for d in frames:
            for b in uart_bits(d):
                pins.uio = 0x04 if b == 0 else 0x00
                pins.apply()
                await ClockCycles(dut.clk, 16)
            pins.uio = 0x00
            pins.apply()
            await ClockCycles(dut.clk, 3)

    await drive_inverted([0x5A, 0xC3])
    await ClockCycles(dut.clk, 20)
    assert await rx_pop_words(pins, 2) == [(0x5A, 0, 0), (0xC3, 0, 0)]


@cocotb.test()
async def test_loopback_and_overrun(dut):
    pins = await start(dut)
    random.seed(3)
    fmt = frame_byte(parity="even")
    await wr(pins, LANE0, div_bytes(10.0) + [fmt, 0x1F, 0x40])  # internal loopback
    await wr(pins, LANE0 + R_CTRL, 0x03)
    for _ in range(3):
        msg = [random.randrange(256) for _ in range(8)]
        await wr(pins, LANE0 + R_TXDATA, msg, fixed=True)
        await ClockCycles(dut.clk, 8 * 12 * 10 + 200)
        assert await rx_pop_words(pins, 8) == [(d, 0, 0) for d in msg]
    # overrun: 10 frames into an 8-deep RX FIFO
    await wr(pins, LANE0 + R_TXDATA, list(range(8)), fixed=True)
    await ClockCycles(dut.clk, 8 * 12 * 10 + 200)
    await wr(pins, LANE0 + R_TXDATA, [8, 9], fixed=True)
    await ClockCycles(dut.clk, 2 * 12 * 10 + 200)
    st = await rd1(pins, LANE0 + R_STATUS)
    assert st & 0x48 == 0x48, f"status {st:#x}: RX full + overrun"
    assert await rx_pop_words(pins, 8) == [(d, 0, 0) for d in range(8)]
    # flush
    await wr(pins, LANE0 + R_CTRL, 0x83)
    assert (await rd1(pins, LANE0 + R_STATUS)) & 0x05 == 0x05
