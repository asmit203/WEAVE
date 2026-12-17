# SPDX-License-Identifier: Apache-2.0
"""Pin-only checks of 15 MHz SPI, shared kit/slot usage and FIFO backpressure."""

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge

from test import C, SEQ_HALT, rd, rd1, start, wr
from test_proto import (KIT_RXPOP, KIT_RXWORD, KIT_STATUS, KIT_TXSTAGE, ROOT,
                        RXF_EMPTY, bench, drive_in, load_image, pin_value, run_device, weavec)


def read_spec(name):
    return weavec.yaml.safe_load((ROOT / "protocols" / f"{name}.yaml").read_text(encoding="utf-8"))


def image_with_spi_paused(spec, **params):
    comp = weavec.compile_protocol(spec, params)
    halt = next(item for item in comp.image if item.get("addr") == SEQ_HALT)
    halt_mask = halt["data"][0]
    halt["data"][0] |= 1 << comp.lanes["data"]["thread"]
    return comp, halt_mask


async def capture(dut, sigs, samples):
    while True:
        await RisingEdge(dut.clk)
        for name, values in samples.items():
            values.append(pin_value(dut, sigs[name]))


async def put(pins, page, word):
    await wr(pins, page + KIT_TXSTAGE, [*word.to_bytes(4, "little")[1:], word & 0xFF])


async def read_rx(pins, page, mask=0xFFFFFFFF):
    result = []
    while not (await rd1(pins, page + KIT_STATUS)) & RXF_EMPTY:
        result.append(int.from_bytes(await rd(pins, page + KIT_RXWORD, 4), "little") & mask)
        await wr(pins, page + KIT_RXPOP, 0)
    return result


def page(comp, name):
    return C.KIT_PAGES[comp.lanes[name]["kit"]]


def spi_decode(samples, mode, bits, msb=1, **kwargs):
    return bench.spi_oracle(samples, {}, "CS", "SCK", "MOSI", mode=mode, bits=bits, msb=msb,
                            half_period=2, cs_setup=1, cs_hold=1, check_mosi_setup=True, **kwargs)


@cocotb.test()
@cocotb.parametrize(mode=range(4), companion=("uart", "i2c"))
async def test_spi_concurrent(dut, mode, companion):
    spec = read_spec("spi")
    other = read_spec(companion)
    if companion == "uart":
        # Long enough to observe other slots firing during both SPI words.
        other["params"]["period"] = 80
    # Evaluate the companion's config with its own parameters. In particular,
    # SPI and I2C each have an independent parameter named half.
    for lane in other["lanes"].values():
        lane["config"] = {k: weavec.evaluate(v, other["params"], f"{companion}.{k}")
                          for k, v in lane["config"].items()}
    spec["lanes"]["data"]["thread"] = 3
    if companion == "uart":
        other["lanes"]["tx"]["thread"] = 5
        activity_pin, other_tx = "TXD", "tx"
    else:
        other["lanes"]["ctl"]["thread"] = 5
        for pin in other["lanes"]["ctl"]["pins"].values():
            pin["pin"] = {"uio2": "uio4", "uio3": "uio5"}[pin["pin"]]
        activity_pin, other_tx = "SCL", "ctl"
    spec["lanes"].update(other["lanes"])
    spec["slots"] = [6, 5, 0, 2, 7, 1, 3, 4] if mode & 1 else [5, 7, 3, 6, 4, 2, 0, 1]

    msb = int(companion == "uart")
    comp, halt_mask = image_with_spi_paused(spec, half=2, mode=mode, bits=32, msb=msb)
    pins = await start(dut, period_ps=16_666)
    sigs = comp.pins
    sends = [0x55A300FF, 0x0F80013C]
    replies = [0xA5916C37, 0x08AAE610]
    spi = bench.SpiTarget("CS", "SCK", "MOSI", "MISO", replies, reply_delay=mode, mode=mode, bits=32, msb=msb)
    cocotb.start_soon(run_device(dut, pins, sigs, spi))
    if companion == "uart":
        drive_in(pins, sigs["RXD"], 1)
    else:
        i2c = bench.make_device(other["test"]["device"], other["params"], [], weavec.evaluate)
        cocotb.start_soon(run_device(dut, pins, sigs, i2c))

    await load_image(pins, comp.image)
    await ClockCycles(dut.clk, 100)
    if companion == "uart":
        # Connect the loopback once the transmitter's idle level is configured.
        async def uart_wire():
            while True:
                await RisingEdge(dut.clk)
                drive_in(pins, sigs["RXD"], pin_value(dut, sigs["TXD"]))
        cocotb.start_soon(uart_wire())
    samples = {s: [] for s, p in sigs.items() if p["dir"] == "out"}
    cocotb.start_soon(capture(dut, sigs, samples))
    for sent in sends:
        await put(pins, page(comp, "data"), sent)
    other_page = page(comp, other_tx)
    await put(pins, other_page, (0xFFFFFE00 | (0x55 << 1)) if companion == "uart" else 0x1A0)
    for _ in range(100):
        if 0 in samples[activity_pin]:
            break
        await ClockCycles(dut.clk, 10)
    assert 0 in samples[activity_pin], f"{companion} never started"
    await wr(pins, SEQ_HALT, halt_mask)
    if companion == "i2c":
        await put(pins, other_page, 0x255)   # write 0x55 and STOP
    await ClockCycles(dut.clk, 8000 if companion == "i2c" else 1200)

    assert spi_decode(samples, mode, 32, msb, frame_words=2) == sends
    assert spi.got == sends
    assert await read_rx(pins, page(comp, "capture")) == replies
    assert await read_rx(pins, page(comp, "data")) == []
    levels = samples[activity_pin]
    assert any(not samples["CS"][i] and levels[i] != levels[i - 1] for i in range(1, len(levels))), \
        f"{companion} had no {activity_pin} edge during SPI CS"
    if companion == "uart":
        assert bench.uart_decode(samples["TXD"], 80) == [0x55]
        assert await read_rx(pins, page(comp, "rx"), 0x1FF) == [0x155]
    else:
        assert bench.i2c_oracle(samples, {}, "SCL", "SDA") == [[0x50, 0, [0x55]]]
        assert i2c.got == [[0x50, 0, [0x55]]]
        assert await read_rx(pins, other_page, 0x1FF) == [0x140, 0x0AA]


@cocotb.test()
async def test_spi_rx_backpressure(dut):
    mode = 1
    comp, halt_mask = image_with_spi_paused(read_spec("spi"), mode=mode)
    pins = await start(dut, period_ps=16_666)
    sends, replies = [0x55, 0xA3, 0x29], [0xA6, 0x68, 0xE1]
    spi = bench.SpiTarget("CS", "SCK", "MOSI", "MISO", replies, mode=mode)
    cocotb.start_soon(run_device(dut, pins, comp.pins, spi))
    await load_image(pins, comp.image)
    samples = {s: [] for s, p in comp.pins.items() if p["dir"] == "out"}
    cocotb.start_soon(capture(dut, comp.pins, samples))
    tx, rx = page(comp, "data"), page(comp, "capture")
    for sent in sends[:2]:
        await put(pins, tx, sent << 24)
    await wr(pins, SEQ_HALT, halt_mask)
    await ClockCycles(dut.clk, 160)
    assert spi_decode(samples, mode, 8, frame_words=2) == sends[:2]
    assert (await rd1(pins, rx + KIT_STATUS)) & (1 << C.REG_BITS["kit_status"]["rxf_full"])
    await put(pins, tx, sends[2] << 24)
    await ClockCycles(dut.clk, 160)
    assert spi.got == sends[:2]
    assert all(samples["CS"][-160:]), "SPI asserted CS while RX FIFO was full"
    assert (await rd(pins, rx + KIT_RXWORD, 1))[0] == replies[0]
    await wr(pins, rx + KIT_RXPOP, 0)
    await ClockCycles(dut.clk, 160)
    assert spi_decode(samples, mode, 8) == sends
    assert spi.got == sends
    assert await read_rx(pins, rx) == replies[1:]


@cocotb.test()
async def test_spi_abort_discards_partial_word(dut):
    spec = read_spec("spi")
    spec["lanes"]["data"]["program"] = """
        wait !tx_empty
        act tmr_restart
        wait tick
        act tmr_stop
        wait !tx_empty
        act tmr_restart
        wait bdone
        halt
    """
    mode = 3
    comp, halt_mask = image_with_spi_paused(spec, mode=mode, bits=32)
    pins = await start(dut, period_ps=16_666)
    sends, replies = [0xA5D24162, 0xF3359D07], [0x15EFD517, 0x7AA68C13]
    spi = bench.SpiTarget("CS", "SCK", "MOSI", "MISO", replies, mode=mode, bits=32)
    cocotb.start_soon(run_device(dut, pins, comp.pins, spi))
    await load_image(pins, comp.image)
    samples = {s: [] for s, p in comp.pins.items() if p["dir"] == "out"}
    cocotb.start_soon(capture(dut, comp.pins, samples))
    for sent in sends:
        await put(pins, page(comp, "data"), sent)
    await wr(pins, SEQ_HALT, halt_mask)
    await ClockCycles(dut.clk, 400)
    cs = samples["CS"]
    first_release = next(i for i in range(1, len(cs)) if cs[i] and not cs[i - 1])
    assert len(spi.got) == 2 and isinstance(spi.got[0], tuple), spi.got
    assert spi.got[1] == sends[1]
    assert spi_decode({s: v[first_release:] for s, v in samples.items()}, mode, 32, frame_words=1) == sends[1:]
    assert await read_rx(pins, page(comp, "capture")) == replies[1:]


@cocotb.test()
async def test_spi_reset_during_burst(dut):
    mode = 2
    comp, halt_mask = image_with_spi_paused(read_spec("spi"), mode=mode, bits=32)
    pins = await start(dut, period_ps=16_666)
    await load_image(pins, comp.image)
    cs, tx, rx = comp.pins["CS"], page(comp, "data"), page(comp, "capture")
    await put(pins, tx, 0xA7E13F2C)
    await wr(pins, SEQ_HALT, halt_mask)
    for _ in range(100):
        if not pin_value(dut, cs):
            break
        await RisingEdge(dut.clk)
    assert not pin_value(dut, cs), "SPI never started"
    await ClockCycles(dut.clk, 20)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 12)
    assert not int(dut.uio_oe.value) & 0x0F
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 12)
    assert await rd1(pins, rx + KIT_STATUS) & RXF_EMPTY

    await load_image(pins, comp.image)
    send, reply = 0x3A9C10F6, 0xD8175EE4
    spi = bench.SpiTarget("CS", "SCK", "MOSI", "MISO", [reply], mode=mode, bits=32)
    cocotb.start_soon(run_device(dut, pins, comp.pins, spi))
    samples = {s: [] for s, p in comp.pins.items() if p["dir"] == "out"}
    cocotb.start_soon(capture(dut, comp.pins, samples))
    await put(pins, tx, send)
    await wr(pins, SEQ_HALT, halt_mask)
    await ClockCycles(dut.clk, 220)
    assert spi_decode(samples, mode, 32, frame_words=1) == [send]
    assert spi.got == [send]
    assert await read_rx(pins, rx) == [reply]
