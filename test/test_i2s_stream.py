# SPDX-License-Identifier: Apache-2.0
"""Sustained I2S service through the real host SPI port."""

import random

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge

from test import rd, start, wr
from test_proto import KIT_RXPOP, KIT_RXWORD, ROOT, bench, load_image, run_device, weavec
from test_spi import capture, page, put


def audio_words():
    rng = random.Random(0x125)
    return [rng.getrandbits(32) for _ in range(40)]


async def wait_samples(dut, clock, count):
    """Wait for enough samples that the corresponding FIFO word is ready."""
    for _ in range(1500):
        if sum(a < b for a, b in zip(clock, clock[1:])) >= count:
            return
        await ClockCycles(dut.clk, 8)
    raise AssertionError(f"BCLK stopped before sample {count}")


@cocotb.test()
async def controller_keeps_bclk_running_during_fifo_service(dut):
    comp = weavec.load(ROOT / "protocols/i2s.yaml")
    pins = await start(dut, period_ps=16_666)
    await load_image(pins, comp.image)
    samples = {name: [] for name in comp.pins}
    cocotb.start_soon(capture(dut, comp.pins, samples))

    words = audio_words()
    packed = list(bench.frames.i2s_tx_words(words))
    fifo = page(comp, "data")
    await put(pins, fifo, packed[0])
    await put(pins, fifo, packed[1])
    for i, word in enumerate(packed[2:]):
        await wait_samples(dut, samples["BCLK"], 32 * i + 1)
        await put(pins, fifo, word)
    await wait_samples(dut, samples["BCLK"], 32 * len(packed))
    await ClockCycles(dut.clk, 40)
    assert bench.factory_i2s_oracle(samples, comp.params, bclk="BCLK", ws="WS", sd="SD") == words


@cocotb.test()
async def target_captures_continuous_external_audio(dut):
    div = 3750
    comp = weavec.load(ROOT / "protocols/i2s_target.yaml", {"div": div})
    pins = await start(dut, period_ps=16_666)
    await load_image(pins, comp.image)
    words = audio_words()
    observed = comp.spec["test"]["observe"]
    samples = {name: [] for name in observed}

    async def observe_inputs():
        while True:
            await RisingEdge(dut.clk)
            for name in observed:
                samples[name].append(int(dut.uio_in.value[comp.pins[name]["index"] - 5]))

    dev = bench.I2sTransmitter(comp.spec["test"]["device"], words, div)
    cocotb.start_soon(run_device(dut, pins, comp.pins, dev))
    cocotb.start_soon(observe_inputs())
    await ClockCycles(dut.clk, 200)
    dev.start()

    fifo = page(comp, "audio")
    received = []
    for i in range(len(words)):
        await wait_samples(dut, samples["BCLK"], 32 * (i + 1) + 1)
        await ClockCycles(dut.clk, 8)
        received.append(int.from_bytes(await rd(pins, fifo + KIT_RXWORD, 4), "little"))
        await wr(pins, fifo + KIT_RXPOP, 0)

    assert received == words
    assert bench.factory_i2s_oracle(samples, comp.params, bclk="BCLK", ws="WS", sd="SD") == words
