# SPDX-License-Identifier: Apache-2.0
"""Check the two-kit flash reader and two-kit UART in the same slot table."""

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge

from test import start
from test_proto import bench, drive_in, load_image, pin_value, run_device, weavec
from test_spi import capture, page, put, read_rx, read_spec


@cocotb.test()
async def test_quad_flash_with_uart(dut):
    spec = read_spec("spi_flash_read")
    uart = read_spec("uart")
    uart["params"]["period"] = 160
    for lane in uart["lanes"].values():
        lane["config"] = {k: weavec.evaluate(v, uart["params"], f"uart.{k}") for k, v in lane["config"].items()}
    spec["lanes"].update(uart["lanes"])
    spec["slots"] = [6, 2, 0, 7, 1, 5, 4, 3]
    comp = weavec.compile_protocol(spec)
    pins = await start(dut, period_ps=16_666)
    sigs = comp.pins
    drive_in(pins, sigs["RXD"], 1)
    address = 0x123456
    flash = bench.make_device(spec["test"]["device"], comp.params, [address], weavec.evaluate)
    cocotb.start_soon(run_device(dut, pins, sigs, flash))
    await load_image(pins, comp.image)
    await ClockCycles(dut.clk, 100)

    async def uart_wire():
        while True:
            await RisingEdge(dut.clk)
            drive_in(pins, sigs["RXD"], pin_value(dut, sigs["TXD"]))

    cocotb.start_soon(uart_wire())
    samples = {s: [] for s, p in sigs.items() if p["dir"] == "out"}
    cocotb.start_soon(capture(dut, sigs, samples))
    await put(pins, page(comp, "tx"), 0xFFFFFE00 | (0x55 << 1))
    for _ in range(100):
        if 0 in samples["TXD"]:
            break
        await ClockCycles(dut.clk, 10)
    assert 0 in samples["TXD"], "UART never started"
    await put(pins, page(comp, "clock"), (0x6B << 24) | address)
    await ClockCycles(dut.clk, 2000)

    assert flash.got == [address]
    assert await read_rx(pins, page(comp, "data")) == flash.replies
    assert await read_rx(pins, page(comp, "rx"), 0x1FF) == [0x155]
    levels = samples["TXD"]
    assert bench.uart_decode(levels, 160) == [0x55]
    assert any(not samples["CS"][i] and levels[i] != levels[i - 1] for i in range(1, len(levels))), \
        "No UART data edge during flash CS"
