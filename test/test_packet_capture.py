# SPDX-License-Identifier: Apache-2.0
"""Packet SRAM capture through the host SPI port."""
from functools import partial
import os

import cocotb
from cocotb.handle import Force, Release
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

from packet_capture import OWNER, RD, RADDR, WORD, PacketBurst, owner_value
from test import init_config, rd, start, wr
from test_proto import load_image, run_device


async def run_packet_capture(dut, profile):
    burst = PacketBurst(profile)
    pins = await start(dut, period_ps=16_666)
    await load_image(pins, burst.comp.image)
    cocotb.start_soon(run_device(dut, pins, burst.comp.pins, burst.device))
    words = await burst.run(partial(wr, pins), partial(rd, pins), partial(ClockCycles, dut.clk))
    dut._log.info(f"{profile}: L2 packet SRAM returned {words} words in order")


@cocotb.test()
async def test_packet_capture(dut):
    await run_packet_capture(dut, os.environ.get("PROTO", "i2s_target"))


@cocotb.test()
async def test_packet_read_arbitration(dut):
    pins = await start(dut)
    await init_config(pins)
    top = dut.user_project
    owner = 2
    first, second = 0x12E4D68A, 0x91FDB572

    async def push(kit, data):
        await FallingEdge(dut.clk)
        top.kmb.value = Force(data << (32 * kit))
        top.kpush.value = Force(1 << kit)
        await RisingEdge(dut.clk)
        await ReadOnly()

    async def release():
        await FallingEdge(dut.clk)
        top.kmb.value = Release()
        top.kpush.value = Release()

    await push(0, first)
    assert int(top.pb_wp.value) == 0, "capture must reset disabled"
    await release()
    await wr(pins, OWNER, owner_value(owner, True))
    await push(0, first)
    assert int(top.pb_wp.value) == 0, "only the owner may append"
    await push(owner, first)
    assert int(top.pb_wp.value) == 1
    await release()
    await wr(pins, RADDR, [0, 0])

    # Inject an owner auto-commit on the cycle that samples the host read strobe.
    read_strobe = cocotb.start_soon(wr(pins, RD, 0))
    await RisingEdge(top.u_host.bus_wr)
    await push(owner, second)
    assert int(top.pb_wen.value) == 1
    assert int(top.pb_ren.value) == 0
    assert int(top.pb_rpend.value) == 1
    await release()
    await read_strobe
    assert int.from_bytes(await rd(pins, WORD, 4), "little") == first
    await wr(pins, RADDR, [1, 0])
    await wr(pins, RD, 0)
    assert int.from_bytes(await rd(pins, WORD, 4), "little") == second
