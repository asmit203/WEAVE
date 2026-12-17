# SPDX-License-Identifier: Apache-2.0
"""Capture a checked UART frame for the chip animation."""

import json
import os
from pathlib import Path

import cocotb
from cocotb.triggers import ReadOnly, Timer, ValueChange
from cocotb.utils import get_sim_time

from test import C, wr
from test_proto import KIT_TXSTAGE, pin_value
from test_uart import CORE_PS, setup_uart, tx_timing, wire_symbols
from uart import pack_tx


@cocotb.test()
async def capture_uart_tx(dut):
    value, period = 0xA5, 20
    pins, compiled = await setup_uart(dut, period, 8, 0, 2)
    tx_pin = compiled.pins["TXD"]
    tx_page = C.KIT_PAGES[compiled.lanes["tx"]["kit"]]
    edges = []

    async def capture_edges():
        level = pin_value(dut, tx_pin)
        assert level == 1
        while True:
            await ValueChange(dut.uo_out)
            await ReadOnly()
            next_level = pin_value(dut, tx_pin)
            if next_level != level:
                edges.append((get_sim_time(unit="ps"), next_level))
                level = next_level

    capture = cocotb.start_soon(capture_edges())
    word = pack_tx(value, 8, 0, 2)
    await wr(pins, tx_page + KIT_TXSTAGE, [(word >> offset) & 255 for offset in (8, 16, 24, 0)])
    await Timer(12 * period * CORE_PS, unit="ps")
    capture.cancel()
    assert edges, "TX never sent a start bit"
    tx_timing(edges, [wire_symbols(value, 8, 0, 2)], period, scaled_timer=False)

    start_ps = edges[0][0]
    trace = {
        "byte": value,
        "bit_period_ps": period * CORE_PS,
        "edges_ps": [[time_ps - start_ps, level] for time_ps, level in edges],
    }
    Path(os.environ.get("UART_TRACE_OUT", "uart_animation_trace.json")).write_text(
        json.dumps(trace, indent=2) + "\n", encoding="utf-8"
    )
