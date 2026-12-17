# SPDX-License-Identifier: Apache-2.0
"""Full-chip check of the extended UART timer range."""

import cocotb

from test_uart import exercise_uart


@cocotb.test()
async def test_uart_300_baud(dut):
    await exercise_uart(dut, 200_000, 5, 1, 3, (0x15,), (0x0E,))
