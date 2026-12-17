# SPDX-License-Identifier: Apache-2.0
"""Exercise every UART format with independently generated kit waveforms."""

import pathlib
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "isa"))
sys.path.insert(0, str(ROOT / "sw" / "weavec"))
import uart  # noqa: E402
import weavec  # noqa: E402
from kit_model import KitModel  # noqa: E402


@pytest.mark.parametrize("data_bits", range(5, 10))
@pytest.mark.parametrize("parity", range(5))
@pytest.mark.parametrize("stop_half_bits", (2, 3, 4))
def test_uart_format(data_bits, parity, stop_half_bits):
    period = 20
    image = weavec.load(ROOT / "protocols" / "uart.yaml", {
        "period": period, "data_bits": data_bits, "parity": parity, "stop_half_bits": stop_half_bits,
    })
    rx = KitModel(1)
    rx.cfg = int.from_bytes(image.blobs["kit"][1], "little")
    for _ in range(2):
        rx.step(rst_n=0, lane_in=1)

    mask = (1 << data_bits) - 1
    words = (0, mask, 0x155 & mask, 0x0AA & mask, 1 << (data_bits - 1))
    wire = [1] * period
    for word in words:
        data = [int(bit) for bit in f"{word:0{data_bits}b}"[::-1]]
        parity_symbols = [sum(data) % 2, (sum(data) + 1) % 2, 1, 0]
        payload = [0, *data, *([parity_symbols[parity - 1]] if parity else [])]
        wire.extend(level for level in payload for _ in range(period))
        wire.extend([1] * (period * stop_half_bits // 2))

        # Inspect the FIFO word without using the host decoder or the kit shifter.
        repeats = 2 if stop_half_bits == 3 else 1
        expected = [level for level in payload for _ in range(repeats)]
        expected.extend([1] * (32 - len(expected)))
        packed = uart.pack_tx(word, data_bits, parity, stop_half_bits)
        assert [packed >> i & 1 for i in range(32)] == expected

    received = []
    for level in wire + [1] * period:
        pending = not rx.rxf.empty
        if pending:
            received.append(uart.unpack_rx(rx.rxf.dout, data_bits, parity))
        rx.step(rst_n=1, lane_in=level, wr=pending, waddr=30)
    assert received == [(value, False, False) for value in words]


def test_uart_extended_timer():
    image = weavec.load(ROOT / "protocols" / "uart.yaml", {
        "period": 200_000, "data_bits": 5, "parity": 1, "stop_half_bits": 3,
    })
    tx, rx = (image.lanes[lane]["config"] for lane in ("tx", "rx"))
    assert tx["timer_scale4"] == rx["timer_scale4"] == 1
    assert tx["div"] == 25_000 * 256 and rx["div"] == 50_000 * 256
    assert tx["bcn"] == 17 and rx["bcn"] == 8
