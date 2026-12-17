# SPDX-License-Identifier: Apache-2.0
"""Negative checks for ADIv5 packet parity."""

import pytest

import bench


def swd_capture(request_parity, data_parity):
    entry = [1] * 50 + [int(bit) for bit in f"{0xE79E:016b}"[::-1]] + [1] * 50 + [0, 0]
    request = [1, 0, 1, 0, 0, request_parity, 0, 1]
    data = [int(bit) for bit in f"{0x2BA01477:032b}"[::-1]]
    payload = request + [1, 1, 0, 0] + data + [data_parity, 1] + [0] * 8
    bits = entry + payload
    return {"clk": ([0] * 32 + [1] * 32) * len(bits),
            "bus": [bit for bit in bits for _ in range(64)]}


def test_swd_even_packet_parity():
    assert bench.factory_swd_oracle(
        swd_capture(1, 0), {"half": 32}, clock="clk", bus="bus"
    ) == [[0, 0, 1, 0x2BA01477]]


@pytest.mark.parametrize(("request_parity", "data_parity", "error"), [
    (0, 0, "request parity"),
    (1, 1, "read parity"),
])
def test_swd_rejects_bad_parity(request_parity, data_parity, error):
    with pytest.raises(AssertionError, match=error):
        bench.factory_swd_oracle(
            swd_capture(request_parity, data_parity), {"half": 32}, clock="clk", bus="bus"
        )
