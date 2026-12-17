# SPDX-License-Identifier: Apache-2.0
"""USB low-speed token and EOP checks."""

import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from frames import usb_crc5, usb_ls_decode, usb_ls_symbols, usb_token  # noqa: E402


def test_usb_crc5_and_stuffed_token():
    assert usb_crc5(0) == 2
    assert usb_token(0x69, 0, 0) == bytes.fromhex("690010")
    packet = usb_token(0x69, 127, 0)
    symbols = usb_ls_symbols(packet)
    assert len(symbols) > 8 * (1 + len(packet)) + 3
    levels = [2] * 40 + [line for line in symbols for _ in range(40)] + [2] * 40
    assert [p for _, _, p in usb_ls_decode(levels, 40)] == [packet]
    levels[-83] = 2
    with pytest.raises(AssertionError, match="SE0"):
        list(usb_ls_decode(levels, 40))
