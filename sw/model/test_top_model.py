# SPDX-License-Identifier: Apache-2.0
"""Standalone top-glue model checks (no RTL): SPI write to gctl, SPI read of the chip ID."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from top_model import TopModel  # noqa: E402

HALF = 4


def spi(t, out_bytes):
    """Drive the SPI pins on ui_in[7:5] cycle by cycle; return the bytes sampled on MISO."""
    ui = 0x80
    got = []

    def tick(n=1):
        for _ in range(n):
            t.step(rst_n=1, ui_in=ui)

    ui &= ~0x80
    tick(HALF)
    for b in out_bytes:
        v = 0
        for i in range(7, -1, -1):
            ui = ui & ~0x20 | ((b >> i) & 1) << 5
            tick(HALF)
            v = v << 1 | t.outputs({"kirq": 0, "sirq": 0, "r_uo": 0})["uo_out"] >> 7
            ui |= 0x40
            tick(HALF)
            ui &= ~0x40
        got.append(v)
    tick(HALF)
    ui |= 0x80
    tick(2 * HALF)
    return got


def boot():
    t = TopModel()
    for _ in range(4):
        t.step(rst_n=0, ui_in=0x80)
    for _ in range(4):
        t.step(rst_n=1, ui_in=0x80)
    return t


def test_gctl_write():
    t = boot()
    spi(t, [0x02, 0x00, 0x03, 0x2B])
    assert t.gctl == 0x2B


def test_read_id_and_wsum():
    t = boot()
    got = spi(t, [0x03, 0x00, 0x00, 0, 0, 0, 0])
    assert got[4] == 0x57 and got[5] == 0xFF and got[6] == 0xFF   # ID, checksum reset value
