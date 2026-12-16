# SPDX-License-Identifier: Apache-2.0
"""Standalone pool model checks (no RTL)."""
import pathlib
import random
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from pool_model import Crc, Stuff  # noqa: E402


def crc_ref(bits_, w, poly, init):
    c = init
    for b in bits_:
        fb = b ^ ((c >> (w - 1)) & 1)
        c = ((c << 1) & ((1 << w) - 1)) ^ (poly if fb else 0)
    return c


def test_crc15_can():
    rng = random.Random(1)
    data = [rng.randrange(2) for _ in range(83)]
    u = Crc()
    u.step(1, 1, 0, 0, 0, 15, 0x4599, 0, 0, 0, 0)          # clear -> init 0
    for b in data:
        u.step(1, 0, b, 1, 0, 15, 0x4599, 0, 0, 0, 0)
    assert u.comb(15, 0, 0)["crc_out"] == crc_ref(data, 15, 0x4599, 0)


def test_crc32_reflected_output():
    u = Crc()
    u.step(1, 1, 0, 0, 0, 32, 0x04C11DB7, 0xFFFFFFFF, 0, 0, 0)
    for b in [1, 0, 1, 1]:
        u.step(1, 0, b, 1, 0, 32, 0x04C11DB7, 0xFFFFFFFF, 0, 0, 0)
    fin = u.comb(32, 0xFFFFFFFF, 0)["crc_out"]
    assert u.comb(32, 0xFFFFFFFF, 1)["crc_out"] == int(f"{fin:032b}"[::-1], 2)


def test_stuff_tx_inserts_after_five():
    s = Stuff()
    s.step(1, 1, 0, 0, 0, 0, 5, 0, 0)                       # clear
    out = []
    data = [0] * 7
    i = 0
    while i < len(data):
        st = s.stall(0, 5)
        s.step(1, 0, data[i], 1, 0, 0, 5, 0, 0)
        out.append(s.bit_out)
        if not st:
            i += 1
    assert out == [0, 0, 0, 0, 0, 1, 0, 0]
