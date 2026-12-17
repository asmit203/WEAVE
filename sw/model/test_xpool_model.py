# SPDX-License-Identifier: Apache-2.0
"""Standalone extras pool / router model checks (no RTL)."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "isa"))
import weave_cfg as C  # noqa: E402
from xpool_model import Baud, RouterModel, Shift  # noqa: E402


def test_baud_period():
    b = Baud()
    ticks = []
    for c in range(40):
        b.step(1, 1, 0, 5 * 256, 0)
        ticks.append(b.tick)
    idx = [i for i, t in enumerate(ticks) if t]
    assert all(j - i == 5 for i, j in zip(idx, idx[1:])) and len(idx) >= 7


def test_shift_lsb_first_and_msb_first():
    s = Shift()
    s.step(1, 1, 0xA5, 0, 0, 0, 0)
    out = []
    for _ in range(8):
        out.append(s.sout(0, 0) & 1)
        s.step(1, 0, 0, 1, 0, 0, 0)
    assert out == [(0xA5 >> i) & 1 for i in range(8)]
    s.step(1, 1, 0xA5000000, 0, 0, 0, 1)
    assert s.sout(2, 1) == 0xA


def test_router_route_and_sync():
    r = RouterModel()
    r.step(rst_n=0)
    for _ in range(4):
        r.step(ui=0x1F)                            # warm-up: lane_in holds for 4 clocks
    cfg = C.pack("router", osel_0=3, omode_0=1,    # uo[0] <- lane_out[3], push-pull
                 isel=[2] * 16)                    # every lane input <- pin 2 (ui[2])
    for a, d in enumerate(cfg):
        r.write(1, a, d)
    r.step(out_en=1, lane_out=1 << 3, ui=0x1F)
    assert r.uo & 1 == 1
    assert r.lane_in == 0xFFFF                     # ui[2] high on every lane
    for _ in range(3):
        r.step(out_en=1, ui=0x1B)                  # ui[2] low: 2 sync flops, then lane_in
    assert r.lane_in == 0
