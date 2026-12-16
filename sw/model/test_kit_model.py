# SPDX-License-Identifier: Apache-2.0
"""Standalone kit model checks (no RTL)."""
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / "isa"))
import weave_cfg as C  # noqa: E402
import weave_isa as I  # noqa: E402
from kit_model import KitModel  # noqa: E402


def run(k, cycles, **ins):
    outs = []
    for _ in range(cycles):
        outs.append(k.outputs({"lane_in": ins.get("lane_in", 0xF), "pool_in": 0, "x_in": 0}))
        k.step(rst_n=1, lane_in=ins.get("lane_in", 0xF))
    return outs


def host(k, addr, data):
    k.step(rst_n=1, wr=1, waddr=addr, wdata=data, lane_in=0xF)


def test_uart_tx_bits():
    """Kit 0 as in test_uart_tx: timer period 16, shift on tick, lane_out[2] = sout[0]."""
    k = KitModel(0)
    k.step(rst_n=0)
    cfg = C.pack("kit", div=16 * 256, bcn=10, misc=0x1D, route_a_12=C.mux_sel(12, "sout_b"),
                 route_a_14=C.mux_sel(14, "tick"))
    for a, d in enumerate(cfg):
        host(k, a, d)
    w = 0xFFFFFE00 | (0xA5 << 1)                       # start 0, 0xA5 LSB first, stop
    for a, d in zip((26, 27, 28), ((w >> 8) & 0xFF, (w >> 16) & 0xFF, w >> 24)):
        host(k, a, d)
    host(k, 29, w & 0xFF)                              # push
    assert k.txf.level == 1
    act = 1 << I.ACTIONS["tmr_restart"] | 1 << I.ACTIONS["bc_clear"] | 1 << I.ACTIONS["sh_load_tx"]
    k.step(rst_n=1, act_in=act, act_kit=0, lane_in=0xF)
    outs = run(k, 16 * 12)
    line = [(o["lane_out"] >> 2) & 1 for o in outs]
    start = line.index(0)
    bits = [line[start + 8 + 16 * i] for i in range(10)]
    assert bits == [0] + [(0xA5 >> i) & 1 for i in range(8)] + [1]


def test_edge_sticky_and_clear():
    """Falling edge on lane_in[0] sets sticky edge0; a flag clear from the bound thread clears it."""
    k = KitModel(1)
    k.step(rst_n=0)
    for a, d in enumerate(C.pack("kit", emode0=2, route_a_0=C.mux_sel(0, "lane_in0"))):
        host(k, a, d)
    run(k, 5, lane_in=0xF)
    run(k, 5, lane_in=0xE)
    assert k.sticky & (1 << I.FLAGS["edge0"])
    k.step(rst_n=1, flag_clr=1, flag_idx=I.FLAGS["edge0"], act_kit=0, lane_in=0xE)
    assert k.sticky & (1 << I.FLAGS["edge0"]), "clear for another kit must not clear"
    k.step(rst_n=1, flag_clr=1, flag_idx=I.FLAGS["edge0"], act_kit=1, lane_in=0xE)
    assert not k.sticky & (1 << I.FLAGS["edge0"])
