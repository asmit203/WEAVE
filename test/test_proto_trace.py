# SPDX-License-Identifier: Apache-2.0
# RTL vs whole-chip model, per protocol: runs test/test_proto.py's run_proto (the RTL
# bench) while recording every pin at ReadOnly after each clock edge, then replays
# the recorded inputs into sw/model/chip_model.ChipModel and compares uo_out,
# uio_out and uio_oe every clock (bits that are X/Z in the RTL are skipped).
# Run: make proto-trace P=spi   (or COCOTB_TEST_MODULES=test_proto_trace PROTO=spi)

import os
import pathlib
import sys

import cocotb
from cocotb.triggers import ReadOnly, RisingEdge

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "sw" / "model"))
from chip_model import ChipModel  # noqa: E402
from test_proto import run_proto  # noqa: E402

PINS = ("uo_out", "uio_out", "uio_oe")


def val(h):
    """(value, known mask) of a handle; X/Z bits read 0 and are not known."""
    s = str(h.value)
    v = k = 0
    for ch in s:
        v, k = v << 1, k << 1
        if ch in "01":
            v |= ch == "1"
            k |= 1
    return v, k


@cocotb.test()
async def test_proto_trace(dut):
    rec = []

    async def record():
        while True:
            await RisingEdge(dut.clk)
            await ReadOnly()
            rec.append((val(dut.rst_n)[0], val(dut.ui_in)[0], val(dut.uio_in)[0]) +
                       tuple(val(getattr(dut, p)) for p in PINS))

    cocotb.start_soon(record())
    proto_err = None
    try:
        if os.environ.get("CAPTURE") == "1":
            from test_packet_capture import run_packet_capture

            await run_packet_capture(dut, os.environ["PROTO"])
        else:
            await run_proto(dut)
    except AssertionError as e:                 # compare anyway: does the model predict the failure?
        proto_err = e

    m, checked, bad = ChipModel(), 0, []
    for n in range(1, len(rec)):
        m.step(*(rec[n - 1][1], rec[n - 1][2], rec[n - 1][0]))   # inputs seen at edge n
        for j, p in enumerate(PINS):
            v, known = rec[n][3 + j]
            mv = getattr(m, p)
            if (v ^ mv) & known:
                bad.append(f"clock {n}: {p} RTL {v:#04x} (known {known:#04x}) model {mv:#04x}")
            checked += 1
        if len(bad) >= 10:
            break
    assert not bad, "RTL vs model pin mismatch:\n  " + "\n  ".join(bad)
    dut._log.info(f"RTL vs model: {len(rec)} clocks, {checked} pin compares, all match")
    if proto_err:
        raise AssertionError(f"protocol check (model agrees with RTL): {proto_err}")
