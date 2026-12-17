# SPDX-License-Identifier: Apache-2.0
"""Checks of the independent IEEE 1149.1 TAP fixture."""

import pytest

from bench import JtagTap


def tap_paths():
    yield "RESET", ""
    yield "IDLE", "0"
    for register, select in (("DR", "01"), ("IR", "011")):
        for state, suffix in (("SELECT", ""), ("CAPTURE", "0"), ("SHIFT", "00"),
                              ("EXIT1", "01"), ("PAUSE", "010"), ("EXIT2", "0101"),
                              ("UPDATE", "011")):
            yield f"{state}_{register}", select + suffix


@pytest.mark.parametrize(("state", "path"), list(tap_paths()))
def test_five_high_tms_clocks_reset_every_tap_state(state, path):
    tap = JtagTap(0x13631093)
    for tms in path:
        tap.raise_clock(int(tms), 0)
    assert tap.state == state
    tap.ir = 0xF
    for _ in range(5):
        tap.raise_clock(1, 0)
    assert tap.state == "RESET"
    assert tap.ir == 1
    tap.raise_clock(0, 0)
    assert tap.state == "IDLE"
