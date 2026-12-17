# SPDX-License-Identifier: Apache-2.0
"""8080-I edge checks for command latching and bus selection."""

import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from bench import factory_lcd_8080_oracle  # noqa: E402


def test_lcd_write_data_setup_and_hold():
    cap = {"CS": [1, 0, 0, 0, 0, 1], "WR": [1, 1, 0, 1, 1, 1],
           "RD": [1] * 6, "DC": [0] * 6}
    cap.update({f"D{i}": [(0xA5 >> i) & 1] * 6 for i in range(8)})
    cap.update({f"R{i}": [0] * 6 for i in range(8)})
    assert factory_lcd_8080_oracle(cap, {}) == [0xA5]
    cap["D0"][4] = 0
    with pytest.raises(AssertionError, match="hold"):
        factory_lcd_8080_oracle(cap, {})
