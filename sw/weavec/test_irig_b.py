# SPDX-License-Identifier: Apache-2.0
"""RCC 200-16 Figure 5-2 reference vector and marker qualification."""
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import bench  # noqa: E402


@pytest.mark.parametrize("omit_marker", [False, True])
def test_irig_b_fig_5_2(omit_marker):
    # Figure 5-2's time is day 173, 21:18:42, year 03.
    # The BCD-only profile leaves the control and SBS fields clear.
    ones = {2, 8, 13, 15, 20, 26, 30, 31, 35, 36, 37, 40, 50, 51}
    markers = {0, 9, 19, 29, 39, 49, 59, 69, 79, 89, 99, 100}
    if omit_marker:
        markers.remove(49)
    samples = [0] * 10
    for slot in range(101):
        width = 8 if slot in markers else 5 if slot in ones else 2
        samples += [1] * width + [0] * (10 - width)

    if omit_marker:
        with pytest.raises(AssertionError, match="marker positions"):
            bench.factory_irig_b_oracle({"IRIG": samples}, {"core_khz": 1}, "IRIG", "fields")
    else:
        assert bench.factory_irig_b_oracle(
            {"IRIG": samples}, {"core_khz": 1}, "IRIG", "fields"
        ) == [[42, 18, 21, 173, 3]]
