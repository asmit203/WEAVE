# SPDX-License-Identifier: Apache-2.0
"""IEEE 802.3 MAC FCS check against the fixed minimum-size wire vector."""

import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from frames import ethernet_mac_body  # noqa: E402


def test_ethernet_minimum_frame_fcs():
    body = bytes.fromhex("02000000000102000000000288b5") + bytes(range(46))
    fcs = bytes.fromhex("c6e81298")
    assert ethernet_mac_body(body + fcs) == body
    with pytest.raises(AssertionError, match="FCS"):
        ethernet_mac_body(body + fcs[:-1] + bytes([fcs[-1] ^ 1]))
