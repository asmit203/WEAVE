# SPDX-License-Identifier: Apache-2.0
import pytest

from spec_oracles import _hdlc_fcs, hdlc, iso7816_t0


def _iso_capture(*attempts):
    # ISO/IEC 7816-3:2006 Figures 7, 9 and 11. Each ETU is 20 samples.
    line = [1] * 20
    for moments, gap in attempts:
        line.extend(int(level) for level in moments for _ in range(20))
        line.extend(gap)
    return {"IO": line}


def test_iso7816_atr_direct_and_inverse():
    guard = [1] * 40
    direct = _iso_capture(("0110111001", guard), ("0000000000", guard))
    inverse = _iso_capture(("0110000001", guard), ("0111111111", guard))
    assert iso7816_t0(direct, {"period": 20}) == [[0x3B, 1, 0], [0, 1, 0]]
    assert iso7816_t0(inverse, {"period": 20}) == [[0x3F, 1, 0], [0, 1, 0]]


def test_iso7816_error_signal_and_repetition():
    guard = [1] * 40
    ts, t0 = ("0110111001", guard), ("0000000000", guard)
    error_gap = [1] * 10 + [0] * 20 + [1] * 30
    corrupt_t0 = ("0000000001", error_gap)
    assert iso7816_t0(_iso_capture(ts, corrupt_t0, t0), {"period": 20}) == [
        [0x3B, 1, 0], [0, 0, 1], [0, 1, 0]
    ]
    with pytest.raises(AssertionError, match="error signal starts"):
        late = [1] * 20 + [0] * 20 + [1] * 20
        iso7816_t0(_iso_capture(ts, (corrupt_t0[0], late), t0), {"period": 20})


def test_hdlc_fcs_and_residue():
    # CRC-16/IBM-SDLC check value 0x906E, on-wire FCS low octet first.
    assert _hdlc_fcs(b"123456789") ^ 0xFFFF == 0x906E
    assert _hdlc_fcs(b"123456789\x6e\x90") == 0xF0B8


def test_hdlc_flag_stuffing_abort_and_nrzi():
    flag = "01111110"
    # Two 0xFF payload octets force stuffing across the octet boundary.
    # Their complemented FCS is 0xFFFF, also requiring stuffing.
    frame = "111110" * 6 + "11"
    wire = flag + "0011111110" + flag + frame + flag
    cap = {"NRZ": [], "NRZI": []}
    level = 1
    for bit in map(int, wire):
        level ^= 1 - bit
        cap["NRZ"].extend([bit] * 16)
        cap["NRZI"].extend([level] * 16)
    assert hdlc(cap, {"period": 16}) == [b"\xff\xff"]
