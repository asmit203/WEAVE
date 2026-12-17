# SPDX-License-Identifier: Apache-2.0
"""Wire-level edge cases for the Classical CAN and bit-oriented HDLC benches."""

import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from bench import HdlcPeer, decode_can_bits, decode_hdlc_bits  # noqa: E402
from frames import HDLC_FLAG, can_bits, can_crc15, can_wire_frame, hdlc_body, hdlc_fcs16  # noqa: E402


def test_can_crc15_check_value():
    bits = [int(bit) for octet in b"123456789" for bit in f"{octet:08b}"]
    assert int("".join(map(str, can_crc15(bits))), 2) == 0x059E


def test_can_terminal_stuff_bit_and_delimiter():
    message = (0x323, False, [0])
    bits = can_wire_frame(message)
    # A recessive five-bit run at the end of the FCS requires a dominant
    # stuff bit immediately before the recessive CRC delimiter.
    assert bits[-19:-13] == [1, 1, 1, 1, 1, 0]
    got, ack = decode_can_bits(bits)
    assert got == message
    assert ack == len(bits) - 12
    bits[-14] = 1
    with pytest.raises(AssertionError, match="stuffing violation"):
        decode_can_bits(bits)


def test_can_crc_corruption_without_stuff_error():
    message = (0x301, False, [0])
    assert can_bits(*message)[0] == 0
    bits = can_wire_frame(message)
    bits[-17] ^= 1
    with pytest.raises(AssertionError, match="invalid CAN CRC-15"):
        decode_can_bits(bits)


def test_hdlc_fcs16_check_value():
    assert hdlc_fcs16(b"123456789") == 0x906E


def test_hdlc_back_to_back_transparency_and_faults():
    peer = HdlcPeer({"period": 192})
    assert decode_hdlc_bits(peer.bits) == ([[0xFF, 0x7E], [1, 0], [0xF8, 0x7F]], 1, 1)
    # An embedded flag's octet is carried transparently in the payload.
    frame = HDLC_FLAG + hdlc_body([0x7E, 0xFF]) + HDLC_FLAG
    assert decode_hdlc_bits(frame) == ([[0x7E, 0xFF]], 0, 0)
