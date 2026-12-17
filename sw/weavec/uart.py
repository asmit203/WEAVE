# SPDX-License-Identifier: Apache-2.0
"""Host-side framing for the WEAVE UART kit FIFO words."""

from typing import NamedTuple

NONE, EVEN, ODD, MARK, SPACE = range(5)


class ReceivedWord(NamedTuple):
    data: int
    parity_error: bool
    framing_error: bool


def _check_format(data_bits, parity):
    if not 5 <= data_bits <= 9:
        raise ValueError("UART data_bits must be 5..9")
    if parity not in (NONE, EVEN, ODD, MARK, SPACE):
        raise ValueError("invalid UART parity mode")


def _parity_bit(data, parity):
    if parity in (MARK, SPACE):
        return int(parity == MARK)
    return (data.bit_count() + (parity == ODD)) & 1


def pack_tx(data, data_bits=8, parity=NONE, stop_half_bits=2):
    """Build the 32-bit TX FIFO word for the configured frame format."""
    _check_format(data_bits, parity)
    if stop_half_bits not in (2, 3, 4):
        raise ValueError("UART stop_half_bits must be 2, 3, or 4")
    if not 0 <= data < 1 << data_bits:
        raise ValueError(f"UART data does not fit in {data_bits} bits")
    symbols = data << 1
    width = 1 + data_bits
    if parity != NONE:
        symbols |= _parity_bit(data, parity) << width
        width += 1
    if stop_half_bits == 3:
        symbols = sum(3 << (2 * i) for i in range(width) if symbols & (1 << i))
        width *= 2
    return symbols | (0xFFFFFFFF ^ ((1 << width) - 1))


def unpack_rx(word, data_bits=8, parity=NONE):
    """Decode the raw RX word, including the sampled parity and first stop bit."""
    _check_format(data_bits, parity)
    data = word & ((1 << data_bits) - 1)
    has_parity = parity != NONE
    parity_error = has_parity and ((word >> data_bits) & 1) != _parity_bit(data, parity)
    framing_error = not ((word >> (data_bits + has_parity)) & 1)
    return ReceivedWord(data, parity_error, framing_error)
