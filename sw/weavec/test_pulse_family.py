# SPDX-License-Identifier: Apache-2.0
"""Pulse-family oracle tests with specification-derived vectors."""
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import bench  # noqa: E402
import frames  # noqa: E402


def test_maxim_rom_crc():
    assert frames.crc8_maxim(b"123456789") == 0xA1
    rom = bytes.fromhex("28 01 23 45 67 89 AB 33")
    assert frames.crc8_maxim(rom) == 0
    assert frames.crc8_maxim(rom[:-1] + b"\x32") != 0


@pytest.mark.parametrize("bits,reset", [(24, 50), (24, 280), (32, 80)])
def test_led_word_and_latch(bits, reset):
    color = 0x1234AB if bits == 24 else 0x1234ABFC
    wire = [0] * 100
    for i in reversed(range(bits)):
        high = 39 if (color >> i) & 1 else 20
        wire.extend([1] * high + [0] * (75 - high))
    wire.extend([0] * (reset * 60))
    params = {"word_bits": bits, "reset_us": reset}
    assert bench.factory_ws2812_oracle({"DIN": wire}, params, pin="DIN") == [color]
    with pytest.raises(AssertionError, match="reset shorter"):
        bench.factory_ws2812_oracle({"DIN": wire[:-75]}, params, pin="DIN")


@pytest.mark.parametrize("legacy,crc", [(0, 3), (1, 5)])
def test_sent_appendix_b1(legacy, crc):
    # J2716 APR2016 Tables B.1-1 and B.1-2, data 748748.
    payload = [1, 7, 4, 8, 7, 4, 8]
    assert frames.sent_crc4(payload[1:], legacy=legacy) == crc
    tick = 180

    def pulse(value):
        return [0] * (5 * tick) + [1] * ((value - 5) * tick)

    def decode(checksum):
        wire = [1] * tick + pulse(56)
        for nibble in [*payload, checksum]:
            wire.extend(pulse(12 + nibble))
        wire.extend(pulse(56))
        return bench.factory_sent_oracle({"SENT": wire}, {"tick_clocks": tick, "legacy": legacy}, pin="SENT")

    assert decode(crc) == [0x1748748]
    with pytest.raises(AssertionError, match="SENT CRC"):
        decode(crc ^ 1)


@pytest.mark.parametrize("rate", [150, 300, 600])
def test_dshot_duty_and_checksum(rate):
    period = 60_000 // rate
    word = frames.dshot_packet(1046, 0)
    assert word == 0x82C6

    def decode(packet):
        wire = [0] * period
        for index in reversed(range(16)):
            high = round(period * (0.75 if (packet >> index) & 1 else 0.375))
            wire.extend([1] * high + [0] * (period - high))
        wire.extend([0] * (2 * period))
        return bench.factory_dshot_oracle({"DSHOT": wire}, {"rate": rate}, pin="DSHOT")

    assert decode(word) == [0x82C]
    with pytest.raises(AssertionError, match="checksum mismatch"):
        decode(word ^ 1)


def test_cppm_channel_edges_and_sync():
    widths = [1000, 2000, 1200, 1800, 1300, 1700, 1500, 1500]
    frame_period = 22500

    def marker(interval):
        return [1] * (300 * 60) + [0] * ((interval - 300) * 60)

    wire = [0] * 120
    for width in [*widths, frame_period - sum(widths), 500]:
        wire.extend(marker(width))
    config = {"frame_us": frame_period}
    assert bench.factory_rc_ppm_oracle({"PPM": wire}, config, pin="PPM") == widths
    with pytest.raises(AssertionError, match="before a sync interval completed"):
        bench.factory_rc_ppm_oracle({"PPM": wire[:-500 * 60]}, config, pin="PPM")
