# SPDX-License-Identifier: Apache-2.0
"""bench.py oracles and devices on synthetic waveforms (no simulator)."""
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import bench  # noqa: E402


def uart_wave(data, period, bits=8):
    w = [1] * 50
    for d in data:
        for b in [0] + [(d >> k) & 1 for k in range(bits)] + [1, 1]:
            w += [b] * period
    return w + [1] * 50


def test_uart_oracle_roundtrip():
    d = [0x00, 0x55, 0xA3, 0xFF]
    assert bench.uart_oracle({"TXD": uart_wave(d, 20)}, {"period": 20}, pin="TXD") == d


def spi_controller(sends, half=4):
    """Mode-0 controller driving a SpiTarget; returns (pin capture, MISO bytes)."""
    dev = bench.SpiTarget("CS", "SCK", "MOSI", "MISO", [s ^ 0xA5 for s in sends])
    cap = {"CS": [], "SCK": [], "MOSI": []}
    miso = dev.initial()["MISO"]
    got = []

    def clk(cs, sck, mosi):
        nonlocal miso
        for k, v in (("CS", cs), ("SCK", sck), ("MOSI", mosi)):
            cap[k].append(v)
        miso = dev.step({"CS": cs, "SCK": sck, "MOSI": mosi})["MISO"]
    for _ in range(half):
        clk(1, 0, 1)
    for s in sends:
        r = 0
        for i in range(8):
            b = (s >> (7 - i)) & 1
            for _ in range(half):
                clk(0, 0, b)
            r = (r << 1) | miso
            for _ in range(half):
                clk(0, 1, b)
        for _ in range(half):
            clk(0, 0, 1)
        for _ in range(2 * half):
            clk(1, 0, 1)
        got.append(r)
    return cap, got, dev


def test_spi_target_and_oracle():
    sends = [0x12, 0xF0, 0x0F]
    cap, got, dev = spi_controller(sends)
    assert bench.spi_oracle(cap, {}, cs="CS", sck="SCK", mosi="MOSI") == sends
    assert dev.got == sends
    assert got == [s ^ 0xA5 for s in sends]


def test_spi_oracle_checks_trailing_edges_and_period():
    cap, _, _ = spi_controller([0xA5])
    spi = {"cs": "CS", "sck": "SCK", "mosi": "MOSI", "half_period": "half"}
    assert bench.spi_oracle(cap, {"half": 4}, **spi) == [0xA5]
    with pytest.raises(AssertionError, match="half period"):
        bench.spi_oracle(cap, {"half": 5}, **spi)
    last_high = max(i for i, level in enumerate(cap["SCK"]) if level)
    cap["SCK"][last_high + 1:] = [1] * (len(cap["SCK"]) - last_high - 1)
    with pytest.raises(AssertionError, match="15 clock edges"):
        bench.spi_oracle(cap, {"half": 4}, **spi)


def test_i2c_target_and_oracle():
    """Bit-banged controller: write 0x50 [0x12], read 0x50 x2 (ACK, NACK), absent 0x51."""
    dev = bench.I2cTarget("SCL", "SDA", 0x50, reply=[0xC3, 0x5A], stretch=7)
    cap = {"SCL": [], "SDA": []}
    st = {"scl": 1, "sda": 1, "bus": (1, 1)}

    def clk(n=4):
        for _ in range(n):
            r = dev.step({"SCL": st["scl"], "SDA": st["sda"]})
            st["bus"] = (r["SCL"], r["SDA"])
            cap["SCL"].append(r["SCL"])
            cap["SDA"].append(r["SDA"])

    def scl_high():
        st["scl"] = 1
        clk(1)
        while not st["bus"][0]:          # clock stretching
            clk(1)
        clk()

    def start():
        st["sda"] = 1; clk(); scl_high(); st["sda"] = 0; clk(); st["scl"] = 0; clk()

    def stop():
        st["sda"] = 0; clk(); scl_high(); st["sda"] = 1; clk()

    def byte(v):                          # 8 bits + ACK slot (v bit 0 = ACK level we send)
        r = 0
        for i in range(9):
            st["sda"] = (v >> (8 - i)) & 1
            clk()
            scl_high()
            r = (r << 1) | st["bus"][1]
            st["scl"] = 0
            clk()
        return r
    start(); a = [byte(0xA0 << 1 | 1), byte(0x12 << 1 | 1)]
    start(); a += [byte(0xA1 << 1 | 1), byte(0xFF << 1 | 0), byte(0xFF << 1 | 1)]
    start(); a += [byte(0xA2 << 1 | 1)]
    stop()
    assert a == [0x140, 0x024, 0x142, 0x186, 0x0B5, 0x145]
    assert dev.got == [[0x50, 0, [0x12]], [0x50, 1, [0xC3, 0x5A]]]
    assert bench.i2c_oracle(cap, {}, scl="SCL", sda="SDA") == \
        [[0x50, 0, [0x12]], [0x50, 1, [0xC3, 0x5A]], [0x51, 0, []]]
