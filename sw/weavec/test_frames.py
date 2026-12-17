# SPDX-License-Identifier: Apache-2.0
"""Known-answer tests for the frames.py checksums and builder/decoder round trips."""
import bench
import frames as F


def test_crc_check_values():
    assert F.crc16_modbus(b"123456789") == 0x4B37          # CRC-16/MODBUS check value
    assert F.crc16_modbus([0x01, 0x03, 0x00, 0x00, 0x00, 0x01]) == 0x0A84
    assert F.crc8_dvb_s2(b"123456789") == 0xBC             # CRC-8/DVB-S2 check value


def test_lin_pid_table():
    # LIN 2.2A table 2.4 examples
    assert [F.lin_pid(i) for i in (0x00, 0x01, 0x10, 0x3C, 0x3D)] == [0x80, 0xC1, 0x50, 0x3C, 0x7D]
    assert F.lin_checksum([0x4A, 0x55, 0x93, 0xE5], 0x4A) == F.lin_checksum([0x4A, 0x4A, 0x55, 0x93, 0xE5])


def test_pack11_round_trip():
    ch = [(i * 137) % 2048 for i in range(16)]
    assert F.unpack11(F.pack11(ch)) == ch


def _line(tx, period, nbits=8, parity=0, stop=2):
    """Render TX items as an ideal UART line (for decoder round trips)."""
    s = [1] * (4 * period)
    for item in tx:
        if isinstance(item, F.Idle):
            s += [1] * int((1 + nbits + bool(parity) + stop / 2 + item.bits) * period)
            continue
        if isinstance(item, F.Raw):
            bits = [(item.word >> i) & 1 for i in range(1 + nbits + bool(parity) + stop // 2)]
        else:
            data = [(item >> i) & 1 for i in range(nbits)]
            p = [(sum(data) + (parity == 2)) % 2] if parity else []
            bits = [0] + data + p + [1] * (stop // 2)
        for b in bits:
            s += [b] * period
    return s + [1] * (40 * period)


def _round_trip(kind, spec, params):
    v = F.build({"kind": kind, **spec}, params)
    tx, line, msgs = v["tx"], v["line"], v["messages"]
    samples = _line(tx, params["period"], params["data_bits"], params["parity"], params["stop_half_bits"])
    got = bench.uart_oracle({"P": samples}, params, "P", check=kind)
    assert got == msgs
    assert [v for v in bench.uart_oracle({"P": samples}, params, "P", strict=False) if v != bench.ERR] == \
        [v for v in line]


P8N1 = {"period": 20, "data_bits": 8, "parity": 0, "stop_half_bits": 2}


def test_round_trips():
    _round_trip("midi", {"list": [[0x90, 60, 100], [0xF8], [0x90, 62, 64], [0xC0, 5],
                                  [0xF0, 1, 2, 0xF7]]}, P8N1)
    _round_trip("crsf", {"list": [{"rc": list(range(992, 1008))}, {"type": 0x14, "payload": [1] * 10}]}, P8N1)
    _round_trip("lin", {"list": [{"id": 0x10, "data": [1, 2, 3]}, {"id": 0x3C, "data": [9] * 8}]}, P8N1)
    _round_trip("modbus", {"list": [{"addr": 17, "fn": 3, "data": [0, 0x6B, 0, 3]}]},
                {**P8N1, "parity": 1})
    _round_trip("profibus", {"list": [{"sd": 1, "da": 2, "sa": 1, "fc": 0x49}, {"sd": "sc"},
                                      {"sd": 2, "da": 2, "sa": 1, "fc": 0x5D, "data": [1, 2, 3]}]},
                {**P8N1, "parity": 1})
    _round_trip("sbus", {"list": [{"ch": [1024] * 16, "flags": 3}]},
                {**P8N1, "parity": 1, "stop_half_bits": 4})
