# SPDX-License-Identifier: Apache-2.0
"""Async NRZ family: host frame builders and independent frame decoders.

A protocol's `test.frames` section lists messages in protocol terms (MIDI
messages, SBUS channel values, LIN frames, ...). build() turns them into
  tx:       host TX FIFO items: a byte (int), or Raw(word) for a raw 32-symbol
            word (BREAK fill, MARK fill, wake-up pulse)
  line:     what a UART receiver must report, in order: bytes, and BREAK for
            each contiguous all-low stretch that fills a frame
  messages: the messages again, normalised, for the decoder to match.
DECODERS[kind](frames, cap, params, opts) does the reverse from the captured
pin: it takes the UART frames found on the line (uart_frames in bench.py:
(start clock, value or BREAK)) and returns the messages, raising
AssertionError on any rule of the protocol that the line breaks (checksum,
CRC, timing gaps, framing bytes). The decoders are written from the specs
cited at each function and share no code with the builders except the
checksum primitives, which have their own known-answer tests
(sw/weavec/test_frames.py).
"""

from typing import NamedTuple


class Raw(NamedTuple):
    word: int


class Idle(NamedTuple):
    """Host pause: wait for the TX FIFO to drain, then `bits` more bit times
    after the frame in flight (silent intervals, RS-485 driver release)."""
    bits: float


BREAK = -1
MARK = Raw(0xFFFFFFFF)          # one frame time of idle (mark) on the line
SPACE = Raw(0x00000000)         # one frame time of break (space)


def frame_bits(params):
    """Bit times in one UART frame of this protocol (start + data + parity + stop)."""
    return 1 + params["data_bits"] + (params["parity"] != 0) + params["stop_half_bits"] / 2


def bit_clocks(params):
    return params["div"] / 256 if "div" in params else params["period"]


# ---------------------------------------------------------------- checksums
def crc16_modbus(data):
    """CRC-16/MODBUS: poly 0x8005 reflected (0xA001), init 0xFFFF (Modbus over
    serial line V1.02, section 6.2.2)."""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def crc8_dvb_s2(data):
    """CRC-8/DVB-S2: poly 0xD5, init 0, MSB first (CRSF frame CRC)."""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def lin_pid(frame_id):
    """Protected identifier (LIN 2.2A section 2.3.1.3): P0 = ID0^ID1^ID2^ID4,
    P1 = !(ID1^ID3^ID4^ID5)."""
    b = [(frame_id >> i) & 1 for i in range(6)]
    p0 = b[0] ^ b[1] ^ b[2] ^ b[4]
    p1 = 1 - (b[1] ^ b[3] ^ b[4] ^ b[5])
    return frame_id | p0 << 6 | p1 << 7


def lin_checksum(data, pid=None):
    """Inverted eight-bit sum with carry (LIN 2.2A section 2.3.1.5). Pass the PID
    for the enhanced checksum, None for the classic one."""
    s = 0
    for b in ([pid] if pid is not None else []) + list(data):
        s += b
        if s > 255:
            s -= 255
    return ~s & 0xFF


def iolink_ck6(octets):
    """IO-Link checksum (IO-Link Interface Spec v1.1.3, Annex A.1.6): XOR of the
    seed 0x52 and every octet (checksum bits zero), compressed to six bits."""
    x = 0x52
    for o in octets:
        x ^= o
    d = [(x >> i) & 1 for i in range(8)]
    return (d[7] ^ d[5] ^ d[3] ^ d[1]) << 5 | (d[6] ^ d[4] ^ d[2] ^ d[0]) << 4 | \
        (d[7] ^ d[6]) << 3 | (d[5] ^ d[4]) << 2 | (d[3] ^ d[2]) << 1 | (d[1] ^ d[0])


def sum8(data):
    return sum(data) & 0xFF


def pack11(channels):
    """16 x 11-bit channels, LSB first, into 22 bytes (SBUS and CRSF RC channels)."""
    v = 0
    for i, c in enumerate(channels):
        assert 0 <= c < 2048, "channel value must fit in 11 bits"
        v |= c << (11 * i)
    return list(v.to_bytes(22, "little"))


def unpack11(data):
    v = int.from_bytes(bytes(data), "little")
    return [(v >> (11 * i)) & 0x7FF for i in range(16)]


# ---------------------------------------------------------------- helpers
def _gap(fr, i, params):
    """Idle bit times between the end of frame i-1 and the start of frame i."""
    return (fr[i][0] - fr[i - 1][0]) / bit_clocks(params) - frame_bits(params)


def _split(fr, params, min_gap):
    """Split UART frames into groups separated by >= min_gap idle bit times."""
    groups = []
    for i, f in enumerate(fr):
        if not groups or _gap(fr, i, params) >= min_gap:
            groups.append([])
        groups[-1].append(f)
    return groups


def _values(group):
    return [v for _, v in group]


def _raw_lines(tx):
    """Expected receiver items for a TX item list: bytes as is, one BREAK per run
    of all-low words, nothing for mark words."""
    line, low = [], False
    for item in tx:
        if isinstance(item, Idle):
            continue
        if isinstance(item, Raw):
            if item.word == 0:
                if not low:
                    line.append(BREAK)
                low = True
            else:
                low = False
            continue
        low = False
        line.append(item)
    return line


# ---------------------------------------------------------------- MIDI 1.0
def _midi_len(status):
    """Data bytes after a status byte (MIDI 1.0 Detailed Specification 4.2, table I)."""
    hi = status & 0xF0
    if hi in (0xC0, 0xD0):
        return 1
    if hi < 0xF0:
        return 2
    return {0xF1: 1, 0xF2: 2, 0xF3: 1}.get(status, 0)


def build_midi(spec, params):
    tx, running = [], None
    for m in spec["list"]:
        st = m[0]
        if st >= 0xF8:                         # real time: no effect on running status
            tx.append(st)
            continue
        if spec.get("running_status", 1) and st < 0xF0 and st == running:
            tx += m[1:]
        else:
            tx += m
        running = st if st < 0xF0 else None
    return tx, [[*m] for m in spec["list"]]


def decode_midi(fr, cap, params, opts):
    out, running, cur, sysex = [], None, None, None
    for _, b in fr:
        assert b != BREAK, "MIDI: break on the line"
        if b >= 0xF8:
            out.append([b])
            continue
        if sysex is not None:
            sysex.append(b)
            if b == 0xF7:
                out.append(sysex)
                sysex = None
            continue
        if b == 0xF0:
            sysex = [b]
            continue
        if b & 0x80:
            running = b if b < 0xF0 else None
            cur = [b]
        else:
            assert running is not None or cur, f"MIDI: data byte {b:#x} without status"
            if cur is None:
                cur = [running]
            cur.append(b)
        if len(cur) == 1 + _midi_len(cur[0]):
            out.append(cur)
            cur = None
    assert cur is None and sysex is None, "MIDI: incomplete message at the end"
    return out


# ---------------------------------------------------------------- SBUS
def build_sbus(spec, params):
    tx, msgs = [], []
    for f in spec["list"]:
        ch, flags = list(f["ch"]), f.get("flags", 0)
        tx += [MARK] * spec.get("gap_words", 2)
        tx += [0x0F] + pack11(ch) + [flags, 0x00]
        msgs.append(ch + [flags])
    return tx, msgs


def decode_sbus(fr, cap, params, opts):
    """25-byte frames: 0x0F, 22 bytes of 16 x 11-bit channels, flags, 0x00 (inverted
    100 kbaud 8E2). Frames are separated by idle time."""
    out = []
    for g in _split(fr, params, opts.get("min_gap", 3)):
        v = _values(g)
        assert len(v) == 25, f"SBUS: frame of {len(v)} bytes"
        assert v[0] == 0x0F and v[24] == 0x00, f"SBUS: header {v[0]:#x} footer {v[24]:#x}"
        assert not v[23] & 0xF0, "SBUS: reserved flag bits set"
        out.append(unpack11(v[1:23]) + [v[23]])
    return out


# ---------------------------------------------------------------- CRSF
def build_crsf(spec, params):
    tx, msgs = [], []
    for f in spec["list"]:
        if "rc" in f:
            typ, payload = 0x16, pack11(f["rc"])
        else:
            typ, payload = f["type"], list(f["payload"])
        body = [typ] + payload
        tx += [MARK] + [f.get("addr", 0xC8), len(body) + 1] + body + [crc8_dvb_s2(body)]
        msgs.append([f.get("addr", 0xC8), typ] + (unpack11(payload) if typ == 0x16 else payload))
    return tx, msgs


def decode_crsf(fr, cap, params, opts):
    """[address][length][type][payload][CRC-8/DVB-S2 over type + payload], length =
    type + payload + CRC; at most 64 bytes per frame."""
    v, out, i = _values(fr), [], 0
    while i < len(v):
        addr, ln = v[i], v[i + 1]
        assert 2 <= ln <= 62, f"CRSF: length {ln}"
        body = v[i + 2:i + 1 + ln]
        crc = v[i + 1 + ln]
        assert crc == crc8_dvb_s2(body), f"CRSF: CRC {crc:#x}, expected {crc8_dvb_s2(body):#x}"
        typ, payload = body[0], body[1:]
        if typ == 0x16:
            assert len(payload) == 22, "CRSF: RC channels payload is 22 bytes"
            payload = unpack11(payload)
        out.append([addr, typ] + payload)
        i += 2 + ln
    return out


# ---------------------------------------------------------------- DMX512
def build_dmx(spec, params):
    tx, msgs = [], []
    for p in spec["list"]:
        tx += [SPACE] * p.get("break_words", 3) + [MARK] * p.get("mab_words", 1)
        slots = list(p["slots"]) if "slots" in p else \
            [(p["mul"] * i + p.get("add", 0)) & 0xFF for i in range(p["count"])]   # generated universe
        assert len(slots) <= 512, "DMX: at most 512 slots"
        tx += [p.get("start", 0)] + slots
        msgs.append([p.get("start", 0)] + slots)
    return tx, msgs


def decode_dmx(fr, cap, params, opts):
    """ANSI E1.11: BREAK >= 88 us, MARK after break >= 8 us, start code, slots
    (250 kbaud 8N2). The break and MAB are measured on the pin."""
    pin, out, cur = cap[opts["pin"]], [], None
    us = 60  # clocks per microsecond at the nominal 60 MHz core
    for start, v in fr:
        if v == BREAK:
            if cur is not None:
                out.append(cur)
            low = start
            while low < len(pin) and not pin[low]:
                low += 1
            high = low
            while high < len(pin) and pin[high]:
                high += 1
            assert low - start >= 88 * us, f"DMX: break {(low - start) / us:.1f} us < 88 us"
            assert high - low >= 8 * us, f"DMX: mark after break {(high - low) / us:.1f} us < 8 us"
            cur = []
        else:
            assert cur is not None, "DMX: slot before the first break"
            cur.append(v)
    if cur is not None:
        out.append(cur)
    return out


# ---------------------------------------------------------------- LIN 2.x
def build_lin(spec, params):
    tx, msgs = [], []
    for f in spec["list"]:
        pid = lin_pid(f["id"])
        data = list(f.get("data", []))
        # Break: one all-low frame (10 bits) plus the low bits of a second word
        # make break_bits dominant bits, then the delimiter (recessive).
        extra = f.get("break_bits", 13) - 10
        tx += [MARK, SPACE, Raw(0xFFFFFFFF << extra & 0xFFFFFFFF), 0x55, pid]
        if data:
            cs = lin_checksum(data, None if f["id"] >= 60 else pid)   # diagnostic IDs use the classic sum
            tx += data + [cs]
        msgs.append([f["id"]] + data)
    return tx, msgs


def decode_lin(fr, cap, params, opts):
    """Break (>= 13 dominant bits), sync 0x55, protected ID with parity, data,
    checksum (enhanced over PID + data, classic for IDs 60-61). LIN 2.2A 2.3."""
    pin, period, out, i = cap[opts["pin"]], bit_clocks(params), [], 0
    while i < len(fr):
        start, v = fr[i]
        assert v == BREAK, f"LIN: frame does not start with a break (got {v})"
        low = start
        while low < len(pin) and not pin[low]:
            low += 1
        assert (low - start) / period >= 13 - 0.5, f"LIN: break {(low - start) / period:.1f} bits"
        sync, pid = fr[i + 1][1], fr[i + 2][1]
        assert sync == 0x55, f"LIN: sync {sync:#x}"
        fid = pid & 0x3F
        assert lin_pid(fid) == pid, f"LIN: PID parity {pid:#x}"
        j = i + 3
        data = []
        while j < len(fr) and fr[j][1] != BREAK:
            data.append(fr[j][1])
            j += 1
        if data:
            *data, cs = data
            exp = lin_checksum(data, None if fid >= 60 else pid)
            assert cs == exp, f"LIN: checksum {cs:#x}, expected {exp:#x}"
        out.append([fid] + data)
        i = j
    return out


# ---------------------------------------------------------------- Modbus RTU
def build_modbus(spec, params):
    tx, msgs = [], []
    for m in spec["list"]:
        adu = [m["addr"], m["fn"]] + list(m.get("data", []))
        crc = crc16_modbus(adu)
        tx += [Idle(spec.get("gap_chars", 4) * frame_bits(params))] + adu + [crc & 0xFF, crc >> 8]
        msgs.append(adu)
    tx += [Idle(frame_bits(params))]
    return tx, msgs


def decode_modbus(fr, cap, params, opts):
    """RTU framing (Modbus over serial line V1.02, 2.5.1.1): frames separated by
    >= 3.5 character times of silence, at most 1.5 character times between the
    characters of a frame, CRC-16 low byte first."""
    char = frame_bits(params)
    out = []
    for g in _split(fr, params, 3.5 * char):
        for i in range(1, len(g)):
            assert _gap(g, i, params) <= 1.5 * char, "Modbus: gap > 1.5 characters inside a frame"
        v = _values(g)
        assert len(v) >= 4, f"Modbus: frame of {len(v)} bytes"
        crc = v[-2] | v[-1] << 8
        assert crc == crc16_modbus(v[:-2]), f"Modbus: CRC {crc:#06x}"
        out.append(v[:-2])
    if opts.get("de"):
        _check_de(fr, cap, params, opts)
    return out


def _check_de(fr, cap, params, opts):
    """RS-485 driver enable: high through every character, low again between frames."""
    de, period = cap[opts["de"]], bit_clocks(params)
    for start, _ in fr:
        end = int(start + frame_bits(params) * period)
        assert all(de[max(0, start - 1):end]), f"DE low during the character at clock {start}"
    gaps = [i for i in range(1, len(fr)) if _gap(fr, i, params) >= 3.5 * frame_bits(params)]
    for i in gaps:
        a = int(fr[i - 1][0] + frame_bits(params) * period)
        assert not all(de[a:fr[i][0]]), f"DE never released between frames (clock {a})"


# ---------------------------------------------------------------- PROFIBUS DP FDL
def build_profibus(spec, params):
    tx, msgs = [], []
    for t in spec["list"]:
        sd = t["sd"]
        tx += [Idle(spec.get("syn_bits", 36))]            # >= 33 bit times idle (SYN)
        if sd == "sc":
            tx += [0xE5]
            msgs.append(["sc"])
            continue
        da, sa = t["da"], t["sa"]
        if sd == 4:
            tx += [0xDC, da, sa]
            msgs.append([4, da, sa])
            continue
        fc, data = t["fc"], list(t.get("data", []))
        body = [da, sa, fc] + data
        if sd == 1:
            tx += [0x10] + body + [sum8(body), 0x16]
        elif sd == 3:
            assert len(data) == 8, "SD3 telegrams carry 8 data bytes"
            tx += [0xA2] + body + [sum8(body), 0x16]
        else:
            le = len(body)
            tx += [0x68, le, le, 0x68] + body + [sum8(body), 0x16]
        msgs.append([sd, da, sa, fc] + data)
    tx += [Idle(11)]
    return tx, msgs


def decode_profibus(fr, cap, params, opts):
    """FDL telegrams (IEC 61158-4-3 / EN 50170): SD1 0x10, SD2 0x68 LE LEr 0x68,
    SD3 0xA2, SD4 0xDC, SC 0xE5; FCS = sum of DA..DU mod 256; ED 0x16; every
    request telegram follows >= 33 bit times of idle (SYN)."""
    out = []
    groups = _split(fr, params, 33)
    for gi, g in enumerate(groups):
        v = _values(g)
        sd = v[0]
        if sd == 0xE5:
            assert len(v) == 1, "PROFIBUS: SC followed by more characters"
            out.append(["sc"])
            continue
        if sd == 0xDC:
            assert len(v) == 3, "PROFIBUS: SD4 is three characters"
            out.append([4, v[1], v[2]])
            continue
        if sd == 0x10:
            body, rest, kind = v[1:4], v[4:], 1
        elif sd == 0xA2:
            body, rest, kind = v[1:12], v[12:], 3
        elif sd == 0x68:
            le = v[1]
            assert v[2] == le and v[3] == 0x68, "PROFIBUS: SD2 header"
            assert 4 <= le <= 249, f"PROFIBUS: LE {le}"
            body, rest, kind = v[4:4 + le], v[4 + le:], 2
        else:
            raise AssertionError(f"PROFIBUS: start delimiter {sd:#x}")
        assert rest == [sum8(body), 0x16], f"PROFIBUS: FCS/ED {rest}, expected [{sum8(body)}, 22]"
        out.append([kind] + body)
    if opts.get("de"):
        _check_de(fr, cap, params, {**opts})
    return out


# ---------------------------------------------------------------- IO-Link
def build_iolink(spec, params):
    """Master side of the M-sequences: wake-up request, then TYPE_0 (MC + CKT)
    or TYPE_1_2 messages (MC + CKT + 2 octets on writes)."""
    tx, msgs = [], []
    for m in spec["list"]:
        if m == "wurq":
            # 80 us low at COM2: about three bit times; the rest of the word idles.
            tx += [MARK, Raw(0xFFFFFFF8), MARK, MARK, MARK, MARK]
            msgs.append(["wurq"])
            continue
        mtype, mc, od = m.get("type", 0), m["mc"], list(m.get("od", []))
        ckt = mtype << 6
        ckt |= iolink_ck6([mc, ckt] + od)
        tx += [mc, ckt] + od + [MARK, MARK]
        msgs.append([mtype, mc] + od)
    return tx, msgs


def decode_iolink(fr, cap, params, opts):
    """Wake-up request: the master drives the line for 75-85 us (IO-Link v1.1.3
    5.3.3.3, T_WU). M-sequence: MC, CKT = {M-sequence type[7:6], checksum[5:0]},
    then the octets of the type; checksum per Annex A.1.6."""
    pin, out, i = cap[opts["pin"]], [], 0
    us = 60
    while i < len(fr):
        start, v = fr[i]
        low = start
        while low < len(pin) and not pin[low]:
            low += 1
        width = (low - start) / us
        if 70 <= width <= 90:                          # a wake-up pulse, not a character
            assert 75 <= width <= 85, f"IO-Link: wake-up pulse {width:.1f} us"
            out.append(["wurq"])
            i += 1
            continue
        g = [fr[i]]
        while i + len(g) < len(fr) and _gap(fr, i + len(g), params) < 4:
            g.append(fr[i + len(g)])
        v = _values(g)
        mc, ckt, od = v[0], v[1], v[2:]
        ck = iolink_ck6([mc, ckt & 0xC0] + od)
        assert ckt & 0x3F == ck, f"IO-Link: CKT checksum {ckt & 0x3F:#x}, expected {ck:#x}"
        out.append([ckt >> 6, mc] + od)
        i += len(g)
    return out


# ---------------------------------------------------------------- single-wire targets
# UPDI (Microchip AVR UPDI, e.g. ATtiny816 datasheet section 33): 8E2 half duplex
# on one open-drain pin. Every instruction starts with SYNCH 0x55. LDCS 0x80|a
# returns control/status register a after the guard time; STCS 0xC0|a takes one
# data byte. A break (>= 12 low bits) resets the UPDI. The programmer reads back
# its own characters (echo) and the target's reply.
def build_updi(spec, params):
    guard = spec.get("guard_bits", 2)
    tx, line, dev, msgs = [], [], [], []
    for op in spec["list"]:
        if op == "break":
            tx += [SPACE, MARK]
            line.append(BREAK)
            dev.append(BREAK)
            msgs.append(["break"])
        elif "ldcs" in op:
            a = op["ldcs"]
            tx += [0x55, 0x80 | a, Idle(guard + frame_bits(params) + 2)]
            line += [0x55, 0x80 | a, op["value"]]
            dev += [0x55, 0x80 | a]
            msgs.append(["ldcs", a, op["value"]])
        else:
            a, v = op["stcs"]
            tx += [0x55, 0xC0 | a, v]
            line += [0x55, 0xC0 | a, v]
            dev += [0x55, 0xC0 | a, v]
            msgs.append(["stcs", a, v])
    tx += [Idle(4)]
    return {"tx": tx, "line": line, "messages": msgs, "device": dev}


def decode_updi(fr, cap, params, opts):
    """Bus view (both directions): break, SYNCH 0x55, LDCS + reply or STCS + data."""
    v, out, i = _values(fr), [], 0
    while i < len(v):
        if v[i] == BREAK:
            out.append(["break"])
            i += 1
            continue
        assert v[i] == 0x55, f"UPDI: expected SYNCH, got {v[i]:#x}"
        op = v[i + 1]
        if op & 0xF0 == 0x80:
            out.append(["ldcs", op & 0x0F, v[i + 2]])
        elif op & 0xF0 == 0xC0:
            out.append(["stcs", op & 0x0F, v[i + 2]])
        else:
            raise AssertionError(f"UPDI: unsupported opcode {op:#x}")
        i += 3
    return out


class UpdiTarget:
    """Control/status space of a UPDI target: LDCS reads, STCS writes."""

    def __init__(self, regs):
        self.cs = dict(enumerate(regs))
        self.pending = None

    def rx(self, b):
        if b == BREAK:
            self.pending = None
            return []
        if self.pending is not None:
            self.cs[self.pending] = b
            self.pending = None
            return []
        if b == 0x55:
            return []
        if b & 0xF0 == 0x80:
            return [self.cs.get(b & 0x0F, 0)]
        if b & 0xF0 == 0xC0:
            self.pending = b & 0x0F
        return []


# debugWIRE (AVR on-chip debug over /RESET; no public specification, behaviour as
# documented by the open-source dwire tools): 8N1 at f_cpu/128, open drain. A
# break makes the target answer 0x55; 0xF3 returns the device signature (two
# bytes), 0xF0 the program counter (two bytes).
def build_dwire(spec, params):
    tx, line, dev, msgs = [], [], [], []
    wait = Idle(spec.get("guard_bits", 1) + 3 * frame_bits(params))
    for op in spec["list"]:
        if op == "break":
            tx += [SPACE, SPACE, MARK, wait]
            line += [BREAK, 0x55]
            dev.append(BREAK)
            msgs.append(["break", 0x55])
        else:
            c, reply = op["cmd"], list(op.get("reply", []))
            tx += [c, wait] if reply else [c]
            line += [c] + reply
            dev.append(c)
            msgs.append([c] + reply)
    tx += [Idle(4)]
    return {"tx": tx, "line": line, "messages": msgs, "device": dev}


def decode_dwire(fr, cap, params, opts):
    lengths = {0xF3: 2, 0xF0: 2}
    v, out, i = _values(fr), [], 0
    while i < len(v):
        if v[i] == BREAK:
            assert i + 1 < len(v) and v[i + 1] == 0x55, "debugWIRE: no 0x55 after break"
            out.append(["break", 0x55])
            i += 2
            continue
        n = lengths.get(v[i], 0)
        out.append(v[i:i + 1 + n])
        i += 1 + n
    return out


class DwireTarget:
    def __init__(self, signature, pc=0):
        self.sig, self.pc = signature, pc

    def rx(self, b):
        if b == BREAK:
            return [0x55]
        if b == 0xF3:
            return [self.sig >> 8, self.sig & 0xFF]
        if b == 0xF0:
            return [self.pc >> 8, self.pc & 0xFF]
        return []


TARGETS = {"updi": lambda spec: UpdiTarget(spec.get("regs", [])),
           "dwire": lambda spec: DwireTarget(spec["signature"], spec.get("pc", 0))}


BUILDERS = {"midi": build_midi, "sbus": build_sbus, "crsf": build_crsf, "dmx": build_dmx,
            "lin": build_lin, "modbus": build_modbus, "profibus": build_profibus,
            "iolink": build_iolink, "updi": build_updi, "dwire": build_dwire}
DECODERS = {"midi": decode_midi, "sbus": decode_sbus, "crsf": decode_crsf, "dmx": decode_dmx,
            "lin": decode_lin, "modbus": decode_modbus, "profibus": decode_profibus,
            "iolink": decode_iolink, "updi": decode_updi, "dwire": decode_dwire}


def build_iso7816_t0(spec, params):
    header = list(spec["header"])
    assert len(header) == 5, "T=0 command header must have five bytes"
    # Allow cold reset and the two-byte ATR to finish before issuing the command.
    return {"tx": [Idle(20), *header], "line": header, "messages": header, "device": header}


class T0Character(NamedTuple):
    start: int
    byte: int
    parity_ok: bool
    error: bool


def iso7816_t0_capture(cap, period):
    """ISO/IEC 7816-3:2006 §§6.2.2, 7.2-7.3, 8.1, 10.2, default direct convention."""
    clk, rst, io = (cap[name] for name in ("CLK", "RST", "IO"))
    edges = [i for i in range(1, len(clk)) if clk[i] != clk[i - 1]]
    card_clock = period // 372
    assert len(edges) > 800 and all(2 * (b - a) == card_clock for a, b in zip(edges, edges[1:])), \
        "T=0: card CLK did not run continuously at a 50% duty cycle"
    release = rst.index(1)
    assert release - edges[0] >= 400 * card_clock and all(rst[release:]), "T=0: invalid cold reset"
    chars = []
    i = release + 1
    while i < len(io):
        if io[i] or not io[i - 1]:
            i += 1
            continue
        assert i + 13 * period <= len(io), "T=0: truncated character capture"
        if chars:
            previous = chars[-1]
            minimum = 13 if previous.error else 12
            assert i - previous.start >= minimum * period, "T=0: insufficient guard or retry delay"
        else:
            assert 400 * card_clock <= i - release <= 40_000 * card_clock, "T=0: ATR outside reset window"
        moments = [io[i + (2 * j + 1) * period // 2] for j in range(10)]
        assert moments[0] == 0, "T=0: short start bit"
        for edge in range(i + 1, i + 51 * period // 5):
            if io[edge] != io[edge - 1]:
                skew = (edge - i) % period
                assert 5 * min(skew, period - skew) <= period, "T=0: off-grid character transition"
        byte = sum(bit << j for j, bit in enumerate(moments[1:9]))
        parity_ok = sum(moments[1:]) % 2 == 0
        error = io[i + 11 * period] == 0
        guard = i + 51 * period // 5 + 1
        if error:
            start = io.index(0, guard, i + 11 * period + 1)
            end = io.index(1, start, i + 13 * period)
            assert 103 * period <= 10 * (start - i) <= 107 * period, "T=0: misplaced error signal"
            assert period <= end - start <= 2 * period, "T=0: invalid error signal width"
            assert all(io[end:i + 13 * period]), "T=0: extra pulse in error guard time"
        else:
            assert all(io[guard:i + 12 * period]), "T=0: line low in a clean guard interval"
        assert parity_ok or error, "T=0: receiver missed a parity error"
        if chars and chars[-1].error:
            assert byte == chars[-1].byte, "T=0: sender did not repeat the rejected character"
        chars.append(T0Character(i, byte, parity_ok, error))
        i += (13 if error else 12) * period
    assert len(chars) >= 2 and chars[0].byte == 0x3B and chars[1].byte == 0, "T=0: invalid direct, minimal ATR"
    assert not chars[-1].error, "T=0: missing repeat at end of capture"
    return chars


BUILDERS["iso7816_t0"] = build_iso7816_t0


def build(spec, params):
    """{tx, line, messages, device} for a test.frames section; device = what a
    bench target must receive (None: no device)."""
    r = BUILDERS[spec["kind"]](spec, params)
    if isinstance(r, dict):
        return r
    tx, msgs = r
    return {"tx": tx, "line": _raw_lines(tx), "messages": msgs, "device": None}


def microwire_memory(address):
    """Deterministic EEPROM contents, including different adjacent bytes."""
    return (0xB6 ^ (address * 0x39) ^ (address >> 3)) & 0xFF


def build_microwire(spec, params):
    address_bits = params["addr_bits"]
    top = (1 << address_bits) - 1
    addresses = [0x25, top]
    received, annotations = [], []
    for address in addresses:
        word = (microwire_memory(address) << 8) | microwire_memory((address + 1) & top)
        received.append(word)
        command = "10" + f"{address:0{address_bits}b}" + "0" * 16
        response = "1" * (address_bits + 1) + "0" + f"{word:016b}"
        annotations.append(["Start bit"] + [line for d, q in zip(command, response)
                                            for line in (f"SI bit: {d}", f"SO bit: {q}")])
    return {"tx": addresses, "line": received, "messages": annotations, "device": addresses}


BUILDERS["microwire"] = build_microwire


def i2c_target_transfers(address):
    """Unmatched probe, write, then read across a repeated START."""
    return [((address ^ 1) << 1, [], True), (address << 1, [0x12, 0xA5], False),
            ((address << 1) | 1, [0, 0], True)]


def build_i2c_target(spec, params):
    address = params["addr"]
    probe, write, read = i2c_target_transfers(address)
    reply = spec["reply"]
    lines = [[probe[0] >> 1, 0, []], [address, 0, write[1]], [address, 1, reply]]
    messages = [
        ["Start", f"Address write: {probe[0] >> 1:02X}", "NACK", "Stop"],
        ["Start", f"Address write: {address:02X}", "ACK"],
        [text for byte in write[1] for text in (f"Data write: {byte:02X}", "ACK")],
        ["Start repeat", f"Address read: {address:02X}", "ACK",
         f"Data read: {reply[0]:02X}", "ACK", f"Data read: {reply[1]:02X}", "NACK", "Stop"],
    ]
    device = [[probe[0], 1, False], [write[0], 0, True]]
    device.extend([byte, 0, True] for byte in write[1])
    device += [[read[0], 0, True], [reply[0], 0, False], [reply[1], 1, False]]
    return {"tx": reply, "line": lines, "messages": messages, "device": device}


BUILDERS["i2c_target"] = build_i2c_target


def i2s_tx_words(words):
    """Transfer words with WS marking the preceding audio word's LSB."""
    previous = 0
    for word in [*words, 0]:
        yield (previous & 1) << 31 | word >> 1
        previous = word


def build_i2s(spec, params):
    words = spec["words"]
    return {"tx": list(i2s_tx_words(words)), "line": words, "messages": [],
            "device": words}


def build_i2s_target(spec, params):
    return {"tx": spec["words"], "line": spec["words"], "messages": [], "device": []}


BUILDERS.update(i2s=build_i2s, i2s_target=build_i2s_target)


JTAG_IDCODE = 0x13631093


def build_jtag(spec, params):
    """Host TAP walk and expected fixture replies for IDCODE and BYPASS."""
    wire = []

    def path(*tms):
        wire.extend((mode, 0, 0) for mode in tms)

    def scan(value, result, bits):
        wire.extend((int(i == bits - 1), (value >> i) & 1, (result >> i) & 1)
                    for i in range(bits))
        path(1, 0)  # Update-DR/IR, Run-Test/Idle

    path(1, 1, 1, 1, 1, 0)
    path(1, 0, 0)
    scan(0, JTAG_IDCODE, 32)
    path(1, 1, 0, 0)
    scan(0xF, 0x1, 4)
    path(1, 0, 0)
    scan(0x1, 0x2, 2)
    path(*([0] * (-len(wire) % 8)))

    tx, rx = [], []
    for i in range(0, len(wire), 8):
        group = wire[i:i + 8]
        tx.append(sum((tms | (tdi << 1)) << (2 * j)
                      for j, (tms, tdi, _) in enumerate(group)))
        rx.append(sum(tdo << j for j, (_, _, tdo) in enumerate(group)))
    scans = [["DR", 32, 0, JTAG_IDCODE], ["IR", 4, 0xF, 0x1], ["DR", 2, 0x1, 0x2]]
    return {"tx": tx, "line": rx, "messages": scans, "device": scans}


BUILDERS["jtag"] = build_jtag


SWD_DPIDR = 0x2BA01477


def swd_read_request(ap, addr):
    fields = ap | 2 | addr
    return 0x81 | (fields << 1) | ((fields.bit_count() & 1) << 5)


def build_swd(spec, params):
    reset = [(16 << 16) | 0xFFFF] * 4
    tx = reset + [(16 << 16) | 0xE79E] + reset + [8 << 16]
    tx += [swd_read_request(0, 0), swd_read_request(1, 0), swd_read_request(1, 0)]
    data = int(f"{SWD_DPIDR:032b}"[::-1], 2)
    status = 8 | (SWD_DPIDR.bit_count() & 1)
    messages = [[0, 0, 1, SWD_DPIDR], [1, 0, 2, None], [1, 0, 4, None]]
    return {"tx": tx, "line": [status, data, 4, 2], "messages": messages,
            "device": [[0, 0], [1, 0], [1, 0]]}


BUILDERS["swd"] = build_swd


def build_tdm(spec, params):
    channels = params["channels"]
    samples = [[(0x81238531 ^ (frame << 28) ^ (slot * 0x1234567)) if slot % 3 != 1 else 0
                for slot in range(channels)] for frame in range(2)]
    words = [word for frame in samples for word in frame]
    annotations = [[f"Channel {i}: {word:08x}" for i, word in enumerate(frame, 1)] for frame in samples]
    return {"tx": list(i2s_tx_words(words)), "line": words, "messages": annotations, "device": words}


BUILDERS["tdm"] = build_tdm


PDM_MIC_WORDS = [0xACE82110, 0xDF3DBF0D]


def build_pdm(spec, params):
    words = [0x81000200, 0xFEFBDFF7]
    return {"tx": words, "line": PDM_MIC_WORDS,
            "messages": [words, PDM_MIC_WORDS], "device": words}


BUILDERS["pdm"] = build_pdm
# Bosch CAN Specification 2.0, Part B, sections 3.2.1 and 5.
def can_bits(identifier, extended, payload):
    def field(value, width):
        return [int(bit) for bit in f"{value:0{width}b}"]

    if extended:
        header = field(identifier >> 18, 11) + [1, 1] + field(identifier & 0x3FFFF, 18) + [0, 0, 0]
    else:
        header = field(identifier, 11) + [0, 0, 0]
    data = [bit for octet in payload for bit in field(octet, 8)]
    return [0] + header + field(len(payload), 4) + data


def can_crc15(bits):
    # Polynomial long division of the unstuffed frame followed by 15 zeros.
    value = int("".join(map(str, bits)), 2) << 15
    divisor = 0xC599
    while value.bit_length() >= divisor.bit_length():
        value ^= divisor << (value.bit_length() - divisor.bit_length())
    return [int(bit) for bit in f"{value:015b}"]


def can_wire_frame(message):
    data = can_bits(*message)
    result = []
    for bit in data + can_crc15(data):
        result.append(bit)
        if len(result) >= 5 and result[-5:] == [bit] * 5:
            result.append(1 - bit)
    return result + [1] * 13


def can_test_messages():
    # The final comparison differs inside the base identifier. The winning
    # extended identifier and payload cannot be reconstructed from the TX word.
    return [(0x301, False, [0x00]), (0x1C00023F, True, [0xFF, 0xF8]),
            (0x601, False, [0xAA])], (0x04200001, True, [0xF0])


def build_can(spec, params):
    sent, contender = can_test_messages()
    if spec.get("single_frame"):
        sent = sent[:1]
    tx = []
    for message in sent:
        bits = can_bits(*message)
        for pos in range(0, len(bits), 16):
            chunk = bits[pos:pos + 16]
            word = int("".join(map(str, chunk)), 2) << (32 - len(chunk))
            tx.append(Raw(word | len(chunk) | (32 if pos + 16 >= len(bits) else 0)))
    messages = sent if spec.get("single_frame") else sent[:2] + [contender]
    received = [item for identifier, _, data in messages
                for item in (identifier, int.from_bytes(bytes(data), "big"))]
    return {"tx": tx, "line": received, "messages": messages, "device": messages}


BUILDERS["can"] = build_can
# RFC 1662 sections 5.1?5.5 and Appendix C.2.
HDLC_FLAG = [0, 1, 1, 1, 1, 1, 1, 0]


def hdlc_fcs16(octets):
    fcs = 0xFFFF
    for octet in octets:
        fcs ^= octet
        for _ in range(8):
            fcs = (fcs >> 1) ^ (0x8408 if fcs & 1 else 0)
    return fcs ^ 0xFFFF


def hdlc_lsb_bits(octets):
    return [(octet >> index) & 1 for octet in octets for index in range(8)]


def hdlc_body(payload, corrupt=False):
    fcs = hdlc_fcs16(payload) ^ int(corrupt)
    bits = hdlc_lsb_bits([*payload, fcs & 255, fcs >> 8])
    stuffed, ones = [], 0
    for bit in bits:
        stuffed.append(bit)
        ones = ones + 1 if bit else 0
        if ones == 5:
            stuffed.append(0)
            ones = 0
    return stuffed


def hdlc_vectors():
    return [(0xFF, 0x7E), (0x01, 0x00), (0xF8, 0x7F)]


def build_hdlc(spec, params):
    outbound = hdlc_vectors()[:2]
    tx = []
    for value in outbound:
        bits = "".join(map(str, hdlc_lsb_bits(value)))
        tx.append(Raw(int(bits, 2) << 16))
    tx.insert(1, Raw(1))           # command to send an abort
    received = [int.from_bytes(bytes(value), "big") for value in hdlc_vectors()]
    messages = [list(value) for value in outbound]
    return {"tx": tx, "line": received, "messages": messages, "device": messages}


BUILDERS["hdlc"] = build_hdlc


def build_hdlc_single(spec, params):
    """Transmit one two-octet HDLC frame before returning to idle flags."""
    payload = spec["payload"]
    if len(payload) != 2 or any(not 0 <= octet < 256 for octet in payload):
        raise ValueError("HDLC fixture needs two payload octets")
    bits = "".join(map(str, hdlc_lsb_bits(payload)))
    return {"tx": [Raw(int(bits, 2) << 16)], "line": [], "messages": [payload], "device": None}


BUILDERS["hdlc_single"] = build_hdlc_single


def build_usb_pd_bmc(spec, params):
    from zlib import crc32

    tx, line = [], []
    for header, *objects in spec["list"]:
        assert (header >> 12) & 7 == len(objects), "PD header object count"
        body = header.to_bytes(2, "little") + b"".join(d.to_bytes(4, "little") for d in objects)
        data = body + crc32(body).to_bytes(4, "little")
        nibbles = [n for byte in data for n in (byte & 15, byte >> 4)]
        tokens = [16, 16, 16, 17] + nibbles + [21, 31]
        for i in range(0, len(tokens), 6):
            tx.append((1 << 30) | sum(n << (5 * j) for j, n in enumerate(tokens[i:i+6])))
        codes = [30, 9, 20, 21, 10, 11, 14, 15, 18, 19, 22, 23, 26, 27, 28, 29]
        wire = [0b11000, 0b11000, 0b11000, 0b10001] + [codes[n] for n in nibbles] + [0b01101]
        for i in range(0, len(wire), 3):
            chunk = wire[i:i+3]
            line.append(sum(n << (5 * j) for j, n in enumerate(reversed(chunk))))
    return {"tx": tx, "line": line, "messages": spec["list"], "device": None}


BUILDERS["usb_pd_bmc"] = build_usb_pd_bmc


def build_spdif(spec, params):
    import weave_cfg as cfg

    # IEC 60958-1 ?4. The preamble transitions are relative to the previous
    # line level. All three share the first four transitions (0x9).
    patterns = {"B": 0x39, "M": 0xC9, "W": 0x69}
    addr = params["vpat_byte"]
    assert addr == (cfg.field("pool", "bp_vpat")[0] + 7) // 8
    subframes = []
    for frame in range(193):    # two block starts with a full block between them
        for channel in range(2):
            sample = (frame * 0x1297A + 0x6B31D9 * channel) & 0xFFFFFF
            flags = (frame >> 1 ^ channel * 5) & 7
            payload = sample | (flags << 24)
            payload |= (payload.bit_count() % 2) << 27
            preamble = "W" if channel else "M" if frame % 192 else "B"
            subframes.append((preamble, payload))

    following = subframes[1:] + [("M", 0)]  # trailing transition closes last parity bit
    tx = []
    for (_, payload), (next_preamble, _) in zip(subframes, following):
        packed = cfg.pack("pool", bp_vpat=patterns[next_preamble])
        assert packed[addr] < 16, "S/PDIF FIFO reserves four bits for next pattern"
        tx.append(payload | packed[addr] << 28)
    return {"tx": tx, "line": [], "messages": [list(s) for s in subframes], "device": None}


BUILDERS["spdif"] = build_spdif


def build_spdif_burst(spec, params):
    """One stereo pair, followed by the next subframe's closing transition."""
    vectors = build_spdif(spec, params)
    return {**vectors, "tx": vectors["tx"][:2], "messages": vectors["messages"][:2]}


BUILDERS["spdif_burst"] = build_spdif_burst


def build_arinc429(spec, params):
    tx, valid, messages = [], [], []
    for index, data in enumerate(spec["list"]):
        assert 0 <= data < 1 << 31, "ARINC data must exclude the parity bit"
        label = int(f"{data & 255:08b}"[::-1], 2)
        parity = 1 ^ (data.bit_count() & 1)
        # Include a bad word between good words to test rejection and re-arm.
        parity_ok = index != 1
        word = (data & ~255) | label | ((parity ^ (not parity_ok)) << 31)
        tx.append(word)
        if parity_ok:
            valid.append(word)
        messages.append([data, int(parity_ok)])
    return {"tx": tx, "line": valid, "messages": messages, "device": None}


BUILDERS["arinc429"] = build_arinc429
def crc8_maxim(data):
    """DS18B20 ROM CRC, x^8 + x^5 + x^4 + 1, LSB first and zero seed."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8C if crc & 1 else 0)
    return crc



def sent_crc4(data, legacy=False):
    """SAE J2716 5.4.2 polynomial division with seed 5."""
    crc = 5
    for nibble in [*data, *([] if legacy else [0])]:
        crc = (crc << 4) | nibble
        for shift in range(3, -1, -1):
            if crc & (0x10 << shift):
                crc ^= 0x1D << shift
    return crc


def build_sent(spec, params):
    words, payloads = [], []
    for status, *data in spec["list"]:
        if len(data) != 6 or any(not 0 <= n <= 15 for n in [status, *data]):
            raise ValueError("SENT fast frame needs a status nibble and six data nibbles")
        payload = sum(n << (4 * i) for i, n in enumerate(reversed([status, *data])))
        payloads.append(payload)
        words.append((payload << 4) | sent_crc4(data, legacy=params["legacy"]))
    return {"tx": words, "line": payloads, "messages": spec["list"], "device": None}


BUILDERS["sent"] = build_sent


def build_rc_ppm(spec, params):
    channels = []
    for frame in spec["list"]:
        if len(frame) != 8 or any(n < 1000 or n > 2000 or n % 10 for n in frame):
            raise ValueError("CPPM needs eight channel intervals of 1000..2000 us in 10 us steps")
        channels.extend(frame)
    return {"tx": channels, "line": channels, "messages": spec["list"], "device": None}


BUILDERS["rc_ppm"] = build_rc_ppm


def dshot_packet(throttle, telemetry):
    if not 0 <= throttle <= 2047 or telemetry not in (0, 1):
        raise ValueError("DShot command needs an 11-bit value and a one-bit telemetry request")
    payload = throttle * 2 + telemetry
    check = (payload ^ (payload >> 4) ^ (payload >> 8)) & 15
    return (payload << 4) | check


def build_dshot(spec, params):
    words = [dshot_packet(throttle, telemetry) for throttle, telemetry in spec["list"]]
    return {"tx": words, "line": [word >> 4 for word in words], "messages": spec["list"], "device": None}


BUILDERS["dshot"] = build_dshot



def usb_crc5(token):
    """USB 1.1 section 8.3.5.1, reflected x^5 + x^2 + 1."""
    remainder = 0x1F
    for index in range(11):
        feedback = (token >> index ^ remainder) & 1
        remainder >>= 1
        if feedback:
            remainder ^= 0x14
    return remainder ^ 0x1F


def usb_token(pid, address, endpoint, corrupt=False):
    token = address | endpoint << 7
    check = usb_crc5(token) ^ int(corrupt)
    return bytes((pid,)) + (token | check << 11).to_bytes(2, "little")


def usb_ls_symbols(packet):
    """USB 1.1 sections 7.1.7, 7.1.8 and 8.2: J=2, K=1, SE0=0."""
    if not packet:
        return [0, 0, 2]
    symbols = []
    line, ones = 2, 0
    for value in b"\x80" + packet:
        for index in range(8):
            bit = (value >> index) & 1
            if not bit:
                line ^= 3
            symbols.append(line)
            ones = ones + 1 if bit else 0
            if ones == 6:
                line ^= 3
                symbols.append(line)
                ones = 0
    return symbols + [0, 0, 2]


def usb_ls_decode(levels, period):
    """Decode pin samples to (SOP, SE0-to-J, packet) using USB 1.1 sections 7?8."""
    start = 0
    while start < len(levels):
        while start < len(levels) and levels[start] == 2:
            start += 1
        if start == len(levels):
            break
        sample = start + period // 2
        packet = bytearray()
        if levels[start] == 1:
            prior, ones, bits = 2, 0, []
            while sample < len(levels) and levels[sample]:
                level = levels[sample]
                assert level in (1, 2), "USB illegal SE1 state"
                bit = int(level == prior)
                prior = level
                if ones == 6:
                    assert bit == 0, "USB missing stuffed zero"
                    ones = 0
                else:
                    bits.append(bit)
                    ones = ones + 1 if bit else 0
                sample += period
            assert ones != 6, "USB missing final stuffed zero"
            assert len(bits) % 8 == 0, "USB packet ends mid-byte"
            packet.extend(sum(bit << i for i, bit in enumerate(bits[j:j+8]))
                          for j in range(0, len(bits), 8))
            assert packet and packet.pop(0) == 0x80, "USB SYNC mismatch"
        else:
            assert levels[start] == 0, "USB invalid start state"
        assert sample + 2 * period < len(levels), "USB incomplete EOP"
        assert levels[sample:sample + period + 1] == [0] * (period + 1), "USB SE0 interrupted"
        end = sample + period
        while end < len(levels) and levels[end] == 0:
            end += 1
        first_se0 = sample
        while first_se0 > start and levels[first_se0 - 1] == 0:
            first_se0 -= 1
        assert abs(end - first_se0 - 2 * period) <= 2, "USB SE0 width"
        assert levels[end:end + period] == [2] * period, "USB EOP missing J"
        yield start, end, bytes(packet)
        start = end + period



def ethernet_mac_body(frame):
    """IEEE 802.3 clause 3.2: validate the minimum frame length and FCS."""
    from binascii import crc32

    assert 64 <= len(frame) <= 1518, "Ethernet MAC frame length outside 64..1518"
    body, fcs = frame[:-4], frame[-4:]
    assert int.from_bytes(fcs, "little") == crc32(body), "Ethernet FCS mismatch"
    return body


def ethernet_manchester_frame(positive, negative, half, octets):
    """IEEE 802.3 clause 14 differential Manchester signal, 1 is low-to-high."""
    assert all(p != n for p, n in zip(positive, negative)), "Ethernet differential pair mismatch"
    start = next((i for i in range(half + 1, len(positive))
                  if not positive[i] and all(positive[i-half:i])), None)
    assert start is not None, "Ethernet preamble missing"
    stop = start + octets * 16 * half
    assert stop <= len(positive), "truncated Ethernet frame"
    bits = []
    for i in range(start, stop, 2 * half):
        first, second = positive[i], positive[i+half]
        assert first != second, f"Ethernet missing mid-bit transition at bit {len(bits)}"
        assert positive[i:i+half] == [first] * half and positive[i+half:i+2*half] == [second] * half, (
            f"Ethernet half-cell timing mismatch at bit {len(bits)}")
        bits.append(second)
    data = bytes(sum(bit << k for k, bit in enumerate(bits[j:j+8]))
                 for j in range(0, len(bits), 8))
    assert all(positive[stop:]), "Ethernet encoder did not end on positive polarity"
    assert data[:8] == b"\x55" * 7 + b"\xD5", "Ethernet preamble/SFD mismatch"
    return ethernet_mac_body(data[8:])



def build_biss_c(spec, params):
    """BiSS BP3, 12 position bits and active-low nE/nW, CRC per AN3."""
    payloads = [0x0003, 0x1697, 0x2AAB, 0x3FFD, 0x2468]
    words = []
    for payload in payloads:
        remainder = payload << 6
        for bit in range(19, 5, -1):
            if remainder & (1 << bit):
                remainder ^= 0x43 << (bit - 6)
        words.append((0b1010 << 20) | (payload << 6) | (0x3F ^ remainder))
    return {"tx": words, "line": words, "messages": payloads, "device": words}


BUILDERS["biss_c"] = build_biss_c



def endat_position_reply(position, errors):
    """AN-2634 EnDat position framing and CRC-5, with two mode-7 error bits."""
    data = f"{errors:02b}" + f"{position:08b}"[::-1]
    crc = 0x1F
    for bit in data:
        feedback = int(bit) ^ (crc >> 4)
        crc = ((crc << 1) & 0x1F) ^ (0x0B if feedback else 0)
    return int(f"1{data}{crc ^ 0x1F:05b}", 2)


def build_endat_22(spec, params):
    positions = [0x00, 0x37, 0xC0, 0xFF]
    replies = [endat_position_reply(position, error)
               for position, error in zip(positions, (0, 1, 2, 3))]
    return {"tx": replies, "line": replies, "messages": positions, "device": [7] * len(replies)}


BUILDERS["endat_22"] = build_endat_22



def build_xy2_100(spec, params):
    """Position mode uses 001, 16 MSB-first bits and total even parity."""
    positions = [(0x0000, 0xFFFF), (0x963B, 0x0123), (0x4000, 0x8003)]
    words = []
    for x, y in positions:
        axis = [(0x10000 | v) << 1 | ((v.bit_count() + 1) & 1) for v in (x, y)]
        symbols = [((axis[0] >> k) & 1) | (((axis[1] >> k) & 1) << 1)
                   for k in range(19, -1, -1)]
        words += [sum(symbol << (2 * i) for i, symbol in enumerate(chunk))
                  for chunk in (symbols[:16], symbols[16:])]
    return words, [list(pair) for pair in positions]


BUILDERS["xy2_100"] = build_xy2_100



def build_mdio(spec, params):
    """IEEE 802.3 Clause 22 and Clause 45 management frames."""
    messages = [
        [1, 1, 3, 5, 0x1A53],   # Clause 22 write and readback
        [1, 2, 3, 5, 0x1A53],
        [0, 0, 3, 2, 0x6234],   # Clause 45 address, write and readback
        [0, 1, 3, 2, 0x857D],
        [0, 3, 3, 2, 0x857D],
    ]
    tx = []
    for start, op, port, reg, data in messages:
        header = f"{start:02b}{op:02b}{port:05b}{reg:05b}"
        tx.append(int(header[::-1], 2) << 16 | int(f"{data:016b}"[::-1], 2))
    return {"tx": tx, "line": [0x1A53, 0x857D], "messages": messages, "device": messages}


BUILDERS["mdio"] = build_mdio



def pdi_8e2(byte):
    return 0xC00 | ((byte.bit_count() & 1) << 9) | (byte << 1)


def build_avr_pdi(spec, params):
    """AVR1612 section 2.4: STCS RESET=0x59, followed by LDCS RESET."""
    return {"tx": [pdi_8e2(0xC1) | (pdi_8e2(0x59) << 16), 0x80000000 | pdi_8e2(0x81)],
            "line": [0x59], "messages": [0xC1, 0x59, 0x81, 0x59],
            "device": [0xC1, 0x59, 0x81]}


BUILDERS["avr_pdi"] = build_avr_pdi



def build_pic_icsp(spec, params):
    """DS41390C Table 4-1, Load Data For Program Memory and Increment Address."""
    ops = [[2, 0x1A53], [6], [2, 0x305C]]
    return [0x42 | (ops[0][1] << 17), 0x06, 0x42 | (ops[2][1] << 17)], ops


BUILDERS["pic_icsp"] = build_pic_icsp



def build_hub75(spec, params):
    """Asymmetric color walk across both simultaneously shifted panel rows."""
    pixels = [((column * 13) ^ (column >> 1) ^ 0x19) & 0x3F for column in range(params["width"])]
    return pixels, pixels


BUILDERS["hub75"] = build_hub75
def build_irig_b(spec, params):
    """Pack BCD TOY and year fields into IRIG-B FIFO words."""
    tx = []
    for second, minute, hour, day, year in spec["list"]:
        if not (0 <= second <= 59 and 0 <= minute <= 59 and 0 <= hour <= 23
                and 1 <= day <= 366 and 0 <= year <= 99):
            raise ValueError("invalid IRIG-B time fields")
        cells = ([0] * 9 + [2]) * 10
        cells[0] = 2
        for start, count, value in ((1, 7, second), (10, 7, minute), (20, 6, hour),
                                    (30, 8, day % 100), (40, 2, day // 100), (50, 8, year)):
            bcd = int(str(value), 16)
            for bit in range(count):
                # RCC 200-16 leaves an index marker between the BCD digits.
                slot = start + bit + int(bit >= 4)
                cells[slot] = (bcd >> bit) & 1
        tx.extend(sum(symbol << (2 * i) for i, symbol in enumerate(cells[start:start + 10]))
                  for start in range(0, 100, 10))
    tx.append(2 | (3 << 2))
    return {"tx": tx, "line": [], "messages": spec["list"], "device": None}


BUILDERS["irig_b"] = build_irig_b


def build_wiegand(spec, params):
    """Expand a facility code and card number into a parity-framed pulse stream."""
    payload_width = params["bits"] - 2
    half = payload_width // 2
    tx = []
    for facility, card in spec["list"]:
        if not (0 <= facility < 1 << (payload_width - 16) and 0 <= card < 65536):
            raise ValueError("Wiegand facility or card number out of range")
        payload = (facility << 16) | card
        even = (payload >> half).bit_count() % 2
        odd = 1 - (payload & ((1 << half) - 1)).bit_count() % 2
        tx.append(even)
        tx.extend((payload >> i) & 1 for i in range(payload_width - 1, -1, -1))
        tx.extend((odd, 2))
    return {"tx": tx, "line": [], "messages": spec["list"], "device": None}


BUILDERS["wiegand"] = build_wiegand


def build_dht(spec, params):
    payload = spec["list"][params["sensor"] == 22]
    checksum = sum(payload) & 255
    return {"tx": [0], "line": [*payload, checksum], "messages": [payload], "device": None}


BUILDERS["dht"] = build_dht


def build_swim(spec, params):
    values = spec["list"]
    words = []
    for i, value in enumerate(values):
        count = 5 if i == 0 else 10
        parity = value.bit_count() & 1
        word = ((value << 1) | parity) << (16 - count)
        words.append(word | (count << 16) | (int(i == len(values) - 1) << 24))
    return {"tx": words, "line": [], "messages": values, "device": None}


BUILDERS["swim"] = build_swim
def build_sony_sirc(spec, params):
    bits = params["bits"]
    code = spec["code"] & ((1 << bits) - 1)
    gap_units = 75 - (5 + 2 * bits + code.bit_count())
    return {"tx": [code | (gap_units << 20)] * 3, "line": [code] * 3,
            "messages": [], "device": None}


BUILDERS["sony_sirc"] = build_sony_sirc


def build_dcf77(spec, params):
    """PTB About Time, DCF77 Time Code diagram. Encode 12:34 on 17 Dec 2026."""
    minute = [0] * 18 + [1, 0, 1]  # CET, no leap second, start of time
    for fields in ([(0x34, 7)], [(0x12, 6)],
                   [(0x17, 6), (4, 3), (0x12, 5), (0x26, 8)]):
        bits = [(value >> i) & 1 for value, width in fields for i in range(width)]
        minute.extend(bits + [sum(bits) % 2])
    # First send the previous minute's final (58th) pulse, then omit second 59.
    return {"tx": [0, 2, *minute], "line": [0, 2, *minute],
            "messages": [], "device": []}


BUILDERS["dcf77"] = build_dcf77


def build_smpte_ltc(spec, params):
    """Assemble SMPTE ST 12-1 LTC words in least-significant-bit order."""
    words = []
    for hours, minutes, seconds, frame, user in spec["list"]:
        codeword = 0
        for i, value in enumerate((frame, seconds, minutes, hours)):
            codeword |= (((value // 10) << 8) | (value % 10)) << (16 * i)
        for i in range(8):
            codeword |= ((user >> (4 * i)) & 0xF) << (8 * i + 4)
        # Sync as transmitted is 0011111111111101.
        codeword |= 0xBFFC << 64
        correction = 59 if params["fps"] == 25 else 27
        codeword |= (codeword.bit_count() % 2) << correction
        words.extend((codeword >> i) & 0xFFFF for i in range(0, 80, 16))
    return words, spec["list"]


BUILDERS["smpte_ltc"] = build_smpte_ltc


def build_mil1553(spec, params):
    """RT address 3, subaddress 3 receive, or mode code 2."""
    words = [0x1861, 0xA631] if params["with_data"] else [0x1C02]
    tx = []
    for word in words:
        parity = 1 ^ (word.bit_count() & 1)
        payload = ((word << 1) | parity) & 0xFFFF
        tx.append(payload << 16)
    return {"tx": tx, "line": [0x1800], "messages": [*words, 0x1800], "device": words}


BUILDERS["mil1553"] = build_mil1553


def build_j1850_vpw(spec, params):
    """Append CRC-8/SAE-J1850 to the header and application byte."""
    tx = []
    for message in spec["list"]:
        crc = 0xFF
        for byte in message:
            crc ^= byte
            for _ in range(8):
                crc = ((crc << 1) ^ (0x1D if crc & 0x80 else 0)) & 0xFF
        tx.extend([*message, crc ^ 0xFF])
    return tx, spec["list"]


BUILDERS["j1850_vpw"] = build_j1850_vpw


def build_kansas_city(spec, params):
    """Encode asynchronous start, eight data bits and two mark stops."""
    data = spec["list"]
    bits = [1, 1]
    for byte in data:
        bits.extend([0, *((byte >> i) & 1 for i in range(8)), 1, 1])
    return [0xAAAA if bit else 0xCCCC for bit in bits], data


BUILDERS["kansas_city"] = build_kansas_city
