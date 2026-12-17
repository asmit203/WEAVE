# SPDX-License-Identifier: Apache-2.0
"""Independent, specification-based checks for sampled protocol pins."""

from itertools import groupby


def _runs(samples):
    start = 0
    for level, group in groupby(samples):
        end = start + sum(1 for _ in group)
        yield start, end, level
        start = end


def _atr_length(values):
    """ISO/IEC 7816-3:2006 §8.2, interface bitmap, history and TCK."""
    t0 = values[1]
    present, history = t0 >> 4, t0 & 15
    pos, protocols = 2, set()
    while present:
        td = None
        for field in range(4):
            if present & (1 << field):
                assert pos < len(values), "ATR is missing an interface character"
                if field == 3:
                    td = values[pos]
                pos += 1
        present = 0 if td is None else td >> 4
        if td is not None:
            protocols.add(td & 15)
    pos += history
    if protocols - {0}:
        assert pos < len(values), "ATR is missing TCK"
        check = 0
        for value in values[1:pos + 1]:
            check ^= value
        assert check == 0, "invalid ATR TCK"
        pos += 1
    assert pos <= min(len(values), 32), "invalid ATR length"
    return pos


def iso7816_t0(cap, params):
    """ISO/IEC 7816-3:2006 §§7.1–7.3, 8.1–8.3 and 10.2.

    Observe a resolved I/O line from TS using the configured ETU and
    default guard time. Return [byte, parity_ok, error_signalled] per attempt.
    """
    io, etu = cap["IO"], params["period"]
    low = iter((start, end) for start, end, level in _runs(io) if not level)
    candidate = next(low, None)
    previous = None
    result = []
    inverse = False
    while candidate is not None:
        start, _ = candidate
        assert start > 0, "I/O was low before the first character"
        assert start + 12 * etu <= len(io) + 1, "truncated character guard interval"
        moments = [io[start + (2 * i + 1) * etu // 2] for i in range(10)]
        assert moments[0] == 0, "short I/O start moment"
        if not result:
            assert moments in ([0, 1, 1, 0, 1, 1, 1, 0, 0, 1],
                               [0, 1, 1, 0, 0, 0, 0, 0, 0, 1]), "invalid TS"
            inverse = not moments[4]
        for offset in range(1, 10 * etu + 1):
            if io[start + offset] != io[start + offset - 1]:
                phase = offset % etu
                assert 5 * min(phase, etu - phase) <= etu + 5, (
                    f"I/O transition at {offset / etu:.3f} ETU falls outside §7.2 window"
                )
        bits = [bit ^ inverse for bit in moments[1:]]
        data = bits[:8][::-1] if inverse else bits[:8]
        value = sum(bit << i for i, bit in enumerate(data))
        good = sum(bits) % 2 == 0
        if previous is not None:
            prior_start, prior_value, prior_error = previous
            # The bus does not expose the actual sample instant (11 ± 0.2 ETU).
            guard = 12.8 if prior_error else 12
            assert 5 * (start - prior_start) >= (64 if prior_error else 60) * etu - 5, (
                f"character spacing {(start - prior_start) / etu:.3f} ETU, minimum {guard} ETU"
            )
            if prior_error:
                assert value == prior_value, "character following an error signal differs"
        while candidate is not None and 5 * (candidate[0] - start) <= 51 * etu + 5:
            assert 5 * (candidate[1] - start) <= 51 * etu + 5, (
                "I/O did not return high after the parity moment"
            )
            candidate = next(low, None)
        error = candidate is not None and candidate[0] < start + 12 * etu - 1
        if error:
            onset, end = candidate
            assert abs(10 * (onset - start) - 105 * etu) <= 2 * etu + 10, (
                f"error signal starts at {(onset - start) / etu:.3f} ETU, expected 10.5 ± 0.2"
            )
            assert etu - 1 <= end - onset <= 2 * etu + 1, (
                f"error signal lasts {(end - onset) / etu:.3f} ETU, expected 1–2"
            )
            candidate = next(low, None)
        assert good or error, "parity failure without a T=0 error signal"
        previous = start, value, error
        result.append([value, int(good), int(error)])
    assert result and not result[-1][2], "missing character or retransmission"
    accepted = [value for value, good, error in result if good and not error]
    assert len(accepted) >= 2, "ATR is missing T0"
    _atr_length(accepted)
    return result


def _hdlc_fcs(octets):
    residue = 0xFFFF
    for octet in octets:
        residue ^= octet
        for _ in range(8):
            residue = (residue >> 1) ^ (0x8408 if residue & 1 else 0)
    return residue


def _hdlc_bits(samples, period, nrzi):
    runs = list(_runs(samples))
    bits = []
    for index, (start, end, level) in enumerate(runs):
        clocks = end - start
        count = (clocks + period // 2) // period
        if 0 < index < len(runs) - 1:
            assert count and abs(clocks - count * period) <= period // 10 + 1, (
                f"HDLC run of {clocks} clocks is off the {period}-clock bit grid"
            )
        if nrzi and count:
            bits.extend("0" + "1" * (count - 1))
        else:
            bits.extend(str(level) * count)
    return "".join(bits)


def _hdlc_frames(bits):
    # Retain a delimiter's trailing zero so shared-zero reception works.
    flag = "01111110"
    opening = bits.find(flag)
    while opening >= 0:
        closing = bits.find(flag, opening + 7)
        if closing < 0:
            return
        stuffed = bits[opening + 8:closing]
        opening = closing
        if not stuffed or "111111" in stuffed or stuffed.endswith("11111"):
            continue
        frame = stuffed.replace("111110", "11111")
        if len(frame) < 32 or len(frame) % 8:
            continue
        octets = bytes(
            int(frame[i:i + 8][::-1], 2) for i in range(0, len(frame), 8)
        )
        if _hdlc_fcs(octets) == 0xF0B8:
            yield octets[:-2]


def hdlc(cap, params):
    """RFC 1662 §§3.1, 5.1–5.5 and Appendix C.2, HDLC with 16-bit FCS.

    Return the frame bodies seen on NRZ. Require the same accepted frames
    on NRZI (zero toggles, one holds), irrespective of initial polarity.
    """
    period = params["period"]
    bodies = list(_hdlc_frames(_hdlc_bits(cap["NRZ"], period, nrzi=False)))
    encoded = list(_hdlc_frames(_hdlc_bits(cap["NRZI"], period, nrzi=True)))
    assert bodies == encoded, f"NRZ frames {bodies!r} differ from NRZI frames {encoded!r}"
    return [list(body) for body in bodies]


def hdlc_single(cap, params):
    """Identify the abort, alignment and FCS checks on a single HDLC frame."""
    period = params["period"]
    verdicts = []
    for name, nrzi in (("NRZ", False), ("NRZI", True)):
        bits = _hdlc_bits(cap[name], period, nrzi)
        bodies = [body for body in bits.split("01111110")[1:-1] if body]
        assert len(bodies) == 1, "HDLC missing frame or unexpected flag"
        body = bodies[0]
        assert "111111" not in body and not body.endswith("11111"), "HDLC stuffing violation"
        body = body.replace("111110", "11111")
        assert len(body) >= 32 and len(body) % 8 == 0, "HDLC frame octet alignment"
        octets = bytes(int(body[i:i+8][::-1], 2) for i in range(0, len(body), 8))
        assert _hdlc_fcs(octets) == 0xF0B8, "HDLC FCS mismatch"
        verdicts.append(list(octets[:-2]))
    assert verdicts[0] == verdicts[1], "HDLC NRZ and NRZI carry different frames"
    return verdicts[:1]


def arinc429(cap, params):
    """ARINC 429 Part 1 §§2.1.2–2.1.3, 2.3.4, 2.4.3–2.4.5, Attachments 6, 8.

    HI and LO are driver controls. Decode 32-bit bipolar RZ words to a
    numeric label in bits 0–7 and the remaining data in bits 8–30.
    Include the parity verdict for each word, including injected faults.
    """
    period = params["period"]
    active = []
    levels = zip(cap["HI"], cap["LO"], strict=True)
    for start, end, (hi, lo) in _runs(levels):
        assert not (hi and lo), f"simultaneous HI and LO at sample {start}"
        if not (hi or lo):
            continue
        assert abs(2 * (end - start) - period) * 20 <= period + 40, (
            f"ARINC pulse lasts {end - start} clocks, expected half of {period}"
        )
        active.append((start, end, hi))
    assert len(active) % 32 == 0, "incomplete ARINC 429 word"
    words = []
    for base in range(0, len(active), 32):
        chunk = active[base:base + 32]
        start = chunk[0][0]
        if base:
            last_start, last_end, _ = active[base - 1]
            assert start - last_start >= 5 * period - 1, (
                f"ARINC NULL interword gap is {start - last_end} clocks, "
                "expected four bit times after the last bit cell"
            )
        for (left, end, _), (right, _, _) in zip(chunk, chunk[1:]):
            assert right > end, "missing ARINC return to NULL"
            assert abs(right - left - period) * 40 <= period + 40, (
                f"ARINC bit cell lasts {right - left} clocks, expected {period}"
            )
        bits = [bit for _, _, bit in chunk]
        label = int("".join(map(str, bits[:8])), 2)
        data = sum(bit << i for i, bit in enumerate(bits[8:31], start=8))
        words.append([label | data, sum(bits) % 2])
    return words


def irda_sir(cap, params):
    """IrDA Serial Infrared Physical Layer v1.4 §4.2 Tables 2–3 and B.3 Fig. 13.

    Decode active-high encoder pulses at the 60 MHz design clock, anchored
    to the start pulse of each 8N1 character.
    """
    period = params["period"]
    pulses = [(start, end) for start, end, level in _runs(cap["IR_TX"]) if level]
    values = []
    anchor = None
    for start, end in pulses:
        width = end - start
        # Table 2 allows the fixed shortest SIR pulse even at slower baud rates.
        assert 60 * 1.41 - 1 <= width <= 0.257 * period + 1, (
            f"IrDA pulse of {width} clocks outside SIR limits"
        )
        if anchor is None or start - anchor >= 19 * period // 2:
            anchor = start
            values.append(0xFF)
            continue
        index = (start - anchor + period // 2) // period
        assert 1 <= index <= 8 and abs(start - anchor - index * period) <= period // 25 + 1, (
            f"IrDA pulse at {(start - anchor) / period:.3f} bits outside data grid"
        )
        values[-1] &= ~(1 << (index - 1))
    return values


def pdm(cap, params):
    """TI PCMD3140 §7.3.5 and Figure 7-15, PDM sampling timing.

    Read the rising-edge channel of both digital paths. Packing each block
    MSB-first is the test interface's convention for streaming PDM bits.
    """
    clock, out, incoming = cap["CLK"], cap["DOUT"], cap["DIN"]
    width = params["bits"]
    tx, rx = 0, 0
    tx_words, rx_words = [], []
    count = 0
    for start, _, level in _runs(clock):
        if start == 0 or not level:
            continue
        assert out[start - 1] == out[start], "PDM data out changes at the sampling edge"
        assert incoming[start - 1] == incoming[start], "PDM data in changes at the sampling edge"
        tx = (tx << 1) | out[start]
        rx = (rx << 1) | incoming[start]
        count += 1
        if count == width:
            tx_words.append(tx)
            rx_words.append(rx)
            tx, rx, count = 0, 0, 0
    assert count == 0, "incomplete PDM block"
    return [tx_words, rx_words]


def sgpio(cap, params):
    """SFF-8485 rev 0.7 §§6.1, 7.2–7.4 and Figures 6–8.

    Sample SLoad and SDataOut on falling SClock. The marker clocks the
    last data bit, and the next clock starts slot zero.
    """
    clock, load, output = cap["SCLK"], cap["SLOAD"], cap["SDOUT"]
    width = 3 * params["slots"]
    stream = []
    words = []
    zeros = 5
    for start, _, level in _runs(clock):
        if start == 0 or level:
            continue
        stream.append(output[start])
        mark = load[start] and zeros >= 5
        zeros = 0 if load[start] else zeros + 1
        if mark:
            if len(stream) == width:
                words.append(int("".join(map(str, stream)), 2))
            else:
                assert not words and len(stream) == 1, (
                    f"SLoad ends a {len(stream)}-bit stream, expected {width} bits"
                )
            stream.clear()
    assert not stream, f"SGPIO capture ends with {len(stream)} bits before SLoad"
    return words


def psx(cap, params):
    """PSX-SPX §§14.1–14.2 and 14.4, Controller Communication Sequence.

    Read the console's CMD bytes on rising CLK while ATT is low.
    """
    clk, att, cmd = cap["CLK"], cap["ATT"], cap["CMD"]
    values = []
    for select, release, deselected in _runs(att):
        if deselected:
            continue
        assert clk[select] and clk[release - 1], "PSX clock is not idle-high at ATT boundary"
        octets = []
        bits = []
        for i in range(select + 1, release):
            if not clk[i - 1] and clk[i]:
                assert cmd[i - 1] == cmd[i], "PSX command changes on the sampling edge"
                bits.append(cmd[i])
                if len(bits) == 8:
                    octets.append(sum(bit << j for j, bit in enumerate(bits)))
                    bits.clear()
        assert not bits, "PSX ATT ended inside an octet"
        if octets:
            assert octets[0] == 0x01, "PSX controller transaction did not start with address 01h"
            values.extend(octets)
    return values


def _async_bytes(samples, period, parity, stops, break_range=None):
    """Return (start, octet) for octets and (start, None) for a line break."""
    length = 9 + parity + stops
    earliest = 0
    for start, end, level in _runs(samples):
        if level or start < earliest:
            continue
        width = end - start
        if break_range and break_range[0] <= width <= break_range[1]:
            yield start, None
            continue
        centers = [start + (2 * i + 1) * period // 2 for i in range(length)]
        assert centers[-1] < len(samples), "truncated asynchronous character"
        bits = [samples[i] for i in centers]
        assert bits[0] == 0, "short asynchronous start bit"
        assert all(bits[9 + parity:]), f"invalid stop bit at sample {start}"
        if parity:
            assert sum(bits[1:10]) % 2 == 0, f"even parity error at sample {start}"
        yield start, sum(bit << i for i, bit in enumerate(bits[1:9]))
        earliest = centers[-1] + 1


def _ck6(mc, ckt, payload):
    folded = 0x52 ^ mc ^ (ckt & 0xC0)
    for octet in payload:
        folded ^= octet
    masks = [0x03, 0x0C, 0x30, 0xC0, 0x55, 0xAA]
    return sum(((folded & mask).bit_count() % 2) << i for i, mask in enumerate(masks))


def iolink(cap, params):
    """IO-Link Interface and System Spec v1.1.3 §§3.1.39, 5.3.3.3, A.1.2–A.1.3,
    A.1.6 Eq. A.1 and A.2.2–A.2.3, master TYPE_0 and TYPE_1_2 messages.
    """
    period = params["period"]
    # 75–85 µs at the design's 60 MHz sample clock.
    line = cap["CQ_OUT"]
    wake_start, wake_end = next(
        ((start, end) for start, end, level in _runs(line) if not level), (0, 0)
    )
    assert 4500 - 1 <= wake_end - wake_start <= 5100 + 1, (
        f"IO-Link wake-up lasts {(wake_end - wake_start) / 60:.3f} µs, expected 75–85"
    )
    symbols = iter(_async_bytes(line[wake_end:], period, parity=1, stops=1))
    values = [["wurq"]]
    for _, mc in symbols:
        _, ckt = next(symbols, (None, None))
        assert ckt is not None, "missing IO-Link CKT"
        kind = ckt >> 6
        assert kind in (0, 1), f"unsupported IO-Link M-sequence type {kind}"
        od = []
        for _ in range(0 if mc & 0x80 else 1 + kind):
            _, octet = next(symbols, (None, None))
            assert octet is not None, "truncated IO-Link on-request data"
            od.append(octet)
        assert ckt & 0x3F == _ck6(mc, ckt, od), "incorrect IO-Link CK6"
        if ((mc >> 5) & 3) in (1, 2):
            assert not any(od[1:]), (
                f"IO-Link page/diagnosis write padding must be zero, got {od[1:]!r}"
            )
        values.append([kind, mc, *od])
    return values


def updi(cap, params):
    """Microchip ATmega808/809/1608/1609 §§30.3.1–30.3.1.3, 30.3.3.5–30.3.3.6.

    Decode BREAK, SYNCH and the half-duplex LDCS / STCS exchange.
    """
    period = params["period"]
    stream = iter(_async_bytes(cap["UPDI"], period, parity=1, stops=2,
                               break_range=(12 * period - 1, float("inf"))))
    messages = []
    for _, sync in stream:
        if sync is None:
            messages.append(["break"])
            continue
        assert sync == 0x55, f"UPDI instruction without SYNCH, got {sync:#04x}"
        _, opcode = next(stream, (None, None))
        assert opcode is not None and opcode >> 4 in (8, 12), "UPDI expected LDCS or STCS"
        _, value = next(stream, (None, None))
        assert value is not None, "UPDI CS exchange is missing an octet"
        address = opcode & 15
        if opcode >> 4 == 8:
            messages.append(["ldcs", address, value])
        else:
            messages.append(["stcs", address, value])
    return messages


def debugwire(cap, params):
    """Microchip Atmel-ICE User Guide §4.2.4, debugWIRE, and the public
    reverse-engineered debugWIRE transport (BREAK, 55h, F3h and F0h).

    Decode the serial transport, break response, signature and PC reads.
    """
    period = params["period"]
    stream = iter(_async_bytes(cap["DW"], period, parity=0, stops=1,
                               break_range=(10 * period - 1, float("inf"))))
    messages = []
    for _, command in stream:
        if command is None:
            _, sync = next(stream, (None, None))
            assert sync == 0x55, f"debugWIRE BREAK reply must be 55h, got {sync!r}"
            messages.append(["break", sync])
            continue
        assert command in (0xF0, 0xF3), f"unexpected debugWIRE command {command:#04x}"
        reply = [next(stream, (None, None))[1] for _ in range(2)]
        assert None not in reply, f"truncated debugWIRE reply to {command:#04x}"
        messages.append([command, *reply])
    return messages


ORACLES = {
    "arinc429": arinc429,
    "debugwire": debugwire,
    "hdlc": hdlc,
    "iolink": iolink,
    "irda_sir": irda_sir,
    "iso7816_t0": iso7816_t0,
    "pdm": pdm,
    "psx": psx,
    "sgpio": sgpio,
    "updi": updi,
}


def _sent_crc(data, legacy):
    def advance(value):
        for _ in range(4):
            value = ((value << 1) ^ (0xD if value & 8 else 0)) & 15
        return value

    remainder = 5
    for nibble in data:
        remainder = advance(remainder) ^ nibble
    return remainder if legacy else advance(remainder)


def sent(cap, params):
    """SAE J2716 APR2016 §§5.2.1–5.2.6, 5.4 and Appendix B.1.

    Decode fast-channel status and six data nibbles from falling-edge
    intervals. Use each calibration pulse to recover the receiver tick.
    """
    low = [(start, end) for start, end, level in _runs(cap["SENT"]) if start and not level]
    falling = [start for start, _ in low]
    intervals = [right - left for left, right in zip(falling, falling[1:])]
    frames = []
    index = 0
    while index < len(intervals):
        sync = intervals[index]
        if not 0.8 * 56 * params["tick_clocks"] <= sync <= 1.2 * 56 * params["tick_clocks"]:
            assert frames and sync > 27 * params["tick_clocks"], "invalid SENT sync or pause"
            index += 1
            continue
        tick = sync / 56
        periods = intervals[index + 1:index + 9]
        assert len(periods) == 8, "incomplete SENT fast-channel frame"
        assert all(end - start > 4 * tick for start, end in low[index:index + 9]), (
            "SENT low pulse is no longer than four ticks"
        )
        nibbles = [round(period / tick) - 12 for period in periods]
        assert all(0 <= value <= 15 for value in nibbles), "SENT nibble outside 12–27 ticks"
        assert nibbles[-1] == _sent_crc(nibbles[1:-1], params["legacy"]), "SENT CRC mismatch"
        frames.append(sum(value << (4 * i) for i, value in enumerate(reversed(nibbles[:-1]))))
        index += 9
    return frames


ORACLES["sent"] = sent


def dshot(cap, params):
    """Betaflight DShot API, Frame Structure, Timing, and Calculating the Checksum."""
    period = 60000 / params["rate"]
    pulses = [(a, b) for a, b, level in _runs(cap["DSHOT"]) if level and a]
    assert len(pulses) % 16 == 0, "incomplete DShot frame"
    frames = []
    for base in range(0, len(pulses), 16):
        cells = pulses[base:base + 16]
        value = 0
        for start, end in cells:
            one = end - start > 9 * period / 16
            nominal = period * (0.75 if one else 0.375)
            assert abs(end - start - nominal) <= period / 16 + 1, "DShot pulse width"
            value = (value << 1) | one
        for (start, _), (following, _) in zip(cells, cells[1:]):
            assert abs(following - start - period) <= 2, "DShot bit period"
        data, check = value >> 4, value & 15
        assert check == (data ^ (data >> 4) ^ (data >> 8)) & 15, "DShot checksum"
        frames.append(data)
    return frames


ORACLES["dshot"] = dshot


def rc_ppm(cap, params):
    """Paparazzi Radio Control, PPM parameters, and RC wiki, PPM timing.

    Eight-channel CPPM trainer profile. Marker-to-marker intervals encode
    channel values in microseconds, with a longer interval for frame sync.
    """
    markers = [(a, b) for a, b, level in _runs(cap["PPM"]) if level and a]
    assert markers, "no CPPM markers"
    nominal = markers[0][1] - markers[0][0]
    assert 12_000 <= nominal <= 30_000, "CPPM separator pulse width"
    assert all(abs(b - a - nominal) <= 2 for a, b in markers), "nonuniform CPPM markers"
    durations = [(right[0] - left[0]) / 60 for left, right in zip(markers, markers[1:])]
    channels = []
    frame = []
    for duration in durations:
        interval = round(duration)
        if len(frame) == 8:
            measured = interval + sum(frame)
            assert abs(measured - params["frame_us"]) <= 1, (
                f"CPPM frame period {measured} us, expected {params['frame_us']} us"
            )
            assert interval > 2500, "CPPM missing synchronization interval"
            channels.extend(frame)
            frame.clear()
        else:
            assert 800 <= interval <= 2200, "CPPM channel outside trainer range"
            frame.append(interval)
    assert not frame, "incomplete CPPM frame or missing synchronization interval"
    return channels


ORACLES["rc_ppm"] = rc_ppm


def ssi(cap, params):
    """SICK SSI 8027422 §§2.2, 2.4 and Figures 2–3.

    The first falling edge latches the position. Successive rising edges
    launch bits MSB first. Sample toward the far end of each high phase.
    Encoder profiles may clock a trailing zero during the monoflop hold.
    """
    clock, data = cap["CLK"], cap["DATA"]
    half, width = params["half"], params["bits"]
    positions = []
    for edges in _clock_bursts(clock, half):
        word = [data[edge + half - 1] for edge in edges]
        assert len(word) == width or (len(word) == width + 1 and word[-1] == 0), (
            "SSI timeout inside position or unexpected trailing bit"
        )
        binary = value = 0
        for digit in word[:width]:
            binary = binary ^ digit if params["gray"] else digit
            value = (value << 1) | binary
        positions.append(value)
    return positions


ORACLES["ssi"] = ssi



def lcd_8080(cap, params):
    """ILI9341 V1.13 §§7.1.2–7.1.4 and 19.3.1, 8080-I and ID reads.

    Compare resolved read data and driven write data at the trailing
    edge of each active-low strobe. The capture sample clock is 60 MHz.
    """
    cs, dc, wr, rd = (cap[pin] for pin in ("CS", "DC", "WR", "RD"))
    assert not any(not w and not r for w, r in zip(wr, rd)), "LCD strobes overlap"
    transfers = {}
    reads, writes = ([cap[f"{bus}{i}"] for i in range(8)] for bus in ("R", "D"))
    for read, strobe, bus in ((False, wr, writes), (True, rd, reads)):
        previous = None
        for start, end, level in _runs(strobe):
            if level:
                continue
            assert 0 < start < end < len(cs), "incomplete LCD strobe"
            assert not any(cs[start:end]), "LCD strobe while deselected"
            assert all(bit == dc[end - 1] for bit in dc[start - 1:end]), "LCD D/C setup or hold"
            assert not read or dc[end - 1], "LCD read requires data mode"
            # Write pulse 15 ns, ID read pulse 45 ns, cycles 66 / 160 ns.
            assert end - start >= (3 if read else 1), "LCD strobe too short"
            assert previous is None or start - previous >= (10 if read else 4), "LCD cycle too short"
            previous = start
            if not read:
                assert all(line[end - 1] == line[end] for line in bus), "LCD write data hold"
            value = sum(line[end - 1] << i for i, line in enumerate(bus))
            transfers[end] = value | (0x200 if read else dc[end - 1] << 8)
    return [transfers[edge] for edge in sorted(transfers)]


ORACLES["lcd_8080"] = lcd_8080


def _ethernet_fcs(frame):
    from binascii import crc32

    return crc32(frame).to_bytes(4, "little")


def tenbase_t(cap, params):
    """IEEE 802.3 §§3.2.1–3.2.2, 3.2.8–3.3, 7.3.1 and 14.3.1.2.1.

    Verify the sampled differential Manchester cells, LSB-first octets,
    the preamble and delimiter, frame length and Ethernet FCS.
    """
    half = params["half"]
    plus, minus = cap["TXP"], cap["TXM"]
    preamble = bytes([0x55] * 7 + [0xD5])
    pattern = [level for byte in preamble for i in range(8)
               for level in (1 - ((byte >> i) & 1), (byte >> i) & 1)]
    midpoint = half // 2
    for start, _, level in _runs(plus):
        # The first preamble transition (bit one) follows its low half.
        if not level or start < half:
            continue
        opening = start - half
        first = opening + midpoint
        if plus[first:first + len(pattern) * half:half] == pattern:
            break
    else:
        raise AssertionError("10BASE-T preamble or SFD")
    bits = []
    for index in range(first, len(plus) - half, 2 * half):
        a, b = plus[index], plus[index + half]
        if a == b:
            break
        for pin, first_bit, second_bit in ((plus, a, b), (minus, 1 - a, 1 - b)):
            start = index - midpoint
            assert pin[start:start + 2 * half] == [first_bit] * half + [second_bit] * half, (
                "10BASE-T half-cell timing or differential polarity"
            )
        bits.append(b)
    assert len(bits) % 8 == 0, "10BASE-T ended inside an octet"
    octets = bytes(sum(bit << j for j, bit in enumerate(bits[i:i + 8]))
                   for i in range(0, len(bits), 8))
    frame, fcs = octets[8:-4], octets[-4:]
    assert len(frame) >= 60, f"10BASE-T frame has only {len(frame) + 4} octets"
    assert _ethernet_fcs(frame) == fcs, "10BASE-T FCS mismatch"
    return [frame.hex()]


ORACLES["tenbase_t"] = tenbase_t


def _clock_bursts(clock, half):
    """Group rising edges by idle-high intervals longer than a bit cell."""
    burst = []
    for start, end, level in _runs(clock):
        if start and level:
            burst.append(start)
            if end - start > 2 * half:
                if len(burst) > 1:
                    yield burst
                burst = []
    assert not burst, "clock burst lacks a terminating idle interval"


def biss_c(cap, params):
    """BiSS C rev D2 pp. 6–9, Figures 7–9 and 15, AN3 rev E3 pp. 1–2.

    A single sensor data channel carries position, active-low error and
    warning, and the inverted CRC-6. Return the packed position and flags.
    """
    half, width = params["half"], params["bits"]
    serial = cap["SLO"]
    result = []
    for edges in _clock_bursts(cap["MA"], half):
        # Accommodate the simulated encoder's clock-to-data propagation.
        samples = [serial[min(edge + half, len(serial) - 1)] for edge in edges]
        assert samples, "missing BiSS header"
        ack = samples.index(0) if 0 in samples else len(samples)
        assert 0 < ack < len(samples), "missing BiSS latch or ACK"
        start = next((i for i in range(ack + 1, len(samples)) if samples[i]), len(samples))
        payload = samples[start + 2:-1]
        assert len(samples) == width and len(payload) >= 8, (
            "incomplete BiSS sensor channel"
        )
        assert samples[-1] == 0, "BiSS missing stop bit"
        remainder = 0
        for bit in payload[:-6]:
            feedback = (remainder >> 5) ^ bit
            remainder = ((remainder << 1) & 63) ^ (3 if feedback else 0)
        crc = int("".join(map(str, payload[-6:])), 2)
        data = int("".join(map(str, payload[:-6])), 2)
        assert crc == (remainder ^ 63), "BiSS CRC-6 mismatch"
        result.append(data)
    return result


ORACLES["biss_c"] = biss_c


def _endat_crc(bits):
    remainder = 31
    for bit in bits:
        feedback = (remainder >> 4) ^ bit
        remainder = ((remainder << 1) & 31) ^ (11 if feedback else 0)
    return remainder ^ 31


def endat_22(cap, params):
    """HEIDENHAIN EnDat 2.2 Technical Information pp. 8–10, TI TIDUAL5
    §6 Table 4 and Figure 17, and Analog Devices AN-2634, Read Encoder Data.
    """
    half = params["half"]
    result = []
    for edges in _clock_bursts(cap["CLK"], half):
        drive = [cap["BUS"][edge + half // 2] for edge in edges]
        mode = [1, 1, 1, 0, 0, 0]
        header = next((i for i in range(3) if drive[i:i + 6] == mode), None)
        assert header is not None, "EnDat mode 7 must transmit 111000"
        cells = drive[header + 6:]
        assert 1 in cells, "missing EnDat start bit"
        reply = cells[cells.index(1) + 1:]
        # This position-only encoder profile supplies eight position bits.
        # Capture can include the subsequent turnaround to idle low.
        assert len(reply) in (15, 16), "EnDat position response has the wrong length"
        if len(reply) == 16:
            assert not reply[-1], "EnDat data stays active after the CRC"
        flags, position, check = reply[:2], reply[2:10], reply[10:15]
        value = sum(bit << i for i, bit in enumerate(position))
        crc = int("".join(map(str, check)), 2)
        assert crc == _endat_crc(flags + position), "EnDat CRC-5 mismatch"
        result.append(value)
    return result


ORACLES["endat_22"] = endat_22


def pic_icsp(cap, params):
    """Microchip DS41390C §§4.2–4.3, Table 4-1 and Figures 4-1–4-3, 8-8.

    Observe LVP entry and write/address commands while MCLR is low.
    """
    clock, data, reset = (cap[pin] for pin in ("PGC", "PGD", "MCLR"))
    result = []
    sizes = {0x00: 14, 0x02: 14, 0x03: 8, 0x06: 0, 0x16: 0,
             0x08: 0, 0x18: 0, 0x0A: 0, 0x09: 0, 0x0B: 0, 0x11: 0}
    for begin, end, deasserted in _runs(reset):
        if deasserted:
            continue
        edges = [i for i in range(max(1, begin), end) if clock[i - 1] and not clock[i]]
        if not edges:
            continue
        bits = [data[i - 1] for i in edges]

        def lsb(offset, width):
            return sum(bit << i for i, bit in enumerate(bits[offset:offset + width]))

        assert len(bits) >= 33 and lsb(0, 32) == 0x4D434850, "PIC ICSP LVP key"
        index = 33  # Figures 8-8 and 8-9 show 33 clocks for entry.
        while index < len(bits):
            assert index + 6 <= len(bits), "incomplete ICSP command"
            opcode = lsb(index, 5)
            index += 6
            assert opcode in sizes, f"unsupported ICSP command {opcode:#04x}"
            width = sizes[opcode]
            if width:
                assert index + 16 <= len(bits), "incomplete ICSP data word"
                assert lsb(index, 1) == 0 and lsb(index + 1 + width, 15 - width) == 0, (
                    "ICSP data word framing or reserved bits"
                )
                result.append([opcode, lsb(index + 1, width)])
                index += 16
            else:
                result.append([opcode])
    return result


ORACLES["pic_icsp"] = pic_icsp


def hub75(cap, params):
    """Waveshare LED Matrix, Interface Timing and Scanning Principle.

    https://docs.waveshare.com/LED
    Macroblock MBI5124 V0.01, pp. 9–10, Switching Characteristics.
    https://atta.szlcsc.com/upload/public/pdf/source/20211220/CCB3B852691B0283CD7CEB6E22A6A23D.pdf
    Return the six RGB samples per column in R1-first bit order.
    """
    clk, lat, oe = (cap[name] for name in ("CLK", "LAT", "OE_N"))
    rgb = list(zip(*(cap[name] for name in ("R1", "G1", "B1", "R2", "G2", "B2"))))
    address = [a | b << 1 | c << 2 for a, b, c in zip(cap["A"], cap["B"], cap["C"])]
    pixels, transferred = [], []
    last_edge = 0
    displayed = False
    for i in range(1, len(clk)):
        if clk[i] != clk[i - 1]:
            # 20 ns requires two sampled clocks on the 60 MHz core.
            assert not last_edge or i - last_edge >= 2, "HUB75 short CLK phase"
            last_edge = i
            if clk[i]:
                assert i + 1 < len(rgb) and rgb[i - 1] == rgb[i] == rgb[i + 1], (
                    "HUB75 RGB setup/hold violation"
                )
                assert not (lat[i - 1] or lat[i]), "HUB75 LAT overlaps shift edge"
                pixels.append(sum(bit << pos for pos, bit in enumerate(rgb[i])))
        if lat[i] and not lat[i - 1]:
            assert i + 1 < len(lat) and lat[i + 1], "HUB75 short LAT pulse"
            assert len(pixels) == params["width"], f"HUB75 latched {len(pixels)} columns"
            transferred.extend(pixels)
            pixels.clear()
        if lat[i] or address[i] != address[i - 1]:
            assert oe[i] and oe[i - 1], "HUB75 latch or row change while enabled"
        if oe[i - 1] and not oe[i]:
            assert transferred and not lat[i - 1], "HUB75 enabled before latching"
            assert address[i] == params["row"], f"HUB75 enabled row {address[i]}"
            assert i + 2 < len(oe) and not any(oe[i:i + 3]), "HUB75 short OE pulse"
            displayed = True
    assert displayed and not pixels and not lat[-1], "incomplete HUB75 display scan"
    return transferred


ORACLES["hub75"] = hub75


def _mil1553_word(pin, start, data_sync):
    # These capture lanes expose the two logic levels before the bus transceiver.
    half = 30
    assert start + 40 * half <= len(pin), "truncated 1553 word"
    cells = [pin[start + i * half + half // 2] for i in range(40)]
    sync = [0, 0, 0, 1, 1, 1] if data_sync else [1, 1, 1, 0, 0, 0]
    assert cells[:6] == sync, "wrong 1553 sync polarity or width"
    for a, b, _ in _runs(pin[start:start + 40 * half]):
        if a:
            phase = a % half
            assert min(phase, half - phase) <= 2, f"1553 off-grid transition at {a} clocks"
    bits = cells[6::2]
    assert all(a != b for a, b in zip(bits, cells[7::2])), "invalid 1553 Manchester II bit"
    assert sum(bits) % 2 == 1, "1553 odd parity error"
    return sum(bit << (15 - i) for i, bit in enumerate(bits[:16]))


def mil1553(cap, params):
    """MIL-STD-1553B §§4.3.2–4.3.3, figures 2–8.

    https://snebulos.mit.edu/projects/reference/MIL-STD/MIL-STD-1553B.pdf
    Check receive-data and Transmit Status Word transactions on logical pins.
    Return each command, its data words and the responding status word.
    """
    commands, statuses = cap["COMMAND"], cap["STATUS"]
    command_edges = iter(a for a, _, level in _runs(commands) if level and a)
    status_edges = iter(a for a, _, level in _runs(statuses) if level and a)
    words, end = [], None
    for start in command_edges:
        if end is not None:
            if start < end:
                continue
            assert start - end >= 120, "1553 intermessage gap below 4 us"
        command = _mil1553_word(commands, start, False)
        address, transmit, subaddr, count = command >> 11, command & 0x400, command >> 5 & 31, command & 31
        assert address != 31, "broadcast command in addressed 1553 profile"
        words.append(command)
        end = start + 1200
        if subaddr in (0, 31):
            assert transmit and count == 2, "expected 1553 Transmit Status Word mode code"
        else:
            assert not transmit, "expected a BC-to-RT 1553 transfer"
            for _ in range(count or 32):
                words.append(_mil1553_word(commands, end, True))
                end += 1200
        response = next((edge for edge in status_edges if edge >= start), None)
        assert response is not None, "missing 1553 status word"
        turnaround = response + 90 - (end - 30)
        assert 240 <= turnaround <= 720, f"1553 turnaround {turnaround / 60:.3f} us, expected 4–12 us"
        status = _mil1553_word(statuses, response, False)
        assert status >> 11 == address, "1553 status terminal address mismatch"
        assert not status & 0xE0, "1553 reserved status bits set"
        words.append(status)
        end = response + 1200
    assert words, "missing 1553 command"
    assert not any(edge >= end for edge in status_edges), "unsolicited 1553 status"
    return words


ORACLES["mil1553"] = mil1553


def arm_swo_manchester(cap, params):
    """Arm DDI 0314H §11.11, p. 11-19, table 11-11 and figures 11-9–11-10.

    https://documentation-service.arm.com/static/6101719d9ebe3a7dbd3a81ad#page=295
    Decode the matched-clock SWO profile, with one to eight LSB-first bytes
    per block and low idle following the stop symbol.
    """
    pin = cap["SWO"]
    half = params["half"]
    size = params["bytes_per_block"]
    assert 1 <= size <= 8, "SWO block size outside 1–8 bytes"
    assert not pin[0], "SWO must start low"
    result = []
    pos = 0
    for start, _, level in _runs(pin):
        if not level or start < pos:
            continue
        end = start + (16 * size + 4) * half
        assert end <= len(pin), "truncated SWO block"
        cells = [pin[i + half // 2] for i in range(start, end, half)]
        assert cells[:2] == [1, 0], "invalid SWO start symbol"
        assert cells[-2:] == [0, 0], "invalid SWO stop symbol"
        for offset, _, _ in _runs(pin[start:end]):
            phase = offset % half
            assert min(phase, half - phase) <= 1, f"off-grid SWO edge at {offset} clocks"
        for i in range(size):
            first = 2 + i * 16
            a = cells[first:first + 16:2]
            b = cells[first + 1:first + 16:2]
            assert all(x != y for x, y in zip(a, b)), "invalid SWO Manchester symbol"
            result.append(sum(bit << bit_no for bit_no, bit in enumerate(a)))
        pos = end
    assert result, "no SWO Manchester block"
    return result


ORACLES["arm_swo_manchester"] = arm_swo_manchester


def sony_sirc(cap, params):
    """SB-Projects SIRC, Modulation and Protocol sections.

    https://www.sbprojects.net/knowledge/ir/sirc.php
    Decode the baseband IR envelope, including start bursts and repeats.
    """
    unit = 36_000 / params["sim_scale"]
    marks = [(a, b) for a, b, level in _runs(cap["IR_TX"]) if level]
    size = params["bits"]
    assert size in (12, 15, 20), "invalid SIRC word length"
    assert marks and len(marks) % (size + 1) == 0, "incomplete SIRC word"
    result = []
    previous = None
    for i in range(0, len(marks), size + 1):
        start, end = marks[i]
        assert abs(end - start - 4 * unit) <= unit / 2, "SIRC start burst is not 2.4 ms"
        if previous is not None:
            assert abs(start - previous - 75 * unit) <= unit / 2, "SIRC repeat period is not 45 ms"
        previous = start
        value = 0
        for bit, (a, b) in enumerate(marks[i + 1:i + 1 + size]):
            assert abs(a - end - unit) < unit / 2, "SIRC space is not 600 us"
            width = b - a
            nominal = round(width / unit)
            assert nominal in (1, 2) and abs(width - nominal * unit) < unit / 2, "invalid SIRC data burst"
            value |= (nominal - 1) << bit
            end = b
        result.append(value)
    return result


ORACLES["sony_sirc"] = sony_sirc


def kansas_city(cap, params):
    """BYTE, February 1976, pp. 72–73, Audio Cassette Symposium.

    https://isaac.lsu.edu/byte/issues/197602_Byte_Magazine_Vol_00-06_Color_Graphics.pdf#page=74
    CUTS 1200 baud uses the same 1200/2400 Hz tones with one quarter the
    cycles per bit. See Acorn BBC Microcomputer service manual, Cassette interface.
    https://www.retroisle.com/others/acornbbc/OriginalDocs/BBC%20Model%20A%20and%20B%20Service%20manual.pdf#page=29
    Return the bytes in an 8N2 burst, excluding mark leader and trailer.
    """
    runs = list(_runs(cap["FSK"]))
    mark_half = 60_000_000 / (4800 * params["sim_scale"])
    mark_cycles = 2400 // params["rate"]
    # Idle may share the last carrier level. Interior runs must be whole half-periods.
    tones = []
    for a, b, _ in runs[1:-1]:
        duration = b - a
        multiple = round(duration / mark_half)
        assert multiple in (1, 2) and abs(duration - multiple * mark_half) <= 2, (
            f"cassette carrier half-period {duration} clocks"
        )
        tones.append(multiple)
    result = []
    pos = 0
    while pos < len(tones):
        if tones[pos] == 1:
            pos += 1
            continue
        bits = []
        for _ in range(11):
            assert pos < len(tones), "truncated cassette character"
            tone = tones[pos]
            n = 2 * mark_cycles // tone
            assert tones[pos:pos + n] == [tone] * n, "cassette bit has incorrect cycle count"
            bits.append(int(tone == 1))
            pos += n
        assert bits[0] == 0 and bits[-2:] == [1, 1], "cassette character lacks start or stop bits"
        result.append(sum(bit << i for i, bit in enumerate(bits[1:9])))
    assert result, "missing cassette data character"
    return result


ORACLES["kansas_city"] = kansas_city


def smpte_ltc(cap, params):
    """SMPTE ST 12-1:2014 §§8.2, 9.2–9.4, tables 2–5 and figure 1.

    https://pub.smpte.org/pub/st12-1/st0012-1-2014.pdf#page=16
    Decode a continuous forward LTC stream from bit boundaries and mid-bit edges.
    """
    fps = params["fps"]
    half = 60_000_000 / (160 * fps * params["sim_scale"])
    pin = cap["LTC"]
    edges = [a for a, _, _ in _runs(pin) if a]
    assert edges, "no LTC transitions"
    # The digital transport quantizes the clock to an integer number of cycles.
    cells = {0}
    cell = 0
    for a, b in zip(edges, edges[1:]):
        elapsed = b - a
        steps = round(elapsed / half)
        assert steps in (1, 2) and abs(elapsed - steps * half) <= 2, (
            f"LTC transition interval {elapsed} clocks, half-cell {half:.2f} clocks"
        )
        cell += steps
        cells.add(cell)
    words = []
    for base in range(0, cell, 160):
        assert all(base + pos in cells for pos in range(0, 160, 2)), "missing LTC bit boundary"
        bits = [int(base + pos in cells) for pos in range(1, 160, 2)]
        words.append(_ltc_address(bits, fps))
    assert words and len(pin) >= edges[0] + round(160 * len(words) * half), "truncated LTC stream"
    return words


def _ltc_address(bits, fps):
    assert bits[64:] == [0, 0] + [1] * 12 + [0, 1], "invalid forward LTC sync"
    assert bits.count(0) % 2 == 0, "LTC biphase polarity correction check failed"

    def field(start, width):
        return sum(bit << i for i, bit in enumerate(bits[start:start + width]))

    address = []
    for pos, width, limit in ((48, 2, 24), (32, 3, 60), (16, 3, 60), (0, 2, fps)):
        units = field(pos, 4)
        value = field(pos + 8, width) * 10 + units
        assert units <= 9 and value < limit, f"LTC address field out of range: {value}"
        address.append(value)
    assert not bits[10], "drop-frame LTC flag in integer-frame-rate profile"
    groups = sum(field(4 + 8 * i, 4) << (4 * i) for i in range(8))
    return [*address, groups]


ORACLES["smpte_ltc"] = smpte_ltc


def j1850_vpw(cap, params):
    """NXP AN1731 pp. 6–9, figures 2–3 and table 3, transmitter limits.

    https://www.nxp.com/docs/en/application-note/AN1731.pdf
    Decode VPW frames without an in-frame response and verify CRC residue.
    """
    clocks_per_us = 60 / params["sim_scale"]
    runs = iter(_runs(cap["VPW"]))
    a, b, level = next(runs)
    assert not level, "J1850 capture starts with the bus active"
    messages = []
    for a, b, level in runs:
        width = (b - a) / clocks_per_us
        assert level and 182 <= width <= 218, f"J1850 SOF {width:.2f} us, expected 182–218 us"
        octets, value, bits = [], 0, 0
        for a, b, level in runs:
            width = (b - a) / clocks_per_us
            if not level and width >= 280:
                break
            short = 49 <= width <= 79
            assert short or 112 <= width <= 145, f"J1850 data pulse {width:.2f} us"
            value = value << 1 | int(bool(level) == short)
            bits += 1
            if bits == 8:
                octets.append(value)
                value, bits = 0, 0
        else:
            raise AssertionError("J1850 frame lacks the passive EOF/interframe interval")
        assert not bits and len(octets) >= 2, "J1850 frame does not contain whole octets plus CRC"
        crc = 0xFF
        for octet in octets:
            crc ^= octet
            for _ in range(8):
                crc = (crc << 1 & 0xFF) ^ (0x1D if crc & 0x80 else 0)
        assert crc == 0xC4, f"J1850 CRC residue {crc:02X}, expected C4"
        messages.append(octets[:-1])
    assert messages, "no J1850 VPW frame"
    return messages


ORACLES["j1850_vpw"] = j1850_vpw


def _adb_bits(pulses, start, count, tolerance):
    assert start + count < len(pulses), "truncated ADB bit cell"
    value = 0
    for (a, b), (next_a, _) in zip(pulses[start:start + count], pulses[start + 1:start + count + 1]):
        low, cell = b - a, next_a - a
        assert abs(cell / 60 - 100) <= tolerance + 1 / 60, f"ADB bit cell {cell / 60:.2f} us"
        bit = int(2 * low < cell)
        duty = 35 if bit else 65
        assert abs(100 * low - duty * cell) <= 5 * cell + 100, f"ADB low duty {low / cell:.1%}"
        value = value << 1 | bit
    return value


def apple_adb(cap, params):
    """Apple Guide to the Macintosh Family Hardware, 2/e, ch. 8 pp. 313–319.

    https://vintageapple.org/inside_o/pdf/Guide_to_Macintosh_Family_Hardware_2nd_Edition_1990.pdf#page=358
    Decode command and data packets on the resolved bus. Return command,
    data bytes, and service request state for each transaction.
    """
    lows = [(a, b) for a, b, level in _runs(cap["ADB"]) if not level and a]
    assert lows, "ADB bus has no transactions"
    result = []
    pos = 0
    while pos < len(lows):
        assert pos + 9 < len(lows), "truncated ADB command"
        a, b = lows[pos]
        assert abs((b - a) / 60 - 800) <= 24 + 1 / 60, f"ADB attention {(b - a) / 60:.2f} us"
        sync = (lows[pos + 1][0] - b) / 60
        assert abs(sync - 65) <= 1.95 + 1 / 60, f"ADB sync {sync:.2f} us, expected 65 ± 1.95 us"
        command = _adb_bits(lows, pos + 1, 8, 3)
        stop_a, stop_b = lows[pos + 9]
        stop = (stop_b - stop_a) / 60
        srq = 210 <= stop <= 390
        assert srq or abs(stop - 70) <= 2.1 + 1 / 60, f"ADB command stop {stop:.2f} us"
        pos += 10
        data = []
        if pos < len(lows) and lows[pos][1] - lows[pos][0] < 500 * 60:
            turnaround = (lows[pos][0] - stop_b) / 60
            assert 140 <= turnaround <= 260, f"ADB stop-to-start {turnaround:.2f} us"
            operation = command >> 2 & 3
            assert operation in (2, 3), "data following an ADB command other than Talk or Listen"
            tolerance = 3 if operation == 2 else 30
            assert _adb_bits(lows, pos, 1, tolerance) == 1, "ADB data start bit is not one"
            pos += 1
            while pos + 1 < len(lows) and lows[pos + 1][0] - lows[pos][0] <= (100 + tolerance) * 60 + 1:
                assert pos + 8 < len(lows), "truncated ADB data byte"
                data.append(_adb_bits(lows, pos, 8, tolerance))
                pos += 8
            assert 2 <= len(data) <= 8, "ADB data size outside 2–8 bytes"
            stop = (lows[pos][1] - lows[pos][0]) / 60
            stop_tol = 2.1 if operation == 2 else 21
            assert abs(stop - 70) <= stop_tol + 1 / 60, f"ADB data stop {stop:.2f} us"
            pos += 1
        result.append([command, data, int(srq)])
    return result


ORACLES["apple_adb"] = apple_adb


def commodore_iec(cap, params):
    """Commodore 64 Programmer's Reference Guide, pp. 364–365, Fig. 6-4.

    https://www.commodore.ca/manuals/c64_programmers_reference/c64-programmers_reference_guide-06-input_output_guide.pdf#page=30
    Decode LSB-first controller traffic with separate listener DATA capture.
    Return [ATN asserted, EOI, byte] records.
    """
    clk, data, atn, ack = (cap[name] for name in ("CLK", "DATA", "ATN", "ACK"))
    highs = [(a, b) for a, b, level in _runs(clk) if level and a]
    result = []
    i = 0
    while i + 8 < len(highs):
        ready, send = highs[i]
        # The talker's initial clock release precedes the eight bit clocks.
        a, b = highs[i + 1]
        assert a - send >= 20 * 60, "IEC first-bit setup below 20 us"
        attention = int(not atn[a])
        ready_for_data = next((j for j in range(ready, send) if ack[j]), None)
        assert ready_for_data is not None, "IEC listener never ready for data"
        eoi = send - ready_for_data > 200 * 60
        if eoi:
            replies = [(lo + ready_for_data, hi + ready_for_data)
                       for lo, hi, level in _runs(ack[ready_for_data:send]) if not level]
            assert len(replies) == 1, "IEC missing EOI acknowledge"
            low, high = replies[0]
            assert low - ready_for_data >= 200 * 60, "IEC premature EOI acknowledge"
            assert high - low >= 80 * 60, f"IEC EOI hold {(high - low) / 60:.2f} us, minimum 80 us"
            assert send - high <= 60 * 60, "IEC late talker response to EOI"
        value = 0
        for bit, (a, b) in enumerate(highs[i + 1:i + 9]):
            assert b - a >= 20 * 60, f"IEC data-valid interval {(b - a) / 60:.2f} us, minimum 20 us"
            assert all(level == atn[a] for level in atn[a:b]), "IEC ATN changed inside a bit"
            assert int(not atn[a]) == attention, "IEC ATN changed inside a byte"
            assert all(level == data[a] for level in data[a - 20 * 60:b]), "IEC DATA setup or hold"
            value |= data[a] << bit
        release = highs[i + 9][0] if i + 9 < len(highs) else len(clk)
        frame_ack = next((j for j in range(b, min(release, b + 1000 * 60 + 1)) if not ack[j]), None)
        assert frame_ack is not None, "IEC missing frame acknowledge within 1 ms"
        result.append([attention, int(eoi), value])
        i += 9
    assert result and len(highs) - i <= 1, "incomplete IEC byte"
    return result


ORACLES["commodore_iec"] = commodore_iec


def _hdq_octet(pulses, mhz, gauge):
    assert len(pulses) == 8, f"HDQ incomplete {'gauge' if gauge else 'host'} octet"
    one_min, zero_min = (32, 80) if gauge else (0.5, 86)
    for (start, _), (next_start, _) in zip(pulses, pulses[1:]):
        period = (next_start - start) / mhz
        assert period >= 190 and (not gauge or period <= 250), (
            f"HDQ {'gauge' if gauge else 'host'} bit period {period:.2f} us"
        )
    octet = 0
    for bit, (start, end) in enumerate(pulses):
        width = (end - start) / mhz
        assert one_min <= width <= 50 or zero_min <= width <= 145, (
            f"HDQ {'gauge' if gauge else 'host'} bit {bit} low {width:.2f} us"
        )
        octet |= int(width <= 50) << bit
    return octet


def hdq(cap, params):
    """TI bq27000 SLUS556D pp. 4-5 and HDQ interface, pp. 25-26.

    https://www.ti.com/lit/ds/symlink/bq27000.pdf
    TI SLUA408A Fig. 1 and Table 1 clarify the response edge and timing limits.
    https://www.ti.com/lit/an/slua408a/slua408a.pdf
    """
    mhz = int(params["core_mhz"])
    pulses = [(start, end) for start, end, value in _runs(cap["HDQ"]) if not value]
    assert pulses and pulses[0][0] > 0 and pulses[-1][1] < len(cap["HDQ"]), (
        "HDQ capture must start and finish high"
    )
    resets = [i for i, (start, end) in enumerate(pulses) if end - start >= 190 * mhz]
    assert resets and resets[0] == 0, "HDQ missing initial break"
    transactions = []
    for start, end in zip(resets, resets[1:] + [len(pulses)]):
        data = pulses[start + 1:end]
        assert len(data) in (8, 16), f"HDQ transaction has {len(data)} bits"
        recovery = (data[0][0] - pulses[start][1]) / mhz
        assert recovery >= 40, f"HDQ break recovery {recovery:.2f} us"
        command = _hdq_octet(data[:8], mhz, gauge=False)
        decoded = [command]
        write = bool(command & 0x80)
        assert not write or len(data) == 16, "HDQ write missing data"
        if len(data) == 16:
            delay = (data[8][0] - data[7][0]) / mhz
            if write:
                assert delay >= 190, f"HDQ host write data started after {delay:.2f} us"
            else:
                assert 190 <= delay <= 320, f"HDQ read response after {delay:.2f} us"
            decoded.append(_hdq_octet(data[8:], mhz, gauge=not write))
        transactions.append(decoded)
    return transactions


ORACLES["hdq"] = hdq


def _joybus_octets(pulses, start, count):
    octets = []
    for offset in range(start, start + 8 * count, 8):
        octet = 0
        for bit in range(offset, offset + 8):
            fall, rise = pulses[bit]
            low, period = (rise - fall) / 60, (pulses[bit + 1][0] - fall) / 60
            assert 3.5 <= period <= 4.5, f"Joybus bit cell {period:.2f} us"
            assert abs(low - 1) <= 0.5 or abs(low - 3) <= 0.5, f"Joybus data low {low:.2f} us"
            octet = (octet << 1) | int(low < 2)
        octets.append(octet)
    return octets


def joybus(cap, params):
    """250 kbit/s identify/reset and unsupported-command transactions.

    Console Protocols, Electrical Details and N64 Experiment #3, describes
    the asymmetric stop symbols and MSB-first octets.
    https://sites.google.com/site/consoleprotocols/home/nintendo-joy-bus-documentation
    Joypad OS, GameCube Joybus, Timing Requirements, gives the data-cell margin.
    https://docs.joypad.ai/protocols/GAMECUBE_JOYBUS/
    YAGCD section 9.1 lists the two controller identifiers and status octet.
    https://hitmen.c02.at/files/yagcd/yagcd/chap9.html
    """
    signal = cap["JOY"]
    pulses = [(start, end) for start, end, value in _runs(signal) if not value]
    assert pulses and pulses[0][0] > 0 and pulses[-1][1] < len(signal), (
        "Joybus capture must start and finish high"
    )
    commands = []
    offset = 0
    while offset < len(pulses):
        assert len(pulses) - offset >= 9, "Joybus incomplete request"
        command, = _joybus_octets(pulses, offset, 1)
        stop_fall, stop_rise = pulses[offset + 8]
        low = (stop_rise - stop_fall) / 60
        assert abs(low - 1) <= 0.5, f"Joybus console stop low {low:.2f} us"
        commands.append(command)
        offset += 9
        if command in (0x00, 0xFF):
            assert len(pulses) - offset >= 25, "Joybus incomplete identify reply"
            turnaround = (pulses[offset][0] - stop_rise) / 60
            assert 1.5 <= turnaround <= 50, f"Joybus reply after {turnaround:.2f} us"
            hi, lo, _ = _joybus_octets(pulses, offset, 3)
            identity = (hi << 8) | lo
            assert identity == (0x0500 if params["console"] == 64 else 0x0900), (
                f"Joybus controller identifier {identity:#06x}"
            )
            stop_fall, stop_rise = pulses[offset + 24]
            low = (stop_rise - stop_fall) / 60
            assert abs(low - 2) <= 0.5, f"Joybus controller stop low {low:.2f} us"
            offset += 25
        next_fall = pulses[offset][0] if offset < len(pulses) else len(signal)
        assert next_fall - stop_rise >= 1.5 * 60, "Joybus incomplete stop high interval"
    return commands


ORACLES["joybus"] = joybus


def _irig_bcd(symbols, start, widths):
    value = 0
    for position, width in enumerate(widths):
        digit = sum(symbols[start + bit] << bit for bit in range(width))
        assert digit < 10, f"IRIG-B invalid BCD digit at index {start}"
        value += digit * 10 ** position
        start += 5
    return value


def irig_b(cap, params):
    """RCC IRIG 200-16 section 5.3, Fig. 5-2 and Tables 5-4 to 5-6.

    Decode DC level shift B006, with BCD time of year and year.
    Appendix C Table C-1 gives the generator's pulse-to-pulse jitter.
    https://www.trmc.osd.mil/wiki/download/attachments/113019842/200-16_IRIG_Serial_Time_Code_Formats.pdf?api=v2
    """
    khz = int(params["core_khz"])
    signal = cap["IRIG"]
    pulses = [(start, end) for start, end, value in _runs(signal) if value]
    assert pulses and pulses[0][0] > 0 and pulses[-1][1] < len(signal), (
        "IRIG-B capture must start and finish low"
    )
    assert len(pulses) >= 100 and len(pulses) % 100 in (0, 1), (
        f"IRIG-B incomplete frame ({len(pulses)} pulses)"
    )
    frame_end = len(pulses) // 100 * 100
    if frame_end < len(pulses):
        start, end = pulses[-1]
        width = end - start
        assert abs(width - 8 * khz) <= 1, f"IRIG-B next-frame reference is {width / khz:.6f} ms"
    # At most one capture clock of quantization plus the 200 ns jitter.
    tolerance = 1 + khz / 5000
    for (start, _), (next_start, _) in zip(pulses, pulses[1:]):
        period = next_start - start
        assert abs(period - 10 * khz) <= tolerance, f"IRIG-B cell {period / khz:.6f} ms"
    fields = ((1, (4, 3)), (10, (4, 3)), (20, (4, 2)), (30, (4, 4, 2)), (50, (4, 4)))
    data_indices = {
        start + 5 * digit + bit
        for start, widths in fields
        for digit, width in enumerate(widths)
        for bit in range(width)
    }
    markers = {0, *range(9, 100, 10)}
    reserved = set(range(100)) - data_indices - markers
    frames = []
    for frame in range(0, frame_end, 100):
        symbols = []
        for index, (start, end) in enumerate(pulses[frame:frame + 100]):
            width = end - start
            if index in markers:
                assert abs(width - 8 * khz) <= 1, f"IRIG-B marker {index} is {width / khz:.6f} ms"
            else:
                assert abs(width - 2 * khz) <= 1 or abs(width - 5 * khz) <= 1, (
                    f"IRIG-B data pulse {index} is {width / khz:.6f} ms"
                )
            symbols.append(int(width > 3.5 * khz))
        second, minute, hour, day, year = [_irig_bcd(symbols, start, widths) for start, widths in fields]
        assert second <= 60 and minute < 60 and hour < 24 and 1 <= day <= 365 + (year % 4 == 0), (
            f"IRIG-B invalid time {[second, minute, hour, day, year]}"
        )
        nonzero = sorted(i for i in reserved if symbols[i])
        assert not nonzero, f"IRIG-B nonzero index marker(s) {nonzero}"
        frames.append([second, minute, hour, day, year])
    return frames


ORACLES["irig_b"] = irig_b


def nec_acquisition(cap, params):
    """Check the standard NEC leader and the first data mark at 60 MHz."""
    signal = cap["IR_TX"]
    marks = ((start, end) for start, end, level in _runs(signal) if level)
    leader = next(marks, None)
    assert leader is not None, "NEC: missing leader mark"
    leader_start, leader_end = leader
    assert 486000 <= leader_end - leader_start <= 594000, "NEC: invalid leader mark"
    data_mark = next(marks, None)
    assert data_mark is not None, "NEC: missing first data mark"
    mark_start, mark_end = data_mark
    assert 243000 <= mark_start - leader_end <= 297000, "NEC: invalid leader space"
    assert 30375 <= mark_end - mark_start <= 37125, "NEC: invalid first data mark"
    return ["leader", "data mark"]


ORACLES["nec_acquisition"] = nec_acquisition


def onewire_presence(cap, params):
    """Qualify a DS18B20 standard-speed reset and presence pulse at 60 MHz."""
    signal = cap["DQ"]
    lows = ((start, end) for start, end, level in _runs(signal) if not level and end < len(signal))
    reset = next(((start, end) for start, end in lows if end - start >= 480 * 60), None)
    assert reset is not None, "1-Wire: no complete reset pulse"
    presence = next(lows, None)
    assert presence is not None, "1-Wire: no presence pulse"
    start, end = presence
    assert 15 * 60 <= start - reset[1] <= 60 * 60, "1-Wire: presence start out of range"
    assert 60 * 60 <= end - start <= 240 * 60, "1-Wire: presence width out of range"
    return ["presence"]


ORACLES["onewire_presence"] = onewire_presence
