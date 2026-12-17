# SPDX-License-Identifier: Apache-2.0
import pytest

from spec_oracles import _hdlc_fcs, arinc429, hdlc, iso7816_t0
from spec_oracles import debugwire, iolink, irda_sir, pdm, psx, sgpio, updi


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
    assert hdlc(cap, {"period": 16}) == [[255, 255]]


def test_arinc429_label_parity_and_null_gap():
    # Attachment 6 Table 6-18 label 260 has bits 1–8 of 10110000.
    # Use SDI 1 and zero data so there are four ones before parity.
    word = "10110000" + "10" + "0" * 21 + "1"

    def capture(bits, gap):
        hi, lo = [0] * 16, [0] * 16
        for _ in range(2):
            for bit in map(int, bits):
                hi.extend([bit] * 8 + [0] * 8)
                lo.extend([1 - bit] * 8 + [0] * 8)
            hi.extend([0] * gap)
            lo.extend([0] * gap)
        return {"HI": hi, "LO": lo}

    assert arinc429(capture(word, 64), {"period": 16}) == [[0x100 | 0o260, 1]] * 2
    assert arinc429(capture(word[:-1] + "0", 64), {"period": 16}) == [[0x100 | 0o260, 0]] * 2
    with pytest.raises(AssertionError, match="interword gap"):
        arinc429(capture(word, 48), {"period": 16})


def test_irda_sir_fig13_pulse_encoding():
    # Start, data 0xAA LSB first, stop. Optical pulses encode the zeros.
    line = [0] * 520
    for symbol in "0010101011":
        line.extend(([1] * 98 + [0] * 422) if symbol == "0" else [0] * 520)
    assert irda_sir({"IR_TX": line}, {"period": 520}) == [0xAA]
    line[520 + 9 * 520:520 + 9 * 520 + 98] = [1] * 98
    with pytest.raises(AssertionError, match="data grid"):
        irda_sir({"IR_TX": line}, {"period": 520})


def test_pdm_rising_channel_from_figure_7_15():
    # D1 alternates 1 then 0. The intervening opposite-edge channel is 0.
    clock = [0, 0, 1, 1, 0, 0, 1, 1, 0]
    mic1 = [1, 1, 1, 1, 0, 0, 0, 0, 0]
    mic2 = [0] * len(clock)
    assert pdm({"CLK": clock, "DOUT": mic1, "DIN": mic2}, {"bits": 2}) == [[2], [0]]
    mic1[2] = 0
    with pytest.raises(AssertionError, match="sampling edge"):
        pdm({"CLK": clock, "DOUT": mic1, "DIN": mic2}, {"bits": 2})


def test_sgpio_figure6_last_clock_marker():
    data = [1, 0, 1, 0, 1, 1, 0, 0, 0, 1, 0, 0]
    load = [0] * 11 + [1]
    cap = {"SCLK": [1, 0] * 12,
           "SLOAD": [bit for bit in load for _ in range(2)],
           "SDOUT": [bit for bit in data for _ in range(2)]}
    assert sgpio(cap, {"slots": 4}) == [0b101011000100]
    cap["SLOAD"][-1] = 0
    with pytest.raises(AssertionError, match="before SLoad"):
        sgpio(cap, {"slots": 4})


def test_psx_spx_address_byte_and_read_command():
    # PSX-SPX shows 01h on CMD LSB first, followed by read command 42h.
    bits = [int(bit) for bit in "1000000001000010"]
    clk = [1, 1] + [level for _ in bits for level in (0, 0, 1, 1)] + [1]
    cmd = [1, 1] + [bit for bit in bits for _ in range(4)] + [1]
    att = [1] + [0] * (len(clk) - 2) + [1]
    assert psx({"CLK": clk, "ATT": att, "CMD": cmd}, {}) == [1, 0x42]
    cmd[4] = 0
    with pytest.raises(AssertionError, match="sampling edge"):
        psx({"CLK": clk, "ATT": att, "CMD": cmd}, {})


def _async_line(values, period, parity=0, stops=1):
    line = [1] * period
    for value in values:
        bits = [0] + [(value >> i) & 1 for i in range(8)]
        if parity:
            bits.append(value.bit_count() % 2)
        bits.extend([1] * stops)
        line.extend(bit for bit in bits for _ in range(period))
    return line


def test_iolink_type0_write_with_annex_a_checksum():
    # Figure A.5 master write, with 0x52 ^ 0x21 ^ 0x55 = 0x26.
    # Equation A.1 compresses 0x26 to 010111.
    period = 1562
    wake = [1] + [0] * 4800
    capture = wake + _async_line([0x21, 0x17, 0x55], period, parity=1)
    assert iolink({"CQ_OUT": capture}, {"period": period}) == [
        ["wurq"], [0, 0x21, 0x55]
    ]
    capture = wake + _async_line([0x21, 0x16, 0x55], period, parity=1)
    with pytest.raises(AssertionError, match="CK6"):
        iolink({"CQ_OUT": capture}, {"period": period})

    # Figure A.7 multi-octet page write. With data [0x55, 0x01],
    # the XOR is 0x67 and CK6 is 0x1E even though the padding is invalid.
    capture = wake + _async_line([0x21, 0x5E, 0x55, 0x01], period, parity=1)
    with pytest.raises(AssertionError, match="padding"):
        iolink({"CQ_OUT": capture}, {"period": period})


def test_updi_break_synch_and_cs_command_formats():
    period = 32
    initial = [1] * period + [0] * (12 * period)
    data = [0x55, 0xC2, 0x19, 0x55, 0x82, 0x19]
    line = initial + _async_line(data, period, parity=1, stops=2)
    assert updi({"UPDI": line}, {"period": period}) == [
        ["break"], ["stcs", 2, 0x19], ["ldcs", 2, 0x19]
    ]
    data[3] = 0x54
    with pytest.raises(AssertionError, match="without SYNCH"):
        updi({"UPDI": initial + _async_line(data, period, parity=1, stops=2)},
             {"period": period})


def test_debugwire_break_reply_and_signature_read():
    period = 32
    initial = [1] * period + [0] * (12 * period)
    # Standard AVR signature for ATtiny85 is 1E 93 0B. F3 returns the last two bytes.
    line = initial + _async_line([0x55, 0xF3, 0x93, 0x0B], period)
    assert debugwire({"DW": line}, {"period": period}) == [
        ["break", 0x55], [0xF3, 0x93, 0x0B]
    ]
    with pytest.raises(AssertionError, match="BREAK reply"):
        debugwire({"DW": initial + _async_line([0xAA], period)}, {"period": period})


def test_sent_figure_5_2_1_and_appendix_b():
    from spec_oracles import _sent_crc, sent

    # Appendix B.1 uses the same six nibbles for the two calculation methods.
    assert _sent_crc([7, 4, 8, 7, 4, 8], legacy=True) == 5
    assert _sent_crc([7, 4, 8, 7, 4, 8], legacy=False) == 3
    # Figure 5.2.1-1 includes the falling edge at the start of the pause.
    ticks = [56, 12, 27, 17, 22, 14, 20, 12, 21]
    line = [1] + [level for period in ticks for level in [0] * 50 + [1] * (10 * period - 50)]
    params = {"tick_clocks": 10, "legacy": 0}
    assert sent({"SENT": line + [0] * 50}, params) == [0x0F5A280]
    with pytest.raises(AssertionError, match="CRC mismatch"):
        sent({"SENT": line + [1] * 10 + [0] * 50}, params)


def test_dshot_documented_frame():
    from spec_oracles import dshot

    # Throttle 1046 and telemetry clear: 0x82C, XOR checksum 6.
    def capture(word):
        line = [0] * 100
        for bit in f"{word:016b}":
            high = 75 if bit == "1" else 38
            line.extend([1] * high + [0] * (100 - high))
        return {"DSHOT": line}

    assert dshot(capture(0x82C6), {"rate": 600}) == [0x82C]
    with pytest.raises(AssertionError, match="checksum"):
        dshot(capture(0x82C7), {"rate": 600})


def test_rc_ppm_eight_channel_trainer_frame():
    from spec_oracles import rc_ppm

    channels = [1000, 1500, 2000, 1500, 1500, 1500, 1500, 1500]
    sync = 22500 - sum(channels)
    marker = [1] * (300 * 60)
    line = [0]
    for duration in [*channels, sync]:
        line.extend(marker + [0] * ((duration - 300) * 60))
    assert rc_ppm({"PPM": line + marker}, {"frame_us": 22500}) == channels
    with pytest.raises(AssertionError, match="frame period"):
        rc_ppm({"PPM": line + [0] * 120 + marker}, {"frame_us": 22500})


def test_ssi_figure_2_position_transfer():
    from spec_oracles import ssi

    # Gray position five is 0111. Idle data is high, and the final bit
    # stays valid through the sample before the monoflop timeout.
    clk, data = [1] * 20, [1] * 20
    for bit in [0, 1, 1, 1]:
        clk.extend([0] * 4 + [1] * 4)
        data.extend([data[-1]] * 4 + [bit] * 4)
    clk.extend([1] * 20)
    data.extend([0] * 12 + [1] * 8)
    params = {"half": 4, "bits": 4, "gray": 1}
    assert ssi({"CLK": clk, "DATA": data}, params) == [5]
    with pytest.raises(AssertionError, match="timeout inside"):
        ssi({"CLK": clk, "DATA": data}, {**params, "bits": 5})



def test_lcd_8080_write_strobe():
    from spec_oracles import lcd_8080

    cap = {"CS": [1, 0, 0, 0, 0, 1], "DC": [0] * 6,
           "WR": [1, 1, 0, 0, 1, 1], "RD": [1] * 6}
    for index in range(8):
        cap[f"D{index}"] = [(0x3A >> index) & 1] * 6
        cap[f"R{index}"] = [0] * 6
    assert lcd_8080(cap, {}) == [0x3A]
    cap["D1"][4] = 0
    with pytest.raises(AssertionError, match="data hold"):
        lcd_8080(cap, {})


def test_10base_t_manchester_and_ethernet_fcs():
    from spec_oracles import _ethernet_fcs, tenbase_t

    # CRC-32/ISO-HDLC check value for the ASCII test string.
    assert _ethernet_fcs(b"123456789") == bytes.fromhex("2639f4cb")
    frame = bytes.fromhex("020000000001020000000002002e") + bytes(46)
    def capture(fcs):
        packet = bytes([0x55] * 7 + [0xD5]) + frame + fcs
        line = [0] * 12
        for octet in packet:
            for i in range(8):
                bit = (octet >> i) & 1
                line.extend([1 - bit] * 3 + [bit] * 3)
        line.extend([1] * 24)
        return {"TXP": line, "TXM": [1 - bit for bit in line]}

    assert tenbase_t(capture(_ethernet_fcs(frame)), {"half": 3}) == [frame.hex()]
    with pytest.raises(AssertionError, match="FCS mismatch"):
        tenbase_t(capture(bytes(4)), {"half": 3})


def test_biss_c_zero_channel_and_inverted_crc():
    from spec_oracles import biss_c

    # With the AN3 zero preset, an all-zero data channel has an all-one
    # wire CRC after inversion. Figure 7 begins LAT, ACK, STR, CDS.
    symbols = [1, 0, 1, 0] + [0] * 6 + [1] * 6 + [0]
    clock, serial = [1] * 8, [1] * 8
    for bit in symbols:
        clock.extend([0] * 3 + [1] * 3)
        serial.extend([serial[-1]] + [bit] * 5)
    clock.extend([1] * 12)
    serial.extend([0] * 6 + [1] * 6)
    assert biss_c({"MA": clock, "SLO": serial}, {"half": 3, "bits": 17}) == [0]
    serial[-18] = 0
    with pytest.raises(AssertionError, match="CRC-6"):
        biss_c({"MA": clock, "SLO": serial}, {"half": 3, "bits": 17})


def test_endat_mode7_position_and_crc():
    from spec_oracles import endat_22

    # Two flags then position 0b100 in LSB-first order. With preset
    # 11111, polynomial 101011 gives remainder 00010 before inversion.
    symbols = [1, 1, 1, 0, 0, 0, 0, 1, 0, 1] + [0, 0, 1, 0, 0, 0, 0, 0] + [1, 1, 1, 0, 1]
    clock, serial = [1] * 8, [0] * 8
    for bit in symbols:
        clock.extend([0] * 3 + [1] * 3)
        serial.extend([bit] * 6)
    clock.extend([1] * 12)
    serial.extend([0] * 12)
    cap = {"CLK": clock, "BUS": serial}
    assert endat_22(cap, {"half": 3}) == [4]
    serial[-14] ^= 1
    with pytest.raises(AssertionError, match="CRC-5"):
        endat_22(cap, {"half": 3})


def test_pic_icsp_lvp_key_and_table_4_1():
    from spec_oracles import pic_icsp

    # DS41390C §4.2 MCHP key LSB first, then Figure 4-2 load data
    # and Table 4-1 increment address. Bit five of the command is ignored.
    bits = [(0x4D434850 >> i) & 1 for i in range(32)]
    bits.append(0)
    bits.extend([0, 1, 0, 0, 0, 1])
    bits.extend([0, 1] + [0] * 14)
    bits.extend([0, 1, 1, 0, 0, 0])
    cap = {"PGC": [1, 0] * len(bits), "MCLR": [0] * (2 * len(bits)),
           "PGD": [bit for bit in bits for _ in range(2)]}
    assert pic_icsp(cap, {}) == [[2, 1], [6]]
    cap["PGD"][0] ^= 1
    with pytest.raises(AssertionError, match="LVP key"):
        pic_icsp(cap, {})


def test_hub75_panel_scan():
    from spec_oracles import hub75

    cap = {name: [0] * 24 for name in ("R1", "G1", "B1", "R2", "G2", "B2", "CLK", "LAT", "A", "B", "C")}
    cap["A"] = [1] * 24
    cap["OE_N"] = [1] * 18 + [0] * 4 + [1] * 2
    cap["CLK"][4:7] = cap["CLK"][10:13] = [1] * 3
    cap["LAT"][15:17] = [1, 1]
    cap["R1"][3:6] = cap["B2"][9:12] = [1] * 3
    params = {"width": 2, "row": 1}
    assert hub75(cap, params) == [1, 32]
    cap["B2"][9] = 0
    with pytest.raises(AssertionError, match="setup/hold"):
        hub75(cap, params)


def _test_1553_word(word, data_sync=False):
    sync = [0, 0, 0, 1, 1, 1] if data_sync else [1, 1, 1, 0, 0, 0]
    bits = [word >> bit & 1 for bit in range(15, -1, -1)] + [1 - word.bit_count() % 2]
    cells = sync + [level for bit in bits for level in (bit, 1 - bit)]
    return [level for level in cells for _ in range(30)]


def test_mil1553_receive_and_status():
    from spec_oracles import mil1553

    command, data, status = 0x1841, 0xA631, 0x1800
    bc = [0] * 60 + _test_1553_word(command) + _test_1553_word(data, True) + [0] * 1600
    rt = [0] * 2700 + _test_1553_word(status) + [0] * 160
    assert mil1553({"COMMAND": bc, "STATUS": rt}, {}) == [command, data, status]
    rt[-220:-160] = [1 - level for level in rt[-220:-160]]
    with pytest.raises(AssertionError, match="odd parity"):
        mil1553({"COMMAND": bc, "STATUS": rt}, {})


def test_arm_swo_manchester_block():
    from spec_oracles import arm_swo_manchester

    half = 20
    cells = [1, 0] + [level for i in range(8) for bit in [0xA6 >> i & 1] for level in (bit, 1 - bit)]
    cells += [0, 0]
    params = {"half": half, "bytes_per_block": 1}

    def capture():
        return {"SWO": [level for level in [0] + cells + [0] for _ in range(half)]}

    assert arm_swo_manchester(capture(), params) == [0xA6]
    cells[2] = cells[3]
    with pytest.raises(AssertionError, match="Manchester symbol"):
        arm_swo_manchester(capture(), params)


def test_sony_sirc_word_and_space():
    from spec_oracles import sony_sirc

    signal = [0] * 20 + [1] * 2400
    for i in range(12):
        signal += [0] * 600 + [1] * (1200 if 0xA63 >> i & 1 else 600)
    signal += [0] * 900
    params = {"bits": 12, "sim_scale": 60}
    assert sony_sirc({"IR_TX": signal}, params) == [0xA63]
    signal[2420:2420] = [0] * 400
    with pytest.raises(AssertionError, match="SIRC space"):
        sony_sirc({"IR_TX": signal}, params)


@pytest.mark.parametrize('rate', [300, 1200])
def test_kansas_city_cycles_and_stop(rate):
    from spec_oracles import kansas_city

    def capture(stop):
        signal = [0] * 1234
        for bit in [1, 1, 0] + [0xA6 >> i & 1 for i in range(8)] + stop + [1, 1]:
            half = 500 if bit else 1000
            signal.extend(([1] * half + [0] * half) * ((2400 if bit else 1200) // rate))
        return {"FSK": signal + [0] * 1200}

    params = {"rate": rate, "sim_scale": 25}
    assert kansas_city(capture([1, 1]), params) == [0xA6]
    with pytest.raises(AssertionError, match="stop bits"):
        kansas_city(capture([0, 1]), params)


def test_smpte_ltc_sync_and_biphase():
    from spec_oracles import smpte_ltc

    def capture(*words):
        pin, level = [0] * 100, 0
        for frame, sync in words:
            bits = [frame] + [0] * 63 + sync
            bits[27] = bits.count(0) % 2
            for bit in bits:
                level ^= 1
                pin.extend([level] * 625)
                level ^= bit
                pin.extend([level] * 625)
        return {"LTC": pin + [level] * 2000}

    sync = [0, 0] + [1] * 12 + [0, 1]
    params = {"fps": 30, "sim_scale": 20}
    assert smpte_ltc(capture((0, sync), (1, sync)), params) == [[0, 0, 0, 0, 0], [0, 0, 0, 1, 0]]
    corrupt = sync[:]
    corrupt[-2] = 1
    with pytest.raises(AssertionError, match="forward LTC sync"):
        smpte_ltc(capture((0, sync), (1, corrupt)), params)


def test_j1850_vpw_frame_and_crc():
    from spec_oracles import j1850_vpw

    def capture(octets):
        signal = [0] * 300 + [1] * 200
        index = 0
        for octet in octets:
            for bit in range(7, -1, -1):
                level = index % 2
                width = 64 if level == (octet >> bit & 1) else 128
                signal.extend([level] * width)
                index += 1
        return {"VPW": signal + [0] * 300}

    params = {"sim_scale": 60}
    assert j1850_vpw(capture([0x68, 0x49, 0x6A, 0x01, 0xB8]), params) == [[0x68, 0x49, 0x6A, 0x01]]
    with pytest.raises(AssertionError, match="CRC residue"):
        j1850_vpw(capture([0x68, 0x49, 0x6A, 0x01, 0xB9]), params)


def test_apple_adb_listen_with_data():
    from spec_oracles import apple_adb

    def cells(bits):
        return [level for bit in bits for level in [0] * (35 if bit == '1' else 65) + [1] * (65 if bit == '1' else 35)]

    signal = [1] * 10 + [0] * 800 + [1] * 65 + cells('00101010')
    signal += [0] * 70 + [1] * 200 + cells('10111001101011010')
    signal += [0] * 70 + [1] * 400
    cap = {"ADB": [level for level in signal for _ in range(60)]}
    assert apple_adb(cap, {}) == [[0x2A, [0x73, 0x5A], 0]]
    cap["ADB"][810 * 60:810 * 60] = [1] * (10 * 60)
    with pytest.raises(AssertionError, match="ADB sync 75"):
        apple_adb(cap, {})


def test_commodore_iec_byte_and_setup():
    from spec_oracles import commodore_iec

    cap = {name: [] for name in ("ATN", "CLK", "DATA", "ACK")}

    def hold(us, clk, data, ack=1):
        for name, level in zip(cap, (0, clk, data, ack)):
            cap[name].extend([level] * (60 * us))

    hold(50, 0, 1, 0)
    hold(40, 1, 1)
    for bit in range(8):
        value = 0x28 >> bit & 1
        hold(30, 0, value)
        hold(30, 1, value)
    hold(20, 0, 0, 0)
    hold(100, 1, 1)
    assert commodore_iec(cap, {}) == [[1, 0, 0x28]]
    cap["DATA"][(50 + 40 + 30) * 60 - 1] ^= 1
    with pytest.raises(AssertionError, match="DATA setup"):
        commodore_iec(cap, {})


def test_hdq_bq27000_read_write_and_timeout():
    from spec_oracles import hdq

    def octet(value, one, zero):
        signal = []
        for bit in range(8):
            low = one if value >> bit & 1 else zero
            signal.extend([0] * low + [1] * (200 - low))
        return signal

    def capture(delay):
        reset = [0] * 200 + [1] * 40
        return {"HDQ": ([1] * 10 + reset + octet(0xA1, 40, 120)
                        + octet(0xA5, 40, 120) + reset + octet(0x21, 40, 120)
                        + [1] * delay + octet(0xA5, 32, 80)
                        + reset + octet(0x7F, 40, 120) + [1] * 500)}

    assert hdq(capture(120), {"core_mhz": 1}) == [[0xA1, 0xA5], [0x21, 0xA5], [0x7F]]
    with pytest.raises(AssertionError, match="HDQ read response after 321"):
        hdq(capture(121), {"core_mhz": 1})


@pytest.mark.parametrize("console, identity", [(64, "050001"), (0, "090003")])
def test_joybus_probe_and_stop_symbols(console, identity):
    from spec_oracles import joybus

    def data(octets):
        signal = []
        for octet in octets:
            for bit in f"{octet:08b}":
                low = 1 if bit == "1" else 3
                signal.extend([0] * low + [1] * (4 - low))
        return signal

    def capture(stop):
        us = ([1] * 9 + data([0xFF]) + [0] + [1] * 4
              + data(bytes.fromhex(identity)) + [0] * stop + [1] * 12
              + data([0x55]) + [0] + [1] * 12)
        return {"JOY": [level for level in us for _ in range(60)]}

    assert joybus(capture(2), {"console": console}) == [0xFF, 0x55]
    with pytest.raises(AssertionError, match="Joybus controller stop low 1"):
        joybus(capture(1), {"console": console})


def test_irig_b_b006_time_of_year():
    from spec_oracles import irig_b

    def capture(one_indices):
        marker_indices = {0, *range(9, 100, 10), 100}
        signal = [0] * 5
        for index in range(101):
            width = 8 if index in marker_indices else 5 if index in one_indices else 2
            signal.extend([1] * (width * 10) + [0] * ((10 - width) * 10))
        return {"IRIG": signal}

    # 042 s, 18 min, 21 h, day 173, year 26.
    ones = {2, 8, 13, 15, 20, 26, 30, 31, 35, 36, 37, 40, 51, 52, 56}
    assert irig_b(capture(ones), {"core_khz": 10}) == [[42, 18, 21, 173, 26]]
    with pytest.raises(AssertionError, match=r"nonzero index marker\(s\) \[54\]"):
        irig_b(capture(ones | {54}), {"core_khz": 10})
    bad_period = capture(ones)
    bad_period["IRIG"][100:100] = [0, 0]
    with pytest.raises(AssertionError, match="IRIG-B cell"):
        irig_b(bad_period, {"core_khz": 10})
