# SPDX-License-Identifier: Apache-2.0
# Unit tests for the WEAVE pool / data blocks (M2). Each test runs against one
# block as the toplevel; run_blocks.py builds and runs them all.
# Oracles are written from the line-code / CRC definitions, not from the RTL.

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, ReadOnly, Timer


async def setup(dut, **cfg):
    for k, v in cfg.items():
        getattr(dut, k).value = v
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 1)


async def pulse(dut, sig, n=1):
    getattr(dut, sig).value = 1
    await ClockCycles(dut.clk, n)
    getattr(dut, sig).value = 0


def zero(dut, *names):
    for n in names:
        getattr(dut, n).value = 0


# ---------------------------------------------------------------- CRC
def crc_ref(data, width, poly, init, refin, refout, xorout):
    """Textbook bitwise CRC (Williams' model)."""
    mask = (1 << width) - 1
    c = init
    for byte in data:
        if refin:
            byte = int(f"{byte:08b}"[::-1], 2)
        for i in range(7, -1, -1):
            fb = ((byte >> i) & 1) ^ ((c >> (width - 1)) & 1)
            c = ((c << 1) & mask) ^ (poly if fb else 0)
    if refout:
        c = int(f"{c:0{width}b}"[::-1], 2)
    return c ^ xorout


CRCS = [  # name, width, poly, init, refin, refout, xorout, check("123456789")
    ("CRC-16/CCITT-FALSE", 16, 0x1021, 0xFFFF, False, False, 0x0000, 0x29B1),
    ("CRC-32/ISO-HDLC", 32, 0x04C11DB7, 0xFFFFFFFF, True, True, 0xFFFFFFFF, 0xCBF43926),
    ("CRC-5/USB", 5, 0x05, 0x1F, True, True, 0x1F, 0x19),
    ("CRC-8/SAE-J1850", 8, 0x1D, 0xFF, False, False, 0xFF, 0x4B),
    ("CRC-15/CAN", 15, 0x4599, 0x0000, False, False, 0x0000, 0x059E),
    ("CRC-16/USB", 16, 0x8005, 0xFFFF, True, True, 0xFFFF, 0xB4C8),
]


@cocotb.test()
async def test_blk_crc(dut):
    await setup(dut, clear=0, bit_in=0, bit_valid=0, shift_out=0)
    msg = b"123456789"
    for name, w, poly, init, refin, refout, xo, check in CRCS:
        assert crc_ref(msg, w, poly, init, refin, refout, xo) == check, name  # oracle self-check
        dut.cfg_width.value = w % 32
        dut.cfg_poly.value = poly
        dut.cfg_init.value = init
        dut.cfg_xorout.value = xo
        dut.cfg_refout.value = int(refout)
        dut.cfg_check.value = 0
        await pulse(dut, "clear")
        for byte in msg:
            order = range(8) if refin else range(7, -1, -1)   # wire order
            for i in order:
                dut.bit_in.value = (byte >> i) & 1
                await pulse(dut, "bit_valid")
        await ReadOnly()
        got = int(dut.crc_out.value)
        assert got == check, f"{name}: got {got:#x} want {check:#x}"
        await RisingEdge(dut.clk)
        # shift the CRC out serially (non-reflected only: MSB first of crc^xorout)
        if not refout:
            bits = []
            for _ in range(w):
                await ReadOnly()
                bits.append(int(dut.bit_out.value))
                await RisingEdge(dut.clk)
                dut.shift_out.value = 1
                await RisingEdge(dut.clk)
                dut.shift_out.value = 0
            assert int("".join(map(str, bits)), 2) == check, name
        dut._log.info(f"{name} ok ({check:#x})")
    # residue check: CRC-16/CCITT-FALSE over msg + crc gives 0 (xorout 0)
    dut.cfg_width.value = 16; dut.cfg_poly.value = 0x1021; dut.cfg_init.value = 0xFFFF
    dut.cfg_xorout.value = 0; dut.cfg_refout.value = 0; dut.cfg_check.value = 0
    await pulse(dut, "clear")
    for byte in msg + bytes([0x29, 0xB1]):
        for i in range(7, -1, -1):
            dut.bit_in.value = (byte >> i) & 1
            await pulse(dut, "bit_valid")
    await ClockCycles(dut.clk, 2)
    assert dut.crc_ok.value == 1


# ---------------------------------------------------------------- NRZI
@cocotb.test()
async def test_blk_nrzi(dut):
    await setup(dut, clear=0, bit_in=0, bit_valid=0, cfg_toggle_on=0, cfg_idle=1)
    for toggle_on in (0, 1):
        dut.cfg_toggle_on.value = toggle_on
        await pulse(dut, "clear")
        bits = [random.getrandbits(1) for _ in range(64)]
        # encode
        lvl, line = 1, []
        for b in bits:
            if b == toggle_on:
                lvl ^= 1
            line.append(lvl)
        got = []
        for b in bits:
            dut.bit_in.value = b
            await pulse(dut, "bit_valid")
            await ReadOnly()
            got.append(int(dut.level.value))
            await RisingEdge(dut.clk)
        assert got == line, f"encode toggle_on={toggle_on}"
        # decode the line back
        await pulse(dut, "clear")
        dec = []
        for l in line:
            dut.bit_in.value = l
            await pulse(dut, "bit_valid")
            await ReadOnly()
            assert dut.out_valid.value == 1
            dec.append(int(dut.bit_out.value))
            await RisingEdge(dut.clk)
        assert dec == bits, f"decode toggle_on={toggle_on}"


# ---------------------------------------------------------------- bit stuffing
def stuff_ref(bits, n, val, anyv):
    out, run, last = [], 0, None
    for b in bits:
        out.append(b)
        if anyv:
            run = run + 1 if b == last else 1
        else:
            run = run + 1 if b == val else 0
        last = b
        if run == n:
            s = 1 - b
            out.append(s)
            last = s
            run = 1 if anyv else (1 if s == val else 0)
    return out


async def stuff_tx(dut, bits):
    """Send bits through the TX stuffer, honouring `stall`; return the line bits."""
    out, i = [], 0
    await RisingEdge(dut.clk)
    while True:
        await ReadOnly()
        stall = int(dut.stall.value)
        if i >= len(bits) and not stall:
            break
        await Timer(1, unit="ns")
        dut.bit_in.value = bits[i] if i < len(bits) else 0
        dut.bit_valid.value = 1
        await RisingEdge(dut.clk)
        dut.bit_valid.value = 0
        await ReadOnly()
        if dut.out_valid.value == 1:
            out.append(int(dut.bit_out.value))
        await Timer(1, unit="ns")
        if not stall:
            i += 1
    await RisingEdge(dut.clk)
    return out


@cocotb.test()
async def test_blk_stuff(dut):
    await setup(dut, clear=0, bit_in=0, bit_valid=0, inhibit=0, cfg_rx=0, cfg_n=6, cfg_val=1, cfg_any=0)
    for n, val, anyv in ((6, 1, 0), (5, 0, 1)):   # USB, CAN
        dut.cfg_n.value = n; dut.cfg_val.value = val; dut.cfg_any.value = anyv
        bits = [1] * 13 + [random.getrandbits(1) for _ in range(40)] + [0] * 11
        want = stuff_ref(bits, n, val, anyv)
        dut.cfg_rx.value = 0
        await pulse(dut, "clear")
        got = await stuff_tx(dut, bits)
        assert got == want, f"TX n={n}: {got} != {want}"
        # RX: destuff the stuffed stream
        dut.cfg_rx.value = 1
        await pulse(dut, "clear")
        dec, errs = [], 0
        for b in want:
            dut.bit_in.value = b
            await pulse(dut, "bit_valid")
            await ReadOnly()
            if dut.out_valid.value == 1:
                dec.append(int(dut.bit_out.value))
            errs += int(dut.stuff_err.value)
            await RisingEdge(dut.clk)
        assert dec == bits and errs == 0, f"RX n={n}"
    # RX error: USB, 7 ones in a row
    dut.cfg_n.value = 6; dut.cfg_val.value = 1; dut.cfg_any.value = 0; dut.cfg_rx.value = 1
    await pulse(dut, "clear")
    errs = 0
    for b in [0] + [1] * 7:
        dut.bit_in.value = b
        await pulse(dut, "bit_valid")
        await ReadOnly()
        errs += int(dut.stuff_err.value)
        await RisingEdge(dut.clk)
    assert errs == 1


# ---------------------------------------------------------------- biphase family
def bp_encode(mode, pol, bits, idle):
    """Half-cell levels from the code definitions."""
    lvl, prev, cells = idle, 0, []
    for b in bits:
        if mode == 0:        # Manchester: pol 0 = Thomas (1 -> high-low), pol 1 = IEEE (1 -> low-high)
            first = b ^ pol
            second = 1 - first
        elif mode == 1:      # biphase-mark: transition at every bit start, and mid-bit for 1
            first = 1 - lvl
            second = 1 - first if b else first
        elif mode == 2:      # biphase-space: transition at every bit start, and mid-bit for 0
            first = 1 - lvl
            second = first if b else 1 - first
        else:                # Miller: mid-bit transition for 1, boundary transition between 0s
            first = 1 - lvl if (b == 0 and prev == 0) else lvl
            second = 1 - first if b else first
        cells += [first, second]
        lvl, prev = second, b
    return cells


@cocotb.test()
async def test_blk_biphase(dut):
    await setup(dut, clear=0, half=0, bit_in=0, viol=0, line_in=0,
                cfg_mode=0, cfg_pol=0, cfg_vpat=0, cfg_idle=0)
    for mode in range(4):
        for pol in ((0, 1) if mode == 0 else (0,)):
            dut.cfg_mode.value = mode; dut.cfg_pol.value = pol
            await pulse(dut, "clear")
            bits = [0, 0, 1, 1, 0, 1] + [random.getrandbits(1) for _ in range(30)]
            want = bp_encode(mode, pol, bits, 0)
            got = []
            for b in bits:
                await ReadOnly()
                assert dut.need_bit.value == 1
                await RisingEdge(dut.clk)
                for _ in range(2):
                    dut.bit_in.value = b
                    await pulse(dut, "half")
                    await ReadOnly()
                    got.append(int(dut.level.value))
                    await RisingEdge(dut.clk)
            assert got == want, f"encode mode {mode} pol {pol}"
            # decode
            await pulse(dut, "clear")
            dec = []
            for c in want:
                dut.line_in.value = c
                await pulse(dut, "half")
                await ReadOnly()
                assert dut.code_viol.value == 0, f"mode {mode}: violation on legal code"
                if dut.out_valid.value == 1:
                    dec.append(int(dut.bit_out.value))
                await RisingEdge(dut.clk)
            assert dec == bits, f"decode mode {mode} pol {pol}"
    # violation: Manchester pair with no mid-bit transition is flagged
    dut.cfg_mode.value = 0; dut.cfg_pol.value = 0
    await pulse(dut, "clear")
    viols = 0
    for c in (1, 0, 1, 1, 0, 1):
        dut.line_in.value = c
        await pulse(dut, "half")
        await ReadOnly()
        viols += int(dut.code_viol.value)
        await RisingEdge(dut.clk)
    assert viols >= 1
    # raw violation pattern on TX: 8 half cells of transitions (1 = toggle)
    dut.cfg_mode.value = 1; dut.cfg_vpat.value = 0b00010111   # S/PDIF-like preamble shape
    await pulse(dut, "clear")
    await pulse(dut, "viol")
    lv, cells = 0, []
    for i in range(8):
        await pulse(dut, "half")
        await ReadOnly()
        cells.append(int(dut.level.value))
        await RisingEdge(dut.clk)
    for i in range(8):
        if (0b00010111 >> i) & 1:
            lv ^= 1
        assert cells[i] == lv, f"vpat cell {i}"


# ---------------------------------------------------------------- pulse codec
def seg(last, level, dur):
    return (last << 9) | (level << 8) | (dur & 0xFF)


@cocotb.test()
async def test_blk_pulse(dut):
    # WS2812-style at 1 tick/clock: 0 = 24 high + 51 low, 1 = 48 high + 27 low
    table = {0: [(1, 24), (0, 51)], 1: [(1, 48), (0, 27)], 2: [(1, 5), (0, 5), (1, 5), (0, 200)], 3: [(0, 256)]}
    word = 0
    for s, segs in table.items():
        for j, (lv, d) in enumerate(segs):
            word |= seg(int(j == len(segs) - 1), lv, d) << ((s * 4 + j) * 10)
    await setup(dut, clear=0, tick=1, sym_in=0, sym_valid=0, line_in=0, cfg_seg=word, cfg_symw=1,
                cfg_idle=0, cfg_cls_lvl=1, cfg_thr0=30, cfg_thr1=60, cfg_thr2=100,
                cfg_min=10, cfg_max=200, cfg_idle_t=300)
    await pulse(dut, "clear")
    for s in (0, 1, 2, 3, 1, 0):
        await ReadOnly()
        assert dut.ready.value == 1
        await RisingEdge(dut.clk)
        dut.sym_in.value = s
        await pulse(dut, "sym_valid")
        levels = []
        while True:
            await ReadOnly()
            levels.append(int(dut.level.value))
            if dut.sym_done.value == 1:
                break
            await RisingEdge(dut.clk)
        levels = levels[:-1]   # sym_done cycle shows idle
        want = []
        for lv, d in table[s]:
            want += [lv] * d
        assert levels == want, f"sym {s}: {len(levels)} cycles vs {len(want)}"
        await RisingEdge(dut.clk)
    # RX: high pulses classified by width; low pulses reported raw
    dut.cfg_idle.value = 0
    await pulse(dut, "clear")
    for w, cls in ((20, 0), (45, 1), (80, 2), (150, 3), (5, None), (250, None)):
        dut.line_in.value = 1
        await ClockCycles(dut.clk, w)
        dut.line_in.value = 0
        got = None
        for _ in range(3):
            await RisingEdge(dut.clk)
            await ReadOnly()
            if dut.rx_valid.value == 1:
                got = int(dut.sym_out.value)
                assert int(dut.width.value) == w, f"width {int(dut.width.value)} vs {w}"
            if dut.pulse_err.value == 1:
                got = "err"
        assert got == (cls if cls is not None else "err"), f"w={w}: {got}"
        await ClockCycles(dut.clk, 40)
    # idle detect
    seen = False
    for _ in range(400):
        await RisingEdge(dut.clk)
        if dut.idle.value == 1:
            seen = True
    assert seen


# ---------------------------------------------------------------- symbol LUT
@cocotb.test()
async def test_blk_lut(dut):
    await setup(dut, **{"wr": 0, "waddr": 0, "wdata": 0, "in": 0, "valid": 0, "cfg_miss7": 1, "cfg_mask": 0xFF})
    # 4b5b decode table (5-bit code -> 4-bit value, bit 7 = invalid)
    enc = [0b11110, 0b01001, 0b10100, 0b10101, 0b01010, 0b01011, 0b01110, 0b01111,
           0b10010, 0b10011, 0b10110, 0b10111, 0b11010, 0b11011, 0b11100, 0b11101]
    dec = {c: v for v, c in enumerate(enc)}
    for a in range(32):
        dut.waddr.value = a
        dut.wdata.value = dec.get(a, 0x80)
        await pulse(dut, "wr")
    for a in range(32):
        getattr(dut, "in").value = a
        await pulse(dut, "valid")
        await ReadOnly()
        assert dut.out_valid.value == 1
        if a in dec:
            assert int(dut.out.value) == dec[a] and dut.lut_miss.value == 0
        else:
            assert dut.lut_miss.value == 1
        await RisingEdge(dut.clk)


# ---------------------------------------------------------------- fault injector
FI = dict(arm=0, trig=0, bit_tick=0, line_in=1, cfg_type=0, cfg_pos=0, cfg_mag=1, cfg_len=1,
          cfg_repeat=0, cfg_rand=0, cfg_rmask=0, cfg_seed=0, cfg_seed_load=0, cfg_idle=1, cfg_bypass=0)


async def fi_run(dut, line, ticks, trig_at, cycles):
    """Drive line[t] and bit_tick on cycles in `ticks`, trig at trig_at; return line_out per cycle."""
    out = []
    for t in range(cycles):
        dut.line_in.value = line[t] if t < len(line) else 1
        dut.bit_tick.value = int(t in ticks)
        dut.trig.value = int(t == trig_at)
        await RisingEdge(dut.clk)
        await ReadOnly()
        out.append(int(dut.line_out.value))
        await Timer(1, unit="ns")
    dut.bit_tick.value = 0; dut.trig.value = 0
    return out


@cocotb.test()
async def test_blk_fault(dut):
    await setup(dut, **FI)
    period = 10
    line = []
    bits = [0, 1, 0, 0, 1, 1, 0, 1, 0, 1]
    for b in bits:
        line += [b] * period
    ticks = set(range(0, len(line), period))
    # pass-through: 8-cycle delay, no change
    out = await fi_run(dut, line, ticks, -1, len(line) + 10)
    assert out[7:7 + len(line)] == line, "pass-through"   # 8 clock edges in to out
    # FLIP bit 3 (trigger at bit 0, position 3): exactly that bit inverted
    dut.cfg_type.value = 0; dut.cfg_pos.value = 3; dut.cfg_mag.value = 1
    await pulse(dut, "arm")
    out = await fi_run(dut, line, ticks, 0, len(line) + 12)
    diff = [i for i in range(len(line)) if out[i + 7] != line[i]]
    assert len(diff) in range(period - 1, period + 3) and abs(diff[0] - 3 * period) <= 2, f"flip at {diff[:3]}..{len(diff)}"
    # GLITCH of 4 clocks, at once
    dut.cfg_type.value = 1; dut.cfg_pos.value = 0; dut.cfg_mag.value = 4
    await pulse(dut, "arm")
    out = await fi_run(dut, line, ticks, 25, len(line) + 12)
    diff = [i for i in range(len(line)) if out[i + 7] != line[i]]
    assert len(diff) == 4, f"glitch width {len(diff)}"
    # DROP: line forced idle from trigger to the next trigger
    dut.cfg_type.value = 6
    await pulse(dut, "arm")
    dut.line_in.value = 0
    dut.trig.value = 1
    await RisingEdge(dut.clk)
    dut.trig.value = 0
    await ClockCycles(dut.clk, 20)
    await ReadOnly()
    assert dut.line_out.value == 1 and dut.active.value == 1
    await RisingEdge(dut.clk)
    await pulse(dut, "trig")
    await ClockCycles(dut.clk, 12)
    await ReadOnly()
    assert dut.line_out.value == 0 and dut.active.value == 0
    await RisingEdge(dut.clk)
    # SKEW +3: edges arrive 3 clocks late during the window
    dut.cfg_type.value = 2; dut.cfg_mag.value = 0xD; dut.cfg_len.value = 20   # k = -3 -> tap 11
    await pulse(dut, "arm")
    out = await fi_run(dut, line, ticks, 0, len(line) + 12)
    assert all(out[t + 10] == line[t] for t in range(5, len(line) - 2)), "skew"
    # bypass: no delay
    dut.cfg_bypass.value = 1
    dut.line_in.value = 0
    await RisingEdge(dut.clk)
    await ReadOnly()
    assert dut.line_out.value == 0


# ---------------------------------------------------------------- pattern matcher
@cocotb.test()
async def test_blk_pattern(dut):
    await setup(dut, clear=0, bit_in=0, bit_valid=0, cfg_val=0xAB, cfg_mask=0xFF, cfg_fill=1)
    await pulse(dut, "clear")
    stream = [1, 0] * 28 + [1, 0, 1, 0, 1, 0, 1, 1] + [0, 1, 1, 0]   # preamble + SFD (0xD5 sent LSB first = 0xAB in the window)
    hits = []
    for i, b in enumerate(stream):
        dut.bit_in.value = b
        await pulse(dut, "bit_valid")
        await ReadOnly()
        if dut.match.value == 1:
            hits.append(i)
        await RisingEdge(dut.clk)
    assert hits == [63], hits
