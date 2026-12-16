# SPDX-License-Identifier: Apache-2.0
# WEAVE M3 tests: host SPI bridge + write checksum, IMEM load + sequencer
# programs (assembled with sw/asm), UART TX built from a kit + a thread.
# Pins only (no internal signals), so the same tests run on the RTL and on
# the gate-level netlist.

import pathlib
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, Lock, RisingEdge

_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_ROOT / "sw" / "asm"))
sys.path.insert(0, str(_ROOT / "isa"))
import weave_cfg as C  # noqa: E402  (generated from isa/weave_cfg.yaml)
from weave_asm import assemble  # noqa: E402  (encodings from isa/weave_isa.yaml)

SEQ, ROUTER, POOL, XPOOL = C.PAGES["seq"], C.PAGES["router"], C.PAGES["pool"], C.PAGES["xpool"]
SCK_HALF = 4  # clk cycles per SCK half period -> SCK = clk / 8
KIT_STATUS = C.REGS["kit"][("status", "r")][0]
KIT_TXSTAGE = C.REGS["kit"][("tx_stage", "w")][0]
TXF_FULL = 1 << C.REG_BITS["kit_status"]["txf_full"]


def kit_page(k):
    return C.KIT_PAGES[k]


def R(block, name, d="w"):
    """Register offset in its page (isa/weave_cfg.yaml)."""
    return C.REGS[block][(name, d)][0]


SEQ_HALT, SEQ_BASE, SEQ_DSEL = SEQ + R("seq", "halt", "rw"), SEQ + R("seq", "base"), SEQ + R("seq", "dsel")
SEQ_IMEM, SEQ_DQ, SEQ_PC = SEQ + R("seq", "imem_a"), SEQ + R("seq", "dq", "r"), SEQ + R("seq", "pc", "r")
GCTL = C.PAGES["global"] + R("global", "gctl", "rw")


# ------------------------------------------------------------------ pins / SPI
class Pins:
    """Shared ui_in / uio_in drive state, so SPI and protocol drivers can run together."""

    def __init__(self, dut):
        self.dut = dut
        self.ui = 0x80  # CS_N high
        self.uio = 0xFF
        self.bus = Lock()  # one SPI transfer at a time when several coroutines access the chip
        self.apply()

    def set_ui(self, bit, val):
        self.ui = (self.ui & ~(1 << bit)) | (int(val) << bit)
        self.apply()

    def apply(self):
        self.dut.ui_in.value = self.ui
        self.dut.uio_in.value = self.uio


def uo_bit(dut, bit):
    return int(dut.uo_out.value[bit])  # one bit: MISO may be X between transfers


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())
    dut.ena.value = 1
    pins = Pins(dut)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
    return pins


async def spi_xfer(pins, out_bytes):
    async with pins.bus:
        return await _spi_xfer(pins, out_bytes)


async def _spi_xfer(pins, out_bytes):
    dut = pins.dut
    got = []
    pins.set_ui(7, 0)  # CS_N low
    await ClockCycles(dut.clk, SCK_HALF)
    for b in out_bytes:
        v = 0
        for i in range(7, -1, -1):
            pins.set_ui(5, (b >> i) & 1)  # MOSI
            await ClockCycles(dut.clk, SCK_HALF)
            v = (v << 1) | uo_bit(dut, 7)  # sample MISO at the rising edge
            pins.set_ui(6, 1)
            await ClockCycles(dut.clk, SCK_HALF)
            pins.set_ui(6, 0)
        got.append(v)
    await ClockCycles(dut.clk, SCK_HALF)
    pins.set_ui(7, 1)
    await ClockCycles(dut.clk, 2 * SCK_HALF)
    return got


async def wr(pins, addr, data):
    if isinstance(data, int):
        data = [data]
    await spi_xfer(pins, [0x02, addr >> 8, addr & 0xFF] + list(data))


async def rd(pins, addr, n=1):
    got = await spi_xfer(pins, [0x03, addr >> 8, addr & 0xFF, 0] + [0] * n)
    return got[4:]


async def rd1(pins, addr):
    return (await rd(pins, addr))[0]


async def init_config(pins):
    """Config flops have no reset: a host writes every block once after reset."""
    for k in range(4):
        await wr(pins, kit_page(k), [0] * C.BLOCKS["kit"]["nbytes"])
    fi2_a, fi2_n = C.REGS["pool"][("fi2", "w")]
    await wr(pins, POOL, [0] * (fi2_a + fi2_n))          # unit config, seed load, LUT, FI2
    await wr(pins, XPOOL, [0] * C.BLOCKS["xpool"]["nbytes"])
    await wr(pins, ROUTER, [0] * C.BLOCKS["router"]["nbytes"])
    # Power-up order: reset, write config, reset again. Until config is written, kit
    # counters / FIFO pointers / timers run on random config; the second reset clears
    # them and keeps the config (it has no reset). Gate-level sim shows this as X.
    dut = pins.dut
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 2)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


async def load_program(pins, base_word, words):
    for i, w in enumerate(words):
        a = base_word + i
        await wr(pins, SEQ_IMEM, [a & 0xFF, a >> 8, w & 0xFF, w >> 8])


async def read_reg(pins, t, r):
    await wr(pins, SEQ_DSEL, (t << 2) | r)
    await ClockCycles(pins.dut.clk, 20)
    lo, hi = await rd(pins, SEQ_DQ, 2)
    return lo | (hi << 8)


# ------------------------------------------------------------------ tests
@cocotb.test()
async def test_id_checksum(dut):
    pins = await start(dut)
    assert await rd1(pins, 0x0000) == 0x57, "ID"
    assert await rd1(pins, GCTL) == 0x00, "control resets to 0 (outputs off)"
    s = 0xFFFF
    writes = [(kit_page(1) + 0x05, random.randrange(256)) for _ in range(6)]
    writes += [(ROUTER + i, random.randrange(256)) for i in range(4)]
    for a, d in writes:
        await wr(pins, a, d)
        s = (((s << 1) | (s >> 15)) & 0xFFFF) ^ ((((a & 0xFF) ^ (a >> 8)) << 8) | d)
    lo, hi = await rd(pins, 0x0001, 2)
    assert lo | (hi << 8) == s, f"write checksum {lo | (hi << 8):#06x}, expected {s:#06x}"


@cocotb.test()
async def test_seq_program(dut):
    """Two threads: loop/ALU/compare/JF on T0; WAIT on a signal, JTAB, shifts on T1."""
    pins = await start(dut)
    t0 = assemble("""
        ldi r0, 5
        ldi r1, 0
        ldi r3, 0                       ; no register reset: initialise before use (also read as an unused operand)
    loop:
        addi r1, 3
        djnz r0, loop
        li r2, 0x1234
        shr r3, r2, 4
        cmp r1, r3
        jf lt, skip
        ldi r0, 0xEE
    skip:
        sig 0
        halt
    """)
    t1 = assemble("""
        wait sig0
        ldi r2, 0
        ldi r3, 0
        ldi r0, 0x77
        jtab r0, 4, tab                 ; r0 & 3 = 3 -> tab + 3
        halt
    tab: halt
        halt
        halt
        ldi r1, 0x42
        rev r2, r1
        ror r3, r0, 4
        shl r1, r3, 4
        shr r0, r3, 12
        halt
    """)
    await load_program(pins, 0, t0)
    await load_program(pins, 16, t1)
    await wr(pins, SEQ_BASE + 1, 1)             # T1 base = 16 words
    await wr(pins, SEQ_HALT, 0x3C)          # run T0, T1
    await ClockCycles(dut.clk, 400)
    assert await rd1(pins, SEQ_HALT) == 0x3F, "both threads halted"
    assert await rd1(pins, SEQ_PC) == 12, "T0 PC at its HALT"
    exp = {(0, 0): 0x0000, (0, 1): 15, (0, 2): 0x1234, (0, 3): 0x0123,
           (1, 0): 0x0007, (1, 1): 0x0070, (1, 2): 0x0042, (1, 3): 0x7007}
    for (t, r), v in exp.items():
        got = await read_reg(pins, t, r)
        assert got == v, f"T{t} R{r} = {got:#06x}, expected {v:#06x}"


def kit_cfg(**f):
    """Kit config bytes from isa/weave_cfg.yaml fields; smx<m>= sets route bank A
    mux m, rmisc= is the misc byte."""
    g = {}
    for k, x in f.items():
        if k.startswith("smx"):
            g[f"route_a_{int(k[3:])}"] = x
        else:
            g["misc" if k == "rmisc" else k] = x
    return C.pack("kit", **g)


def cand_sel(m, cand):
    """Select value so that source mux m picks candidate cand (index or name)."""
    return C.mux_sel(m, cand)


def uart_decode(samples, period, nbits=8):
    out, i, n = [], 1, len(samples)
    while i < n:
        if samples[i - 1] == 1 and samples[i] == 0:
            vals = []
            for k in range(nbits + 2):
                t = int(i + (k + 0.5) * period)
                if t >= n:
                    return out
                vals.append(samples[t])
            assert vals[0] == 0 and vals[-1] == 1, f"frame bits {vals}"
            out.append(sum(vals[1 + k] << k for k in range(nbits)))
            i = int(i + (nbits + 1.5) * period)
        i += 1
    return out


@cocotb.test()
async def test_uart_tx(dut):
    """UART TX on kit 0: the thread frames bytes from the TX FIFO, the kit timer paces bits."""
    pins = await start(dut)
    await init_config(pins)
    period = 16
    cfg = kit_cfg(div=period * 256, bcn=10, rmisc=0x1D,     # timer on, count ticks, shift on tick, OE
                  smx12=cand_sel(12, 4),                    # lane_out[2] = sout[0]
                  smx14=cand_sel(14, 10))                   # bit counter counts timer ticks
    await wr(pins, kit_page(0), cfg)
    rcfg = [0] * 23                                         # all pins off, inputs from pin 0
    rcfg[0] = 0x02                                          # uo[0] <- lane_out 2 (kit 0)
    rcfg[7] = 0x01                                          # uo[0] push-pull
    await wr(pins, ROUTER, rcfg)
    await wr(pins, GCTL, 0x03)                            # outputs + IRQ on
    prog = assemble("""
        act tmr_stop                    ; no shifting while idle
        li r0, 0xFFFF
        li r1, 0xFFFF
        mov sh_load, r0                 ; line idles high
    next:
        wait !tx_empty                  ; wait for a word
        act tmr_restart, bc_clear, sh_load_tx
        clrf bdone
        wait bdone
        act tmr_stop
        jmp next
    """)
    await load_program(pins, 0, prog)
    await wr(pins, SEQ_HALT, 0x3E)                        # run T0
    data = [0x55, 0xA3, 0x00, 0xFF, 0x0F]
    samples = []

    async def cap():
        while True:
            await RisingEdge(dut.clk)
            samples.append(uo_bit(dut, 0))

    cocotb.start_soon(cap())
    await ClockCycles(dut.clk, 50)
    for d in data:
        w = 0xFFFFFE00 | (d << 1)                           # start 0, 8 data, stop + idle 1s
        while (await rd1(pins, kit_page(0) + KIT_STATUS)) & TXF_FULL:
            pass
        await wr(pins, kit_page(0) + KIT_TXSTAGE,
                 [(w >> 8) & 0xFF, (w >> 16) & 0xFF, w >> 24, w & 0xFF])
    await ClockCycles(dut.clk, 12 * period * 2)
    got = uart_decode(samples, period)
    assert got == data, f"UART TX decoded {[hex(x) for x in got]}"


def pool_cfg(**f):
    """Line-coder pool unit config bytes (isa/weave_cfg.yaml `pool`)."""
    return C.pack("pool", **f)


def crc_bits(bits, width, poly, init):
    c, m = init, (1 << width) - 1
    for b in bits:
        fb = ((c >> (width - 1)) & 1) ^ b
        c = (c << 1) & m
        if fb:
            c ^= poly
    return [(c >> (width - 1 - i)) & 1 for i in range(width)]


def stuff(bits, n):
    out, run, last = [], 0, None
    for b in bits:
        if run == n:
            out.append(1 - last)
            run, last = 1, 1 - last
        out.append(b)
        run = run + 1 if b == last else 1
        last = b
    return out


@cocotb.test()
async def test_can_chain_tx(dut):
    """Kit 0 + pool chain: shift -> CRC-16 append -> bit stuffer (5, either value) -> pin."""
    pins = await start(dut)
    await init_config(pins)
    period = 64
    await wr(pins, kit_page(0), kit_cfg(div=period * 256, bcn=16, rmisc=0x11,   # timer on, OE
                                        smx12=cand_sel(12, 11)))                 # lane_out[2] = pool line
    await wr(pins, POOL, pool_cfg(crc_w=16, crc_poly=0x1021, crc_init=0xFFFF, st_n=5, st_any=1,
                                  crc_en=1, st_en=1))
    rcfg = [0] * 23
    rcfg[0], rcfg[7] = 0x02, 0x01
    await wr(pins, ROUTER, rcfg)
    await wr(pins, GCTL, 0x01)
    prog = assemble("""
        act tmr_stop
        li r0, 0xFFFF
        li r1, 0xFFFF
    idle:
        mov sh_load, r0                 ; idle line high
        act crc_init, stuff_off
        wait !tx_empty
        act crc_init, stuff_on
        act tmr_restart, bc_clear, sh_load_tx
        clrf bdone
        wait bdone                      ; 16 data bits
        act crc_out
        act bc_clear
        clrf bdone
        wait bdone                      ; 16 CRC bits
        act tmr_stop
        jmp idle
    """)
    await load_program(pins, 0, prog)
    await wr(pins, SEQ_HALT, 0x3E)
    samples = []

    async def cap():
        while True:
            await RisingEdge(dut.clk)
            samples.append(uo_bit(dut, 0))

    cocotb.start_soon(cap())
    await ClockCycles(dut.clk, 100)
    frames = [0x0000, 0xF83E]                                          # SOF = bit 0 = 0
    for d in frames:
        while (await rd1(pins, kit_page(0) + KIT_STATUS)) & TXF_FULL:
            pass
        w = 0xFFFF0000 | d
        await wr(pins, kit_page(0) + KIT_TXSTAGE, [(w >> 8) & 0xFF, (w >> 16) & 0xFF, w >> 24, w & 0xFF])
    await ClockCycles(dut.clk, 2 * 50 * period)
    i = 1
    for d in frames:
        data = [(d >> k) & 1 for k in range(16)]
        exp = stuff(data + crc_bits(data, 16, 0x1021, 0xFFFF), 5)
        while not (samples[i - 1] == 1 and samples[i] == 0):
            i += 1
        got = [samples[int(i + (k + 0.5) * period)] for k in range(len(exp))]
        assert got == exp, f"frame {d:#06x}:\n got {got}\n exp {exp}"
        i = int(i + len(exp) * period)
    assert all(s == 1 for s in samples[i + period:i + 2 * period]), "line idles recessive"


KIT_RXWORD = C.REGS["kit"][("rx_word", "r")][0]
KIT_RXPOP = C.REGS["kit"][("rx_pop", "w")][0]
RXF_EMPTY = 1 << C.REG_BITS["kit_status"]["rxf_empty"]


@cocotb.test()
async def test_can_chain_rx(dut):
    """Pin -> kit sampler -> pool destuffer -> CRC-16 residue check -> kit shift -> RX FIFO.
    Three stuffed frames on ui[0]; the third has a flipped data bit (CRC must fail)."""
    pins = await start(dut)
    pins.set_ui(0, 1)
    await init_config(pins)
    period = 64
    await wr(pins, kit_page(0), kit_cfg(div=period * 256, phase=period // 2, emode0=2, bcn=32,
                                        len=32, rxdir=1, rmisc=0x01,
                                        smx0=cand_sel(0, 6), smx2=cand_sel(2, 6)))  # lane_in[0]
    await wr(pins, POOL, pool_cfg(crc_w=16, crc_poly=0x1021, crc_init=0xFFFF, crc_chk=0,
                                  st_rx=1, st_n=5, st_any=1, crc_en=1, crc_rx=1, st_en=1))
    await wr(pins, ROUTER, [0] * 23)                       # every lane input from ui[0]
    prog = assemble("""
        ldi r2, 0
        ldi r3, 0
        act tmr_stop, bc_clear, rx_flush    ; drop words sampled during setup
    frame:
        act tmr_stop, bc_clear
        act coder_reset
        act stuff_on
        clrf edge0
        wait edge0                      ; SOF falling edge
        act tmr_restart                 ; first tick at mid-bit (phase)
        clrf bdone
        wait bdone                      ; 32 destuffed bits
        act tmr_stop
        act crc_check
        wait crc_ok | crc_bad keep
        jf crc_ok, good
        addi r3, 1
        jmp done
    good:
        addi r2, 1
    done:
        clrf crc_ok
        clrf crc_bad
        jmp frame
    """)
    await load_program(pins, 0, prog)
    await wr(pins, SEQ_HALT, 0x3E)
    await ClockCycles(dut.clk, 200)
    for d, corrupt in [(0x0000, False), (0xF83E, False), (0x1234, True)]:
        data = [(d >> k) & 1 for k in range(16)]
        crc = crc_bits(data, 16, 0x1021, 0xFFFF)
        if corrupt:
            data[5] ^= 1
        for b in stuff(data + crc, 5) + [1] * 12:
            pins.set_ui(0, b)
            await ClockCycles(dut.clk, period)
        w = sum(b << k for k, b in enumerate(data + crc))
        assert not (await rd1(pins, kit_page(0) + KIT_STATUS)) & RXF_EMPTY, "RX word missing"
        got = await rd(pins, kit_page(0) + KIT_RXWORD, 4)
        got = got[0] | got[1] << 8 | got[2] << 16 | got[3] << 24
        assert got == w, f"RX word {got:#010x}, expected {w:#010x}"
        await wr(pins, kit_page(0) + KIT_RXPOP, 0)
    assert (await rd1(pins, kit_page(0) + KIT_STATUS)) & RXF_EMPTY, "no extra RX words"
    assert await read_reg(pins, 0, 2) == 2, "two frames with good CRC"
    assert await read_reg(pins, 0, 3) == 1, "one frame with bad CRC"
