# SPDX-License-Identifier: Apache-2.0
"""Protocol bench parts shared by every simulator: no cocotb in here.

Used by test/test_proto.py (RTL, cocotb) and sw/model/run_proto.py (Python
model), so each protocol's oracle and bench device is written once.

Oracles decode captured pins: oracle(cap, params, **decode_args), where cap is
{signal: [level per clock]} for the protocol's output signals (open-drain
signals hold the resolved bus level).

Devices are per-clock state machines: dev.step(out) -> drives, called once per
clock. `out` maps the protocol's output signal names to the chip's level that
clock (open drain: 0 = chip pulls low, 1 = chip releases). `drives` maps
signal names to the level the bench puts on the chip's input pin for that
signal; for an open-drain output signal it is the resolved bus level, to be
driven on the same uio pin. dev.got lists what the device received.
make_device(spec, params, data, evaluate) builds one from a protocol's
test.device section.
"""

from collections import deque
from math import ceil

import frames
import uart
from frames import BREAK, Idle, Raw

ERR = -2      # uart_frames: a frame with a parity or stop-bit error (non-strict)


def idle_cycles(item, params):
    """Clocks to wait after the TX FIFO drains: the frame in flight + item.bits."""
    return int((frames.frame_bits(params) + item.bits) * frames.bit_clocks(params)) + 1


def tx_fifo_word(spec, params, data, evaluate):
    if isinstance(data, Raw):
        return data.word
    if spec.get("codec") == "uart":
        return uart.pack_tx(data, params["data_bits"], params["parity"], params["stop_half_bits"])
    return evaluate(spec["word"], {**params, "d": data}, "test.send.word")


def rx_fifo_data(spec, params, word, evaluate):
    """Convert a FIFO word to a payload, or None if it contains a receive error."""
    if spec.get("codec") == "uart":
        received = uart.unpack_rx(word, params["data_bits"], params["parity"])
        frame = (1 << (params["data_bits"] + (params["parity"] != 0) + 1)) - 1
        if received.framing_error and not word & frame:
            return BREAK                      # all-low frame: line break
        return None if received.parity_error or received.framing_error else received.data
    names = {**params, "w": word}
    if "valid" in spec and not evaluate(spec["valid"], names, "test.receive.valid"):
        return None
    return evaluate(spec["word"], names, "test.receive.word")


# ---- oracles ---------------------------------------------------------------

def uart_frames(samples, period, nbits=8, parity=0, stop_half_bits=2, strict=True):
    """LSB-first UART frames from per-clock pin samples: [(start clock, value)].
    An all-low frame (data, parity and stop) is a BREAK; the decoder then waits
    for the line to return high. strict=False reports other parity or stop
    errors as ERR instead of failing."""
    out, i, n = [], 1, len(samples)
    payload_bits = 1 + nbits + bool(parity)
    while i < n:
        if samples[i - 1] == 1 and samples[i] == 0:
            stop_start = i + ceil(payload_bits * period)
            end = i + ceil((payload_bits + stop_half_bits / 2) * period)
            if end > n:
                break
            assert samples[i + int(period / 2)] == 0, f"UART: bad start at clock {i}"
            data = [samples[i + int((k + 0.5) * period)] for k in range(1, nbits + 1)]
            pbit = samples[i + int((payload_bits - 0.5) * period)] if parity else 0
            # Judge BREAK mid-stop: the first mark may start one clock late (below).
            if not any(data) and not pbit and not samples[stop_start + int(period / 2)]:
                out.append((i, BREAK))
                i = stop_start
                while i < n and not samples[i]:
                    i += 1
                continue
            ok = True
            if parity:
                expected = (sum(data) % 2, 1 - sum(data) % 2, 1, 0)[parity - 1]
                ok = pbit == expected
                assert ok or not strict, f"UART: bad parity at clock {i}"
            # A sampled edge or a divided timer can place the first mark one
            # clock later. It still has to stay high for the full stop interval.
            if not samples[stop_start]:
                stop_start += 1
                end += 1
                if end > n:
                    break
            stop_ok = all(samples[stop_start:end])
            assert stop_ok or not strict, f"UART: short or low stop at clock {stop_start}"
            out.append((i, sum(bit << k for k, bit in enumerate(data)) if ok and stop_ok else ERR))
            i = end if stop_ok else i + ceil(payload_bits * period)
        else:
            i += 1
    return out


def uart_decode(samples, period, nbits=8, parity=0, stop_half_bits=2):
    """Decode LSB-first UART frames from per-clock pin samples (BREAK for a break)."""
    return [v for _, v in uart_frames(samples, period, nbits, parity, stop_half_bits)]


def uart_oracle(cap, params, pin, bits=None, period=None, invert=0, check=None, strict=True, **opts):
    """UART frames on `pin` (inverted line if invert); with check=<kind>, the
    frames.py decoder of that protocol turns them into messages."""
    if period is None:
        period = params["div"] / 256 if "div" in params else params["period"]
    samples = [1 - v for v in cap[pin]] if invert else cap[pin]
    capd = {**cap, pin: samples}
    fr = uart_frames(samples, period, params.get("data_bits", 8) if bits is None else bits,
                     params.get("parity", 0), params.get("stop_half_bits", 2), strict and not check)
    if check:
        return frames.DECODERS[check](fr, capd, params, {"pin": pin, **opts})
    return [v for _, v in fr]


def spi_oracle(cap, params, cs, sck, mosi, bits=8, cpol=0, cpha=0, msb=1, half_period=None,
               mode=None, frame_words=None, cs_setup=0, cs_hold=0, check_mosi_setup=False):
    """Decode words and verify clock intervals across each CS-low window."""
    out, cur, n = [], [], len(cap[cs])
    bits = params[bits] if isinstance(bits, str) else bits
    msb = params[msb] if isinstance(msb, str) else msb
    if mode is not None:
        mode = params[mode] if isinstance(mode, str) else mode
        cpol, cpha = mode >> 1, mode & 1
    if isinstance(half_period, str):
        half_period = params[half_period]
    edges = []
    selected = False
    words = 0
    start = 0
    for i in range(1, n):
        if cap[cs][i - 1] and not cap[cs][i]:
            selected = True
            edges.clear()
            words, start = 0, i
            assert cap[sck][i] == cpol, "SPI: clock was active at CS assertion"
        if cap[cs][i] and selected:
            assert not cur, f"SPI: CS rose after {len(cur)} bits"
            if frame_words is not None:
                assert words == frame_words, f"SPI: {words} words under CS, expected {frame_words}"
            if half_period is not None:
                assert words and len(edges) == 2 * bits * words, f"SPI: {len(edges)} clock edges for {bits * words} bits"
                assert cap[sck][i] == cpol, "SPI: CS released before the clock returned to idle"
                assert edges[0] - start >= cs_setup, "SPI: CS setup interval too short"
                assert i - edges[-1] >= cs_hold, "SPI: CS hold interval too short"
                for first, second in zip(edges, edges[1:]):
                    assert second - first == half_period, f"SPI: half period {second - first}, expected {half_period}"
            selected = False
        if not selected:
            continue
        a, b = cap[sck][i - 1] ^ cpol, cap[sck][i] ^ cpol          # 0 -> 1: leading edge
        if half_period is not None and a != b:
            edges.append(i)
        if (cpha == 0 and a == 0 and b == 1) or (cpha == 1 and a == 1 and b == 0):
            if check_mosi_setup:
                assert cap[mosi][i - 1] == cap[mosi][i], "SPI: MOSI changed at sample edge"
            cur.append(cap[mosi][i])
            if len(cur) == bits:
                v = sum(x << (bits - 1 - k if msb else k) for k, x in enumerate(cur))
                out.append(v)
                words += 1
                cur = []
    if half_period is not None:
        assert not selected, "SPI: CS still asserted at end of capture"
    return out


def i2c_oracle(cap, params, scl, sda):
    """Transactions [addr, rw, [bytes]] from bus samples: START / repeated START,
    9-bit frames (8 data + ACK), STOP. Data bytes of a transaction follow the address."""
    out, cur, bits = [], None, []
    c, d = cap[scl], cap[sda]
    for i in range(1, len(c)):
        if c[i] and c[i - 1] and d[i - 1] != d[i]:
            if d[i] == 0:                                        # START / repeated START
                if cur:
                    out.append(cur)
                cur, bits = [None, None, []], []
            else:                                                # STOP
                if cur:
                    out.append(cur)
                cur, bits = None, []
        elif c[i] and not c[i - 1] and cur is not None:          # SCL rises: sample
            bits.append(d[i])
            if len(bits) == 9:
                v = sum(b << (7 - k) for k, b in enumerate(bits[:8]))
                if cur[0] is None:
                    cur[0], cur[1] = v >> 1, v & 1
                else:
                    cur[2].append(v)
                bits = []
    return out


def irda_oracle(cap, params, pin, pulse_min_us=1.41, pulse_max_frac=0.25):
    """IrDA SIR (IrPHY 1.4, 5.2): each 0 bit of an 8N1 character is a pulse of
    3/16 bit time (>= 1.41 us at 115.2 kbaud) at the start of the bit; 1 bits
    are dark. Returns the characters; checks every pulse width and position."""
    s, bit = cap[pin], params["div"] * 16 / 256 if "div" in params else params["period"]
    starts, i = [], 1
    while i < len(s):
        if s[i] and not s[i - 1]:
            j = i
            while j < len(s) and s[j]:
                j += 1
            w = j - i
            assert w >= pulse_min_us * 60, f"IrDA: pulse {w / 60:.2f} us at clock {i}"
            assert w <= pulse_max_frac * bit, f"IrDA: pulse {w} clocks > {pulse_max_frac} bit"
            starts.append(i)
            i = j
        else:
            i += 1
    out, k = [], 0
    while k < len(starts):
        t0 = starts[k]                                  # start bit pulse
        frame_end = t0 + 9.5 * bit
        zeros = set()
        k += 1
        while k < len(starts) and starts[k] < frame_end:
            n = round((starts[k] - t0) / bit)
            assert abs(starts[k] - t0 - n * bit) < bit / 8, f"IrDA: pulse off the bit grid at {starts[k]}"
            assert 1 <= n <= 8, f"IrDA: pulse in the stop bit at {starts[k]}"
            zeros.add(n)
            k += 1
        out.append(sum(1 << (n - 1) for n in range(1, 9) if n not in zeros))
    return out


ORACLES = {"uart": uart_oracle, "spi": spi_oracle, "i2c": i2c_oracle, "irda": irda_oracle}


def run_oracle(dec, cap, params, vectors=None):
    """Decode per a protocol's test.decode section; returns (got, expected-or-None).
    With test vectors (test_vectors()), a decoder with check= is compared with
    the messages, any other with the line items."""
    kw = {k: v for k, v in dec.items() if k not in ("oracle", "expect_list")}
    exp = dec.get("expect_list")
    if exp is None and vectors is not None:
        exp = vectors.messages if dec.get("check") else vectors.line
    return ORACLES[dec["oracle"]](cap, params, **kw), exp


class Vectors:
    """Test vectors: tx = host FIFO items, line = receiver items, messages =
    protocol messages (test.frames), or the plain test.data list for all three."""

    def __init__(self, t, params, evaluate):
        self.device = None
        if t.get("frames"):
            r = frames.build(t["frames"], params)
            self.tx, self.line, self.messages, self.device = r["tx"], r["line"], r["messages"], r["device"]
        else:
            self.tx = [evaluate(value, params, "test.data") for value in (t.get("data") or [])]
            self.line = self.messages = self.tx


def run_sigrok(specs, cap, params, log=print, vectors=None):
    """Run each test.sigrok entry; returns a list of error strings."""
    import sigrok
    errs = []
    for spec in specs or []:
        try:
            msg = sigrok.check(spec, cap, params, vectors)
            log(msg)
        except AssertionError as e:
            errs.append(f"sigrok {spec.get('stack')}: {e}")
    return errs


class SpiMaster:
    """One external burst, sampling just before the selected SCK edge."""

    def __init__(self, spec, params, replies, evaluate):
        value = lambda field: evaluate(spec[field], params, f"test.master.{field}")  # noqa: E731
        self.cs, self.sck, self.mosi, self.miso = (spec[k] for k in ("cs", "sck", "mosi", "miso"))
        mode = value("mode")
        self.cpol, self.cpha = mode >> 1, mode & 1
        self.half, self.bits, self.msb = value("half"), value("bits"), value("msb")
        self.expected = list(replies)
        self.words = [evaluate(spec["word"], {**params, "d": d}, "test.master.word") for d in replies]
        if len(replies) > 2:
            raise ValueError("test.master can preload at most two target replies per burst")
        if spec.get("extra"):
            self.words.append((1 << self.bits) - 1)
            self.expected.append(0)

    def levels(self, cs, clock, data):
        return {self.cs: cs, self.sck: self.cpol ^ clock, self.mosi: data}

    def steps(self):
        """Yield (drives, wait cycles, bit index, 'released', or None)."""
        # An idle clock and a select pulse with no clocks must leave both TX
        # words queued and release MISO before the real transaction begins.
        yield self.levels(1, 1, 1), self.half, "released"
        yield self.levels(1, 0, 0), self.half, "released"
        yield self.levels(0, 0, 0), self.half, None
        yield self.levels(1, 0, 0), self.half, "released"
        if self.cpha:
            yield self.levels(0, 0, 0), self.half, None
        for word in self.words:
            order = range(self.bits - 1, -1, -1) if self.msb else range(self.bits)
            for bit in order:
                data = (word >> bit) & 1
                yield self.levels(0, self.cpha, data), self.half, bit
                yield self.levels(0, 1 ^ self.cpha, data), self.half, None
        yield self.levels(0, 0, 0), self.half, None
        yield self.levels(1, 0, 0), self.half, "released"


# ---- devices ---------------------------------------------------------------

class SpiTarget:
    """Full-duplex SPI target with configurable launch edge and response delay."""

    def __init__(self, cs, sck, mosi, miso, replies, reply_delay=0, mode=0, bits=8, msb=1):
        self.cs, self.sck, self.mosi, self.miso = cs, sck, mosi, miso
        self.replies, self.got = list(replies), []
        self.cpol, self.cpha = mode >> 1, mode & 1
        self.bits, self.msb = bits, msb
        self.prev_cs, self.prev_sck = 1, self.cpol
        self.rx, self.nb, self.active = 0, 0, False
        self.drv = 1
        assert reply_delay >= 0, "SPI reply delay must be nonnegative"
        self.miso_delay = deque([1] * reply_delay)

    def initial(self):
        return {self.miso: 1}

    def launch(self):
        word = self.replies[len(self.got)] if len(self.got) < len(self.replies) else -1
        index = self.bits - 1 - self.nb if self.msb else self.nb
        self.drv = (word >> index) & 1

    def step(self, out):
        c, k = out[self.cs], out[self.sck]
        if c:
            self.active = True
        if not c and self.active:
            if self.prev_cs and not self.cpha:
                self.launch()
            if k != self.prev_sck:
                leading = k != self.cpol
                if leading == bool(self.cpha):
                    self.launch()
                else:
                    index = self.bits - 1 - self.nb if self.msb else self.nb
                    self.rx |= out[self.mosi] << index
                    self.nb += 1
                    if self.nb == self.bits:
                        self.got.append(self.rx)
                        self.rx, self.nb = 0, 0
        if not self.prev_cs and c:
            if self.nb:
                self.got.append((self.rx, self.nb))
                self.rx, self.nb = 0, 0
            self.drv = 1
        self.prev_cs, self.prev_sck = c, k
        self.miso_delay.append(self.drv)
        return {self.miso: self.miso_delay.popleft()}


class SpiFlashRead:
    """Dual/quad output flash read. Command and address use IO0."""

    def __init__(self, spec, width, half, replies, reply_delay=0):
        self.cs, self.sck, self.io0 = (spec[k] for k in ("cs", "sck", "io0"))
        self.data = spec["data"][:width]
        self.oe_signals = (self.io0,)
        self.width, self.half, self.replies = width, half, replies
        self.command = {2: 0x3B, 4: 0x6B}[width]
        self.got = []
        self.seen_idle = self.selected = False
        self.prev_clock = self.cycles = self.edge_at = self.beats = self.header = 0
        self.drive = 0
        self.reply_pipeline = deque([0] * reply_delay)

    def initial(self):
        return dict.fromkeys(self.data, 0)

    def step(self, out):
        self.cycles += 1
        clock = out[self.sck]
        if out[self.cs]:
            if self.selected:
                assert self.beats == 48 and not clock, f"SPI flash: saw {self.beats} clocks under CS"
                self.got.append(self.header & 0xFFFFFF)
            self.seen_idle, self.selected = True, False
        elif self.seen_idle and not self.selected:
            assert not clock, "SPI flash: CS asserted while SCK was high"
            self.selected = True
            self.beats = self.header = self.edge_at = self.drive = 0
        if self.selected:
            enabled = out[self.io0 + ".oe"]
            if clock and not self.prev_clock:
                if self.beats and self.beats != 32:
                    assert self.cycles - self.edge_at == self.half, "SPI flash: incorrect SCK low time"
                if self.beats < 32:
                    assert enabled, "SPI flash: IO0 not driven during command/address"
                    self.header = (self.header << 1) | out[self.io0]
                else:
                    assert not enabled, "SPI flash: controller still driving IO0 during dummy/data clocks"
                self.beats += 1
                self.edge_at = self.cycles
                if self.beats == 32:
                    assert self.header >> 24 == self.command, f"SPI flash: wrong opcode in {self.header:#x}"
            elif self.prev_clock and not clock:
                assert self.cycles - self.edge_at == self.half, "SPI flash: incorrect SCK high time"
                self.edge_at = self.cycles
                if 40 <= self.beats < 48:
                    shift = (47 - self.beats) * self.width
                    self.drive = self.replies[len(self.got)] >> shift
        self.prev_clock = clock
        self.reply_pipeline.append(self.drive)
        drive = self.reply_pipeline.popleft()
        return {sig: (drive >> i) & 1 for i, sig in enumerate(self.data)}


class I2cTarget:
    """Wired-AND I2C bus with pull-ups (resolves the chip's open-drain SCL / SDA;
    the returned levels go on those uio pins) plus a target at `addr`, optionally
    stretching SCL for `stretch` cycles before each of its ACK slots: ACKs its
    address and written bytes, answers reads from `reply`, stops sending on the
    controller's NACK. got: [addr, rw, [bytes]] per addressed transaction."""

    def __init__(self, scl, sda, addr, reply=(), stretch=0):
        self.scl, self.sda, self.addr = scl, sda, addr
        self.replies, self.stretch, self.got = list(reply), int(stretch), []
        self.t_sda, self.t_scl_until, self.cyc = 1, 0, 0
        self.p_scl = self.p_sda = 1
        self.mode, self.idx, self.byte, self.mack = None, 0, 0, 1
        self.cur, self.rw, self.matched = None, 0, False

    def initial(self):
        return {self.scl: 1, self.sda: 1}

    def _next_reply(self):
        self.cur[2].append(self.replies.pop(0) if self.replies else 0xFF)
        self.t_sda = (self.cur[2][-1] >> 7) & 1

    def step(self, out):
        self.cyc += 1
        b_scl = out[self.scl] & (1 if self.cyc >= self.t_scl_until else 0)
        b_sda = out[self.sda] & self.t_sda
        if b_scl and self.p_scl and self.p_sda != b_sda:
            if self.cur and self.matched:
                self.got.append(self.cur)
            self.cur, self.matched, self.t_sda = None, False, 1
            if b_sda == 0:                                      # START / repeated START
                self.mode, self.idx, self.byte = "addr", 0, 0
            else:                                               # STOP
                self.mode = None
        elif self.mode and b_scl and not self.p_scl:            # SCL rises
            self.idx += 1
            if self.idx <= 8 and self.mode in ("addr", "write"):
                self.byte = (self.byte << 1) | b_sda
            elif self.idx == 9 and self.mode == "read":
                self.mack = b_sda
        elif self.mode and not b_scl and self.p_scl:            # SCL falls
            if self.idx == 8:
                if self.stretch and (self.mode != "addr" or (self.byte >> 1) == self.addr):
                    self.t_scl_until = self.cyc + self.stretch  # stretch before the ACK slot
                if self.mode == "addr":
                    self.matched, self.rw = (self.byte >> 1) == self.addr, self.byte & 1
                    self.t_sda = 0 if self.matched else 1       # ACK our address
                    if self.matched:
                        self.cur = [self.addr, self.rw, []]
                elif self.mode == "write":
                    self.t_sda = 0
                    self.cur[2].append(self.byte)
                else:
                    self.t_sda = 1                              # controller ACKs
            elif self.idx == 9:
                self.idx, self.byte, self.t_sda = 0, 0, 1
                if self.mode == "addr":
                    self.mode = ("read" if self.rw else "write") if self.matched else "ignore"
                    if self.mode == "read":
                        self._next_reply()
                elif self.mode == "read":
                    if self.mack == 0:
                        self._next_reply()
                    else:
                        self.mode = "ignore"
            elif self.mode == "read" and 0 < self.idx < 8:
                self.t_sda = (self.cur[2][-1] >> (7 - self.idx)) & 1
        self.p_scl, self.p_sda = b_scl, b_sda
        return {self.scl: b_scl, self.sda: b_sda}


class AsyncTarget:
    """Single-wire UART target on an open-drain signal: decodes the bus (the
    chip's level AND its own), and answers through a frames.TARGETS model after
    `guard` bit times. got = what it received from the chip (bytes, BREAK)."""

    def __init__(self, sig, model, period, nbits=8, parity=0, stop_half_bits=2, guard=2):
        self.sig, self.model, self.p = sig, model, period
        self.nbits, self.parity, self.stop = nbits, parity, stop_half_bits
        self.guard = guard
        self.got = []
        self.clk = 0
        self.prev = 1
        self.rx_start = None          # clock of the start edge being received
        self.tx_bits = []             # levels to send, one per bit, starting at tx_at
        self.tx_at = None
        self.level = 1
        self.after_break = None       # reply held until the break ends

    def initial(self):
        return {self.sig: 1}

    def _frame(self, b):
        data = [(b >> i) & 1 for i in range(self.nbits)]
        par = [] if not self.parity else [(sum(data) + (self.parity == 2)) % 2]
        return [0] + data + par + [1] * (self.stop // 2)

    def step(self, out):
        self.clk += 1
        if self.tx_at is not None and self.clk >= self.tx_at:
            k = int((self.clk - self.tx_at) / self.p)
            if k < len(self.tx_bits):
                self.level = self.tx_bits[k]
            else:
                self.level, self.tx_at, self.tx_bits = 1, None, []
        bus = out[self.sig] & self.level
        if self.after_break is not None and bus:
            # a reply to a break starts `guard` bits after the line is released
            self._reply(self.after_break, self.clk + int(self.guard * self.p))
            self.after_break = None
        if (self.tx_at is None and self.after_break is None and self.rx_start is None
                and self.prev and not bus):
            self.rx_start, self.bits = self.clk, []
        if self.rx_start is not None:
            nb = 1 + self.nbits + bool(self.parity)          # start + data + parity
            k = len(self.bits)
            if self.clk - self.rx_start == int((k + 0.5) * self.p):
                if k < nb:
                    self.bits.append(bus)
                else:
                    self._frame_done(bus)
        self.prev = bus
        return {self.sig: bus}

    def _frame_done(self, stop):
        bits, self.rx_start = self.bits, None
        payload = bits[1:1 + self.nbits]
        if not any(bits) and not stop:
            item = BREAK
        else:
            assert bits[0] == 0 and stop == 1, f"target: bad frame {bits} stop {stop}"
            if self.parity:
                assert bits[-1] == (sum(payload) + (self.parity == 2)) % 2, "target: parity error"
            item = sum(b << i for i, b in enumerate(payload))
        self.got.append(item)
        reply = self.model.rx(item)
        if reply and item == BREAK:
            self.after_break = reply          # wait for the end of the break
        elif reply:
            # from the middle of the first stop bit: rest of the stop bits + guard
            self._reply(reply, self.clk + int((self.stop / 2 - 0.5 + self.guard) * self.p))

    def _reply(self, reply, at):
        self.tx_bits = [v for b in reply for v in self._frame(b)]
        self.tx_at = at


def make_device(spec, params, data, evaluate):
    """Device from a protocol's test.device section; evaluate = weavec.evaluate."""
    m = spec["model"]
    if m == "async_target":
        period = params["div"] / 256 if "div" in params else params["period"]
        return AsyncTarget(spec["sig"], frames.TARGETS[spec["target"]](spec), period,
                           params["data_bits"], params["parity"], params["stop_half_bits"],
                           spec.get("guard", 2))
    if m == "spi_target":
        replies = [evaluate(spec.get("reply", "0xFF"), {**params, "d": d}, "test.device.reply")
                   for d in data]
        opts = {k: evaluate(spec.get(k, v), params, f"test.device.{k}")
                for k, v in (("reply_delay", 0), ("mode", 0), ("bits", 8), ("msb", 1))}
        return SpiTarget(spec["cs"], spec["sck"], spec["mosi"], spec["miso"], replies, **opts)
    if m == "spi_flash_read":
        replies = [evaluate(spec["reply"], {**params, "d": d}, "test.device.reply") for d in data]
        width = evaluate(spec["width"], params, "test.device.width")
        half = evaluate(spec["half"], params, "test.device.half")
        delay = evaluate(spec.get("reply_delay", 0), params, "test.device.reply_delay")
        return SpiFlashRead(spec, width, half, replies, delay)
    if m == "i2c_target":
        return I2cTarget(spec["scl"], spec["sda"], spec["addr"], spec.get("reply", ()),
                         spec.get("stretch", 0))
    if m == "factory_onewire":
        return factory_onewire_device(spec, params, data, evaluate)
    raise AssertionError(f"unknown device model {m}")


# BEGIN factory hooks: onewire
class OneWireTarget:
    """DS18B20 standard or preconfigured DS2431 overdrive Read ROM."""

    def __init__(self, sig, serial, overdrive=False):
        self.sig = sig
        self.reset_min = 48 if overdrive else 480
        self.presence_delay, self.presence_width = (4, 16) if overdrive else (30, 120)
        self.read_start, self.read_end = (30, 360) if overdrive else (120, 3300)
        self.short_max = 2 if overdrive else 15
        self.zero_min, self.zero_max = (6, 16) if overdrive else (60, 120)
        prefix = bytes([0x2D if overdrive else 0x28, *serial])
        rom = prefix + bytes([frames.crc8_maxim(prefix)])
        self.rom_bits = [(byte >> bit) & 1 for byte in rom for bit in range(8)]
        self.got = []
        self.clock = 0
        self.prev = 1
        self.fall = None
        self.pull_from = self.pull_until = 0
        self.command = []
        self.read_index = None
        self.ready = False

    def initial(self):
        return {self.sig: 1}

    def step(self, out):
        self.clock += 1
        master = out[self.sig]
        if self.prev and not master:
            self.fall = self.clock
            if self.read_index is not None:
                assert self.read_index < len(self.rom_bits), "extra 1-Wire read slot"
                if not self.rom_bits[self.read_index]:
                    self.pull_from = self.clock + self.read_start
                    self.pull_until = self.clock + self.read_end
        elif not self.prev and master:
            low = self.clock - self.fall
            if low >= self.reset_min * 60:
                self.command = []
                self.read_index = None
                self.ready = True
                self.pull_from = self.clock + self.presence_delay * 60
                self.pull_until = self.pull_from + self.presence_width * 60
            elif self.read_index is not None:
                assert 60 <= low <= self.short_max * 60, f"bad 1-Wire read initiation: {low} clocks"
                self.read_index += 1
            elif self.ready:
                if 60 <= low <= self.short_max * 60:
                    self.command.append(1)
                else:
                    assert self.zero_min * 60 <= low <= self.zero_max * 60, f"bad 1-Wire write slot: {low} clocks"
                    self.command.append(0)
                if len(self.command) == 8:
                    opcode = sum(bit << i for i, bit in enumerate(self.command))
                    self.got.append(opcode)
                    assert opcode == 0x33, f"unsupported 1-Wire ROM command {opcode:#x}"
                    self.read_index = 0
        self.prev = master
        return {self.sig: master & (not self.pull_from <= self.clock < self.pull_until)}


def factory_onewire_device(spec, params, data, evaluate):
    return OneWireTarget(spec["sig"], spec["serial"], spec.get("overdrive", False))
# END factory hooks: onewire


# BEGIN factory hooks: ws2812
def pulse_runs(samples):
    """Yield (level, duration in clocks) including the initial and final run."""
    if not samples:
        return
    level, start = samples[0], 0
    for i, value in enumerate(samples):
        if value != level:
            yield level, i - start
            level, start = value, i
    yield level, len(samples) - start


def factory_ws2812_oracle(cap, params, pin):
    """Check LED timings in ns and latch complete MSB-first GRB(W) words."""
    reset = params["reset_us"] * 60
    bits = params["word_bits"]
    if bits == 24:
        high_ns = ((220, 380), (580, 1000))      # WS2812B-V5/W, Data Transfer Time
        low_ns = ((580, 1000), (580, 1000))
    else:
        high_ns = ((150, 450), (450, 750))       # SK6812, 0.30/0.60 us ? 0.15 us
        low_ns = ((750, 1050), (450, 750))
    words = []
    value = count = high = 0
    for level, duration in pulse_runs(cap[pin]):
        if level:
            high = duration
            continue
        if not high:
            continue
        width = high * 1000 / 60
        symbols = [bit for bit, (lo, hi) in enumerate(high_ns) if lo <= width <= hi]
        assert len(symbols) == 1, f"invalid LED high pulse: {width:.1f} ns"
        value = (value << 1) | symbols[0]
        count += 1
        if duration >= reset:
            assert count == bits, f"LED latched after {count} bits, expected {bits}"
            words.append(value)
            value = count = 0
        else:
            assert count < bits, f"LED reset shorter than {params['reset_us']} us"
            width = duration * 1000 / 60
            lo, hi = low_ns[symbols[0]]
            assert lo <= width <= hi, f"invalid LED low pulse: {width:.1f} ns"
            assert 72 <= high + duration <= 78, "LED bit cell outside nominal 800 kbps grid"
        high = 0
    assert not high and not count, "capture ended before the LED latch"
    return words


ORACLES["factory_ws2812"] = factory_ws2812_oracle
# END factory hooks: ws2812


# BEGIN factory hooks: sent
def factory_sent_oracle(cap, params, pin):
    """Decode J2716 falling-edge intervals using each frame's calibration."""
    low = 0
    intervals = []
    tick = params["tick_clocks"]
    for level, duration in pulse_runs(cap[pin]):
        if not level:
            assert 4 * tick <= duration <= 6 * tick, f"invalid SENT low pulse: {duration} clocks"
            low = duration
        elif low:
            intervals.append(low + duration)
            low = 0
    out = []
    crc_table = (0, 13, 7, 10, 14, 3, 9, 4, 1, 12, 6, 11, 15, 2, 8, 5)
    assert len(intervals) % 9 == 1, "incomplete SENT frame or missing terminating edge"
    for offset in range(0, len(intervals) - 1, 9):
        sync = intervals[offset]
        assert abs(sync - 56 * tick) <= tick / 2, f"invalid SENT sync interval: {sync} clocks"
        measured_tick = sync / 56
        nibbles = [round(delta / measured_tick) - 12 for delta in intervals[offset + 1:offset + 9]]
        assert all(0 <= nibble <= 15 for nibble in nibbles), f"invalid SENT nibbles {nibbles}"
        expected = 5
        for nibble in nibbles[1:-1]:
            expected = crc_table[expected] ^ nibble
        if not params["legacy"]:
            expected = crc_table[expected]
        assert nibbles[-1] == expected, f"SENT CRC {nibbles[-1]:x}, expected {expected:x}"
        out.append(sum(n << (4 * i) for i, n in enumerate(reversed(nibbles[:-1]))))
    return out


ORACLES["factory_sent"] = factory_sent_oracle
# END factory hooks: sent


# BEGIN factory hooks: rc_ppm
def factory_rc_ppm_oracle(cap, params, pin):
    """Recover channel intervals and sync from successive marker starts."""
    starts = []
    clock = 0
    for level, duration in pulse_runs(cap[pin]):
        if level:
            assert abs(duration - 300 * 60) <= 120, "CPPM marker is outside 300 us ? 2 us"
            starts.append(clock)
        clock += duration

    channels = []
    begin = 0
    for i, (start, end) in enumerate(zip(starts, starts[1:])):
        clocks = end - start
        if clocks > 3500 * 60:
            assert i - begin == 8, "CPPM sync gap did not follow eight channels"
            assert abs(end - starts[begin] - params["frame_us"] * 60) <= 1500, "CPPM frame period mismatch"
            begin = i + 1
        else:
            interval = round(clocks / 600) * 10
            assert 1000 <= interval <= 2000 and abs(clocks - interval * 60) <= 180, "bad CPPM channel interval"
            channels.append(interval)
    assert starts and begin == len(starts) - 1, "CPPM capture ended before a sync interval completed"
    return channels


ORACLES["factory_rc_ppm"] = factory_rc_ppm_oracle
# END factory hooks: rc_ppm


# BEGIN factory hooks: dshot
def factory_dshot_oracle(cap, params, pin):
    """Decode Betaflight DShot pulse duties and check the four-nibble syndrome."""
    cell = 60_000 // params["rate"]
    tolerance = cell * 0.03
    high = count = value = 0
    words = []
    for level, duration in pulse_runs(cap[pin]):
        if level:
            high = duration
        elif high:
            bit = high > cell * 0.56
            ideal = cell * (0.75 if bit else 0.375)
            assert abs(high - ideal) <= tolerance, f"incorrect DShot high width: {high} clocks"
            count += 1
            value = (value << 1) | bit
            if duration >= 2 * cell:
                assert count == 16, f"DShot gap after {count} bits"
                checksum = 0
                for shift in (0, 4, 8, 12):
                    checksum ^= (value >> shift) & 15
                assert checksum == 0, f"DShot checksum mismatch in {value:#06x}"
                words.append(value >> 4)
                count = value = 0
            else:
                assert abs(high + duration - cell) <= tolerance, "incorrect DShot bit period"
            high = 0
    assert not high and not count, "incomplete DShot capture"
    return words


ORACLES["factory_dshot"] = factory_dshot_oracle
# END factory hooks: dshot
