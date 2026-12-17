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
DEVICES = {}   # device model name -> factory(spec, params, data, evaluate); append-only


def iso7816_t0_oracle(cap, params):
    return [[ch.byte, int(ch.parity_ok), int(ch.error)]
            for ch in frames.iso7816_t0_capture(cap, params["period"])]


ORACLES["iso7816_t0"] = iso7816_t0_oracle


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


def sigrok_uart_format(spec, params, values):
    """Pin decoder options and labels for the configured UART format."""
    bits = params["data_bits"]
    parity = ("none", "even", "odd", "one", "zero")[params["parity"]]
    # Sigrok 0.5.3 caps its choices at 1.5 stop bits. uart_frames checks
    # the exact configured stop interval independently.
    stop = min(params["stop_half_bits"], 3) / 2
    return {
        **spec,
        "stack": f"uart:rx=0:baudrate={{baud}}:data_bits={bits}:parity={parity}:stop_bits={stop}",
        "ann": "uart=rx-data:rx-parity-err:rx-warnings",
        "expect": [f"{value:0{(bits + 3) // 4}X}" for value in values],
    }


def run_sigrok(specs, cap, params, log=print, vectors=None):
    """Run each test.sigrok entry; returns a list of error strings."""
    import sigrok
    errs = []
    for spec in specs or []:
        try:
            if spec.get("iso7816_t0"):
                # Feed clean character windows to the UART decoder. The ISO
                # oracle checks parity faults and guard pulses on the full bus.
                p = params["period"]
                io = cap["IO"]
                windows = [1] * p
                for ch in frames.iso7816_t0_capture(cap, p):
                    if ch.parity_ok:
                        windows.extend(io[ch.start:ch.start + 41 * p // 4])
                        windows.extend([1] * (7 * p // 4))
                msg = sigrok.check({
                    "pins": ["IO"],
                    "stack": "uart:rx=0:baudrate={baud}:parity=even",
                    "ann": "uart=rx-data:rx-parity-err:rx-warnings",
                    "expect": spec["expect"],
                }, {"IO": windows}, params)
                log(msg)
                continue
            if spec.get("uart_format"):
                spec = sigrok_uart_format(spec, params, vectors.line)
            if spec.get("spdif_acquisition"):
                log(sigrok.check(spec, spdif_acquisition_capture(cap, spec["pin"]), params, vectors))
                continue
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


class I2cController:
    """External open-drain controller. Honor stretching and sample ACK in bit 9."""

    def __init__(self, scl, sda, half, transfers):
        self.scl, self.sda, self.half = scl, sda, half
        self.transfers = transfers
        self.got = []
        self.script = None
        self.remaining = 0
        self.duration = 0
        self.clock, self.data, self.sample = 1, 1, None
        self.bit_count = self.word = self.stretch = 0

    def initial(self):
        return {self.scl: 1, self.sda: 1}

    def start(self):
        self.script = iter(self._steps())

    def _bit(self, level, sample=None):
        low = max(self.half, 82)              # fast-mode tLOW >= 1.3 us
        yield 0, level, None, low
        yield 1, level, sample, 2 * self.half - low

    def _steps(self):
        stopped = True
        for header, payload, stop in self.transfers:
            if not stopped:
                yield 0, 1, None, self.half
            yield 1, 1, None, self.half
            yield 1, 0, None, self.half       # START or repeated START
            for i, byte in enumerate([header] + payload):
                reading = i and header & 1
                for shift in range(7, -1, -1):
                    yield from self._bit(1 if reading else (byte >> shift) & 1, True)
                ack = int(i == len(payload)) if reading else 1
                yield from self._bit(ack, True)
            if stop:
                yield 0, 0, None, self.half
                yield 1, 0, None, self.half
                yield 1, 1, None, self.half   # STOP
            stopped = stop

    def step(self, out):
        if self.script is not None and self.remaining == 0:
            self.clock, self.data, self.sample, self.duration = next(self.script, (1, 1, None, self.half))
            self.remaining = self.duration
            self.stretch = 0
        clk, data = self.clock & out[self.scl], self.data & out[self.sda]
        if self.remaining and self.clock == clk:
            self.remaining -= 1
            if self.remaining == self.duration // 2 and self.sample:
                self.word = (self.word << 1) | data
                self.bit_count += 1
                if self.bit_count == 9:
                    # Record the bus byte, ACK bit, and whether the target held
                    # SCL low after the controller released it for this ACK.
                    self.got.append([self.word >> 1, self.word & 1, bool(self.stretch)])
                    self.bit_count = self.word = 0
        elif self.remaining:
            self.stretch += 1
            assert self.stretch < 20_000, "I2C target held SCL low past the bench timeout"
        return {self.scl: clk, self.sda: data}


class MicrowireEeprom:
    """Microchip 93LC46/66 x8 READ, including dummy bit and address rollover."""

    def __init__(self, spec, address_bits, half):
        self.cs, self.clk, self.di, self.dout = (spec[s] for s in ("cs", "clk", "di", "dout"))
        self.addr_bits = address_bits
        self.period = 2 * half
        self.mask = (1 << address_bits) - 1
        self.cs_prev = self.clock = self.count = self.command = 0
        self.cycles = self.last_rise = 0
        self.drive = 1
        self.got = []

    def initial(self):
        return {self.dout: 1}

    def step(self, out):
        self.cycles += 1
        cs, clk = out[self.cs], out[self.clk]
        header = 3 + self.addr_bits
        if not cs:
            if self.cs_prev and self.count:
                assert self.count == header + 16 and not clk, "Microwire CS ended outside a two-byte read"
            self.count = self.command = 0
            self.drive = 1
        elif clk and not self.clock:
            if self.count:
                assert self.cycles - self.last_rise == self.period, "Microwire clock period"
            self.last_rise = self.cycles
            self.count += 1
            if self.count <= header:
                self.command = (self.command << 1) | out[self.di]
                if self.count == header:
                    assert self.command >> self.addr_bits == 0b110, "Microwire expected start and READ opcode"
                    self.got.append(self.command & self.mask)
                    self.drive = 0           # dummy zero on the final address edge
            else:
                offset, bit = divmod(self.count - header - 1, 8)
                location = (self.got[-1] + offset) & self.mask
                self.drive = (frames.microwire_memory(location) >> (7 - bit)) & 1
        self.cs_prev, self.clock = cs, clk
        return {self.dout: self.drive}


class NesGamepad:
    """NES/SNES pad: parallel latch, then shift on each rising clock edge."""

    def __init__(self, spec, bits, reports):
        self.clock, self.latch, self.data = (spec[s] for s in ("clock", "latch", "data"))
        self.bits, self.reports = bits, reports
        self.prev_clock, self.prev_latch = 1, 0
        self.shifted = self.latched = self.held = 0
        self.left = 0
        self.armed = False
        self.got = []

    def initial(self):
        return {self.data: 1}

    def step(self, out):
        clk, latch = out[self.clock], out[self.latch]
        if latch:
            assert clk, "gamepad clock left idle during latch"
            self.held += 1
            if not self.prev_latch:
                self.armed = True
                assert not self.left, "new latch interrupted a previous gamepad report"
                assert len(self.got) < len(self.reports), "unexpected gamepad latch"
                self.latched = self.reports[len(self.got)]
                self.left, self.shifted = self.bits, 0
        elif self.prev_latch:
            assert self.held >= 720, "gamepad latch pulse shorter than 12 us at 60 MHz"
            self.held = 0
        elif self.armed and not clk and self.prev_clock:
            assert self.left, "gamepad clocked outside a poll"
        elif clk and not self.prev_clock and self.left:
            self.shifted = (self.shifted << 1) | ((self.latched >> (self.left - 1)) & 1)
            self.left -= 1
            if not self.left:
                self.got.append(self.shifted)
        self.prev_clock, self.prev_latch = clk, latch
        return {self.data: (self.latched >> (self.left - 1)) & 1 if self.left else 1}


class SgpioBackplane:
    """SFF-8485 target: falling-edge capture and three bits per drive."""

    def __init__(self, spec, slots, half):
        self.clk, self.load, self.out, self.inp = (spec[s] for s in ("clock", "load", "output", "input"))
        self.width = slots * 3
        self.period = 2 * half
        self.prev, self.drive = 1, 1
        self.cycles = self.last_fall = 0
        self.bits = None
        self.got = []

    def initial(self):
        return dict.fromkeys((self.clk, self.load, self.out, self.inp), 1)

    def step(self, out):
        self.cycles += 1
        clk, load = out[self.clk], out[self.load]
        if not self.prev and clk and self.bits is not None:
            self.drive = int(len(self.bits) % 3 == 1)
        if self.prev and not clk:
            if self.bits:
                assert abs(self.cycles - self.last_fall - self.period) <= 8, "SGPIO clock period"
            self.last_fall = self.cycles
            if self.bits is not None:
                self.bits.append(out[self.out])
                assert len(self.bits) <= self.width, "SGPIO missing end-of-frame SLoad"
            if load:
                if self.bits is not None:
                    assert len(self.bits) == self.width, "SGPIO marker mid-frame"
                    self.got.append(sum(bit << i for i, bit in enumerate(reversed(self.bits))))
                self.bits = []
        self.prev = clk
        return {self.clk: clk, self.load: load, self.out: out[self.out], self.inp: self.drive}


class PsxDigitalPad:
    """PSX digital pad poll with an absent pad on the second ATT assertion."""

    def __init__(self, spec, half):
        self.att, self.cmd, self.clk, self.data, self.ack = (spec[s] for s in ("att", "cmd", "clk", "data", "ack"))
        self.half = half
        self.prev_att = self.prev_clk = self.reply_bit = 1
        self.poll = self.byte = self.bit = self.command = self.cycles = 0
        self.ack_at = self.fell_at = 0
        self.last_rise = 0
        self.started = False
        self.got = []

    def initial(self):
        return {self.data: 1, self.ack: 1}

    def step(self, out):
        att, clk = out[self.att], out[self.clk]
        self.cycles += 1
        if att and clk:
            self.started = True
        if self.started and not att:
            if self.prev_att:
                self.poll += 1
                self.byte = self.bit = self.command = self.ack_at = 0
            if not clk and self.prev_clk:
                self.fell_at = self.cycles
                if self.poll == 1:
                    reply = [0xFF, 0x41, 0x5A, 0xFE, 0x7F][self.byte]
                    self.reply_bit = (reply >> self.bit) & 1
            elif clk and not self.prev_clk and self.fell_at:
                self.last_rise = self.cycles
                assert abs(self.cycles - self.fell_at - self.half) <= 8, "PSX clock low time"
                assert self.poll == 1 or self.byte == 0, "PSX console continued after a missing ACK"
                self.command |= out[self.cmd] << self.bit
                self.bit += 1
                if self.bit == 8:
                    self.got.append(self.command)
                    self.byte += 1
                    self.bit = self.command = 0
                    self.ack_at = self.cycles + 300 if self.poll == 1 and self.byte < 5 else 0
        elif att and not self.prev_att and self.poll:
            assert not self.bit and self.byte == (5 if self.poll == 1 else 1), "PSX ATT ended mid-poll"
            if self.poll == 2:
                assert 5984 <= self.cycles - self.last_rise <= 6096, "PSX missing ACK timeout"
            self.reply_bit = 1
            self.ack_at = self.fell_at = 0
        self.prev_clk, self.prev_att = clk, att
        ack = int(not (self.ack_at and self.ack_at <= self.cycles < self.ack_at + 150))
        return {self.data: self.reply_bit, self.ack: ack}
class Iso7816Card:
    """Cold-reset ATR, one rejected command character, and a damaged status byte."""

    def __init__(self, period, atr, status):
        self.p = period
        self.atr, self.status = atr, status
        self.clock = 0
        self.got = []
        self.previous = 1
        self.reset = False
        self.schedule = deque()
        self.start = None
        self.bad_status = None
        self.reject = True

    def initial(self):
        return {"IO": 1}

    def _send(self, at, byte, corrupt=False):
        bits = [int(bit) for bit in f"{byte:08b}"[::-1]]
        self.schedule.append((at, [0, *bits, (sum(bits) % 2) ^ corrupt, 1, 1]))

    def step(self, out):
        self.clock += 1
        now, p = self.clock, self.p
        assert now <= 200 * p, f"T=0 card: exchange timed out after receiving {self.got}"
        if not self.reset and out["RST"]:
            self.reset = True
            # A first start at 744 card clocks is within the cold-reset window.
            for i, byte in enumerate(self.atr):
                self._send(now + (2 + 12 * i) * p, byte)
        if self.schedule and now >= self.schedule[0][0] + 12 * p:
            self.schedule.popleft()
        if self.bad_status is not None and now == self.bad_status + 11 * p:
            assert out["IO"] == 0, "T=0 card did not see terminal's parity-error signal"
            retry = self.bad_status + 14 * p
            for i, byte in enumerate(self.status):
                self._send(retry + 12 * i * p, byte)
        if self.schedule:
            at, bits = self.schedule[0]
            level = bits[(now - at) // p] if now >= at else 1
        else:
            level = self._receive(out["IO"])
        self.previous = out["IO"]
        return {"IO": out["IO"] & level}

    def _receive(self, line):
        if not self.reset or len(self.got) == 5:
            return 1
        now, p = self.clock, self.p
        if self.start is None and self.previous and not line:
            self.start, self.bits = now, []
        if self.start is None:
            return 1
        age = now - self.start
        if age == (2 * len(self.bits) + 1) * p // 2 and len(self.bits) < 10:
            self.bits.append(line)
        if age == 10 * p + p // 2:
            assert self.bits[0] == 0 and sum(self.bits[1:]) % 2 == 0, "T=0 card: invalid command character"
            byte = sum(bit << k for k, bit in enumerate(self.bits[1:9]))
            if not self.reject:
                self.got.append(byte)
                self.start = None
                if len(self.got) == 5:
                    self.bad_status = now + 6 * p - p // 2
                    self._send(self.bad_status, self.status[0], corrupt=True)
                return 1
        if self.reject and age == 12 * p:
            self.reject = False
            self.start = None
            return 1
        return int(not (self.reject and 21 * p // 2 <= age < 12 * p))


def make_device(spec, params, data, evaluate):
    """Device from a protocol's test.device section; evaluate = weavec.evaluate."""
    m = spec["model"]
    if m == "iso7816_t0":
        return Iso7816Card(params["period"], spec["atr"], spec["status"])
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
    if m == "i2c_controller":
        half = evaluate(spec["half"], params, "test.device.half")
        return I2cController(spec["scl"], spec["sda"], half, frames.i2c_target_transfers(params["addr"]))
    if m == "microwire":
        return MicrowireEeprom(spec, params["addr_bits"], params["half"])
    if m == "nes_gamepad":
        return NesGamepad(spec, params["bits"], data)
    if m == "sgpio":
        return SgpioBackplane(spec, params["slots"], params["half"])
    if m == "psx":
        return PsxDigitalPad(spec, params["half"])
    # BEGIN factory device: i2s
    if m == "factory_i2s":
        return factory_i2s_device(spec, params, data, evaluate)
    # END factory device: i2s
    # BEGIN factory device: i2s_target
    if m == "factory_i2s_target":
        return factory_i2s_target_device(spec, params, data, evaluate)
    # END factory device: i2s_target
    # BEGIN factory device: jtag
    if m == "factory_jtag":
        return factory_jtag_device(spec, params, data, evaluate)
    # END factory device: jtag
    # BEGIN factory device: swd
    if m == "factory_swd":
        return factory_swd_device(spec, params, data, evaluate)
    # END factory device: swd
    # BEGIN factory device: tdm
    if m == "factory_tdm":
        return factory_tdm_device(spec, params, data, evaluate)
    # END factory device: tdm
    # BEGIN factory device: pdm
    if m == "factory_pdm":
        return factory_pdm_device(spec, params, data, evaluate)
    # END factory device: pdm
    if m == "can":
        return CanPeer(params["period"])
    if m == "hdlc":
        return HdlcPeer(params)
    if m == "factory_onewire":
        return factory_onewire_device(spec, params, data, evaluate)
    if m in DEVICES:                      # top-level registry (tools/new_proto.py)
        return DEVICES[m](spec, params, data, evaluate)
    raise AssertionError(f"unknown device model {m}")


class I2sReceiver:
    """NXP UM11732 sections 3.1 and 3.2: changes of WS label the preceding LSB."""

    def __init__(self, spec):
        self.bclk, self.ws, self.sd = (spec[k] for k in ("bclk", "ws", "sd"))
        self.last_clock = 0
        self.channel = 1
        self.started = False
        self.bits = 0
        self.word = 0
        self.got = []

    def initial(self):
        return {}

    def step(self, pins):
        clk, channel, bit = (pins[k] for k in (self.bclk, self.ws, self.sd))
        if clk and not self.last_clock:
            if self.started:
                self.word = (self.word << 1) | bit
                self.bits += 1
            if channel != self.channel:
                if self.started:
                    assert self.bits == 32, f"WS changed after {self.bits} data bits"
                    self.got.append(self.word)
                else:
                    assert channel == 0, "first I2S word must be left"
                    self.started = True
                self.channel, self.bits, self.word = channel, 0, 0
        self.last_clock = clk
        return {}


def factory_i2s_oracle(cap, params, **opts):
    """Check continuous BCLK and stable data at each of its sampling edges."""
    clock, ws, data = (cap[opts[k]] for k in ("bclk", "ws", "sd"))
    edges = [i for i in range(1, len(clock)) if clock[i] != clock[i - 1]]
    assert edges, "no I2S bit clock"
    div = params["div"]
    for prev, now in zip(edges, edges[1:]):
        assert div // 256 <= now - prev <= (div + 255) // 256, "I2S BCLK gap"
    assert abs((edges[-1] - edges[0]) * 256 - (len(edges) - 1) * div) < 256, "I2S BCLK rate"
    setup = (div + 639) // 640  # two-tenths of one bit period (UM11732 Figure 3)
    for tick in edges:
        if clock[tick]:
            assert all(v == ws[tick] for v in ws[tick - setup:tick]), "I2S WS setup"
            assert all(v == data[tick] for v in data[tick - setup:tick]), "I2S SD setup"
    receiver = I2sReceiver(opts)
    for levels in zip(clock, ws, data):
        receiver.step(dict(zip((opts["bclk"], opts["ws"], opts["sd"]), levels)))
    return receiver.got


ORACLES.update(factory_i2s=factory_i2s_oracle, factory_i2s_target=factory_i2s_oracle)


def factory_i2s_device(spec, params, data, evaluate):
    return I2sReceiver(spec)


class I2sTransmitter:
    """External I2S transmitter, with channel changes on the falling BCLK."""

    def __init__(self, spec, words, div):
        self.bclk, self.ws, self.sd = (spec[k] for k in ("bclk", "ws", "sd"))
        self.div = div
        # The opening clock contains the dummy bit for the initial WS transition.
        self.samples = [(0, 0)]
        for channel, word in enumerate(words):
            self.samples.extend(((channel + (i == 0)) % 2, (word >> i) & 1)
                                for i in range(31, -1, -1))
        self.got = []
        self.position = 0
        self.phase = 0
        self.running = False
        self.levels = {self.bclk: 0, self.ws: 1, self.sd: 0}

    def initial(self):
        return self.levels.copy()

    def start(self):
        self.running = True
        self.levels[self.ws] = 0

    def step(self, out):
        if self.running:
            self.phase += 256
            if self.phase >= self.div:
                self.phase -= self.div
                if self.levels[self.bclk]:
                    self.levels[self.bclk] = 0
                    self.position += 1
                    if self.position == len(self.samples):
                        self.running = False
                    else:
                        self.levels[self.ws], self.levels[self.sd] = self.samples[self.position]
                else:
                    self.levels[self.bclk] = 1
        return self.levels.copy()


def factory_i2s_target_device(spec, params, data, evaluate):
    return I2sTransmitter(spec, data, params["div"])


class JtagTap:
    """IEEE 1149.1 Figure 6-1, with a four-bit IR, IDCODE, and BYPASS."""

    NEXT = {
        "RESET": ("IDLE", "RESET"), "IDLE": ("IDLE", "SELECT_DR"),
        "SELECT_DR": ("CAPTURE_DR", "SELECT_IR"), "SELECT_IR": ("CAPTURE_IR", "RESET"),
        "CAPTURE_DR": ("SHIFT_DR", "EXIT1_DR"), "CAPTURE_IR": ("SHIFT_IR", "EXIT1_IR"),
        "SHIFT_DR": ("SHIFT_DR", "EXIT1_DR"), "SHIFT_IR": ("SHIFT_IR", "EXIT1_IR"),
        "EXIT1_DR": ("PAUSE_DR", "UPDATE_DR"), "EXIT1_IR": ("PAUSE_IR", "UPDATE_IR"),
        "PAUSE_DR": ("PAUSE_DR", "EXIT2_DR"), "PAUSE_IR": ("PAUSE_IR", "EXIT2_IR"),
        "EXIT2_DR": ("SHIFT_DR", "UPDATE_DR"), "EXIT2_IR": ("SHIFT_IR", "UPDATE_IR"),
        "UPDATE_DR": ("IDLE", "SELECT_DR"), "UPDATE_IR": ("IDLE", "SELECT_DR"),
    }

    def __init__(self, idcode):
        self.idcode = idcode
        self.state = "RESET"
        self.ir = 1
        self.width = 0
        self.shift = 0
        self.tdi = self.tdo = self.bits = 0
        self.scans = []

    @property
    def output(self):
        return self.shift & 1 if self.state.startswith("SHIFT") else 0

    def raise_clock(self, tms, tdi):
        old = self.state
        self.state = self.NEXT[old][tms]
        if old == "CAPTURE_IR":
            self.width, self.shift = 4, 1
        elif old == "CAPTURE_DR":
            self.width, self.shift = (32, self.idcode) if self.ir == 1 else (1, 0)
        if old.startswith("CAPTURE"):
            self.tdi = self.tdo = self.bits = 0
        if old.startswith("SHIFT"):
            self.tdi |= tdi << self.bits
            self.tdo |= (self.shift & 1) << self.bits
            self.bits += 1
            self.shift = (self.shift >> 1) | (tdi << (self.width - 1))
        if self.state == "RESET":
            self.ir = 1
        if self.state.startswith("UPDATE") and self.bits:
            register = self.state[-2:]
            self.scans.append([register, self.bits, self.tdi, self.tdo])
            if register == "IR":
                self.ir = self.shift


class JtagTarget:
    def __init__(self, spec):
        self.tck, self.tms, self.tdi, self.tdo = (spec[k] for k in ("tck", "tms", "tdi", "tdo"))
        self.tap = JtagTap(frames.JTAG_IDCODE)
        self.got = self.tap.scans
        self.last_clock = self.bit = 0

    def initial(self):
        return {self.tdo: 0}

    def step(self, pins):
        clk = pins[self.tck]
        if clk > self.last_clock:
            self.tap.raise_clock(pins[self.tms], pins[self.tdi])
        elif clk < self.last_clock:
            self.bit = self.tap.output
        self.last_clock = clk
        return {self.tdo: self.bit}


def factory_jtag_oracle(cap, params, tck, tms, tdi, tdo, **opts):
    tap = JtagTap(frames.JTAG_IDCODE)
    last = cap[tck][0]
    reset_clocks = rises = 0
    falling = rising = None
    slot_jitter = 3  # host slot and sequencer WAIT-to-SETP latency
    for i, clk in enumerate(cap[tck][1:], 1):
        if cap[tms][i] != cap[tms][i - 1] or cap[tdi][i] != cap[tdi][i - 1]:
            assert last == 1 and clk == 0, "TMS/TDI changed away from falling TCK"
        if clk < last:
            if rising is not None and rises % 8:
                assert abs(i - rising - params["half"]) <= slot_jitter, "TCK high timing"
            falling = i
        if clk > last:
            assert falling is not None, "missing falling TCK edge"
            assert abs(i - falling - params["half"]) <= slot_jitter, "TCK low timing"
            rising = i
            rises += 1
            if reset_clocks < 5:
                assert cap[tms][i], "TAP reset requires five high TMS clocks"
                reset_clocks += 1
            assert tap.output == cap[tdo][i], f"wrong TDO at {tap.state}"
            tap.raise_clock(cap[tms][i], cap[tdi][i])
        last = clk
    assert reset_clocks == 5 and tap.state == "IDLE", "incomplete TAP walk"
    return tap.scans


ORACLES["factory_jtag"] = factory_jtag_oracle


def factory_jtag_device(spec, params, data, evaluate):
    return JtagTarget(spec)


def lsb_value(bits):
    return sum(bit << i for i, bit in enumerate(bits))


class SwdEntry:
    """Arm IHI 0031G B5.2.1: reset, SWJ select, reset, then idle."""

    def __init__(self):
        self.phase = "first reset"
        self.ones = 0
        self.switch = []

    def sample(self, bit):
        if self.phase == "switch":
            self.switch.append(bit)
            if len(self.switch) == 16:
                assert lsb_value(self.switch) == 0xE79E, "invalid JTAG-to-SWD sequence"
                self.phase = "second reset"
                self.ones = 0
        elif self.phase == "idle":
            assert bit == 0, "SWD line reset needs at least two idle clocks"
            self.phase = "ready"
        elif bit:
            self.ones += 1
        elif self.ones >= 50:
            if self.phase == "first reset":
                self.phase = "switch"
                self.switch = [bit]
            else:
                self.phase = "idle"
        else:
            self.ones = 0


def swd_header(bits):
    """Arm IHI 0031G B4.2: start, APnDP, RnW, A2, A3, parity, stop, park."""
    start, ap, read, a2, a3, parity, stop, park = bits
    assert (start, stop, park) == (1, 0, 1), "bad SWD framing"
    assert (ap ^ read ^ a2 ^ a3) == parity, "bad SWD request parity"
    assert read, "this fixture handles read requests"
    return ap, (a3 << 3) | (a2 << 2)


class SwdTarget:
    """Arm IHI 0031G B4.2/B4.3: SW-DP fixture with overrun detection disabled."""

    def __init__(self, spec):
        self.clock, self.drive, self.bus = (spec[k] for k in ("clock", "drive", "bus"))
        self.oe_signals = (self.drive,)
        self.entry = SwdEntry()
        self.request = []
        self.pending_replies = deque()
        self.reply = None
        self.turnaround = False
        self.last_clock = 0
        self.got = []
        self.ap_responses = deque([2, 4])

    def initial(self):
        return {self.bus: 1}

    def step(self, pins):
        clk, host, oe = (pins[k] for k in (self.clock, self.drive, f"{self.drive}.oe"))
        if clk > self.last_clock:
            if self.entry.phase != "ready":
                assert oe, "host released SWDIO during SWJ entry"
                self.entry.sample(host)
            elif self.turnaround:
                assert not oe, "host drove SWDIO during target data or turnaround"
                if self.pending_replies:
                    self.reply = self.pending_replies.popleft()
                else:
                    self.turnaround = False
            else:
                assert oe, "host released SWDIO during request or idle"
                if host or self.request:
                    self.request.append(host)
                if len(self.request) == 8:
                    ap, address = swd_header(self.request)
                    self.got.append([ap, address])
                    self.request = []
                    assert address == 0, f"unexpected register address {address:#x}"
                    ack = self.ap_responses.popleft() if ap else 1
                    self.pending_replies.extend((ack >> i) & 1 for i in range(3))
                    if ack == 1:
                        word = frames.SWD_DPIDR
                        self.pending_replies.extend((word >> i) & 1 for i in range(32))
                        self.pending_replies.append(word.bit_count() & 1)
                    self.pending_replies.append(None)
                    self.turnaround = True
        assert not (oe and self.reply is not None), "SWDIO contention"
        self.last_clock = clk
        return {self.bus: host if oe else 1 if self.reply is None else self.reply}


def factory_swd_oracle(cap, params, clock, bus, **opts):
    edges = [i for i in range(1, len(cap[clock])) if cap[clock][i] > cap[clock][i - 1]]
    bits = [cap[bus][i] for i in edges]
    entry = SwdEntry()
    cursor = 0
    while cursor < len(bits) and entry.phase != "ready":
        entry.sample(bits[cursor])
        cursor += 1
    assert entry.phase == "ready", "incomplete SWJ entry"
    got = []
    while cursor < len(bits):
        if not bits[cursor]:
            cursor += 1
            continue
        begin = cursor
        assert cursor + 13 <= len(bits), "truncated SWD header or ACK"
        ap, address = swd_header(bits[cursor:cursor + 8])
        cursor += 9  # request and first turnaround
        ack = lsb_value(bits[cursor:cursor + 3])
        cursor += 3
        assert ack in (1, 2, 4), f"bad SWD ACK {ack}"
        word = None
        if ack == 1:
            assert cursor + 34 <= len(bits), "truncated SWD data, parity or turnaround"
            word = lsb_value(bits[cursor:cursor + 32])
            assert word.bit_count() % 2 == bits[cursor + 32], "bad SWD read parity"
            cursor += 33
        cursor += 1  # second turnaround
        assert bits[cursor:cursor + 8] == [0] * 8, "SWD needs eight idle clocks before parking"
        cursor += 8
        for prev, now in zip(edges[begin:cursor - 1], edges[begin + 1:cursor]):
            assert abs(now - prev - 2 * params["half"]) <= 3, "SWCLK gap within transfer"
        got.append([ap, address, ack, word])
    return got


ORACLES["factory_swd"] = factory_swd_oracle


def factory_swd_device(spec, params, data, evaluate):
    return SwdTarget(spec)


class TdmReceiver:
    """DSP mode A: the active frame bit accompanies the preceding slot's LSB."""

    def __init__(self, spec, channels):
        self.clock, self.frame, self.data = (spec[k] for k in ("clock", "frame", "data"))
        self.channels = channels
        self.last_clock = self.bits = self.word = 0
        self.frame_bits = None
        self.got = []

    def initial(self):
        return {}

    def step(self, pins):
        clk, fs, bit = (pins[k] for k in (self.clock, self.frame, self.data))
        if clk > self.last_clock:
            if self.frame_bits is not None:
                self.frame_bits += 1
                self.bits += 1
                self.word = (self.word << 1) | bit
                if self.bits == 32:
                    self.got.append(self.word)
                    self.bits = self.word = 0
                assert bool(fs) == (self.frame_bits == self.channels * 32), "TDM frame-sync spacing"
            if fs:
                self.frame_bits = 0
        self.last_clock = clk
        return {}


def factory_tdm_oracle(cap, params, **opts):
    clock = cap[opts["clock"]]
    edges = [i for i in range(1, len(clock)) if clock[i] != clock[i - 1]]
    assert edges and all(b - a == params["half"] for a, b in zip(edges, edges[1:])), "TDM BCLK gap"
    rx = TdmReceiver(opts, params["channels"])
    pins = (opts["clock"], opts["frame"], opts["data"])
    for values in zip(*(cap[p] for p in pins)):
        rx.step(dict(zip(pins, values)))
    return rx.got


ORACLES["factory_tdm"] = factory_tdm_oracle


def factory_tdm_device(spec, params, data, evaluate):
    return TdmReceiver(spec, params["channels"])


class PdmMicrophone:
    """Single-phase data source with a different bit-density pattern per word."""

    def __init__(self, spec):
        self.clock, self.dout, self.din = (spec[k] for k in ("clock", "dout", "din"))
        self.bits = deque((word >> i) & 1 for word in frames.PDM_MIC_WORDS
                          for i in range(31, -1, -1))
        self.bit = self.bits.popleft()
        self.last_clock = self.count = self.word = 0
        self.got = []

    def initial(self):
        return {self.din: self.bit}

    def step(self, pins):
        clk = pins[self.clock]
        if clk > self.last_clock:
            self.word = (self.word << 1) | pins[self.dout]
            self.count += 1
            if self.count % 32 == 0:
                self.got.append(self.word)
                self.word = 0
        elif clk < self.last_clock and self.bits:
            self.bit = self.bits.popleft()
        self.last_clock = clk
        return {self.din: self.bit}


def factory_pdm_oracle(cap, params, clock, dout, din, **opts):
    clk = cap[clock]
    edges = [i for i in range(1, len(clk)) if clk[i] != clk[i - 1]]
    assert edges, "no PDM clock edges"
    div = params["div"]
    assert all(div // 256 <= b - a <= (div + 255) // 256
               for a, b in zip(edges, edges[1:])), "PDM CLK gap"
    assert abs((edges[-1] - edges[0]) * 256 - (len(edges) - 1) * div) < 256, "PDM CLK rate"
    rises = [i for i in edges if clk[i]]
    assert len(rises) % 32 == 0, "incomplete PDM host word"
    words = []
    for pin in (dout, din):
        bitstream = cap[pin]
        assert all(bitstream[i] == bitstream[i - 1] for i in rises), "PDM data changed at sample edge"
        assert all(bitstream[i] == bitstream[i - 1] or not clk[i]
                   for i in range(edges[0], edges[-1])), "PDM data changed during high clock"
        words.append([lsb_value([bitstream[i] for i in reversed(rises[j:j + 32])])
                      for j in range(0, len(rises), 32)])
    return words


ORACLES["factory_pdm"] = factory_pdm_oracle


def factory_pdm_device(spec, params, data, evaluate):
    return PdmMicrophone(spec)


# BEGIN factory hooks: can
def decode_can_bits(bits):
    """Decode one Classical CAN frame and return its message and ACK index."""
    clean = []
    pos = 0
    end = None
    while end is None or len(clean) < end:
        assert pos < len(bits), "CAN frame ended before CRC"
        clean.append(bits[pos])
        pos += 1
        if pos >= 5 and bits[pos - 5:pos] == [bits[pos - 1]] * 5:
            assert pos < len(bits) and bits[pos] != bits[pos - 1], "CAN stuffing violation"
            pos += 1
        if len(clean) == 14:
            extended = bool(clean[13])
            data_start = 39 if extended else 19
        if len(clean) >= 14 and len(clean) == data_start:
            length = int("".join(map(str, clean[-4:])), 2)
            assert length <= 8, "invalid Classical CAN DLC"
            end = data_start + 8 * length + 15

    assert clean[0] == 0 and clean[-15:] == frames.can_crc15(clean[:-15]), "invalid CAN CRC-15"
    identifier = int("".join(map(str, clean[1:12])), 2)
    if extended:
        assert clean[12:14] == [1, 1] and clean[32:35] == [0, 0, 0], "invalid extended frame header"
        identifier = (identifier << 18) | int("".join(map(str, clean[14:32])), 2)
    else:
        assert clean[12:15] == [0, 0, 0], "invalid standard frame header"
    payload = [int("".join(map(str, clean[i:i + 8])), 2) for i in range(data_start, end - 15, 8)]
    assert pos < len(bits) and bits[pos] == 1, "dominant CRC delimiter"
    return (identifier, extended, payload), pos + 1


def factory_can_oracle(cap, params, pin, **opts):
    samples, period = cap[pin], params["period"]
    result = []
    pos = 1
    while pos + period // 2 < len(samples):
        if samples[pos - 1:pos + 1] != [1, 0]:
            pos += 1
            continue
        bits = samples[pos + period // 2::period]
        message, ack = decode_can_bits(bits)
        assert bits[ack] == 0, "CAN ACK was not dominant"
        assert bits[ack + 1:ack + 12] == [1] * 11, "invalid CAN ACK delimiter, EOF or intermission"
        result.append(message)
        pos += (ack + 12) * period - 12
    return result


ORACLES["factory_can"] = factory_can_oracle


class CanPeer:
    """Second open-drain node. Resolve both drivers with wired-AND."""
    def __init__(self, period):
        self.period = period
        sent, contender = frames.can_test_messages()
        self.messages = sent[:2] + [contender]
        self.wires = [frames.can_wire_frame(message) for message in self.messages]
        self.contender = self.wires[-1]
        losing = frames.can_wire_frame(sent[-1])
        self.loss_bit = next(i for i, (tx, peer) in enumerate(zip(losing, self.contender))
                             if tx != peer)
        assert (losing[self.loss_bit], self.contender[self.loss_bit]) == (1, 0)
        self.cycle = None
        self.previous = 1
        self.samples = []
        self.got = []
        self.high = 0

    def initial(self):
        return {"TX": 1, "ACK": 1}

    def step(self, out):
        chip = out["TX"] & out["ACK"]
        if self.cycle is None:
            if self.previous and not chip and self.high >= 16 and len(self.got) < len(self.wires):
                self.cycle = 0
                self.samples = []
            self.high = self.high + 1 if chip else 0
        self.previous = chip
        if self.cycle is None:
            return {"TX": chip, "ACK": chip}

        frame = len(self.got)
        bit, phase = divmod(self.cycle, self.period)
        wire = self.wires[frame]
        ack = len(wire) - 12
        level = self.contender[bit] if frame == 2 else int(bit != ack)
        bus = chip & level
        if phase == self.period // 2:
            self.samples.append(bus)
            if bit == ack - 1:
                got, slot = decode_can_bits(self.samples)
                assert slot == ack and got == self.messages[frame], f"CAN peer received {got}"
            if bit == ack:
                assert out["TX"] == 1, "CAN transmitter drove the ACK slot"
                assert out["ACK"] == int(frame != 2), "wrong CAN node acknowledged the frame"
            if frame == 2 and bit > self.loss_bit:
                assert out["TX"] == 1, "CAN arbitration loser continued driving"
        self.cycle += 1
        if self.cycle == len(wire) * self.period:
            self.got.append(decode_can_bits(self.samples)[0])
            self.cycle = None
        return {"TX": bus, "ACK": bus}
# END factory hooks: can


# BEGIN factory hooks: hdlc
def decode_hdlc_bits(bits):
    """RFC 1662 ?5 flag boundaries, transparency, aborted frames and FCS."""
    wire = "".join(map(str, bits))
    messages, errors, aborts = [], 0, 0
    for segment in wire.split("01111110")[1:-1]:
        if not segment:
            continue
        if "1111111" in segment:
            aborts += int("0" in segment)
            continue
        clean = segment.replace("111110", "11111")
        if len(clean) < 32 or len(clean) % 8:
            continue
        octets = [int(clean[i:i + 8][::-1], 2) for i in range(0, len(clean), 8)]
        if frames.hdlc_fcs16(octets) != 0x0F47:
            errors += 1
        else:
            messages.append(octets[:-2])
    return messages, errors, aborts


def hdlc_pin_bits(nrz, nrzi, period):
    edge = next((i for i in range(1, len(nrz)) if nrz[i - 1] and not nrz[i]), None)
    assert edge is not None, "HDLC capture contains no falling edge"
    begin = edge + period // 2
    levels = [nrzi[edge - 1], *nrzi[begin::period]]
    return nrz[begin::period], [int(before == after) for before, after in zip(levels, levels[1:])]


def factory_hdlc_oracle(cap, params, nrz, nrzi, **opts):
    direct, differential = hdlc_pin_bits(cap[nrz], cap[nrzi], params["period"])
    a, b = decode_hdlc_bits(direct), decode_hdlc_bits(differential)
    assert a == b, "HDLC NRZ and NRZI carry different frames"
    messages, errors, aborts = a
    assert not errors and aborts, f"HDLC expected an abort and valid FCS, got {a}"
    if params["idle_flags"]:
        assert "01111110" * 3 in "".join(map(str, direct[-40:])), "missing HDLC idle flags"
    else:
        assert direct[-15:] == [1] * 15, "missing HDLC mark idle"
    return messages


ORACLES["factory_hdlc"] = factory_hdlc_oracle


class HdlcPeer:
    def __init__(self, params):
        self.params = params
        self.cycle = None
        self.nrz, self.nrzi = [], []
        flag = frames.HDLC_FLAG
        first, second, third = frames.hdlc_vectors()
        self.bits = (flag + frames.hdlc_body(first) + flag + frames.hdlc_body(second)
                     + flag + frames.hdlc_body([0x03, 0x11], corrupt=True) + flag
                     + [0, 1, 0] + [1] * 8 + flag * 3 + frames.hdlc_body(third) + flag)
        self.level = 1

    def initial(self):
        return {"RXD": 1}

    def start(self):
        self.cycle = -2 * self.params["period"]

    def step(self, out):
        self.nrz.append(out["NRZ"])
        self.nrzi.append(out["NRZI"])
        if self.cycle is not None:
            bit, phase = divmod(self.cycle, self.params["period"])
            if 0 <= bit < len(self.bits) and phase == 0:
                self.level ^= 1 - self.bits[bit]
            self.cycle += 1
        return {"RXD": self.level}

    @property
    def got(self):
        return factory_hdlc_oracle({"NRZ": self.nrz, "NRZI": self.nrzi},
                                  self.params, "NRZ", "NRZI")
# END factory hooks: hdlc

def factory_usb_pd_bmc_oracle(cap, params, pin, check):
    from zlib import crc32

    # USB PD 3.2 ??5.6?5.8. Decode on the half-cell grid from captured
    # packet start. CRC is ISO-HDLC over the decoded header and data bytes.
    decode = {30: 0, 9: 1, 20: 2, 21: 3, 10: 4, 11: 5, 14: 6, 15: 7,
              18: 8, 19: 9, 22: 10, 23: 11, 26: 12, 27: 13, 28: 14, 29: 15}
    levels = cap[pin]
    half = params["half"]
    edges = [i for i in range(1, len(levels)) if levels[i] != levels[i-1]]
    starts = [edge for i, edge in enumerate(edges) if not i or edge - edges[i-1] > 4 * half]
    packets = []
    for start in starts:
        offset = 0
        prev = levels[start - 1]

        def read(n):
            nonlocal offset, prev
            value = 0
            for i in range(n):
                cell = levels[start + offset:start + offset + 2 * half]
                assert len(cell) == 2 * half, "truncated PD bit"
                first, second = cell[half // 2], cell[half + half // 2]
                assert first != prev, f"missing PD BMC boundary at bit {offset // (2 * half)}"
                value |= (first ^ second) << i
                offset += 2 * half
                prev = second
            return value

        assert read(64) == 0xAAAAAAAAAAAAAAAA, "PD alternating preamble"
        assert [read(5) for _ in range(4)] == [24, 24, 24, 17], "PD SOP"

        def read_bytes(n):
            result = bytearray()
            for _ in range(n):
                lo, hi = read(5), read(5)
                assert lo in decode and hi in decode, "illegal PD data symbol"
                result.append(decode[lo] | decode[hi] << 4)
            return result

        header_bytes = read_bytes(2)
        header = int.from_bytes(header_bytes, "little")
        body = read_bytes(((header >> 12) & 7) * 4)
        assert int.from_bytes(read_bytes(4), "little") == crc32(header_bytes + body), "PD CRC-32"
        assert read(5) == 13, "PD EOP"
        assert levels[start + offset] != prev, "missing PD trailing edge"
        packets.append([header] + [int.from_bytes(body[i:i+4], "little") for i in range(0, len(body), 4)])
    return packets


ORACLES["factory_usb_pd_bmc"] = factory_usb_pd_bmc_oracle


def factory_spdif_oracle(cap, params, pin, check):
    # IEC 60958-1 ?4. The polarity of all eight preamble cells is relative
    # to the previous level. Audio and V/U/C/P are sent least significant
    # bit first, with even parity over all 28 BMC bits.
    patterns = {(1, 1, 1, 0, 1, 0, 0, 0): "B",
                (1, 1, 1, 0, 0, 0, 1, 0): "M",
                (1, 1, 1, 0, 0, 1, 0, 0): "W"}
    samples, div = cap[pin], params["div"]
    start = next((i for i in range(1, len(samples)) if samples[i] != samples[i-1]), None)
    assert start is not None, "S/PDIF never starts"
    subframes, prev = [], samples[start - 1]

    def level(cell):
        return samples[start + ((2 * cell + 1) * div // 512)]

    last_edge = next(i for i in range(len(samples) - 1, start - 1, -1)
                     if samples[i] != samples[i-1])
    cells = ((last_edge - start) * 256 + div // 2) // div
    for base in range(0, cells - 63, 64):
        preamble = patterns.get(tuple(level(base + i) ^ prev for i in range(8)))
        assert preamble is not None, f"bad S/PDIF preamble at subframe {base // 64}"
        prev, word = level(base + 7), 0
        for bit in range(28):
            a, b = level(base + 8 + 2*bit), level(base + 9 + 2*bit)
            assert a != prev, f"broken S/PDIF BMC at subframe {base // 64}, bit {bit}"
            word |= (a ^ b) << bit
            prev = b
        assert word.bit_count() % 2 == 0, "S/PDIF subframe parity"
        subframes.append([preamble, word])
    return subframes


ORACLES["factory_spdif"] = factory_spdif_oracle


def factory_arinc429_oracle(cap, params, hi, lo, check):
    # ARINC 429 Part 1: positive/negative states return to NULL halfway
    # through each bit, with at least four bit times of NULL between words.
    period = params["period"]
    pins = [a | b << 1 for a, b in zip(cap[hi], cap[lo])]
    pulses = []
    for i, level in enumerate(pins):
        assert level != 3, "ARINC positive and negative driven together"
        if i and level == pins[i-1]:
            continue
        if level:
            assert i and pins[i-1] == 0, "ARINC pulse lacks preceding NULL"
            pulses.append((i, level))
        elif i:
            assert abs(i - pulses[-1][0] - period // 2) <= 4, "ARINC half-bit width"
    assert pins[-1] == 0 and len(pulses) % 32 == 0, "truncated ARINC word"
    words = []
    for idx in range(0, len(pulses), 32):
        if idx:
            assert pulses[idx][0] - pulses[idx-1][0] >= 4 * period + period // 2, "ARINC word gap"
        group = pulses[idx:idx+32]
        start = group[0][0]
        word = 0
        for bit, (edge, level) in enumerate(group):
            assert abs(edge - start - bit * period) <= 4, "ARINC bit timing"
            # Label MSB on the wire first; the rest of the word is LSB first.
            pos = 7 - bit if bit < 8 else bit
            word |= (level == 1) << pos
        words.append([word & 0x7FFFFFFF, word.bit_count() % 2])
    return words


ORACLES["factory_arinc429"] = factory_arinc429_oracle



def spdif_acquisition_capture(cap, pin):
    # libsigrokdecode's S/PDIF startup discards the first edge, but measures
    # the next pulse from sample zero. Retain one idle sample so the long
    # host setup interval is not mistaken for a clock-recovery pulse.
    samples = cap[pin]
    edge = next((i for i, level in enumerate(samples) if level != samples[0]), None)
    assert edge is not None, "S/PDIF capture has no transitions"
    return {pin: samples[edge - 1:]}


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


# BEGIN factory hooks: irig_b
def factory_irig_b_oracle(cap, params, pin, check):
    """RCC 200-16 Figure 5-2 and Tables 5-4 through 5-6."""
    clocks_ms = params["core_khz"]
    runs = list(pulse_runs(cap[pin]))
    assert runs and runs[0][0] == runs[-1][0] == 0, "IRIG-B must start and end low"
    marks = []
    for i in range(1, len(runs), 2):
        high = runs[i][1]
        width = min((2, 5, 8), key=lambda ms: abs(high - ms * clocks_ms))
        assert abs(high - width * clocks_ms) <= clocks_ms // 5, "IRIG-B invalid mark width"
        marks.append(width)
        if i + 2 < len(runs):
            cell = high + runs[i + 1][1]
            assert abs(cell - 10 * clocks_ms) <= clocks_ms // 5, "IRIG-B bit cell"
    assert len(marks) > 1 and len(marks) % 100 == 1 and marks[-1] == 8, "IRIG-B frame count"

    result = []
    weights = (
        dict(zip((1, 2, 3, 4, 6, 7, 8), (1, 2, 4, 8, 10, 20, 40))),
        dict(zip((10, 11, 12, 13, 15, 16, 17), (1, 2, 4, 8, 10, 20, 40))),
        dict(zip((20, 21, 22, 23, 25, 26), (1, 2, 4, 8, 10, 20))),
        dict(zip((30, 31, 32, 33, 35, 36, 37, 38, 40, 41), (1, 2, 4, 8, 10, 20, 40, 80, 100, 200))),
        dict(zip(range(50, 58), (1, 2, 4, 8, 10, 20, 40, 80))),
    )
    occupied = {slot for field in weights for slot in field}
    positions = {0, *range(9, 100, 10)}
    for offset in range(0, len(marks) - 1, 100):
        frame = marks[offset:offset + 100]
        assert {i for i, value in enumerate(frame) if value == 8} == positions, "IRIG-B marker positions"
        assert all(value == 2 for i, value in enumerate(frame) if i not in positions | occupied), "IRIG-B reserved cells"
        result.append([sum(weight for i, weight in field.items() if frame[i] == 5) for field in weights])
    return result


ORACLES["factory_irig_b"] = factory_irig_b_oracle
# END factory hooks: irig_b


# BEGIN factory hooks: morse
def factory_morse_oracle(cap, params, pin):
    """ITU-R M.1677-1 Annex 1 section 2, mark and gap durations."""
    import sigrok

    dit = params["core_khz"] * 1200 / params["wpm"]
    runs = list(pulse_runs(cap[pin]))
    assert runs and runs[0][0] == runs[-1][0] == 0, "Morse line must idle low"
    result = []
    for i in range(1, len(runs), 2):
        mark, gap = runs[i][1], runs[i + 1][1]
        mark_units = round(mark / dit)
        gap_units = round(gap / dit)
        assert mark_units in (1, 3) and abs(mark - mark_units * dit) <= dit / 20, "Morse mark"
        if i + 2 == len(runs):
            assert gap >= 7 * dit, "Morse trailing word space"
            gap_units = 7
        else:
            assert gap_units in (1, 3, 7) and abs(gap - gap_units * dit) <= dit / 20, "Morse gap"
        result.append([mark_units, gap_units])
    # The capture helper always labels samples as 60 MHz. The decoder's
    # initial unit estimate must use that samplerate, even in a slow core run.
    if params["core_khz"] != 60 or params["wpm"] not in (5, 40):
        print(sigrok.check({
            "pins": [pin],
            "stack": f"morse:data=0:timeunit={dit / sigrok.CLK_HZ:.9f}",
            "ann": "morse=letter",
            "expect": ["e", "t", "a"],
        }, cap, params))
    return result


ORACLES["factory_morse"] = factory_morse_oracle
# END factory hooks: morse


# BEGIN factory hooks: wiegand
def factory_wiegand_oracle(cap, params, check):
    """H10301/H10306: leading even and trailing odd parity."""
    clocks_us = params["core_mhz"]
    # Each decoded level is idle (3), D0 low (2), or D1 low (1).
    runs = list(pulse_runs([d0 | (d1 << 1) for d0, d1 in zip(cap["D0"], cap["D1"])]))
    assert runs and runs[0][0] == runs[-1][0] == 3, "Wiegand idle must release both wires"
    packets, packet = [], []
    for i in range(1, len(runs), 2):
        active, width = runs[i]
        assert active in (1, 2), "both Wiegand wires pulled low"
        assert abs(width - 5 * params["low_ticks"] * clocks_us) <= 7 * clocks_us, "Wiegand pulse width"
        packet.append("1" if active == 1 else "0")
        gap = runs[i + 1][1]
        if gap >= 24000 * clocks_us:
            packets.append("".join(packet))
            packet.clear()
        else:
            assert abs(gap + width - 350 * clocks_us) <= 20 * clocks_us, "Wiegand bit interval"
    assert not packet, "Wiegand frame gap missing"
    fields = []
    for packet in packets:
        assert len(packet) == params["bits"], "Wiegand frame width"
        half = len(packet) // 2
        assert packet[:half].count("1") % 2 == 0, "Wiegand leading parity"
        assert packet[half:].count("1") % 2 == 1, "Wiegand trailing parity"
        fields.append([int(packet[1:-17], 2), int(packet[-17:-1], 2)])
    return fields


ORACLES["factory_wiegand"] = factory_wiegand_oracle


class WiegandPullups:
    def __init__(self, pins):
        self.pins = pins
        self.got = []

    def initial(self):
        return dict.fromkeys(self.pins, 1)

    def step(self, out):
        return {pin: out[pin] for pin in self.pins}


def factory_wiegand_pullups(spec, params, data, evaluate):
    return WiegandPullups(spec["pins"])


DEVICES["factory_wiegand_pullups"] = factory_wiegand_pullups
# END factory hooks: wiegand


# BEGIN factory hooks: dht
class DhtSensor:
    """Aosong AM2302 section 8.2 and DHT11 section 5 single-bus transaction."""

    def __init__(self, pin, sensor, short, long):
        self.pin = pin
        self.minimum = 60 * (18000 if sensor == 11 else 1000)
        # Fixed humidity/temperature frames from a virtual sensor.
        payload = bytes.fromhex("370017004e" if sensor == 11 else "0229807b26")
        self.reply = [(1, 30), (0, 80), (1, 80)]
        for octet in payload:
            for i in range(7, -1, -1):
                self.reply.extend(((0, 50), (1, long if (octet >> i) & 1 else short)))
        self.reply.append((0, 50))
        self.got = []
        self.low = 0
        self.pending = iter(())
        self.remaining = 0
        self.level = 1

    def initial(self):
        return {self.pin: 1}

    def step(self, out):
        host = out[self.pin]
        if not host:
            self.low += 1
        elif self.low:
            if self.low >= self.minimum:
                self.got.append(0)
                self.pending = iter(self.reply)
                self.remaining = 0
            self.low = 0
        if not self.remaining:
            self.level, duration = next(self.pending, (1, 0))
            self.remaining = duration * 60
        self.remaining = max(0, self.remaining - 1)
        return {self.pin: host & self.level}


def factory_dht_device(spec, params, data, evaluate):
    return DhtSensor(spec["pin"], params["sensor"], params["short_us"], params["long_us"])


DEVICES["factory_dht"] = factory_dht_device
# END factory hooks: dht


# BEGIN factory hooks: hdq
def factory_hdq_oracle(cap, params, pin):
    """TI SLUA408A Figures 1-4 and Table 1 for bq2019."""
    clocks_us = params["core_mhz"]
    runs = list(pulse_runs(cap[pin]))
    assert runs and runs[0][0] == runs[-1][0] == 1, "HDQ must idle high"
    packets, bits = [], []
    for i in range(1, len(runs), 2):
        low, high = runs[i][1] / clocks_us, runs[i + 1][1] / clocks_us
        if low >= 190:
            assert high >= 40, "HDQ break recovery"
            bits = []
            packets.append(bits)
            continue
        assert packets, "HDQ data before break"
        if 32 <= low <= 50:
            bits.append(1)
        else:
            assert 100 <= low <= 145, "HDQ invalid low pulse"
            bits.append(0)
        if i + 2 < len(runs) and runs[i + 2][1] < 190 * clocks_us:
            assert 190 <= low + high <= 300, "HDQ cell or read turnaround"
    assert all(len(packet) in (8, 16) for packet in packets), "HDQ incomplete transaction"
    return [[sum(bit << i for i, bit in enumerate(packet[offset:offset + 8]))
             for offset in range(0, len(packet), 8)] for packet in packets]


ORACLES["factory_hdq"] = factory_hdq_oracle


class HdqGauge:
    def __init__(self, pin, address, clocks_us):
        self.pin, self.address = pin, address
        self.clocks_us = clocks_us
        self.register = 0
        self.got = []
        self.bits = []
        self.armed = False
        self.low = 0
        self.cycles = 0
        self.reply_at = None

    def initial(self):
        return {self.pin: 1}

    def step(self, out):
        self.cycles += 1
        host = out[self.pin]
        if not host:
            self.low += 1
        elif self.low:
            self._host_release()
            self.low = 0
        reply = 1
        if self.reply_at is not None:
            elapsed = self.cycles - self.reply_at
            if elapsed >= 0:
                bit, phase = divmod(elapsed, 200 * self.clocks_us)
                if bit == 8:
                    self.reply_at = None
                else:
                    reply = int(phase >= (40 if (self.register >> bit) & 1 else 120) * self.clocks_us)
        return {self.pin: host & reply}

    def _host_release(self):
        if self.low >= 190 * self.clocks_us:
            self.bits.clear()
            self.armed = True
            return
        if not self.armed:
            return
        self.bits.append(int(self.low <= 50 * self.clocks_us))
        count = len(self.bits)
        if count == 8:
            command = sum(bit << i for i, bit in enumerate(self.bits))
            self.got.append([command])
            if command < 128:
                self.armed = False
                if command == self.address:
                    self.reply_at = self.cycles - self.low + 230 * self.clocks_us
        elif count == 16:
            value = sum(bit << i for i, bit in enumerate(self.bits[8:]))
            self.got[-1].append(value)
            if self.got[-1][0] & 127 == self.address:
                self.register = value
            self.armed = False


def factory_hdq_device(spec, params, data, evaluate):
    return HdqGauge(spec["pin"], spec["address"], params["core_mhz"])


DEVICES["factory_hdq"] = factory_hdq_device
# END factory hooks: hdq


# BEGIN factory hooks: joybus
def factory_joybus_oracle(cap, params, pin):
    """Console Protocols Joybus Electrical Details (bits and transactions)."""
    runs = list(pulse_runs(cap[pin]))
    assert runs and runs[0][0] == runs[-1][0] == 1, "Joybus must idle high"
    pulses = [(runs[i][1], runs[i + 1][1]) for i in range(1, len(runs), 2)]
    def wire_value(cells):
        value = 0
        for low, high in cells:
            assert abs(low + high - 240) <= 28, "Joybus cell must be 4 us"
            if 40 <= low <= 85:
                value = (value << 1) | 1
            else:
                assert 150 <= low <= 205, "Joybus zero low pulse"
                value <<= 1
        return value

    result, offset = [], 0
    while offset < len(pulses):
        assert offset + 9 <= len(pulses), "Joybus incomplete command"
        command = wire_value(pulses[offset:offset + 8])
        stop_low, stop_high = pulses[offset + 8]
        assert 40 <= stop_low <= 85 and stop_high >= 180, "Joybus host stop"
        result.append(command)
        offset += 9
        if command not in (0x00, 0xFF):
            assert stop_high >= 8 * 60, "Joybus unhandled command should remain idle"
            continue
        assert stop_high <= 420, "Joybus controller turnaround"
        assert offset + 25 <= len(pulses), "Joybus incomplete probe reply"
        received = wire_value(pulses[offset:offset + 24])
        pad_stop = pulses[offset + 24]
        assert 40 <= pad_stop[0] <= 85 and pad_stop[1] >= 180, "Joybus controller stop"
        expected = 0x050002 if params["console"] == 64 else 0x090003
        assert received == expected, "Joybus controller identification"
        offset += 25
    return result


ORACLES["factory_joybus"] = factory_joybus_oracle


class JoybusPad:
    def __init__(self, pin, console, delay_us):
        self.pin, self.delay = pin, 60 * delay_us
        self.low = 0
        self.bits = []
        self.got = []
        self.remaining = 0
        self.level = 1
        self.pending = iter(())
        identity = bytes.fromhex("050002" if console == 64 else "090003")
        self.reply = []
        for octet in identity:
            for i in range(7, -1, -1):
                mark = 60 if (octet >> i) & 1 else 180
                self.reply.extend(((0, mark), (1, 240 - mark)))
        self.reply.extend(((0, 60), (1, 180)))

    def initial(self):
        return {self.pin: 1}

    def step(self, out):
        host = out[self.pin]
        if not host:
            self.low += 1
        elif self.low:
            if self.low > 210:
                self.bits.clear()
            elif len(self.bits) == 8:
                command = sum(bit << (7 - i) for i, bit in enumerate(self.bits))
                self.got.append(command)
                self.bits.clear()
                if command in (0x00, 0xFF) and self.low <= 85:
                    self.pending = iter([(1, self.delay), *self.reply])
            else:
                self.bits.append(int(self.low <= 85))
            self.low = 0
        if not self.remaining:
            self.level, self.remaining = next(self.pending, (1, 0))
        if self.remaining:
            self.remaining -= 1
        return {self.pin: host & self.level}


def factory_joybus_device(spec, params, data, evaluate):
    return JoybusPad(spec["pin"], params["console"], params["reply_delay_us"])


DEVICES["factory_joybus"] = factory_joybus_device
# END factory hooks: joybus


# BEGIN factory hooks: swim
def factory_swim_oracle(cap, params, pin):
    """UM0470 section 3.2 Figure 5 and section 3.3.2."""
    runs = list(pulse_runs(cap[pin]))
    assert runs and runs[0][0] == 1, "SWIM pin must idle high"
    lows = [duration for level, duration in runs if not level]
    assert len(lows) >= 10 and lows[0] >= 16 * 60, "SWIM wake pulse"
    for i, nominal in enumerate([500] * 4 + [250] * 4, 1):
        low, high = lows[i], runs[2 * i][1]
        assert abs(low - nominal * 60) <= nominal * 6, "SWIM entry cadence"
        assert abs(high - nominal * 60) <= nominal * 6, "SWIM entry gap"
    assert abs(lows[9] - 128 * params["swim_tick"]) <= 2, "SWIM target sync pulse"
    return [1]


ORACLES["factory_swim"] = factory_swim_oracle


class SwimTarget:
    def __init__(self, pin, tick):
        self.pin, self.tick = pin, tick
        self.got, self.bits = [], []
        self.entry = 0
        self.low = 0
        self.remaining, self.level = 0, 1
        self.pending = iter(())

    def initial(self):
        return {self.pin: 1}

    def step(self, out):
        host = out[self.pin]
        if not host:
            self.low += 1
        elif self.low:
            self._release()
            self.low = 0
        if not self.remaining:
            self.level, ticks = next(self.pending, (1, 0))
            self.remaining = ticks * self.tick
        if self.remaining:
            self.remaining -= 1
        return {self.pin: host & self.level}

    def _release(self):
        if self.entry < 8:
            if self.low >= 200 * 60:
                self.entry += 1
                if self.entry == 8:
                    self.pending = iter([(1, 1100), (0, 128)])
            return
        bit = int(self.low < 11 * self.tick)
        if len(self.got) == 5:
            self.got.append(bit)
            return
        self.bits.append(bit)
        count = 5 if not self.got else 10
        if len(self.bits) != count:
            return
        assert self.bits[0] == 0, "SWIM host header"
        assert sum(self.bits[1:]) % 2 == 0, "SWIM host parity"
        value = lsb_value(reversed(self.bits[1:-1]))
        self.got.append(value)
        self.bits.clear()
        response = [(1, 24 if bit else 6), (0, 2), (1, 20)]
        if len(self.got) == 5:
            response.append((1, 12))
            reply = 0xA4
            reply_bits = [1, *((reply >> i) & 1 for i in range(7, -1, -1)), reply.bit_count() & 1]
            for bit in reply_bits:
                response.extend(((0, 2 if bit else 20), (1, 20 if bit else 2)))
        self.pending = iter(response)


def factory_swim_device(spec, params, data, evaluate):
    return SwimTarget(spec["pin"], params["swim_tick"])


DEVICES["factory_swim"] = factory_swim_device


def swim_sigrok_session(spec, cap):
    """Supply capture metadata before start() in the upstream SWIM decoder."""
    import os
    import re
    import subprocess
    from pathlib import Path
    from tempfile import TemporaryDirectory
    from zipfile import ZipFile

    import sigrok

    stack = spec["stack"]
    executable = os.environ.get("SIGROK_CLI")
    if not executable:
        assert not os.environ.get("SIGROK_REQUIRED"), "SIGROK_CLI is not set"
        return f"sigrok {stack}: SKIPPED (set SIGROK_CLI)"
    step = spec.get("resample", 1)
    rate = sigrok.CLK_HZ // step
    pin, = spec["pins"]
    with TemporaryDirectory() as temp:
        path = Path(temp) / "swim.sr"
        with ZipFile(path, "w") as archive:
            archive.writestr("version", "2")
            archive.writestr("metadata", "[global]\nsigrok version=0.5.2\n\n[device 1]\n"
                             f"capturefile=logic-1\ntotal probes=1\nsamplerate={rate} Hz\n"
                             f"total analog=0\nprobe1={pin}\nunitsize=1\n")
            archive.writestr("logic-1-1", bytes(cap[pin][::step]))
        command = [executable, "-i", str(path), "-P", stack, "-A", spec["ann"]]
        result = subprocess.run(command, capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, f"sigrok-cli failed: {result.stderr.strip()}"
    items = [line.partition(": ")[2].strip() for line in result.stdout.splitlines() if ": " in line]
    assert not any(re.search(sigrok.FORBID, item) for item in items), f"decoder reported {items}"
    selected = [item for item in items if re.fullmatch(spec["match"], item)]
    assert selected == spec["expect"], f"decoded {items}, expected {spec['expect']}"
    return f"sigrok {stack}: " + " | ".join(selected)


_run_sigrok_binary = run_sigrok


def run_sigrok(specs, cap, params, log=print, vectors=None):
    """Use native sessions only for the SWIM decoder's startup metadata."""
    errors = []
    for spec in specs or ():
        if not spec.get("session_archive"):
            errors.extend(_run_sigrok_binary([spec], cap, params, log, vectors))
            continue
        if any(params[key] != value for key, value in spec.get("when", {}).items()):
            continue
        try:
            log(swim_sigrok_session(spec, cap))
        except AssertionError as exc:
            errors.append(f"sigrok {spec['stack']}: {exc}")
    return errors
# END factory hooks: swim


# BEGIN factory hooks: cec
def factory_cec_oracle(cap, params, pin):
    """HDMI 1.3a CEC 5.2, 5.3 and 7.2 (single-header frames)."""
    import sigrok

    runs = list(pulse_runs(cap[pin]))
    clocks_ms = params["core_khz"]
    assert runs and runs[0][0] == 0 and runs[-1][0] == 1, "CEC stuck-low test and final idle"
    assert runs[1][1] >= 16.8 * clocks_ms, "CEC must wait for a free bus after release"
    runs = runs[1:]
    pulses = [(runs[i][1] / clocks_ms, runs[i + 1][1] / clocks_ms)
              for i in range(1, len(runs), 2)]
    assert len(pulses) == 33, "CEC expects the winning frame and two device polls"
    frames_seen = []
    for offset in range(0, len(pulses), 11):
        start, space = pulses[offset]
        assert 3.5 <= start <= 3.9 and 4.3 <= start + space <= 4.7, "CEC start timing"
        bits = []
        for i, (mark, gap) in enumerate(pulses[offset + 1:offset + 11]):
            assert 0.4 <= mark <= 0.8 or 1.3 <= mark <= 1.7, "CEC data pulse"
            if i < 9:
                assert 2.05 <= mark + gap <= 2.75, "CEC data period"
            elif offset < 22:
                assert mark + gap >= 5 * 2.4, "CEC bus-free interval"
            bits.append(int(mark < 1))
        header = lsb_value(reversed(bits[:8]))
        assert bits[8] == 1 and bits[9] == int(header & 15 == 15), "CEC EOM or ACK"
        frames_seen.append(header)
    # Each sample corresponds to 1/600000 s. Present it to the 60 MHz
    # capture helper at x100, then decimate to the original wire samples.
    if clocks_ms == 600:
        expanded = b"".join(bytes([level]) * (width * 100) for level, width in runs)
        print(sigrok.check({
            "pins": [pin],
            "stack": "cec",
            "resample": 100,
            "match": "^(?:1f|40|41|ACK|NACK|EOM=Y)$",
            "expect": ["EOM=Y", "ACK", "1f", "EOM=Y", "ACK", "40", "EOM=Y", "ACK", "41"],
        }, {pin: expanded}, params))
    return frames_seen


ORACLES["factory_cec"] = factory_cec_oracle


class CecContender:
    def __init__(self, pin, bit_ticks, clocks_ms):
        self.pin, self.clocks_ms = pin, clocks_ms
        self.bit_clocks = bit_ticks * clocks_ms // 10
        self.got = []
        self.cycle = 0
        self.previous = 1
        self.fall = None
        self.contender_start = None
        self.frame = []
        self.ack_until = 0
        self.stuck_until = 110 * clocks_ms
        header = 0x1F
        self.winner = [((header >> i) & 1) for i in range(7, -1, -1)] + [1, 1]

    def initial(self):
        return {self.pin: 0}

    def step(self, out):
        self.cycle += 1
        host = out[self.pin]
        if self.cycle < self.stuck_until:
            assert host, "CEC initiator must release a stuck-low bus"
            return {self.pin: 0}
        falling = self.previous and not host
        rising = not self.previous and host
        self.previous = host
        if self.contender_start is None:
            if not falling:
                return {self.pin: 1}
            self.contender_start = self.cycle
        time = self.cycle - self.contender_start
        start_cell = 45 * self.clocks_ms // 10
        if time < start_cell:
            return {self.pin: host & int(time >= 37 * self.clocks_ms // 10)}
        index, phase = divmod(time - start_cell, self.bit_clocks)
        if index < len(self.winner):
            mark = (6 if self.winner[index] else 15) * self.clocks_ms // 10
            return {self.pin: host & int(phase >= mark)}
        if falling:
            self.fall = self.cycle
            if len(self.frame) == 9:
                self.ack_until = self.cycle + 15 * self.clocks_ms // 10
        elif rising and self.fall is not None:
            width = self.cycle - self.fall
            if width >= 35 * self.clocks_ms // 10:
                self.frame.clear()
            elif len(self.frame) == 9:
                assert self.frame[-1] == 1, "CEC poll must set EOM"
                self.got.append(lsb_value(reversed(self.frame[:8])))
                self.frame.clear()
            else:
                self.frame.append(int(width < self.clocks_ms))
        return {self.pin: host & int(self.cycle >= self.ack_until)}


def factory_cec_device(spec, params, data, evaluate):
    return CecContender(spec["pin"], params["bit_ticks"], params["core_khz"])


DEVICES["factory_cec"] = factory_cec_device
# END factory hooks: cec


# BEGIN factory hooks: ps2
def factory_ps2_oracle(cap, params, clk, dat):
    """Chapweske, Device-to-Host and Host-to-Device Communication."""
    clock, data = cap[clk], cap[dat]
    falling = [i for i in range(1, len(clock)) if clock[i - 1] and not clock[i]]
    rising = [i for i in range(1, len(clock)) if not clock[i - 1] and clock[i]]
    assert len(falling) == len(rising) == 23, "PS/2 TX, inhibit, and host command clocks"
    for i, (fall, rise) in enumerate(zip(falling, rising)):
        low = rise - fall
        if i == 11:
            assert low >= 100 * 6 and not data[rise], "PS/2 request-to-send"
        else:
            assert 30 * 6 <= low <= 50 * 6, "PS/2 clock low time"
        if i not in (10, 11, 22):
            assert 30 * 6 <= falling[i + 1] - rise <= 50 * 6, "PS/2 clock high time"
    command = [data[i] for i in rising[12:]]
    assert command[9] == 1 and sum(command[:9]) % 2 == 1, "PS/2 host stop or odd parity"
    assert not data[falling[-1]], "PS/2 device ACK"
    return [lsb_value(command[:8])]


ORACLES["factory_ps2"] = factory_ps2_oracle


class Ps2Host:
    def __init__(self, clk, dat, command):
        self.clk, self.dat, self.command = clk, dat, command
        self.got, self.frame = [], []
        parity = 1 ^ (command.bit_count() & 1)
        self.bits = deque([*((command >> i) & 1 for i in range(8)), parity, 1])
        self.old_clock = 1
        self.delay = 0
        self.host_data = 1
        self.phase = "receive"

    def initial(self):
        return {self.clk: 1, self.dat: 1}

    def step(self, out):
        clock, data = out[self.clk], out[self.dat]
        falling = self.old_clock and not clock
        self.old_clock = clock
        host_clock = 1
        if self.phase == "receive" and falling:
            self.frame.append(data)
            if len(self.frame) == 11:
                assert self.frame[0] == 0 and self.frame[-1] == 1, "PS/2 device framing"
                self.got.append(lsb_value(self.frame[1:9]))
                self.delay = 120 * 6
                self.phase = "interframe"
        elif self.phase == "interframe":
            self.delay -= 1
            if not self.delay:
                self.delay = 120 * 6
                self.phase = "inhibit"
        elif self.phase == "inhibit":
            host_clock = 0
            self.delay -= 1
            if self.delay <= 10 * 6:
                self.host_data = 0
            if not self.delay:
                self.phase = "send"
        elif self.phase == "send" and falling:
            if self.bits:
                assert data, "PS/2 device drives data during host ownership"
                self.host_data = self.bits.popleft()
            else:
                assert not data, "PS/2 device failed to drive ACK"
                self.got.append(self.command)
                self.phase = "idle"
        return {self.clk: clock & host_clock, self.dat: data & self.host_data}


def factory_ps2_device(spec, params, data, evaluate):
    return Ps2Host(spec["clk"], spec["dat"], spec["command"])


DEVICES["factory_ps2"] = factory_ps2_device
# END factory hooks: ps2


# BEGIN factory hooks: smbus
def factory_smbus_oracle(cap, params, **opts):
    """SMBus 3.3.1 section 6.4.1.3 and Appendix A.2."""
    messages = i2c_oracle(cap, params, **opts)
    assert len(messages) == 2, "SMBus Write Byte and ARA expected"
    addr, read, octets = messages[0]
    assert not read and len(octets) == 3, "SMBus Write Byte with PEC"
    # The transmitted message including its PEC has a zero polynomial residue.
    remainder = int.from_bytes(bytes([addr << 1, *octets]), "big")
    while remainder.bit_length() > 8:
        remainder ^= 0x107 << (remainder.bit_length() - 9)
    assert remainder == 0, "SMBus incorrect PEC"
    ara, read, data = messages[1]
    assert (ara, read) == (0x0C, 1) and len(data) == 1 and data[0] >> 1 == addr, "SMBus ARA response"
    return messages


ORACLES["factory_smbus"] = factory_smbus_oracle


class SmbusTarget(I2cTarget):
    def __init__(self, scl, sda, clocks_us):
        super().__init__(scl, sda, 0x50, [0xA0])
        self.clocks_us = clocks_us
        self.starts = 0
        self.hold_from = None
        self.released = False

    def step(self, out):
        scl, sda = out[self.scl], out[self.sda]
        b_sda = sda & self.t_sda
        if self.p_scl and self.p_sda and scl and not b_sda:
            self.starts += 1
        if self.starts == 3 and self.hold_from is None and self.p_scl and not scl:
            self.hold_from = self.cyc
            self.t_scl_until = self.cyc + 34000 * self.clocks_us
        if self.hold_from is not None and not self.released and scl and sda:
            elapsed = self.cyc - self.hold_from
            assert 25000 * self.clocks_us <= elapsed <= 35000 * self.clocks_us, "SMBus release outside tTIMEOUT"
            self.got.append([0x200])
            self.released = True
        # A target asserting SMBALERT also responds to read address 0x0C.
        if self.mode == "addr" and self.idx == 8 and self.p_scl and not scl:
            self.addr = 0x0C if self.byte == 0x19 else 0x50
        return super().step(out)


def factory_smbus_device(spec, params, data, evaluate):
    return SmbusTarget(spec["scl"], spec["sda"], params["core_mhz"])


DEVICES["factory_smbus"] = factory_smbus_device
# END factory hooks: smbus
