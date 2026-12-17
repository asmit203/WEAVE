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
    raise AssertionError(f"unknown device model {m}")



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
