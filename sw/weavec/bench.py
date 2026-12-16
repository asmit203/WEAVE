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


# ---- oracles ---------------------------------------------------------------

def uart_decode(samples, period, nbits=8):
    """8N1 (nbits data, LSB first) frames from per-clock line samples."""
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


def uart_oracle(cap, params, pin, bits=8, period=None):
    return uart_decode(cap[pin], params["period"] if period is None else period, bits)


def spi_oracle(cap, params, cs, sck, mosi, bits=8, cpol=0, cpha=0, msb=1):
    """Bytes on MOSI per CS-low window, sampled on the leading (cpha 0) or trailing SCK edge."""
    out, cur, n = [], [], len(cap[cs])
    for i in range(1, n):
        if cap[cs][i] == 1 and cap[cs][i - 1] == 0 and cur:
            raise AssertionError(f"SPI: CS rose after {len(cur)} bits")
        if cap[cs][i]:
            continue
        a, b = cap[sck][i - 1] ^ cpol, cap[sck][i] ^ cpol          # 0 -> 1: leading edge
        if (cpha == 0 and a == 0 and b == 1) or (cpha == 1 and a == 1 and b == 0):
            cur.append(cap[mosi][i])
            if len(cur) == bits:
                v = sum(x << (bits - 1 - k if msb else k) for k, x in enumerate(cur))
                out.append(v)
                cur = []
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


ORACLES = {"uart": uart_oracle, "spi": spi_oracle, "i2c": i2c_oracle}


def run_oracle(dec, cap, params):
    """Decode per a protocol's test.decode section; returns (got, expected-or-None)."""
    kw = {k: v for k, v in dec.items() if k not in ("oracle", "expect_list")}
    return ORACLES[dec["oracle"]](cap, params, **kw), dec.get("expect_list")


# ---- devices ---------------------------------------------------------------

class SpiTarget:
    """Mode-0 SPI target: MISO = reply MSB first, next bit after each SCK falling
    edge; MOSI sampled on SCK rising edges; a byte per CS-low window. Pre-config
    CS low (before CS was ever high) is not a transfer."""

    def __init__(self, cs, sck, mosi, miso, replies):
        self.cs, self.sck, self.mosi, self.miso = cs, sck, mosi, miso
        self.replies, self.got = list(replies), []
        self.n, self.prev_cs, self.prev_sck = 0, 1, 0
        self.rx, self.nb, self.tx, self.active = 0, 0, 0, False
        self.drv = 1

    def initial(self):
        return {self.miso: 1}

    def step(self, out):
        c, k = out[self.cs], out[self.sck]
        if c:
            self.active = True
        if self.prev_cs and not c and self.active:              # CS falls: first bit out
            self.tx = self.replies[self.n] if self.n < len(self.replies) else 0xFF
            self.rx, self.nb = 0, 0
            self.drv = (self.tx >> 7) & 1
        elif not c and self.prev_sck and not k:
            self.tx = (self.tx << 1) & 0xFF                     # SCK falls: next bit
            self.drv = (self.tx >> 7) & 1
        if not c and not self.prev_sck and k:                   # SCK rises: sample MOSI
            self.rx, self.nb = (self.rx << 1) | out[self.mosi], self.nb + 1
        if not self.prev_cs and c and self.nb:                  # CS rises after a transfer
            self.got.append(self.rx if self.nb == 8 else (self.rx, self.nb))
            self.n += 1
            self.nb = 0
            self.drv = 1
        self.prev_cs, self.prev_sck = c, k
        return {self.miso: self.drv}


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


def make_device(spec, params, data, evaluate):
    """Device from a protocol's test.device section; evaluate = weavec.evaluate."""
    m = spec["model"]
    if m == "spi_target":
        replies = [evaluate(spec.get("reply", "0xFF"), {**params, "d": d}, "test.device.reply")
                   for d in data]
        return SpiTarget(spec["cs"], spec["sck"], spec["mosi"], spec["miso"], replies)
    if m == "i2c_target":
        return I2cTarget(spec["scl"], spec["sda"], spec["addr"], spec.get("reply", ()),
                         spec.get("stretch", 0))
    raise AssertionError(f"unknown device model {m}")
