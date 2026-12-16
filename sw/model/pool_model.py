# SPDX-License-Identifier: Apache-2.0
"""Cycle-accurate model of src/pool.v (line-coder pool, D21) and its units.

Each unit mirrors one blk_*.v: `comb` values come from registers (and the
inputs where the RTL is combinational), `step(...)` advances one clock from
the pre-edge state. PoolModel.step takes the pool's own ports (host byte
bus, 32-bit kit buses) and reproduces every register; `outputs()` gives
to_kits for the current state and inputs."""

M32 = 0xFFFFFFFF


def bits(v, lo, n):
    return (v >> lo) & ((1 << n) - 1)


class Crc:
    """blk_crc: bit-serial CRC, width 1..32, optional reflected output."""

    def __init__(self):
        self.crc = 0
        self.crc_ok = 0

    def comb(self, w, xo, ref):
        top = (w - 1) & 31
        mask = M32 if (w == 0 or w >= 32) else (1 << w) - 1
        fin = (self.crc ^ xo) & mask
        rev = int(f"{fin:032b}"[::-1], 2)
        rsh = (32 - (32 if w == 0 else w)) & 63
        out = (rev >> rsh) if ref else fin
        return {"mask": mask, "top": top, "fin": fin, "crc_out": out, "bit_out": (fin >> top) & 1}

    def step(self, rst_n, clear, bit_in, bit_valid, shift_out, w, poly, init, xo, chk, ref):
        c = self.comb(w, xo, ref)
        mask = c["mask"]
        if not rst_n:
            self.crc, self.crc_ok = 0, 0
        elif clear:
            self.crc, self.crc_ok = init & mask, 0
        else:
            ok = int(c["fin"] == (chk & mask))
            if bit_valid:
                fb = bit_in ^ ((self.crc >> c["top"]) & 1)
                self.crc = (((self.crc << 1) & M32) ^ (poly if fb else 0)) & mask
            elif shift_out:
                self.crc = (self.crc << 1) & mask & M32
            self.crc_ok = ok


class Stuff:
    """blk_stuff: TX stuffer (stalls the take) / RX destuffer."""

    def __init__(self):
        self.run, self.last, self.inh = 0, 0, 0
        self.bit_out, self.out_valid, self.stuff_err = 1, 0, 0

    def due(self, n):
        return int(self.run == n and n != 0)

    def stall(self, rx, n):
        return self.due(n) & (1 - rx) & (1 - self.inh)

    def step(self, rst_n, clear, bit_in, bit_valid, inhibit, rx, n, val, any_):
        if not rst_n or clear:
            self.run, self.last, self.inh = 0, 1 - val, 0
            self.bit_out, self.out_valid, self.stuff_err = 1, 0, 0
            return
        due = self.due(n)
        tx_stuff = due & (1 - self.inh)
        b = (1 - self.last) if (not rx and tx_stuff) else bit_in
        counts = any_ | int(b == val)
        run, last, inh = self.run, self.last, self.inh
        self.out_valid = 0
        self.stuff_err = 0
        if inhibit:
            inh = 1
        if bit_valid:
            if rx and due:
                self.stuff_err = int(bit_in == self.last)
                run = 1 if (any_ or bit_in == val) else 0
                last = bit_in
            else:
                self.bit_out, self.out_valid = b, 1
                if due:
                    inh = 0
                if counts and (b == self.last or self.run == 0):
                    run = self.run if self.run == 15 else self.run + 1
                else:
                    run = 1 if counts else 0
                last = b
        self.run, self.last, self.inh = run, last, inh


class Nrzi:
    def __init__(self):
        self.level = self.prev = self.bit_out = self.out_valid = 0

    def step(self, rst_n, clear, bit_in, bit_valid, toggle_on, idle):
        if not rst_n or clear:
            self.level, self.prev, self.bit_out, self.out_valid = idle, idle, 0, 0
            return
        self.out_valid = bit_valid
        if bit_valid:
            if bit_in == toggle_on:
                self.level ^= 1
            self.bit_out = toggle_on if bit_in != self.prev else 1 - toggle_on
            self.prev = bit_in


class Biphase:
    """blk_biphase: Manchester / differential Manchester / Miller, TX and RX."""

    def __init__(self):
        self.level = self.tphase = self.tbit = self.tprev = 0
        self.vcnt = self.vsh = self.vpend = self.second_q = 0
        self.rphase = self.rfirst = self.rlast = 0
        self.bit_out = self.out_valid = self.code_viol = self.hc_out = self.hc_valid = 0

    def need_bit(self):
        return int(not self.tphase and self.vcnt == 0 and not self.vpend)

    def step(self, rst_n, clear, half, bit_in, viol, line_in, mode, pol, vpat, idle):
        if not rst_n or clear:
            self.level, self.tphase, self.tbit, self.tprev = idle, 0, 0, 0
            self.vcnt = self.vsh = self.vpend = self.second_q = 0
            self.rphase, self.rfirst, self.rlast = 0, idle, idle
            self.bit_out = self.out_valid = self.code_viol = self.hc_valid = 0
            self.hc_out = idle
            return
        # TX
        lv = self.level
        if mode == 0:
            first = bit_in ^ pol
            second = 1 - first
        elif mode == 1:
            first = 1 - lv
            second = (1 - first) if bit_in else first
        elif mode == 2:
            first = 1 - lv
            second = first if bit_in else 1 - first
        else:
            first = (1 - lv) if (not bit_in and not self.tprev) else lv
            second = (1 - first) if bit_in else first
        vpend = 1 if viol else self.vpend
        if half:
            if self.vcnt != 0:
                self.level = lv ^ (self.vsh & 1)
                self.vsh >>= 1
                self.vcnt -= 1
            elif not self.tphase and self.vpend:
                vpend = 0
                self.level = lv ^ (vpat & 1)
                self.vsh = vpat >> 1
                self.vcnt = 7
            elif not self.tphase:
                self.level, self.second_q, self.tbit, self.tphase = first, second, bit_in, 1
            else:
                self.level, self.tprev, self.tphase = self.second_q, self.tbit, 0
        self.vpend = vpend
        # RX
        rf, rl = self.rfirst, self.rlast
        if mode == 0:
            dbit, dbad = rf ^ pol, int(rf == line_in)
        elif mode == 1:
            dbit, dbad = int(rf != line_in), int(rf == rl)
        elif mode == 2:
            dbit, dbad = int(rf == line_in), int(rf == rl)
        else:
            dbit, dbad = int(rf != line_in), 0
        self.out_valid = self.code_viol = 0
        self.hc_valid = half
        if half:
            self.hc_out = line_in
            if not self.rphase:
                self.rfirst, self.rphase = line_in, 1
            elif dbad:
                self.code_viol, self.rfirst, self.rlast = 1, line_in, rf
            else:
                self.bit_out, self.out_valid, self.rlast, self.rphase = dbit, 1, line_in, 0


class Pulse:
    """blk_pulse (DW 8, CW 10): segment-table TX, width-classifying RX."""
    DW, CW = 8, 10
    SEGW = DW + 2

    def __init__(self):
        self.busy = self.sym = self.seg = self.left = self.level = self.sym_done = 0
        self.cnt = self.prev = 0
        self.idled = 1
        self.sym_out = self.rx_valid = self.pulse_err = self.idle = 0
        self.width = self.width_lvl = self.width_valid = 0

    def ready(self):
        return 1 - self.busy

    def _seg(self, segs, sym, symw, j):
        idx = ((sym & (2 | symw)) << 2) | (j & 3)
        return bits(segs, idx * self.SEGW, self.SEGW)

    def step(self, rst_n, clear, tick, sym_in, sym_valid, line_in, segs, symw, idle_lvl, cls_lvl,
             thr0, thr1, thr2, mn, mx, idle_t):
        DW, CW = self.DW, self.CW
        if not rst_n or clear:
            self.busy = self.sym = self.seg = self.left = 0
            self.level, self.sym_done = idle_lvl, 0
            self.cnt, self.prev, self.idled = 0, idle_lvl, 1
            self.sym_out = self.rx_valid = self.pulse_err = self.idle = 0
            self.width = self.width_lvl = self.width_valid = 0
            return
        # TX
        self.sym_done = 0
        if not self.busy:
            if sym_valid:
                f = self._seg(segs, sym_in, symw, 0)
                self.busy, self.sym, self.seg = 1, sym_in, 0
                self.level, self.left = (f >> DW) & 1, (f - 1) & ((1 << DW) - 1)
        elif tick:
            cur = self._seg(segs, self.sym, symw, self.seg)
            if self.left != 0:
                self.left -= 1
            elif (cur >> (DW + 1)) & 1 or self.seg == 3:
                self.busy, self.sym_done, self.level = 0, 1, idle_lvl
            else:
                n = self._seg(segs, self.sym, symw, self.seg + 1)
                self.seg = (self.seg + 1) & 3
                self.level, self.left = (n >> DW) & 1, (n - 1) & ((1 << DW) - 1)
        # RX
        cnt, prev, idled = self.cnt, self.prev, self.idled
        self.rx_valid = self.pulse_err = self.idle = self.width_valid = 0
        self.prev = line_in
        if line_in != prev:
            self.cnt = tick
            if not idled:
                self.width, self.width_lvl, self.width_valid = cnt, prev, 1
                if prev == cls_lvl:
                    if cnt < mn or cnt > mx:
                        self.pulse_err = 1
                    else:
                        self.rx_valid = 1
                        self.sym_out = 3 if cnt > thr2 else 2 if cnt > thr1 else 1 if cnt > thr0 else 0
            self.idled = 0
        elif tick:
            if cnt != (1 << CW) - 1:
                self.cnt = cnt + 1
            if not idled and cnt == idle_t:
                self.idle, self.idled = 1, 1


class Fault:
    """blk_fault: armed / triggered line faults, LFSR randomisation, 16-tap delay line."""
    IDLE, ARMED, WAIT, RUN = range(4)

    def __init__(self):
        self.lfsr, self.dl = 0xACE1, 0xFFFF
        self.st = self.pos = self.run = self.reps = 0
        self.flip = self.drop = self.skew_on = 0
        self.tmr_hold = self.tmr_kick = self.stuff_inh = self.dup = self.active = self.fault_done = 0

    def line_out(self, line_in, c):
        if c["bypass"]:
            return line_in
        k = bits(self.lfsr, 0, 4) if c["rand"] else c["mag"] & 15
        if self.skew_on:
            return (self.dl >> ((7 - k) & 15)) & 1
        return (self.dl >> 7) & 1

    def step(self, rst_n, arm, trig, bit_tick, line_in, seed_load, c):
        lfsr = self.lfsr
        if not rst_n:
            self.__init__()
            return
        lin = c["idle"] if self.drop else (line_in ^ self.flip)
        self.dl = ((self.dl << 1) | lin) & 0xFFFF
        if seed_load:
            self.lfsr = 0xACE1 if c["seed"] == 0 else c["seed"]
        else:
            self.lfsr = ((lfsr >> 1) ^ 0xB400) if lfsr & 1 else lfsr >> 1
        mag = ((bits(lfsr, 8, 8) & c["rmask"]) | 1) if c["rand"] else c["mag"]
        t = c["type"]
        self.tmr_kick = self.stuff_inh = self.dup = self.fault_done = 0
        if self.st == self.IDLE:
            if arm:
                self.st, self.reps = self.ARMED, c["repeat"]
        elif self.st == self.ARMED:
            if trig:
                self.pos = (lfsr & 0xFF & c["rmask"]) if c["rand"] else c["pos"]
                self.st = self.WAIT
        elif self.st == self.WAIT:
            if self.pos == 0:
                self.st, self.active = self.RUN, 1
                if t == 0:
                    self.flip, self.run = 1, mag
                elif t == 1:
                    self.flip, self.run = 1, (mag - 1) & 0xFF
                elif t == 2:
                    self.skew_on, self.run = 1, c["len"]
                elif t == 3:
                    self.tmr_hold, self.run = 1, (mag - 1) & 0xFF
                elif t == 4:
                    self.tmr_kick, self.run = 1, 0
                elif t == 5:
                    self.stuff_inh, self.run = 1, 0
                elif t == 6:
                    self.drop, self.run = 1, 1
                else:
                    self.dup, self.run = 1, 0
            elif bit_tick:
                self.pos = (self.pos - 1) & 0xFF
        else:
            run = self.run
            if t == 6:
                if trig:
                    self.run = 0
            elif t in (1, 3):
                if run != 0:
                    self.run = run - 1
            elif bit_tick and run != 0:
                self.run = run - 1
            if run == 0 or (t == 6 and trig):
                self.flip = self.drop = self.skew_on = self.tmr_hold = 0
                self.active, self.fault_done = 0, 1
                if self.reps != 0:
                    self.reps, self.st = self.reps - 1, self.ARMED
                else:
                    self.st = self.IDLE


class Lut:
    def __init__(self):
        self.tab = 0              # 256 bits, write-only config
        self.out = self.out_valid = self.lut_miss = 0

    def step(self, rst_n, valid, idx, miss7, mask):
        e = bits(self.tab, idx * 8, 8)
        if not rst_n:
            self.out = self.out_valid = self.lut_miss = 0
            return
        self.out_valid = valid
        self.lut_miss = valid & miss7 & (e >> 7)
        if valid:
            self.out = e & mask


A_CRC_INIT, A_CRC_OUT, A_CRC_CHECK, A_STUFF_ON, A_STUFF_OFF, A_PULSE_START, A_PULSE_STOP, \
    A_FI_ARM, A_FI_FIRE, A_CODER_RESET = range(10)

INPUTS = ("rst_n", "wr", "waddr", "wdata", "raddr", "from_kits")


def fi_fields(c, base_type, base=0):
    """Fault injector config from the main block (FI1) or the FI2 block."""
    if base_type == 1:
        return {"type": bits(c, 379, 3), "pos": bits(c, 382, 8), "mag": bits(c, 390, 8),
                "len": bits(c, 398, 8), "repeat": bits(c, 406, 4), "rand": bits(c, 410, 1),
                "rmask": bits(c, 411, 8), "seed": bits(c, 419, 16), "idle": bits(c, 435, 1),
                "bypass": bits(c, 436, 1)}
    return {"type": bits(c, 0, 3), "pos": bits(c, 3, 8), "mag": bits(c, 11, 8), "len": bits(c, 19, 8),
            "repeat": bits(c, 27, 4), "rand": bits(c, 31, 1), "rmask": bits(c, 32, 8),
            "seed": bits(c, 40, 16), "idle": bits(c, 56, 1), "bypass": bits(c, 57, 1)}


class PoolModel:
    L = 4

    def __init__(self):
        self.cfg = 0              # 472 bits
        self.c2 = 0               # FI2, 64 bits
        self.crc, self.st, self.nz, self.bp = Crc(), Stuff(), Nrzi(), Biphase()
        self.pc, self.fi, self.f2, self.lt = Pulse(), Fault(), Fault(), Lut()
        self.crc_mode = self.st_on = self.pc_run = 0
        self.ev_crc_ok = self.ev_crc_bad = self.bp_vreq = 0
        self.rsel = [0] * self.L
        self.rdata = 0

    # ---------------------------------------------------------------- decode
    def dec(self):
        c = self.cfg
        f = {
            "crc_w": bits(c, 0, 6), "crc_poly": bits(c, 6, 32), "crc_init": bits(c, 38, 32),
            "crc_xo": bits(c, 70, 32), "crc_chk": bits(c, 102, 32), "crc_ref": bits(c, 134, 1),
            "nz_tog": bits(c, 135, 1), "nz_idle": bits(c, 136, 1),
            "bp_mode": bits(c, 137, 2), "bp_pol": bits(c, 139, 1), "bp_vpat": bits(c, 140, 8),
            "bp_idle": bits(c, 148, 1),
            "st_rx": bits(c, 149, 1), "st_n": bits(c, 150, 4), "st_val": bits(c, 154, 1),
            "st_any": bits(c, 155, 1),
            "pc_seg": bits(c, 156, 160), "pc_symw": bits(c, 316, 1), "pc_idle_lvl": bits(c, 317, 1),
            "pc_cls": bits(c, 318, 1), "pc_thr0": bits(c, 319, 10), "pc_thr1": bits(c, 329, 10),
            "pc_thr2": bits(c, 339, 10), "pc_min": bits(c, 349, 10), "pc_max": bits(c, 359, 10),
            "pc_idle_t": bits(c, 369, 10),
            "lut_rev": bits(c, 437, 1), "lut_mask": bits(c, 438, 8),
            "crc_o": bits(c, 446, 2), "crc_en": bits(c, 448, 1), "crc_rx": bits(c, 449, 1),
            "st_o": bits(c, 450, 2), "st_en": bits(c, 452, 1),
            "nz_o": bits(c, 453, 2), "nz_en": bits(c, 455, 1), "nz_rx": bits(c, 456, 1),
            "bp_o": bits(c, 457, 2), "bp_en": bits(c, 459, 1), "bp_rx": bits(c, 460, 1),
            "pc_o": bits(c, 461, 2), "pc_tx": bits(c, 463, 1), "pc_rxc": bits(c, 464, 1),
            "fi_o": bits(c, 465, 2), "fi_en": bits(c, 467, 1), "lt_o": bits(c, 468, 2),
            "f2_o": bits(self.c2, 62, 2), "f2_en": bits(self.c2, 58, 1),
        }
        f["fi"] = fi_fields(c, 1)
        f["f2"] = fi_fields(self.c2, 2)
        return f

    # ---------------------------------------------------------------- combinational
    def comb(self, from_kits):
        L, f = self.L, self.dec()
        k = [bits(from_kits, 32 * g, 32) for g in range(L)]
        txb = [x & 1 for x in k]
        tick = [(x >> 1) & 1 for x in k]
        rxl = [(x >> 2) & 1 for x in k]
        rxb = [(x >> 3) & 1 for x in k]
        rxv = [(x >> 4) & 1 for x in k]
        acts = [bits(x, 5, 10) for x in k]
        mw = [(x >> 15) & 1 for x in k]
        md = [bits(x, 16, 16) for x in k]

        def act(o, a):
            return (acts[o] >> a) & 1

        crc_tx_in, crc_rx_in = f["crc_en"] & (1 - f["crc_rx"]), f["crc_en"] & f["crc_rx"]
        st_tx_in, st_rx_in = f["st_en"] & (1 - f["st_rx"]), f["st_en"] & f["st_rx"]
        nz_tx_in, nz_rx_in = f["nz_en"] & (1 - f["nz_rx"]), f["nz_en"] & f["nz_rx"]
        bp_tx_in, bp_rx_in = f["bp_en"] & (1 - f["bp_rx"]), f["bp_en"] & f["bp_rx"]
        crc_o, st_o, nz_o, bp_o, pc_o = f["crc_o"], f["st_o"], f["nz_o"], f["bp_o"], f["pc_o"]
        fi_o, f2_o, lt_o = f["fi_o"], f["f2_o"], f["lt_o"]
        pc_tx, pc_rxc = f["pc_tx"], f["pc_rxc"]

        # TX pacing
        bp_need = self.bp.need_bit()
        st_stall = self.st.stall(f["st_rx"], f["st_n"])
        bp_take = tick[bp_o] & bp_need
        pc_take = self.pc_run & self.pc.ready()
        bt, stall = [], []
        for g in range(L):
            if bp_tx_in and bp_o == g:
                bt.append(bp_take)
            elif pc_tx and pc_o == g:
                bt.append(pc_take)
            else:
                bt.append(tick[g])
            stall.append(int(st_tx_in and st_o == g and self.st_on and st_stall))
        adv = [b & (1 - s) for b, s in zip(bt, stall)]

        # CRC
        cc = self.crc.comb(f["crc_w"], f["crc_xo"], f["crc_ref"])
        crc_act_init = act(crc_o, A_CRC_INIT) | act(crc_o, A_CODER_RESET)
        s1 = [cc["bit_out"] if (crc_tx_in and crc_o == g and self.crc_mode) else txb[g] for g in range(L)]

        # stream 2 (TX)
        s2, s2v = [], []
        for g in range(L):
            if st_tx_in and st_o == g and self.st_on:
                s2.append(self.st.bit_out)
                s2v.append(self.st.out_valid)
            else:
                s2.append(s1[g])
                s2v.append(bt[g])

        # RX source
        rs_bit, rs_v = [], []
        for g in range(L):
            if bp_rx_in and bp_o == g:
                rs_bit.append(self.bp.bit_out)
                rs_v.append(self.bp.out_valid)
            elif pc_rxc and pc_o == g:
                rs_bit.append(self.pc.sym_out & 1)
                rs_v.append(self.pc.rx_valid)
            else:
                rs_bit.append(rxb[g])
                rs_v.append(rxv[g])
        r2b, r2v, r3b, r3v = [], [], [], []
        for g in range(L):
            if nz_rx_in and nz_o == g:
                r2b.append(self.nz.bit_out)
                r2v.append(self.nz.out_valid)
            else:
                r2b.append(rs_bit[g])
                r2v.append(rs_v[g])
            if st_rx_in and st_o == g and self.st_on:
                r3b.append(self.st.bit_out)
                r3v.append(self.st.out_valid)
            else:
                r3b.append(r2b[g])
                r3v.append(r2v[g])

        # coder line
        cl = []
        for g in range(L):
            if nz_tx_in and nz_o == g:
                cl.append(self.nz.level)
            elif bp_tx_in and bp_o == g:
                cl.append(self.bp.level)
            elif pc_tx and pc_o == g:
                cl.append(self.pc.level)
            else:
                cl.append(s2[g])
        fi_line = self.fi.line_out(cl[fi_o], f["fi"])
        l1 = [fi_line if (f["fi_en"] and fi_o == g) else cl[g] for g in range(L)]
        f2_line = self.f2.line_out(l1[f2_o], f["f2"])

        # per-kit results
        to_kits = 0
        for g in range(L):
            own_crc = f["crc_en"] and crc_o == g
            own_st = f["st_en"] and st_o == g
            own_bp = f["bp_en"] and bp_o == g
            own_pc = (pc_tx or pc_rxc) and pc_o == g
            own_fi = f["fi_en"] and fi_o == g
            own_f2 = f["f2_en"] and f2_o == g
            own_lt = lt_o == g
            txon = (crc_tx_in and crc_o == g) or (st_tx_in and st_o == g) or (nz_tx_in and nz_o == g) or \
                (bp_tx_in and bp_o == g) or (pc_tx and pc_o == g) or own_fi or own_f2
            rxon = (crc_rx_in and crc_o == g) or (st_rx_in and st_o == g) or (nz_rx_in and nz_o == g) or \
                (bp_rx_in and bp_o == g) or (pc_rxc and pc_o == g)
            line = f2_line if own_f2 else l1[g]
            ev = [own_crc and self.ev_crc_ok, own_crc and self.ev_crc_bad, own_st and self.st.stuff_err,
                  own_pc and self.pc.sym_done, own_pc and self.pc.rx_valid,
                  (own_fi and self.fi.fault_done) or (own_f2 and self.f2.fault_done),
                  (own_bp and self.bp.code_viol) or (own_pc and self.pc.pulse_err) or (own_lt and self.lt.lut_miss)]
            rs = self.rsel[g]
            if rs == 0:
                res = cc["crc_out"] & 0xFFFF
            elif rs == 1:
                res = cc["crc_out"] >> 16
            elif rs == 2:
                res = self.pc.width_lvl << 15 | self.pc.width_valid << 14 | self.pc.width
            else:
                res = self.lt.out_valid << 15 | self.lt.out
            kick = (own_fi and self.fi.tmr_kick) or (own_f2 and self.f2.tmr_kick)
            hold = (own_fi and self.fi.tmr_hold) or (own_f2 and self.f2.tmr_hold)
            low = [line, adv[g], txon, r3b[g], r3v[g], rxon, hold, kick] + ev + [0]
            w = sum(int(bool(b)) << i for i, b in enumerate(low)) | res << 16
            to_kits |= w << (32 * g)

        return {
            "f": f, "txb": txb, "tick": tick, "rxl": rxl, "rxb": rxb, "acts": acts, "mw": mw, "md": md,
            "act": act, "crc_tx_in": crc_tx_in, "crc_rx_in": crc_rx_in, "bt": bt, "adv": adv,
            "pc_take": pc_take, "cc": cc, "crc_act_init": crc_act_init, "s1": s1, "s2": s2, "s2v": s2v,
            "rs_bit": rs_bit, "rs_v": rs_v, "r2b": r2b, "r2v": r2v, "r3b": r3b, "r3v": r3v, "cl": cl,
            "l1": l1, "fi_line": fi_line, "f2_line": f2_line, "to_kits": to_kits,
        }

    def outputs(self, from_kits):
        return {"to_kits": self.comb(from_kits)["to_kits"], "rdata": self.rdata}

    # ---------------------------------------------------------------- clock
    def step(self, rst_n=1, wr=0, waddr=0, wdata=0, raddr=0, from_kits=0):
        c = self.comb(from_kits)
        f, act, md, mw = c["f"], c["act"], c["md"], c["mw"]
        crc_o, st_o, nz_o, bp_o, pc_o = f["crc_o"], f["st_o"], f["nz_o"], f["bp_o"], f["pc_o"]
        fi_o, f2_o, lt_o = f["fi_o"], f["f2_o"], f["lt_o"]
        cc = c["cc"]

        # readback (registered, from pre-edge values)
        ra = raddr & 15
        if ra == 0:
            rd = cc["crc_out"] & 0xFF
        elif ra == 1:
            rd = (cc["crc_out"] >> 8) & 0xFF
        elif ra == 2:
            rd = (cc["crc_out"] >> 16) & 0xFF
        elif ra == 3:
            rd = ((cc["crc_out"] >> 24) ^ (self.crc.crc >> 24)) & 0xFF
        elif ra == 4:
            rd = self.pc.width & 0xFF
        elif ra == 5:
            rd = self.pc.width_lvl << 7 | self.pc.width_valid << 6 | self.pc.width >> 8
        elif ra == 6:
            rd = self.lt.out
        else:
            rd = (self.st.bit_out << 7 | self.nz.bit_out << 6 | self.bp.bit_out << 5 | c["fi_line"] << 4 |
                  self.pc.level << 3 | self.bp.level << 2 | self.nz.level << 1 | self.crc.crc_ok)

        # small registers
        crc_check = f["crc_en"] & act(crc_o, A_CRC_CHECK)
        ev_ok, ev_bad = crc_check & self.crc.crc_ok, crc_check & (1 - self.crc.crc_ok)
        bp_vreq = int(bool(mw[bp_o]) and (md[bp_o] >> 14) == 3)
        if not rst_n or c["crc_act_init"]:
            crc_mode = 0
        elif act(crc_o, A_CRC_OUT):
            crc_mode = 1
        else:
            crc_mode = self.crc_mode
        st_clr = act(st_o, A_CODER_RESET)
        if not rst_n or st_clr or act(st_o, A_STUFF_OFF):
            st_on = 0
        elif act(st_o, A_STUFF_ON):
            st_on = 1
        else:
            st_on = self.st_on
        pc_clr = act(pc_o, A_CODER_RESET)
        if not rst_n or pc_clr or act(pc_o, A_PULSE_STOP):
            pc_run = 0
        elif act(pc_o, A_PULSE_START):
            pc_run = f["pc_tx"]
        else:
            pc_run = self.pc_run
        rsel = list(self.rsel)
        for j in range(self.L):
            if not rst_n:
                rsel[j] = 0
            elif mw[j] and (md[j] >> 14) == 2:
                rsel[j] = md[j] & 3

        # units
        crc_tx_in, crc_rx_in, adv, bt = c["crc_tx_in"], c["crc_rx_in"], c["adv"], c["bt"]
        self.crc.step(rst_n, c["crc_act_init"],
                      c["txb"][crc_o] if crc_tx_in else c["r3b"][crc_o],
                      (adv[crc_o] & (1 - self.crc_mode)) if crc_tx_in else (crc_rx_in & c["r3v"][crc_o]),
                      crc_tx_in & self.crc_mode & adv[crc_o],
                      f["crc_w"], f["crc_poly"], f["crc_init"], f["crc_xo"], f["crc_chk"], f["crc_ref"])
        st_rx = f["st_rx"]
        self.st.step(rst_n, st_clr | (1 - self.st_on),
                     c["r2b"][st_o] if st_rx else c["s1"][st_o],
                     c["r2v"][st_o] if st_rx else bt[st_o],
                     self.fi.stuff_inh & f["fi_en"] & int(fi_o == st_o),
                     st_rx, f["st_n"], f["st_val"], f["st_any"])
        nz_rx = f["nz_rx"]
        self.nz.step(rst_n, act(nz_o, A_CODER_RESET),
                     c["rs_bit"][nz_o] if nz_rx else c["s2"][nz_o],
                     f["nz_en"] & (c["rs_v"][nz_o] if nz_rx else c["s2v"][nz_o]),
                     f["nz_tog"], f["nz_idle"])
        self.bp.step(rst_n, act(bp_o, A_CODER_RESET), c["tick"][bp_o] & f["bp_en"], c["s1"][bp_o],
                     self.bp_vreq, c["rxb"][bp_o], f["bp_mode"], f["bp_pol"], f["bp_vpat"], f["bp_idle"])
        pc_take = c["pc_take"]
        pc_mw = int(bool(mw[pc_o]) and (md[pc_o] >> 14) == 0)
        self.pc.step(rst_n, pc_clr, c["tick"][pc_o], c["txb"][pc_o] if pc_take else md[pc_o] & 3,
                     pc_take | pc_mw, c["rxl"][pc_o], f["pc_seg"], f["pc_symw"], f["pc_idle_lvl"],
                     f["pc_cls"], f["pc_thr0"], f["pc_thr1"], f["pc_thr2"], f["pc_min"], f["pc_max"],
                     f["pc_idle_t"])
        self.fi.step(rst_n, f["fi_en"] & act(fi_o, A_FI_ARM), f["fi_en"] & act(fi_o, A_FI_FIRE), bt[fi_o],
                     c["cl"][fi_o], int(bool(wr) and waddr == 0x3F), f["fi"])
        self.f2.step(rst_n, f["f2_en"] & act(f2_o, A_FI_ARM), f["f2_en"] & act(f2_o, A_FI_FIRE), bt[f2_o],
                     c["l1"][f2_o], int(bool(wr) and waddr == 0x67), f["f2"])
        lt_mw = int(bool(mw[lt_o]) and (md[lt_o] >> 14) == 1)
        self.lt.step(rst_n, lt_mw, md[lt_o] & 31, f["lut_rev"], f["lut_mask"])

        self.crc_mode, self.st_on, self.pc_run, self.rsel = crc_mode, st_on, pc_run, rsel
        self.ev_crc_ok, self.ev_crc_bad, self.bp_vreq = ev_ok, ev_bad, bp_vreq
        self.rdata = rd

        # config writes (no reset)
        if wr:
            if waddr < 59:
                self.cfg = self.cfg & ~(0xFF << (8 * waddr)) | wdata << (8 * waddr)
            elif (waddr >> 5) == 0b10:
                a = waddr & 31
                self.lt.tab = self.lt.tab & ~(0xFF << (8 * a)) | wdata << (8 * a)
            elif (waddr >> 3) == 0b1100:
                a = waddr & 7
                self.c2 = self.c2 & ~(0xFF << (8 * a)) | wdata << (8 * a)
