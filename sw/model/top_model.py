# SPDX-License-Identifier: Apache-2.0
"""Cycle-accurate model of the top-level glue in src/project.v and src/host_bridge.v:
reset synchroniser + per-block reset flops, SPI host bridge, global control,
write checksum, packet buffer (512x32 SRAM + its flopped port), readback mux
and uo_out. The block outputs it consumes (srd, prd, xrd, krd, kpush, kmb,
kirq, sirq, r_uo) are inputs here; their own models produce them."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "isa"))
import weave_cfg as C  # noqa: E402

PG = {n: a >> 8 for n, a in C.PAGES.items()}   # page numbers (address[15:8])
GREG = C.REGS["global"]
PREG = C.REGS["pbuf"]
POWN = C.REG_BITS["pbuf_owner"]


class HostBridge:
    """host_bridge (RD_LAT 4): 2-flop synced SPI slave; cmd, addr hi, addr lo, data bytes."""
    RD_LAT = 4

    def __init__(self):
        self.cs_s, self.sck_s, self.mosi_s, self.sck_q = 3, 0, 0, 0
        self.bitcnt = self.rx_sh = self.tx_sh = self.phase = self.cmd = self.addr = 0
        self.rd_buf = self.rd_wait = self.pend_pop = self.peek_req = 0
        self.bus_addr = self.bus_wdata = self.bus_wr = self.bus_rd = self.bus_pop = 0

    def miso(self):
        cs_n = (self.cs_s >> 1) & 1
        return int(not cs_n) & (self.tx_sh >> 7)

    def step(self, rst_n, cs_n_in, sck_in, mosi_in, bus_rdata):
        cs_n = (self.cs_s >> 1) & 1
        rise = ((self.sck_s >> 1) & 1) & (1 - self.sck_q)
        mosi = (self.mosi_s >> 1) & 1
        # synchronisers
        if not rst_n:
            cs_s, sck_s, mosi_s, sck_q = 3, 0, 0, 0
        else:
            cs_s = ((self.cs_s << 1) | cs_n_in) & 3
            sck_s = ((self.sck_s << 1) | sck_in) & 3
            mosi_s = ((self.mosi_s << 1) | mosi_in) & 3
            sck_q = (self.sck_s >> 1) & 1
        self.bus_wr = self.bus_rd = self.bus_pop = 0
        if not rst_n or cs_n:
            self.bitcnt = self.rx_sh = self.tx_sh = self.phase = self.cmd = self.addr = 0
            self.rd_wait = self.pend_pop = self.peek_req = 0
            if not rst_n:
                self.rd_buf = self.bus_addr = self.bus_wdata = 0
        else:
            byte_in = ((self.rx_sh << 1) | mosi) & 0xFF
            byte_done = rise and self.bitcnt == 7
            cmd = self.cmd
            cmd_ok = (cmd >> 4) == 0 and ((cmd >> 1) & 3) == 1
            is_read, fixed = cmd & 1, (cmd >> 3) & 1
            addr = self.addr
            addr_nxt = addr if fixed else (addr + 1) & 0xFFFF
            n = {}                                  # next values (non-blocking)
            if self.rd_wait:
                n["rd_wait"] = self.rd_wait - 1
                if self.rd_wait == 1:
                    n["rd_buf"] = bus_rdata
            if self.peek_req:
                n["peek_req"], n["bus_rd"], n["bus_addr"], n["rd_wait"] = 0, 1, addr, self.RD_LAT
            if rise:
                n["rx_sh"] = byte_in
                n["bitcnt"] = (self.bitcnt + 1) & 7
                if self.bitcnt == 0 and self.pend_pop:
                    n["pend_pop"], n["bus_pop"], n["bus_addr"] = 0, 1, addr
                    n["addr"], n["peek_req"] = addr_nxt, 1
                if not byte_done:
                    n["tx_sh"] = (self.tx_sh << 1) & 0xFF
                else:
                    n["tx_sh"] = 0
                    if self.phase == 0:
                        n["cmd"], n["phase"] = byte_in, 1
                    elif self.phase == 1:
                        n["addr"] = (addr & 0xFF) | byte_in << 8
                        n["phase"] = 2
                    elif self.phase == 2:
                        n["addr"] = (addr & 0xFF00) | byte_in
                        n["phase"] = 3
                        if cmd_ok and is_read:
                            n["bus_rd"], n["bus_addr"], n["rd_wait"] = 1, (addr & 0xFF00) | byte_in, self.RD_LAT
                    else:
                        if cmd_ok and not is_read:
                            n["bus_wr"], n["bus_addr"], n["bus_wdata"], n["addr"] = 1, addr, byte_in, addr_nxt
                        if cmd_ok and is_read:
                            n["tx_sh"], n["pend_pop"] = self.rd_buf, 1
            for k, v in n.items():
                setattr(self, k, v)
        self.cs_s, self.sck_s, self.mosi_s, self.sck_q = cs_s, sck_s, mosi_s, sck_q


TOP_INPUTS = ("rst_n", "ui_in", "srd", "prd", "xrd", "krd", "kpush", "kmb", "kirq", "sirq", "r_uo")


class TopModel:
    K = 4

    def __init__(self):
        self.rst_s = 0
        self.r_top = 0
        self.hb = HostBridge()
        self.gctl = 0
        self.pb_own = self.pb_wp = self.pb_ra = 0
        self.pb_men = self.pb_wen = self.pb_ren = self.pb_addr = self.pb_din = 0
        self.pb_hold = self.pb_rd1 = self.pb_rpend = self.pb_capture = 0
        self.pb_mem = [0] * 512
        self.pb_q = 0                 # SRAM output register
        self.wsum = 0xFFFF
        self.rsel = self.pbb = 0

    @property
    def rstn(self):
        return (self.rst_s >> 1) & 1

    def bus_rdata(self, i):
        a = self.hb.bus_addr
        rs = self.rsel
        if rs == 8:
            return i["srd"]
        if rs == 9:
            return i["prd"]
        if rs == 10:
            return i["xrd"]
        if rs == 11:
            return (self.pb_hold >> (8 * self.pbb)) & 0xFF
        if rs == 0:
            lo = a & 3
            return (self.wsum & 0xFF if lo == GREG[("wsum", "r")][0] else
                    self.wsum >> 8 if lo == GREG[("wsum", "r")][0] + 1 else
                    self.gctl if lo == GREG[("gctl", "rw")][0] else 0x57)
        return (i["krd"] >> (8 * (((rs & 7) - 1) & 3))) & 0xFF

    def outputs(self, i):
        irq = int(bool(((self.gctl >> 2) & 0xF) & i["kirq"])) | ((self.gctl >> 1) & 1 & i["sirq"])
        return {"uo_out": self.hb.miso() << 7 | irq << 6 | (i["r_uo"] & 0x3F)}

    def step(self, **i):
        for k in TOP_INPUTS:
            i.setdefault(k, 0)
        hb = self.hb
        rstn, r_top = self.rstn, self.r_top
        a, wd, wr, rd = hb.bus_addr, hb.bus_wdata, hb.bus_wr, hb.bus_rd
        page, off = a >> 8, a & 0xFF
        brd = self.bus_rdata(i)

        # global control
        gctl = self.gctl
        if not r_top:
            gctl = 0
        elif wr and page == PG["global"] and off == GREG[("gctl", "rw")][0]:
            gctl = wd & 0x3F

        # packet buffer: SRAM macro (port from the flops), then the port flops (old values)
        pb_q = self.pb_q
        if self.pb_men and self.pb_wen:
            if self.pb_ren:
                pb_q = self.pb_din
        elif self.pb_men and self.pb_ren:
            pb_q = self.pb_mem[self.pb_addr]
        if self.pb_men and self.pb_wen:
            self.pb_mem[self.pb_addr] = self.pb_din
        pb_hold = self.pb_q if self.pb_rd1 else self.pb_hold
        pbw = wr and page == PG["pbuf"]
        pb_read = int(bool(self.pb_rpend or (pbw and off == PREG[("rd", "w")][0])))
        if not r_top:
            self.pb_own = self.pb_wp = self.pb_ra = 0
            self.pb_capture = self.pb_rpend = 0
            self.pb_men = self.pb_wen = self.pb_ren = self.pb_addr = self.pb_din = self.pb_rd1 = 0
        else:
            own, ra = self.pb_own, self.pb_ra
            append = self.pb_capture and (i["kpush"] >> own) & 1
            if pbw and off == PREG[("owner", "w")][0]:
                self.pb_own = (wd >> POWN["kit_lsb"]) & (self.K - 1)
                self.pb_capture = (wd >> POWN["capture"]) & 1
            if pbw and off == PREG[("raddr", "w")][0]:
                self.pb_ra = (self.pb_ra & 0x100) | wd
            if pbw and off == PREG[("raddr", "w")][0] + 1:
                self.pb_ra = (self.pb_ra & 0xFF) | (wd & 1) << 8
            self.pb_rd1 = self.pb_ren
            self.pb_rpend = append and pb_read
            if append:
                self.pb_men, self.pb_wen, self.pb_ren, self.pb_addr = 1, 1, 0, self.pb_wp
                self.pb_din = (i["kmb"] >> (32 * own)) & 0xFFFFFFFF
                self.pb_wp = (self.pb_wp + 1) & 0x1FF
            else:
                self.pb_men, self.pb_wen, self.pb_ren, self.pb_addr = pb_read, 0, pb_read, ra
        self.pb_q, self.pb_hold = pb_q, pb_hold

        # write checksum
        if not rstn:
            self.wsum = 0xFFFF
        elif wr:
            self.wsum = (((self.wsum << 1) | (self.wsum >> 15)) & 0xFFFF) ^ ((((a & 0xFF) ^ (a >> 8)) << 8) | wd)

        # readback select
        if rd:
            self.rsel = (8 if page == PG["seq"] else 9 if page == PG["pool"] else 10 if page == PG["xpool"] else
                         11 if page == PG["pbuf"] else 12 if page == PG["router"] else (page & 7))
            self.pbb = a & 3

        self.gctl = gctl
        ui = i["ui_in"]
        hb.step(rstn, (ui >> 7) & 1, (ui >> 6) & 1, (ui >> 5) & 1, brd)
        self.r_top = rstn
        self.rst_s = ((self.rst_s << 1) | i["rst_n"]) & 3
