# SPDX-License-Identifier: Apache-2.0
"""Cycle-accurate Python model of the WEAVE sequencer (src/seq.v) and its
IMEM macro (1024x16, 1-cycle read). Golden reference for lockstep tests and
the base of the full-chip model (kits / pool / router come later).

step(inputs) advances one clock. State names follow the RTL, so a mismatch
points at the RTL line to read. Registers the RTL does not reset (register
file, IMEM, host data staging) start at 0 here: tests initialise them.

Inputs per cycle (the values the flops see at the clock edge):
  rst_n, wr, waddr, wdata, kit_flags (24*K bits), kit_rx, kit_sh, kit_st (32*K bits each)
"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "isa"))
import weave_isa as I  # noqa: E402

M16, M8 = 0xFFFF, 0xFF
OP = {k: v[0] for k, v in I.OPCODES.items()}
FL_HOST = I.FLAGS["host"]
FL_CLEARABLE = sum(1 << v for k, v in I.FLAGS.items()
                   if I.FLAG_KIND[v] == "sticky" or k.startswith("sig") or v == FL_HOST)
MOV_WIDE_MASK = sum(1 << I.MOV_WRITE[k] for k in I.MOV_WIDE)
MR = I.MOV_READ
ACT_WDOG_KICK = I.ACTIONS["wdog_kick"]


def bits(v, lo, n):
    return (v >> lo) & ((1 << n) - 1)


def field(ir, name):
    hi, lo = I.FIELDS[name]
    return bits(ir, lo, hi - lo + 1)


class SeqModel:
    OUTS = ("imem_men", "imem_wen", "imem_ren", "imem_addr", "imem_din", "act", "act_kit",
            "flag_clr", "flag_idx", "mov_we", "mov_pop", "mov_port", "mov_data", "pin_we",
            "pin_val", "bank_we", "bank_val", "cfg_wr", "cfg_tgt", "cfg_waddr", "cfg_wdata", "irq")

    def __init__(self, T=6, K=4):
        self.T, self.K = T, K
        self.mem = [0] * 1024          # IMEM contents
        self.imem_q = 0                # macro output register
        self.rf = [[0] * 4 for _ in range(T)]
        self.h_addr = self.h_lo = self.h_data = 0
        self.dq = 0
        self.reset()

    def reset(self):
        T = self.T
        self.halt, self.step_m, self.db = (1 << T) - 1, 0, 0
        self.tbl, self.tbl_sh, self.commit = 0o76543210, 0, 0
        self.kit, self.base, self.h_pend, self.cnt = 0, [0] * T, 0, 0
        self.sig, self.irqc, self.tsc, self.tsl, self.dsel = 0, 0, 0, 0, 0
        self.v1 = self.v2 = self.v3 = 0
        self.t1 = self.t2 = self.t3 = 0
        self.p1 = self.p2 = self.p3 = 0
        self.ir, self.win, self.kb3, self.cf3, self.db3 = 0, [0] * 4, 0, 0, 0
        for o in self.OUTS:
            setattr(self, o, 0)
        self.pc, self.fpc, self.cf = [0] * T, [0] * T, [0] * T

    # ------------------------------------------------------------------ one clock
    def step(self, rst_n, wr=0, waddr=0, wdata=0, kit_flags=0, kit_rx=0, kit_sh=0, kit_st=0):
        T, K = self.T, self.K
        # IMEM macro: inputs are the flops set at the previous edge
        mq_next = self.imem_q
        if self.imem_men and self.imem_ren and not self.imem_wen:
            mq_next = self.mem[self.imem_addr]
        mem_w = (self.imem_addr, self.imem_din) if self.imem_men and self.imem_wen else None
        if not rst_n:
            self.reset()
            self.imem_q = mq_next
            if mem_w:
                self.mem[mem_w[0]] = mem_w[1]
            return

        # ---------------- combinational, from the current state
        s0 = bits(self.tbl, self.cnt * 3, 3)
        tf = s0 % T
        s0_thr = s0 < T and (not (self.halt >> tf) & 1 or (self.step_m >> tf) & 1)
        s0_host = s0 == 6 or self.halt == (1 << T) - 1

        ir = self.ir
        op, rd, rs, imm = field(ir, "op"), field(ir, "rd"), field(ir, "rs"), field(ir, "imm8")
        sub, fn, sham = field(ir, "sub"), field(ir, "alufn"), field(ir, "sham")
        f2 = bits(ir, 8, 2)
        port = field(ir, "mport")
        te = self.t3 % T
        win = self.win
        ra, rb = win[rd], win[rs]
        rpair = (win[(rd & 2) | 1] << 16) | win[rd & 2]
        kb = self.kb3
        kf = bits(kit_flags, (kb % K) * 24, 24)
        krx = bits(kit_rx, (kb % K) * 32, 32)
        ksh = bits(kit_sh, (kb % K) * 32, 32)
        kst = bits(kit_st, (kb % K) * 32, 32)
        fl = (1 << 31) | (self.db3 << 30) | ((self.cf3 >> 1) << 29) | ((self.cf3 & 1) << 28) | \
             (self.sig << 24) | kf
        fa = (fl >> field(ir, "flag")) & 1
        fb = (fl >> field(ir, "flagb")) & 1
        is_sys, is_alu, is_alui = op == OP["SYS"], op == OP["ALU"], op == OP["ALUI"]

        pol = field(ir, "wpol")
        ha = fa == pol
        whit = ha or fb == pol

        opb = imm if is_alui else rb
        dosub = (is_alu and fn in (I.ALU_FNS["SUB"], I.ALU_FNS["CMP"])) or \
                (is_alui and f2 == I.ALUI_FNS["CMPI"])
        a_s = ((ra - opb) if dosub else (ra + opb)) & 0x1FFFF
        amt = (16 - sham) if fn == I.ALU_FNS["SHL"] else sham
        rr = (((rb << 16) | rb) >> amt) & 0xFFFFFFFF
        ar, aw, arith = a_s & M16, 1, 0
        if is_alui:
            if f2 == I.ALUI_FNS["ADDI"]:
                arith = 1
            elif f2 == I.ALUI_FNS["ANDI"]:
                ar = ra & opb
            elif f2 == I.ALUI_FNS["ORI"]:
                ar = ra | opb
            else:
                arith, aw = 1, 0
        else:
            A = I.ALU_FNS
            if fn in (A["ADD"], A["SUB"]):
                arith = 1
            elif fn == A["CMP"]:
                arith, aw = 1, 0
            elif fn == A["AND"]:
                ar = ra & rb
            elif fn == A["OR"]:
                ar = ra | rb
            elif fn == A["XOR"]:
                ar = ra ^ rb
            elif fn == A["MOVR"]:
                ar = rb
            elif fn == A["NOT"]:
                ar = ~rb & M16
            elif fn == A["SHL"]:
                ar = rr & M16 & ((M16 << sham) & M16)
            elif fn == A["SHR"]:
                ar = rr & M16 & (M16 >> sham)
            elif fn == A["ROR"]:
                ar = rr & M16
            elif fn == A["REV"]:
                ar = sum(((rb >> (7 - b)) & 1) << b for b in range(8))
            elif fn == A["TST"]:
                ar, aw = ra & rb, 0
            else:
                aw = 0
        alu_set = is_alui or (is_alu and fn <= I.ALU_FNS["TST"])

        dec = (ra - 1) & M16
        take = {0: 1, 1: ra == 0, 2: ra != 0}.get(f2, dec != 0)
        nxt = (self.p3 + 1) & M8
        rel7 = field(ir, "rel7")
        rel = (nxt + (rel7 | (0x80 if rel7 & 0x40 else 0))) & M8
        jmsk = (0x01, 0x03, 0x0F, 0xFF)[f2]
        if op == OP["WAIT"]:
            npc = nxt if whit else self.p3
        elif op == OP["JMP"]:
            npc = imm if take else nxt
        elif op == OP["JF"]:
            npc = rel if fa else nxt
        elif op == OP["JNF"]:
            npc = nxt if fa else rel
        elif op == OP["JTAB"]:
            npc = (imm + (ra & jmsk)) & M8
        elif op == OP["RSVD_F"]:
            npc = self.p3
        elif op == OP["SYS"]:
            npc = self.p3 if sub == I.SYS["HALT"] else nxt
        else:
            npc = nxt
        redirect = self.v3 and npc != nxt

        mv = {MR["rx_lo"]: krx & M16, MR["rx_pop"]: krx & M16, MR["rx_hi"]: krx >> 16,
              MR["sh_lo"]: ksh & M16, MR["sh_hi"]: ksh >> 16, MR["bcnt"]: bits(kst, 8, 6),
              MR["pool_lo"]: kst >> 16, MR["ts_lo"]: self.tsl & M16, MR["ts_hi"]: self.tsl >> 16,
              MR["pins"]: kst & M8}.get(port, 0)
        mov_rd = op == OP["MOV"] and not field(ir, "mdir")

        we, wv = 0, ar
        if op == OP["LDI"]:
            we = 1
            wv = {I.LDI_MODES["LO"]: imm, I.LDI_MODES["HI"]: (imm << 8) | (ra & M8),
                  I.LDI_MODES["SX"]: imm | (0xFF00 if imm & 0x80 else 0)}.get(f2, (imm << 8) | 0xFF)
        elif op in (OP["ALU"], OP["ALUI"]):
            we = aw
        elif op == OP["JMP"]:
            we, wv = f2 == I.JMP_CONDS["DJNZ"], dec
        elif op == OP["MOV"]:
            we, wv = mov_rd, mv
        we = we and self.v3

        wclr = self.v3 and op == OP["WAIT"] and whit and field(ir, "wclr")
        sclr = self.v3 and is_sys and sub == I.SYS["CLRF"]
        cidx = (imm & 0x1F) if sclr else (field(ir, "flag") if ha else field(ir, "flagb"))
        clr = (wclr or sclr) and (FL_CLEARABLE >> cidx) & 1

        t2m = self.t2 % T
        t2w = t2m if self.v2 else (self.dsel >> 2)
        rf_t2 = self.rf[t2w % T] if t2w < T else [0] * 4   # t2w >= T: X in the RTL
        byp = we and te == t2m
        win_n = [wv if (byp and rd == i) else rf_t2[i] for i in range(4)]
        cf_w = self.v3 and alu_set
        cf_n = ((arith & (a_s >> 16)) << 1) | (ar == 0)
        fp = npc if (redirect and te == tf) else self.fpc[tf]

        self.dbg = dict(op=op, ir=hex(ir), te=te, v3=self.v3, p3=self.p3, npc=npc, nxt=nxt, redirect=redirect,
                        tf=tf, s0=s0, s0_thr=s0_thr, fp=fp, fa=fa, fb=fb, fl=hex(fl), ra=ra)
        # ---------------- clock edge (RTL statement order: later writes win)
        n = {}
        n["tsc"] = (self.tsc + 1) & 0xFFFFFFFF
        halt, step_m, tbl_sh, commit, kit = self.halt, 0, self.tbl_sh, self.commit, self.kit
        dsel, h_addr, h_lo, h_data, h_pend = self.dsel, self.h_addr, self.h_lo, self.h_data, self.h_pend
        base = list(self.base)
        if wr:
            if waddr == 0x00:
                halt = wdata & ((1 << T) - 1)
            elif waddr == 0x01:
                step_m = wdata & ((1 << T) - 1)
            elif waddr in (0x02, 0x03, 0x04):
                sh = (waddr - 2) * 8
                tbl_sh = (tbl_sh & ~(0xFF << sh)) | (wdata << sh)
            elif waddr == 0x05:
                commit = 1
            elif waddr == 0x06:
                kit = (kit & 0xFF00) | wdata
            elif waddr == 0x07:
                kit = (kit & 0x00FF) | (wdata << 8)
            elif waddr == 0x10:
                dsel = wdata & 0x1F
            elif waddr == 0x18:
                h_addr = (h_addr & 0x300) | wdata
            elif waddr == 0x19:
                h_addr = (h_addr & 0xFF) | ((wdata & 3) << 8)
            elif waddr == 0x1A:
                h_lo = wdata
            elif waddr == 0x1B:
                h_data, h_pend = (wdata << 8) | h_lo, 1
            elif 0x08 <= waddr < 0x08 + T:
                base[waddr - 8] = wdata & 0x3F

        tbl = self.tbl
        if self.cnt == 7 and self.commit:          # old commit / tbl_sh (nonblocking reads)
            tbl, commit = self.tbl_sh, 0
        cnt = (self.cnt + 1) & 7

        imem_men = int(bool(s0_thr or (s0_host and self.h_pend)))
        imem_ren = int(bool(s0_thr))
        imem_wen = int(bool(not s0_thr and s0_host and self.h_pend))
        imem_din = self.h_data
        imem_addr = ((self.base[tf] << 4) + fp) & 0x3FF if s0_thr else self.h_addr
        if not s0_thr and s0_host and self.h_pend:
            h_pend = 0
        fpc = list(self.fpc)
        if s0_thr:
            fpc[tf] = (fp + 1) & M8

        v1, t1, p1 = int(bool(s0_thr)), s0, fp
        v2 = int(bool(self.v1 and not (redirect and self.t1 == self.t3)))
        v3 = int(bool(self.v2 and not (redirect and self.t2 == self.t3)))
        t2, p2, t3, p3 = self.t1, self.p1, self.t2, self.p2
        ir_n = self.imem_q
        dq = rf_t2[self.dsel & 3] if not self.v2 else self.dq
        kb3 = bits(self.kit, t2m * 2, 2)
        cf3 = cf_n if (cf_w and te == t2m) else self.cf[t2m]
        db3 = ((self.db >> t2m) & 1) & int(not (clr and cidx == FL_HOST and te == t2m))

        act = 0
        mov_we = mov_pop = pin_we = bank_we = irq = 0
        flag_clr = int(bool(clr and cidx < 16))
        flag_idx = cidx & 0xF
        act_kit, mov_port = kb, port
        mov_data = rpair if (MOV_WIDE_MASK >> port) & 1 else ra
        cfg_wr = int(bool(self.v3 and op == OP["CFG"]))
        cfg_tgt, cfg_waddr, cfg_wdata = (f2, imm, ra & M8) if cfg_wr else (0, 0, 0)
        pin_val, bank_val = ir & 0xFFF, imm & 1
        db = self.db
        if wr and waddr == 0x0E:
            db |= wdata & ((1 << T) - 1)
        sig, irqc, tsl = self.sig, self.irqc, self.tsl
        if clr and (cidx >> 2) == 6:
            sig &= ~(1 << (cidx & 3))
        if clr and cidx == FL_HOST:
            db &= ~(1 << te)
        pc, cf, rf_w = list(self.pc), list(self.cf), None
        if self.v3:
            pc[te] = npc
            if redirect and not (s0_thr and te == tf):
                fpc[te] = npc
            if alu_set:
                cf[te] = cf_n
            if op == OP["ACT"]:
                act = (field(ir, "amask") << (field(ir, "agrp") * 10)) & 0xFFFFFFFF
            elif op == OP["MOV"]:
                mov_we, mov_pop = field(ir, "mdir"), int(mov_rd and port == MR["rx_pop"])
            elif op == OP["SETP"]:
                pin_we = 1
            elif op == OP["RSVD_F"]:
                halt |= 1 << te
            elif op == OP["SYS"]:
                if sub == I.SYS["HALT"]:
                    halt |= 1 << te
                elif sub == I.SYS["IRQ"]:
                    irq, irqc = 1, imm
                elif sub == I.SYS["SIG"]:
                    sig |= 1 << (imm & 3)
                elif sub == I.SYS["BANK"]:
                    bank_we = 1
                elif sub == I.SYS["TSLAT"]:
                    tsl = self.tsc
                elif sub == I.SYS["WDOG"]:
                    act |= 1 << ACT_WDOG_KICK
        if we:
            rf_w = (te, rd, wv)

        # ---------------- commit
        self.tsc = n["tsc"]
        self.halt, self.step_m, self.tbl_sh, self.commit, self.kit = halt, step_m, tbl_sh, commit, kit
        self.dsel, self.h_addr, self.h_lo, self.h_data, self.h_pend = dsel, h_addr, h_lo, h_data, h_pend
        self.base, self.tbl, self.cnt, self.fpc = base, tbl, cnt, fpc
        self.imem_men, self.imem_ren, self.imem_wen = imem_men, imem_ren, imem_wen
        self.imem_din, self.imem_addr = imem_din, imem_addr
        self.v1, self.t1, self.p1, self.v2, self.v3 = v1, t1, p1, v2, v3
        self.t2, self.p2, self.t3, self.p3, self.ir = t2, p2, t3, p3, ir_n
        self.win, self.dq, self.kb3, self.cf3, self.db3 = win_n, dq, kb3, cf3, db3
        self.act, self.mov_we, self.mov_pop, self.pin_we, self.bank_we = act, mov_we, mov_pop, pin_we, bank_we
        self.cfg_wr, self.irq, self.flag_clr, self.flag_idx = cfg_wr, irq, flag_clr, flag_idx
        self.act_kit, self.mov_port, self.mov_data = act_kit, mov_port, mov_data
        self.cfg_tgt, self.cfg_waddr, self.cfg_wdata = cfg_tgt, cfg_waddr, cfg_wdata
        self.pin_val, self.bank_val = pin_val, bank_val
        self.db, self.sig, self.irqc, self.tsl = db, sig, irqc, tsl
        self.pc, self.cf = pc, cf
        if rf_w:
            self.rf[rf_w[0]][rf_w[1]] = rf_w[2]
        self.imem_q = mq_next
        if mem_w:
            self.mem[mem_w[0]] = mem_w[1]

    # ------------------------------------------------------------------ convenience
    def load(self, base_word, words):
        """Backdoor IMEM load (standalone runs without a host bus)."""
        for i, w in enumerate(words):
            self.mem[(base_word + i) & 0x3FF] = w & M16
