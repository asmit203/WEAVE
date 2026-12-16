#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""WEAVE sequencer assembler. Encodings come from isa/weave_isa.py (generated
from isa/weave_isa.yaml), so this file holds syntax only.

Syntax (one statement per line, ';' or '#' starts a comment, case-insensitive
mnemonics, registers r0-r3):

  label:                      define a label (may share a line with an instruction)
  .define NAME expr           named constant
  .org expr                   continue at word address expr
  .word expr[, expr...]       raw 16-bit words

  nop | halt | tslat | wdog
  irq expr | sig expr | bank expr | clrf FLAG
  act ACTION[, ACTION...]     all actions from one group of 10
  wait [!]FLAG [| FLAG] [keep]
                              wait until FLAG (or the second flag) is set
                              ('!': clear); the flag that fired is cleared
                              unless 'keep' (or '!')
  jmp L | jz r, L | jnz r, L | djnz r, L
  jf FLAG, L | jnf FLAG, L    PC-relative, -64..+63 words
  jtab r, SIZE, L             SIZE 2, 4, 16 or 256
  ldi r, e | ldi.hi r, e | ldi.sx r, e | ldi.ones r, e
  li r, e                     pseudo: shortest LDI sequence for a 16-bit value
  addi|andi|ori|cmpi r, e
  add|sub|and|or|xor|mov|not|cmp|tst|rev rd, rs
  shl|shr|ror rd, rs, e
  mov rd, PORT                read a kit port (rx_lo, rx_pop, sh_lo, ...)
  mov PORT, rd                write a kit port (wide ports take {rd+1, rd})
  cfg TARGET[e], rd           TARGET kit|pool|xpool|route, e = config byte
  setp MASK, OE, OUT

Expressions: integers (0x.., 0b.., decimal), .define names, labels, flag /
action names, and + - * << >> & | ~ ( ).
"""
import argparse
import ast
import pathlib
import re
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "isa"))
import weave_isa as I  # noqa: E402

IMEM_WORDS = 1 << 10
REGS = {f"r{i}": i for i in range(I.REGS)}
ALU_RR = {"add", "sub", "and", "or", "xor", "not", "cmp", "tst", "rev"}
ALU_SH = {"shl", "shr", "ror"}


class AsmError(Exception):
    pass


def encode(op, **f):
    w = I.OPCODES[op][0] << I.FIELDS["op"][1]
    for k, v in f.items():
        hi, lo = I.FIELDS[k]
        n = hi - lo + 1
        if not 0 <= v < (1 << n):
            raise AsmError(f"{op}.{k} = {v} does not fit {n} bits")
        w |= v << lo
    return w


_BINOPS = {ast.Add: lambda a, b: a + b, ast.Sub: lambda a, b: a - b, ast.Mult: lambda a, b: a * b,
           ast.LShift: lambda a, b: a << b, ast.RShift: lambda a, b: a >> b,
           ast.BitAnd: lambda a, b: a & b, ast.BitOr: lambda a, b: a | b, ast.BitXor: lambda a, b: a ^ b}


def evaluate(text, names):
    def ev(n):
        if isinstance(n, ast.Expression):
            return ev(n.body)
        if isinstance(n, ast.Constant) and isinstance(n.value, int):
            return n.value
        if isinstance(n, ast.Name):
            k = n.id.lower()
            if k not in names:
                raise AsmError(f"unknown name '{n.id}'")
            return names[k]
        if isinstance(n, ast.BinOp) and type(n.op) in _BINOPS:
            return _BINOPS[type(n.op)](ev(n.left), ev(n.right))
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, (ast.USub, ast.Invert, ast.UAdd)):
            v = ev(n.operand)
            return -v if isinstance(n.op, ast.USub) else (~v if isinstance(n.op, ast.Invert) else v)
        raise AsmError(f"bad expression '{text}'")
    try:
        return ev(ast.parse(text.strip(), mode="eval"))
    except SyntaxError:
        raise AsmError(f"bad expression '{text}'") from None


def split_ops(s):
    """Split operands on commas outside brackets."""
    out, depth, cur = [], 0, ""
    for ch in s:
        if ch in "([":
            depth += 1
        elif ch in ")]":
            depth -= 1
        if ch == "," and depth == 0:
            out.append(cur.strip())
            cur = ""
        else:
            cur += ch
    if cur.strip():
        out.append(cur.strip())
    return out


class Assembler:
    def __init__(self):
        self.names = {}
        for tbl in (I.FLAGS, I.ACTIONS):
            self.names.update({k.lower(): v for k, v in tbl.items()})

    # -------------------------------------------------------------- helpers
    def reg(self, s):
        k = s.strip().lower()
        if k not in REGS:
            raise AsmError(f"expected a register r0-r{I.REGS - 1}, got '{s}'")
        return REGS[k]

    def flag(self, s):
        k = s.strip().lower()
        if k in {f.lower() for f in I.FLAGS}:
            return {f.lower(): v for f, v in I.FLAGS.items()}[k]
        v = self.val(s)
        if not 0 <= v < 32:
            raise AsmError(f"flag {v} out of range")
        return v

    def val(self, s):
        return evaluate(s, self.names)

    def imm8(self, s, signed_ok=True):
        v = self.val(s)
        if not (-128 if signed_ok else 0) <= v <= 255:
            raise AsmError(f"immediate {v} does not fit 8 bits")
        return v & 0xFF

    @staticmethod
    def nops(ops, n, mn):
        if len(ops) != n:
            raise AsmError(f"{mn} takes {n} operand(s), got {len(ops)}")

    # -------------------------------------------------------------- sizing
    def size(self, mn, ops):
        if mn == ".word":
            return len(ops)
        if mn == "li":
            v = self.val(ops[1]) & 0xFFFF if len(ops) == 2 else 0
            return len(self.li_seq(0, v))
        return 1

    @staticmethod
    def li_seq(r, v):
        lo, hi = v & 0xFF, v >> 8
        if hi == 0:
            return [encode("LDI", rd=r, ldm=I.LDI_MODES["LO"], imm8=lo)]
        if (hi == 0xFF and lo & 0x80) or v == 0xFFFF:
            return [encode("LDI", rd=r, ldm=I.LDI_MODES["SX"], imm8=lo)]
        if lo == 0xFF:
            return [encode("LDI", rd=r, ldm=I.LDI_MODES["ONES"], imm8=hi)]
        return [encode("LDI", rd=r, ldm=I.LDI_MODES["LO"], imm8=lo),
                encode("LDI", rd=r, ldm=I.LDI_MODES["HI"], imm8=hi)]

    # -------------------------------------------------------------- encode one statement
    def emit(self, mn, ops, pc):
        n = self.nops
        if mn == ".word":
            return [self.val(o) & 0xFFFF for o in ops]
        if mn in ("nop", "halt", "tslat", "wdog"):
            n(ops, 0, mn)
            return [encode("SYS", sub=I.SYS[mn.upper()], imm8=0)]
        if mn in ("irq", "sig", "bank"):
            n(ops, 1, mn)
            return [encode("SYS", sub=I.SYS[mn.upper()], imm8=self.imm8(ops[0], False))]
        if mn == "clrf":
            n(ops, 1, mn)
            f = self.flag(ops[0])
            if I.FLAG_KIND[f] != "sticky":
                raise AsmError(f"clrf: flag {ops[0]} is not sticky")
            return [encode("SYS", sub=I.SYS["CLRF"], imm8=f)]
        if mn == "act":
            if not ops:
                raise AsmError("act needs at least one action")
            idx = []
            for o in ops:
                k = o.lower()
                if k not in {a.lower() for a in I.ACTIONS}:
                    raise AsmError(f"unknown action '{o}'")
                idx.append({a.lower(): v for a, v in I.ACTIONS.items()}[k])
            g = idx[0] // 10
            if any(i // 10 != g for i in idx):
                raise AsmError("act: all actions must come from one group of 10 "
                               f"({', '.join(ops)})")
            return [encode("ACT", agrp=g, amask=sum(1 << (i % 10) for i in set(idx)))]
        if mn == "wait":
            m = re.fullmatch(r"(!?)\s*(\w+)\s*(?:\|\s*(\w+))?\s*(keep)?", " ".join(ops).strip(), re.I)
            if not m:
                raise AsmError("wait syntax: wait [!]FLAG [| FLAG] [keep]")
            neg, fa, fb, keep = m.groups()
            a = self.flag(fa)
            b = self.flag(fb) if fb else a
            pol = 0 if neg else 1
            clr = 0 if (neg or keep) else 1
            return [encode("WAIT", wpol=pol, wclr=clr, flagb=b, flag=a)]
        if mn in ("jmp", "jz", "jnz", "djnz"):
            if mn == "jmp":
                n(ops, 1, mn)
                r, tgt = 0, ops[0]
            else:
                n(ops, 2, mn)
                r, tgt = self.reg(ops[0]), ops[1]
            cond = {"jmp": "ALWAYS", "jz": "Z", "jnz": "NZ", "djnz": "DJNZ"}[mn]
            a = self.val(tgt)
            if not 0 <= a < (1 << I.PC_BITS):
                raise AsmError(f"{mn}: target {a} outside the {1 << I.PC_BITS}-word thread window")
            return [encode("JMP", rd=r, jcond=I.JMP_CONDS[cond], addr8=a)]
        if mn in ("jf", "jnf"):
            n(ops, 2, mn)
            rel = self.val(ops[1]) - (pc + 1)
            if not -64 <= rel <= 63:
                raise AsmError(f"{mn}: target is {rel} words away (range -64..63)")
            return [encode(mn.upper(), rel7=rel & 0x7F, flag=self.flag(ops[0]))]
        if mn == "jtab":
            n(ops, 3, mn)
            sz = self.val(ops[1])
            if sz not in I.JTAB_SIZES:
                raise AsmError(f"jtab size must be one of {sorted(I.JTAB_SIZES)}")
            return [encode("JTAB", rd=self.reg(ops[0]), jtw=I.JTAB_SIZES[sz], addr8=self.val(ops[2]))]
        if mn.startswith("ldi"):
            n(ops, 2, mn)
            mode = {"ldi": "LO", "ldi.lo": "LO", "ldi.hi": "HI", "ldi.sx": "SX", "ldi.ones": "ONES"}.get(mn)
            if mode is None:
                raise AsmError(f"unknown LDI mode '{mn}'")
            return [encode("LDI", rd=self.reg(ops[0]), ldm=I.LDI_MODES[mode],
                           imm8=self.imm8(ops[1], signed_ok=(mode == "SX")))]
        if mn == "li":
            n(ops, 2, mn)
            v = self.val(ops[1])
            if not -0x8000 <= v <= 0xFFFF:
                raise AsmError(f"li: {v} does not fit 16 bits")
            return self.li_seq(self.reg(ops[0]), v & 0xFFFF)
        if mn in ("addi", "andi", "ori", "cmpi"):
            n(ops, 2, mn)
            return [encode("ALUI", rd=self.reg(ops[0]), aluif=I.ALUI_FNS[mn.upper()],
                           imm8=self.imm8(ops[1], False))]
        if mn == "mov":
            n(ops, 2, mn)
            a, b = ops[0].lower(), ops[1].lower()
            rd_ports = {k.lower(): v for k, v in I.MOV_READ.items()}
            wr_ports = {k.lower(): v for k, v in I.MOV_WRITE.items()}
            if a in REGS and b in REGS:
                return [encode("ALU", rd=REGS[a], rs=REGS[b], alufn=I.ALU_FNS["MOVR"], sham=0)]
            if a in REGS and b in rd_ports:
                return [encode("MOV", rd=REGS[a], mdir=0, mport=rd_ports[b])]
            if a in wr_ports and b in REGS:
                r = REGS[b]
                if a in {k.lower() for k in I.MOV_WIDE} and r % 2:
                    raise AsmError(f"mov {a}: wide port takes {{r{r + 1}, r{r}}}: use r0 or r2")
                return [encode("MOV", rd=r, mdir=1, mport=wr_ports[a])]
            raise AsmError(f"mov: expected 'mov rd, rs', 'mov rd, READ_PORT' or 'mov WRITE_PORT, rs' "
                           f"(read ports {sorted(rd_ports)}, write ports {sorted(wr_ports)})")
        if mn in ALU_RR:
            n(ops, 2, mn)
            return [encode("ALU", rd=self.reg(ops[0]), rs=self.reg(ops[1]), alufn=I.ALU_FNS[mn.upper()], sham=0)]
        if mn in ALU_SH:
            n(ops, 3, mn)
            sh = self.val(ops[2])
            if not 0 <= sh < 16:
                raise AsmError(f"{mn}: shift {sh} out of range 0..15")
            return [encode("ALU", rd=self.reg(ops[0]), rs=self.reg(ops[1]), alufn=I.ALU_FNS[mn.upper()], sham=sh)]
        if mn == "cfg":
            n(ops, 2, mn)
            m = re.fullmatch(r"(\w+)\s*\[(.+)\]", ops[0])
            if not m or m.group(1).upper() not in I.CFG_TARGETS:
                raise AsmError(f"cfg syntax: cfg TARGET[byte], rs  (TARGET {sorted(I.CFG_TARGETS)})")
            return [encode("CFG", rd=self.reg(ops[1]), ctgt=I.CFG_TARGETS[m.group(1).upper()],
                           imm8=self.imm8(m.group(2), False))]
        if mn == "setp":
            n(ops, 3, mn)
            return [encode("SETP", pmask=self.val(ops[0]), poe=self.val(ops[1]), pout=self.val(ops[2]))]
        raise AsmError(f"unknown mnemonic '{mn}'")

    # -------------------------------------------------------------- two passes
    def parse(self, text):
        stmts = []
        for ln, raw in enumerate(text.splitlines(), 1):
            line = re.split(r"[;#]", raw, maxsplit=1)[0].strip()
            while True:
                m = re.match(r"([A-Za-z_]\w*)\s*:(?!:)\s*(.*)$", line)
                if not m:
                    break
                stmts.append((ln, raw, "label", [m.group(1)]))
                line = m.group(2)
            if not line:
                continue
            parts = line.split(None, 1)
            mn = parts[0].lower()
            rest = parts[1] if len(parts) > 1 else ""
            if mn == ".define":
                d = rest.split(None, 1)
                if len(d) != 2:
                    raise AsmError(f"line {ln}: .define NAME expr")
                stmts.append((ln, raw, mn, d))
            elif mn == "wait":
                stmts.append((ln, raw, mn, [rest]))
            else:
                stmts.append((ln, raw, mn, split_ops(rest)))
        return stmts

    def assemble(self, text):
        """Returns (words: dict addr -> word, listing lines)."""
        stmts = self.parse(text)
        labels, pc = {}, 0
        for ln, raw, mn, ops in stmts:              # pass 1: addresses
            try:
                if mn == "label":
                    k = ops[0].lower()
                    if k in labels or k in self.names:
                        raise AsmError(f"'{ops[0]}' defined twice")
                    labels[k] = pc
                    self.names[k] = pc
                elif mn == ".define":
                    k = ops[0].lower()
                    if k in self.names:
                        raise AsmError(f"'{ops[0]}' defined twice")
                    self.names[k] = self.val(ops[1])
                elif mn == ".org":
                    pc = self.val(ops[0])
                else:
                    try:
                        pc += self.size(mn, ops)
                    except AsmError:
                        pc += 1                      # forward reference in li: sized in pass 2
            except AsmError as e:
                raise AsmError(f"line {ln}: {e}\n    {raw.strip()}") from None
        words, listing, pc = {}, [], 0
        for ln, raw, mn, ops in stmts:              # pass 2: encode
            try:
                if mn in ("label", ".define"):
                    continue
                if mn == ".org":
                    pc = self.val(ops[0])
                    continue
                ws = self.emit(mn, ops, pc)
                if mn == "li" and len(ws) != self.size(mn, ops):
                    raise AsmError("li: value changed size between passes")
            except AsmError as e:
                raise AsmError(f"line {ln}: {e}\n    {raw.strip()}") from None
            for i, w in enumerate(ws):
                if pc + i >= IMEM_WORDS:
                    raise AsmError(f"line {ln}: address {pc + i} beyond IMEM ({IMEM_WORDS} words)")
                if pc + i in words:
                    raise AsmError(f"line {ln}: address {pc + i} written twice")
                words[pc + i] = w
                listing.append(f"{pc + i:03x}  {w:04x}  {raw.strip() if i == 0 else ''}")
            pc += len(ws)
        return words, listing


def assemble(text):
    """Assemble text; returns a list of words from address 0 (gaps are NOP)."""
    words, _ = Assembler().assemble(text)
    out = [0] * (max(words) + 1 if words else 0)
    for a, w in words.items():
        out[a] = w
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("src")
    ap.add_argument("-o", "--out", help="output .hex (one 16-bit word per line); default: <src>.hex")
    ap.add_argument("-l", "--list", action="store_true", help="print a listing")
    a = ap.parse_args(argv)
    text = pathlib.Path(a.src).read_text(encoding="utf-8")
    try:
        words, listing = Assembler().assemble(text)
    except AsmError as e:
        print(f"{a.src}: {e}", file=sys.stderr)
        return 1
    out = pathlib.Path(a.out or pathlib.Path(a.src).with_suffix(".hex"))
    full = [0] * (max(words) + 1 if words else 0)
    for k, w in words.items():
        full[k] = w
    out.write_text("".join(f"{w:04x}\n" for w in full), encoding="utf-8")
    if a.list:
        print("\n".join(listing))
    print(f"{a.src}: {len(words)} words -> {out}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
