#!/usr/bin/env python3
"""ISA smoke program for sizing/tb_mt_seq.v, encoded from the generated ISA
tables (isa/weave_isa.py). Writes sizing/tb_mt_seq_prog.vh."""
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "isa"))
import weave_isa as I  # noqa: E402


def enc(op, **f):
    w = I.OPCODES[op][0] << I.FIELDS["op"][1]
    for k, v in f.items():
        hi, lo = I.FIELDS[k]
        n = hi - lo + 1
        v &= (1 << n) - 1
        w |= v << lo
    return w


def sys_(name, imm=0):
    return enc("SYS", sub=I.SYS[name], imm8=imm)


def ldi(r, v, mode="LO"):
    return enc("LDI", rd=r, ldm=I.LDI_MODES[mode], imm8=v)


def flag(name):
    return I.FLAGS[name]


prog = {}
# thread 0 at base 0
t0 = [
    ldi(0, 5),                                                     # 0
    ldi(1, 0),                                                     # 1
    enc("ALUI", rd=1, aluif=I.ALUI_FNS["ADDI"], imm8=3),           # 2 loop: R1 += 3
    enc("JMP", rd=0, jcond=I.JMP_CONDS["DJNZ"], addr8=2),          # 3
    ldi(2, 0x34),                                                  # 4
    ldi(2, 0x12, "HI"),                                            # 5 R2 = 0x1234
    enc("ALU", rd=3, rs=2, alufn=I.ALU_FNS["SHR"], sham=4),        # 6 R3 = 0x0123
    enc("ALU", rd=1, rs=3, alufn=I.ALU_FNS["CMP"]),                # 7 15 < 0x123 -> lt
    enc("JF", rel7=1, flag=flag("lt")),                            # 8 -> 10
    ldi(0, 0xEE),                                                  # 9 skipped
    sys_("SIG", 0),                                                # 10
    sys_("HALT"),                                                  # 11
]
# thread 1 at base 1 (address 16)
t1 = [
    enc("WAIT", wpol=1, wclr=1, flagb=flag("sig0"), flag=flag("sig0")),  # 0
    ldi(0, 0x77),                                                  # 1
    enc("JTAB", rd=0, jtw=I.JTAB_SIZES[4], addr8=4),               # 2 -> 4 + 3 = 7
    sys_("HALT"), sys_("HALT"), sys_("HALT"), sys_("HALT"),        # 3-6
    ldi(1, 0x42),                                                  # 7
    enc("ALU", rd=2, rs=1, alufn=I.ALU_FNS["REV"]),                # 8 R2 = rev8(0x42) = 0x42
    enc("ALU", rd=3, rs=0, alufn=I.ALU_FNS["ROR"], sham=4),        # 9 R3 = ror(0x0077, 4) = 0x7007
    enc("ALU", rd=1, rs=3, alufn=I.ALU_FNS["SHL"], sham=4),        # 10 R1 = 0x7007 << 4 = 0x0070
    enc("ALU", rd=0, rs=3, alufn=I.ALU_FNS["SHR"], sham=12),       # 11 R0 = 0x7007 >> 12 = 0x0007
    sys_("HALT"),                                                  # 12
]
for i, w in enumerate(t0):
    prog[i] = w
for i, w in enumerate(t1):
    prog[16 + i] = w

out = ROOT / "sizing" / "tb_mt_seq_prog.vh"
out.write_text("".join(f"    load({a}, 16'h{w:04X});\n" for a, w in sorted(prog.items())),
               encoding="utf-8", newline="\n")
print(f"wrote {out.name}: {len(prog)} words")
