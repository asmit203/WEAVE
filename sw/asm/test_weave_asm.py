# SPDX-License-Identifier: Apache-2.0
"""Assembler unit tests: programs from test/test.py, written in assembly, must
match the hand encodings that pass on the RTL; plus error cases."""
import pathlib
import sys

import pytest

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / "isa"))
import weave_isa as I  # noqa: E402
from weave_asm import AsmError, assemble, encode  # noqa: E402


def enc(op, **f):
    return encode(op, **f)


def sys_(name, imm=0):
    return enc("SYS", sub=I.SYS[name], imm8=imm)


def ldi(r, v, mode="LO"):
    return enc("LDI", rd=r, ldm=I.LDI_MODES[mode], imm8=v)


def wait(fl, pol=1, clr=1, other=None):
    f = I.FLAGS[fl]
    return enc("WAIT", wpol=pol, wclr=clr, flag=f, flagb=I.FLAGS[other] if other else f)


def act(*names):
    idx = [I.ACTIONS[n] for n in names]
    return enc("ACT", agrp=idx[0] // 10, amask=sum(1 << (i % 10) for i in idx))


def test_seq_program_t0():
    src = """
        ldi r0, 5
        ldi r1, 0
    loop:
        addi r1, 3
        djnz r0, loop
        ldi r2, 0x34
        ldi.hi r2, 0x12
        shr r3, r2, 4
        cmp r1, r3
        jf lt, skip
        ldi r0, 0xEE
    skip:
        sig 0
        halt
    """
    exp = [ldi(0, 5), ldi(1, 0),
           enc("ALUI", rd=1, aluif=I.ALUI_FNS["ADDI"], imm8=3),
           enc("JMP", rd=0, jcond=I.JMP_CONDS["DJNZ"], addr8=2),
           ldi(2, 0x34), ldi(2, 0x12, "HI"),
           enc("ALU", rd=3, rs=2, alufn=I.ALU_FNS["SHR"], sham=4),
           enc("ALU", rd=1, rs=3, alufn=I.ALU_FNS["CMP"]),
           enc("JF", rel7=1, flag=I.FLAGS["lt"]),
           ldi(0, 0xEE), sys_("SIG", 0), sys_("HALT")]
    assert assemble(src) == exp


def test_seq_program_t1():
    src = """
        wait sig0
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
    """
    exp = [wait("sig0"), ldi(0, 0x77), enc("JTAB", rd=0, jtw=I.JTAB_SIZES[4], addr8=4),
           sys_("HALT"), sys_("HALT"), sys_("HALT"), sys_("HALT"), ldi(1, 0x42),
           enc("ALU", rd=2, rs=1, alufn=I.ALU_FNS["REV"]),
           enc("ALU", rd=3, rs=0, alufn=I.ALU_FNS["ROR"], sham=4),
           enc("ALU", rd=1, rs=3, alufn=I.ALU_FNS["SHL"], sham=4),
           enc("ALU", rd=0, rs=3, alufn=I.ALU_FNS["SHR"], sham=12), sys_("HALT")]
    assert assemble(src) == exp


def test_uart_tx():
    src = """
        act tmr_stop                    ; no shifting while idle
        ldi.ones r0, 0xFF
        ldi.ones r1, 0xFF
        mov sh_load, r0                 ; line idles high
    next:
        wait !tx_empty                  ; wait for a word
        act tmr_restart, bc_clear, sh_load_tx
        clrf bdone
        wait bdone
        act tmr_stop
        jmp next
    """
    exp = [act("tmr_stop"), ldi(0, 0xFF, "ONES"), ldi(1, 0xFF, "ONES"),
           enc("MOV", rd=0, mdir=1, mport=I.MOV_WRITE["sh_load"]),
           wait("tx_empty", pol=0, clr=0), act("tmr_restart", "bc_clear", "sh_load_tx"),
           sys_("CLRF", I.FLAGS["bdone"]), wait("bdone"), act("tmr_stop"),
           enc("JMP", jcond=I.JMP_CONDS["ALWAYS"], addr8=4)]
    assert assemble(src) == exp


def test_can_rx_wait_two_flags_keep():
    w = assemble("wait crc_ok | crc_bad keep")
    assert w == [wait("crc_ok", clr=0, other="crc_bad")]


def test_li_pseudo():
    assert assemble("li r1, 0x0042") == [ldi(1, 0x42)]
    assert assemble("li r1, -2") == [ldi(1, 0xFE, "SX")]
    assert assemble("li r1, 0x12FF") == [ldi(1, 0x12, "ONES")]
    assert assemble("li r1, 0x1234") == [ldi(1, 0x34), ldi(1, 0x12, "HI")]


def test_define_org_word_cfg_mov():
    src = """
        .define CRCB 0x3F - 1
        cfg pool[CRCB], r2
        mov r1, rx_pop
        mov r3, r1
        .org 8
        .word 0xBEEF, 1 << 4
        setp 0xF, 0x3, 0x1
    """
    w = assemble(src)
    assert w[0] == enc("CFG", rd=2, ctgt=I.CFG_TARGETS["POOL"], imm8=0x3E)
    assert w[1] == enc("MOV", rd=1, mdir=0, mport=I.MOV_READ["rx_pop"])
    assert w[2] == enc("ALU", rd=3, rs=1, alufn=I.ALU_FNS["MOVR"])
    assert w[3:8] == [0] * 5
    assert w[8:11] == [0xBEEF, 0x10, enc("SETP", pmask=0xF, poe=3, pout=1)]


@pytest.mark.parametrize("src, msg", [
    ("act tmr_stop, crc_init", "one group"),
    ("frob r0", "unknown mnemonic"),
    ("ldi r4, 1", "register"),
    ("ldi r0, 256", "8 bits"),
    ("jmp nowhere", "unknown name"),
    ("a:\na: nop", "twice"),
    ("mov sh_load, r1", "wide port"),
    ("clrf tx_empty", "not sticky"),
    ("jf tick, far\n.org 100\nfar: nop", "range"),
    ("jtab r0, 3, 0", "jtab size"),
])
def test_errors(src, msg):
    with pytest.raises(AsmError, match=msg):
        assemble(src)
