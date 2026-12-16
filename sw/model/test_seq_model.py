# SPDX-License-Identifier: Apache-2.0
"""Standalone model check (no RTL): the two-thread program of
test/test.py::test_seq_program must give the same registers and PCs."""
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / "sw" / "asm"))
from seq_model import SeqModel  # noqa: E402
from weave_asm import assemble  # noqa: E402

T0 = """
    ldi r0, 5
    ldi r1, 0
    ldi r3, 0                       ; no register reset: initialise before use (also read as an unused operand)
loop:
    addi r1, 3
    djnz r0, loop
    li r2, 0x1234
    shr r3, r2, 4
    cmp r1, r3
    jf lt, skip
    ldi r0, 0xEE
skip:
    sig 0
    halt
"""
T1 = """
    wait sig0
    ldi r2, 0
    ldi r3, 0
    ldi r0, 0x77
    jtab r0, 4, tab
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


def host_write(m, addr, data):
    m.step(1, wr=1, waddr=addr, wdata=data)


def test_two_threads():
    m = SeqModel()
    m.step(0)
    m.load(0, assemble(T0))
    m.load(16, assemble(T1))
    host_write(m, 0x09, 1)            # T1 base = 16 words
    host_write(m, 0x00, 0x3C)         # run T0, T1
    for _ in range(400):
        m.step(1)
    assert m.halt == 0x3F
    assert m.pc[0] == 12
    exp = {(0, 0): 0x0000, (0, 1): 15, (0, 2): 0x1234, (0, 3): 0x0123,
           (1, 0): 0x0007, (1, 1): 0x0070, (1, 2): 0x0042, (1, 3): 0x7007}
    for (t, r), v in exp.items():
        assert m.rf[t][r] == v, f"T{t} R{r} = {m.rf[t][r]:#06x}, expected {v:#06x}"
