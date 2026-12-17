# SPDX-License-Identifier: Apache-2.0
"""Factory-profile checks for the biphase and bipolar pin oracles."""

from pathlib import Path

import pytest

import bench
import frames
import weavec
import weave_cfg as cfg
from weave_asm import Assembler


PROTOCOLS = Path(__file__).resolve().parents[2] / "protocols"


def test_usb_pd_lut_program():
    comp = weavec.load(PROTOCOLS / "usb_pd_bmc.yaml")
    base, count = cfg.REGS["pool"][("lut", "w")]
    assert comp.params["lut_base"] == base
    expected = [0x1E, 0x09, 0x14, 0x15, 0x0A, 0x0B, 0x0E, 0x0F,
                0x12, 0x13, 0x16, 0x17, 0x1A, 0x1B, 0x1C, 0x1D,
                0x18, 0x11, 0x06, 0x07, 0x19, 0x0D]
    # Check the initializer independently of the FIFO generator. The SOP
    # integration test exercises every data nibble plus Sync-1, Sync-2, EOP.
    src = comp.spec["lanes"]["tx"]["program"]
    asm = Assembler()
    words, _ = asm.assemble(f".define lut_base {base}\n" + src.split("idle:")[0])
    for index, code in enumerate(expected):
        pair, _ = Assembler().assemble(f"li r0, {code}\ncfg pool[{base + index}], r0")
        assert [words[1 + 2*index], words[2 + 2*index]] == list(pair.values())
    assert len(set(expected)) == len(expected) <= count
    vectors = bench.Vectors(comp.spec["test"], comp.params, weavec.evaluate)
    observed = {word >> shift & 31 for word in vectors.line for shift in (0, 5, 10)}
    assert set(expected[:16]).issubset(observed)


@pytest.mark.parametrize("period", [600, 4800])
def test_arinc_polarity_and_null(period):
    comp = weavec.load(PROTOCOLS / "arinc429.yaml", {"period": period})
    vectors = frames.build(comp.spec["test"]["frames"], comp.params)
    hi, lo = [0], [0]
    for word in vectors["tx"]:
        for i in range(32):
            positive = word >> i & 1
            hi.extend([positive] * (period // 2) + [0] * (period // 2))
            lo.extend([1 - positive] * (period // 2) + [0] * (period // 2))
        hi.extend([0] * (4 * period))
        lo.extend([0] * (4 * period))
    cap = {"HI": hi, "LO": lo}
    decode = {"oracle": "factory_arinc429", "hi": "HI", "lo": "LO", "check": "arinc429", "expect_list": vectors["messages"]}
    got, expected = bench.run_oracle(decode, cap, comp.params)
    assert got == expected
    hi[1] = lo[1] = 1
    with pytest.raises(AssertionError, match="driven together"):
        bench.run_oracle(decode, cap, comp.params)


def test_spdif_channel_status_block():
    comp = weavec.load(PROTOCOLS / "spdif.yaml")
    vectors = frames.build(comp.spec["test"]["frames"], comp.params)
    preambles, payloads = zip(*vectors["messages"])
    assert [i for i, p in enumerate(preambles) if p == "B"] == [0, 384]
    assert preambles[1::2] == ("W",) * 193
    assert all(payload.bit_count() % 2 == 0 for payload in payloads)



def test_spdif_sigrok_acquires_from_first_edge():
    capture = {"SPDIF": [0] * 1000 + [1] * 20 + [0] * 10}
    assert bench.spdif_acquisition_capture(capture, "SPDIF") == {
        "SPDIF": [0] + [1] * 20 + [0] * 10}
