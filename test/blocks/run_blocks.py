# SPDX-License-Identifier: Apache-2.0
# Build and run the block unit tests: python run_blocks.py [block ...]
import os
import sys
from pathlib import Path

from cocotb_tools.runner import get_runner

HERE = Path(__file__).resolve().parent
SRC = HERE.parent.parent / "src"
BLOCKS = ["blk_crc", "blk_nrzi", "blk_stuff", "blk_biphase", "blk_pulse", "blk_lut", "blk_fault", "blk_pattern"]

fails = []
for blk in sys.argv[1:] or BLOCKS:
    runner = get_runner(os.environ.get("SIM", "icarus"))
    runner.build(sources=[SRC / f"{blk}.v", SRC / "cfg_store.v"], hdl_toplevel=blk,
                 build_dir=HERE / "sim_build" / blk, defines={"SIM": 1}, always=True, waves=False,
                 timescale=("1ns", "1ps"))
    res = runner.test(hdl_toplevel=blk, test_module="test_blk", testcase=[f"test_{blk}"],
                      test_dir=HERE, build_dir=HERE / "sim_build" / blk)
    import xml.etree.ElementTree as ET
    if ET.parse(res).getroot().findall(".//failure"):
        fails.append(blk)
print("FAILED:" if fails else "ALL PASS", " ".join(fails))
sys.exit(1 if fails else 0)
