# SPDX-License-Identifier: Apache-2.0
"""Config map (isa/weave_cfg.yaml -> isa/weave_cfg.py) sanity tests."""
import copy
import pathlib
import random
import subprocess
import sys

import pytest
import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "isa"))
sys.path.insert(0, str(ROOT / "tools"))
import gen_cfg  # noqa: E402
import weave_cfg as C  # noqa: E402


def test_generated_up_to_date():
    r = subprocess.run([sys.executable, str(ROOT / "tools" / "gen_cfg.py"), "--check"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


@pytest.mark.parametrize("block", ["kit", "pool", "fi2", "xpool", "router"])
def test_pack_unpack_roundtrip(block):
    rng = random.Random(block)
    for _ in range(20):
        vals = {}
        for name, (lo, w, arr) in C.BLOCKS[block]["fields"].items():
            vals[name] = [rng.randrange(1 << arr[1]) for _ in range(arr[0])] if arr else rng.randrange(1 << w)
        data = C.pack(block, **vals)
        assert len(data) == C.BLOCKS[block]["nbytes"]
        assert C.unpack(block, data) == vals


def test_known_positions():
    # values the hand-written RTL / tests used before the map existed
    assert C.field("kit", "misc")[:2] == (129, 8)
    assert C.field("kit", "route_a") == (81, 48, (16, 3))
    assert C.field("pool", "crc_o")[:2] == (446, 2)
    assert C.BLOCKS["kit"]["nbytes"] == 26 and C.BLOCKS["pool"]["nbytes"] == 59
    assert C.KIT_PAGES == [0x100, 0x200, 0x300, 0x400]
    assert C.REGS["kit"][("tx_push", "w")] == (0x1D, 1)
    assert C.pack("kit", route_a_2=5) == C.pack("kit", route_a=[0, 0, 5])


def test_mux_reach_formula():
    for m in range(16):
        for s, name in enumerate(C.mux_reach(m)):
            assert C.mux_sel(m, name) == s and C.KIT_CAND[(3 * m + s) % 16] == name
    with pytest.raises(ValueError):
        C.mux_sel(0, 15)            # smx0 reaches 0..7 only


def test_pack_rejects_bad_input():
    with pytest.raises(KeyError):
        C.pack("kit", nope=1)
    with pytest.raises(ValueError):
        C.pack("kit", bcn=64)
    with pytest.raises(ValueError):
        C.pack("kit", route_a_16=1)


def test_validate_catches_overlap():
    d = yaml.safe_load((ROOT / "isa" / "weave_cfg.yaml").read_text(encoding="utf-8"))
    bad = copy.deepcopy(d)
    bad["kit"]["fields"][1]["lsb"] -= 1           # phase overlaps div
    with pytest.raises(SystemExit, match="overlaps"):
        gen_cfg.validate(bad)
    bad = copy.deepcopy(d)
    bad["kit"]["regs"][0]["addr"] = 0x05          # write reg inside config bytes
    with pytest.raises(SystemExit):
        gen_cfg.validate(bad)
