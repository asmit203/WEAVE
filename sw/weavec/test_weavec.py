# SPDX-License-Identifier: Apache-2.0
"""weavec: compile every protocol + static-check unit tests."""
import copy
import hashlib
import json
import pathlib
import sys

import pytest
import yaml

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sw" / "weavec"))
import weavec as W  # noqa: E402
from weavec import C, WeavecError  # noqa: E402

PROTOS = sorted((ROOT / "protocols").glob("*.yaml"))
UNFAULTED_IMAGES = json.loads(pathlib.Path(__file__).with_name("unfaulted_images.json").read_text(encoding="utf-8"))


@pytest.mark.parametrize("name", UNFAULTED_IMAGES)
def test_unfaulted_image_matches_pre_campaign_compiler(name):
    # Captured with the compiler and protocol YAMLs at 1b74a01 before adding profiles.
    image = json.dumps(W.load(ROOT / "protocols" / f"{name}.yaml").image, separators=(",", ":")).encode()
    assert hashlib.sha256(image).hexdigest() == UNFAULTED_IMAGES[name]


@pytest.mark.parametrize("path", PROTOS, ids=[p.stem for p in PROTOS])
def test_protocol_compiles(path):
    c = W.load(path)
    assert c.image[-2]["addr"] == C.PAGES["seq"] and c.image[-1]["addr"] == C.PAGES["global"] + 3  # run, then gctl
    assert sum(s["op"] == "reset" for s in c.image) == 1
    W.to_c_header(c)
    W.to_json(c)


def uart():
    return yaml.safe_load((ROOT / "protocols" / "uart.yaml").read_text(encoding="utf-8"))


@pytest.mark.parametrize("profile, block, seed_addr", [("parity_flip", "pool", 0x3F), ("stop_flip", "fi2", 0x67)])
def test_fault_config_and_seed_survive_image_reset(profile, block, seed_addr):
    spec = uart()
    next(p for p in spec["fault_profiles"] if p["name"] == profile)["rand"] = {"mask": 0x10, "seed": "period * 2"}
    comp = W.compile_protocol(spec, {"period": 40}, fault=profile)
    base = 0 if block == "pool" else 0x60
    prefix = "fi_" if block == "pool" else ""
    data = int.from_bytes(comp.blobs["pool"][base:], "little")
    for field, value in {"en": 1, "rand": 1, "rmask": 0x10, "seed": 80, "mag": 1}.items():
        lsb, width, *_ = C.BLOCKS[block]["fields"][prefix + field]
        assert data >> lsb & ((1 << width) - 1) == value
    reset = comp.image.index({"op": "reset"})
    assert comp.image[reset + 1] == {"op": "write", "addr": C.PAGES["pool"] + seed_addr,
                                    "data": [comp.blobs["pool"][seed_addr]]}
    control = W.compile_protocol(spec, {"period": 40}, fault=profile, control=True)
    assert control.blobs == comp.blobs
    assert len(control.image) == len(comp.image)
    differs = [(injected, clean) for injected, clean in zip(comp.image, control.image) if injected != clean]
    assert len(differs) == 2
    assert all(injected["addr"] == clean["addr"] == C.PAGES["seq"] + C.REGS["seq"][("imem_a", "w")][0]
               and injected["data"][:2] == clean["data"][:2] for injected, clean in differs)


def compile_mod(fn):
    s = uart()
    fn(s)
    return W.compile_protocol(s)


def test_fault_line_uses_reachable_output_for_spi_mosi():
    path = ROOT / "protocols" / "spi.yaml"
    plain = W.load(path)
    faulted = W.load(path, fault="mosi_bit_flip")
    control = W.load(path, fault="mosi_bit_flip", control=True)
    assert faulted.pins == control.pins
    assert faulted.blobs["router"] == control.blobs["router"]
    index = plain.pins["MOSI"]["index"]
    assert C.unpack("router", plain.blobs["router"])["osel"][index] == 1
    assert C.unpack("router", faulted.blobs["router"])["osel"][index] == 2
    tx = C.unpack("kit", faulted.blobs["kit"][0])
    assert C.KIT_CAND_RTL[(3 * 12 + tx["route_a"][12]) % 16] == "p_line"


def test_uart_image_contents():
    c = W.compile_protocol(uart())
    tx, rx = c.lanes["tx"], c.lanes["rx"]
    assert (tx["kit"], tx["thread"], rx["kit"]) == (0, 0, 1)
    assert rx.get("thread") is None                               # edge frame: no RX program
    kit0 = C.unpack("kit", c.blobs["kit"][0])
    assert kit0["div"] == 20 * 256 and kit0["bcn"] == 10
    assert C.KIT_CAND_RTL[(3 * 12 + kit0["route_a"][12]) % 16] == "sout[0]"   # alias sout -> sout_b
    r = C.unpack("router", c.blobs["router"])
    assert r["osel"][0] == 2 and r["omode"][0] == 1             # uo0 <- kit 0 lane_out2, push-pull
    assert r["isel"][4] == 0                                      # kit 1 lane_in0 <- ui0
    halt = c.image[-2]["data"][0]
    assert halt == 0x3E                                           # thread 0 runs
    assert C.unpack("kit", c.blobs["kit"][1])["misc"] >> C.BLOCKS["kit"]["bits_of"]["misc"]["edge_frame"] & 1


def test_override_and_expressions():
    c = W.compile_protocol(uart(), {"period": 48})
    rx = C.unpack("kit", c.blobs["kit"][1])
    assert rx["bcn"] == 10 and rx["phase"] == 24 + 2 + 1          # start bit sampled
    c = W.compile_protocol(uart(), {"period": 8, "rx_period_offset_pct": -3})
    tx, rx = (C.unpack("kit", blob) for blob in c.blobs["kit"][:2])
    assert tx["div"] == 8 * 256 and rx["div"] == 8 * 256 * 97 // 100
    assert rx["bcn"] == 10 and rx["phase"] == 4 + 2 + 1
    c = W.compile_protocol(uart(), {"period": 8, "lat": 5})
    rx = C.unpack("kit", c.blobs["kit"][1])
    assert rx["bcn"] == 9 and rx["phase"] == 5 + 1 - 4            # start bit skipped
    with pytest.raises(WeavecError, match="check failed: RX needs"):
        W.compile_protocol(uart(), {"period": 6})
    with pytest.raises(WeavecError, match="not a param"):
        W.compile_protocol(uart(), {"nope": 1})
    with pytest.raises(WeavecError, match="unknown name"):
        W.evaluate("foo + 1", {}, "x")
    with pytest.raises(WeavecError, match="unsupported"):
        W.evaluate("__import__('os')", {}, "x")


@pytest.mark.parametrize("mod, msg", [
    (lambda s: s["lanes"]["tx"]["mux"].update(lane_out2="lane_in0"), None),            # reachable: ok
    (lambda s: s["lanes"]["tx"]["mux"].update(lane_out2="sbit"), "cannot reach"),
    (lambda s: s["lanes"]["tx"]["mux"].update(nope="sout"), "unknown mux role"),
    (lambda s: s["lanes"]["tx"]["config"].update(div=256), "< 512"),
    (lambda s: s["lanes"]["tx"]["config"].update(bcn=64), "does not fit"),
    (lambda s: s["lanes"]["tx"]["config"].update(route_a=0), "use the mux"),
    (lambda s: s["lanes"]["tx"].update(misc=["warp"]), "unknown bit"),
    (lambda s: (s["lanes"]["tx"].update(kit=0), s["lanes"]["rx"].update(kit=0)), "already used"),
    (lambda s: s["lanes"]["rx"]["config"].update(phase="period"), "phase"),
    (lambda s: s["lanes"]["tx"].update(thread=6), "out of range"),
    (lambda s: s["lanes"]["rx"]["pins"].update(X={"dir": "out", "pin": "uo0"}), "already driven"),
    (lambda s: s["lanes"]["rx"]["pins"].update(X={"dir": "in", "pin": "ui1", "to": "lane_in0"}), "already fed"),
    (lambda s: s["lanes"]["tx"]["pins"]["TXD"].update(mode="open_drain"), "uio pin"),
    (lambda s: s["lanes"]["tx"]["pins"]["TXD"].update(pin="uo6"), "not an output pin"),
    (lambda s: s["lanes"]["rx"]["pins"]["RXD"].update(pin="ui7"), "host port"),
    (lambda s: s["lanes"]["tx"].update(program="jmp nowhere"), "program"),
    (lambda s: s["lanes"]["tx"].update(program=".org 300\n halt"), "thread window"),
    (lambda s: s.update(pool={"st": {"lane": "rx", "rx": 1, "n": 5}, "bp": {"lane": "rx", "rx": 1}}),
     "stuffer \\+ biphase"),
    (lambda s: s.update(pool={"st": {"lane": "nope"}}), "not a lane"),
    (lambda s: s.update(pool={"crc": {"lane": "tx", "bogus": 1}}), "not a crc field"),
    (lambda s: s.update(pool={"pc": {"lane": "tx"}, "lt": {"lane": "tx", "rx": 1}}), "no RX direction"),
    (lambda s: s.update(irq=["seq", "nope"]), "not 'seq' or a lane"),
    (lambda s: s.update(slots=[1, 1, 1, 1, 6, 6, 7, 7]), "has no slot"),
    (lambda s: s.update(lanes={f"l{i}": {} for i in range(5)}), "kits"),
    (lambda s: s.update(colour="red"), "unknown key"),
])
def test_static_checks(mod, msg):
    if msg is None:
        compile_mod(mod)
        return
    with pytest.raises(WeavecError, match=msg):
        compile_mod(mod)


def test_pool_chain_packing():
    def mod(s):
        s["pool"] = {"crc": {"lane": "rx", "rx": 1, "w": 16, "poly": 0x1021, "init": 0xFFFF},
                     "st": {"lane": "rx", "rx": 1, "n": 5, "any": 1}}
    c = compile_mod(mod)
    p = C.unpack("pool", c.blobs["pool"][:C.BLOCKS["pool"]["nbytes"]])
    assert (p["crc_o"], p["crc_en"], p["crc_rx"], p["crc_w"], p["crc_poly"]) == (1, 1, 1, 16, 0x1021)
    assert (p["st_o"], p["st_en"], p["st_rx"], p["st_n"], p["st_any"]) == (1, 1, 1, 5, 1)


def test_warning_unsourced_output():
    s = uart()
    del s["lanes"]["tx"]["mux"]["lane_out2"]
    c = W.compile_protocol(copy.deepcopy(s))
    assert any("no mux source" in w for w in c.warnings)


def test_cli(tmp_path, capsys):
    assert W.main(["uart", "-o", str(tmp_path)]) == 0
    assert (tmp_path / "uart.json").exists() and (tmp_path / "uart.h").exists()
    assert W.main(["uart", "-D", "period=4"]) == 1                   # check: RX needs >= 8
