#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""weavec: WEAVE protocol compiler (v1).

protocols/<name>.yaml -> a host write image (every config block, the
sequencer programs, thread bindings, global control), plus static checks.
All field positions, pages and register addresses come from the generated
config map (isa/weave_cfg.py <- isa/weave_cfg.yaml); instruction encodings
from the assembler (isa/weave_isa.yaml).

Protocol YAML (v1):

  name: uart                      # file stem
  title: UART 8N1
  family: async
  params: {period: 16}            # integers; -D name=value overrides; usable in
                                  # every expression and as .define in programs
  checks:                         # protocol limits on the params, checked first
    - {expr: "period >= 20", msg: "RX needs >= 20 cycles per bit"}
  lanes:                          # one kit per lane
    tx:
      kit: 0                      # optional: first free kit
      thread: 0                   # optional: first free thread
      config: {div: period*256, bcn: 10}     # kit fields (isa/weave_cfg.yaml kit)
      misc: [tmr_on, bc_smx14]    # kit misc bits by name
      mux: {lane_out2: sout, bc_inc: tick}   # source mux role -> candidate (bank A)
      mux_b: {...}                # optional bank B (SYS BANK 1)
      pins:
        TXD: {dir: out, pin: uo0, from: lane_out2, mode: push_pull}
        RXD: {dir: in,  pin: ui0, to: lane_in0, invert: false, filter: false}
      program: |2                 # sequencer assembly (|2: labels may sit left), run by this lane's thread
        ...
  pool:                           # optional line-coder pool units
    crc: {lane: tx, rx: false, w: 15, poly: 0x4599}   # unit fields without the prefix
    st:  {lane: tx, rx: false, n: 5, any: 1}
  irq: [seq]                      # gctl IRQ enables: seq, or lane names
  slots: [0, 1, 2, 3, 4, 5, 6, 7] # optional slot table (default reset table)
  test: {...}                     # free-form, read by the generic cocotb test

Image: list of steps, {"op": "write", "addr", "data"} or {"op": "reset"} (pulse
rst_n: config has no reset, so the second reset clears counters/FIFOs started
on the random power-up config and keeps the config), applied in order.
"""
import argparse
import ast
import json
import operator
import pathlib
import re
import sys

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "isa"))
sys.path.insert(0, str(ROOT / "sw" / "asm"))
import weave_cfg as C  # noqa: E402
from weave_asm import AsmError, Assembler  # noqa: E402

CLK_HZ = 60_000_000
OMODES = {"off": 0, "push_pull": 1, "open_drain": 2, "push_pull_inv": 3}
# pool chain units: yaml key -> (owner field, enable field or None, rx field or None)
POOL_UNITS = {
    "crc": ("crc_o", "crc_en", "crc_rx"),
    "st": ("st_o", "st_en", "st_rx"),
    "nz": ("nz_o", "nz_en", "nz_rx"),
    "bp": ("bp_o", "bp_en", "bp_rx"),
    "pc": ("pc_o", "pc_tx", None),         # enable: pc_tx (TX chain) or pc_rxc (RX classify)
    "fi": ("fi_o", "fi_en", None),
    "lt": ("lt_o", None, None),
}
# pool field prefix per unit (unit fields are written without it)
POOL_PREFIX = {"crc": "crc_", "st": "st_", "nz": "nz_", "bp": "bp_", "pc": "pc_", "fi": "fi_", "lt": "lut_"}
FAULT_TYPES = ("flip", "glitch", "skew", "stretch", "shorten", "nostuff", "drop", "dup")
FAULT_LINE_TYPES = {"flip", "glitch", "skew", "drop"}
FAULT_DONE_CODE = 0xF1


class WeavecError(Exception):
    pass


# ------------------------------------------------------------------ pins
def out_pin(name):
    """Output pin index 0..13 = uo[5:0], uio[7:0]."""
    n = name.lower()
    if n.startswith("uo") and n[2:].isdigit() and int(n[2:]) < 6:
        return int(n[2:])
    if n.startswith("uio") and n[3:].isdigit() and int(n[3:]) < 8:
        return 6 + int(n[3:])
    raise WeavecError(f"'{name}' is not an output pin (uo0-uo5, uio0-uio7)")


def in_pin(name):
    """Input pin index 0..12 = ui[4:0], uio[7:0]."""
    n = name.lower()
    if n.startswith("ui") and not n.startswith("uio") and n[2:].isdigit() and int(n[2:]) < 5:
        return int(n[2:])
    if n.startswith("uio") and n[3:].isdigit() and int(n[3:]) < 8:
        return 5 + int(n[3:])
    raise WeavecError(f"'{name}' is not an input pin (ui0-ui4, uio0-uio7; ui5-ui7 are the host port)")


# ------------------------------------------------------------------ expressions
_OPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
        ast.FloorDiv: operator.floordiv, ast.Mod: operator.mod, ast.LShift: operator.lshift,
        ast.RShift: operator.rshift, ast.BitOr: operator.or_, ast.BitAnd: operator.and_,
        ast.BitXor: operator.xor, ast.Pow: operator.pow, ast.Div: operator.floordiv}

_CMPS = {ast.Lt: operator.lt, ast.LtE: operator.le, ast.Gt: operator.gt, ast.GtE: operator.ge,
         ast.Eq: operator.eq, ast.NotEq: operator.ne}


def evaluate(expr, names, where):
    """Integer expression over params: + - * / (floor) // % << >> | & ^ **, unary - ~,
    comparisons, `a if cond else b`, min(), max()."""
    if isinstance(expr, bool):
        return int(expr)
    if isinstance(expr, int):
        return expr
    if not isinstance(expr, str):
        raise WeavecError(f"{where}: expected an integer or expression, got {expr!r}")

    def ev(n):
        if isinstance(n, ast.Expression):
            return ev(n.body)
        if isinstance(n, ast.Constant) and isinstance(n.value, int):
            return n.value
        if isinstance(n, ast.Name):
            if n.id not in names:
                raise WeavecError(f"{where}: unknown name '{n.id}'")
            return names[n.id]
        if isinstance(n, ast.BinOp) and type(n.op) in _OPS:
            return _OPS[type(n.op)](ev(n.left), ev(n.right))
        if isinstance(n, ast.IfExp):
            return ev(n.body) if ev(n.test) else ev(n.orelse)
        if isinstance(n, ast.Compare) and len(n.ops) == 1 and type(n.ops[0]) in _CMPS:
            return int(_CMPS[type(n.ops[0])](ev(n.left), ev(n.comparators[0])))
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in ("min", "max") \
                and n.args and not n.keywords:
            return (min if n.func.id == "min" else max)(ev(x) for x in n.args)
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, (ast.USub, ast.Invert)):
            v = ev(n.operand)
            return -v if isinstance(n.op, ast.USub) else ~v
        raise WeavecError(f"{where}: unsupported expression '{expr}'")
    try:
        return ev(ast.parse(expr, mode="eval"))
    except SyntaxError as e:
        raise WeavecError(f"{where}: bad expression '{expr}': {e.msg}") from None


def evaluate_any(v, names, where):
    """evaluate(), element-wise over lists (array fields) and dicts (named bits)."""
    if isinstance(v, list):
        return [evaluate(x, names, f"{where}[{i}]") for i, x in enumerate(v)]
    if isinstance(v, dict):
        return {k: evaluate(x, names, f"{where}.{k}") for k, x in v.items()}
    return evaluate(v, names, where)


# ------------------------------------------------------------------ compiler
class Compiled:
    def __init__(self):
        self.image = []          # steps
        self.lanes = {}          # name -> {kit, thread, base, words, ...}
        self.pins = {}           # signal name -> pin info
        self.params = {}
        self.warnings = []
        self.report = []
        self.blobs = {}          # block page -> config bytes
        self.spec = {}

    def write(self, addr, data):
        self.image.append({"op": "write", "addr": addr, "data": list(data)})


def _check_keys(d, allowed, where):
    bad = set(d) - set(allowed)
    if bad:
        raise WeavecError(f"{where}: unknown key(s) {sorted(bad)}; allowed {sorted(allowed)}")


def fault_profiles(spec):
    profiles = spec.get("fault_profiles", [])
    if not isinstance(profiles, list):
        raise WeavecError("fault_profiles: expected a list")
    named = {}
    for profile in profiles:
        name = profile.get("name") if isinstance(profile, dict) else None
        if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", name):
            raise WeavecError("fault_profiles: each profile needs a name with letters, digits, _ or -")
        if name in named:
            raise WeavecError(f"fault_profiles: duplicate name '{name}'")
        named[name] = profile
    return named


def _test_overlay(test, overrides):
    return {**test, **{key: {**test[key], **value}
                       if isinstance(value, dict) and isinstance(test.get(key), dict) else value
                       for key, value in overrides.items()}}


def _select_fault(spec, name):
    profile = fault_profiles(spec).get(name)
    where = f"fault_profiles.{name}"
    if profile is None:
        raise WeavecError(f"{where}: unknown profile")
    _check_keys(profile, {"name", "type", "lane", "pos", "mag", "len", "repeat", "rand", "idle",
                          "injector", "fire_at", "done_at", "params", "test", "expect", "manual_shift"}, where)
    expect = profile.get("expect")
    if not isinstance(expect, dict) or not (set(expect) & {"receive", "decode", "device_expect"}):
        raise WeavecError(f"{where}.expect: requires a receive, decode or device_expect reaction")
    _check_keys(expect, {"receive", "decode", "device_expect", "sigrok", "fi_done"}, f"{where}.expect")
    if "fi_done" in expect and (expect["fi_done"] is not True or not profile.get("done_at")):
        raise WeavecError(f"{where}: fi_done requires true and a done_at label")
    for key in ("params", "test"):
        if key in profile and not isinstance(profile[key], dict):
            raise WeavecError(f"{where}.{key}: expected a mapping")
    # Signal capture, stimulus and decoder identity must be identical in the control.
    base = _test_overlay(spec.get("test") or {}, profile.get("test", {}))
    for key, fields in (("receive", {"expect", "expect_list", "min_invalid", "max_invalid"}),
                        ("decode", {"expect_list", "reject"})):
        if key in expect:
            if not base.get(key) or not isinstance(expect[key], dict) or not expect[key]:
                raise WeavecError(f"{where}.expect.{key}: requires a mapping and an existing test.{key}")
            _check_keys(expect[key], fields, f"{where}.expect.{key}")
    if "reject" in (expect.get("decode") or {}):
        pattern = expect["decode"]["reject"]
        if not isinstance(pattern, str) or not pattern:
            raise WeavecError(f"{where}.expect.decode.reject: expected a nonempty regex")
        try:
            re.compile(pattern)
        except re.error as error:
            raise WeavecError(f"{where}.expect.decode.reject: {error}") from None
    if "device_expect" in expect and not base.get("device"):
        raise WeavecError(f"{where}.expect.device_expect: requires test.device")
    return profile, base


def _insert_fault_actions(program, label, instructions, where):
    if not isinstance(label, str) or not re.fullmatch(r"[A-Za-z_]\w*", label):
        raise WeavecError(f"{where}: expected a program label")
    lines = program.splitlines()
    for i, line in enumerate(lines):
        code = re.split(r"[;#]", line, maxsplit=1)[0]
        match = re.match(r"\s*(?:[A-Za-z_]\w*\s*:\s*)*?" + re.escape(label) + r"\s*:(?!:)", code)
        if match:
            lines[i:i + 1] = [line[:match.end()], *instructions, line[match.end():]]
            return "\n".join(lines) + "\n"
    raise WeavecError(f"{where}: label '{label}' not found in the owning lane")


def _fault_config(profile, lanes, params):
    where = f"fault_profiles.{profile['name']}"
    kind, lane = profile.get("type"), profile.get("lane")
    injector = profile.get("injector", "fi")
    if kind not in FAULT_TYPES or injector not in ("fi", "fi2"):
        raise WeavecError(f"{where}: expected type {', '.join(FAULT_TYPES)} and injector fi or fi2")
    if not isinstance(lane, str) or lane not in lanes or not lanes[lane].get("program"):
        raise WeavecError(f"{where}.lane: must name a lane with a sequencer program")
    if not any(pin.get("dir") == "out" for pin in lanes[lane].get("pins", {}).values()):
        raise WeavecError(f"{where}.lane: lane {lane} has no output pins")
    random = profile.get("rand")
    if "rand" in profile and (not isinstance(random, dict) or set(random) != {"mask", "seed"}):
        raise WeavecError(f"{where}.rand: expected mask and seed")
    values = {"type": FAULT_TYPES.index(kind), "rand": int(random is not None), "byp": 0}
    for key, value, limit in (("pos", profile.get("pos", 0), 255), ("mag", profile.get("mag", 1), 255),
                              ("len", profile.get("len", 1), 255), ("rep", profile.get("repeat", 0), 15),
                              ("idle", profile.get("idle", 1), 1),
                              ("rmask", (random or {}).get("mask", 0), 255),
                              ("seed", (random or {}).get("seed", 0), 65535)):
        v = evaluate(value, params, f"{where}.{key}")
        if key == "mag" and kind == "skew" and -8 <= v < 0:
            v &= 15
        if not 0 <= v <= limit:
            raise WeavecError(f"{where}.{key}: expected 0..{limit}, got {v}")
        values[key] = v
    return injector, lane, values


def _fault_lane(profile, lane, pool, control):
    where = f"fault_profiles.{profile['name']}"
    kind = profile["type"]
    misc = lane.get("misc") or []
    if profile.get("manual_shift"):
        if "pc" in pool or "seq_pins" not in misc:
            raise WeavecError(f"{where}.manual_shift: requires seq_pins and a free pulse codec")
        # The fault injector asserts pool TX pacing even for an otherwise software-
        # shifted kit. Select RX pacing from a pulse classifier that emits no valid
        # symbols (min > max), retaining explicit sh_load_tx and sh_step actions.
        lane = {**lane, "config": {**(lane.get("config") or {}), "rxdir": 1}}
    elif "tx_shift_tick" in misc and lane.get("mux", {}).get("bc_inc") == "tick" and not any(
            unit.get("lane") == profile["lane"] and not unit.get("rx") for unit in pool.values()):
        # Pool adv replaces the raw timer as the TX count source. The muxed tick
        # is registered a cycle later, so keeping it would count each bit twice.
        lane = {**lane, "misc": [flag for flag in misc if flag != "bc_smx14"]}
    if kind in FAULT_LINE_TYPES:
        if "seq_pins" in lane.get("misc", ()):
            raise WeavecError(f"{where}: seq_pins bypasses the pool line; use a timer fault")
        mux = dict(lane.get("mux") or {})
        mux_b = dict(lane.get("mux_b") or {})
        pins = dict(lane["pins"])
        out_roles = {pin.get("from", "lane_out0") for pin in pins.values() if pin.get("dir") == "out"}
        line_sources = {"sout", "sout_b", "pool_line", "pool_line_b"}
        routed = {role for role in out_roles if mux.get(role) in line_sources or mux_b.get(role) in line_sources}
        if not routed:
            raise WeavecError(f"{where}: no output driven by sout or pool_line")
        # SMX11 cannot reach the pool line. Keep its pad and move its source
        # to a free SMX12/13, both of which can select the pool line alias.
        if "lane_out1" in routed:
            config = lane.get("config") or {}
            if "oe_all" not in misc and not (config.get("sync_mode") == 1 and config.get("sync_seq_oe")):
                raise WeavecError(f"{where}: moving lane_out1 requires oe_all or synchronous sequencer OE")
            if any(src.get("lane_out1") not in line_sources | {None} for src in (mux, mux_b)):
                raise WeavecError(f"{where}: lane_out1 has another source in its alternate mux")
            occupied_roles = out_roles | mux.keys() | mux_b.keys()
            role = next((r for r in ("lane_out2", "lane_out3") if r not in occupied_roles), None)
            if role is None:
                raise WeavecError(f"{where}: lane_out1 needs a free pool-line output (lane_out2 or lane_out3)")
            for src in (mux, mux_b):
                if "lane_out1" in src:
                    src[role] = src.pop("lane_out1")
            pins = {name: {**pin, "from": role} if pin.get("from") == "lane_out1" else pin for name, pin in pins.items()}
            routed.remove("lane_out1")
            routed.add(role)
        for src in (mux, mux_b):
            for role in routed:
                if src.get(role) in line_sources:
                    src[role] = "pool_line"
        lane = {**lane, "pins": pins, "mux": mux, **({"mux_b": mux_b} if mux_b else {})}
    actions = ["    nop", "    nop"] if control else ["    act fi_arm", "    act fi_fire"]
    program = _insert_fault_actions(lane["program"], profile.get("fire_at", "fault_fire"), actions,
                                    f"{where}.fire_at")
    if profile["expect"].get("fi_done"):
        skip = "__weavec_fi_done_skip"
        program = _insert_fault_actions(program, profile["done_at"],
                                        [f"    jnf fi_done, {skip}", f"    irq {FAULT_DONE_CODE}",
                                         "    clrf fi_done", f"{skip}:"], f"{where}.done_at")
    return {**lane, "program": program}


def compile_protocol(spec, overrides=None, fault=None, *, control=False):
    """Compile a parsed protocol dict. Raises WeavecError on any static-check failure."""
    out = Compiled()
    out.spec = spec
    _check_keys(spec, {"name", "title", "family", "doc", "params", "checks", "lanes", "pool", "irq",
                       "slots", "test", "roles", "speeds", "oracle", "faults", "extends", "fault_profiles"}, "protocol")
    if fault is not None:
        profile, test = _select_fault(spec, fault)
        overrides = {**profile.get("params", {}), **(overrides or {})}
        out.fault_expect = profile["expect"]
        out.fault_test = _test_overlay(test, out.fault_expect)
        out.spec = {**spec, "test": test if control else out.fault_test}
    params = {k: evaluate(v, {}, f"params.{k}") for k, v in (spec.get("params") or {}).items()}
    for k, v in (overrides or {}).items():
        if k not in params:
            raise WeavecError(f"-D {k}: not a param of this protocol ({sorted(params)})")
        params[k] = v
    out.params = params
    for i, chk in enumerate(spec.get("checks") or []):
        expr, msg = (chk, chk) if isinstance(chk, str) else (chk["expr"], chk.get("msg", chk["expr"]))
        if not evaluate(expr, params, f"checks[{i}]"):
            raise WeavecError(f"check failed: {msg} ({', '.join(f'{k}={v}' for k, v in params.items())})")
    lanes = spec.get("lanes") or {}
    if not lanes:
        raise WeavecError("protocol has no lanes")
    if len(lanes) > C.KITS:
        raise WeavecError(f"{len(lanes)} lanes, the chip has {C.KITS} kits")

    fi2_fields = {}
    if fault is not None:
        injector, owner, fi_fields = _fault_config(profile, lanes, params)
        if (spec.get("pool") or {}).get("fi"):
            raise WeavecError("fault profiles require the primary injector to be free in the base image")
        lanes = {**lanes, owner: _fault_lane(profile, lanes[owner], spec.get("pool") or {}, control)}
        mode = "unfaulted control" if control else "fault"
        out.report.append(f"{mode} {fault}: {injector} {profile['type']} on {owner}")
        if profile["type"] == "dup":
            out.warnings.append("dup pulses are not connected to the kit FIFO in this RTL")
        if profile["type"] == "nostuff" and injector == "fi2":
            out.warnings.append("fi2 stuff inhibit is not connected to the pool stuffer in this RTL")

    # ---- kit / thread allocation
    kits_used, threads_used = {}, {}
    for ln, l in lanes.items():
        _check_keys(l, {"kit", "thread", "config", "misc", "mux", "mux_b", "pins", "program", "doc"},
                    f"lanes.{ln}")
        for key, used, lim in (("kit", kits_used, C.KITS), ("thread", threads_used, C.THREADS)):
            if key in l:
                v = l[key]
                if not 0 <= v < lim:
                    raise WeavecError(f"lanes.{ln}.{key} = {v}: out of range 0..{lim - 1}")
                if v in used:
                    raise WeavecError(f"lanes.{ln}.{key} = {v}: already used by lane {used[v]}")
                used[v] = ln
    for ln, l in lanes.items():
        for key, used, lim in (("kit", kits_used, C.KITS), ("thread", threads_used, C.THREADS)):
            if key not in l and (key == "kit" or l.get("program")):
                v = next(i for i in range(lim) if i not in used)
                used[v] = ln
    lane_kit = {ln: k for k, ln in kits_used.items()}
    lane_thread = {ln: t for t, ln in threads_used.items()}

    # ---- kits
    kit_blobs = [C.pack("kit") for _ in range(C.KITS)]
    misc_bits = C.BLOCKS["kit"]["bits_of"]["misc"]
    roles = {r: i for i, r in enumerate(C.KIT_MUX_ROLES)}
    out_srcs = {}  # global lane_out index -> lane name (driven)
    for ln, l in lanes.items():
        k = lane_kit[ln]
        names = dict(params)
        f = {}
        for fn, v in (l.get("config") or {}).items():
            if fn in ("route_a", "route_b", "misc"):
                raise WeavecError(f"lanes.{ln}.config.{fn}: use the mux / mux_b / misc keys")
            if fn not in C.BLOCKS["kit"]["fields"]:
                raise WeavecError(f"lanes.{ln}.config.{fn}: not a kit field "
                                  f"({sorted(C.BLOCKS['kit']['fields'])})")
            f[fn] = lane_kit[v] if fn == "sync_peer" and isinstance(v, str) and v in lane_kit else \
                    evaluate_any(v, names, f"lanes.{ln}.config.{fn}")
        misc = {}
        for b in l.get("misc") or []:
            if b not in misc_bits:
                raise WeavecError(f"lanes.{ln}.misc: unknown bit '{b}' ({sorted(misc_bits)})")
            misc[b] = 1
        if misc:
            f["misc"] = misc
        for key, field in (("mux", "route_a"), ("mux_b", "route_b")):
            sels = [0] * 16
            for role, cand in (l.get(key) or {}).items():
                if role not in roles:
                    raise WeavecError(f"lanes.{ln}.{key}.{role}: unknown mux role ({C.KIT_MUX_ROLES})")
                if cand not in C.KIT_CAND:
                    raise WeavecError(f"lanes.{ln}.{key}.{role}: unknown candidate '{cand}' ({C.KIT_CAND})")
                m = roles[role]
                try:
                    sels[m], _ = C.mux_sel_any(m, cand)
                except ValueError:
                    raise WeavecError(f"lanes.{ln}.{key}.{role}: smx{m} cannot reach '{cand}'; "
                                      f"reachable: {C.mux_reach(m)}") from None
                if role.startswith("lane_out"):
                    out_srcs[4 * k + int(role[-1])] = ln
            if l.get(key):
                f[field] = sels
        try:
            kit_blobs[k] = C.pack("kit", **f)
        except (KeyError, ValueError) as e:
            raise WeavecError(f"lanes.{ln}.config: {e}") from None
        if misc.get("seq_pins"):
            for j in range(4):
                out_srcs[4 * k + j] = ln
        if f.get("sync_mode") == 1:
            if misc.get("seq_pins") or not misc.get("tmr_on"):
                raise WeavecError(f"lanes.{ln}: synchronous controller requires tmr_on and the pin mux")
            out_srcs[4 * k] = ln   # the frame controller owns lane_out0
        if f.get("sync_mode") == 3:
            if f.get("bps", 0) or not 4 <= f.get("bcn", 0) <= 32 or f.get("len") != f.get("bcn"):
                raise WeavecError(f"lanes.{ln}: synchronous target needs single-bit symbols and matching bcn/len (4-32)")
            out_srcs[4 * k + 1] = ln   # the target owns lane_out1 and its OE
            out.report.append(f"lane {ln}: kit {k}, externally clocked synchronous target")
        # timer
        if misc.get("tmr_on"):
            div = f.get("div", 0)
            scale = 4 if f.get("timer_scale4") else 1
            if div * scale < 512:
                raise WeavecError(f"lanes.{ln}: scaled timer div {div * scale} < 512 (2 clock cycles)")
            if f.get("phase", 0) * 256 >= div:
                raise WeavecError(f"lanes.{ln}: timer phase {f['phase']} >= period {div / 256:g} timer units")
            if f.get("sync_mode") == 1:
                clocks = div * scale / 128
                out.report.append(f"lane {ln}: kit {k}, SCK {clocks:g} clk/period = "
                                  f"{CLK_HZ / clocks / 1e6:.4g} MHz at {CLK_HZ / 1e6:g} MHz")
            else:
                clocks = div * scale / 256
                out.report.append(f"lane {ln}: kit {k}, timer {clocks:g} clk/tick = "
                                  f"{CLK_HZ / clocks / 1e6:.4g} MHz at {CLK_HZ / 1e6:g} MHz")
        out.lanes[ln] = {"kit": k, "thread": lane_thread.get(ln), "config": f}

    for ln, lane in out.lanes.items():
        cfg = lane["config"]
        mode = cfg.get("sync_mode", 0)
        if mode in (0, 3):
            continue
        peer = out.lanes.get(kits_used.get(cfg.get("sync_peer")), {}).get("config", {})
        if mode not in (1, 2) or peer.get("sync_mode") != 3 - mode or peer.get("sync_peer") != lane["kit"]:
            raise WeavecError(f"lanes.{ln}: synchronous TX and RX must select one another")
        beats = cfg.get("bcn", 0)
        if not 4 <= beats <= 32 or peer.get("bcn") != beats:
            raise WeavecError(f"lanes.{ln}: synchronous kits must use the same word length (4-32 beats)")
        if mode == 2 and not 1 <= cfg.get("sync_delay", 0) <= 12:
            raise WeavecError(f"lanes.{ln}: sync_delay must be 1-12 core cycles")
        if mode == 2 and cfg.get("bps", 0) > 2:
            raise WeavecError(f"lanes.{ln}: linked parallel RX has at most four input lanes")

    # ---- router + pins
    osel, omode = [0] * 14, [0] * 14
    isel, iinv, filt = [0] * 16, [0] * 16, [0] * 13
    pin_owner, lin_owner = {}, {}
    for ln, l in lanes.items():
        k = lane_kit[ln]
        for sig, p in (l.get("pins") or {}).items():
            where = f"lanes.{ln}.pins.{sig}"
            if sig in out.pins:
                raise WeavecError(f"{where}: signal name already used")
            d = p.get("dir")
            if d == "out":
                _check_keys(p, {"dir", "pin", "from", "mode", "doc"}, where)
                i = out_pin(p["pin"])
                if i in pin_owner:
                    raise WeavecError(f"{where}: pin {p['pin']} already driven by {pin_owner[i]}")
                pin_owner[i] = f"{ln}.{sig}"
                src = p.get("from", "lane_out0")
                if not (src.startswith("lane_out") and src[8:].isdigit() and int(src[8:]) < 4):
                    raise WeavecError(f"{where}.from: expected lane_out0..3")
                g = 4 * k + int(src[8:])
                mode = p.get("mode", "push_pull")
                if mode not in OMODES:
                    raise WeavecError(f"{where}.mode: one of {sorted(OMODES)}")
                if out.lanes[ln]["config"].get("sync_mode") == 3 and (i < 6 or src != "lane_out1" or mode != "push_pull"):
                    raise WeavecError(f"{where}: synchronous target output needs lane_out1 on a push-pull uio pin")
                if mode == "open_drain" and i < 6:
                    raise WeavecError(f"{where}: open drain needs a uio pin (uo pins are output-only)")
                if g not in out_srcs:
                    out.warnings.append(f"{where}: {src} of kit {k} has no mux source (stays at smx default)")
                osel[i], omode[i] = g, OMODES[mode]
                out.pins[sig] = {"lane": ln, "dir": "out", "pin": p["pin"], "index": i, "mode": mode}
            elif d == "in":
                _check_keys(p, {"dir", "pin", "to", "invert", "filter", "doc"}, where)
                i = in_pin(p["pin"])
                dst = p.get("to", "lane_in0")
                if not (dst.startswith("lane_in") and dst[7:].isdigit() and int(dst[7:]) < 4):
                    raise WeavecError(f"{where}.to: expected lane_in0..3")
                g = 4 * k + int(dst[7:])
                if g in lin_owner:
                    raise WeavecError(f"{where}: {dst} of kit {k} already fed by {lin_owner[g]}")
                lin_owner[g] = f"{ln}.{sig}"
                isel[g], iinv[g] = i, int(bool(p.get("invert")))
                filt[i] |= int(bool(p.get("filter")))
                out.pins[sig] = {"lane": ln, "dir": "in", "pin": p["pin"], "index": i}
            else:
                raise WeavecError(f"{where}.dir: 'in' or 'out'")
    for ln, lane in out.lanes.items():
        cfg = lane["config"]
        if cfg.get("sync_mode") == 3 and any(4 * lane["kit"] + j not in lin_owner for j in range(3)):
            raise WeavecError(f"lanes.{ln}: synchronous target needs SCK, select, and input data on lane_in0-2")
        if cfg.get("sync_mode") == 2 and cfg.get("bps", 0):
            width = 1 << cfg["bps"]
            if any(4 * lane["kit"] + j not in lin_owner for j in range(width)):
                raise WeavecError(f"lanes.{ln}: linked parallel RX needs {width} inputs starting at lane_in0")
    in_pins = {isel[g] for g in lin_owner}
    for i in pin_owner:
        if i >= 6 and (i - 1) in in_pins and omode[i] != OMODES["open_drain"]:
            out.warnings.append(f"pin uio{i - 6} is both a push-pull output and an input")
    router = C.pack("router", osel=osel, omode=omode, isel=isel, iinv=iinv, filt=filt)

    # ---- pool
    pool_f = {}
    if fault is not None:
        if profile.get("manual_shift"):
            pool_f.update(pc_o=lane_kit[owner], pc_rxc=1, pc_min=1, pc_max=0)
        if injector == "fi":
            pool_f.update({f"fi_{key}": value for key, value in fi_fields.items()}, fi_en=1, fi_o=lane_kit[owner])
        else:
            fi2_fields = dict(fi_fields, en=1, owner=lane_kit[owner])
    chains = {}
    for unit, u in (spec.get("pool") or {}).items():
        if unit not in POOL_UNITS:
            raise WeavecError(f"pool.{unit}: unknown unit ({sorted(POOL_UNITS)})")
        u = dict(u)
        ln = u.pop("lane", None)
        if ln not in lanes:
            raise WeavecError(f"pool.{unit}.lane: '{ln}' is not a lane")
        rx = int(bool(u.pop("rx", False)))
        o_f, en_f, rx_f = POOL_UNITS[unit]
        if unit == "pc" and rx:
            en_f = "pc_rxc"
        pool_f[o_f] = lane_kit[ln]
        if en_f:
            pool_f[en_f] = 1
        if rx_f:
            pool_f[rx_f] = rx
        elif rx and unit != "pc":
            raise WeavecError(f"pool.{unit}: has no RX direction")
        chains.setdefault((ln, rx), []).append(unit)
        pre = POOL_PREFIX[unit]
        for fn, v in u.items():
            full = fn if fn.startswith(pre) else pre + fn
            if full not in C.BLOCKS["pool"]["fields"] or full in (o_f, en_f, rx_f):
                raise WeavecError(f"pool.{unit}.{fn}: not a {unit} field")
            pool_f[full] = evaluate_any(v, params, f"pool.{unit}.{fn}")
    for (ln, rx), units in chains.items():
        if "st" in units and "bp" in units:
            raise WeavecError(f"lane {ln} {'RX' if rx else 'TX'} chain: stuffer + biphase in one chain "
                              f"is not supported (D21)")
        out.report.append(f"lane {ln} pool {'RX' if rx else 'TX'} chain: {' -> '.join(units)}")
    try:
        pool = C.pack("pool", **pool_f)
    except (KeyError, ValueError) as e:
        raise WeavecError(f"pool: {e}") from None
    xpool = C.pack("xpool")

    # ---- programs
    imem, bases, binds = [], [0] * C.THREADS, 0
    cursor = 0
    for ln, l in lanes.items():
        src = l.get("program")
        if not src:
            continue
        t = lane_thread[ln]
        defs = "".join(f".define {k} {v}\n" for k, v in params.items())
        defs += f".define KIT {lane_kit[ln]}\n.define THREAD {t}\n"
        try:
            words, _ = Assembler().assemble(defs + src)
        except AsmError as e:
            raise WeavecError(f"lanes.{ln}.program: {e}") from None
        n = max(words) + 1 if words else 0
        if n > C.WINDOW_WORDS:
            raise WeavecError(f"lanes.{ln}.program: {n} words > thread window {C.WINDOW_WORDS}")
        if cursor + n > C.IMEM_WORDS:
            raise WeavecError(f"programs need {cursor + n} words > IMEM {C.IMEM_WORDS}")
        prog = [words.get(i, 0) for i in range(n)]
        bases[t] = cursor // 16
        binds |= lane_kit[ln] << (2 * t)
        imem.append((cursor, prog))
        out.lanes[ln].update(base=cursor, words=n)
        out.report.append(f"lane {ln}: thread {t}, IMEM {cursor:#05x}-{cursor + n - 1:#05x} ({n} words)")
        cursor += (n + 15) // 16 * 16
    run_mask = sum(1 << lane_thread[ln] for ln, l in lanes.items() if l.get("program"))

    # ---- global control
    gctl = 1 << C.GCTL["out_en"]
    for x in spec.get("irq") or []:
        if x == "seq":
            gctl |= 1 << C.GCTL["seq_irq"]
        elif x in lanes:
            gctl |= 1 << C.GCTL[f"kit_irq{lane_kit[x]}"]
        else:
            raise WeavecError(f"irq: '{x}' is not 'seq' or a lane")

    slots = spec.get("slots")
    if slots is not None:
        if len(slots) != 8 or not all(0 <= s <= 7 for s in slots):
            raise WeavecError("slots: 8 entries 0..7 (0-5 thread, 6 host, 7 idle)")
        for ln in lanes:
            t = lane_thread.get(ln)
            if t is not None and lanes[ln].get("program") and t not in slots:
                raise WeavecError(f"slots: thread {t} (lane {ln}) has no slot")

    # ---- image: config (no reset) -> reset -> sequencer -> IMEM -> run -> gctl
    P = C.PAGES
    for k in range(C.KITS):
        out.write(C.KIT_PAGES[k], kit_blobs[k])
    fi2 = C.pack("fi2", **fi2_fields)
    lut_a, lut_n = C.REGS["pool"][("lut", "w")]
    fi2_a, _ = C.REGS["pool"][("fi2", "w")]
    pool_page = pool + [0] * (lut_a - len(pool))          # fills 0x3B..0x3F (0x3F loads FI seed)
    pool_page += [0] * lut_n + fi2
    assert len(pool_page) == fi2_a + len(fi2)
    out.write(P["pool"], pool_page)
    out.write(P["xpool"], xpool)
    out.write(P["router"], router)
    out.blobs = {"kit": kit_blobs, "pool": pool_page, "xpool": xpool, "router": router}
    out.image.append({"op": "reset"})
    if fault is not None and fi_fields["rand"]:
        # Reset clears both LFSRs. Reload the seed before starting the threads.
        seed_addr = C.REGS["pool"][("fi_seed_load", "w")][0] if injector == "fi" else fi2_a + len(fi2) - 1
        out.write(P["pool"] + seed_addr, [pool_page[seed_addr]])
    seq = P["seq"]
    R = C.REGS["seq"]
    if slots is not None:
        tbl = sum(s << (3 * i) for i, s in enumerate(slots))
        out.write(seq + R[("tbl", "rw")][0], list(tbl.to_bytes(3, "little")))
        out.write(seq + R[("commit", "w")][0], [1])
    out.write(seq + R[("kit", "rw")][0], list(binds.to_bytes(2, "little")))
    out.write(seq + R[("base", "w")][0], bases)
    ia = seq + R[("imem_a", "w")][0]
    for a0, prog in imem:
        for i, w in enumerate(prog):
            a = a0 + i
            out.write(ia, [a & 0xFF, a >> 8, w & 0xFF, w >> 8])
    # threads run first, so programs set their idle pin levels (SETP, sh_load)
    # before gctl turns the outputs on: no bus glitch at start-up
    out.write(seq + R[("halt", "rw")][0], [(~run_mask) & ((1 << C.THREADS) - 1)])
    out.write(P["global"] + C.REGS["global"][("gctl", "rw")][0], [gctl])
    return out


def read_spec(path):
    path = pathlib.Path(path)
    try:
        spec = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as e:
        raise WeavecError(f"YAML: {e}") from None
    if spec.get("name") != path.stem:
        raise WeavecError(f"{path.name}: name '{spec.get('name')}' must match the file stem")
    return resolve_extends(spec, path.parent)


def load(path, overrides=None, fault=None, *, control=False):
    return compile_protocol(read_spec(path), overrides, fault, control=control)


def resolve_extends(spec, folder, depth=0):
    """`extends: <protocol>` resolves relative to the YAML that declares it.
    The extended protocol supplies its params
    (overridden by ours), checks (plus ours) and lanes (each lane key merged, ours
    win; `pins` replaced as a whole). `test`, `pool`, `slots`, `irq` come only
    from this file."""
    base_name = spec.get("extends")
    if not base_name:
        return spec
    if depth > 4:
        raise WeavecError("extends: chain too deep")
    base_path = pathlib.Path(folder) / f"{base_name}.yaml"
    try:
        base = yaml.safe_load(base_path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as e:
        raise WeavecError(f"extends: {e}") from None
    base = resolve_extends(base, base_path.parent, depth + 1)
    out = {k: v for k, v in spec.items() if k != "extends"}
    out["params"] = {**(base.get("params") or {}), **(spec.get("params") or {})}
    out["checks"] = list(base.get("checks") or []) + list(spec.get("checks") or [])
    lanes = {ln: dict(l) for ln, l in (base.get("lanes") or {}).items()}
    for ln, l in (spec.get("lanes") or {}).items():
        if l is None:
            lanes.pop(ln, None)
            continue
        merged = lanes.setdefault(ln, {})
        for k, v in l.items():
            merged[k] = {**merged[k], **v} if k == "config" and isinstance(merged.get(k), dict) else v
    out["lanes"] = lanes
    out.setdefault("family", base.get("family"))
    return out


# ------------------------------------------------------------------ outputs
def to_json(c):
    return json.dumps({"name": c.spec["name"], "params": c.params, "lanes": c.lanes, "pins": c.pins,
                       "image": c.image}, indent=1) + "\n"


def to_c_header(c):
    n = c.spec["name"]
    N = n.upper()
    L = [f"/* Generated by sw/weavec from protocols/{n}.yaml -- do not edit. */",
         f"#ifndef WEAVE_PROTO_{N}_H", f"#define WEAVE_PROTO_{N}_H", "#include <stdint.h>", "",
         "/* Image: records {op, addr_hi, addr_lo, len, data[len]}; op 1 = write, 2 = reset pulse, 0 = end. */",
         f"static const uint8_t weave_{n}_image[] = {{"]
    for s in c.image:
        if s["op"] == "reset":
            L.append("  2, 0, 0, 0,")
        else:
            a, d = s["addr"], s["data"]
            L.append(f"  1, 0x{a >> 8:02X}, 0x{a & 0xFF:02X}, {len(d)}, " + ", ".join(f"0x{x:02X}" for x in d) + ",")
    L += ["  0", "};", ""]
    for sig, p in c.pins.items():
        L.append(f"#define WEAVE_{N}_PIN_{sig.upper()} \"{p['pin']}\"")
    for ln, l in c.lanes.items():
        L.append(f"#define WEAVE_{N}_LANE_{ln.upper()}_KIT {l['kit']}")
        if l.get("thread") is not None:
            L.append(f"#define WEAVE_{N}_LANE_{ln.upper()}_THREAD {l['thread']}")
    L += ["", "#endif", ""]
    return "\n".join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("proto", help="protocols/<name>.yaml or <name>")
    ap.add_argument("-o", "--outdir", help="write <name>.json and <name>.h here")
    ap.add_argument("-D", action="append", default=[], metavar="NAME=VALUE", help="override a param")
    ap.add_argument("--fault", metavar="NAME", help="compile one fault profile")
    a = ap.parse_args(argv)
    p = pathlib.Path(a.proto)
    if not p.exists():
        p = ROOT / "protocols" / f"{a.proto}.yaml"
    ov = {}
    for d in a.D:
        k, _, v = d.partition("=")
        ov[k] = int(v, 0)
    try:
        c = load(p, ov, a.fault)
    except WeavecError as e:
        print(f"weavec: {p.name}: error: {e}", file=sys.stderr)
        return 1
    for w in c.warnings:
        print(f"weavec: {p.name}: warning: {w}", file=sys.stderr)
    for r in c.report:
        print(f"  {r}")
    nw = sum(len(s["data"]) for s in c.image if s["op"] == "write")
    print(f"weavec: {p.name}: OK, {len(c.image)} steps, {nw} bytes written")
    if a.outdir:
        od = pathlib.Path(a.outdir)
        od.mkdir(parents=True, exist_ok=True)
        (od / f"{p.stem}.json").write_text(to_json(c), encoding="utf-8")
        (od / f"{p.stem}.h").write_text(to_c_header(c), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
