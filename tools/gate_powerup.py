#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Run unchanged WEAVE gate scenarios with binary physical power-up state."""
import argparse
from collections import Counter, deque
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
import hashlib
import os
from pathlib import Path
import random
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
TOP = "tt_um_asmit203_weave"
CELL_PREFIX = "sg13cmos5l"
POWERUPS = ("all0", "all1", *map(str, range(2401, 2409)))
FOCUS = (
    "avr_pdi", "irig_b", "lcd_8080", "mdio", "mil1553", "uart_selftest",
    "uart_selftest/framing_flag", "uart_selftest/parity_flag",
)
LONG = ("apple_adb", "dcf77", "commodore_iec", "smpte_ltc", "j1850_vpw", "sony_sirc")
CELLS = {
    "sg13cmos5l_dfrbpq_1": ("ihp_dff_r", "int_fwire_IQ"),
    "sg13cmos5l_lgcp_1": ("ihp_latch", "int_fwire_int_GATE"),
}
MEMORIES = {
    "RM_IHPSG13_1P_1024x16_c2_bm_bist": (1024, 16),
    "RM_IHPSG13_1P_512x32_c2_bm_bist": (512, 32),
}


def scenarios(protocols):
    yield from LONG
    for spec_path in sorted(protocols.glob("*.yaml")):
        name = spec_path.stem
        if name == "nec_ir":
            continue
        if name not in LONG:
            yield name
        spec = yaml.safe_load(spec_path.read_text(encoding="utf-8"))
        yield from (f"{name}/{profile['name']}" for profile in spec.get("fault_profiles", []))


def seed_bits(seed):
    if seed == "all0":
        return lambda width: 0
    if seed == "all1":
        return lambda width: (1 << width) - 1
    return random.Random(int(seed)).getrandbits


def seed_primitives(netlist, lib, target):
    udp = (lib / f"{CELL_PREFIX}_udp.v").read_text()
    stdcell = (lib / f"{CELL_PREFIX}_stdcell.v").read_text()
    sequential = {
        name for name, body in re.findall(r"(?ms)^primitive (\w+)\b(.*?)^endprimitive", udp)
        if re.search(r"(?m)^\s*reg\s+q\s*;", body)
    }
    cell_to_udp = {
        name: set(re.findall(r"\b(ihp_\w+)\s*\(", body)) & sequential
        for name, body in re.findall(r"(?ms)^module (\w+)\b(.*?)^endmodule", stdcell)
    }
    used = set(re.findall(rf"(?m)^\s*({CELL_PREFIX}_\w+)\s+\S+\s*\(", netlist))
    unsupported = {cell for cell in used if cell not in cell_to_udp or
                   (cell_to_udp[cell] and cell not in CELLS)}
    if unsupported:
        raise ValueError(f"Unsupported cells: {sorted(unsupported)}")

    for cell, (primitive, state) in CELLS.items():
        if cell_to_udp[cell] != {primitive}:
            raise ValueError(f"Unexpected state primitive in {cell}")

        original, = re.findall(rf"(?ms)^primitive {primitive}\b.*?^endprimitive", udp)
        header, table = original.split("\ttable", 1)
        table, end = table.split("\tendtable", 1)
        header = header.replace("(q, v,", "(q, seed_active, seed_bit, v,")
        header = header.replace("input v,", "input seed_active, seed_bit;\n  input v,")

        # Keep the shipped transition table verbatim once the bench releases
        # the seed. At release an asserted reset or an open latch takes priority.
        if primitive == "ihp_dff_r":
            inject = ["1 0 ? ? ? ? ? : ? : 0;", "1 1 ? ? ? ? ? : ? : 1;"]
            release = ["(10) ? ? ? ? 1 ? : ? : 0;", "(10) ? ? ? ? 0 ? : ? : -;",
                       "(10) ? ? ? ? x ? : ? : -;"]
        else:
            inject = ["1 0 ? ? ? : ? : 0;", "1 1 ? ? ? : ? : 1;"]
            release = [f"(10) ? ? 1 {bit} : ? : {bit};" for bit in "01x"]
            release += ["(10) ? ? 0 ? : ? : -;", "(10) ? ? x ? : ? : -;"]
        rows = inject + release + ["0 ? " + line.strip() for line in table.splitlines() if line.strip()]
        udp = udp.replace(original, header + "  table\n    " + "\n    ".join(rows) + "\n  endtable" + end)

        wrapper, = re.findall(rf"(?ms)^module {cell}\b.*?^endmodule", stdcell)
        port = f"{primitive} ({state},"
        if wrapper.count(port) != 1:
            raise ValueError(f"Cannot locate {cell}'s simulation state")
        replacement = f"reg weave_seed;\n  {port} tb.powerup_seed_active, weave_seed,"
        stdcell = stdcell.replace(wrapper, wrapper.replace(port, replacement))

    (target / "udp.v").write_text(udp)
    (target / "stdcell.v").write_text(stdcell)


def prepare(netlist, seed, lib, target):
    if re.findall(r"(?m)^module (\w+)\b", netlist) != [TOP]:
        raise ValueError("Binary power-up requires the flattened submitted WEAVE netlist")
    seed_primitives(netlist, lib, target)
    bits = seed_bits(seed)
    flops = Counter()
    state = []
    for cell, instance in re.findall(r"(?m)^\s*(sg13cmos5l_\w+) +(\S+) +\(", netlist):
        if cell in CELLS:
            flops[cell] += 1
            state.append((f"user_project.{instance} ", CELLS[cell][1], bits(1)))
    if set(flops) != set(CELLS):
        raise ValueError("The netlist is missing expected flop or clock-gate instances")

    memories = re.findall(r"(?m)^\s*(RM_\w+) +(\w+) +\(", netlist)
    if Counter(cell for cell, _ in memories) != Counter(MEMORIES.keys()):
        raise ValueError(f"Unsupported SRAM instances: {memories}")
    words = 0
    load, verify = [], []
    for cell, name in memories:
        depth, width = MEMORIES[cell]
        words += depth
        model = f"user_project.{name}.i_SRAM_1P_behavioral_bm_bist"
        data = [bits(width) for _ in range(depth)]
        image = target / f"{name}.hex"
        image.write_text("".join(f"{word:0{width // 4}x}\n" for word in data))
        output = bits(width)
        load.extend([f'    $readmemh("{image.as_posix()}", {model}.memory);',
                     f"    {model}.dr_r = {width}'h{output:x};"])
        verify.extend([
            f"    for (powerup_word = 0; powerup_word < {depth}; powerup_word = powerup_word + 1)",
            f"      if ((^{model}.memory[powerup_word]) === 1'bx)",
            f'        $fatal(1, "power-up SRAM {name} word %0d was not initialized", powerup_word);',
        ])

    lines = [
        "  reg powerup_seed_active = 1'b0;",
        "  integer powerup_word;",
        "  initial begin",
        "    wait (rst_n === 1'b0);",
        "    if (clk !== 1'b0) @(negedge clk);",
        "    #0.01;",
        '    if (rst_n !== 1\'b0) $fatal(1, "power-up began outside reset");',
        *load,
        *[f"    {ref}.weave_seed = 1'b{bit};" for ref, _, bit in state],
        "    powerup_seed_active = 1'b1;",
        "    #0.01;",
    ]
    for offset in range(0, len(state), 64):
        group = state[offset:offset + 64]
        signals = ", ".join(f"{ref}.{pin}" for ref, pin, _ in group)
        expected = "".join(str(bit) for _, _, bit in group)
        lines.extend([f"    if ({{{signals}}} !== {len(group)}'b{expected})",
                      f'      $fatal(1, "power-up cell state did not take at index {offset}");'])
    marker = f"WEAVE_POWERUP_VERIFIED cells={len(state)} words={words}"
    lines.extend([
        *verify,
        '    if (rst_n !== 1\'b0) $fatal(1, "power-up release outside reset");',
        "    powerup_seed_active = 1'b0;",
        f'    $display("{marker}");',
        "  end",
    ])
    (target / "powerup.vh").write_text("\n".join(lines) + "\n")
    return marker


def result_status(path, scenario, seed, digest):
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError):
        return None
    if (root.get("scenario"), root.get("powerup_seed"), root.get("weave_gl_sha256")) != (
            scenario, seed, digest):
        return None
    cases = list(root.iter("testcase"))
    if len(cases) != 1 or cases[0].find("skipped") is not None:
        return None
    return "FAIL" if any(cases[0].find(tag) is not None for tag in ("failure", "error")) else "PASS"


def run(scenario, seed, netlist_path, digest, lib, results):
    label = scenario.replace("/", "__") + f"__{seed}"
    result = results / f"binary_{label}.xml"
    if prior := result_status(result, scenario, seed, digest):
        return prior
    work = Path(tempfile.mkdtemp(prefix=f"{label}_", dir=results / "work"))
    protocol, _, profile = scenario.partition("/")
    print(f"START {scenario} {seed} {work}", flush=True)
    with (results / f"binary_{label}.log").open("w", encoding="utf-8") as log:
        try:
            for directory in ("test", "sw", "src", "isa", "protocols"):
                shutil.copytree(ROOT / directory, work / directory, ignore=shutil.ignore_patterns(
                    "__pycache__", "sim_build", "build", "results*.xml", "gate_level_netlist.v", "*.fst"))
            test = work / "test"
            models = test / "build" / "powerup"
            models.mkdir(parents=True)
            gate = test / "gate_level_netlist.v"
            data = netlist_path.read_bytes()
            if hashlib.sha256(data).hexdigest() != digest:
                raise ValueError("The submitted netlist changed during the campaign")
            gate.write_bytes(data)
            marker = prepare(data.decode(), seed, lib, models)
            env = {**os.environ, "PWD": str(test), "GATES": "yes", "FST": "-none",
                   "SIM": "icarus", "BINARY_POWERUP_DIR": str(models), "SIM_BUILD": "sim_build/powerup"}
            env.pop("COCOTB_TEST_FILTER", None)
            if profile:
                scratch = test / f"results_fault_{protocol}.xml"
                command = [sys.executable, "fault_campaign.py", protocol, "--profile", profile,
                           "--gates", "yes", "--separate-powerups"]
            else:
                scratch = test / "powerup.xml"
                command = ["make", "COCOTB_TEST_MODULES=test_proto",
                           f"PROTO={protocol}", f"COCOTB_RESULTS_FILE={scratch}"]
            rc = subprocess.run(command, env=env, cwd=test, stdout=log, stderr=subprocess.STDOUT).returncode
            log.flush()
            with Path(log.name).open(encoding="utf-8", errors="replace") as sim_log:
                verified = sum(line.strip() == marker for line in sim_log)
            if verified != (2 if profile else 1):
                raise ValueError(f"Power-up initialized in {verified} simulator runs (exit {rc})")
            tree = ET.parse(scratch)
            cases = list(tree.iter("testcase"))
            if len(cases) != 1 or cases[0].get("name") != (profile or "test_proto"):
                raise ValueError("Unexpected or missing simulator case")
            tree.getroot().attrib.update(scenario=scenario, powerup_seed=seed, weave_gl_sha256=digest)
            pending = result.with_suffix(".xml.tmp")
            tree.write(pending, encoding="utf-8", xml_declaration=True)
            outcome = result_status(pending, scenario, seed, digest)
            if outcome is None or (outcome == "PASS" and rc):
                raise ValueError(f"Invalid simulator verdict (exit {rc})")
            pending.replace(result)
        except (OSError, ValueError, ET.ParseError) as error:
            log.write(f"\nERROR: {error}\n")
            print(f"ERROR {scenario} {seed}: {error}", flush=True)
            return "ERROR"
    if outcome == "PASS":
        shutil.rmtree(work)
    print(f"{outcome} {scenario} {seed}", flush=True)
    return outcome


def campaign(work, jobs, netlist, digest, lib, results):
    # Only one seed of a scenario may be in flight. Retain a failed seed and
    # stop scheduling that scenario's remaining seeds while others proceed.
    queue = deque((scenario, deque(seeds)) for scenario, seeds in work.items())
    failed = False
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        active = {}
        while queue or active:
            while queue and len(active) < jobs:
                scenario, seeds = queue.popleft()
                seed = seeds.popleft()
                future = pool.submit(run, scenario, seed, netlist, digest, lib, results)
                active[future] = scenario, seeds
            done, _ = wait(active, return_when=FIRST_COMPLETED)
            for future in done:
                scenario, seeds = active.pop(future)
                if future.result() != "PASS":
                    failed = True
                elif seeds:
                    queue.appendleft((scenario, seeds))
    return int(failed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--netlist", type=Path, required=True, help="submitted .v (read only)")
    parser.add_argument("--netlist-sha256", required=True)
    parser.add_argument("--results", type=Path, required=True)
    parser.add_argument("--pdk-root", type=Path, default=os.environ.get("PDK_ROOT"))
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--scenario", action="append", help="protocol or protocol/profile; defaults to the full campaign")
    parser.add_argument("--seed", choices=POWERUPS, action="append", help="override the campaign's per-scenario seeds")
    args = parser.parse_args()
    if args.jobs < 1 or args.pdk_root is None:
        parser.error("set --pdk-root and a positive --jobs limit")
    netlist = args.netlist.resolve()
    if hashlib.sha256(netlist.read_bytes()).hexdigest() != args.netlist_sha256:
        parser.error("submitted netlist SHA-256 mismatch")
    lib = args.pdk_root.resolve() / "ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/verilog"
    os.environ.update(PDK_ROOT=str(args.pdk_root.resolve()), PDK="ihp-sg13cmos5l")
    available = set(scenarios(ROOT / "protocols"))
    if args.scenario and (unknown := set(args.scenario) - available):
        parser.error(f"unexpected or excluded scenarios: {sorted(unknown)}")
    selected = args.scenario or list(dict.fromkeys((*LONG, *FOCUS, *scenarios(ROOT / "protocols"))))
    work = {scenario: args.seed or (POWERUPS if scenario in FOCUS else ("2401",)) for scenario in selected}
    results = args.results.resolve()
    (results / "work").mkdir(parents=True, exist_ok=True)
    return campaign(work, args.jobs, netlist, args.netlist_sha256, lib, results)


if __name__ == "__main__":
    sys.exit(main())
