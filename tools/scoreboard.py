# SPDX-License-Identifier: Apache-2.0
"""Generate WEAVE's official protocol count from the catalogue and test evidence.

Run in a CI checkout or simulation copy with `python3 tools/scoreboard.py --run`.
In an archive without Git, pass `--commit` with the revision tested by `--run`.
To read existing evidence, use `--results-dir` with the copy's test directory.
"""

import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[1]
TARGET = 60
BASELINE = "scoreboard_baseline.json"

# Explicit catalogue aliases for existing YAML names. New YAMLs may also use
# the exact catalogue title (with or without its trailing parenthetical).
CATALOGUE_IDS = {
    "uart": "1", "modbus_rtu": "2", "lin": "3", "dmx512": "4", "midi": "5",
    "irda_sir": "6", "sbus": "8", "profibus_dp": "9", "iolink": "10",
    "updi": "11", "debugwire": "12", "crsf": "13", "spi": "14",
    "spi_target": "15", "spi_flash_read": "16", "i2c": "33",
    "iso7816_t0": "7", "microwire": "17", "i2s": "21", "i2s_target": "21",
    "tdm": "22", "pdm": "23", "sgpio": "24", "psx": "26", "nes_snes": "27",
    "jtag": "29", "swd": "30", "i2c_target": "33", "onewire": "36",
    "onewire_overdrive": "36", "commodore_iec": "39", "ws2812": "42",
    "dshot": "43", "rc_ppm": "44", "nec_ir": "45", "rc5": "46",
    "sony_sirc": "47", "sent": "50", "j1850_vpw": "51", "dcf77": "53",
    "kansas_city": "56", "can": "57", "usb_ls": "59", "tenbase_t": "61",
    "mil1553": "62", "smpte_ltc": "65", "dali": "66", "arm_swo": "67",
    "arm_swo_manchester": "67", "lcd_8080": "68",
}

# Existing YAMLs that predate metadata. These cover the default `make proto`
# profiles only. The broader rates/roles in the catalogue are targets.
DEFAULT_PROFILES = {
    "uart": ({"period": 20}, ["transmitter", "receiver"], ["3 Mbaud"]),
    "spi": ({"half": 2, "mode": 0}, ["controller (mode 0)"], ["15 MHz SCK"]),
    "spi_target": ({"half": 6, "mode": 0}, ["target (mode 0)"], ["5 MHz SCK"]),
    "spi_flash_read": ({"half": 2, "width": 4}, ["controller (1-1-4 read)"], ["15 MHz SCK"]),
    "i2c": ({"half": 19}, ["controller"], ["400 kHz nominal SCL"]),
}


@dataclass(frozen=True)
class CatalogueRow:
    number: str
    name: str
    family: str
    phase: str
    oracle: str = ""


def catalogue(path):
    rows = {}
    family = None
    # Historical notes in the catalogue contain single-byte section symbols.
    # Keep reading the UTF-8 tables when those notes contain an invalid byte.
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.startswith("## "):
            heading = re.match(r"## \d+\. (.+)", line)
            family = heading[1] if heading else None
        if not family or not line.startswith("|"):
            continue
        cells = [cell.strip() for cell in line.strip("|").split("|")]
        number, name, phase, *rest = cells
        if re.fullmatch(r"S\d+", number) and family.startswith("Stretch"):
            rows[number] = CatalogueRow(number, name, "Stretch", "S")
        elif number.isdecimal() and phase in {"D", "F", "F C", "C"}:
            name = re.sub(r"\[([^\]]+)\]\([^)]+\)", r"\1", name)
            rows[number] = CatalogueRow(number, name, family, phase, rest[-1])
    if not rows:
        raise ValueError(f"no protocol catalogue rows in {path}")
    return rows


def title_key(title):
    return " ".join(title.casefold().split())


def resolve_row(path, spec, rows):
    if path.stem in CATALOGUE_IDS:
        return CATALOGUE_IDS[path.stem]
    title = title_key(spec.get("title") or path.stem.replace("_", " "))
    matches = [row.number for row in rows.values() if title in {
        title_key(row.name), title_key(re.sub(r"\s*\([^()]+\)$", "", row.name)),
    }]
    return matches[0] if len(matches) == 1 else None


def metadata_list(value):
    items = value if isinstance(value, list) else [value]
    return [str(item).strip() for item in items if item and str(item).strip() not in {"", "-"}]


def evidence_path(results, protocol, filename):
    return results / "build" / "scoreboard" / protocol / filename


def recorded_result(path):
    if not path.exists():
        return result()
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        if data.get("status") in {"PASS", "FAIL"}:
            return data
    except (ValueError, AttributeError):
        pass
    return result("FAIL", detail=f"Invalid {path.stem.upper()} result")


def result(status="-", commit=None, detail=None):
    return {"status": status, "commit": commit, "detail": detail}


def xml_result(path, *, raw_gate=False):
    if not path.exists():
        return result()
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError:
        return result("FAIL", detail="Invalid JUnit XML")
    if root.tag not in {"testsuite", "testsuites"}:
        return result("FAIL", detail="Invalid JUnit XML root")
    if raw_gate and root.get("powerup_seed") is not None:
        return result(detail="Binary power-up is supplemental gate evidence")
    commit = root.get("weave_commit")
    cases = list(root.iter("testcase"))
    for case in cases:
        for tag in ("failure", "error"):
            failure = case.find(tag)
            if failure is not None:
                detail = failure.get("error_msg") or failure.get("message") or failure.text or case.get("name")
                return result("FAIL", commit, detail.strip().splitlines()[0] if detail else None)
    if any(case.find("skipped") is None for case in cases):
        return result("PASS", commit)
    return result("-", commit, "No executed test cases")


def fault_coverage(path, profiles):
    if not profiles or not path.exists():
        return None
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError:
        return None
    if root.tag not in {"testsuite", "testsuites"}:
        return None
    cases = defaultdict(list)
    for case in root.iter("testcase"):
        cases[case.get("name")].append(case)
    return [profile["name"] for profile in profiles if cases[profile["name"]] and all(
        all(case.find(tag) is None for tag in ("failure", "error", "skipped"))
        for case in cases[profile["name"]])]


def sigrok_decoders(test):
    checks = test.get("sigrok") or []
    if any(check.get("uart_format") or check.get("iso7816_t0") for check in checks):
        checks = [*checks, {"stack": "uart"}]
    # Factory rows run sigrok from decode.analyzer / decode.analyzers (bench.decode_check).
    decode = test.get("decode") or {}
    if isinstance(decode, dict):
        checks = [*checks, *([decode["analyzer"]] if decode.get("analyzer") else []),
                  *(decode.get("analyzers") or [])]
    test = {"sigrok": checks}
    return {decoder.strip().split(":", 1)[0]
            for check in (test.get("sigrok") or [])
            if "stack" in check
            for decoder in check["stack"].split(",")}


def reviewed_oracle(row, test):
    # The catalogue specifies upstream decoders wherever the protocol has one.
    # The generic test executes the configured decoder/reference against pins.
    # The reference's authorship/spec citations and the generic nature of the
    # RTL are reviewed with the catalogue entry and harness, not inferred from
    # a protocol name or from a green XML file.
    upstream = re.search(r"sigrok (.*?)(?: \+ |$)", row.oracle)
    required = set(re.findall(r"`([^`]+)`", upstream[1])) if upstream else set()
    missing = required - sigrok_decoders(test)
    if missing:
        return "Missing upstream oracle " + ", ".join(sorted(missing))
    reference = any(test.get(key) for key in ("decode", "device", "master"))
    reference = reference or bool(test.get("spec_oracle"))
    if (row.oracle.startswith("own model") or " + own " in row.oracle) and not reference:
        return "Missing reference model test"
    if not reference and not test.get("sigrok"):
        return "Missing oracle test"
    if not sigrok_decoders(test) and not test.get("spec_oracle"):
        return "Missing independent oracle test"
    return None


def protocol_entry(row, spec, protocol, results):
    l1 = recorded_result(evidence_path(results, protocol, "l1.json"))
    l2 = xml_result(results / f"results_{protocol}.xml")
    l3 = xml_result(results / f"results_gl_{protocol}.xml", raw_gate=True)
    l4_path = results / f"results_fault_{protocol}.xml"
    l4 = xml_result(l4_path)
    if l2["status"] == "-":
        fallback = recorded_result(evidence_path(results, protocol, "l2.json"))
        if fallback["status"] == "FAIL":
            l2 = fallback
    evidence = {"L1": l1, "L2": l2, "L3": l3, "L4": l4}
    test = spec.get("test") or {}
    roles, speeds = metadata_list(spec.get("roles")), metadata_list(spec.get("speeds"))
    params, old_roles, old_speeds = DEFAULT_PROFILES.get(protocol, ({}, [], []))
    defaults = spec.get("params") or {}
    if all(defaults.get(key) == value for key, value in params.items()):
        roles, speeds = roles or old_roles, speeds or old_speeds
    decoders = sigrok_decoders(test)
    oracle = spec.get("oracle") or ("sigrok " + ", ".join(sorted(decoders)) if decoders else None)
    if not oracle and any(test.get(key) for key in ("decode", "device", "master")):
        oracle = "own model"
    verified = next((item["commit"] for item in (l2, l3, l1)
                     if item["status"] == "PASS" and item.get("commit")), None)
    faults = spec.get("faults")
    coverage = fault_coverage(l4_path, spec.get("fault_profiles"))

    # PROTOCOLS.md, Counting rule:
    # A protocol **counts** only if all of these hold:
    # 1. It is a named standard or de-facto spec with its own framing, line coding or timing. A baud-rate change is not a new protocol, and UART-at-a-different-speed variants are merged into one row.
    # 2. It is expressed as `protocols/<name>.yaml`, run through weavec, with **no protocol-specific RTL**.
    # 3. **Evidence level L2 or higher** (see below), in CI.
    # 4. The roles and speeds tested are listed in the auto-generated scoreboard (`docs/scoreboard.md`).
    # Signal interfaces (servo PWM, quadrature encoder, STEP/DIR, frequency counter) are listed under
    # "bonus" and **not counted**.
    # The catalogue identifies distinct specs. The common L2/L3 test compiles
    # each YAML with weavec and runs the same top-level RTL/netlist for every row.
    if not row:
        reason = "No distinct protocol catalogue row"
    elif not any(evidence[level]["status"] == "PASS" for level in ("L2", "L3")):
        reason = "Missing passing L2 or L3 evidence"
    elif not roles or not speeds:
        reason = "Missing tested roles or speeds"
    else:
        reason = reviewed_oracle(row, test)
    return {"yaml": protocol, "extends": spec.get("extends"), "roles": roles, "speeds": speeds,
            "independent_oracle": (test.get("oracle_author") or test.get("spec_oracle"))
                                  if test.get("spec_oracle") else None,
            "oracle": oracle, "fault_profile": faults, "fault_coverage": coverage,
            "commit_verified": verified, "evidence": evidence, "reason": reason}


def scoreboard(root, results):
    rows = catalogue(root / "PROTOCOLS.md")
    mapped = defaultdict(list)
    unmapped = []
    for path in sorted((root / "protocols").glob("*.yaml")):
        spec = yaml.safe_load(path.read_text(encoding="utf-8"))
        number = resolve_row(path, spec, rows) if spec.get("name") == path.stem else None
        entry = protocol_entry(rows.get(number), spec, path.stem, results)
        if number in rows:
            mapped[number].append(entry)
        else:
            unmapped.append(entry)

    core_count = sum(any(entry["reason"] is None for entry in mapped[row.number])
                     for row in rows.values() if row.phase != "S")
    families = Counter({row.family: 0 for row in rows.values()})
    protocols = []
    for row in rows.values():
        entries = mapped[row.number]
        if row.phase == "S" and core_count < TARGET:
            for entry in entries:
                entry["reason"] = entry["reason"] or "Stretch opens at 60 counted core protocols"
        counted = any(entry["reason"] is None for entry in entries)
        families[row.family] += counted
        protocols.append({"number": row.number, "name": row.name, "family": row.family, "phase": row.phase,
                          "oracle_target": row.oracle, "counted": counted, "profiles": entries})
    design = [row for row in protocols if row["phase"] == "D"]
    both = sum(any(entry["reason"] is None and all(entry["evidence"][level]["status"] == "PASS"
                   for level in ("L2", "L3")) for entry in row["profiles"]) for row in design)
    return {"counted_total": sum(families.values()), "target": TARGET,
            "design_set": {"l2_and_l3": both, "total": len(design)},
            "families": dict(families), "protocols": protocols, "unmapped": unmapped}


def write_json(path, data):
    pending = path.with_suffix(path.suffix + ".tmp")
    pending.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")
    pending.replace(path)


def failure_line(log):
    for pattern in (r"^FAIL .+", r"^.*(?:Error|Exception|error while loading shared libraries): .+",
                    r"^make.*\*\*\*.+"):
        match = re.search(pattern, log, re.MULTILINE)
        if match:
            return match[0].strip()
    return "See protocol run log"


def run_protocols(root, commit, protocols=None, simulator=None):
    results = root / "test"
    env = {**os.environ, "PWD": str(results), "PYTHONUNBUFFERED": "1", "SIGROK_REQUIRED": "1"}
    sigrok = env.get("SIGROK_CLI") or shutil.which("sigrok-cli")
    if sigrok:
        env["SIGROK_CLI"] = sigrok
    scratch = results / "results_proto.xml"
    names = protocols if protocols is not None else sorted(path.stem for path in (root / "protocols").glob("*.yaml"))
    make_args = ["GATES=no"]
    if simulator:
        make_args.append(f"SIM={simulator}")
    if simulator == "verilator":
        make_args.extend(["SIM_BUILD=sim_build/verilator", "EXTRA_ARGS=--timing -Wno-fatal"])
    passed = True
    for name in names:
        folder = evidence_path(results, name, "run.log").parent
        folder.mkdir(parents=True, exist_ok=True)
        l2_xml = results / f"results_{name}.xml"
        for old in (scratch, l2_xml, folder / "l1.json", folder / "l2.json"):
            old.unlink(missing_ok=True)
        log_path = folder / "run.log"
        with log_path.open("w", encoding="utf-8") as log:
            subprocess.run(["make", "proto", f"P={name}", "D=", *make_args], cwd=results, env=env,
                           stdout=log, stderr=subprocess.STDOUT)
        log = log_path.read_text(encoding="utf-8", errors="replace")
        l1_passed = f"{name}: L1 (model) PASS" in log.splitlines()
        l1 = result("PASS" if l1_passed else "FAIL", commit, None if l1_passed else failure_line(log))
        write_json(folder / "l1.json", {**l1, "protocol": name})

        if not scratch.exists():
            # `make proto` stops on L1 failure. Independently attempt L2 so
            # one failure cannot mask the other evidence level.
            with log_path.open("a", encoding="utf-8") as log_file:
                subprocess.run(["make", "-B", *make_args, "COCOTB_TEST_MODULES=test_proto",
                                f"COCOTB_RESULTS_FILE={scratch.name}", f"PROTO={name}", "PROTO_D="],
                               cwd=results, env=env, stdout=log_file, stderr=subprocess.STDOUT)
        if scratch.exists():
            try:
                tree = ET.parse(scratch)
                if commit:
                    tree.getroot().set("weave_commit", commit)
                    tree.write(scratch, encoding="utf-8", xml_declaration=True)
            except ET.ParseError:
                pass  # Report invalid XML alongside the other results.
            scratch.replace(l2_xml)
            l2 = xml_result(l2_xml)
        else:
            rtl_log = log_path.read_text(encoding="utf-8", errors="replace")[len(log):]
            l2 = result("FAIL", commit, failure_line(rtl_log))
            write_json(folder / "l2.json", l2)
        print(f"{name}: L1 {l1['status']}, L2 {l2['status']}", flush=True)
        for level, item in (("L1", l1), ("L2", l2)):
            if item["detail"]:
                print(f"  {level} {item['detail']}", flush=True)
        passed &= l1["status"] == l2["status"] == "PASS"
        profile_file = root / "protocols" / f"{name}.yaml"
        spec = yaml.safe_load(profile_file.read_text(encoding="utf-8")) if profile_file.is_file() else {}
        if spec.get("fault_profiles"):
            fault_log = folder / "fault.log"
            with fault_log.open("w", encoding="utf-8") as log_file:
                subprocess.run(["make", "proto-fault", f"P={name}", "D=", "F=", "GATES=no"],
                               cwd=results, env={**env, "WEAVE_COMMIT": commit or ""},
                               stdout=log_file, stderr=subprocess.STDOUT)
            l4 = xml_result(results / f"results_fault_{name}.xml")
            print(f"{name}: L4 {l4['status']}", flush=True)
            passed &= l4["status"] == "PASS"
    return passed


def row_cells(row, entry):
    entry = entry or {}
    status = lambda level: entry.get("evidence", {}).get(level, {}).get("status", "-")  # noqa: E731
    return [row["number"], row["name"], entry.get("yaml"), row["family"], row["phase"],
            *(status(level) for level in ("L1", "L2", "L3", "L4")),
            ", ".join(entry.get("roles", [])), ", ".join(entry.get("speeds", [])), entry.get("oracle"),
            entry.get("fault_coverage"), (entry.get("commit_verified") or "")[:12],
            entry.get("reason") or ("Yes" if entry else "-")]


def markdown(board):
    design = board["design_set"]
    lines = ["# WEAVE protocol scoreboard", "", "<!-- Generated by tools/scoreboard.py -->", "",
             f"**{board['counted_total']} / {board['target']} counted protocols**",
             f"**{design['l2_and_l3']} / {design['total']} design-set protocols at L2 + L3**", "",
             "The count follows [PROTOCOLS.md](../PROTOCOLS.md). Simulation results and tested",
             "profiles below come from the generic `make proto` suite. A dash indicates",
             "missing evidence or metadata.", "",
             "Run `python3 tools/scoreboard.py --run` in a simulation checkout to regenerate this report.",
             "L1 summaries and run logs are under `test/build/scoreboard/<protocol>/`. L2, L3 and L4",
             "use `results_<protocol>.xml`, `results_gl_<protocol>.xml` and `results_fault_<protocol>.xml`",
             "in `test/`. For a detached copy, use `--run --commit <revision>`, or use `--results-dir`",
             "to score its existing results from the checkout. CI uses `--check` to enforce the",
             "committed minimum. Use `--update-baseline` to raise the minimum after verifying the results.",
             "", "## Counts by family", "",
             "| Family | Counted |", "|---|---:|"]
    lines.extend(f"| {family} | {count} |" for family, count in board["families"].items())
    lines += ["", "## Catalogue", "",
              "| # | Protocol | YAML | Family | Phase | L1 | L2 | L3 | L4 | Roles | Speeds | Oracle | Fault coverage | Commit verified | Counted or reason |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    lines[-2] += " Independent oracle |"
    lines[-1] += "---|"
    rows = [(row, entry) for row in board["protocols"] for entry in row["profiles"] or [None]]
    rows += [({"number": "-", "name": entry["yaml"], "family": "-", "phase": "-"}, entry)
             for entry in board["unmapped"]]
    for row, entry in rows:
        lines.append("| " + " | ".join(str(cell or "-").replace("|", r"\|")
                                       for cell in row_cells(row, entry)) + " |")
        author = (entry or {}).get("independent_oracle") or "-"
        lines[-1] += " " + author.replace("|", r"\|") + " |"
    return "\n".join(lines) + "\n"


def git_commit(root):
    rev = subprocess.run(["git", "rev-parse", "HEAD"], cwd=root, capture_output=True, text=True)
    return rev.stdout.strip() if rev.returncode == 0 else None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results-dir", type=Path, help="read evidence from this test directory")
    parser.add_argument("--run", action="store_true", help="run weavec, L1, L2 and available L4 profiles before scoring")
    parser.add_argument("--commit", help="commit verified by --run, for a copy without Git metadata")
    parser.add_argument("--only", help="comma-separated protocols for --run (parallel shards)")
    parser.add_argument("--simulator", choices=("icarus", "verilator"), help="override the simulator for --run")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--check", action="store_true", help="check the baseline without writing docs")
    modes.add_argument("--update-baseline", action="store_true", help="regenerate docs and raise the baseline")
    modes.add_argument("--evidence-only", action="store_true",
                       help="with --run, exit after collecting evidence and fail on any failed L1 or L2")
    args = parser.parse_args(argv)
    if (args.evidence_only or args.simulator) and not args.run:
        parser.error("--evidence-only and --simulator require --run")
    results = (args.results_dir or ROOT / "test").resolve()
    baseline = ROOT / "docs" / BASELINE
    if args.check and not baseline.is_file():
        print(f"Missing scoreboard baseline {baseline}")
        return 1
    source = ROOT
    if args.run:
        source = results.parent
        if results.name != "test" or not (source / "protocols").is_dir():
            parser.error("--run expects the test directory of a simulation copy")
        passed = run_protocols(source, args.commit or os.environ.get("GITHUB_SHA") or git_commit(source),
                               args.only.split(",") if args.only else None, args.simulator)
        if args.evidence_only:
            return 0 if passed else 1
    board = scoreboard(source, results)
    total = board["counted_total"]
    old = json.loads(baseline.read_text(encoding="utf-8"))["counted_total"] if baseline.exists() else 0
    print(f"Scoreboard: {total}/{board['target']} counted (baseline {old})")
    if (args.check or args.update_baseline) and total < old:
        print(f"Protocol count fell by {old - total}")
        return 1
    if not args.check:
        (ROOT / "docs" / "scoreboard.md").write_text(markdown(board), encoding="utf-8", newline="\n")
        write_json(ROOT / "docs" / "scoreboard.json", board)
    if args.update_baseline:
        write_json(baseline, {"counted_total": total})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
