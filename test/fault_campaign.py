#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Run a campaign on the model and in one simulator, then publish per-profile evidence."""
import argparse
from decimal import Decimal
from functools import partial
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
TEST = ROOT / "test"
sys.path.insert(0, str(ROOT / "sw" / "model"))
import run_proto  # noqa: E402
from run_proto import weavec  # noqa: E402


def simulate(args, profiles, scratch, test_filter=None):
    env = {**os.environ, "PWD": str(TEST), "PROTO": args.protocol, "PROTO_D": args.params,
           "PROTO_FAULT_PROFILES": json.dumps(profiles)}
    if test_filter is not None:
        env["COCOTB_TEST_FILTER"] = test_filter
    scratch.unlink(missing_ok=True)
    result = subprocess.run([args.make, "COCOTB_TEST_MODULES=test_proto_fault",
                             f"COCOTB_RESULTS_FILE={scratch}", f"GATES={args.gates}"], cwd=TEST, env=env)
    try:
        cases = {case.get("name"): case for case in ET.parse(scratch).iter("testcase")}
    except (OSError, ET.ParseError):
        cases = {}
    scratch.unlink(missing_ok=True)
    return result.returncode, cases


def simulate_powerups(args, profiles, scratch):
    # A fault control and its injection are independent power-up experiments.
    cases = {}
    status = 0
    for index in range(len(profiles)):
        for role in ("control", "fault"):
            name = f"{role}_{index}"
            rc, results = simulate(args, profiles, scratch, test_filter=f"[.]{name}$")
            status = status or rc
            if name in results:
                cases[name] = results[name]
    return status, cases


def model_case(protocol, overrides, profile, control):
    try:
        errors, _ = run_proto.run(protocol, overrides, int(os.environ.get("SEED", "1")), partial(print, flush=True),
                                  fault=profile, control=control)
        return errors
    except (AssertionError, weavec.WeavecError) as error:
        return [str(error)]


def sim_errors(cases, name, status):
    case = cases.get(name)
    if case is None:
        return [f"no simulator result ({status=})"]
    for tag in ("error", "failure", "skipped"):
        outcome = case.find(tag)
        if outcome is not None:
            return [outcome.get("error_msg") or outcome.get("message") or outcome.text or tag]
    return []


def sim_duration(case):
    duration = case.find("./properties/property[@name='sim_time_duration']")
    if duration is not None:
        unit = case.find("./properties/property[@name='sim_time_unit']")
        return Decimal(duration.attrib["value"]) if unit is not None and unit.get("value") == "ns" else None
    if "sim_time_ns" in case.attrib:
        return Decimal(case.attrib["sim_time_ns"])
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("protocol")
    parser.add_argument("--profile", default="")
    parser.add_argument("--params", default="")
    parser.add_argument("--make", default="make")
    parser.add_argument("--gates", default="no")
    parser.add_argument("--separate-powerups", action="store_true")
    args = parser.parse_args()
    path = ROOT / "protocols" / f"{args.protocol}.yaml"
    try:
        configured = weavec.fault_profiles(weavec.read_spec(path))
        profiles = [args.profile] if args.profile else list(configured)
        if not profiles or any(profile not in configured for profile in profiles):
            raise weavec.WeavecError(f"choose a profile from {list(configured)}")
        overrides = {key: int(value, 0) for key, value in (d.split("=", 1) for d in args.params.split())}
    except (OSError, ValueError, weavec.WeavecError) as error:
        parser.error(str(error))

    report = TEST / f"results_fault_{args.protocol}.xml"
    folder = TEST / "build" / "scoreboard" / args.protocol
    folder.mkdir(parents=True, exist_ok=True)
    report.unlink(missing_ok=True)
    summary = folder / "l4.json"
    summary.unlink(missing_ok=True)
    target = "GL" if args.gates == "yes" else "L2"
    verdicts = {profile: {} for profile in profiles}
    for profile in profiles:
        for role, control in (("control", True), ("fault", False)):
            print(f"{args.protocol}/{profile}: L1 {role}", flush=True)
            verdicts[profile][f"L1 {role}"] = model_case(args.protocol, overrides, profile, control)

    run_simulation = simulate_powerups if args.separate_powerups else simulate
    status, cases = run_simulation(args, profiles, folder / "fault_sim.xml")
    suite = ET.Element("testsuite", {"name": f"{args.protocol} L4", "tests": str(len(profiles))})
    commit = os.environ.get("WEAVE_COMMIT")
    if commit:
        suite.set("weave_commit", commit)
    failed = 0
    for i, (profile, checks) in enumerate(verdicts.items()):
        sim_names = [f"control_{i}", f"fault_{i}"]
        for role in ("control", "fault"):
            checks[f"{target} {role}"] = sim_errors(cases, f"{role}_{i}", status)
        case = ET.SubElement(suite, "testcase", name=profile, classname=args.protocol)
        if all(name in cases for name in sim_names):
            durations = [sim_duration(cases[name]) for name in sim_names]
            if None not in durations:
                case.set("sim_time_ns", str(sum(durations)))
        errors = [f"{check}: {error}" for check, errors in checks.items() for error in errors]
        if errors:
            failed += 1
            ET.SubElement(case, "failure", message=errors[0]).text = "\n".join(errors)
            for error in errors:
                print(f"FAIL {profile}: {error}")
        print(f"{args.protocol}/{profile}: L4 {'FAIL' if errors else 'PASS'} (L1 + {target})")
    suite.set("failures", str(failed))
    pending_report = report.with_suffix(".xml.tmp")
    ET.ElementTree(suite).write(pending_report, encoding="utf-8", xml_declaration=True)
    pending_report.replace(report)
    pending_summary = summary.with_suffix(".json.tmp")
    summary_data = {"protocol": args.protocol, "status": "FAIL" if failed else "PASS",
                    "commit": commit, "simulation": target, "profiles": verdicts}
    pending_summary.write_text(json.dumps(summary_data, indent=2) + "\n", encoding="utf-8")
    pending_summary.replace(summary)
    return int(bool(failed))


if __name__ == "__main__":
    sys.exit(main())
