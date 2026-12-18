# SPDX-License-Identifier: Apache-2.0
import json

import yaml

import scoreboard


def protocol(root, name, **overrides):
    spec = {"name": name, "roles": ["transmitter"], "speeds": ["19.2 kbaud"],
            "test": {"decode": {"oracle": "uart"}}, **overrides}
    if name == "modbus_rtu" and "test" not in overrides:
        spec["test"].update(spec_oracle="modbus_rtu", oracle_author="Independent session")
    (root / "protocols" / f"{name}.yaml").write_text(yaml.safe_dump(spec), encoding="utf-8")


def junit(results, name, contents="", commit="abc123"):
    (results / f"results_{name}.xml").write_text(
        f'<testsuites weave_commit="{commit}"><testsuite><testcase name="test_proto">'
        f'{contents}</testcase></testsuite></testsuites>', encoding="utf-8")


def fixture(root):
    for folder in ("protocols", "docs", "test"):
        (root / folder).mkdir()
    (root / "PROTOCOLS.md").write_text("""
## 1. Async NRZ family (UART core)

| # | Protocol | Ph | Key blocks | Pins | Ext HW | Target speed | Oracle (verify) |
| 1 | [UART](docs/uart.md) (framing) | D | T S | PP | - | 300 baud to 3 Mbaud | sigrok `uart` |
| 2 | Modbus RTU (RS-485) | F C | T S | PP | - | 19.2 kbaud | own model |
| 3 | LIN 2.x | F | T S | PP | - | 19.2 kbaud | own model |
| 5 | MIDI 1.0 | F | T S | PP | - | 31.25 kbaud | sigrok `midi` |

| # | YAML | L1 | L2 | Oracle checks |
| 1 | `uart` | PASS | PASS | sigrok `uart` |

## 7. Stretch (only after 60 are counted)

| S1 | CAN FD | stretch rationale |

## Bonus signal interfaces (not counted)

- Servo PWM
""", encoding="utf-8")
    with (root / "PROTOCOLS.md").open("ab") as notes:
        notes.write(b"\nHistorical notes refer to \xa7 5.\n")


def test_counts_distinct_catalogue_rows_with_rtl_and_metadata(tmp_path):
    fixture(tmp_path)
    results = tmp_path / "test"
    protocol(tmp_path, "uart", test={"sigrok": [{"stack": "uart:rx=0"}]})
    protocol(tmp_path, "uart_slow", title="UART", extends="uart", speeds=["300 baud"],
             test={"sigrok": [{"stack": "uart:rx=0"}]})
    protocol(tmp_path, "modbus_rtu", extends="uart")
    protocol(tmp_path, "lin", extends="uart", roles=[])
    protocol(tmp_path, "midi", extends="uart", test={"sigrok": [{"stack": "uart:rx=0"}]})
    protocol(tmp_path, "servo_pwm", title="Servo PWM")
    protocol(tmp_path, "can_fd", title="CAN FD")
    for name in ("uart", "gl_uart", "uart_slow", "modbus_rtu", "lin", "midi", "servo_pwm", "can_fd"):
        junit(results, name)

    board = scoreboard.scoreboard(tmp_path, results)
    assert board["counted_total"] == 2
    assert board["design_set"] == {"l2_and_l3": 1, "total": 1}
    uart, modbus, lin, midi, can_fd = board["protocols"]
    assert len(uart["profiles"]) == 2
    assert uart["profiles"][0]["commit_verified"] == "abc123"
    assert modbus["phase"] == "F C"
    assert modbus["profiles"][0]["independent_oracle"] == "Independent session"
    assert lin["profiles"][0]["reason"] == "Missing tested roles or speeds"
    assert midi["profiles"][0]["reason"] == "Missing upstream oracle midi"
    assert not can_fd["counted"]
    assert board["unmapped"][0]["yaml"] == "servo_pwm"


def test_l1_fault_or_failed_and_empty_junit_do_not_count(tmp_path):
    fixture(tmp_path)
    results = tmp_path / "test"
    protocol(tmp_path, "modbus_rtu", faults=["bad CRC"])
    model = scoreboard.evidence_path(results, "modbus_rtu", "l1.json")
    model.parent.mkdir(parents=True)
    scoreboard.write_json(model, scoreboard.result("PASS", "abc123"))
    junit(results, "fault_modbus_rtu")
    junit(results, "modbus_rtu", '<failure error_msg="CRC mismatch"/>')
    junit(results, "gl_modbus_rtu", '<skipped/>')

    board = scoreboard.scoreboard(tmp_path, results)
    assert board["counted_total"] == 0
    profile = board["protocols"][1]["profiles"][0]
    assert profile["evidence"]["L1"]["status"] == "PASS"
    assert profile["evidence"]["L2"]["detail"] == "CRC mismatch"
    assert profile["evidence"]["L3"]["status"] == "-"
    assert profile["fault_coverage"] is None
    (results / "results_gl_modbus_rtu.xml").write_text("<testsuites/>", encoding="utf-8")
    assert scoreboard.scoreboard(tmp_path, results)["counted_total"] == 0
    junit(results, "gl_modbus_rtu")
    assert scoreboard.scoreboard(tmp_path, results)["counted_total"] == 1


def test_fault_coverage_uses_only_passing_yaml_profiles(tmp_path):
    fixture(tmp_path)
    results = tmp_path / "test"
    protocol(tmp_path, "uart", fault_profiles=[{"name": name} for name in
                                             ("parity", "stop", "stretch", "unrun", "skew")])
    (results / "results_fault_uart.xml").write_text("""<testsuite weave_commit="abc123">
        <testcase name="parity"/><testcase name="stop"><failure message="missed"/></testcase>
        <testcase name="stretch"><skipped/></testcase><testcase name="skew"><error/></testcase>
        <testcase name="undeclared"/>
    </testsuite>""", encoding="utf-8")
    entry = scoreboard.scoreboard(tmp_path, results)["protocols"][0]["profiles"][0]
    assert entry["evidence"]["L4"] == scoreboard.result("FAIL", "abc123", "missed")
    assert entry["fault_coverage"] == ["parity"]


def test_binary_powerup_cannot_satisfy_l3(tmp_path):
    fixture(tmp_path)
    results = tmp_path / "test"
    protocol(tmp_path, "uart", test={"sigrok": [{"stack": "uart:rx=0"}]})
    junit(results, "uart")
    (results / "results_gl_uart.xml").write_text(
        '<testsuite powerup_seed="2401"><testcase name="test_proto"/></testsuite>', encoding="utf-8")
    board = scoreboard.scoreboard(tmp_path, results)
    assert board["counted_total"] == 1
    assert board["design_set"]["l2_and_l3"] == 0
    l3 = board["protocols"][0]["profiles"][0]["evidence"]["L3"]
    assert l3 == scoreboard.result(detail="Binary power-up is supplemental gate evidence")
    junit(results, "gl_uart")
    assert scoreboard.scoreboard(tmp_path, results)["design_set"]["l2_and_l3"] == 1


def test_run_protocols_runs_configured_fault_campaign(tmp_path, monkeypatch):
    fixture(tmp_path)
    results = tmp_path / "test"
    protocol(tmp_path, "uart", fault_profiles=[{"name": "parity"}])
    commands = []

    def simulate(command, *, cwd, env, stdout, stderr):
        assert cwd == results
        commands.append(command)
        if command[1] == "proto":
            print("uart: L1 (model) PASS", file=stdout)
            junit(cwd, "proto")
        else:
            assert env["WEAVE_COMMIT"] == "abc123"
            (cwd / "results_fault_uart.xml").write_text(
                '<testsuite weave_commit="abc123"><testcase name="parity"/></testsuite>', encoding="utf-8")

    monkeypatch.setattr(scoreboard.subprocess, "run", simulate)
    scoreboard.run_protocols(tmp_path, "abc123", ["uart"])
    assert [command[1] for command in commands] == ["proto", "proto-fault"]
    entry = scoreboard.scoreboard(tmp_path, results)["protocols"][0]["profiles"][0]
    assert entry["fault_coverage"] == ["parity"]


def test_baseline_check_and_update(tmp_path, monkeypatch):
    fixture(tmp_path)
    monkeypatch.setattr(scoreboard, "ROOT", tmp_path)
    results = tmp_path / "copied_test"
    results.mkdir()
    protocol(tmp_path, "modbus_rtu")
    junit(results, "modbus_rtu")
    args = ["--results-dir", str(results)]
    assert scoreboard.main([*args, "--check"]) == 1
    assert scoreboard.main([*args, "--update-baseline"]) == 0
    baseline = tmp_path / "docs" / scoreboard.BASELINE
    assert json.loads(baseline.read_text(encoding="utf-8")) == {"counted_total": 1}
    assert scoreboard.main([*args, "--check"]) == 0
    (results / "results_modbus_rtu.xml").unlink()
    assert scoreboard.main([*args, "--check"]) == 1
    assert scoreboard.main([*args, "--update-baseline"]) == 1
    assert json.loads(baseline.read_text(encoding="utf-8")) == {"counted_total": 1}
    report = tmp_path / "docs" / "scoreboard.md"
    assert "**1 / 60 counted protocols**" in report.read_text(encoding="utf-8")


def test_shard_collects_evidence_with_selected_simulator(tmp_path, monkeypatch):
    fixture(tmp_path)
    monkeypatch.setattr(scoreboard, "ROOT", tmp_path)
    protocol(tmp_path, "modbus_rtu")
    protocol(tmp_path, "midi")
    results = tmp_path / "test"
    calls = []

    def make(argv, *, cwd, env, stdout, stderr):
        assert cwd == results
        assert env["SIGROK_REQUIRED"] == "1"
        assert "SIM=verilator" in argv
        assert "SIM_BUILD=sim_build/verilator" in argv
        assert "EXTRA_ARGS=--timing -Wno-fatal" in argv
        calls.append(argv)
        if "P=modbus_rtu" in argv:
            print("modbus_rtu: L1 (model) PASS", file=stdout)
            junit(results, "proto", commit="")
        elif "P=midi" in argv:
            print("FAIL midi L1", file=stdout)
        else:
            assert "PROTO=midi" in argv
            junit(results, "proto", commit="")

    monkeypatch.setattr(scoreboard.subprocess, "run", make)
    args = ["--run", "--evidence-only", "--simulator", "verilator", "--commit", "abc123"]
    assert scoreboard.main([*args, "--only", "modbus_rtu,midi"]) == 1
    assert len(calls) == 3
    assert scoreboard.xml_result(results / "results_midi.xml") == scoreboard.result("PASS", "abc123")
    l1 = scoreboard.evidence_path(results, "midi", "l1.json")
    assert scoreboard.recorded_result(l1)["status"] == "FAIL"
    assert scoreboard.main([*args, "--only", "modbus_rtu"]) == 0
    assert not list((tmp_path / "docs").iterdir())


def test_own_model_requires_wired_independent_oracle(tmp_path):
    fixture(tmp_path)
    results = tmp_path / "test"
    row = scoreboard.catalogue(tmp_path / "PROTOCOLS.md")["2"]
    assert scoreboard.reviewed_oracle(row, {
        "decode": {"oracle": "uart"}, "oracle_author": "Independent session",
    }) == "Missing independent oracle test"
    assert scoreboard.reviewed_oracle(row, {
        "decode": {"oracle": "uart"}, "sigrok": [{"uart_format": True}],
    }) is None
    protocol(tmp_path, "modbus_rtu")
    junit(results, "modbus_rtu")
    report = scoreboard.markdown(scoreboard.scoreboard(tmp_path, results))
    assert "| Independent oracle |" in report
    assert "| Independent session |" in report


def test_sigrok_decoders_include_factory_analyzers():
    assert scoreboard.sigrok_decoders({"decode": {"analyzer": {"stack": "ir_rc5:polarity=active-high"}}}) == {"ir_rc5"}
    assert scoreboard.sigrok_decoders({"decode": {"analyzers": [{"stack": "dali"}, {"stack": "dali"}]}}) == {"dali"}
    assert scoreboard.sigrok_decoders({"decode": {"oracle": "factory_dcf77"}}) == set()
    assert scoreboard.sigrok_decoders({"sigrok": [{"stack": "uart,arm_itm"}]}) == {"uart", "arm_itm"}


def test_catalogue_aliases_name_existing_rows():
    rows = scoreboard.catalogue(scoreboard.ROOT / "PROTOCOLS.md")
    assert set(scoreboard.CATALOGUE_IDS.values()) <= set(rows)
