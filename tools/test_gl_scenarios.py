# SPDX-License-Identifier: Apache-2.0
"""Regression checks for raw and binary gate evidence provenance."""
import xml.etree.ElementTree as ET

import pytest

from tools import gate_powerup, gl_scenarios


def junit(path, *, failure=False, **attributes):
    suite = ET.Element("testsuite", attributes)
    case = ET.SubElement(suite, "testcase", name="test_proto", sim_time_ns="123")
    if failure:
        ET.SubElement(case, "failure", message="Cannot convert X")
    ET.ElementTree(suite).write(path)


def test_binary_pass_keeps_raw_failure(tmp_path):
    raw = tmp_path / "results_gl_uart.xml"
    binary = tmp_path / "binary_uart__all0.xml"
    junit(raw, failure=True, weave_gl_sha256="submitted")
    junit(binary, scenario="uart", powerup_seed="all0", weave_gl_sha256="submitted")
    report = gl_scenarios.report(tmp_path, binary_dir=tmp_path)
    assert "| `uart` | FAIL | 1/1 | 123.000 |" in report
    assert "| `uart` | PASS |" in report
    assert gate_powerup.result_status(binary, "uart", "all0", "submitted") == "PASS"
    assert gate_powerup.result_status(binary, "uart", "all1", "submitted") is None
    assert gate_powerup.result_status(binary, "uart", "all0", "other") is None


def test_binary_evidence_must_match_the_raw_layout(tmp_path):
    junit(tmp_path / "results_gl_uart.xml", weave_gl_sha256="submitted")
    junit(tmp_path / "binary_uart__2401.xml", scenario="uart", powerup_seed="2401", weave_gl_sha256="other")
    with pytest.raises(ValueError, match="Invalid binary power-up evidence"):
        gl_scenarios.report(tmp_path, binary_dir=tmp_path)


def test_binary_xml_cannot_be_loaded_as_a_raw_gate_result(tmp_path):
    junit(tmp_path / "results_gl_uart.xml", scenario="uart", powerup_seed="all0", weave_gl_sha256="submitted")
    with pytest.raises(ValueError, match="cannot be reported as raw"):
        gl_scenarios.report(tmp_path)
