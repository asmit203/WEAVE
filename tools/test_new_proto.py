# SPDX-License-Identifier: Apache-2.0
"""Exercise the factory against a private checkout with the real bench dispatch."""

import importlib.util
import shutil
import sys

import pytest

from tools import new_proto

sys.path.insert(0, str(new_proto.ROOT / "sw" / "weavec"))
import weavec  # noqa: E402


@pytest.fixture
def repo(tmp_path):
    shutil.copytree(new_proto.ROOT / "protocols", tmp_path / "protocols")
    bench = tmp_path / "sw" / "weavec" / "bench.py"
    bench.parent.mkdir(parents=True)
    shutil.copyfile(new_proto.ROOT / "sw" / "weavec" / "bench.py", bench)
    return tmp_path, bench


def load_bench(path):
    spec = importlib.util.spec_from_file_location("generated_bench", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("family,timing", [
    ("async_nrz", {"period": 48}),
    ("sync_clocked", {"half": 4}),
    ("open_drain", {"half": 244}),
    ("pulse_time", {"div": 8448}),
    ("line_coded_framed", {"period": 80}),
    ("parallel", {"phase_cycles": 32}),
])
def test_family_scaffold(repo, family, timing, capsys):
    root, bench_path = repo
    assert new_proto.main(["example_bus", "--family", family], root) == 0
    assert "make proto P=example_bus" in capsys.readouterr().out
    path = root / "protocols" / "example_bus.yaml"
    compiled = weavec.load(path)
    swept = weavec.load(path, timing)
    assert swept.params.items() >= timing.items()
    assert compiled.spec["name"] == "example_bus"
    assert compiled.spec["title"] == "Example Bus"
    assert compiled.spec["family"] == family
    assert {"roles", "speeds", "oracle", "faults"} <= compiled.spec.keys()
    test = compiled.spec["test"]
    bench = load_bench(bench_path)
    assert test["decode"]["oracle"] == "factory_example_bus"
    with pytest.raises(AssertionError, match="TODO example_bus: fill the protocol oracle"):
        bench.run_oracle(test["decode"], {}, compiled.params)
    if family in {"sync_clocked", "open_drain"}:
        assert test["device"]["model"] == "factory_example_bus"
        with pytest.raises(AssertionError, match="TODO example_bus: fill the bench device"):
            bench.make_device(test["device"], compiled.params, [], weavec.evaluate)


def test_sigrok_and_quoted_yaml_name(repo):
    root, _ = repo
    new_proto.main(["on", "--family", "async_nrz", "--oracle", "sigrok:uart"], root)
    compiled = weavec.load(root / "protocols" / "on.yaml")
    assert compiled.spec["name"] == "on"
    assert compiled.spec["oracle"] == "sigrok:uart"
    assert compiled.spec["test"]["sigrok"] == [
        {"pins": ["TXD"], "stack": "uart", "ann": "uart", "expect": []},
    ]


def test_refuse_overwrite_and_force(repo, capsys):
    root, bench_path = repo
    args = ["example_bus", "--family", "sync_clocked"]
    new_proto.main(args, root)
    new_proto.main(["other_bus", "--family", "open_drain"], root)
    path = root / "protocols" / "example_bus.yaml"
    path.write_text("# user edits\n", encoding="utf-8")
    saved_bench = bench_path.read_bytes()
    with pytest.raises(SystemExit, match="2"):
        new_proto.main(args, root)
    assert "already exists" in capsys.readouterr().err
    assert path.read_text(encoding="utf-8") == "# user edits\n"
    assert bench_path.read_bytes() == saved_bench

    new_proto.main(["example_bus", "--family", "async_nrz", "--force"], root)
    generated = bench_path.read_text(encoding="utf-8")
    assert generated.count('ORACLES["factory_example_bus"]') == 1
    assert "factory_example_bus_device" not in generated
    assert "factory_other_bus_device" in generated
    assert weavec.load(path).spec["family"] == "async_nrz"


@pytest.mark.parametrize("name,oracle", [("../escape", "model"), ("valid", "sigrok:uart,modbus")])
def test_invalid_arguments_leave_repo_untouched(repo, name, oracle):
    root, bench_path = repo
    original = bench_path.read_bytes()
    with pytest.raises(SystemExit, match="2"):
        new_proto.main([name, "--family", "async_nrz", "--oracle", oracle], root)
    assert bench_path.read_bytes() == original
    assert not (root / "protocols" / f"{name}.yaml").exists()
