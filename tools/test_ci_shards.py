# SPDX-License-Identifier: Apache-2.0
from collections import Counter
import shutil

import ci_shards


def assignments(matrix, simulator):
    return [
        name for shard in matrix["include"] if shard[simulator]
        for name in shard[simulator].split(",")
    ]


def test_matrix_assigns_each_protocol_once():
    matrix = ci_shards.build_matrix(ci_shards.ROOT)
    icarus = assignments(matrix, "icarus")
    verilator = assignments(matrix, "verilator")
    names = [path.stem for path in (ci_shards.ROOT / "protocols").glob("*.yaml")]
    assert Counter(icarus + verilator) == Counter(names)
    assert "nec_ir" in verilator
    assert max(shard["minutes"] for shard in matrix["include"]) < 120
    assert matrix == ci_shards.build_matrix(ci_shards.ROOT)


def test_matrix_includes_new_protocol_without_runtime_entry(tmp_path):
    (tmp_path / "tools").mkdir()
    shutil.copy(ci_shards.ROOT / "tools" / "proto_runtimes.json", tmp_path / "tools")
    (tmp_path / "protocols").mkdir()
    (tmp_path / "protocols" / "new_proto.yaml").touch()
    matrix = ci_shards.build_matrix(tmp_path)
    assert assignments(matrix, "icarus") == ["new_proto"]
    assert not assignments(matrix, "verilator")
