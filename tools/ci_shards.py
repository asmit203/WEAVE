# SPDX-License-Identifier: Apache-2.0
"""Balance the CI protocol matrix using local wall-clock estimates in proto_runtimes.json."""

import argparse
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SHARD_COUNT = 16


def build_matrix(root):
    names = sorted(path.stem for path in (root / "protocols").glob("*.yaml"))
    if not names:
        raise ValueError("No protocols found")
    runtimes = json.loads((root / "tools" / "proto_runtimes.json").read_text(encoding="utf-8"))
    by_name = {name: runtimes["protocols"].get(name, runtimes["default"]) for name in names}
    shards = [
        {"shard": index, "minutes": 0, "icarus": [], "verilator": []}
        for index in range(1, min(SHARD_COUNT, len(names)) + 1)
    ]
    # Place the longest remaining run on the lightest shard. Break ties by name and shard ID.
    for name in sorted(names, key=lambda name: (-by_name[name]["minutes"], name)):
        runtime = by_name[name]
        shard = min(shards, key=lambda shard: (shard["minutes"], shard["shard"]))
        shard[runtime["simulator"]].append(name)
        shard["minutes"] += runtime["minutes"]
    return {"include": [
        {**shard, "icarus": ",".join(shard["icarus"]), "verilator": ",".join(shard["verilator"])}
        for shard in shards
    ]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="emit a GitHub Actions matrix")
    args = parser.parse_args()
    matrix = build_matrix(ROOT)
    if args.json:
        print(json.dumps(matrix, separators=(",", ":")))
    else:
        for shard in matrix["include"]:
            groups = [f"{sim}: {shard[sim]}" for sim in ("icarus", "verilator") if shard[sim]]
            print(f"{shard['shard']:2}  ~{shard['minutes']:2} min  " + " | ".join(groups))


if __name__ == "__main__":
    main()
