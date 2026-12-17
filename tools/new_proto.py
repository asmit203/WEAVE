#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Scaffold a WEAVE protocol and register its TODO bench hooks."""

import argparse
import re
from pathlib import Path
from tempfile import NamedTemporaryFile

ROOT = Path(__file__).resolve().parents[1]
SIGROK_PINS = {
    "async_nrz": "[TXD]",
    "sync_clocked": "[CS, SCK, MOSI, MISO]",
    "open_drain": "[SCL, SDA]",
    "pulse_time": "[IR_TX]",
    "line_coded_framed": "[TXD]",
    "parallel": "[WR_N]",
}
DEVICE_FALLBACK = '    raise AssertionError(f"unknown device model {m}")\n'


def protocol_name(value):
    if not re.fullmatch(r"[a-z][a-z0-9_]*", value):
        raise argparse.ArgumentTypeError("use a lowercase name such as lcd_8080")
    return value


def oracle_choice(value):
    if value != "model" and not re.fullmatch(r"sigrok:[a-z0-9][a-z0-9_-]*", value):
        raise argparse.ArgumentTypeError("use model or sigrok:<decoder>")
    return value


def render_yaml(template, name, family, oracle, key):
    header, inherited = template.split("# BEGIN INHERITED\n")
    _, body = inherited.split("# END INHERITED\n")
    header = re.sub(r"^name: .*", f'name: "{name}"', header, flags=re.M)
    title = name.replace("_", " ").title()
    header = header.replace('title: "TODO protocol title"', f'title: "{title}" # TODO: use the spec title')
    header = re.sub(r"^extends: .*\n", "", header, flags=re.M)
    header = header.replace(f'name: "{name}"\n', f'name: "{name}"\nextends: _templates/{family}\n')
    header = header.replace("oracle: model", f'oracle: "{oracle}"')
    body = body.replace("template_oracle", key).replace("template_device", key)
    if oracle.startswith("sigrok:"):
        decoder = oracle.split(":", 1)[1]
        body += (
            "  sigrok:\n"
            f"    - pins: {SIGROK_PINS[family]}  # TODO: use the decoder channel order\n"
            f'      stack: "{decoder}"    # TODO: configure decoder channel assignments/options\n'
            f'      ann: "{decoder}"      # TODO: choose the annotation filter\n'
            "      expect: []  # TODO: pin the annotations expected for the test vectors\n"
        )
    return (header + f"# TODO: override checks, lane config, pins and programs from\n"
            f"# protocols/_templates/{family}.yaml as required by the spec.\n" + body)


def replace_block(source, label, indent, block):
    """Remove a previous scaffold block without editing adjacent functions."""
    spacing = "" if indent else "\n\n"
    start = f"{spacing}{indent}# BEGIN {label}\n"
    end = f"{indent}# END {label}\n"
    if start in source:
        before, rest = source.split(start, 1)
        _, after = rest.split(end, 1)
        source = before + after
    return source, start + block + end


def render_bench(source, name, key, has_device):
    hooks = (
        f"def {key}_oracle(cap, params, **opts):\n"
        "    # TODO: decode captured pins against the spec (or use test.sigrok).\n"
        f'    raise AssertionError("TODO {name}: fill the protocol oracle in bench.py")\n'
        "\n\n"
        f'ORACLES["{key}"] = {key}_oracle\n'
    )
    if has_device:
        hooks += (
            "\n\n"
            f"def {key}_device(spec, params, data, evaluate):\n"
            "    # TODO: return a fixture with initial(), step(out) and got.\n"
            f'    raise AssertionError("TODO {name}: fill the bench device in bench.py")\n'
        )
    source, hooks = replace_block(source, f"factory hooks: {name}", "", hooks)
    source, dispatch = replace_block(source, f"factory device: {name}", "    ",
                                     f'    if m == "{key}":\n'
                                     f"        return {key}_device(spec, params, data, evaluate)\n")
    if has_device:
        if source.count(DEVICE_FALLBACK) != 1:
            raise ValueError("cannot locate make_device dispatch in sw/weavec/bench.py")
        source = source.replace(DEVICE_FALLBACK, dispatch + DEVICE_FALLBACK)
    return source.rstrip() + "\n" + hooks


def write_atomic(path, content):
    with NamedTemporaryFile(dir=path.parent, delete=False) as pending:
        temp = Path(pending.name)
    try:
        temp.write_bytes(content)
        temp.replace(path)
    finally:
        temp.unlink(missing_ok=True)


def generate(root, name, family, oracle, force):
    protocols = root / "protocols"
    target = protocols / f"{name}.yaml"
    bench = root / "sw" / "weavec" / "bench.py"
    # All invocations in this checkout share the bench's registries.
    lock = protocols / "._new_proto.lock"
    try:
        lock.touch(exist_ok=False)
    except FileExistsError:
        raise ValueError(f"another generator holds {lock}") from None
    try:
        template = (protocols / "_templates" / f"{family}.yaml").read_text(encoding="utf-8")
        source = bench.read_text(encoding="utf-8")
        if not force and (target.exists() or f"# BEGIN factory hooks: {name}\n" in source):
            raise ValueError(f"{name} already exists (YAML or bench hooks); use --force to overwrite")
        original = target.read_bytes() if target.exists() else None
        key = f"factory_{name}"
        yaml = render_yaml(template, name, family, oracle, key)
        has_device = "model: template_device" in template
        stubbed_bench = render_bench(source, name, key, has_device)
        write_atomic(target, yaml.encode("utf-8"))
        try:
            write_atomic(bench, stubbed_bench.encode("utf-8"))
        except OSError:
            if original is None:
                target.unlink()
            else:
                write_atomic(target, original)
            raise
    finally:
        lock.unlink()
    return has_device


def main(argv=None, root=ROOT):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", type=protocol_name)
    parser.add_argument("--family", required=True, choices=SIGROK_PINS)
    parser.add_argument("--oracle", default="model", type=oracle_choice)
    parser.add_argument("--force", action="store_true", help="replace the YAML and its scaffold hooks")
    args = parser.parse_args(argv)
    try:
        has_device = generate(root, args.name, args.family, args.oracle, args.force)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(f"Created protocols/{args.name}.yaml and registered the bench hooks in sw/weavec/bench.py")
    print("1. Fill the YAML timing, lane, program, test and evidence metadata for the spec.")
    if args.oracle.startswith("sigrok:"):
        print("2. Fill test.sigrok expectations, set SIGROK_REQUIRED=1 and remove or implement the decode TODO.")
    else:
        print("2. Implement the oracle TODO from the spec.")
    if has_device:
        print("   Implement the bench device TODO and check the fixture's pin and reply settings.")
    print(f"3. From test/, run make proto P={args.name}, then sweep the claimed roles and speeds.")
    print("4. Record the verified coverage and evidence level in the protocol status row.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
