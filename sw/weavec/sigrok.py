# SPDX-License-Identifier: Apache-2.0
"""Upstream sigrok protocol decoders as independent oracles (test.sigrok).

Each entry of a protocol's test.sigrok list:
  pins:     [SIG, ...]        captured output signals, sigrok channels 0.. in order
  invert:   true              invert the levels first (inverted lines, e.g. SBUS)
  resample: N                 keep every Nth clock (some decoders need a round
                              number of samples per microsecond)
  time_scaled: true           undo sim_scale before resampling (N must be a
                              multiple of sim_scale)
  when: {bits: 8}             run only when these protocol parameters match
  stack:    "uart:rx=0:baudrate={baud},midi"   decoder stack (-P); {name} takes a
                              protocol param, {baud} the nominal bit rate
  ann:      "midi"            annotation filter (-A)
  match:    regex             only output lines matching it are compared (group 1
                              if the regex has a group)
  expect:   [...]             the matched lines, in order; "line" = the UART bytes
                              the test sends, as the uart decoder prints them;
                              "messages" = every message element in decimal
  forbid:   regex             no output line may match (default: error words)

The executable is $SIGROK_CLI (with LD_LIBRARY_PATH / SIGROKDECODE_DIR as the
install needs). Without it the check is skipped and says so, unless
$SIGROK_REQUIRED is set.
"""

import os
import re
import subprocess
import tempfile
from pathlib import Path

CLK_HZ = 60_000_000
FORBID = r"(?i)error|invalid|should be|too long|too short|not 0x55|incorrect|wrong"


def bit_rate(params):
    clocks = params["div"] / 256 if "div" in params else params.get("period")
    return round(CLK_HZ / clocks) if clocks else 0


def check(spec, cap, params, vectors=None):
    if any(params[key] != value for key, value in spec.get("when", {}).items()):
        return f"sigrok {spec['stack']}: not selected for these parameters"
    exe = os.environ.get("SIGROK_CLI")
    stack = spec["stack"].format(**params, baud=bit_rate(params))
    if not exe:
        assert not os.environ.get("SIGROK_REQUIRED"), "SIGROK_CLI is not set"
        return f"sigrok {stack}: SKIPPED (set SIGROK_CLI)"
    pins = spec.get("pins") or [spec["pin"]]
    step = int(spec.get("resample", 1))
    chans = [cap[p][::step] for p in pins]
    if spec.get("invert"):
        chans = [[1 - v for v in c] for c in chans]
    n = min(len(c) for c in chans)
    raw = bytes(sum(c[i] << k for k, c in enumerate(chans)) for i in range(n))
    with tempfile.TemporaryDirectory() as tmp:
        f = Path(tmp) / "cap.bin"
        f.write_bytes(raw)
        if os.environ.get("SIGROK_KEEP"):
            Path(os.environ["SIGROK_KEEP"]).write_bytes(raw)
        cmd = [exe, "-i", str(f), "-I", f"binary:numchannels={len(pins)}:samplerate={CLK_HZ // step}",
               "-P", stack]
        if spec.get("ann"):
            cmd += ["-A", spec["ann"]]
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, f"sigrok-cli failed: {r.stderr.strip()}"
    lines = [ln.partition(": ")[2].strip() for ln in r.stdout.splitlines() if ": " in ln]
    bad = [ln for ln in lines if re.search(spec.get("forbid", FORBID), ln)]
    assert not bad, f"decoder reported {bad[:5]}"
    if spec.get("match"):
        rx = re.compile(spec["match"])
        lines = [m.group(1) if rx.groups else m.group(0) for m in map(rx.search, lines) if m]
    exp = spec.get("expect")
    if exp == "line":                    # the UART bytes the test sends (no breaks)
        exp = [f"{v:02X}" for v in vectors.line if v >= 0]
    elif exp == "messages":              # every message element, in decimal
        exp = [str(v) for m in vectors.messages for v in m]
    if exp is not None:
        exp = [str(e) for e in exp]
        assert lines == exp, f"decoded {lines}, expected {exp}"
    else:
        assert lines, "decoder produced no output"
    if os.environ.get("SIGROK_SHOW"):
        return f"sigrok {stack}: " + " | ".join(lines)
    return f"sigrok {stack}: {len(lines)} annotations match"


def _add_extra_decoder_path():
    """Allow private decoder modules alongside the SIGROKDECODE_DIR install."""
    extra = os.environ.get("SIGROKDECODE_EXTRA_DIR")
    if extra:
        current = os.environ.get("PYTHONPATH")
        os.environ["PYTHONPATH"] = os.pathsep.join((extra, current)) if current else extra


_add_extra_decoder_path()
