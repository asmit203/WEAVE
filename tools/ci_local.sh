#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Run the whole GitHub Actions flow locally (test.yaml + gds.yaml: gds,
# precheck, gl_test), with the same tool versions as CI:
#   LibreLane 3.1.0rc1 image + ciel PDK e73adb40 (tools/harden_local.sh),
#   tt-support-tools precheck, cocotb in the IIC-OSIC-TOOLS container.
# GitHub Actions is the final stamp at milestones only (tag milestone-*).
#
# Usage (host, Git Bash):  tools/ci_local.sh [--fast | --no-harden | --signoff] [--committed] [project dir under DESIGNS]
#   --fast       tests only (ISA check, unit tests, cocotb RTL, lockstep, blocks): ~5 min
#   --no-harden  reuse the last harden; run precheck + gate-level test on it
#   --signoff   harden, metrics, submission, then precheck and top-level gate test
#   (default)    everything: ~40 min (incl. gate-level protocols)
#   --committed  test HEAD only (git archive), not the working tree: use it
#                before a milestone tag, so uncommitted work cannot leak in
# Default project dir: asmit/m3. Parallel sessions: give each its own dir
# (asmit/m3_<name>); it is created on first use. The working tree (tracked +
# untracked, not ignored) or HEAD (--committed) is copied into it first.
set -uo pipefail

MODE=full; SRC=tree
while [ $# -gt 0 ]; do case "$1" in
  --fast) MODE=fast; shift ;; --no-harden) MODE=noharden; shift ;; --committed) SRC=head; shift ;;
  --signoff) MODE=signoff; shift ;;   # harden + metrics + submission + precheck + GL test.py only
  *) break ;; esac; done
PROJ=${1:-asmit/m3}
DESIGNS_HOST=${DESIGNS_HOST:-D:/silicon/design/eda/designs}
CONTAINER=${IIC_CONTAINER:-iic-osic-tools_2612}
P=/foss/designs/$PROJ
L=/foss/designs/.ttlocal
REPO=$(git rev-parse --show-toplevel)
LOG=$DESIGNS_HOST/$PROJ/ci_local
SEED=${SEED:-$RANDOM$RANDOM}
declare -a NAMES RES
FAIL=0

c() { MSYS_NO_PATHCONV=1 docker exec "$CONTAINER" bash -lc "unset PYTHONPATH; $1"; }
step() {   # step <name> <log file> <command...>
  local name=$1 log=$2; shift 2
  local t0=$(date +%s)
  printf '%-22s ' "$name"
  if "$@" > "$LOG/$log" 2>&1; then r=PASS; else r=FAIL; FAIL=1; fi
  printf '%s  %ss  (%s)\n' "$r" $(( $(date +%s) - t0 )) "$LOG/$log"
  NAMES+=("$name"); RES+=("$r")
}

# ---------------------------------------------------------------- sync
# Each session can use its own copy (e.g. asmit/m3_<name>): a new folder gets
# tt/ (tt-support-tools) copied from asmit/m3, then the repo files below.
if [ ! -d "$DESIGNS_HOST/$PROJ/tt" ]; then
  [ -d "$DESIGNS_HOST/asmit/m3/tt" ] || { echo "no tt/ to copy (need $DESIGNS_HOST/asmit/m3/tt)"; exit 2; }
  mkdir -p "$DESIGNS_HOST/$PROJ" && cp -r "$DESIGNS_HOST/asmit/m3/tt" "$DESIGNS_HOST/$PROJ/"
  echo "== new project copy $PROJ"
fi
mkdir -p "$LOG"
if [ "$SRC" = head ]; then
  (cd "$REPO" && git archive HEAD) | tar -xf - -C "$DESIGNS_HOST/$PROJ"
  REV=$(cd "$REPO" && git rev-parse --short HEAD)
else
  (cd "$REPO" && git ls-files -co --exclude-standard -z | tar --null -T - -cf - | tar -xf - -C "$DESIGNS_HOST/$PROJ")
  REV=$(cd "$REPO" && git describe --always --dirty)
fi
echo "== ci_local $MODE: $REV ($SRC) -> $PROJ (lockstep seed $SEED)"

# ---------------------------------------------------------------- test.yaml
if [ "$MODE" != noharden ] && [ "$MODE" != signoff ]; then
  step "ISA tables"     isa.log      c "cd $P && python3 tools/gen_isa.py --check"
  step "Config tables"  cfgmap.log   c "cd $P && python3 tools/gen_cfg.py --check"
  step "unit (sw/)"     unit.log     c "cd $P && python3 -m pytest -q sw"
  step "cocotb RTL"     rtl.log      c "cd $P/test && rm -rf sim_build results.xml && make && python3 -m cocotb_tools.check_results results.xml"
  step "lockstep"       lockstep.log c "cd $P/test && SEED=$SEED ROUNDS=40 COCOTB_RESULTS_FILE=results_lockstep.xml make COCOTB_TEST_MODULES=test_lockstep && python3 -m cocotb_tools.check_results results_lockstep.xml"
  step "block tests"    blocks.log   c "cd $P && python3 test/blocks/run_blocks.py"
  step "protocols"      proto.log    c "cd $P/test && for p in ../protocols/*.yaml; do make proto P=\$(basename \$p .yaml) || exit 1; done"
  step "scoreboard count" scoreboard.log c "
    sigrok_root=/foss/designs/asmit/m4_family/sigrok/root/usr
    if [ -z \"\${SIGROK_CLI:-}\" ] && ! command -v sigrok-cli >/dev/null && [ -x \"\$sigrok_root/bin/sigrok-cli\" ]; then
      export SIGROK_CLI=\"\$sigrok_root/bin/sigrok-cli\"
      export SIGROKDECODE_DIR=\"\$sigrok_root/share/libsigrokdecode/decoders\"
      export LD_LIBRARY_PATH=\"\$sigrok_root/lib/x86_64-linux-gnu\${LD_LIBRARY_PATH:+:\$LD_LIBRARY_PATH}\"
    fi
    cd $P && python3 tools/scoreboard.py --check --run --commit '$REV'"
  step "UART framing and baud rates" uart.log c "cd $P/test && make uart-check uart-slow-check"
  step "SPI modes and slots" spi.log c "cd $P/test && make spi-check"
  step "SPI target and flash" spi_family.log c "cd $P/test && make spi-family-check"
fi
[ "$MODE" = fast ] && { echo "== $([ $FAIL = 0 ] && echo ALL PASS || echo FAILED)"; exit $FAIL; }

# ---------------------------------------------------------------- gds.yaml: gds
if [ "$MODE" = full ] || [ "$MODE" = signoff ]; then
  step "harden"         harden.log   bash "$REPO/tools/harden_local.sh" "$PROJ"
fi
metrics() {
  python - "$DESIGNS_HOST/$PROJ/runs/wokwi/final/metrics.json" <<'EOF'
import json, sys
m = json.load(open(sys.argv[1]))
g = lambda k: m.get(k, "n/a")
print(f"util {g('design__instance__utilization')}  setup ws {g('timing__setup__ws')}  hold ws {g('timing__hold__ws')}")
print(f"setup vio {g('timing__setup_vio__count')}  hold vio {g('timing__hold_vio__count')}  DRC {g('route__drc_errors')}  "
      f"LVS {g('design__lvs_error__count')}  antenna {g('antenna__violating__nets')}")
print(f"max slew {g('design__max_slew_violation__count')}  max capacitance {g('design__max_cap_violation__count')}")
fails = [k for k in ("timing__setup_vio__count", "timing__hold_vio__count", "route__drc_errors",
                     "design__lvs_error__count", "antenna__violating__nets") if m.get(k, 1) != 0]
sys.exit(1 if fails else 0)
EOF
}
step "signoff metrics"  metrics.log  metrics
# pdk.json + final/commit_id.json: tt_tool --harden writes them in CI; harden_local.sh
# runs LibreLane directly, so write them here the same way (tt/project.py harden())
# (written from the host: runs/ is owned by the LibreLane image's root user)
COMMIT=$(cd "$REPO" && git rev-parse HEAD)
printf '{\n  "app": "Tiny Tapeout local (ci_local.sh)",\n  "repo": "local",\n  "commit": "%s",\n  "workflow_url": null\n}\n' \
  "$COMMIT" > "$DESIGNS_HOST/$PROJ/runs/wokwi/final/commit_id.json"
step "tt submission"    submission.log c "cd $P/tt && $L/venv/bin/python -c \"import json; from tech import tech_map; from librelane_utils import write_pdk_json; r = json.load(open('../runs/wokwi/resolved.json')); write_pdk_json(tech_map['ihp-sg13cmos5l'], r, '../runs/wokwi/pdk.json')\" && cd $P && rm -rf tt_submission && $L/venv/bin/python tt/tt_tool.py --print-warnings --pdk ihp-sg13cmos5l && $L/venv/bin/python tt/tt_tool.py --print-stats --pdk ihp-sg13cmos5l && $L/venv/bin/python tt/tt_tool.py --create-tt-submission --pdk ihp-sg13cmos5l && ls tt_submission"

# ---------------------------------------------------------------- gds.yaml: precheck
precheck() { c "
  if [ ! -x $L/precheck-venv/bin/python ]; then
    python3 -m venv $L/precheck-venv && $L/precheck-venv/bin/pip install -q -r $P/tt/precheck/requirements.txt
  fi
  cd $P/tt/precheck && PDK_ROOT=$L/pdk PDK=ihp-sg13cmos5l $L/precheck-venv/bin/python precheck.py \
    --gds $P/tt_submission/*.gds* --tech ihp-sg13cmos5l"; }

# ---------------------------------------------------------------- gds.yaml: gl_test
gl_top() { c "cd $P/test && cp ../tt_submission/*.v gate_level_netlist.v && make clean >/dev/null && GATES=yes PDK=ihp-sg13cmos5l PDK_ROOT=$L/pdk make $* && python3 -m cocotb_tools.check_results results.xml"; }
if [ "$MODE" = signoff ]; then
  (FAIL=0; step "precheck" precheck.log precheck; exit "$FAIL") > "$LOG/precheck.summary" &
  precheck_pid=$!
  step "gate-level test" gl.log gl_top FST=-none
  wait "$precheck_pid" || FAIL=1
  cat "$LOG/precheck.summary"
else
  step "precheck" precheck.log precheck
  step "gate-level test" gl.log gl_top
fi
# Not in gds.yaml: every protocol on the same netlist (~4-5 min for uart / spi / i2c)
if [ "$MODE" != signoff ]; then   # signoff: protocol suites run per design-set row elsewhere
step "gate-level protocols" gl_proto.log c "cd $P/test && for p in ../protocols/*.yaml; do q=\$(basename \$p .yaml); \
  GATES=yes PDK=ihp-sg13cmos5l PDK_ROOT=$L/pdk make -B COCOTB_TEST_MODULES=test_proto COCOTB_RESULTS_FILE=results_gl_\$q.xml PROTO=\$q \
  && python3 -m cocotb_tools.check_results results_gl_\$q.xml || exit 1; done"

step "gate-level SPI modes" gl_spi.log c "cd $P/test && GATES=yes PDK=ihp-sg13cmos5l PDK_ROOT=$L/pdk make spi-check"
step "gate-level UART" gl_uart.log c "cd $P/test && GATES=yes PDK=ihp-sg13cmos5l PDK_ROOT=$L/pdk make uart-check"
step "gate-level SPI family" gl_spi_family.log c "cd $P/test && GATES=yes PDK=ihp-sg13cmos5l PDK_ROOT=$L/pdk make spi-family-check"
fi

echo "== metrics:"; sed 's/^/   /' "$LOG/metrics.log"
echo "== $([ $FAIL = 0 ] && echo 'ALL PASS: ready for a milestone push (git tag milestone-<name> && git push --tags)' || echo FAILED)"
exit $FAIL
