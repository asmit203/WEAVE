#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Harden a TT project locally, the same way tt-gds-action@ttihp27a does in CI:
#   LibreLane 3.1.0rc1 in its own Docker image (ghcr.io/librelane/librelane:3.1.0rc1),
#   IHP PDK from ciel at commit e73adb40 (same as CI), tt-support-tools user config.
#
# One-time setup (inside the IIC-OSIC-TOOLS container, writes /foss/designs/.ttlocal):
#   bash tools/setup_local_harden.sh
#   docker pull ghcr.io/librelane/librelane:3.1.0rc1          (on the host)
#
# Usage (host, Git Bash): tools/harden_local.sh <project dir under DESIGNS>
#   e.g. tools/harden_local.sh asmit/weave
# The project dir must contain src/, info.yaml and a copy of tt-support-tools in tt/.
# Results: <project>/runs/wokwi (metrics in runs/wokwi/final/metrics.json).
set -euo pipefail

DESIGNS_HOST=${DESIGNS_HOST:-D:/silicon/design/eda/designs}   # host folder mounted at /foss/designs
CONTAINER=${IIC_CONTAINER:-iic-osic-tools_2612}                 # has the .ttlocal venv
IMAGE=ghcr.io/librelane/librelane:3.1.0rc1
PROJ=$1
P=/foss/designs/$PROJ
PDK_ROOT=/foss/designs/.ttlocal/pdk

# 1. TT user config (die size, pins, sources) -> src/config_merged.json
docker exec "$CONTAINER" bash -lc "unset PYTHONPATH; cd $P && \
  /foss/designs/.ttlocal/venv/bin/python tt/tt_tool.py --create-user-config --pdk ihp-sg13cmos5l" \
  2>&1 | grep -v '^\[INFO\] Final'

# 2. LibreLane in its own image (what --dockerized does in CI); tt_tool makes a fresh run dir first
rm -rf "$DESIGNS_HOST/$PROJ/runs/wokwi"; mkdir -p "$DESIGNS_HOST/$PROJ/runs/wokwi"
MSYS_NO_PATHCONV=1 docker run --rm \
  -v "$DESIGNS_HOST:/foss/designs" -w "$P" \
  -e PDK_ROOT=$PDK_ROOT -e CI=1 \
  "$IMAGE" python3 -m librelane --pdk-root $PDK_ROOT --pdk ihp-sg13cmos5l \
  --run-tag wokwi --force-run-dir runs/wokwi --hide-progress-bar src/config_merged.json
