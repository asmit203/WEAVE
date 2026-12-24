#!/bin/bash
# Local TT hardening environment matching tt-gds-action@ttihp27a:
# librelane 3.1.0 (pip) + ciel ihp-sg13 PDK at the CI commit + tt-support-tools.
set -e
unset PYTHONPATH
B=/foss/designs/.ttlocal
mkdir -p $B && cd $B
T0=$(date +%s)
if ! venv/bin/pip show librelane 2>/dev/null | grep -qx 'Version: 3.1.0'; then
  python3 -m venv venv
  venv/bin/pip install -q --upgrade pip
  venv/bin/pip install -q librelane==3.1.0
fi
echo "venv ok $(( $(date +%s) - T0 ))s: $(venv/bin/pip show librelane | grep Version)"
if [ ! -d tt ]; then git clone -q --depth 1 https://github.com/TinyTapeout/tt-support-tools tt; fi
venv/bin/pip install -q -r tt/requirements.txt
echo "tt ok $(( $(date +%s) - T0 ))s"
export PDK_ROOT=$B/pdk
venv/bin/ciel enable --pdk-family ihp-sg13g2 e73adb4045731ddec21634146d536380057f6a26 2>&1 | tail -3
du -sh $PDK_ROOT
echo "pdk ok $(( $(date +%s) - T0 ))s"
