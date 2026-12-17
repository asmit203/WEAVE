#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail

# libsigrokdecode discovers decoders in SIGROKDECODE_DIR.
decoders=$(mktemp -d "$RUNNER_TEMP/sigrok-decoders.XXXXXX")
cp -a /usr/share/libsigrokdecode/decoders/. "$decoders/"
fetch_decoder() {
  local decoder=$1 revision=$2 file
  shift 2
  mkdir -p "$decoders/$decoder"
  for file in __init__.py pd.py "$@"; do
    curl --fail --silent --show-error --location --retry 3 \
      "https://raw.githubusercontent.com/sigrokproject/libsigrokdecode/$revision/decoders/$decoder/$file" \
      --output "$decoders/$decoder/$file"
  done
}
fetch_decoder xy2-100 483b0915765af398d5d579a03d431e598c017757
fetch_decoder ir_sirc a9e9573999e59154192a73dda0e9ad36868d6fbe lists.py
fetch_decoder sae_j1850_vpw df3a4a3bd1763324765f53932d878525a4a20102

# Keep the packaged common helpers and supply the newer names where needed.
helper="$decoders/common/srdhelper/__init__.py"
if [[ ! -f "$helper" ]]; then
  helper="$decoders/common/srdhelper.py"
fi
test -f "$helper"
cat >> "$helper" <<'PY'

if "bitpack_lsb" not in globals():
    def bitpack_lsb(bits, index=None):
        values = bits if index is None else (entry[index] for entry in bits)
        return bitpack(values)

if "bitpack_msb" not in globals():
    def bitpack_msb(bits, index=None):
        return bitpack_lsb(reversed(tuple(bits)), index)
PY

export SIGROKDECODE_DIR="$decoders"
for decoder in xy2-100 ir_sirc sae_j1850_vpw; do
  sigrok-cli -P "$decoder" --show
done
echo "SIGROKDECODE_DIR=$decoders" >> "$GITHUB_ENV"
