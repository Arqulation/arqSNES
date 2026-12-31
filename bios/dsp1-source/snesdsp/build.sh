#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
# Builds the SNES DSP-1 program: dsp1.bin (DSP-1 and 1A) and dsp1b.bin (DSP-1B), 8,192 bytes each, the files emulators load as dsp1.rom and dsp1b.rom. Usage: build.sh [outdir]   (default: snesdsp/prebuilt)
# KEEP_ELF=<dir> keeps a label file of each (the pins check reads it; there is no ELF for this processor).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(dirname "$here")"
out="${1:-$here/prebuilt}"
tmp="$(mktemp -d)"
trap 'find "${tmp:?}" -mindepth 1 -delete; rmdir "$tmp"' EXIT
python3 -I "$here/gen_tables.py" "$tmp/tables.inc"
mkdir -p "$out"
for name in dsp1 dsp1b; do
  rev=0; [ "$name" = dsp1b ] && rev=1
  python3 -I "$root/tools/upd7725/asm.py" "$here/dsp.s" -I "$tmp" -D "REV_B=$rev" --symbols "$tmp/$name.sym" -o "$out/$name.bin" >/dev/null
  if [ -n "${KEEP_ELF:-}" ]; then
    mkdir -p "$KEEP_ELF"
    sed -n 's/^code \([0-9a-f]*\) \(.*\)$/al \1 .\2/p' "$tmp/$name.sym" > "$KEEP_ELF/$name.lbl"
  fi
done
ls -l "$out"/dsp1.bin "$out"/dsp1b.bin
