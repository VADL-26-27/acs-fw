#!/usr/bin/env bash
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="${ROOT:-$(cd "$HERE/../.." && pwd)}"
OUT="$ROOT/build/validation/sim_parity"

mkdir -p "$OUT"
rm -f "$OUT/ref_out.txt" "$OUT/c_out.txt"

"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror \
  -I"$ROOT/inc" \
  "$ROOT/src/acs_single.c" "$HERE/test_sim_parity.c" \
  -lm -o "$OUT/test_sim_parity"

"$OUT/test_sim_parity" > "$OUT/c_out.txt"

CMD="addpath('$HERE'); sim_parity_ref('$OUT/ref_out.txt');"
if command -v matlab >/dev/null 2>&1; then
  matlab -batch "$CMD"
elif command -v octave >/dev/null 2>&1; then
  octave --quiet --eval "$CMD"
else
  echo "MATLAB or Octave required" >&2
  exit 2
fi

python3 "$HERE/compare_outputs.py" "$OUT/ref_out.txt" "$OUT/c_out.txt"