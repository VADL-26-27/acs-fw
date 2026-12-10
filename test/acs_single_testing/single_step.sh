#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="${ROOT:-$(cd "$HERE/../.." && pwd)}"
OUT="$ROOT/build/validation/single_actuation"
mkdir -p "$OUT"
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -I"$ROOT/inc" \
  "$ROOT/src/acs_single.c" "$HERE/single_step.c" -lm -o "$OUT/single_step"
"$OUT/single_step" > "$OUT/c_out.txt"
rm -f "$OUT/ref_out.txt"
CMD="addpath('$HERE'); single_step_ref('$OUT/ref_out.txt');"
if command -v matlab >/dev/null 2>&1; then
  matlab -batch "$CMD"
elif command -v octave >/dev/null 2>&1; then
  octave --quiet --eval "$CMD"
else
  echo 'MATLAB or Octave required' >&2; exit 2
fi
python3 "$HERE/compare_outputs.py" "$OUT/ref_out.txt" "$OUT/c_out.txt"
