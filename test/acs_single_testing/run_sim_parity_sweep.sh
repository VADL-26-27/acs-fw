#!/usr/bin/env bash
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="${ROOT:-$(cd "$HERE/../.." && pwd)}"
OUT="$ROOT/build/validation/sim_parity_sweep"

mkdir -p "$OUT"
rm -f "$OUT/ref_sweep.txt" "$OUT/c_sweep.txt"

"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror \
  -I"$ROOT/inc" \
  "$ROOT/src/acs_single.c" "$HERE/test_acs_single_expanded.c" \
  -lm -o "$OUT/test_acs_single_expanded"

"$OUT/test_acs_single_expanded"

cat > "$OUT/sweep_driver.c" <<'EOF'
#include "acs_single.h"
#include "acs_single_types.h"
#include <stdio.h>

int main(void) {
    ACSSingleParams p;
    ACSSingleState s;
    ACSSingleInfo info;
    acs_single_default_params(&p);
    acs_single_init_state(&s);

    ACSSingleMeasurement cases[3] = {
        { .t = 1.00f, .h = 250.0f, .v = 80.0f, .p = 0.0f, .accel = -12.0f, .delta_s = 0.0f, .motor_cutoff = false, .fault = false },
        { .t = 1.05f, .h = 300.0f, .v = 95.0f, .p = 8.0f, .accel = -12.0f, .delta_s = 0.0f, .motor_cutoff = true,  .fault = false },
        { .t = 1.10f, .h = 304.0f, .v = 92.0f, .p = 0.0f, .accel = -12.0f, .delta_s = 0.0f, .motor_cutoff = true,  .fault = false }
    };
    const char *names[3] = { "low_speed_out", "in_window_pos_roll", "hold_after_select" };

    for (int i = 0; i < 3; ++i) {
        ACSSingleOutput o = acs_single_step(&cases[i], &s, &p, &info);
        printf("%s d_cmd %.9g apo_pred %.9g fault %d\n",
               names[i], (double)o.d_cmd, (double)o.apo_pred, (int)o.fault);
    }
    return 0;
}
EOF

"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror \
  -I"$ROOT/inc" \
  "$ROOT/src/acs_single.c" "$OUT/sweep_driver.c" \
  -lm -o "$OUT/sweep_driver"

"$OUT/sweep_driver" > "$OUT/c_sweep.txt"

CMD="addpath('$HERE'); sim_parity_sweep_ref('$OUT/ref_sweep.txt');"
if command -v matlab >/dev/null 2>&1; then
  matlab -batch "$CMD"
elif command -v octave >/dev/null 2>&1; then
  octave --quiet --eval "$CMD"
else
  echo "MATLAB or Octave required" >&2
  exit 2
fi

python3 - "$OUT/ref_sweep.txt" "$OUT/c_sweep.txt" <<'PY'
import math, sys
from pathlib import Path

ref_lines = Path(sys.argv[1]).read_text().splitlines()
act_lines = Path(sys.argv[2]).read_text().splitlines()
assert len(ref_lines) == len(act_lines), f"Line mismatch: {len(ref_lines)} vs {len(act_lines)}"

ok_all = True
for r_line, a_line in zip(ref_lines, act_lines):
    r_parts = r_line.split()
    a_parts = a_line.split()
    assert r_parts[0] == a_parts[0]
    name = r_parts[0]
    r_cmd, r_apo, r_flt = float(r_parts[2]), float(r_parts[4]), int(r_parts[6])
    a_cmd, a_apo, a_flt = float(a_parts[2]), float(a_parts[4]), int(a_parts[6])

    cmd_ok = (math.isnan(r_cmd) and math.isnan(a_cmd)) or abs(r_cmd - a_cmd) <= 1e-4
    apo_ok = (math.isnan(r_apo) and math.isnan(a_apo)) or abs(r_apo - a_apo) <= 1e-2
    flt_ok = (r_flt == a_flt)
    case_ok = cmd_ok and apo_ok and flt_ok
    ok_all &= case_ok
    print(f"{name:22} cmd=({a_cmd:.6g} vs {r_cmd:.6g}) apo=({a_apo:.6g} vs {r_apo:.6g}) -> {'OK' if case_ok else 'FAIL'}")

sys.exit(0 if ok_all else 1)
PY