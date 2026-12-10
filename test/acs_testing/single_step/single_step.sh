#!/usr/bin/env bash
# Single-step check: ONE acs_mpc_step call on a fresh state, MATLAB/Octave reference vs C, same inputs.
#
#   EDIT THE INPUTS BELOW, or override per run:   H=1000 V=95 ./test/single_step.sh
#   (NaN and Inf are accepted, e.g. H=NaN to exercise the bad-input path)
set -euo pipefail

# ======================= INPUTS (ACSMeasurement, SI units) =======================
: "${T:=0.0}"          # t        monotonic time [s]
: "${H:=1000}"         # h        altitude AGL [m]
: "${V:=95}"           # v        vertical velocity, + up [m/s]
: "${P_ROLL:=0.5}"     # p        roll rate [rad/s]   (only picks fin direction; |p| > 2*pi flips sign)
: "${DELTA_S:=0.0}"    # delta_s  measured fin angle [rad]
: "${C:=1.0}"          # c        drag correction factor [-], must be > 0
: "${H_TGT:=NaN}"      # (param)  target apogee AGL [m]; NaN = default 4250 ft = 1295.4 m
# =================================================================================

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ -z "${ROOT:-}" ]]; then                       # find the project root: nearest parent holding inc/ and src/
  ROOT="$HERE"
  while [[ "$ROOT" != "/" && ! ( -d "$ROOT/inc" && -d "$ROOT/src" ) ]]; do ROOT="$(dirname "$ROOT")"; done
  [[ -d "$ROOT/inc" && -d "$ROOT/src" ]] || { echo "ERROR: no parent folder of $HERE has inc/ and src/; set ROOT=..." >&2; exit 2; }
fi
INC="$ROOT/inc"; SRC="$ROOT/src"; SIM="$ROOT/sim"; OUT="$ROOT/build/validation"
CC="${CC:-cc}"; RTOL="${RTOL:-1e-6}"; ATOL="${ATOL:-1e-9}"; LM_RTOL="${LM_RTOL:-1e-4}"; LM_ATOL="${LM_ATOL:-1e-4}"
mkdir -p "$OUT"
CD_CSV="${CD_CSV-$SIM/CD_velo_chart.csv}"            # CFD drag table; CD_CSV="" = use the placeholder in both
if [[ -n "$CD_CSV" ]]; then
  [[ -f "$CD_CSV" ]] || { echo "ERROR: drag table $CD_CSV not found (set CD_CSV=path, or CD_CSV= for the placeholder)" >&2; exit 2; }
  CD_DEF=""
  grep -q "ACS_CD_NANG" "$INC/acs_mpc_cd_table.h" 2>/dev/null || { echo "ERROR: $INC/acs_mpc_cd_table.h is missing or empty. Generate it: python3 <path>/gen_cd_table_header.py $CD_CSV $INC/acs_mpc_cd_table.h" >&2; exit 2; }
else
  CD_DEF="-DACS_USE_PLACEHOLDER_TABLE"
fi
die() { printf '\nERROR: %s\n' "$*" >&2; exit 2; }

SRCS=(); while IFS= read -r f; do SRCS+=("$SRC/$f"); done < <(cd "$SRC" && ls ${ACS_SOURCES:-acs_mpc*.c} 2>/dev/null)
[[ ${#SRCS[@]} -gt 0 ]] || die "no ACS sources found in $SRC"
$CC -std=c99 -O2 -Wall -Wextra -pedantic ${CFLAGS_EXTRA:-} $CD_DEF -I"$INC" "${SRCS[@]}" "$HERE/single_step.c" -lm -o "$OUT/single_step" \
  || die "C build failed"

printf '\nINPUT  (ACSMeasurement, fresh ACSState, default ACSParams)\n'
printf '  %-10s = %-14s %s\n' t "$T" "[s]" h "$H" "[m AGL]" v "$V" "[m/s]" p "$P_ROLL" "[rad/s]" \
  delta_s "$DELTA_S" "[rad]" c "$C" "[-]"
printf '  %-10s = %-14s %s\n' h_tgt "$H_TGT" "[m AGL]  (NaN = default 1295.4)"

"$OUT/single_step" "$OUT/c_out.txt" "$T" "$H" "$V" "$P_ROLL" "$DELTA_S" "$C" "$H_TGT"

CMD="addpath('$HERE'); single_step_ref('$SIM','$OUT/ref_out.txt',$T,$H,$V,$P_ROLL,$DELTA_S,$C,$H_TGT,'$CD_CSV');"
rm -f "$OUT/ref_out.txt"
if command -v matlab >/dev/null 2>&1; then matlab -batch "$CMD" >/dev/null
elif command -v octave >/dev/null 2>&1; then octave --no-gui --quiet --eval "$CMD" >/dev/null
else die "neither matlab nor octave on PATH (macOS MATLAB: PATH=/Applications/MATLAB_R20XXx.app/bin:\$PATH)"; fi
[[ -f "$OUT/ref_out.txt" ]] || die "reference run produced no output"

printf '\nOUTPUT\n'
awk -v rtol="$RTOL" -v atol="$ATOL" -v lrtol="$LM_RTOL" -v latol="$LM_ATOL" '
function isnum(s) { return s ~ /^[-+]?([0-9]+\.?[0-9]*|\.[0-9]+)([eE][-+]?[0-9]+)?$/ }
function lower(s) { return tolower(s) }
function fmt(s) { return isnum(s) ? sprintf("%.12g", s + 0) : s }
BEGIN {
  n = split("d_cmd apo_pred out_ok out_fault mode info_ok cost iters apo_stowed apo_full s z1 z2 z3 z4 z5 z6 lambda fails info_fault", ord, " ")
  # class: X exact, T tight, L loose (depends on LM step), I informational
  split("d_cmd L apo_pred L cost L z1 L z2 L z3 L z4 L z5 L z6 L apo_stowed T apo_full T s T lambda I", cl, " ")
  for (i = 1; i <= 21; i += 2) cls[cl[i]] = cl[i+1]
}
FNR == 1 { file++ }
{ if (file == 1) ref[$1] = $2; else c[$1] = $2 }
END {
  printf "  %-11s %-22s %-22s %-11s %s\n", "field", "MATLAB/Octave", "C", "|diff|", "check"
  fails = 0
  for (i = 1; i <= n; i++) {
    k = ord[i]; a = ref[k]; b = c[k]; kind = (k in cls) ? cls[k] : "X"
    la = lower(a); lb = lower(b); d = ""; ok = 1
    if (isnum(a) && isnum(b)) {
      e = (a - b) < 0 ? b - a : a - b; d = sprintf("%.3g", e)
      rt = (kind == "L") ? lrtol : rtol; at = (kind == "L") ? latol : atol
      aa = (a < 0) ? -a : a
      if (kind == "X") ok = (a + 0 == b + 0)
      else if (kind == "I") ok = 1
      else ok = (e <= at + rt * aa)
    } else {
      ok = (la == lb)       # strings, NaN, Inf
    }
    tag = (kind == "I") ? "info" : (ok ? "ok" : "MISMATCH")
    if (!ok) fails++
    printf "  %-11s %-22s %-22s %-11s %s\n", k, fmt(a), fmt(b), d, tag
  }
  printf "\n  tolerances: exact for mode/flags/counts; tight (rtol %s atol %s) for apo_stowed/apo_full/s;\n", rtol, atol
  printf "              loose (rtol %s atol %s) for d_cmd/apo_pred/cost/z (LM-step dependent); lambda informational\n", lrtol, latol
  if (fails) { printf "\nFAIL: %d field(s) differ\n", fails; exit 1 }
  printf "\nPASS: C matches the MATLAB reference for this input\n"
}' "$OUT/ref_out.txt" "$OUT/c_out.txt"