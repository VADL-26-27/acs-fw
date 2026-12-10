#!/usr/bin/env bash
# Validate the ACS MPC C port in <root>/inc and <root>/src against the MATLAB sim files in <root>/sim.
#   test/run_validation.sh
# Only the ACS files are touched (default globs acs_mpc*.h / acs_mpc*.c); the rest of the firmware tree
# (STM32 drivers, main.c, ...) is ignored.
# Env overrides:
#   ROOT=...          project root (default: parent of this script's folder)
#   ACS_HEADERS=glob  headers to check, relative to inc/   (default: acs_mpc*.h)
#   ACS_SOURCES=glob  sources to build, relative to src/   (default: acs_mpc*.c)
#   REF=file.csv      skip MATLAB/Octave and replay an existing log (e.g. your acs_mpc_expected.csv)
#   ALT=file.csv      alt drag table for "alt_*" cases (default: build/validation/alt_table.csv if present)
#   CC=cc  CFLAGS_EXTRA="..."  RTOL=1e-6 ATOL=1e-9 (solve-independent cols)  LM_RTOL=1e-4 LM_ATOL=1e-4 (d_cmd/apo_pred/cost/z)  STRICT_LAMBDA=1
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ -z "${ROOT:-}" ]]; then                       # find the project root: nearest parent holding inc/ and src/
  ROOT="$HERE"
  while [[ "$ROOT" != "/" && ! ( -d "$ROOT/inc" && -d "$ROOT/src" ) ]]; do ROOT="$(dirname "$ROOT")"; done
  [[ -d "$ROOT/inc" && -d "$ROOT/src" ]] || { echo "ERROR: no parent folder of $HERE has inc/ and src/; set ROOT=..." >&2; exit 2; }
fi
INC="$ROOT/inc"; SRC="$ROOT/src"; SIM="$ROOT/sim"; OUT="$ROOT/build/validation"
CC="${CC:-cc}"; RTOL="${RTOL:-1e-6}"; ATOL="${ATOL:-1e-9}"; LM_RTOL="${LM_RTOL:-1e-4}"; LM_ATOL="${LM_ATOL:-1e-4}"
ACS_HEADERS="${ACS_HEADERS:-acs_mpc*.h}"; ACS_SOURCES="${ACS_SOURCES:-acs_mpc*.c}"
mkdir -p "$OUT"
CD_CSV="${CD_CSV-$SIM/CD_velo_chart.csv}"            # CFD drag table; CD_CSV="" = use the placeholder in both
if [[ -n "$CD_CSV" ]]; then
  [[ -f "$CD_CSV" ]] || { echo "ERROR: drag table $CD_CSV not found (set CD_CSV=path, or CD_CSV= for the placeholder)" >&2; exit 2; }
  CD_DEF=""
  grep -q "ACS_CD_NANG" "$INC/acs_mpc_cd_table.h" 2>/dev/null || { echo "ERROR: $INC/acs_mpc_cd_table.h is missing or empty. Generate it: python3 <path>/gen_cd_table_header.py $CD_CSV $INC/acs_mpc_cd_table.h" >&2; exit 2; }
else
  CD_DEF="-DACS_USE_PLACEHOLDER_TABLE"
fi
step() { printf '\n== %s\n' "$*"; }
die()  { printf '\nERROR: %s\n' "$*" >&2; exit 2; }

step "0/4 preflight"
[[ -f "$INC/acs_mpc.h" ]] || die "$INC/acs_mpc.h not found"
for sym in ACSMeasurement ACSOutput ACSInfo acs_mpc_step acs_mpc_init_state acs_mpc_default_params; do
  grep -q "$sym" "$INC/acs_mpc.h" || die "$INC/acs_mpc.h does not declare '$sym' ($(wc -c < "$INC/acs_mpc.h") bytes). It looks empty or is not the ACS MPC interface header."
done
HDRS=(); while IFS= read -r f; do HDRS+=("$f"); done < <(cd "$INC" && ls $ACS_HEADERS 2>/dev/null)
SRCS=(); while IFS= read -r f; do SRCS+=("$SRC/$f"); done < <(cd "$SRC" && ls $ACS_SOURCES 2>/dev/null)
[[ ${#HDRS[@]} -gt 0 && ${#SRCS[@]} -gt 0 ]] || die "no ACS headers ($ACS_HEADERS) or sources ($ACS_SOURCES) found"
echo "headers: ${HDRS[*]}"; echo "sources: ${SRCS[*]##*/}"

step "1/4 headers compile standalone (C99, pedantic)"
for h in "${HDRS[@]}"; do
  printf '#include "%s"\nint main(void){return 0;}\n' "$h" \
    | $CC -std=c99 -Wall -Wextra -pedantic -fsyntax-only -I"$INC" -x c - && echo "ok  $h"
done

step "2/4 compile ACS sources + replay harness"
$CC -std=c99 -O2 -Wall -Wextra -pedantic ${CFLAGS_EXTRA:-} $CD_DEF -I"$INC" "${SRCS[@]}" "$HERE/replay.c" -lm -o "$OUT/replay"
echo "built $OUT/replay"

step "3/4 reference from sim files"
if [[ -n "${REF:-}" ]]; then
  echo "using existing reference: $REF"
else
  [[ -f "$SIM/acs_mpc_step.m" && -d "$SIM/+acs_model" ]] || die "need $SIM/acs_mpc_step.m and $SIM/+acs_model/"
  CMD="addpath('$HERE'); gen_reference('$SIM','$OUT','$CD_CSV');"
  if command -v matlab >/dev/null 2>&1; then matlab -batch "$CMD"
  elif command -v octave >/dev/null 2>&1; then octave --no-gui --quiet --eval "$CMD"
  else die "neither matlab nor octave found on PATH; set REF=<reference.csv> to replay an existing log"; fi
  REF="$OUT/ref.csv"
fi
ALT="${ALT:-$OUT/alt_table.csv}"; [[ -f "$ALT" ]] || ALT=""

step "4/4 replay and compare"
"$OUT/replay" "$REF" ${ALT:+"$ALT"} --rtol "$RTOL" --atol "$ATOL" --lm-rtol "$LM_RTOL" --lm-atol "$LM_ATOL" ${STRICT_LAMBDA:+--strict-lambda}