#!/bin/bash
# Flies a law on several cores and prints a table:   lab/duel.sh PROGRAM SCENARIOS|all FIRST LAST [PROCESSES]
# The flights go to PROGRAM.csv (or $OUT). Step times are only to be believed on a quiet machine, with one process.
set -euo pipefail
program=$1 which=$2 first=$3 last=$4 jobs=${5:-3}
out=${OUT:-$program.csv}
part=$(mktemp -d)
export program which part  # not on the command line of xargs: it may be only 255 characters long
seq "$first" "$last" | xargs -P "$jobs" -n 1 sh -c '"$program" "$which" "$0" "$0" > "$part/$0.csv"'
{ echo "law,scenario,seed,lost,rms_cm,max_cm,end_cm,known_cm,tension_min,tension_max,slack_ms,apart_m,tilt_deg,saturated_ms,power,jerkiness,p50_us,p999_us,max_us"
  cat "$part"/*.csv | awk -F, 'NF == 19'; } > "$out"  # acados complains on stdout
rm -r "$part"
"${PYTHON:-python3}" "$(dirname "$0")/table.py" "$out"
