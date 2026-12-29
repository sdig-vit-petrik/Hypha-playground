#!/bin/bash
# Flies plans with a law on two cores:   lab/plan/fly.sh OUT.csv LAW VEHICLE|- PLANS SCENARIOS FIRST LAST [TURNS] [LOAD_MASS]
set -euo pipefail
root=$(cd "$(dirname "$0")/../../../.." && pwd)
out=$1; shift
part=$(mktemp -d)
middle=$((($5 + $6) / 2))
nice "$root/build/lab/plan_fly" "$1" "$2" "$3" "$4" "$5" "$middle" "${@:7}" > "$part/a" &
nice "$root/build/lab/plan_fly" "$1" "$2" "$3" "$4" $((middle + 1)) "$6" "${@:7}" > "$part/b"
wait
cat "$part/a" "$part/b" | awk -F, 'NF == 17' >> "$out"
rm -r "$part"
