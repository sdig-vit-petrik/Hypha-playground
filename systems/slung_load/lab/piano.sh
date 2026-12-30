#!/bin/bash
# Flies the grand piano through all cases, drafts and face laws on several cores and prints a table:
#   lab/piano.sh PROGRAM FIRST LAST [KNOWN] [GAIN] [PROCESSES]        the flights go to $OUT, or PROGRAM.csv
set -euo pipefail
program=$1 first=$2 last=$3 known=${4:-joint} gain=${5:-gentle} jobs=${6:-6}
out=${OUT:-$program.csv}
part=$(mktemp -d)
export program first last known gain part
for case in flat spread compact roll; do
  for draft in 0.5 1 2 3; do
    for law in whole_wind normal_wind; do echo "$case $draft $law"; done
  done
done | xargs -P "$jobs" -n 3 sh -c '"$program" "$0" "$1" "$2" "$known" "$gain" "$first" "$last" > "$part/$0-$1-$2.csv" 2> "$part/$0-$1-$2.err" || cat "$part/$0-$1-$2.err" >&2'
{ echo "case,draft,face_law,known,gain,seed,lost,until_s,corner_cm,corner_z_cm,uav_cm,corner_most_cm,uav_most_cm,corner_expected_cm,uav_expected_cm,tension_min,clear_cm,thrust_max,rocking_deg_s,drifting_cm_s,safety"
  cat "$part"/*.csv; } > "$out"
rm -r "$part"
"${PYTHON:-python3}" - "$out" <<'P'
import collections, csv, math, sys
groups = collections.OrderedDict()
for r in csv.DictReader(open(sys.argv[1])):
    groups.setdefault((r["case"], r["face_law"], float(r["draft"])), []).append(r)
print(f"{'case':8} {'face law':12} {'draft':>5} {'lost':>7}  {'corner (expected)':>18}  {'aircraft (expected)':>19}  {'most: corner, aircraft':>22}  pull  why lost")
for (case, law, draft), rows in groups.items():
    lost = [r["lost"] for r in rows if r["lost"] != "-"]
    kept = [r for r in rows if r["lost"] == "-"] or rows
    rms = lambda key: math.sqrt(sum(float(r[key]) ** 2 for r in kept) / len(kept))
    most = lambda key: max(float(r[key]) for r in kept)
    print(f"{case:8} {law:12} {draft:5.1f} {len(lost):3}/{len(rows):<3}  {rms('corner_cm'):8.1f} ({rms('corner_expected_cm'):5.1f})   {rms('uav_cm'):9.1f} ({rms('uav_expected_cm'):5.1f})   "
          f"{most('corner_most_cm'):13.0f} {most('uav_most_cm'):8.0f}  {min(float(r['tension_min']) for r in kept):4.0f}  {dict(collections.Counter(lost)) or ''}")
P
