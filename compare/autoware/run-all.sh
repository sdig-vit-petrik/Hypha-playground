#!/usr/bin/env bash
# compare/autoware/run-all.sh [rounds=12]: the whole Autoware ROS 2 vs Hypha comparison, start to finish.
#   1. updates main
#   2. waits until no Docker container is running (other work would skew the numbers)
#   3. runs the series (keeps the Mac awake; the fast-core hold is on by itself)
#   4. writes the report (report.md, results.json)
#   5. checks the ROS 2 EKF started cleanly (no "LLT decomposition failed")
#   6. builds the report page (page.html) and prints a short summary
# Leave the Mac alone while it runs: about 3 hours for 12 rounds. Ctrl-C stops it cleanly.
set -euo pipefail

rounds="${1:-12}"
repo="$(cd "$(dirname "$0")/../.." && pwd)"
here="$repo/compare/autoware"
say() { printf '\n\033[1m== %s\033[0m\n' "$*"; }

cd "$repo"
# Keep the Mac awake for the whole script, the Docker wait included (it ends with this shell).
caffeinate -i -w $$ &

say "1/6 updating main"
if [ "$(git branch --show-current)" != main ]; then
  echo "The checkout is on '$(git branch --show-current)', not main. Run: git switch main   and start again." >&2
  exit 1
fi
git pull -q --ff-only origin main
echo "at $(git log --oneline -1)"

say "2/6 waiting until no Docker container is running"
while running="$(docker ps --format '{{.Names}}')" && [ -n "$running" ]; do
  echo "$(date +%H:%M) still running: $(echo "$running" | tr '\n' ' ') (checking again in 60 s)"
  sleep 60
done
echo "Docker is idle."

say "3/6 running the series: $rounds rounds (about $((rounds * 15)) minutes; leave the Mac alone)"
series="$(caffeinate -i scripts/compare-autoware.sh "$rounds" | tail -n 1)" || true
if [ ! -d "$series" ]; then
  echo "The series did not finish (no series directory). Look at the messages above." >&2
  exit 1
fi
echo "series: $series"

say "4/6 writing the report"
python3 compare/autoware/report.py "$series" > "$series/report.md"
echo "report: $series/report.md"

say "5/6 checking the ROS 2 EKF start"
llt=0
for f in "$series"/*/node-logs/launch.log; do
  [ -f "$f" ] || continue
  n="$(grep -c 'LLT decomposition failed' "$f" || true)"
  llt=$((llt + n))
done
echo "\"LLT decomposition failed\" lines over all ROS 2 runs: $llt (0 is what the fix should give)"

say "6/6 building the page"
python3 "$here/page/build_page.py" "$series" "$series/page.html"
echo "page: $series/page.html"

python3 - "$series/results.json" <<'PY'
import json, sys
r = json.load(open(sys.argv[1]))
L = r["layouts"]
def m(l, a, b):
    return L[l]["median"][a][b]
print()
print("runs: %s total, %s invalid; used: %s" % (r["meta"]["runs_total"], r["meta"]["runs_invalid"],
      ", ".join(f"{l} {L[l]['n_used']}" for l in L)))
print()
print(f"{'12 nodes, median':28} {'Hypha':>10} {'composable':>11} {'multiproc.':>11}")
for label, a, b, unit in [("CPU time", "stack", "cpu_s", "s"), ("memory (PSS)", "stack", "pss_mean_mib", "MiB"),
                          ("context switches", "stack", "ctx_per_s", "/s"), ("threads", "stack", "threads_max", "")]:
    row = [m(l, a, b) for l in ("hypha", "composable", "multiprocess")]
    print(f"{label + ' ' + unit:28} {row[0]:>10.1f} {row[1]:>11.1f} {row[2]:>11.1f}")
h, c = m("hypha", "stack", "cpu_s"), m("composable", "stack", "cpu_s")
print(f"\nHypha CPU vs ROS 2 composable: {(1 - h / c) * 100:.0f} % less")
PY

say "done"
echo "Tell Claude this line, and it publishes the page:"
echo "    series $(basename "$series")"
