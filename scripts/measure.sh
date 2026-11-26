#!/usr/bin/env bash
# usage: measure.sh <port> [--write]
#
# Prints the metrics row of ports/<port>. The row takes hypha_commit from HYPHA_COMMIT, the
# four finding counts from the lines of reports/<port>.md that start with "[hypha BLOCKER",
# "[hypha GAP", "[hypha DEFECT" and "[hypha DOCS", and the other numbers from the KEY=VALUE
# lines of ports/<port>/METRICS (empty when absent). --write puts the row into
# metrics/ports.csv, replacing the row of this port at this
# Hypha commit or appending one, so a re-port after a Hypha fix keeps the earlier row.
set -euo pipefail

usage() {
  echo "usage: measure.sh <port> [--write]" >&2
  exit 2
}

die() {
  echo "measure.sh: $*" >&2
  exit 1
}

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
port=""
write=0
for arg in "$@"; do
  case "$arg" in
    --write) write=1 ;;
    -*) usage ;;
    *)
      if [ -n "$port" ]; then
        usage
      fi
      port="$arg"
      ;;
  esac
done
if [ -z "$port" ]; then
  usage
fi

csv="$root/metrics/ports.csv"
header="port,upstream_lines,glue_removed,glue_added,logic_changed,blockers,gaps,defects,docs_faults,agent_model,agent_turns,hypha_commit"
report="$root/reports/$port.md"
metrics="$root/ports/$port/METRICS"

if [ ! -f "$report" ]; then
  die "no report at reports/$port.md"
fi

commit="$(tr -d '[:space:]' < "$root/HYPHA_COMMIT")"

count() {
  n="$(grep -c "^\[hypha $1" "$report" || true)"
  echo "${n:-0}"
}

metric() {
  if [ ! -f "$metrics" ]; then
    return 0
  fi
  sed -n "s/^$1=//p" "$metrics" | tr -d '[:space:]' | tail -n 1
}

blockers="$(count BLOCKER)"
gaps="$(count GAP)"
defects="$(count DEFECT)"
docs_faults="$(count DOCS)"

row="$port,$(metric upstream_lines),$(metric glue_removed),$(metric glue_added),$(metric logic_changed),$blockers,$gaps,$defects,$docs_faults,$(metric agent_model),$(metric agent_turns),$commit"

printf '%s\n' "$row"

if [ "$write" -eq 1 ]; then
  if [ ! -f "$csv" ]; then
    printf '%s\n' "$header" > "$csv"
  fi
  if [ "$(head -n 1 "$csv")" != "$header" ]; then
    die "metrics/ports.csv does not start with the expected header"
  fi
  tmp="$csv.tmp.$$"
  awk -F, -v port="$port" -v commit="$commit" -v row="$row" '
    NR == 1 { print; next }
    $1 == port && $NF == commit { if (!done) { print row; done = 1 } ; next }
    { print }
    END { if (!done) print row }
  ' "$csv" > "$tmp"
  mv "$tmp" "$csv"
  echo "measure.sh: wrote the row of $port to metrics/ports.csv" >&2
fi
