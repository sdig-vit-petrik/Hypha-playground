#!/usr/bin/env bash
# usage: sample_process.sh <pid> <seconds> <out>
#
# Reads /proc/<pid>/stat and /proc/<pid>/status once a second, <seconds> + 1 times, and writes
# one line "<time in s> <utime + stime in clock ticks> <VmRSS in kB>" each to <out>, after a
# first line "# clock_ticks_per_second <n>". The CPU share of an interval is the ticks it
# gained over the ticks of its length.
set -euo pipefail

pid="$1"
seconds="$2"
out="$3"

echo "# clock_ticks_per_second $(getconf CLK_TCK)" > "$out"
for ((second = 0; second <= seconds; second++)); do
  # The fields after "<pid> (<comm>) ": state is the first, utime the 12th, stime the 13th.
  read -r -a fields <<< "$(sed 's/.*) //' "/proc/$pid/stat")"
  rss_kb="$(awk '/^VmRSS:/ {print $2}' "/proc/$pid/status")"
  echo "$(date +%s.%N) $((fields[11] + fields[12])) $rss_kb" >> "$out"
  sleep 1
done
