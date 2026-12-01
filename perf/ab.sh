#!/usr/bin/env bash
# usage: perf/ab.sh <arm6dof|nav2d|autoware> <runs> <out> [run seconds, default 35] [warm-up seconds, default 10]
#
# An A/B of two builds or two SDKs: <runs> runs of side A and of side B, interleaved (A B A B ...) so that a change of the
# machine's load hits both, without a profiler. Then the mean and spread of each node's instructions retired per second
# and CPU, side by side (perf/ab_report.py). Instructions are the measure: an efficiency or a performance core, or another
# clock, does not change them.
#
# A_ENV and B_ENV are each side's variables for perf/run.sh, as `export` takes them, for example
#   B_ENV='WRAP_ENV=DYLD_LIBRARY_PATH=/path/to/sdk-b/lib'   another libhypha_ffi of the same ABI, the ports unchanged
#   B_ENV='BUILD=/path/to/build-b'                           other ports (a directory of links can mix two builds)
set -euo pipefail

system=$1 runs=$2 out=$3 seconds=${4:-35} warmup=${5:-10}
perf=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
mkdir -p "$out"
for i in $(seq 1 "$runs"); do
    for side in A B; do
        variables=${A_ENV:-}
        [ "$side" = B ] && variables=${B_ENV:-}
        rm -rf "$out/$side-$i"
        (
            [ -n "$variables" ] && eval "export $variables"
            "$perf/run.sh" "$system" "$seconds" "$out/$side-$i" "$warmup"
        ) > "$out/$side-$i.out" 2>&1
    done
done
python3 "$perf/ab_report.py" "$out" | tee "$out/report.txt"
