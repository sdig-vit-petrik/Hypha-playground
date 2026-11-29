#!/usr/bin/env bash
# usage: perf/tool.sh <rusage|alloccount>
#
# Prints the path of a helper of perf/, compiled into <build>/perf-bin from its source in perf/ when it is missing or older
# than the source. Both are macOS only: rusage reads proc_pid_rusage, alloccount interposes malloc for DYLD_INSERT_LIBRARIES.
set -euo pipefail

perf=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
bin=${BUILD:-$perf/../build}/perf-bin
case ${1:-} in
rusage) source=rusage.c target=$bin/rusage flags=() ;;
alloccount) source=alloccount.c target=$bin/alloccount.dylib flags=(-dynamiclib) ;;
*)
    echo "usage: perf/tool.sh <rusage|alloccount>" >&2
    exit 2
    ;;
esac
mkdir -p "$bin"
if [ ! -x "$target" ] || [ "$perf/$source" -nt "$target" ]; then
    clang -O2 -Wall ${flags[@]+"${flags[@]}"} -o "$target" "$perf/$source"
fi
echo "$target"
