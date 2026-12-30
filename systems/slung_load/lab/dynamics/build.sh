#!/bin/bash
# The library that dyn.py loads:  build/lab/dynamics/librig.dylib
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../../.." && pwd)
eigen=$(tr ' ' '\n' < "$root/build/slung_load/CMakeFiles/duel_baseline.dir/flags.make" | grep eigen3 | head -1)
clang++ -std=c++23 -O3 -march=native -DNDEBUG -fPIC -shared -I"$eigen" "$here/rig_c.cpp" -o "$root/build/lab/dynamics/librig.dylib"
