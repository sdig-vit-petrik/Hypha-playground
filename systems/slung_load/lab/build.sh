#!/bin/bash
# Compiles one program of lab/ against the libraries that the normal build has made, without touching that build:
#   lab/build.sh lab/duel_x.cpp [more sources of its own] [-DFLAG ...]      ->  build/lab/duel_x
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd)
root=$(cd "$here/../.." && pwd)
b=$root/build/slung_load
mkdir -p "$root/build/lab"
name=$(basename "$1" .cpp)
libs="$b/libslung_load_plant.a $b/libslung_load_core.a $b/libslung_load_aircraft.a $root/.sdk/lib/libhypha_cxx.a
  $(ls "$root"/.sdk/lib/libhypha_ffi*.dylib | head -1) $b/libslung_load_solver.a $b/_deps/acados-build/acados/libacados.a
  $b/_deps/acados-build/external/hpipm/libhpipm.a $b/_deps/acados-build/external/blasfeo/libblasfeo.a $b/lib/libmujoco.4.0.1.dylib"
flags=$(sed -n 's/^CXX_DEFINES = //p; s/^CXX_INCLUDES = //p; s/^CXX_FLAGS = //p' "$b/CMakeFiles/duel_baseline.dir/flags.make")
cd "$here"
eval "clang++ $(echo $flags) -DLOOP_WIDE='\"$here/data/loop_wide_plan.csv\"' -DHOVER_WIDE='\"$here/lab/hover_wide.csv\"' -DLOOP_FREE='\"$here/data/loop_free_plan.csv\"' -DHOVER_FREE='\"$here/lab/hover_free.csv\"' -march=native $(printf '%q ' "$@") -o '$root/build/lab/$name' $(echo $libs) -Wl,-w,-rpath,'$root/.sdk/lib',-rpath,'$b/lib'"
echo "$root/build/lab/$name"
