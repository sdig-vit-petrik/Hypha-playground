#!/usr/bin/env bash
# usage (in the builder container, SDK volume at /sdk, repo at /repo): SDK=/sdk/<commit> hashes.sh
# `<key>=<sha256>` for the twelve executables of nodes.txt (found as run_stack.sh finds them) and the libraries of the SDK (prefix/lib/libhypha*).
sdk="${SDK:?SDK=/sdk/<commit>}"
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
build="$sdk/playground/build"
export PATH="$sdk/prefix/bin:$build/autoware/app:$PATH"
for dir in "$build"/*/; do PATH="$PATH:${dir%/}"; done
while read -r name executable _; do
  case "$name" in ''|'#'*) continue ;; esac
  path="$(command -v "$executable")" || { echo "hashes.sh: no $executable" >&2; exit 1; }
  echo "hypha_exe_sha256_$name=$(sha256sum "$path" | cut -d' ' -f1)"
done < "$here/nodes.txt"
for lib in "$sdk"/prefix/lib/libhypha*; do
  [ -f "$lib" ] && echo "hypha_lib_sha256_$(basename "$lib")=$(sha256sum "$lib" | cut -d' ' -f1)"
done
exit 0
