#!/usr/bin/env bash
# usage: fetch-vendor.sh
#
# Fetches the vendor SDKs that hesai_lidar and livox_hap build from source into .upstream/,
# each at the commit its port was written against. A directory that exists is kept.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

fetch() { # <directory under .upstream> <url> <commit>
  local dir="$root/.upstream/$1"
  [ -d "$dir" ] && return
  git init -q "$dir"
  git -C "$dir" fetch -q --depth 1 "$2" "$3"
  git -C "$dir" -c advice.detachedHead=false checkout -q FETCH_HEAD
  echo "fetch-vendor.sh: $1 at $3"
}

fetch hesai_lidar/src/driver/HesaiLidar_SDK_2.0 \
  https://github.com/HesaiTechnology/HesaiLidar_SDK_2.0.git 357ff14c0b4486d21ac0de0b218e34546276cacb
fetch livox_hap/Livox-SDK2 \
  https://github.com/Livox-SDK/Livox-SDK2.git c0796f04c143143899c87a773d9f6b7136453c0b
