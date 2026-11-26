#!/usr/bin/env bash
# Starts roscore in the background and returns when the master answers.
set -euo pipefail

roscore &
until rosnode list > /dev/null 2>&1; do
  sleep 0.1
done
