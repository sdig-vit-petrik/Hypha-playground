#!/usr/bin/env bash
# usage: params-node.sh <node executable> __name:=<node name> [_<parameter>:=<YAML>]...
#
# Puts each private parameter on the parameter server with `rosparam set`, which reads YAML,
# and then becomes the node. roscpp reads a `_name:=value` argument as a number, a boolean or
# a string only, so a node with a list parameter cannot get it from its command line.
set -euo pipefail

node="$1"
[[ "$2" == __name:=* ]] || { echo "params-node.sh: the second argument is __name:=<node name>" >&2; exit 2; }
name="${2#__name:=}"
shift 2
for argument in "$@"; do
  parameter="${argument%%:=*}"
  rosparam set "/$name/${parameter#_}" "${argument#*:=}"
done
exec "$node" "__name:=$name"
