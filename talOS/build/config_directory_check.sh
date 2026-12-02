#!/bin/sh
# config_directory_check.sh STAMP OWNER DIRECTORY CARRIERS [DIRECTORY CARRIERS]...
#
# The build step of a talos_sim's or talos_graph_test's _talos_config_sources
# (contract.bzl) for each generated directory (tree artifact) its runfiles
# carry, with CARRIERS the labels of the targets (data, nodes, hardware node,
# launcher) that brought it: analysis cannot see a directory's files, and a
# config can name a file in one. Fails, naming each with what brought it,
# when a directory holds a file or link named *.toml in any case (config load
# reads only .toml names as configs): tools/check_commissioning.py judges
# only committed configs (RULES.md 4, REQ-DEV-33). Otherwise writes STAMP.
# Links are followed; a link loop fails.
set -eu
if [ $# -lt 4 ] || [ $(($# % 2)) -ne 0 ]; then
  echo "usage: config_directory_check.sh STAMP OWNER DIRECTORY CARRIERS [DIRECTORY CARRIERS]..." >&2
  exit 2
fi
stamp=$1
owner=$2
shift 2
report=""
while [ $# -gt 0 ]; do
  found=$(find -L "$1" -iname '*.toml' -print)
  if [ -n "$found" ]; then
    report="$report$(printf '%s\n' "$found" | while IFS= read -r f; do printf '%s, brought by %s\n' "$f" "$2"; done)
"
  fi
  shift 2
done
if [ -n "$report" ]; then
  printf '%s: a generated directory in its runfiles holds a .toml file, a config file no check judged: tools/check_commissioning.py judges only committed .toml files, so it could carry commissioned = true or physical CAN ids (RULES.md 4, REQ-DEV-33); commit config files as source files:\n%s' "$owner" "$report" >&2
  exit 1
fi
: > "$stamp"
