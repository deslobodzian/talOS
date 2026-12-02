#!/bin/sh
# config_directory_check.sh STAMP OWNER DIRECTORY...
#
# The build step of a talos_sim's or talos_graph_test's _talos_config_sources
# (contract.bzl) for each generated directory (tree artifact) its data
# carries: analysis cannot see a directory's files, and a config can name a
# file in one. Fails, naming each, when a directory holds a file or link
# named *.toml in any case (config load reads only .toml names as configs):
# tools/check_commissioning.py judges only committed configs (RULES.md 4,
# REQ-DEV-33). Otherwise writes STAMP. Links are followed; a link loop fails.
set -eu
stamp=$1
owner=$2
shift 2
found=$(find -L "$@" -iname '*.toml' -print)
if [ -n "$found" ]; then
  printf '%s: a generated directory in its data holds a .toml file, a config file no check judged: tools/check_commissioning.py judges only committed .toml files, so it could carry commissioned = true or physical CAN ids (RULES.md 4, REQ-DEV-33); commit config files as source files:\n%s\n' "$owner" "$found" >&2
  exit 1
fi
: > "$stamp"
