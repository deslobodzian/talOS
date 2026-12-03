#!/usr/bin/env bash
#
# Before a push: talOS's RULES.md 4 check on this repository's history.
# Only a person at the robot sets `commissioned` or changes a CAN id or bus,
# in a commit carrying the trailer `Commissioned-By: <name>`
# (`git commit --trailer "Commissioned-By: <name>"`; talOS's
# docs/BRINGUP.md, "Human commissioning").
#
#   bash prepush.sh             check every commit since origin/main
#   bash prepush.sh --install   make it git's pre-push hook, so every
#                               `git push` runs it first
#
# It runs `bazel run @talos//tools:check_commissioning -- --base
# origin/main`, the check talOS's own CI and prepush run
# (tools/check_commissioning.py in the talOS checkout MODULE.bazel names),
# on the git repository this file is in. Each commit since origin/main
# that adds, changes or removes `commissioned`, a `can_id` or `bus`, an
# `include`, or a `[[subsystems]]` `path` or `defaults` in any `*.toml`
# (or a file a config points at) without the trailer is printed as
# `<commit> <file>: <what>`. A config moved, renamed or added whole counts,
# so a commit that adds a mechanism's subsystem file needs the trailer too.
#
# Exit: 0 no such commit, 1 one or more (the push is refused), 2 it cannot
# tell which commits are new (no origin/main: fetch it; before the first
# push there is none, so install the hook after it) or another git or
# usage error.
set -uo pipefail

here="$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)" ||
  exit 2
cd "$here" || exit 2

case "${1:-}" in
  --install)
    hook="$(git rev-parse --path-format=absolute --git-path hooks/pre-push)" &&
      prefix="$(git rev-parse --show-prefix)" || exit 2
    # git runs a hook from the top of the work tree.
    body="#!/bin/sh
# Written by ${prefix}prepush.sh --install.
exec bash ./${prefix}prepush.sh"
    if [ -e "$hook" ] && [ "$(cat "$hook")" != "$body" ]; then
      echo "prepush: $hook exists; add \`bash ./${prefix}prepush.sh || exit 1\` to it" >&2
      exit 2
    fi
    mkdir -p "$(dirname "$hook")" && printf '%s\n' "$body" > "$hook" &&
      chmod +x "$hook" || exit 2
    echo "prepush: installed $hook"
    exit 0
    ;;
  "") ;;
  *)
    echo "usage: bash prepush.sh [--install]" >&2
    exit 2
    ;;
esac

# Bazel exits 1 itself when the build fails; anything but 0 refuses a push.
exec bazel run --ui_event_filters=-info --noshow_progress \
  @talos//tools:check_commissioning -- --base origin/main
