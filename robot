#!/usr/bin/env bash
# Universal talOS robot CLI front door (macOS / Linux).
# Runs stdlib Python directly (zero Bazel startup delay for status/logs/check/
# controls/diagnose; Bazel is invoked only by build/sim/review/auto verbs).
# Preserves the caller's working directory so `../talOS/robot <verb>` operates
# on the current robot repository automatically.
set -euo pipefail
talos_root="$(CDPATH='' cd -- "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
exec python3 "$talos_root/tools/robot.py" "$@"
