#!/usr/bin/env bash
#
# Generic no-Bazel source and commissioning lints runner for a robot repository
# depending on talOS.
#
# Invoked from a robot repository's thin wrapper `tools/source_lints.sh`:
#   exec bash "$ROOT/talos/tools/robot_source_lints.sh" --repo-root "$ROOT" "$@"
#
# Or directly from inside a robot repository:
#   bash talos/tools/robot_source_lints.sh [--repo-root <dir>] [--base <rev>]
#       [--allowlist <path>] [--file-sizes-baseline <path>]
#       [--node-matrix-path <path>]... [--node-matrix-baseline <path>]
#
# Repository root resolution:
#   1. --repo-root <dir>
#   2. ROBOT_REPO_ROOT environment variable
#   3. `git rev-parse --show-toplevel` from the caller's working directory
#
# Runs, in order, from the robot repository root:
#   layers-src     <talos>/tools/check_layers.py --source-only --root .
#   links          <talos>/tools/check_links.py --root .
#   test-time      <talos>/tools/lint_test_time.py --root . [--allowlist <path>] [--base <rev>]
#   file-sizes     <talos>/tools/check_file_sizes.py --root . [--baseline <path>] [--base <rev>]
#   node-matrix    <talos>/tools/check_node_matrix.py [--baseline <path>] [<paths...>]
#   trace          <talos>/tools/trace.py --check --talos-catalogue
#   commissioning  <talos>/tools/check_commissioning.py --base <rev>
#                  (defaults to origin/main when present)
#
# Exit: 0 every lint passed, 1 one or more failed, 2 usage or workspace error.
set -euo pipefail

repo_root="${ROBOT_REPO_ROOT:-}"
base=""
allowlist=""
allowlist_explicit=0
file_sizes_baseline=""
file_sizes_baseline_explicit=0
node_matrix_baseline=""
node_matrix_baseline_explicit=0
node_matrix_paths=()

usage() {
  echo "usage: bash robot_source_lints.sh [--repo-root <dir>] [--base <rev>] [--allowlist <path>] [--file-sizes-baseline <path>] [--node-matrix-path <path>]... [--node-matrix-baseline <path>]"
}

while [ "$#" -gt 0 ]; do
  case "$1" in
    --repo-root)
      if [ "$#" -lt 2 ] || [ -z "$2" ]; then
        echo "source-lints: --repo-root needs a directory" >&2
        exit 2
      fi
      repo_root="$2"
      shift 2
      ;;
    --base)
      if [ "$#" -lt 2 ] || [ -z "$2" ]; then
        echo "source-lints: --base needs a revision" >&2
        exit 2
      fi
      base="$2"
      shift 2
      ;;
    --allowlist)
      if [ "$#" -lt 2 ] || [ -z "$2" ]; then
        echo "source-lints: --allowlist needs a path" >&2
        exit 2
      fi
      allowlist="$2"
      allowlist_explicit=1
      shift 2
      ;;
    --file-sizes-baseline)
      if [ "$#" -lt 2 ] || [ -z "$2" ]; then
        echo "source-lints: --file-sizes-baseline needs a path" >&2
        exit 2
      fi
      file_sizes_baseline="$2"
      file_sizes_baseline_explicit=1
      shift 2
      ;;
    --node-matrix-path)
      if [ "$#" -lt 2 ] || [ -z "$2" ]; then
        echo "source-lints: --node-matrix-path needs a path" >&2
        exit 2
      fi
      node_matrix_paths+=("$2")
      shift 2
      ;;
    --node-matrix-baseline)
      if [ "$#" -lt 2 ] || [ -z "$2" ]; then
        echo "source-lints: --node-matrix-baseline needs a path" >&2
        exit 2
      fi
      node_matrix_baseline="$2"
      node_matrix_baseline_explicit=1
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "source-lints: unknown argument: $1" >&2
      exit 2
      ;;
  esac
done

talos_dir="$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)" || {
  echo "source-lints: cannot resolve talOS directory" >&2
  exit 2
}

if [ -z "$repo_root" ]; then
  repo_root="$(git rev-parse --show-toplevel 2>/dev/null || true)"
fi
if [ -z "$repo_root" ] || [ ! -d "$repo_root" ]; then
  echo "source-lints: cannot resolve robot repository root (pass --repo-root DIR or set ROBOT_REPO_ROOT)" >&2
  exit 2
fi

root="$(CDPATH='' cd -- "$repo_root" && pwd -P)" || exit 2
cd "$root" || exit 2
# Ensure child tools judge $root rather than an ambient Bazel workspace env var.
unset BUILD_WORKSPACE_DIRECTORY

python="${TALOS_PYTHON:-python3}"
failed=0

lint() {
  local name="$1"
  shift
  if "$@"; then
    echo "source-lints: $name ok"
  else
    echo "source-lints: $name FAILED ($*)"
    failed=1
  fi
}

lint layers-src "$python" "$talos_dir/tools/check_layers.py" --source-only --root .
lint links "$python" "$talos_dir/tools/check_links.py" --root .

test_time_cmd=(
  "$python" "$talos_dir/tools/lint_test_time.py"
  --root .
)
if [ "$allowlist_explicit" = 1 ]; then
  test_time_cmd+=(--allowlist "$allowlist")
elif [ -f "tools/lint_test_time_allowlist.txt" ]; then
  test_time_cmd+=(--allowlist "tools/lint_test_time_allowlist.txt")
fi
if [ -n "$base" ]; then
  test_time_cmd+=(--base "$base")
fi
lint test-time "${test_time_cmd[@]}"

file_sizes_cmd=(
  "$python" "$talos_dir/tools/check_file_sizes.py"
  --root .
)
if [ "$file_sizes_baseline_explicit" = 1 ]; then
  file_sizes_cmd+=(--baseline "$file_sizes_baseline")
elif [ -f "tools/check_file_sizes_baseline.txt" ]; then
  file_sizes_cmd+=(--baseline "tools/check_file_sizes_baseline.txt")
fi
if [ -n "$base" ]; then
  file_sizes_cmd+=(--base "$base")
fi
lint file-sizes "${file_sizes_cmd[@]}"

node_matrix_cmd=("$python" "$talos_dir/tools/check_node_matrix.py")
if [ "$node_matrix_baseline_explicit" = 1 ]; then
  node_matrix_cmd+=(--baseline "$node_matrix_baseline")
elif [ -f "tools/check_node_matrix_baseline.txt" ]; then
  node_matrix_cmd+=(--baseline "tools/check_node_matrix_baseline.txt")
fi
if [ "${#node_matrix_paths[@]}" -gt 0 ]; then
  node_matrix_cmd+=("${node_matrix_paths[@]}")
elif [ -d "main_processor" ]; then
  node_matrix_cmd+=("main_processor")
fi
lint node-matrix "${node_matrix_cmd[@]}"

lint trace "$python" "$talos_dir/tools/trace.py" --check --talos-catalogue

comm_base="$base"
if [ -z "$comm_base" ] && git rev-parse --verify --quiet origin/main >/dev/null 2>&1; then
  comm_base="origin/main"
fi
if [ -n "$comm_base" ]; then
  lint commissioning "$python" "$talos_dir/tools/check_commissioning.py" --base "$comm_base"
else
  echo "source-lints: commissioning skipped (no --base and no origin/main)"
fi

exit "$failed"
