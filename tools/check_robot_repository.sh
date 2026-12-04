#!/usr/bin/env bash
#
# Builds and tests a robot repository that consumes talOS against THIS talOS
# checkout instead of the commit its submodule pins, so a talOS change is
# checked against its robot before a push. REQ-DEV-32.
#
#   tools/check_robot_repository.sh PATH [BAZEL_FLAG...]
#
# PATH is the robot repository's git checkout, whose committed MODULE.bazel
# has a `bazel_dep(name = "talos")` (otherwise the check refuses it, exit
# 2: nothing there would read this checkout). Its committed tree (`git
# archive HEAD`, which holds no submodule content) is copied to
# ${TMPDIR:-/tmp}/talos-robot-check-<uid>; PATH itself is only read, never
# built in or written to (its git commands take no optional locks, so not
# even its index is refreshed). Uncommitted changes there are not checked
# (one line says so). In the copy it runs
#
#   bazel build --override_module=talos=<this checkout> //...
#   bazel test  --override_module=talos=<this checkout> --test_output=errors //...
#
# with the copy's own .bazelrc, whose `import %workspace%/talos/talos.bazelrc`
# or `import %workspace%/../talos/talos.bazelrc` and matching status command
# (the submodule or sibling checkout) are pointed at this checkout first, and
# every BAZEL_FLAG (tools/prepush.sh passes its --disk_cache and
# --nocache_test_results). Each config's
# --describe-only runs as that repository's talos_graph_test targets, part
# of its `bazel test //...`.
#
# The copy's path is fixed so that every run reuses one Bazel output base;
# one run holds it at a time. On success its Bazel server is shut down and
# the copy removed; on failure the copy is kept and its path printed.
# The last line is the verdict: `robot-check: <PATH> at <commit> passed
# against talOS <commit> (<s> s)`, or `... FAILED: <phase>`, after the
# failing targets (the test phase's Bazel result lines, or the build
# phase's ERROR lines).
#
# Its Python runs under $TALOS_PYTHON when it is set (an interpreter path),
# else under `python3`, as tools/source_lints.sh chooses.
#
# Exit: 0 build and test passed, 1 either failed, 2 usage or setup error.
set -uo pipefail

die() { echo "robot-check: $*" >&2; exit 2; }
case "${1:-}" in
  -h|--help) sed -n '2,/^set /p' "$0" | sed '$d;s/^# \{0,1\}//'; exit 0 ;;
  "") die "usage: tools/check_robot_repository.sh PATH [BAZEL_FLAG...]" ;;
esac
source_repo="$1"
shift
bazel_flags=("$@")

talos="$(CDPATH='' cd -- "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
[ -d "$source_repo" ] || die "not a directory: $source_repo"
source_repo="$(CDPATH='' cd -- "$source_repo" && pwd -P)"
top="$(git --no-optional-locks -C "$source_repo" rev-parse --show-toplevel 2>/dev/null)" ||
  die "not a git repository: $source_repo"
[ "$top" = "$source_repo" ] || die "not the top of a git repository: $source_repo (its top is $top)"
robot_commit="$(git --no-optional-locks -C "$source_repo" rev-parse --short --verify --quiet 'HEAD^{commit}')" ||
  die "$source_repo has no commit"
[ "$source_repo" != "$talos" ] || die "$source_repo is this talOS checkout, not a robot repository"
# Bazel ignores --override_module for a repository that builds with Bzlmod
# off (its .bazelrc can say so), and would then report a pass that never
# read this checkout; so the committed MODULE.bazel must name talOS.
# Comments are dropped and lines joined, so a bazel_dep spread over lines
# counts and one commented out does not; `name` may come at any position
# (not `repo_name`) and either quote may delimit it.
module="$(git --no-optional-locks -C "$source_repo" show 'HEAD:MODULE.bazel' 2>/dev/null)" ||
  die "$source_repo is not a talOS-dependent repository: its commit $robot_commit has no MODULE.bazel"
python="${TALOS_PYTHON:-python3}"
dep_status=0
dep_out="$("$python" -c '
import ast, sys
try:
    tree = ast.parse(sys.stdin.read(), filename="MODULE.bazel")
except SyntaxError:
    print("no-talos-dep")
    sys.exit(10)
for node in ast.walk(tree):
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "bazel_dep":
        name_node = next((kw.value for kw in node.keywords if kw.arg == "name"),
                         node.args[0] if node.args else None)
        if isinstance(name_node, ast.Constant) and name_node.value == "talos":
            print("talos-dep-ok")
            sys.exit(0)
print("no-talos-dep")
sys.exit(10)
' <<< "$module" 2>&1)" || dep_status=$?
if [ "$dep_status" = 10 ] && [ "$dep_out" = "no-talos-dep" ]; then
  die "$source_repo is not a talOS-dependent repository: the MODULE.bazel of its commit $robot_commit has no bazel_dep(name = \"talos\")"
elif [ "$dep_status" != 0 ] || [ "$dep_out" != "talos-dep-ok" ]; then
  die "cannot run Python interpreter ($python) to inspect $source_repo/MODULE.bazel (exit $dep_status${dep_out:+: $dep_out})"
fi
talos_commit="$(git -C "$talos" rev-parse --short HEAD 2>/dev/null || echo unknown)"
[ -n "$(git -C "$talos" status --porcelain 2>/dev/null)" ] && talos_commit="$talos_commit+changes"
tmp="$(CDPATH='' cd -- "${TMPDIR:-/tmp}" 2>/dev/null && pwd -P)" ||
  die "TMPDIR is not a directory: ${TMPDIR:-/tmp}"
copy="$tmp/talos-robot-check-$(id -u)"
lock="$copy.lock"
start=$SECONDS

# shellcheck source=tools/check_copy_lock.sh
. "$talos/tools/check_copy_lock.sh" || die "cannot read check_copy_lock.sh"
take_copy_lock "$lock" "$copy"
mount_flag="$(sandbox_mount_talos "$talos")"
[ -n "$mount_flag" ] && bazel_flags+=("$mount_flag")

bazel_started=0
passed=0
cleanup() {
  if [ "$bazel_started" = 1 ] && [ -d "$copy" ]; then
    (CDPATH='' cd -- "$copy" && bazel shutdown >/dev/null 2>&1)
  fi
  if [ "$passed" = 1 ]; then
    remove_copy
    rm -f "$copy".*.log
  fi
  rm -rf "$lock"
}
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP
trap cleanup EXIT

if [ -n "$(git --no-optional-locks -C "$source_repo" status --porcelain)" ]; then
  echo "robot-check: $source_repo has uncommitted changes; checking its commit $robot_commit only"
fi

remove_copy
rm -f "$copy".*.log
mkdir -p "$copy" || die "cannot make $copy"
git --no-optional-locks -C "$source_repo" archive --format=tar HEAD | tar -xf - -C "$copy" ||
  die "cannot copy $source_repo's HEAD to $copy"
# Its talos.bazelrc import and status script, this checkout's.
for from in talos ../talos; do
  point_rc_at_talos "$copy/.bazelrc" "$from" "$talos"
  [ "$?" = 2 ] && die "cannot rewrite $copy/.bazelrc"
done
echo "robot-check: $source_repo at $robot_commit, against talOS $talos at $talos_commit, in $copy"

verdict_failed() {  # verdict_failed PHASE LOG
  echo "robot-check: failing targets:"
  if [ "$1" = test ]; then
    # Bazel's own result lines (`//pkg:t   FAILED in 1.2 s`, TIMEOUT, NO
    # STATUS, INCOMPLETE, FAILED TO BUILD) only: the test logs that
    # --test_output=errors prints may hold any text.
    grep -E '^(@@?[^ /]*)?//[^ ]+ +(\(cached\) )?(FAILED|TIMEOUT|NO STATUS|INCOMPLETE)( |$)' "$2"
  else
    # A build prints no test log; its errors are Bazel's.
    grep -E '^ERROR: ' "$2"
  fi | sort -u | sed 's/^/  /'
  echo "robot-check: copy kept at $copy, log $2"
  echo "robot-check: $source_repo at $robot_commit FAILED against talOS $talos_commit: $1 ($((SECONDS - start)) s)"
  exit 1
}
# phase NAME BAZEL_ARGS...: runs bazel in the copy, its output shown and
# kept in $copy.NAME.log.
phase() {
  local name="$1"
  shift
  local log="$copy.$name.log" t0=$SECONDS
  bazel_started=1
  echo "robot-check: $name"
  if (CDPATH='' cd -- "$copy" && bazel "$@") 2>&1 | tee "$log"; [ "${PIPESTATUS[0]}" = 0 ]; then
    echo "robot-check: $name ok ($((SECONDS - t0)) s)"
    return 0
  fi
  verdict_failed "$name" "$log"
}

override="--override_module=talos=$talos"
phase build build "$override" ${bazel_flags[@]+"${bazel_flags[@]}"} //...
phase test test "$override" --test_output=errors ${bazel_flags[@]+"${bazel_flags[@]}"} //...
passed=1
echo "robot-check: $source_repo at $robot_commit passed against talOS $talos_commit ($((SECONDS - start)) s)"
