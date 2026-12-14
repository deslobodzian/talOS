#!/usr/bin/env bash
#
# Builds what `bazel run @talos//tools:new_subsystem` writes into a robot
# repository: in a copy of examples/robot_repo (the fixture is never
# modified), it scaffolds a C++ and a Python subsystem, appends the
# simulation block each `Next:` prints to the robot_sim.toml the first
# scaffold wrote, and runs `bazel test //...`: the graph tests of robot.toml
# and robot_sim.toml, node tests and sim smoke test included.
# REQ-DEV-01, REQ-DEV-02, REQ-DEV-23, REQ-DEV-30.
#
#   tools/check_robot_repo_scaffold.sh [--examples-only] [BAZEL_FLAG...]
#
# First, examples: the fixture's mechanisms must be what new_subsystem
# writes for them. In a copy of the fixture it removes roller/, gate/, their
# subsystem files and their [[subsystems]] entries, runs
# @talos//tools:new_subsystem for roller --lang cpp, then gate --lang py, as
# a robot repository does, and diffs every file those runs wrote (each
# package's sources, tests and testdata/, subsystems/<name>.toml,
# robot.toml and robot_manifest.bzl) against the fixture's; a file of
# either package that they no longer write drifts too. Only the files
# example_exclusions lists, each with its reason, may differ, and each must
# still be written. Every drifting file is named, with its diff, before the
# phase fails. --examples-only stops after this phase.
#
# Then in_tree: what `bazel run //tools:new_robot -- <name> --mechanism
# <mech> --lang cpp` writes inside talOS, whose configuration BUILD no other
# check loads (REQ-DEV-23). In a copy of this checkout's tracked files as
# they are on disk, it runs new_robot for a robot with a C++ mechanism, then
# `bazel test //<robot>/...`, as the robot's README says: its manifest
# sync and graph tests, the mechanism's node test and its bundle, built;
# then tools/trace.py --check on the copy, the robot's package-scope row
# included, under $TALOS_PYTHON when it is set (an interpreter path), else
# `python3`, as tools/source_lints.sh runs it.
#
# Then three variants run in one copy of the fixture, reset between them:
#   plain      the fixture as it is (target coverage not required);
#   coverage   [robot] require_target_coverage = true set before scaffolding,
#              as a commissioned robot resolves it. The fixture's own
#              mechanisms (roller, gate) have no producer, so that variant
#              first gives each the empty [targets] policy the scaffold
#              writes under coverage; otherwise their lanes fail the lint
#              before the scaffold is judged;
#   new_robot  the repository `new_robot --standalone` makes of the fixture
#              (it refuses a fixture file its TEMPLATE does not place)
#              replaces the copy's files: run as @talos//tools:new_robot in
#              the copy, whose output base has built it, into a sibling
#              directory, then moved into the copy's path so that the
#              build reuses that output base (its talOS path, relative to
#              a sibling or absolute, holds there too). It runs `bazel test
#              //...` on the generated repository before scaffolding any
#              mechanisms. Then its prepush.sh, as git's pre-push hook
#              (`--install`) in a scratch git history pushed to a scratch
#              origin: a push changing no config passes, pushing a non-HEAD
#              branch `tune` (and an annotated tag pointing at it) setting
#              `commissioned = true` in robot.toml and a CAN id in a
#              subsystem file while HEAD stays on clean `main` is refused
#              naming each file and key, an up-to-date push of `main` while
#              checked out on dirty `tune` passes (empty stdin), pushing a
#              clean branch and deleting a remote branch still pass while
#              `tune` stays local, `--install` chains an existing
#              stdin-draining custom hook via `pre-push.local` (idempotent on a
#              second `--install`, refusing `tune` and passing an up-to-date
#              push), a custom hook invoking `prepush.sh` without `--hook` and
#              an older `prepush.sh --install` hook both fail closed directing
#              `--install`, `--hook </dev/null` exits 2, and with no origin
#              `bash prepush.sh </dev/null` exits 2; the history is removed
#              after.
#              Then it scaffolds intake and feeder and tests again.
#              Then talOS goes in as its README's git submodule would: a
#              `git archive` of this checkout at talos/, the overrides
#              pointed there, and `bazel build --nobuild //...`, which loads
#              every package and fails if //... descends into talos/ (the
#              .bazelignore new_robot writes keeps it out).
# The copy's MODULE.bazel points @talos (and studio_web), and its .bazelrc
# its import of talos.bazelrc (check_copy_lock.sh's point_rc_at_talos), at
# the talOS checkout holding this script. BAZEL_FLAGs go to every `bazel run` and
# `bazel test` (tools/prepush.sh passes its --disk_cache and
# --nocache_test_results; CI's disk cache comes from its bazelrc).
#
# The copies are ${TMPDIR:-/tmp}/talos-scaffold-check-<uid> and, for
# in_tree, talos-scaffold-in-tree-<uid> beside it, TMPDIR resolved through
# its symlinks (macOS's /var is one), fixed paths so that every
# run reuses their Bazel output bases; one run holds them at a time. On
# every exit their Bazel servers are shut down and the copies removed. Each
# phase prints its time.
#
# Exit: 0 every variant passed, 1 a phase failed, 2 usage or setup error.
set -euo pipefail

die() { echo "scaffold-check: $*" >&2; exit 2; }
examples_only=0
case "${1:-}" in
  -h|--help) sed -n '2,/^set /p' "$0" | sed '$d;s/^# \{0,1\}//'; exit 0 ;;
  --examples-only) examples_only=1; shift ;;
esac
bazel_flags=(${1+"$@"})

talos="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
fixture="$talos/examples/robot_repo"
[ -f "$fixture/MODULE.bazel" ] || die "no fixture at $fixture"
tmp="$(cd "${TMPDIR:-/tmp}" 2>/dev/null && pwd -P)" ||
  die "TMPDIR is not a directory: ${TMPDIR:-/tmp}"
copy="$tmp/talos-scaffold-check-$(id -u)"
in_tree="$tmp/talos-scaffold-in-tree-$(id -u)"
fresh="$tmp/talos-scaffold-new-$(id -u)"
shim_dir="$fresh.bazel-shim"
lock="$copy.lock"
start=$SECONDS

# One run at a time owns the copy's path (and its output base).
# shellcheck source=tools/check_copy_lock.sh
. "$talos/tools/check_copy_lock.sh" || die "cannot read check_copy_lock.sh"
take_copy_lock "$lock" "$copy"
mount_flag="$(sandbox_mount_talos "$talos")"
if [ -n "$mount_flag" ]; then
  bazel_flags+=("$mount_flag")
fi

bazel_started=0
cleanup() {
  if [ "$bazel_started" = 1 ]; then
    local dir
    for dir in "$in_tree" "$copy"; do
      if [ -d "$dir" ]; then
        (cd "$dir" && bazel shutdown >/dev/null 2>&1) || true
      fi
    done
  fi
  remove_copy || true
  if [ -e "$in_tree" ]; then
    chmod -R u+w "$in_tree" 2>/dev/null || true
    rm -rf "$in_tree"
  fi
  rm -f "$in_tree.index" "$in_tree.index.lock"
  rm -f "$copy".*.out "$copy".*.bin
  rm -rf "$fresh" "$fresh.origin.git" "$shim_dir"
  rm -rf "$lock"
}
trap 'exit 130' INT
trap 'exit 143' TERM
trap cleanup EXIT

# phase NAME COMMAND...: runs COMMAND in $here (the copy it works on), its
# output shown, and prints its time; exits 1 when it fails.
here="$copy"
phase() {
  local name="$1"
  shift
  local t0=$SECONDS
  echo "scaffold-check: $name"
  if (cd "$here" && "$@"); then
    echo "scaffold-check: $name ok ($((SECONDS - t0)) s)"
    return 0
  fi
  echo "scaffold-check: $name FAILED ($((SECONDS - t0)) s)"
  exit 1
}

# The fixture's files at $copy, without the links and lockfile a build in
# the checkout leaves there. The copy's own bazel-* links stay, so a reset
# keeps its output base's analysis.
reset_copy() {
  mkdir -p "$copy" || die "cannot make $copy"
  find "$copy" -mindepth 1 -maxdepth 1 ! -name 'bazel-*' -exec rm -rf {} + ||
    die "cannot clear $copy"
  (cd "$fixture" && tar -cf - --exclude='./bazel-*' --exclude=./MODULE.bazel.lock .) |
    (cd "$copy" && tar -xf -) || die "cannot copy $fixture"
  # tools/prepush.sh checks a read-only worktree; the copy must be writable.
  chmod -R u+w "$copy"
  local module="$copy/MODULE.bazel"
  grep -qxF '    path = "../..",' "$module" &&
    grep -qxF '    path = "../../bazel-bin/studio/dist",' "$module" ||
    die "$fixture/MODULE.bazel no longer names talOS as ../..; update this script"
  local talos_sed
  talos_sed="$(printf '%s' "$talos" | sed 's/[\&|]/\\&/g')"
  sed -e "s|^    path = \"\\.\\./\\.\\.\",\$|    path = \"$talos_sed\",|" \
    -e "s|^    path = \"\\.\\./\\.\\./bazel-bin/studio/dist\",\$|    path = \"$talos_sed/bazel-bin/studio/dist\",|" \
    "$module" > "$module.new" && mv "$module.new" "$module" ||
    die "cannot rewrite $module"
  # .bazelrc takes talOS's flags from the same checkout (talos_pin_test).
  local rc="$copy/.bazelrc" status
  grep -qF -- '--workspace_status_command=../../tools/workspace_status.sh' "$rc" ||
    die "$fixture/.bazelrc no longer runs talOS's status script from ../..; update this script"
  status=0
  point_rc_at_talos "$rc" ../.. "$talos" || status=$?
  if [ "$status" = 2 ]; then
    die "cannot rewrite $rc"
  fi
  if [ "$status" = 1 ]; then
    die "$fixture/.bazelrc no longer imports talOS from ../..; update this script"
  fi
}

# build_tool LABEL: builds LABEL once in the current workspace with bazel_flags
# and prints the absolute path to its built executable.
build_tool() {
  local label="$1"
  local target_name="${label##*:}"
  local cquery_out line cand resolved="" exec_root=""
  bazel build ${bazel_flags[@]+"${bazel_flags[@]}"} "$label" >&2 || return 1
  cquery_out="$(bazel cquery ${bazel_flags[@]+"${bazel_flags[@]}"} \
    --ui_event_filters=-info --noshow_progress \
    --output=files "$label")" || return 1
  while IFS= read -r line; do
    [ -n "$line" ] || continue
    case "$line" in
      /*) cand="$line" ;;
      *)
        if [ -e "$line" ]; then
          cand="$PWD/$line"
        else
          if [ -z "$exec_root" ]; then
            exec_root="$(bazel info ${bazel_flags[@]+"${bazel_flags[@]}"} execution_root)" || return 1
          fi
          cand="$exec_root/$line"
        fi
        ;;
    esac
    if [ -f "$cand" ] && [ -x "$cand" ]; then
      if [ "$(basename -- "$cand")" = "$target_name" ]; then
        resolved="$cand"
        break
      fi
      if [ -z "$resolved" ]; then
        resolved="$cand"
      fi
    fi
  done <<< "$cquery_out"
  if [ -z "$resolved" ] || [ ! -x "$resolved" ]; then
    echo "scaffold-check: cannot locate built executable for $label (cquery output: $cquery_out)" >&2
    return 1
  fi
  printf '%s\n' "$resolved"
}

# build_tool_to LABEL PATH: builds LABEL once and records its executable path
# in PATH so subsequent phases (outside phase()'s subshell) can reuse it.
build_tool_to() {
  local bin
  bin="$(build_tool "$1")" || return 1
  printf '%s\n' "$bin" > "$2"
}

# run_built_tool BIN [ARG...]: invokes a Bazel-built executable directly
# against the current workspace without spawning another `bazel run`.
run_built_tool() {
  local bin="$1"
  shift
  env -u RUNFILES_DIR -u RUNFILES_MANIFEST_FILE \
    BUILD_WORKSPACE_DIRECTORY="$PWD" "$bin" ${1+"$@"}
}

# [robot] require_target_coverage = true, and the empty [targets] policy
# for each fixture mechanism whose policy is still the commented default.
require_coverage() {
  awk '{ print } /^\[robot\]$/ { print "require_target_coverage = true" }' \
    robot.toml > robot.toml.new && mv robot.toml.new robot.toml || return 1
  grep -qx 'require_target_coverage = true' robot.toml || return 1
  local file
  for file in subsystems/*.toml; do
    grep -qx '# \[targets\]' "$file" || continue
    printf '%s\n' '' \
      '# Added by tools/check_robot_repo_scaffold.sh: no producer yet.' \
      '[targets]' 'teleop = []' 'autonomous = []' 'test = []' >> "$file"
  done
}

# The repository new_robot makes, in place of the fixture copy's files.
new_robot() {
  rm -rf "$fresh" &&
    bazel run ${bazel_flags[@]+"${bazel_flags[@]}"} @talos//tools:new_robot -- \
      my_robot --standalone "$fresh" || return 1
  find "$copy" -mindepth 1 -maxdepth 1 ! -name 'bazel-*' -exec rm -rf {} + &&
    (cd "$fresh" && tar -cf - .) | (cd "$copy" && tar -xf -) &&
    rm -rf "$fresh"
}

# The generated repository's prepush.sh, git's pre-push hook there, runs
# talOS's commissioning check (REQ-DEV-33, RULES.md 4) on its own history.
# Git runs with no global or system config, so no hooksPath or identity of
# the host's applies. `@talos//tools:check_commissioning` is built once here and
# invoked directly across all subcases via a local `bazel` shim on PATH so
# `prepush.sh` runs unmodified without spawning ~9 redundant `bazel run`
# invocations.
commissioning_step() {
  local origin="$fresh.origin.git" out status check_bin real_bazel
  check_bin="$(build_tool @talos//tools:check_commissioning)" || return 1
  real_bazel="$(command -v bazel)" || return 1
  rm -rf "$shim_dir" && mkdir -p "$shim_dir" || return 1
  cat > "$shim_dir/bazel" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
orig_args=(${1+"$@"})
if [ "${1:-}" = run ]; then
  shift
  target=""
  saw_sep=0
  while [ "$#" -gt 0 ]; do
    case "$1" in
      --)
        shift
        saw_sep=1
        break
        ;;
      -*)
        shift
        ;;
      *)
        if [ -z "$target" ]; then
          target="$1"
          shift
        else
          target=""
          break
        fi
        ;;
    esac
  done
  if [ "$saw_sep" = 1 ] && [ "$target" = "@talos//tools:check_commissioning" ]; then
    exec env -u RUNFILES_DIR -u RUNFILES_MANIFEST_FILE \
      BUILD_WORKSPACE_DIRECTORY="$PWD" \
      "$TALOS_SCAFFOLD_CHECK_COMMISSIONING_BIN" ${1+"$@"}
  fi
fi
exec "$TALOS_SCAFFOLD_REAL_BAZEL" ${orig_args[@]+"${orig_args[@]}"}
EOF
  chmod +x "$shim_dir/bazel" || return 1
  export TALOS_SCAFFOLD_CHECK_COMMISSIONING_BIN="$check_bin" \
    TALOS_SCAFFOLD_REAL_BAZEL="$real_bazel" \
    PATH="$shim_dir:$PATH"
  export GIT_CONFIG_GLOBAL=/dev/null GIT_CONFIG_NOSYSTEM=1 \
    GIT_AUTHOR_NAME=scaffold GIT_AUTHOR_EMAIL=scaffold@example.com \
    GIT_COMMITTER_NAME=scaffold GIT_COMMITTER_EMAIL=scaffold@example.com
  rm -rf .git "$origin" && git init -q --bare "$origin" && git init -q &&
    git add -A && git commit -qm "my_robot: new_robot --standalone" &&
    git remote add origin "$origin" &&
    git push -q origin HEAD:refs/heads/main && git fetch -q origin &&
    git branch -M main &&
    bash prepush.sh --install || return 1
  printf '\n%s\n' 'A note.' >> README.md &&
    git commit -qam "docs: a note" &&
    git push -q origin HEAD:refs/heads/main ||
    { echo "prepush.sh refused a push that changes no config" >&2; return 1; }
  git fetch -q origin || return 1
  # Dirty branch `tune` plus an annotated tag `v1` pointing to it, while HEAD
  # returns to clean `main`: pushing `tune`, `main tune`, or `v1` must fail.
  git checkout -q -b tune &&
    sed 's/^commissioned = false$/commissioned = true/' robot.toml \
      > robot.toml.new && mv robot.toml.new robot.toml &&
    printf '%s\n' '' '[motors.spare]' 'type = "TalonFX"' 'can_id = 9' \
      >> subsystems/teleop.toml &&
    git commit -qam "my_robot: tidy the config" &&
    git tag -a v1 -m "release v1" &&
    git checkout -q main || return 1
  if out="$(git push origin tune 2>&1)"; then
    echo "prepush.sh let a non-HEAD branch push set commissioned = true and a CAN id" >&2
    return 1
  fi
  printf '%s\n' "$out"
  grep -qF 'robot.toml: changes commissioned at robot.commissioned from false to true' <<< "$out" &&
    grep -qF 'subsystems/teleop.toml: sets a CAN id: motors.spare.can_id = 9' <<< "$out" ||
    { echo "prepush.sh's refusal names not both robot.toml's commissioned and teleop.toml's can_id" >&2; return 1; }
  if out="$(git push origin v1 2>&1)"; then
    echo "prepush.sh let an annotated tag push carry an uncommissioned commit" >&2
    return 1
  fi
  # Clean branch push and deletion still pass while dirty `tune` stays local,
  # and an up-to-date push of `main` while checked out on dirty `tune` passes
  # (git sends empty stdin when nothing is being pushed).
  git branch scratch_clean &&
    git push -q origin scratch_clean &&
    git push -q origin --delete scratch_clean ||
    { echo "prepush.sh refused a clean branch push or deletion" >&2; return 1; }
  git checkout -q tune &&
    git push -q origin main &&
    git checkout -q main ||
    { echo "prepush.sh refused an up-to-date push while checked out on dirty tune" >&2; return 1; }
  # `--install` chains an existing stdin-draining custom hook via
  # `pre-push.local`, buffers stdin once so BOTH `pre-push.local` receives
  # git's exact stdin and dirty `tune` is still refused from clean `main` while
  # up-to-date `main` passes, and is idempotent (without re-chaining
  # `pre-push.local`) on a second `--install`.
  local hook local_hook local_seen before_local tune_oid zero_oid expected_line
  hook="$(git rev-parse --path-format=absolute --git-path hooks)/pre-push" &&
    local_hook="$hook.local" &&
    local_seen="$copy.local_hook.out" &&
    tune_oid="$(git rev-parse refs/heads/tune)" || return 1
  zero_oid="$(printf '%040d' 0)"
  printf '#!/bin/sh\ncat > "%s"\n' "$local_seen" > "$hook" &&
    chmod +x "$hook" || return 1
  bash prepush.sh --install >/dev/null ||
    { echo "prepush.sh --install failed to chain a custom hook" >&2; return 1; }
  [ -x "$local_hook" ] ||
    { echo "prepush.sh --install did not move existing hook to $local_hook" >&2; return 1; }
  before_local="$(cat "$local_hook")" || return 1
  bash prepush.sh --install >/dev/null ||
    { echo "second prepush.sh --install failed on chained hook" >&2; return 1; }
  [ "$(cat "$local_hook")" = "$before_local" ] ||
    { echo "second prepush.sh --install modified $local_hook" >&2; return 1; }
  if out="$(git push origin tune 2>&1)"; then
    echo "chained pre-push.local hook let dirty tune pass" >&2
    return 1
  fi
  grep -qF 'robot.toml: changes commissioned' <<< "$out" ||
    { echo "chained hook refusal did not name robot.toml: $out" >&2; return 1; }
  expected_line="refs/heads/tune $tune_oid refs/heads/tune $zero_oid"
  [ "$(cat "$local_seen")" = "$expected_line" ] ||
    { echo "pre-push.local did not receive git's exact stdin (got: $(cat "$local_seen"))" >&2; return 1; }
  git push -q origin main ||
    { echo "chained hook refused an up-to-date push" >&2; return 1; }
  [ ! -s "$local_seen" ] ||
    { echo "pre-push.local saw non-empty stdin on up-to-date push" >&2; return 1; }
  rm -f "$local_hook" "$local_seen"
  # A custom hook invoking `prepush.sh` without `--hook` (old manual advice)
  # must be refused by `--install` (directing removal of that line) AND fail
  # closed on `git push` when git's pre-push lines arrive on stdin; an older
  # auto-generated hook must also fail closed until `--install` upgrades it.
  printf '%s\n' '#!/bin/sh' 'bash ./prepush.sh || exit 1' > "$hook" &&
    chmod +x "$hook" || return 1
  if out="$(bash prepush.sh --install 2>&1)"; then
    echo "prepush.sh --install chained a custom hook invoking prepush.sh without --hook" >&2
    return 1
  fi
  grep -qF -- 'remove that line' <<< "$out" ||
    { echo "refusal of unhooked custom hook did not instruct removing the line: $out" >&2; return 1; }
  if out="$(git push origin tune 2>&1)"; then
    echo "custom hook omitting --hook let dirty tune pass" >&2
    return 1
  fi
  grep -qF -- 'without --hook' <<< "$out" ||
    { echo "custom hook without --hook did not name the cause: $out" >&2; return 1; }
  printf '%s\n' '#!/bin/sh' '# Written by prepush.sh --install.' \
    'exec bash ./prepush.sh' > "$hook" && chmod +x "$hook" || return 1
  if out="$(git push origin tune 2>&1)"; then
    echo "prepush.sh let an older installed hook pass dirty tune" >&2
    return 1
  fi
  grep -qF -- '--install' <<< "$out" ||
    { echo "older hook refusal did not direct re-running --install: $out" >&2; return 1; }
  bash prepush.sh --install >/dev/null || return 1
  # `--hook` requires git's stdin pipe (refuses /dev/null).
  status=0
  bash prepush.sh --hook origin </dev/null >/dev/null 2>&1 || status=$?
  [ "$status" = 2 ] ||
    { echo "prepush.sh --hook </dev/null exited $status, not 2" >&2; return 1; }
  git remote remove origin
  status=0
  bash prepush.sh </dev/null || status=$?
  [ "$status" = 2 ] ||
    { echo "prepush.sh with no origin exited $status, not 2" >&2; return 1; }
  git reset -q --hard HEAD~1 && rm -rf .git "$origin" "$shim_dir"
}

# talOS held at talos/ as a submodule is, the overrides and .bazelrc's
# import pointed there, and every package of //... loaded.
as_submodule() {
  mkdir talos && git -C "$talos" archive HEAD | tar -xf - -C talos ||
    return 1
  sed -e 's|^    path = "[^"]*/bazel-bin/studio/dist",$|    path = "talos/bazel-bin/studio/dist",|' \
    -e '/talos\/bazel-bin/!s|^    path = "[^"]*",$|    path = "talos",|' \
    MODULE.bazel > MODULE.bazel.new && mv MODULE.bazel.new MODULE.bazel ||
    return 1
  grep -qxF '    path = "talos",' MODULE.bazel &&
    grep -qxF '    path = "talos/bazel-bin/studio/dist",' MODULE.bazel ||
    { echo "MODULE.bazel: no override to point at talos/" >&2; return 1; }
  sed -e 's|^import .*/talos\.bazelrc$|import %workspace%/talos/talos.bazelrc|' \
    -e 's|--workspace_status_command=.*/tools/workspace_status\.sh$|--workspace_status_command=talos/tools/workspace_status.sh|' \
    .bazelrc > .bazelrc.new && mv .bazelrc.new .bazelrc || return 1
  grep -qxF 'import %workspace%/talos/talos.bazelrc' .bazelrc ||
    { echo ".bazelrc: no import of talos.bazelrc to point at talos/" >&2; return 1; }
  bazel build --nobuild ${bazel_flags[@]+"${bazel_flags[@]}"} //...
}

# scaffold NAME LANG: its output also kept in $copy.NAME.out for append_sim.
scaffold() {
  run_built_tool "$new_subsystem_bin" "$1" --lang "$2" |
    tee "$copy.$1.out"
}

# append_sim NAME: appends the simulation block NAME's `Next:` printed to
# robot_sim.toml, which the first scaffold wrote with its sim_graph_test.
append_sim() {
  local block
  block="$(awk '/gains zero:$/ { on = 1; next } /^  Then / { on = 0 }
    on { sub(/^    /, ""); print }' "$copy.$1.out")" || return 1
  [ -n "$block" ] && [ -f robot_sim.toml ] ||
    { echo "no simulation block in $1's Next:, or no robot_sim.toml" >&2; return 1; }
  printf '%s\n' "$block" >> robot_sim.toml
}

# The fixture's mechanisms, NAME:LANG, in the order they were scaffolded
# (each one's placeholder CAN id and teleop button follow from those before).
examples=(roller:cpp gate:py)

# Files new_subsystem writes for the examples that the fixture deliberately
# holds otherwise, relative to the fixture; each line says why. Every other
# file it writes must be the fixture's byte for byte.
example_exclusions=(
  # The first mechanism's scaffold gives a robot repository its simulation
  # config (robot_sim.toml, its manifest, and their tests in BUILD.bazel,
  # with //:sim retargeted to it); the fixture keeps //:sim on robot.toml
  # and has no simulation config, so that new_robot --standalone, which
  # copies it, starts without one.
  robot_sim.toml
  robot_sim_manifest.bzl
  BUILD.bazel
)

# The examples' files and their [[subsystems]] entries, gone from the copy
# so that new_subsystem can write them again.
remove_examples() {
  local entry name names=()
  for entry in "${examples[@]}"; do
    name="${entry%%:*}"
    names+=("$name")
    rm -rf "${name:?}" "subsystems/$name.toml" || return 1
  done
  awk -v drop="${names[*]}" '
    BEGIN { n = split(drop, d, " ")
            for (i = 1; i <= n; i++) skip["name = \"" d[i] "\""] = 1 }
    { line[NR] = $0 }
    END {
      for (i = 1; i <= NR; i++) {
        if (line[i] == "[[subsystems]]" && (line[i + 1] in skip)) {
          if (out > 0 && kept[out] == "") out--
          while (i + 1 <= NR && line[i + 1] != "") i++
          continue
        }
        kept[++out] = line[i]
      }
      for (i = 1; i <= out; i++) print kept[i]
    }' robot.toml > robot.toml.new && mv robot.toml.new robot.toml || return 1
  for name in "${names[@]}"; do
    ! grep -qxF "name = \"$name\"" robot.toml ||
      { echo "robot.toml: cannot remove the [[subsystems]] entry of $name" >&2; return 1; }
  done
}

# Scaffolds each example into the copy, using the already-built
# @talos//tools:new_subsystem binary; the paths each run wrote (its
# `wrote <path>` lines, relative to the repository) are listed in
# $copy.examples.out.
scaffold_examples() {
  local entry out
  : > "$copy.examples.out" || return 1
  for entry in "${examples[@]}"; do
    out="$(run_built_tool "$new_subsystem_bin" \
      "${entry%%:*}" --lang "${entry#*:}")" ||
      { printf '%s\n' "$out"; return 1; }
    sed -n 's|^wrote ||p' <<< "$out" >> "$copy.examples.out"
  done
  [ -s "$copy.examples.out" ] ||
    { echo "new_subsystem printed no \`wrote <path>\` line" >&2; return 1; }
  # A path it shows absolute is outside the repository.
  ! grep '^/' "$copy.examples.out" >&2 ||
    { echo "new_subsystem wrote the paths above outside the repository" >&2; return 1; }
}

# Each file the scaffolds wrote equals the fixture's, but for
# example_exclusions, each of which they still write, and each file of an
# example's package is one they wrote. Names every file that drifts, not
# only the first.
examples_match() {
  local path excluded entry drift=() wrote
  wrote="$(sort -u "$copy.examples.out")"
  while IFS= read -r path; do
    for excluded in "${example_exclusions[@]}"; do
      if [ "$path" = "$excluded" ]; then
        continue 2
      fi
    done
    if [ ! -f "$fixture/$path" ]; then
      echo "examples/robot_repo/$path: new_subsystem writes it, the fixture lacks it"
      drift+=("$path")
    elif ! diff -u --label "examples/robot_repo/$path" \
        --label "new_subsystem's $path" "$fixture/$path" "$path"; then
      drift+=("$path")
    fi
  done <<< "$wrote"
  for excluded in "${example_exclusions[@]}"; do
    if grep -qxF "$excluded" <<< "$wrote"; then
      continue
    fi
    echo "example_exclusions: new_subsystem no longer writes $excluded; drop it"
    drift+=("$excluded")
  done
  for entry in "${examples[@]}"; do
    while IFS= read -r path; do
      if grep -qxF "$path" <<< "$wrote"; then
        continue
      fi
      echo "examples/robot_repo/$path: new_subsystem no longer writes it"
      drift+=("$path")
    done < <(cd "$fixture" && find "${entry%%:*}" -type f | sort)
  done
  if [ "${#drift[@]}" = 0 ]; then
    return 0
  fi
  printf 'examples/robot_repo drifts from new_subsystem in %s:\n' \
    "${#drift[@]} file(s)" >&2
  printf '  examples/robot_repo/%s\n' "${drift[@]}" >&2
  echo "Carry the diffs above into the fixture (or into new_subsystem's" \
    "templates), or list a file the fixture changes on purpose, with its" \
    "reason, in example_exclusions of tools/check_robot_repo_scaffold.sh." >&2
  return 1
}

# This checkout's tracked files, as they are on disk (a deleted one left
# out), at $in_tree: a workspace new_robot can write into. git writes them,
# from a scratch index that `add -u` brings up to the working tree, so no
# tar or cp flag differs between GNU and BSD hosts, and the files are
# writable whatever the checkout's modes (tools/prepush.sh's is read-only).
copy_talos() {
  local index="$in_tree.index" status=0
  if [ -e "$in_tree" ]; then
    chmod -R u+w "$in_tree" 2>/dev/null || true
    rm -rf "$in_tree" || return 1
  fi
  mkdir -p "$in_tree" &&
    cp "$(git -C "$talos" rev-parse --path-format=absolute --git-path index)" \
      "$index" || return 1
  (cd "$talos" && GIT_INDEX_FILE="$index" git add -u &&
    GIT_INDEX_FILE="$index" git checkout-index -a --prefix="$in_tree/") ||
    status=$?
  rm -f "$index"
  return "$status"
}

reset_copy
phase "examples: remove roller and gate" remove_examples
bazel_started=1
phase "examples: build @talos//tools:new_subsystem once" \
  build_tool_to "@talos//tools:new_subsystem" "$copy.new_subsystem.bin"
new_subsystem_bin="$(cat "$copy.new_subsystem.bin")"
phase "examples: scaffold roller (cpp) and gate (py)" scaffold_examples
phase "examples: what new_subsystem wrote is the fixture's" examples_match
if [ "$examples_only" = 1 ]; then
  echo "scaffold-check: examples passed in $((SECONDS - start)) s"
  exit 0
fi

in_tree_robot=scaffold_bot
here="$tmp"
phase "in_tree: copy this checkout" copy_talos
here="$in_tree"
bazel_started=1
phase "in_tree: new_robot $in_tree_robot --mechanism intake --lang cpp" \
  bazel run ${bazel_flags[@]+"${bazel_flags[@]}"} //tools:new_robot -- \
  "$in_tree_robot" --mechanism intake --lang cpp
phase "in_tree: bazel test //$in_tree_robot/..." \
  bazel test --test_output=errors ${bazel_flags[@]+"${bazel_flags[@]}"} \
  "//$in_tree_robot/..."
# The trace lists what git tracks: the copy, robot included, as its first
# commit would hold it.
phase "in_tree: tools/trace.py --check" sh -c \
  'git init -q && git add -A && "${TALOS_PYTHON:-python3}" tools/trace.py --check'
(cd "$in_tree" && bazel shutdown >/dev/null 2>&1) || true
here="$copy"

for variant in plain coverage new_robot; do
  reset_copy
  if [ "$variant" = coverage ]; then
    phase "$variant: require target coverage" require_coverage
  fi
  bazel_started=1
  if [ "$variant" = new_robot ]; then
    phase "$variant: new_robot --standalone" new_robot
    phase "$variant: bazel test //... (as generated)" \
      bazel test --test_output=errors ${bazel_flags[@]+"${bazel_flags[@]}"} //...
    phase "$variant: prepush.sh refuses a commissioning push" \
      commissioning_step
  fi
  phase "$variant: scaffold intake (cpp)" scaffold intake cpp
  phase "$variant: scaffold feeder (py)" scaffold feeder py
  phase "$variant: append both simulation blocks to robot_sim.toml" \
    eval 'append_sim intake && append_sim feeder'
  phase "$variant: bazel test //..." \
    bazel test --test_output=errors ${bazel_flags[@]+"${bazel_flags[@]}"} //...
  if [ "$variant" = new_robot ]; then
    phase "$variant: talOS as a submodule, bazel build --nobuild //..." \
      as_submodule
  fi
done
echo "scaffold-check: every variant passed in $((SECONDS - start)) s"
