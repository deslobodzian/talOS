# Sourced by tools/prepush.sh, tools/check_robot_repo_scaffold.sh and
# tools/check_robot_repository.sh, which each hold a fixed scratch path under
# a directory/pid lock. The caller defines die() (and $copy when using
# remove_copy).
#
#   take_copy_lock LOCK WHAT [CALLER]
#                              mkdir LOCK, or take it from a dead holder;
#                              dies naming CALLER (default "check") and WHAT
#                              when a live run holds it. One run at a time
#                              owns a fixed scratch path (so every run reuses
#                              one Bazel output base).
#   point_rc_at_talos RC FROM TALOS
#                              rewrites the copy's .bazelrc RC so that its
#                              `import %workspace%/FROM/talos.bazelrc` and a
#                              `--workspace_status_command=FROM/tools/...`
#                              name the checkout TALOS instead (FROM: where
#                              the repository keeps talOS, `talos` for the
#                              submodule, `../..` for examples/robot_repo);
#                              otherwise the copy would read the flags of the
#                              talOS it pins, or of an empty submodule
#                              directory. Returns 1 when RC has no such
#                              import (RC is then unchanged but for the
#                              status command), 2 when it cannot rewrite RC.
#   remove_copy                removes $copy, write-protected files included.
#
# The pid file appears whole (written beside it, then renamed), as in
# tools/prepush.sh, so a lock without one is being taken, or its run was
# killed while taking it. A dead holder's lock is retaken under a second
# lock, $lock.retake, held until the new pid is written: two runs that both
# read the dead pid cannot both remove and retake it, since the second finds
# the retake lock (or, after it, a live pid).
_copy_lock_cleanup() {
  [ -n "${_copy_retake_dir:-}" ] && rmdir "$_copy_retake_dir" 2>/dev/null || true
  [ -n "${_copy_lock_dir:-}" ] && rm -rf "$_copy_lock_dir"
}

take_copy_lock() {
  local lock="$1" what="$2" caller="${3:-check}" holder
  _copy_lock_dir=""
  _copy_retake_dir=""
  if ! mkdir "$lock" 2>/dev/null; then
    [ -f "$lock/pid" ] ||
      die "$lock has no pid yet: another $caller is starting (if none is, rmdir $lock)"
    holder="$(cat "$lock/pid" 2>/dev/null || true)"
    case "$holder" in
      ''|*[!0-9]*)
        die "$lock has no valid pid: another $caller is starting or releasing it (if none is, remove $lock)"
        ;;
    esac
    if kill -0 "$holder" 2>/dev/null; then
      die "another $caller (pid $holder) is using $what"
    fi
    mkdir "$lock.retake" 2>/dev/null ||
      die "another $caller is retaking $lock from a dead run (if none is, rmdir $lock.retake)"
    _copy_retake_dir="$lock.retake"
    trap 'exit 130' INT
    trap 'exit 143' TERM
    trap 'exit 129' HUP
    trap _copy_lock_cleanup EXIT
    # Under the retake lock: the lock must still be the dead holder's.
    if [ "$(cat "$lock/pid" 2>/dev/null || true)" != "$holder" ]; then
      rmdir "$lock.retake"
      _copy_retake_dir=""
      trap - EXIT INT TERM HUP
      die "another $caller took $lock first"
    fi
    rm -rf "$lock"
    if ! mkdir "$lock" 2>/dev/null; then
      die "cannot take $lock"
    fi
    _copy_lock_dir="$lock"
    if ! { echo $$ > "$lock/pid.$$" && mv -f "$lock/pid.$$" "$lock/pid"; }; then
      die "cannot take $lock"
    fi
    rmdir "$lock.retake"
    _copy_retake_dir=""
  else
    _copy_lock_dir="$lock"
    trap 'exit 130' INT
    trap 'exit 143' TERM
    trap 'exit 129' HUP
    trap _copy_lock_cleanup EXIT
    { echo $$ > "$lock/pid.$$" && mv -f "$lock/pid.$$" "$lock/pid"; } ||
      die "cannot write $lock/pid"
  fi
}

remove_copy() {
  if [ -e "$copy" ]; then
    chmod -R u+w "$copy" 2>/dev/null
    rm -rf "$copy"
  fi
}

point_rc_at_talos() {
  local rc="$1" from to found=1
  # FROM as a sed pattern, TALOS as a sed replacement, `|` delimited.
  from="$(printf '%s' "$2" | sed 's/[][\.*^$|]/\\&/g')"
  to="$(printf '%s' "$3" | sed 's/[\&|]/\\&/g')"
  [ -f "$rc" ] || return 1
  grep -qxF "import %workspace%/$2/talos.bazelrc" "$rc" && found=0
  sed -e "s|^import %workspace%/$from/talos\\.bazelrc\$|import $to/talos.bazelrc|" \
    -e "s|--workspace_status_command=$from/tools/|--workspace_status_command=$to/tools/|" \
    "$rc" > "$rc.new" && mv "$rc.new" "$rc" || return 2
  return "$found"
}

# Bazel 8's Linux sandbox mounts a private tmpfs over /tmp
# (--incompatible_sandbox_hermetic_tmp), hiding any local_path_override or
# --override_module checkout under /tmp (such as tools/prepush.sh's worktree).
# Prints the --sandbox_add_mount_pair flag needed to expose TALOS inside the
# sandbox when running on Linux with TALOS under /tmp; prints nothing otherwise.
sandbox_mount_talos() {
  local talos_dir="$1"
  if [ "$(uname -s)" = Linux ]; then
    case "$talos_dir" in
      /tmp/*) printf '%s\n' "--sandbox_add_mount_pair=$talos_dir" ;;
    esac
  fi
}
