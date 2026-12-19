#!/usr/bin/env bash
#
# Before a push: talOS's commissioning check (REQ-DEV-33) on this repository's history.
# Only a person at the robot sets `commissioned` or changes a CAN id or bus,
# in a commit carrying the trailer `Commissioned-By: <name>`
# (`git commit --trailer "Commissioned-By: <name>"`; talOS's
# docs/BRINGUP.md, "Human commissioning").
#
#   bash prepush.sh                     check every commit in origin/main..HEAD
#   bash prepush.sh --install           make it git's pre-push hook, so every
#                                       `git push` runs it on the pushed refs
#   bash prepush.sh --hook [REM [URL]]  git pre-push hook entry point: reads
#                                       pushed refs from stdin
#
# Manual runs invoke `bazel run @talos//tools:check_commissioning -- --base
# origin/main` on HEAD (refusing with exit 2 if an older `prepush.sh --install`
# hook without `--hook` is still installed or if non-tty stdin carries
# pre-push-shaped lines from a custom hook that omitted `--hook`, so stale
# hooks fail closed until upgraded). `--install` writes a pre-push hook calling
# `prepush.sh --hook "$@"` — upgrading an earlier `prepush.sh --install` hook
# in place, or moving an existing custom hook to `pre-push.local` and writing a
# wrapper that buffers stdin once and feeds both `pre-push.local` and
# `prepush.sh --hook` (undo with `mv <pre-push.local> <pre-push>` using the
# paths `--install` printed). `--install` refuses to chain a custom hook that
# already invokes `prepush.sh` without `--hook`, directing the user to remove
# that line first. `--hook` requires git's stdin pipe (`[ -p /dev/stdin ]`,
# refusing a terminal or `/dev/null`) and runs `check_commissioning --pre-push`
# on `<local_ref> <local_oid> <remote_ref> <remote_oid>` stdin lines (skipping
# deletions, peeling tags to commits, using the remote's `main` branch for new
# refs or unfetched remote commits, exiting 0 without judging HEAD when stdin
# is empty because git sends no lines when nothing is pushed, and failing
# closed on malformed lines or unrelated histories). Git's stdin pipe must
# reach `--hook` unchanged: any external wrapper that drains or drops stdin
# before `--hook` passes silently.
#
# Each checked commit that adds, changes or removes `commissioned`, a `can_id`
# or `bus`, an `include`, or a `[[subsystems]]` `path` or `defaults` in any
# `*.toml` (or a file a config points at) without the trailer is printed as
# `<commit> <file>: <what>`. A config moved, renamed or added whole counts,
# so a commit that adds a mechanism's subsystem file needs the trailer too.
#
# Exit: 0 no such commit, 1 one or more (the push is refused), 2 it cannot
# tell which commits are new (no remote `main`: fetch it; before the first
# push there is none, so install the hook after it), an older hook without
# `--hook` is still in use, `--hook` did not receive a pipe on stdin, or
# another git or usage error.
set -uo pipefail

here="$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)" ||
  exit 2
cd "$here" || exit 2

old_hook_body() {
  printf '%s\n' \
    "#!/bin/sh" \
    "# Written by ${1}prepush.sh --install." \
    "exec bash ./${1}prepush.sh"
}

write_hook_atomic() {
  local dest="$1" content="$2" tmp
  tmp="$dest.tmp.$$"
  mkdir -p "$(dirname "$dest")" &&
    printf '%s\n' "$content" > "$tmp" &&
    chmod +x "$tmp" &&
    mv "$tmp" "$dest" || {
      rm -f "$tmp"
      return 1
    }
}

case "${1:-}" in
  --install)
    if [ "$#" -ne 1 ]; then
      echo "usage: bash prepush.sh [--install]" >&2
      exit 2
    fi
    hooks_dir="$(git rev-parse --path-format=absolute --git-path hooks)" &&
      prefix="$(git rev-parse --show-prefix)" || exit 2
    hook="$hooks_dir/pre-push"
    local_hook="$hooks_dir/pre-push.local"
    # git runs a hook from the top of the work tree.
    body="#!/bin/sh
# Written by ${prefix}prepush.sh --install.
exec bash \"./${prefix}prepush.sh\" --hook \"\$@\""
    chained_body="#!/bin/sh
# Written by ${prefix}prepush.sh --install (chaining pre-push.local).
[ -p /dev/stdin ] || { echo 'prepush: hook expects git pre-push stdin pipe' >&2; exit 2; }
in=\$(cat)
hook_dir=\$(dirname -- \"\$0\")
{ [ -z \"\$in\" ] || printf '%s\\n' \"\$in\"; } | \"\$hook_dir/pre-push.local\" \"\$@\" || exit 1
{ [ -z \"\$in\" ] || printf '%s\\n' \"\$in\"; } | bash \"./${prefix}prepush.sh\" --hook \"\$@\" || exit 1"
    old_body="$(old_hook_body "$prefix")"
    if [ -L "$hook" ]; then
      echo "prepush: $hook is a symlink; refusing to overwrite it" >&2
      exit 2
    fi
    if [ -L "$local_hook" ]; then
      echo "prepush: $local_hook is a symlink; refusing to overwrite it" >&2
      exit 2
    fi
    if [ -e "$hook" ] && [ ! -f "$hook" ]; then
      echo "prepush: $hook is not a regular file; refusing to overwrite it" >&2
      exit 2
    fi
    if [ -e "$local_hook" ] && [ ! -f "$local_hook" ]; then
      echo "prepush: $local_hook is not a regular file; refusing to use it" >&2
      exit 2
    fi
    if [ ! -e "$hook" ]; then
      if [ -e "$local_hook" ]; then
        echo "prepush: $local_hook exists without a chained $hook; move or remove it before re-running --install" >&2
        exit 2
      fi
      write_hook_atomic "$hook" "$body" || exit 2
      echo "prepush: installed $hook"
      exit 0
    fi
    existing="$(cat "$hook" 2>/dev/null || true)"
    if [ "$existing" = "$body" ] || [ "$existing" = "$old_body" ]; then
      if [ -e "$local_hook" ]; then
        echo "prepush: $local_hook exists without a chained $hook; move or remove it before re-running --install" >&2
        exit 2
      fi
      write_hook_atomic "$hook" "$body" || exit 2
      echo "prepush: installed $hook"
      exit 0
    fi
    if [ "$existing" = "$chained_body" ]; then
      if [ ! -f "$local_hook" ] || [ ! -x "$local_hook" ]; then
        echo "prepush: $hook chains $local_hook, which is missing or not executable; fix or remove it before re-running --install" >&2
        exit 2
      fi
      write_hook_atomic "$hook" "$chained_body" || exit 2
      echo "prepush: installed $hook (chaining $local_hook)"
      exit 0
    fi
    if [ ! -x "$hook" ]; then
      echo "prepush: $hook exists and is not executable; remove or \`chmod +x \"$hook\"\` before re-running --install" >&2
      exit 2
    fi
    has_unhooked_prepush=0
    while IFS= read -r line || [ -n "$line" ]; do
      stripped="${line#"${line%%[![:space:]]*}"}"
      case "$stripped" in
        ""|\#*) continue ;;
      esac
      if [[ "$stripped" =~ prepush\.sh ]] &&
        [[ ! "$stripped" =~ prepush\.sh[\"\']?[[:space:]]+--hook ]]; then
        has_unhooked_prepush=1
        break
      fi
    done < "$hook"
    if [ "$has_unhooked_prepush" = 1 ]; then
      echo "prepush: $hook already invokes prepush.sh without --hook; remove that line from $hook before re-running \`bash ${prefix}prepush.sh --install\`" >&2
      exit 2
    fi
    if [ -e "$local_hook" ]; then
      echo "prepush: $local_hook already exists; refusing to overwrite it" >&2
      exit 2
    fi
    tmp_hook="$hook.tmp.$$"
    mkdir -p "$(dirname "$hook")" &&
      printf '%s\n' "$chained_body" > "$tmp_hook" &&
      chmod +x "$tmp_hook" || {
        rm -f "$tmp_hook"
        exit 2
      }
    cp -p "$hook" "$local_hook" && mv "$tmp_hook" "$hook" || {
      rm -f "$tmp_hook" "$local_hook"
      exit 2
    }
    echo "prepush: moved existing $hook to $local_hook and installed chained $hook (undo: mv \"$local_hook\" \"$hook\")"
    exit 0
    ;;
  --hook)
    if [ "$#" -gt 3 ]; then
      echo "usage: bash prepush.sh [--install | --hook [REMOTE [URL]]]" >&2
      exit 2
    fi
    if [ ! -p /dev/stdin ]; then
      echo "prepush: --hook is for git's pre-push hook; run 'bash prepush.sh' to check by hand; a client that runs hooks without stdin cannot be checked" >&2
      exit 2
    fi
    check_args=(--pre-push)
    if [ "$#" -ge 2 ] && [ -n "$2" ]; then
      check_args+=("--remote=$2")
    fi
    # Bazel exits 1 itself when the build fails; anything but 0 refuses a push.
    exec bazel run --ui_event_filters=-info --noshow_progress \
      @talos//tools:check_commissioning -- "${check_args[@]}"
    ;;
  "")
    if [ "$#" -ne 0 ]; then
      echo "usage: bash prepush.sh [--install]" >&2
      exit 2
    fi
    prefix=""
    if hooks_dir="$(git rev-parse --path-format=absolute --git-path hooks 2>/dev/null)" &&
      prefix="$(git rev-parse --show-prefix 2>/dev/null)"; then
      hook="$hooks_dir/pre-push"
      if [ -f "$hook" ] && [ ! -L "$hook" ] &&
        [ "$(cat "$hook" 2>/dev/null || true)" = "$(old_hook_body "$prefix")" ]; then
        echo "prepush: $hook is an older hook that checks HEAD instead of pushed refs; re-run \`bash ${prefix}prepush.sh --install\`" >&2
        exit 2
      fi
    fi
    if [ ! -t 0 ]; then
      first_line=""
      IFS= read -r -t 1 first_line || true
      hex40='[0-9a-fA-F]{40}'
      hex64='[0-9a-fA-F]{64}'
      if [[ "$first_line" =~ ^.+[[:space:]]${hex40}[[:space:]][^[:space:]]+[[:space:]]${hex40}$ ]] ||
         [[ "$first_line" =~ ^.+[[:space:]]${hex64}[[:space:]][^[:space:]]+[[:space:]]${hex64}$ ]]; then
        echo "prepush: called as a hook without --hook; re-run \`bash ${prefix}prepush.sh --install\`" >&2
        exit 2
      fi
    fi
    # Bazel exits 1 itself when the build fails; anything but 0 refuses a push.
    exec bazel run --ui_event_filters=-info --noshow_progress \
      @talos//tools:check_commissioning -- --base origin/main
    ;;
  *)
    echo "usage: bash prepush.sh [--install]" >&2
    exit 2
    ;;
esac
