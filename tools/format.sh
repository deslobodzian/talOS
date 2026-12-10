#!/usr/bin/env bash
#
# Run clang-format 18, the version CI runs, on the C/C++ files changed against
# a base: CI's clang-format selection for committed changes (files changed
# since the base, deletions excluded, *.c *.cc *.cpp *.h *.hpp, third_party/
# excluded), plus uncommitted edits and untracked files git does not ignore,
# so a file fails here before it is committed rather than in CI after.
# Tool setup: tools/clang18.sh.
#
#   tools/format.sh [--check | --fix] [--base <ref> | --all]
#
#   --check   (default) list files that need formatting; exit 1 if any
#   --fix     rewrite them in place
#   --base    diff against the merge base with <ref> (default origin/main)
#   --all     every tracked C/C++ file
#
# Exit: 0 clean, 1 files need formatting, 2 usage or tool error.
set -euo pipefail
script_dir="$(CDPATH='' cd -- "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
cd "$(git rev-parse --show-toplevel)"
. "$script_dir/clang18.sh"

mode=check
base_arg=origin/main
while [ $# -gt 0 ]; do
  case "$1" in
    --check) mode=check ;;
    --fix) mode=fix ;;
    --all) base_arg=--all ;;
    --base)
      [ $# -ge 2 ] || clang18_die "--base needs a ref"
      [ "$2" != "--all" ] || clang18_die "use --all instead of --base --all"
      base_arg="$2"
      shift ;;
    -h|--help) sed -n '2,/^set /p' "$script_dir/format.sh" | sed '$d;s/^# \{0,1\}//'; exit 0 ;;
    *) clang18_die "unknown argument: $1" ;;
  esac
  shift
done

clang18_setup
clang18_base "$base_arg"

pat=('*.c' '*.cc' '*.cpp' '*.h' '*.hpp' ':!third_party/')
files=()
tmp_dir="${TMPDIR:-/tmp}"
list_file=""
diag_file=""
fmt_file=""
chunk_file=""
diff_file=""
trap 'rm -f "$list_file" "$diag_file" "$fmt_file" "$chunk_file" "$diff_file"' EXIT
list_file="$(mktemp "${tmp_dir%/}/talos-format.XXXXXX")"
if [ -z "$BASE" ]; then
  git ls-files -z -- "${pat[@]}" > "$list_file"
  while IFS= read -r -d '' f; do files+=("$f"); done < "$list_file"
else
  git diff --name-only --diff-filter=d -z "$BASE" -- "${pat[@]}" > "$list_file"
  while IFS= read -r -d '' f; do
    if [ -f "$f" ]; then files+=("$f"); fi
  done < "$list_file"
  git ls-files --others --exclude-standard -z -- "${pat[@]}" > "$list_file"
  while IFS= read -r -d '' f; do
    if [ -f "$f" ]; then files+=("$f"); fi
  done < "$list_file"
fi
[ ${#files[@]} -gt 0 ] || { echo "format: no C/C++ files to check"; exit 0; }

if [ "$mode" = fix ]; then
  clang-format-18 -i "${files[@]}"
  echo "format: formatted ${#files[@]} file(s)"
  exit 0
fi

MAX_DIFF_LINES=200
diag_file="$(mktemp "${tmp_dir%/}/talos-format-diag.XXXXXX")"
fmt_file="$(mktemp "${tmp_dir%/}/talos-format-fmt.XXXXXX")"
chunk_file="$(mktemp "${tmp_dir%/}/talos-format-chunk.XXXXXX")"
diff_file="$(mktemp "${tmp_dir%/}/talos-format-diff.XXXXXX")"

bad=()
diff_lines=0
diff_truncated=0
for f in "${files[@]}"; do
  if ! clang-format-18 --dry-run --Werror "$f" >"$diag_file" 2>&1; then
    bad+=("$f")
    if [ "$diff_truncated" -eq 0 ]; then
      : > "$chunk_file"
      if clang-format-18 "$f" >"$fmt_file" 2>/dev/null && { [ -s "$fmt_file" ] || [ ! -s "$f" ]; }; then
        diff -u --label "a/$f" --label "b/$f" "$f" "$fmt_file" >"$chunk_file" || true
      fi
      if [ ! -s "$chunk_file" ] && [ -s "$diag_file" ]; then
        cp "$diag_file" "$chunk_file"
      fi
      if [ -s "$chunk_file" ]; then
        rem=$((MAX_DIFF_LINES - diff_lines))
        chunk_lines="$(wc -l < "$chunk_file" | tr -d ' ')"
        if [ "$chunk_lines" -gt "$rem" ]; then
          head -n "$rem" "$chunk_file" >> "$diff_file"
          diff_lines="$MAX_DIFF_LINES"
          diff_truncated=1
        else
          cat "$chunk_file" >> "$diff_file"
          diff_lines=$((diff_lines + chunk_lines))
        fi
      fi
    fi
  fi
done
if [ ${#bad[@]} -gt 0 ]; then
  if [ "$base_arg" = "--all" ]; then
    fix_cmd="bash tools/format.sh --fix --all"
  else
    fix_cmd="bash tools/format.sh --fix --base $base_arg"
  fi
  echo "format: needs clang-format 18:"
  printf '  %s\n' "${bad[@]}"
  if [ -s "$diff_file" ]; then
    cat "$diff_file" >&2
    if [ "$diff_truncated" -ne 0 ]; then
      printf '... (diff truncated after %d lines; run `%s` to apply)\n' \
        "$MAX_DIFF_LINES" "$fix_cmd" >&2
    fi
  fi
  echo "fix with: $fix_cmd"
  exit 1
fi
echo "format: ${#files[@]} file(s) clean"
