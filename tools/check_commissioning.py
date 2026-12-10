"""Fails a commit that commissions a robot or changes a physical CAN address.

    python3 tools/check_commissioning.py --base <rev>   # from the workspace
    python3 tools/check_commissioning.py --unpushed
    python3 tools/check_commissioning.py --pre-push [--remote <name>]

RULES.md 4 (REQ-DEV-33): an agent never sets `commissioned = true` or changes
a physical CAN id or bus in a robot config; a person does that at the robot
with the trailer `Commissioned-By: <name>` (docs/BRINGUP.md "Human
commissioning"). Standard library only; no Bazel. Needs git 2.40 or later
(`--attr-source`) and Python 3.11 or later (`tomllib`).

Implementation is organized into cohesive, acyclic modules under
`tools/commissioning/`:
- `toml_guard.py`: path exemptions (`examples`, `tests`, `fixtures`,
  `*testdata`), config pointer targets, TOML guarded-key extraction and
  canonical 2-way/3-way merge diffing, and raw `Commissioned-By:` trailer
  validation.
- `git_stream.py`: pinned git I/O (`pinned_git`, `BlobBatch`), NUL-framed
  `diff-tree`/`log`/`ls-tree` parsers, and `--pre-push` stdin/ref resolution.
- `reach.py`: config pointer and tracked-symlink reachability (`Reach`).
- `evaluator.py`: blob TOML loading, commit/merge evaluation, and top-level
  `check` / `check_pre_push` orchestration.

All public and test-inspected symbols are re-exported from this module so both
`from tools import check_commissioning`, `bazel run //tools:check_commissioning`,
and direct `python3 tools/check_commissioning.py` invocations from any working
directory (including `python3 -P` and external robot repositories invoking
`talos/tools/check_commissioning.py`) remain 100% compatible.

Prints each finding as `<commit> <file>: <what>`; exits 1 when there is one,
2 on a usage, environment or git error, 0 when clean.
"""

import argparse
import os
import subprocess
import sys
import types

if __package__:
    from .commissioning import (
        evaluator as _evaluator,
        git_stream as _git_stream,
        reach as _reach,
        toml_guard as _toml_guard,
    )
else:
    try:
        from tools.commissioning import (
            evaluator as _evaluator,
            git_stream as _git_stream,
            reach as _reach,
            toml_guard as _toml_guard,
        )
    except ModuleNotFoundError as _err:
        if _err.name not in ("tools", "tools.commissioning"):
            raise
        for _candidate in (
            os.path.dirname(os.path.abspath(__file__)),
            os.path.dirname(os.path.realpath(__file__)),
        ):
            if os.path.isdir(os.path.join(_candidate, "commissioning")):
                if _candidate not in sys.path:
                    sys.path.insert(0, _candidate)
                break
        from commissioning import (
            evaluator as _evaluator,
            git_stream as _git_stream,
            reach as _reach,
            toml_guard as _toml_guard,
        )

# Pure TOML/path policy, guarded-key diffing, and trailer validation.
BARE_KEY = _toml_guard.BARE_KEY
CHERRY_PICK_RE = _toml_guard.CHERRY_PICK_RE
CannotCheck = _toml_guard.CannotCheck
EXEMPT_DIRECTORIES = _toml_guard.EXEMPT_DIRECTORIES
GUARDED_KEYS = _toml_guard.GUARDED_KEYS
KIND_LABEL = _toml_guard.KIND_LABEL
REGULAR_MODES = _toml_guard.REGULAR_MODES
SYMLINK_MODE = _toml_guard.SYMLINK_MODE
TRAILER = _toml_guard.TRAILER
TRAILER_LINE_RE = _toml_guard.TRAILER_LINE_RE
canonical = _toml_guard.canonical
compare_guarded = _toml_guard.compare_guarded
compare_merge_guarded = _toml_guard.compare_merge_guarded
describe_change = _toml_guard.describe_change
extract_guarded = _toml_guard.extract_guarded
format_path = _toml_guard.format_path
format_value = _toml_guard.format_value
has_commissioned_by_trailer = _toml_guard.has_commissioned_by_trailer
is_exempt_path = _toml_guard.is_exempt_path
is_robot_config = _toml_guard.is_robot_config
pointer_targets = _toml_guard.pointer_targets
rec_equal = _toml_guard.rec_equal
tomllib = _toml_guard.tomllib

# Git subprocess I/O, NUL-framed parsers, BlobBatch, and pre-push helpers.
BlobBatch = _git_stream.BlobBatch
DIFF_FLAGS = _git_stream.DIFF_FLAGS
NEEDED_GIT = _git_stream.NEEDED_GIT
OID_RE = _git_stream.OID_RE
TREE_ENTRY_BATCH = _git_stream.TREE_ENTRY_BATCH
_filter_raw_records = _git_stream._filter_raw_records
_info_attributes_path = _git_stream._info_attributes_path
_is_zero_oid = _git_stream._is_zero_oid
_parse_raw_record = _git_stream._parse_raw_record
_read_exact = _git_stream._read_exact
_require_shared_history = _git_stream._require_shared_history
_resolve_commit = _git_stream._resolve_commit
_resolve_remote_main = _git_stream._resolve_remote_main
_try_resolve_commit = _git_stream._try_resolve_commit
batch_diff_tree = _git_stream.batch_diff_tree
changed_toml_entries = _git_stream.changed_toml_entries
git = _git_stream.git
git_bytes = _git_stream.git_bytes
git_bytes_input = _git_stream.git_bytes_input
merge_bases = _git_stream.merge_bases
parse_batch_diff_tree = _git_stream.parse_batch_diff_tree
parse_log_stream = _git_stream.parse_log_stream
parse_pre_push_lines = _git_stream.parse_pre_push_lines
parse_raw_diff_tree = _git_stream.parse_raw_diff_tree
pinned_git = _git_stream.pinned_git
tree_entries = _git_stream.tree_entries
tree_entry = _git_stream.tree_entry

# Config pointer and symlink reachability.
Reach = _reach.Reach

# Commit, merge, range, and pre-push evaluation engine.
_check_commits = _evaluator._check_commits
check = _evaluator.check
check_pre_push = _evaluator.check_pre_push
commit_findings = _evaluator.commit_findings
load_guarded = _evaluator.load_guarded
merge_findings = _evaluator.merge_findings
pair_findings = _evaluator.pair_findings

# Keep test patches on `check_commissioning.<hook>` (e.g. `mock.patch.object`)
# synchronized with the owning submodule without shallow wrapper functions.
_PATCH_TARGETS = {
    "git": _git_stream,
    "git_bytes": _git_stream,
    "pinned_git": _git_stream,
    "commit_findings": _evaluator,
}


class _CommissioningFacade(types.ModuleType):
    def __setattr__(self, name, value):
        super().__setattr__(name, value)
        target = _PATCH_TARGETS.get(name)
        if target is not None:
            setattr(target, name, value)


sys.modules[__name__].__class__ = _CommissioningFacade


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    which = parser.add_mutually_exclusive_group(required=True)
    which.add_argument("--base",
                       help="check the commits since the merge base with this")
    which.add_argument("--unpushed", action="store_true",
                       help="check the commits on no branch of origin")
    which.add_argument("--pre-push", action="store_true",
                       help="read git pre-push ref lines from stdin and check "
                            "each pushed ref's new commits")
    parser.add_argument("--remote",
                        help="remote name git passed to pre-push "
                             "(with --pre-push)")
    args = parser.parse_args(argv)
    if args.remote is not None and not args.pre_push:
        parser.error("--remote requires --pre-push")
    # `bazel run` starts it in the runfiles directory; the repository to
    # judge is the workspace bazel ran in (a robot repository's prepush.sh).
    workspace = os.environ.get("BUILD_WORKSPACE_DIRECTORY")
    if workspace:
        try:
            os.chdir(workspace)
        except OSError as error:
            print(f"check_commissioning: {error}", file=sys.stderr)
            return 2
    try:
        if args.pre_push:
            found = check_pre_push(sys.stdin.read(), remote=args.remote)
        else:
            found = check(args.base)
    except CannotCheck as error:
        print(f"check_commissioning: {error}", file=sys.stderr)
        return 2
    except subprocess.CalledProcessError as error:
        stderr = (error.stderr.decode("utf-8", "replace")
                  if isinstance(error.stderr, bytes) else error.stderr)
        print(f"check_commissioning: git {' '.join(error.cmd[1:])}: "
              f"{stderr.strip()}", file=sys.stderr)
        return 2
    for line in found:
        print(line)
    if found:
        print(f"check_commissioning: RULES.md 4: only a person commissions a "
              f"robot or changes a CAN id or bus, in a commit carrying the "
              f"trailer `{TRAILER}: <name>` (docs/BRINGUP.md "
              f"\"Human commissioning\"); a person also adds it to a commit "
              f"that moves, renames or adds a whole config, or re-points an "
              f"`include` or subsystem config path/defaults.\n"
              f"  New commit:  git commit --trailer \"{TRAILER}: <name>\"\n"
              f"  Amend HEAD:  git commit --amend --trailer \"{TRAILER}: <name>\"")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
