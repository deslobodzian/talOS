"""Fails a commit that commissions a robot or changes a physical CAN address.

    python3 tools/check_commissioning.py --base <rev>   # from the workspace
    python3 tools/check_commissioning.py --unpushed
    python3 tools/check_commissioning.py --pre-push [--remote <name>]

AGENTS.md#hard-boundaries (REQ-DEV-33): an agent never sets `commissioned = true` or changes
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

Prints each finding as `<commit> <file>: <what>`; exits 1 when there is one,
2 on a usage, environment or git error, 0 when clean.
"""

import argparse
import os
import subprocess
import sys

if not __package__:
    for _base in (os.path.abspath(__file__), os.path.realpath(__file__)):
        _root = os.path.dirname(os.path.dirname(_base))
        if os.path.isdir(os.path.join(_root, "tools", "commissioning")):
            if _root not in sys.path:
                sys.path.insert(0, _root)
            break

from tools.commissioning import evaluator as _evaluator
from tools.commissioning.toml_guard import CannotCheck, TRAILER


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
            found = _evaluator.check_pre_push(sys.stdin.read(), remote=args.remote)
        else:
            found = _evaluator.check(args.base)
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
        print(f"check_commissioning: AGENTS.md#hard-boundaries: only a person commissions a "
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
