"""Ties tests to requirements: docs/TESTING.md §3, docs/DESIGN.md §6.

    python3 tools/trace.py --check [--base REV]  # CI lint job, from the root
    python3 tools/trace.py --report   # requirement -> tagged tests

Standard library only; no Bazel. Implementation is organized into cohesive,
acyclic modules under `tools/trace_lib/`:
- `catalogue.py`: requirement catalogue parsing, cheapest-tier rules,
  package-scope expansion, TODO/BENCH/BRINGUP citations, waivers, unattached
  baseline and merge-base ratchet, and framework catalogue validation.
- `attach_cpp.py`: shared comment/string masking and bracket helpers plus C++
  (GoogleTest) test-case/fixture attachment and skip analysis.
- `attach_ts.py`: TypeScript (`node:test` / Vitest) test-case attachment,
  options, literal `if` branches, short-circuit guards, and callback skips.
- `attach_py.py`: Python (`unittest` / `pytest`) AST test-case attachment,
  alias resolution, platform guards, decorators, reachability, and body skips.
- `build_ast.py`: Bazel `BUILD` / `BUILD.bazel` AST parsing, statement-order
  quarantine tracking, TODO label matching, and test-source lane mapping.
- `engine.py`: cross-language tag attachment dispatch (`find_tags`,
  `attached_lines`, `attachment`) and traceability orchestration (`trace`,
  `check`, `report`).
"""

import argparse
import datetime
import os
import subprocess
import sys

if not __package__:
    for _base in (os.path.abspath(__file__), os.path.realpath(__file__)):
        _root = os.path.dirname(os.path.dirname(_base))
        if os.path.isdir(os.path.join(_root, "tools", "trace_lib")):
            if _root not in sys.path:
                sys.path.insert(0, _root)
            break

from tools.trace_lib.catalogue import (
    REQ_ID,
    REQUIREMENTS,
    TAG_LINE,
    TEST_SOURCE,
    UNATTACHED,
    base_baseline,
    in_scope,
    parse_requirements,
)
from tools.trace_lib.engine import check, find_tags, report


def tracked_files():
    """git's tracked files; outside a git work tree (a repository new_robot
    has just written), every file but Bazel's output links, hidden
    directories and what .bazelignore names."""
    try:
        inside = subprocess.run(["git", "rev-parse", "--is-inside-work-tree"],
                                capture_output=True).returncode == 0
    except OSError:
        inside = False
    if inside:
        listing = subprocess.run(["git", "ls-files", "-z"],
                                 capture_output=True, check=True).stdout
        return [path for path in listing.decode().split("\0") if path]
    ignored = {line.strip().rstrip("/") for line in
               read_file(".bazelignore").splitlines()
               if line.strip() and not line.startswith("#")}
    files = []
    for top, dirs, names in os.walk("."):
        top = os.path.relpath(top)
        dirs[:] = sorted(
            d for d in dirs if not d.startswith((".", "bazel-")) and
            os.path.normpath(os.path.join(top, d)) not in ignored)
        files.extend(os.path.normpath(os.path.join(top, name))
                     for name in sorted(names))
    return files


def read_file(path):
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return f.read()
    except (FileNotFoundError, IsADirectoryError):
        return ""


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true")
    mode.add_argument("--report", action="store_true")
    parser.add_argument("--framework-catalogue", action="append", default=[],
                        metavar="PATH")
    parser.add_argument("--talos-catalogue", action="store_true")
    parser.add_argument("--root-of", metavar="FILE")
    parser.add_argument("--base", metavar="REV",
                        help=f"hold {UNATTACHED} to its merge base with REV")
    args = parser.parse_args()
    frameworks = [os.path.abspath(p) for p in args.framework_catalogue]
    if args.talos_catalogue:
        talos = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        frameworks.append(os.path.join(talos, REQUIREMENTS))
    if args.root_of:
        os.chdir(os.path.dirname(os.path.realpath(args.root_of)))
    files, today = tracked_files(), datetime.date.today()
    if args.report:
        report(files, read_file, today, frameworks=frameworks)
        return 0
    base = None
    if args.base is not None and not frameworks:
        try:
            base = base_baseline(args.base)
        except ValueError as error:
            print(f"trace: {error}", file=sys.stderr)
            return 1
    return 1 if check(files, read_file, today, frameworks=frameworks,
                      base=base) else 0


if __name__ == "__main__":
    sys.exit(main())
