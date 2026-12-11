"""Lints tests and node code for wall-clock time, randomness, blocking I/O,
locks, and test retries.

    python3 tools/lint_test_time.py [--base REV] [--root DIR] [--allowlist PATH]

RULES.md 3, docs/TESTING.md §6.1 and §8.1, docs/METHODOLOGY.md §9 and §10
(REQ-RT-06, REQ-RT-17). Standard library only; no Bazel. Implementation is
organized into cohesive, acyclic modules under `tools/test_time/`:
- `lex.py`: language-aware comment and string literal stripping with 1-based
  original line maps across C/C++, TypeScript, Python, Starlark, shell, and YAML.
- `scanner.py`: test/helper/Studio/retry path classification, Bazel node-package
  discovery, pattern catalogs, C++ `RealtimeEventLoop::run_for` tracking, and
  repository scanning (`scan`).
- `build_graph.py`: fail-closed Starlark/BUILD AST expression and comprehension
  evaluator, target reachability graph (`BuildGraph`, `test_rule_lanes`), and
  test-lane verification (`claimed_lane`, `check_lane`).
- `engine.py`: allowlist and frozen-baseline parsing, shrink-only git merge-base
  ratchet (`frozen_growth`, `base_frozen`), and top-level linting (`lint`).

Exits 1 on any failure, 2 on usage or repository-read errors, 0 when clean.
"""

import os
import subprocess
import sys

if not __package__:
    for _base in (os.path.abspath(__file__), os.path.realpath(__file__)):
        _root = os.path.dirname(os.path.dirname(_base))
        if os.path.isdir(os.path.join(_root, "tools", "test_time")):
            if _root not in sys.path:
                sys.path.insert(0, _root)
            break

from tools import git_workspace as _git_workspace
from tools.test_time.engine import ALLOWLIST, FROZEN, base_frozen, lint
from tools.test_time.scanner import is_test_helper, is_test_source, scan


def tracked_files(root=None):
    return [path for path in _git_workspace.tracked_files(root)
            if not path.startswith("third_party/")]


def read_file(path, root=None):
    full = os.path.join(root, path) if root is not None else path
    try:
        with open(full, encoding="utf-8-sig", errors="replace") as f:
            return f.read()
    except (FileNotFoundError, IsADirectoryError):
        return ""


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    base, root, allowlist_path = None, None, None
    i = 0
    while i < len(args):
        flag = args[i]
        if flag in ("--base", "--root", "--allowlist"):
            if i + 1 >= len(args) or not args[i + 1]:
                print(
                    "usage: lint_test_time.py [--base REV] [--root DIR] "
                    "[--allowlist PATH]", file=sys.stderr)
                return 2
            value = args[i + 1]
            if flag == "--base":
                base = value
            elif flag == "--root":
                root = value
            else:
                allowlist_path = value
            i += 2
        else:
            print(
                "usage: lint_test_time.py [--base REV] [--root DIR] "
                "[--allowlist PATH]", file=sys.stderr)
            return 2
    workspace = os.environ.get("BUILD_WORKSPACE_DIRECTORY") or None
    try:
        root = _git_workspace.resolve_cli_root(root)
    except _git_workspace.GitError as exc:
        print(f"lint_test_time: {exc}", file=sys.stderr)
        return 2
    try:
        files = tracked_files(root)
    except _git_workspace.GitError as exc:
        print(f"lint_test_time: {exc}", file=sys.stderr)
        return 2
    except subprocess.CalledProcessError as exc:
        print(f"lint_test_time: git ls-files failed: "
              f"{exc.stderr.decode(errors='replace').strip()}",
              file=sys.stderr)
        return 2
    frozen_full = os.path.join(root, FROZEN) if root is not None else FROZEN
    if FROZEN in files and os.path.islink(frozen_full):
        print(f"lint_test_time: refusing symlinked {FROZEN}", file=sys.stderr)
        return 2
    base_state = None
    if base is not None:
        try:
            base_state = base_frozen(base, root=root)
        except ValueError as exc:
            print(f"lint_test_time: {exc}", file=sys.stderr)
            return 2
    if allowlist_path is not None:
        resolved_allowlist = allowlist_path
        if not os.path.isabs(allowlist_path):
            base_dir = os.environ.get("BUILD_WORKING_DIRECTORY") or workspace
            if base_dir is not None:
                resolved_allowlist = os.path.join(base_dir, allowlist_path)
        try:
            with open(resolved_allowlist, encoding="utf-8-sig",
                      errors="replace") as f:
                allowlist_text = f.read()
        except OSError as exc:
            print(f"lint_test_time: cannot read --allowlist {allowlist_path}: "
                  f"{exc}", file=sys.stderr)
            return 2
    else:
        allowlist_text = read_file(ALLOWLIST, root=root)
    reader = (lambda p: read_file(p, root=root))
    return 1 if lint(files, reader, allowlist_text, base=base_state) else 0


if __name__ == "__main__":
    sys.exit(main())
