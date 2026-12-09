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

All public and test-inspected symbols are re-exported from this module so both
`from tools import lint_test_time` and direct `python3 tools/lint_test_time.py`
invocations from any working directory (including `python3 -P` and external
robot repositories invoking it directly) remain 100% compatible.

Exits 1 on any failure, 2 on usage or repository-read errors, 0 when clean.
"""

import os
import subprocess
import sys

if __package__:
    from .test_time import (
        build_graph as _build_graph,
        engine as _engine,
        lex as _lex,
        scanner as _scanner,
    )
else:
    try:
        from tools.test_time import (
            build_graph as _build_graph,
            engine as _engine,
            lex as _lex,
            scanner as _scanner,
        )
    except ModuleNotFoundError as _err:
        if _err.name not in ("tools", "tools.test_time"):
            raise
        for _candidate in (
            os.path.dirname(os.path.abspath(__file__)),
            os.path.dirname(os.path.realpath(__file__)),
        ):
            if os.path.isdir(os.path.join(_candidate, "test_time")):
                if _candidate not in sys.path:
                    sys.path.insert(0, _candidate)
                break
        from test_time import (
            build_graph as _build_graph,
            engine as _engine,
            lex as _lex,
            scanner as _scanner,
        )

# Comment/string stripping and 1-based line mapping.
C_COMMENT_SUFFIXES = _lex.C_COMMENT_SUFFIXES
PY_COMMENT_NAMES = _lex.PY_COMMENT_NAMES
PY_COMMENT_SUFFIXES = _lex.PY_COMMENT_SUFFIXES
_copy_quoted = _lex._copy_quoted
_is_line_continuation = _lex._is_line_continuation
_line_starts = _lex._line_starts
_splice_cpp_continuations = _lex._splice_cpp_continuations
_strip_c_comments = _lex._strip_c_comments
_strip_c_comments_with_lines = _lex._strip_c_comments_with_lines
_strip_comments_with_lines = _lex._strip_comments_with_lines
_strip_hash_comments = _lex._strip_hash_comments
_strip_hash_comments_with_lines = _lex._strip_hash_comments_with_lines
strip_comments = _lex.strip_comments

# Path classification, node-package discovery, patterns, and source scanner.
ALLOWED_KINDS = _scanner.ALLOWED_KINDS
AUTO_INITIALIZER = _scanner.AUTO_INITIALIZER
CLOCK_ALIAS = _scanner.CLOCK_ALIAS
FRAMEWORK_NODE_PACKAGES = _scanner.FRAMEWORK_NODE_PACKAGES
NODE_CLOCK_ALIAS = _scanner.NODE_CLOCK_ALIAS
NODE_MACRO = _scanner.NODE_MACRO
NODE_MACRO_NAMES = _scanner.NODE_MACRO_NAMES
NODE_ROOTS = _scanner.NODE_ROOTS
NODE_TIME_PATTERNS = _scanner.NODE_TIME_PATTERNS
NOT_A_TYPE = _scanner.NOT_A_TYPE
POLLER_ALIAS = _scanner.POLLER_ALIAS
PY_NODE_CLOCK_EXTRA = _scanner.PY_NODE_CLOCK_EXTRA
PY_NODE_IO_PATTERN = _scanner.PY_NODE_IO_PATTERN
PY_NODE_LOCK_PATTERN = _scanner.PY_NODE_LOCK_PATTERN
PY_NODE_RANDOM_PATTERN = _scanner.PY_NODE_RANDOM_PATTERN
REALTIME_LOOP = _scanner.REALTIME_LOOP
REALTIME_LOOP_ALIAS = _scanner.REALTIME_LOOP_ALIAS
RETRY_PATTERN = _scanner.RETRY_PATTERN
ROBOT_CONFIG = _scanner.ROBOT_CONFIG
RUN_FOR_CALL = _scanner.RUN_FOR_CALL
SOURCE_SUFFIXES = _scanner.SOURCE_SUFFIXES
STUDIO_TESTS = _scanner.STUDIO_TESTS
TEMPLATE_ARGUMENT = _scanner.TEMPLATE_ARGUMENT
TEST_TIME_PATTERNS = _scanner.TEST_TIME_PATTERNS
TIME_PATTERNS = _scanner.TIME_PATTERNS
TS_TIME_PATTERNS = _scanner.TS_TIME_PATTERNS
_NULL = _scanner._NULL
_build_declares_node = _scanner._build_declares_node
in_package = _scanner.in_package
is_retry_config = _scanner.is_retry_config
is_studio_test = _scanner.is_studio_test
is_test_helper = _scanner.is_test_helper
is_test_source = _scanner.is_test_source
node_packages = _scanner.node_packages
realtime_run_for = _scanner.realtime_run_for
scan = _scanner.scan

# Bazel BUILD AST evaluation, reachability graph, and lane verification.
BuildGraph = _build_graph.BuildGraph
DEP_ATTRS = _build_graph.DEP_ATTRS
INERT_KINDS = _build_graph.INERT_KINDS
LANES = _build_graph.LANES
LIBRARY_KINDS = _build_graph.LIBRARY_KINDS
LISTING_ATTRS = _build_graph.LISTING_ATTRS
NOT_TEST_KINDS = _build_graph.NOT_TEST_KINDS
OUTSIDE_BAZEL = _build_graph.OUTSIDE_BAZEL
Rule = _build_graph.Rule
Select = _build_graph.Select
Unknown = _build_graph.Unknown
WORKFLOWS = _build_graph.WORKFLOWS
_add = _build_graph._add
_comprehension = _build_graph._comprehension
_eval = _build_graph._eval
_glob = _build_graph._glob
_is_gradle_test = _build_graph._is_gradle_test
_label = _build_graph._label
_label_path = _build_graph._label_path
_rules_of_build = _build_graph._rules_of_build
check_lane = _build_graph.check_lane
claimed_lane = _build_graph.claimed_lane
test_rule_lanes = _build_graph.test_rule_lanes

# Allowlist/frozen-baseline parsing, merge-base ratchet, and lint engine.
ALLOWLIST = _engine.ALLOWLIST
BASELINE = _engine.BASELINE
FROZEN = _engine.FROZEN
base_frozen = _engine.base_frozen
frozen_growth = _engine.frozen_growth
lint = _engine.lint
parse_allowlist = _engine.parse_allowlist
parse_frozen = _engine.parse_frozen


def tracked_files(root=None):
    listing = subprocess.run(["git", "ls-files", "-z"], cwd=root,
                             capture_output=True, check=True).stdout.decode()
    return [path for path in listing.split("\0")
            if path and not path.startswith("third_party/")]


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
    working = os.environ.get("BUILD_WORKING_DIRECTORY") or None
    if root is None:
        root = workspace
    elif root and not os.path.isabs(root) and working is not None:
        root = os.path.join(working, root)
    if root is not None and not os.path.isdir(root):
        print(f"lint_test_time: --root is not a directory: {root}",
              file=sys.stderr)
        return 2
    try:
        files = tracked_files(root)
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
