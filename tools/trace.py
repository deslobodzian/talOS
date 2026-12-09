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

All public and test-inspected symbols are re-exported from this module so both
`from tools import trace` and direct `python3 tools/trace.py` invocations from
any working directory (including `python3 -P` and external robot repositories
running `@talos//tools:trace.py` via symlinked runfiles) remain 100%
compatible.
"""

import argparse
import datetime
import os
import subprocess
import sys

if __package__:
    from .trace_lib import (
        attach_cpp as _attach_cpp,
        attach_py as _attach_py,
        attach_ts as _attach_ts,
        build_ast as _build_ast,
        catalogue as _catalogue,
        engine as _engine,
    )
else:
    try:
        from tools.trace_lib import (
            attach_cpp as _attach_cpp,
            attach_py as _attach_py,
            attach_ts as _attach_ts,
            build_ast as _build_ast,
            catalogue as _catalogue,
            engine as _engine,
        )
    except ModuleNotFoundError as _err:
        if _err.name not in ("tools", "tools.trace_lib"):
            raise
        for _candidate in (
            os.path.dirname(os.path.abspath(__file__)),
            os.path.dirname(os.path.realpath(__file__)),
        ):
            if os.path.isdir(os.path.join(_candidate, "trace_lib")):
                if _candidate not in sys.path:
                    sys.path.insert(0, _candidate)
                break
        from trace_lib import (
            attach_cpp as _attach_cpp,
            attach_py as _attach_py,
            attach_ts as _attach_ts,
            build_ast as _build_ast,
            catalogue as _catalogue,
            engine as _engine,
        )

# Requirement catalogue, tier rules, scope, citations, waivers, and baselines.
BENCH = _catalogue.BENCH
BRINGUP = _catalogue.BRINGUP
CELL_BOUNDARY = _catalogue.CELL_BOUNDARY
CLOSE_FENCE = _catalogue.CLOSE_FENCE
DATE = _catalogue.DATE
LANE_RANK = _catalogue.LANE_RANK
NON_RUNNABLE_TIERS = _catalogue.NON_RUNNABLE_TIERS
OPEN_FENCE = _catalogue.OPEN_FENCE
QUARANTINE_DAYS = _catalogue.QUARANTINE_DAYS
REQ_ID = _catalogue.REQ_ID
REQUIREMENTS = _catalogue.REQUIREMENTS
RUNNABLE_TIERS = _catalogue.RUNNABLE_TIERS
Requirement = _catalogue.Requirement
TAG_LINE = _catalogue.TAG_LINE
TEST_SOURCE = _catalogue.TEST_SOURCE
TODO = _catalogue.TODO
TODO_ID = _catalogue.TODO_ID
TODO_ITEM = _catalogue.TODO_ITEM
UNATTACHED = _catalogue.UNATTACHED
UNKNOWN_LANE_RANK = _catalogue.UNKNOWN_LANE_RANK
WAIVERS = _catalogue.WAIVERS
base_baseline = _catalogue.base_baseline
baseline_growth = _catalogue.baseline_growth
bazel_packages = _catalogue.bazel_packages
cheapest_runnable_tier = _catalogue.cheapest_runnable_tier
cited_verification = _catalogue.cited_verification
expand_braces = _catalogue.expand_braces
framework_ids = _catalogue.framework_ids
headings = _catalogue.headings
in_scope = _catalogue.in_scope
open_todo_items = _catalogue.open_todo_items
parse_cheapest_tier = _catalogue.parse_cheapest_tier
parse_requirements = _catalogue.parse_requirements
parse_unattached_baseline = _catalogue.parse_unattached_baseline
parse_waivers = _catalogue.parse_waivers
split_row = _catalogue.split_row
tracked_directories = _catalogue.tracked_directories

# Shared masking/comment helpers and C++ (GoogleTest) attachment.
CC_CLASS_DEF = _attach_cpp.CC_CLASS_DEF
CC_DIRECTIVE = _attach_cpp.CC_DIRECTIVE
CC_FIXTURE_HEAD = _attach_cpp.CC_FIXTURE_HEAD
CC_OUT_OF_LINE_SETUP = _attach_cpp.CC_OUT_OF_LINE_SETUP
CC_RAW_STRING = _attach_cpp.CC_RAW_STRING
CC_SETUP_DEF = _attach_cpp.CC_SETUP_DEF
CC_SKIP = _attach_cpp.CC_SKIP
CC_TEST_HEAD = _attach_cpp.CC_TEST_HEAD
CC_TEST_START = _attach_cpp.CC_TEST_START
C_COMMENT = _attach_cpp.C_COMMENT
LINE_BREAKS = _attach_cpp.LINE_BREAKS
PY_COMMENT = _attach_cpp.PY_COMMENT
_blocks_above = _attach_cpp._blocks_above
_cc_attachment = _attach_cpp._cc_attachment
_cc_body_skip = _attach_cpp._cc_body_skip
_cc_brace_skip = _attach_cpp._cc_brace_skip
_cc_dead_lines = _attach_cpp._cc_dead_lines
_cc_fixture_skips = _attach_cpp._cc_fixture_skips
_cc_guarded_lines = _attach_cpp._cc_guarded_lines
_cc_literal = _attach_cpp._cc_literal
_mask_code = _attach_cpp._mask_code
_match_paren = _attach_cpp._match_paren
_reasons_above = _attach_cpp._reasons_above

# TypeScript (node:test / Vitest) attachment.
TS_DISABLED = _attach_ts.TS_DISABLED
TS_IF = _attach_ts.TS_IF
TS_SHORTCIRCUIT_HEAD = _attach_ts.TS_SHORTCIRCUIT_HEAD
TS_SKIP_KEY = _attach_ts.TS_SKIP_KEY
TS_TEST_HEAD = _attach_ts.TS_TEST_HEAD
_expression_end = _attach_ts._expression_end
_split_arguments = _attach_ts._split_arguments
_ts_attachment = _attach_ts._ts_attachment
_ts_body_skip = _attach_ts._ts_body_skip
_ts_branches = _attach_ts._ts_branches
_ts_callback = _attach_ts._ts_callback
_ts_literal = _attach_ts._ts_literal
_ts_options_reason = _attach_ts._ts_options_reason
_ts_preceded_by_control = _attach_ts._ts_preceded_by_control
_ts_shortcircuit_reason = _attach_ts._ts_shortcircuit_reason
_ts_skip_angle = _attach_ts._ts_skip_angle

# Python (unittest / pytest) AST attachment.
_PyNames = _attach_py._PyNames
_UNITTEST_CASES = _attach_py._UNITTEST_CASES
_UNITTEST_SKIPS = _attach_py._UNITTEST_SKIPS
_dotted = _attach_py._dotted
_py_bound_names = _attach_py._py_bound_names
_py_condition = _attach_py._py_condition
_py_platform = _attach_py._py_platform
_py_reachable = _attach_py._py_reachable
_python_attachment = _attach_py._python_attachment

# Bazel BUILD AST quarantine tracking and test-source lane mapping.
_AugBinding = _build_ast._AugBinding
_BoundExpr = _build_ast._BoundExpr
_MUTATED = _build_ast._MUTATED
_MUTATING_METHODS = _build_ast._MUTATING_METHODS
_MutatedBinding = _build_ast._MutatedBinding
_QuarantineEvalState = _build_ast._QuarantineEvalState
_apply_quarantine_mutating_call = _build_ast._apply_quarantine_mutating_call
_build_calls = _build_ast._build_calls
_check_quarantine_call = _build_ast._check_quarantine_call
_contains_string_constant = _build_ast._contains_string_constant
_contains_string_constant_binding = _build_ast._contains_string_constant_binding
_container_ref_names = _build_ast._container_ref_names
_eval_str = _build_ast._eval_str
_eval_str_binding = _build_ast._eval_str_binding
_expr_ref_names = _build_ast._expr_ref_names
_is_static_value = _build_ast._is_static_value
_is_static_value_binding = _build_ast._is_static_value_binding
_iter_calls_postorder = _build_ast._iter_calls_postorder
_literal_string = _build_ast._literal_string
_literal_string_list = _build_ast._literal_string_list
_normalize_pkg_src = _build_ast._normalize_pkg_src
_parse_build_file = _build_ast._parse_build_file
_subscript_root_name = _build_ast._subscript_root_name
_todo_mentions_label = _build_ast._todo_mentions_label
_walk_quarantine_expr = _build_ast._walk_quarantine_expr
_walk_quarantine_stmts = _build_ast._walk_quarantine_stmts
quarantined_targets = _build_ast.quarantined_targets
rule_lane = _build_ast.rule_lane
test_source_lanes = _build_ast.test_source_lanes

# Tag attachment dispatch and traceability check/report engine.
attached_lines = _engine.attached_lines
attachment = _engine.attachment
check = _engine.check
find_tags = _engine.find_tags
may_skip_only = _engine.may_skip_only
report = _engine.report
trace = _engine.trace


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
