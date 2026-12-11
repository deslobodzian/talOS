"""Checks node tests against the node test matrix (docs/TESTING.md §7).

    bazel run //tools:check_node_matrix -- [PATH...]
    python3 tools/check_node_matrix.py --baseline tools/check_node_matrix_baseline.txt

Standard library only (plus `tools/layers` and `tools/trace_lib`); no Bazel.
Implementation is organized into cohesive, acyclic modules under
`tools/node_matrix/`:
- `common.py`: matrix role/case tables, shared constants, `MatrixError`,
  file/path/repository-root helpers, and shared Python/Starlark AST utilities.
- `cpp_parse.py`: C++ comment/string stripping, multi-host preprocessor
  evaluation and line projection, brace/call scanning, and brace-aware unit
  parsing (`_cpp_parse`, `_cpp_file`, `_merge_cpp_parsed`).
- `cpp_cases.py`: C++ test-body reachability, named-lambda closure, cross-unit
  skip/assertion/fixture inheritance fixed points, include-graph traversal,
  and multi-host test case verdicts (`_cpp_cases`, `_cpp_test_names`).
- `py_analysis.py`: Python AST test discovery, module-level import/helper fixed
  points, cross-module base-class resolution, C3 MRO linearization, and
  `setUp`/`setUpClass`/decorator skip propagation (`_python_test_names`).
- `discovery.py`: source-based role inference (`infer_role`), Bazel `BUILD` AST
  node-rule discovery (`node_rules`, `node_packages`), TOML subsystem/robot
  config output-owner resolution (`_Configs`, `output_owners`), and target
  enumeration (`default_roots`, `targets`).
- `matrix.py`: workspace cross-file `Sources` cache, `talos.parity` scenario
  AST extraction and claim verification (`scenario_steps`, `parity_claims`),
  single-file matrix check (`check`), and shrink-only baseline checks.
"""

import argparse
import os
import sys

if not __package__:
    for _base in (os.path.abspath(__file__), os.path.realpath(__file__)):
        _root = os.path.dirname(os.path.dirname(_base))
        if os.path.isdir(os.path.join(_root, "tools", "node_matrix")):
            if _root not in sys.path:
                sys.path.insert(0, _root)
            break

from tools.node_matrix.common import (
    CASES,
    CELL,
    FIXTURE,
    MatrixError,
    NON_ROBOT_ROOTS,
    beside,
    language,
    read,
)
from tools.node_matrix import discovery as _discovery
from tools.node_matrix.discovery import targets
from tools.node_matrix.matrix import Sources, check, read_baseline, stale_entries


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    parser.add_argument("paths", nargs="*", metavar="PATH")
    parser.add_argument("--baseline", help="known missing cases, which may "
                        "only shrink (relative to the workspace)")
    args = parser.parse_args(argv)
    workspace = os.environ.get("BUILD_WORKSPACE_DIRECTORY", os.getcwd())
    try:
        files = []
        if not args.paths:
            os.chdir(workspace)
            files = _discovery.tracked_files()
        found = targets(workspace, args.paths, files)
    except RuntimeError as error:  # git ls-files failed or listed nothing
        print(f"check_node_matrix: {error}", file=sys.stderr)
        return 2
    except FileNotFoundError as missing:
        print(f"check_node_matrix: no such file or directory: {missing}",
              file=sys.stderr)
        return 2
    except MatrixError as error:
        print(f"check_node_matrix: {error}", file=sys.stderr)
        return 2
    baseline = set()
    if args.baseline:
        try:
            baseline = read_baseline(read(os.path.join(workspace,
                                                       args.baseline)))
        except FileNotFoundError as missing:
            print(f"check_node_matrix: no such file or directory: {missing}",
                  file=sys.stderr)
            return 2
        except MatrixError as error:
            print(f"check_node_matrix: {args.baseline}: {error}",
                  file=sys.stderr)
            return 2
    failed = False
    missing, checked = set(), set()
    sources = Sources(workspace)
    for path, role in found:
        shown = os.path.relpath(path, workspace)
        checked.add(shown)
        if role == FIXTURE:
            print(f"{shown}  [{FIXTURE}]  skipped: every node rule is "
                  f"testonly = True")
            continue
        if os.path.isdir(path):
            # A node package with no test file has no case at all.
            result = {case: ("missing", "no test file")
                      for case in CASES[role]}
        else:
            try:
                role, result = check(read(path), language(path), role,
                                     beside(path), path, sources)
            except MatrixError as error:
                failed = True
                print(f"{shown}  [{role}]  {error}")
                continue
        cells = " ".join(f"{case}:{CELL[status]}"
                         for case, (status, _) in result.items())
        print(f"{shown}  [{role}]  {cells}")
        for case, (status, detail) in result.items():
            if status == "may skip":
                print(f"  case {case}: {detail}")
            if status != "missing":
                continue
            missing.add((shown, case))
            if (shown, case) not in baseline:
                failed = True
                print(f"  missing case {case}: {detail}")
    if args.baseline:
        stale = stale_entries(baseline, missing, checked, lambda p: (
            os.path.exists(os.path.join(workspace, p))))
        for path, case in stale:
            failed = True
            print(f"  {args.baseline}: {path} case {case} is no longer "
                  f"missing: remove it from the baseline")
        print(f"{len(missing & baseline)} missing cases in the baseline "
              f"({args.baseline}), {len(stale)} stale")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
