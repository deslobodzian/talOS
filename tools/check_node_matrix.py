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

All public and test-inspected symbols are re-exported from this module so both
`from tools import check_node_matrix`, `bazel run //tools:check_node_matrix`,
and direct `python3 tools/check_node_matrix.py` invocations from any working
directory (including `python3 -P` and symlinked external repository calls)
remain 100% compatible.
"""

import argparse
import os
import sys

if __package__:
    from .node_matrix import (
        common as _common,
        cpp_cases as _cpp_cases_mod,
        cpp_parse as _cpp_parse_mod,
        discovery as _discovery,
        matrix as _matrix,
        py_analysis as _py_analysis,
    )
else:
    try:
        from tools.node_matrix import (
            common as _common,
            cpp_cases as _cpp_cases_mod,
            cpp_parse as _cpp_parse_mod,
            discovery as _discovery,
            matrix as _matrix,
            py_analysis as _py_analysis,
        )
    except ModuleNotFoundError as _err:
        if _err.name not in ("tools", "tools.node_matrix"):
            raise
        for _candidate in (
            os.path.dirname(os.path.abspath(__file__)),
            os.path.dirname(os.path.realpath(__file__)),
        ):
            if os.path.isdir(os.path.join(_candidate, "node_matrix")):
                if _candidate not in sys.path:
                    sys.path.insert(0, _candidate)
                break
        from node_matrix import (
            common as _common,
            cpp_cases as _cpp_cases_mod,
            cpp_parse as _cpp_parse_mod,
            discovery as _discovery,
            matrix as _matrix,
            py_analysis as _py_analysis,
        )

# Shared matrix schema, constants, path helpers, and Python/Starlark AST helpers.
CASES = _common.CASES
CELL = _common.CELL
FIXTURE = _common.FIXTURE
FUNCTION = _common.FUNCTION
MAY_SKIP = _common.MAY_SKIP
MatrixError = _common.MatrixError
NON_ROBOT_ROOTS = _common.NON_ROBOT_ROOTS
PYTHON_EXEMPT = _common.PYTHON_EXEMPT
REPOSITORY_MARKERS = _common.REPOSITORY_MARKERS
SKIPS = _common.SKIPS
_is_skip_node = _common._is_skip_node
_repository_root = _common._repository_root
beside = _common.beside
callee = _common.callee
is_test = _common.is_test
language = _common.language
own_nodes = _common.own_nodes
read = _common.read
reason = _common.reason
snake = _common.snake

# C++ lexical stripping, multi-host preprocessing, and brace-aware unit parsing.
CC_ALWAYS = _cpp_parse_mod.CC_ALWAYS
CC_CALL_NAME = _cpp_parse_mod.CC_CALL_NAME
CC_CONDITIONAL = _cpp_parse_mod.CC_CONDITIONAL
CC_DEFINED = _cpp_parse_mod.CC_DEFINED
CC_INCLUDE = _cpp_parse_mod.CC_INCLUDE
CC_KEYWORDS = _cpp_parse_mod.CC_KEYWORDS
CC_NAMED_LAMBDA = _cpp_parse_mod.CC_NAMED_LAMBDA
CODE = _cpp_parse_mod.CODE
DEAD = _cpp_parse_mod.DEAD
GUARDED = _cpp_parse_mod.GUARDED
HOSTS = _cpp_parse_mod.HOSTS
_BRACES = _cpp_parse_mod._BRACES
_PUNCT = _cpp_parse_mod._PUNCT
_blank_preprocessor = _cpp_parse_mod._blank_preprocessor
_block_end = _cpp_parse_mod._block_end
_cpp_calls = _cpp_parse_mod._cpp_calls
_cpp_file = _cpp_parse_mod._cpp_file
_cpp_parse = _cpp_parse_mod._cpp_parse
_find_matching = _cpp_parse_mod._find_matching
_first_unconditional = _cpp_parse_mod._first_unconditional
_host_condition = _cpp_parse_mod._host_condition
_host_lines = _cpp_parse_mod._host_lines
_merge_cpp_parsed = _cpp_parse_mod._merge_cpp_parsed
_parse_func_sig = _cpp_parse_mod._parse_func_sig
_project = _cpp_parse_mod._project
_strip_cpp_comments_and_strings = _cpp_parse_mod._strip_cpp_comments_and_strings
_strip_leading_attributes = _cpp_parse_mod._strip_leading_attributes
_strip_leading_template = _cpp_parse_mod._strip_leading_template
_unconditional = _cpp_parse_mod._unconditional

# C++ test-case assertion, skip, fixture inheritance, and multi-host analysis.
CC_ASSERTION = _cpp_cases_mod.CC_ASSERTION
CC_LITERAL_TRUTH = _cpp_cases_mod.CC_LITERAL_TRUTH
CC_RETURN = _cpp_cases_mod.CC_RETURN
CC_SKIP = _cpp_cases_mod.CC_SKIP
CC_TEST = _cpp_cases_mod.CC_TEST
_ancestors = _cpp_cases_mod._ancestors
_asserts = _cpp_cases_mod._asserts
_body_assert_summary = _cpp_cases_mod._body_assert_summary
_cpp_cases = _cpp_cases_mod._cpp_cases
_cpp_may_skip = _cpp_cases_mod._cpp_may_skip
_cpp_skips_and_asserts = _cpp_cases_mod._cpp_skips_and_asserts
_cpp_test_names = _cpp_cases_mod._cpp_test_names
_cpp_units = _cpp_cases_mod._cpp_units
_fixtures = _cpp_cases_mod._fixtures
_host_cases = _cpp_cases_mod._host_cases
_live = _cpp_cases_mod._live
_local_lambdas = _cpp_cases_mod._local_lambdas
_may_skip = _cpp_cases_mod._may_skip
_resolve_cpp_units = _cpp_cases_mod._resolve_cpp_units
_skips = _cpp_cases_mod._skips
_without_named_lambdas = _cpp_cases_mod._without_named_lambdas

# Python AST test discovery, module helper propagation, and C3 MRO.
PY_ASSERTION_CALL = _py_analysis.PY_ASSERTION_CALL
PY_TEST = _py_analysis.PY_TEST
_c3_merge = _py_analysis._c3_merge
_dotted = _py_analysis._dotted
_py_call_kind = _py_analysis._py_call_kind
_py_imports = _py_analysis._py_imports
_py_literal_truth = _py_analysis._py_literal_truth
_py_live = _py_analysis._py_live
_py_module_analysis = _py_analysis._py_module_analysis
_py_mro = _py_analysis._py_mro
_py_top_functions = _py_analysis._py_top_functions
_python_test_names = _py_analysis._python_test_names
_resolve_py_base = _py_analysis._resolve_py_base

# Node package discovery, source/config role inference, and target enumeration.
ACTUATOR = _discovery.ACTUATOR
ACTUATORS = _discovery.ACTUATORS
CC_NAMESPACE_ALIAS = _discovery.CC_NAMESPACE_ALIAS
CC_USING_DECLARATION = _discovery.CC_USING_DECLARATION
CC_USING_NAMESPACE = _discovery.CC_USING_NAMESPACE
CLASS = _discovery.CLASS
CONFIG_DEPTH = _discovery.CONFIG_DEPTH
CONFIG_LABEL = _discovery.CONFIG_LABEL
HOSTED = _discovery.HOSTED
LABEL = _discovery.LABEL
MECHANISMS = _discovery.MECHANISMS
NODES = _discovery.NODES
NODE_RULE_LANG = _discovery.NODE_RULE_LANG
OUTPUT_SECTIONS = _discovery.OUTPUT_SECTIONS
PRODUCER = _discovery.PRODUCER
TALOS_IMPORT_ALIAS = _discovery.TALOS_IMPORT_ALIAS
TALOS_SUBMODULE_IMPORT = _discovery.TALOS_SUBMODULE_IMPORT
_Configs = _discovery._Configs
_owns_outputs = _discovery._owns_outputs
config_role = _discovery.config_role
declares_node = _discovery.declares_node
default_roots = _discovery.default_roots
infer_role = _discovery.infer_role
is_fixture = _discovery.is_fixture
node_languages = _discovery.node_languages
node_packages = _discovery.node_packages
node_rules = _discovery.node_rules
output_owners = _discovery.output_owners
package_sources = _discovery.package_sources
targets = _discovery.targets
walk = _discovery.walk

# Workspace source cache, parity verification, matrix check, and baselines.
NOT_APPLICABLE = _matrix.NOT_APPLICABLE
NOT_PARITY = _matrix.NOT_PARITY
PARITY = _matrix.PARITY
PARITY_CLAIM = _matrix.PARITY_CLAIM
ROLE = _matrix.ROLE
Sources = _matrix.Sources
binding = _matrix.binding
check = _matrix.check
parity_claims = _matrix.parity_claims
read_baseline = _matrix.read_baseline
scenario_steps = _matrix.scenario_steps
stale_entries = _matrix.stale_entries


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
