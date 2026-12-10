"""Static lint for docs/TESTING.md §4 (no literal tautologies in test
assertions), §6.4 (no port or shared name from a process id), §6.7 (perf host
qualification), §8.2 (e2e/soak failure artifact preservation) and §8.5 (a
sanitizer opt-out gives its reason).

    python3 tools/check_testing_rules.py   # from the root

Standard library only; no Bazel. Implementation is organized into cohesive,
acyclic modules under `tools/testing_rules/`:
- `common.py`: shared target/path constants, C/C++ comment/string stripping
  (`strip_cpp`), BUILD label/source normalization, and test-source discovery.
- `starlark.py`: fail-closed Starlark AST expression evaluators (`select(...)`
  union for `tags`, intersection for `deps`) and statement-order BUILD binding,
  alias, and mutation tracking (`_BuildState`).
- `build_rules.py`: Bazel BUILD/`.bzl` tag rules — §6.7 `perf` host
  qualification, §8.2 `e2e`/`soak`/`talos_sim_test` failure artifact
  preservation (`check`), and §8.5 sanitizer opt-out reason enforcement
  (`check_sanitizer_reasons`).
- `pid_ports.py`: §6.4 PID port-arithmetic checks across Python, C-family, and
  shell test sources, exemption parsing (`parse_pid_exemptions`), and shared
  PID helpers (`check_pid_ports`).
- `pid_names.py`: §6.4 PID-derived shared-name checks (`TALOS_SHM_NAMESPACE`,
  `/tmp`, `/dev/shm` outside `TEST_TMPDIR`-guarded scopes; `check_pid_names`).
- `tautologies.py`: §4 C++/Python literal assertion tautologies and bare
  `assert` refusal inside `unittest.TestCase` `test_*` methods
  (`check_tautologies`).

All public and test-inspected symbols are re-exported from this module so both
`from tools import check_testing_rules` and direct
`python3 tools/check_testing_rules.py` invocations from any working directory
(including `python3 -P`) remain 100% compatible.

Prints each finding; exits 1 on any finding, 0 when every target complies.
"""

import os
import sys

if __package__:
    from . import git_workspace as _git_workspace
    from .testing_rules import (
        build_rules as _build_rules,
        common as _common,
        pid_names as _pid_names,
        pid_ports as _pid_ports,
        starlark as _starlark,
        tautologies as _tautologies,
    )
else:
    try:
        from tools import git_workspace as _git_workspace
        from tools.testing_rules import (
            build_rules as _build_rules,
            common as _common,
            pid_names as _pid_names,
            pid_ports as _pid_ports,
            starlark as _starlark,
            tautologies as _tautologies,
        )
    except ModuleNotFoundError:
        _tools_dir = os.path.dirname(os.path.abspath(__file__))
        if not os.path.isdir(os.path.join(_tools_dir, "testing_rules")):
            _tools_dir = os.path.dirname(os.path.realpath(__file__))
        if _tools_dir not in sys.path:
            sys.path.insert(0, _tools_dir)
        import git_workspace as _git_workspace
        from testing_rules import (
            build_rules as _build_rules,
            common as _common,
            pid_names as _pid_names,
            pid_ports as _pid_ports,
            starlark as _starlark,
            tautologies as _tautologies,
        )

# Shared constants, C/C++ stripping, path normalization, and test discovery.
CC_TEST_RULES = _common.CC_TEST_RULES
CPP_SUFFIXES = _common.CPP_SUFFIXES
HOST_QUALIFICATION_DEP = _common.HOST_QUALIFICATION_DEP
KNOWN_TEST_RULES = _common.KNOWN_TEST_RULES
PID_SOURCE_SUFFIXES = _common.PID_SOURCE_SUFFIXES
SHELL_SUFFIXES = _common.SHELL_SUFFIXES
SIM_CHECK_PATH = _common.SIM_CHECK_PATH
SIM_TEST_RULES = _common.SIM_TEST_RULES
_C_PREPROCESSED_SUFFIXES = _common._C_PREPROCESSED_SUFFIXES
_TEST_FILE_ATTRS = _common._TEST_FILE_ATTRS
_TEST_PATH_WORDS = _common._TEST_PATH_WORDS
_call_name = _common._call_name
_is_build_file = _common._is_build_file
_is_ident_char = _common._is_ident_char
_is_test_source = _common._is_test_source
_normalize_dep_label = _common._normalize_dep_label
_normalize_src_path = _common._normalize_src_path
_test_build_files = _common._test_build_files
strip_cpp = _common.strip_cpp

# Starlark AST evaluation and statement-order BUILD walker.
MUTATING_METHODS = _starlark.MUTATING_METHODS
_AugBinding = _starlark._AugBinding
_BoundExpr = _starlark._BoundExpr
_BuildState = _starlark._BuildState
_UNRESOLVABLE = _starlark._UNRESOLVABLE
_Unresolvable = _starlark._Unresolvable
_apply_assign = _starlark._apply_assign
_apply_aug_assign = _starlark._apply_aug_assign
_apply_load = _starlark._apply_load
_apply_mutating_call = _starlark._apply_mutating_call
_call_rule_name = _starlark._call_rule_name
_container_ref_names = _starlark._container_ref_names
_eval_str = _starlark._eval_str
_eval_str_binding = _starlark._eval_str_binding
_expr_ref_names = _starlark._expr_ref_names
_guaranteed_strings = _starlark._guaranteed_strings
_guaranteed_strings_binding = _starlark._guaranteed_strings_binding
_is_test_rule = _starlark._is_test_rule
_iter_calls_postorder = _starlark._iter_calls_postorder
_possible_strings = _starlark._possible_strings
_possible_strings_binding = _starlark._possible_strings_binding
_resolve_dict = _starlark._resolve_dict
_resolve_dict_binding = _starlark._resolve_dict_binding
_resolve_string_list = _starlark._resolve_string_list
_resolve_string_list_binding = _starlark._resolve_string_list_binding
_subscript_root_name = _starlark._subscript_root_name
_walk_expr_calls = _starlark._walk_expr_calls
_walk_statements = _starlark._walk_statements

# BUILD/`.bzl` tag rules (§6.7 perf, §8.2 e2e/soak, §8.5 sanitizer reasons).
HOST_UNQUALIFIED_MARKER = _build_rules.HOST_UNQUALIFIED_MARKER
HOST_UNQUALIFIED_PROP = _build_rules.HOST_UNQUALIFIED_PROP
SANITIZER_OPT_OUTS = _build_rules.SANITIZER_OPT_OUTS
STALL_METER_RE = _build_rules.STALL_METER_RE
UNDECLARED_OUTPUTS_ENV = _build_rules.UNDECLARED_OUTPUTS_ENV
_FORMAT_FIELD_RE = _build_rules._FORMAT_FIELD_RE
_OPT_OUT_FRAGMENTS = _build_rules._OPT_OUT_FRAGMENTS
_PERCENT_SPEC_RE = _build_rules._PERCENT_SPEC_RE
_REASON_MIN_LONG_WORDS = _build_rules._REASON_MIN_LONG_WORDS
_REASON_MIN_WORDS = _build_rules._REASON_MIN_WORDS
_TAG_LIST_LINE_RE = _build_rules._TAG_LIST_LINE_RE
_builds_opt_out = _build_rules._builds_opt_out
_check_call = _build_rules._check_call
_check_e2e_target = _build_rules._check_e2e_target
_check_perf_target = _build_rules._check_perf_target
_comments_by_line = _build_rules._comments_by_line
_docstring_nodes = _build_rules._docstring_nodes
_extract_target_sources = _build_rules._extract_target_sources
_formatted_pattern = _build_rules._formatted_pattern
_has_reason = _build_rules._has_reason
_py_calls_sim_check_preservation = _build_rules._py_calls_sim_check_preservation
_py_non_docstring_strings = _build_rules._py_non_docstring_strings
_reason_above = _build_rules._reason_above
_sim_check_preserves_artifacts = _build_rules._sim_check_preserves_artifacts
_source_mentions_marker = _build_rules._source_mentions_marker
_string_pattern = _build_rules._string_pattern
check = _build_rules.check
check_sanitizer_reasons = _build_rules.check_sanitizer_reasons

# §6.4 PID port-arithmetic checks and exemptions.
PID_EXEMPTIONS = _pid_ports.PID_EXEMPTIONS
_C_BLOCK_WORDS = _pid_ports._C_BLOCK_WORDS
_C_CAST_FUNCTIONS = _pid_ports._C_CAST_FUNCTIONS
_C_CAST_TYPE_RE = _pid_ports._C_CAST_TYPE_RE
_C_FUNCTION_SUFFIX_RE = _pid_ports._C_FUNCTION_SUFFIX_RE
_C_INTEGER_WORDS = _pid_ports._C_INTEGER_WORDS
_C_KEYWORDS = _pid_ports._C_KEYWORDS
_C_PID_REFERENCE_RE = _pid_ports._C_PID_REFERENCE_RE
_C_PID_SOURCE_RE = _pid_ports._C_PID_SOURCE_RE
_C_PROC_SELF_RE = _pid_ports._C_PROC_SELF_RE
_HOST_RE = _pid_ports._HOST_RE
_PID_HINT_RE = _pid_ports._PID_HINT_RE
_PID_NUMBER_SINKS = _pid_ports._PID_NUMBER_SINKS
_PROC_LINK_RE = _pid_ports._PROC_LINK_RE
_PROC_LINK_READERS = _pid_ports._PROC_LINK_READERS
_PROC_SELF_RE = _pid_ports._PROC_SELF_RE
_PY_NUMBER_CONVERSIONS = _pid_ports._PY_NUMBER_CONVERSIONS
_PY_PID_ARGUMENT_FUNCTIONS = _pid_ports._PY_PID_ARGUMENT_FUNCTIONS
_PY_PID_FUNCTIONS = _pid_ports._PY_PID_FUNCTIONS
_PY_PROCESS_FUNCTIONS = _pid_ports._PY_PROCESS_FUNCTIONS
_PyPidUses = _pid_ports._PyPidUses
_SHELL_PID_NAMES = _pid_ports._SHELL_PID_NAMES
_c_callee = _pid_ports._c_callee
_c_enclosing_function = _pid_ports._c_enclosing_function
_c_expand = _pid_ports._c_expand
_c_function_block = _pid_ports._c_function_block
_c_is_arithmetic = _pid_ports._c_is_arithmetic
_c_operand_before = _pid_ports._c_operand_before
_c_pid_lines = _pid_ports._c_pid_lines
_match_back = _pid_ports._match_back
_py_pid_lines = _pid_ports._py_pid_lines
_shell_arithmetic_regions = _pid_ports._shell_arithmetic_regions
_shell_code_lines = _pid_ports._shell_code_lines
_shell_pid_lines = _pid_ports._shell_pid_lines
_skip_space = _pid_ports._skip_space
_skip_space_back = _pid_ports._skip_space_back
_word_before = _pid_ports._word_before
check_pid_ports = _pid_ports.check_pid_ports
parse_pid_exemptions = _pid_ports.parse_pid_exemptions

# §6.4 PID-derived shared-name checks.
_C_SHARED_DIR_RE = _pid_names._C_SHARED_DIR_RE
_NAMESPACE_VARIABLE = _pid_names._NAMESPACE_VARIABLE
_PY_PATH_BUILDERS = _pid_names._PY_PATH_BUILDERS
_SHARED_DIR_RE = _pid_names._SHARED_DIR_RE
_c_pid_name_lines = _pid_names._c_pid_name_lines
_py_pid_name_lines = _pid_names._py_pid_name_lines
_shell_pid_name_lines = _pid_names._shell_pid_name_lines
check_pid_names = _pid_names.check_pid_names

# §4 literal tautologies and bare unittest asserts.
_CPP_TAUTOLOGY_RE = _tautologies._CPP_TAUTOLOGY_RE
_cpp_tautologies = _tautologies._cpp_tautologies
_is_unittest_testcase = _tautologies._is_unittest_testcase
_py_bare_test_asserts = _tautologies._py_bare_test_asserts
_py_call_arg = _tautologies._py_call_arg
_py_tautologies = _tautologies._py_tautologies
check_tautologies = _tautologies.check_tautologies


def tracked_files():
    return _git_workspace.tracked_files()


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    if args:
        print("usage: check_testing_rules.py", file=sys.stderr)
        return 2
    files = tracked_files()

    def read(path):
        with open(path, encoding="utf-8") as f:
            return f.read()

    problems, stats = check(files, read)
    test_build_files = _test_build_files(files, read)
    pid_port_problems, test_sources = check_pid_ports(
        files, read, test_build_files=test_build_files)
    problems += pid_port_problems
    problems += check_pid_names(
        files, read, test_build_files=test_build_files)
    problems += check_tautologies(
        files, read, test_build_files=test_build_files)
    sanitizer_problems, opt_outs = check_sanitizer_reasons(files, read)
    problems += sanitizer_problems
    for problem in problems:
        print(problem)
    if problems:
        return 1
    print(
        f"testing-rules: {stats['perf']} perf target(s) host-qualified, "
        f"{stats['e2e']} e2e/soak target(s) preserve failure artifacts, "
        f"{test_sources} test source(s) hold no pid arithmetic, "
        f"pid-derived shared name or literal tautology of the shapes it reads, "
        f"{opt_outs} sanitizer opt-out(s) give their reason"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
