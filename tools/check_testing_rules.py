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

Prints each finding; exits 1 on any finding, 0 when every target complies.
"""

import os
import sys

if not __package__:
    for _base in (os.path.abspath(__file__), os.path.realpath(__file__)):
        _root = os.path.dirname(os.path.dirname(_base))
        if os.path.isdir(os.path.join(_root, "tools", "testing_rules")):
            if _root not in sys.path:
                sys.path.insert(0, _root)
            break

from tools import git_workspace as _git_workspace
from tools.testing_rules.build_rules import check, check_sanitizer_reasons
from tools.testing_rules.common import _test_build_files
from tools.testing_rules.pid_names import check_pid_names
from tools.testing_rules.pid_ports import check_pid_ports
from tools.testing_rules.tautologies import check_tautologies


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
