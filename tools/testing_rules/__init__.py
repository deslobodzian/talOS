"""Testing-rule static lints for REQ-DEV-24, REQ-DEV-25, REQ-DEV-26, and REQ-DEV-27.

Modules (acyclic bottom-up dependency order):
- common: shared target/path constants, C/C++ comment and string stripping
  (`strip_cpp`), BUILD label/source normalization, and test-source discovery.
- starlark: fail-closed Starlark AST expression evaluators and statement-order
  BUILD binding, alias, and container-mutation tracking (`_BuildState`).
- build_rules: Bazel BUILD/`.bzl` tag rules — §6.7 `perf` host qualification,
  §8.2 `e2e`/`soak`/`talos_sim_test` failure artifact preservation (`check`),
  and §8.5 sanitizer opt-out reason comments (`check_sanitizer_reasons`).
- pid_ports: §6.4 PID port-arithmetic checks across Python, C-family, and
  shell test sources, exemption parsing, and shared PID analysis helpers.
- pid_names: §6.4 PID-derived shared-name checks (`TALOS_SHM_NAMESPACE`,
  `/tmp`, `/dev/shm` outside `TEST_TMPDIR`-guarded scopes).
- tautologies: §4 C++/Python literal assertion tautology checks and bare
  `assert` refusal inside `unittest.TestCase` `test_*` methods.
"""
