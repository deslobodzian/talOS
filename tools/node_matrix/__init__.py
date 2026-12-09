"""Node test matrix checker for talOS and robot repositories (docs/TESTING.md §7).

Modules (acyclic bottom-up dependency order):
- common: matrix role/case tables, shared constants, `MatrixError`, file/path
  and repository-root helpers, and shared Python/Starlark AST utilities.
- cpp_parse: C++ comment/string stripping, multi-host preprocessor evaluation
  and line projection, brace/call scanning, and brace-aware declaration/class
  translation-unit parsing (`_cpp_parse`, `_cpp_file`, `_merge_cpp_parsed`).
- cpp_cases: C++ test-body reachability, named-lambda closure, cross-unit
  skip/assertion/fixture inheritance fixed points, include-graph traversal,
  and multi-host test case verdicts (`_cpp_cases`, `_cpp_test_names`).
- py_analysis: Python AST test discovery, module-level import/helper fixed
  points, cross-module base-class resolution, C3 MRO linearization, and
  `setUp`/`setUpClass`/decorator skip propagation (`_python_test_names`).
- discovery: source-based role inference (`infer_role`), Bazel `BUILD` AST
  node-rule discovery (`node_rules`, `node_packages`), TOML subsystem/robot
  config output-owner resolution (`_Configs`, `output_owners`), and target
  enumeration (`default_roots`, `targets`).
- matrix: workspace cross-file `Sources` cache, `talos.parity` scenario AST
  extraction and claim verification (`scenario_steps`, `parity_claims`),
  single-file matrix check (`check`), and baseline parsing/staleness checks.
"""
