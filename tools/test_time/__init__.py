"""Wall-clock, sleep, randomness, I/O, lock, and retry lint for tests and nodes.

Modules (acyclic bottom-up dependency order):
- lex: language-aware comment and string stripping across C/C++ (phase-2 line
  splicing, prefixed raw strings, digit separators), TypeScript, Python (line
  continuations, triple quotes, f-strings), and Starlark/shell/YAML, with exact
  1-based original line maps.
- scanner: source/helper/Studio/retry path classification, Bazel node-package
  discovery, wall-clock/sleep/random/io/lock/retry regex catalogs, C++
  `RealtimeEventLoop::run_for` tracking, and repository source scanning (`scan`).
- build_graph: fail-closed Starlark/BUILD AST expression and comprehension
  evaluator, target dependency graph (`BuildGraph`, `test_rule_lanes`), and
  test-lane verification (`claimed_lane`, `check_lane`).
- engine: allowlist and frozen-baseline parsing, shrink-only git merge-base
  ratchet (`frozen_growth`, `base_frozen`), and top-level linting (`lint`).
"""
