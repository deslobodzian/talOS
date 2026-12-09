"""Requirement traceability checker and reporter for talOS and robot repositories.

Modules (acyclic bottom-up dependency order):
- catalogue: requirement catalogue parsing, cheapest-tier rules, package-scope
  expansion, TODO/BENCH/BRINGUP verification citations, waivers, unattached
  baseline and git merge-base ratchet, and framework catalogue validation.
- attach_cpp: shared C-style comment/string masking and bracket helpers plus
  C++ (GoogleTest) test-case/fixture attachment and skip analysis.
- attach_ts: TypeScript (`node:test` / Vitest) test-case attachment, options,
  literal `if` branches, short-circuit guards, and callback `<ctx>.skip()`
  analysis.
- attach_py: Python (`unittest` / `pytest`) AST test-case attachment, alias
  resolution, platform guards, decorators, reachability, and body skips.
- build_ast: Bazel `BUILD` / `BUILD.bazel` Starlark AST parsing, statement-order
  quarantine alias/mutation tracking, TODO label matching, and lane mapping.
- engine: cross-language tag attachment dispatch (`find_tags`, `attached_lines`,
  `attachment`) and traceability check/report orchestration (`trace`, `check`,
  `report`).
"""
