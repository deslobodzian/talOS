"""Layer-boundary and source-bypass checks for talOS and robot repositories.

Modules (acyclic bottom-up dependency order):
- policy: layer definitions, policy tables, shared dataclasses, path/symlink
  helpers, git file discovery, and layer package mapping.
- starlark: Starlark AST constant evaluation, mutation/alias tracking, and
  BUILD label/glob helpers.
- bazel_checks: Bazel dependency graph checks, controls, query rendering, and
  the `Bazel` query backend.
- cpp_scan: C++ comment/directive lexer, C++ and Starlark devices-layer bypass
  scans, and `run_source_checks`.
- mujoco: `@mujoco` confinement across BUILD/`.bzl`/`MODULE.bazel` and
  standalone MuJoCo gateway plugin verification.
- public_deps: static BUILD graph walk ensuring public talOS libraries never
  leak privileged targets or headers through `deps`/`actual`/`hdrs`/`exports_files`.
- python_objects: pass-2 Python object-graph taint and reflection scanner.
- python_scan: Python `talos` public API metadata extraction, literal tuple
  resolution, pass-1 AST scan, and `run_python_checks`.
"""
