#!/usr/bin/env python3
"""Bazel --workspace_status_command for --config=release (cross-platform).

Exposed on PATH as `talos-workspace-status` via `pyproject.toml`. Prints
STABLE_GIT_COMMIT / STABLE_GIT_DIRTY for the workspace git checkout Bazel runs
in, and STABLE_TALOS_GIT_COMMIT / STABLE_TALOS_GIT_DIRTY when run from a
separate robot repository against a talOS git checkout (resolving `MODULE.bazel`
`local_path_override(module_name = "talos", ...)` first, then falling back to
the talOS checkout holding this script). Prints nothing outside a git checkout;
always exits 0 so a missing git repository never breaks the build.
"""

import ast
import os
import subprocess
import sys
from typing import List, Optional


def _git(args: List[str], cwd: Optional[str] = None) -> Optional[str]:
    try:
        res = subprocess.run(
            ["git", *args],
            cwd=cwd,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            check=False,
        )
    except OSError:
        return None
    if res.returncode != 0:
        return None
    return res.stdout


def _canon(path: str) -> Optional[str]:
    try:
        return os.path.normcase(os.path.realpath(path))
    except OSError:
        return None


def _talos_dir_from_module_bazel(cwd: str) -> Optional[str]:
    module_file = os.path.join(cwd, "MODULE.bazel")
    if not os.path.isfile(module_file):
        return None
    try:
        with open(module_file, encoding="utf-8") as fh:
            tree = ast.parse(fh.read(), filename=module_file)
    except (OSError, SyntaxError):
        return None
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and node.func.id == "local_path_override"
        ):
            mod_name = None
            path_val = None
            for kw in node.keywords:
                if (
                    kw.arg == "module_name"
                    and isinstance(kw.value, ast.Constant)
                    and isinstance(kw.value.value, str)
                ):
                    mod_name = kw.value.value
                elif (
                    kw.arg == "path"
                    and isinstance(kw.value, ast.Constant)
                    and isinstance(kw.value.value, str)
                ):
                    path_val = kw.value.value
            if mod_name == "talos" and path_val:
                cand = os.path.realpath(os.path.join(cwd, path_val))
                if os.path.isdir(cand):
                    return cand
    return None


def main() -> int:
    cwd = os.getcwd()
    script_real = os.path.realpath(__file__)
    fallback_talos_dir = os.path.dirname(os.path.dirname(script_real))
    talos_dir = _talos_dir_from_module_bazel(cwd) or fallback_talos_dir
    talos_canon = _canon(talos_dir)

    pwd_top = None
    rev_out = _git(["rev-parse", "HEAD"])
    if rev_out is not None:
        revision = rev_out.strip()
        if revision:
            print(f"STABLE_GIT_COMMIT {revision}")
            status_out = _git(["status", "--porcelain"])
            dirty = "1" if (status_out is None or bool(status_out.strip())) else "0"
            print(f"STABLE_GIT_DIRTY {dirty}")
            top_out = _git(["rev-parse", "--show-toplevel"])
            if top_out is not None and top_out.strip():
                pwd_top = _canon(top_out.strip())

    talos_top_out = _git(["rev-parse", "--show-toplevel"], cwd=talos_dir)
    if talos_top_out is not None and talos_top_out.strip():
        talos_top = _canon(talos_top_out.strip())
        if talos_top and talos_top == talos_canon and talos_top != pwd_top:
            talos_rev_out = _git(["rev-parse", "HEAD"], cwd=talos_dir)
            if talos_rev_out is not None and talos_rev_out.strip():
                print(f"STABLE_TALOS_GIT_COMMIT {talos_rev_out.strip()}")
                talos_status = _git(["status", "--porcelain"], cwd=talos_dir)
                talos_dirty = (
                    "1" if (talos_status is None or bool(talos_status.strip())) else "0"
                )
                print(f"STABLE_TALOS_GIT_DIRTY {talos_dirty}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
