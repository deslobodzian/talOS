#!/usr/bin/env python3
"""Bazel --workspace_status_command for --config=release (cross-platform).

Prints the same STABLE_GIT_* and STABLE_TALOS_GIT_* keys as
tools/workspace_status.sh so --config=release bundles stamp the exact source
revision on Windows, macOS, and Linux. Prints nothing outside a git checkout;
always exits 0 so a missing git repository never breaks the build.
"""

import os
import subprocess
import sys


def _git(args, cwd=None):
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


def _canon(path):
    try:
        return os.path.normcase(os.path.realpath(path))
    except OSError:
        return None


def main():
    script_real = os.path.realpath(__file__)
    talos_dir = os.path.dirname(os.path.dirname(script_real))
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
