#!/usr/bin/env python3
"""Observing-mode PR path classifier for .github/workflows/continuous-integration.yaml.

Reads the NUL-delimited, rename-expanded diff (`git diff --name-only -z
--no-renames <base> HEAD`) and emits boolean job recommendations for
`rio_adapter`, `rio_in_the_loop`, `robot_repo`, `buildifier`, `cpp`, and
`sanitizers`.

Classification semantics:
1. Fail-closed outer guard (all 6 keys): any non-`pull_request` event (`push`
   to `main`, `workflow_dispatch`, etc.), any pull request whose `base_ref` is
   not `main`, any empty diff, or any change touching `WORKFLOW_SELF`
   (`tools/ci_changes.py`, `.github/workflows/continuous-integration.yaml`,
   `.github/actions/gcp-spot-run/action.yml`, `scripts/gcp-spot-run.sh`, or
   `scripts/gcp-cicd.env.sh`) emits `true` for every key.
   A failed `git diff` exits 1 without writing `--github-output`. The workflow
   runs `$BASE:tools/ci_changes.py` so a PR cannot weaken the classifier
   judging it; while observing (`CI-20`), a missing or nonzero-exiting base
   copy warns and falls back to all-true so an observer bug cannot block merges.
2. Rename expansion (`--no-renames`) emits both old and new paths, and `-z`
   avoids quoting issues on paths containing spaces, quotes, or newlines.
3. `linux`, `macos`, `soak`, and `lint` are never classified here.
4. `sanitizers` uses a strict skip-allowlist (markdown docs, exact non-C++
   dotfiles/workflows, and strict web-asset extensions under `studio/src/` and
   top-level `studio/`, `studio/tests/`, `studio/agent/`); any unknown path or
   non-web file under `studio/` emits `sanitizers=true`.
5. `rio_adapter`, `rio_in_the_loop`, `robot_repo`, `buildifier`, and `cpp` use
   dependency run-lists matching the file types, tool inputs (`*.bazelrc`,
   `.clang-format`, `.clang-tidy`, `MODULE.bazel`, etc.), and path prefixes
   each job consumes (kept as supersets of `tools/prepush.sh`'s path arrays
   and in parity with the workflow's `buildifier`/`clang-format` globs by
   `//tools:ci_changes_test`). Because an unrecognized new top-level file
   outside those run-lists emits `false`, the workflow runs this classifier in
   observing mode first (`AGENTS.md` Verification practice 9): every job still
   runs and `CI gate` flags any false negative with a warning.
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from collections.abc import Iterable

OUTPUT_KEYS = (
    "rio_adapter",
    "rio_in_the_loop",
    "robot_repo",
    "buildifier",
    "cpp",
    "sanitizers",
)

WORKFLOW_SELF = (
    "tools/ci_changes.py",
    ".github/workflows/continuous-integration.yaml",
    ".github/actions/gcp-spot-run/action.yml",
    "scripts/gcp-spot-run.sh",
    "scripts/gcp-cicd.env.sh",
)

# Kept in sync with tools/prepush.sh's rio_paths (verified by ci_changes_test).
RIO_ADAPTER_PATHS = (
    "controller_processor/",
    "talOS/",
    ".clang-tidy",
    "tools/run_rio_clang_tidy.py",
) + WORKFLOW_SELF

# Kept in sync with tools/prepush.sh's rio_loop_paths (verified by ci_changes_test).
# Any `*.bazelrc` file (`.bazelrc`, `talos.bazelrc`, `user.bazelrc`, etc.) also
# matches via `is_rio_in_the_loop_path`.
RIO_IN_THE_LOOP_PATHS = (
    "tools/test_rio_in_the_loop.py",
    "bench/",
    "controller_processor/",
    "talOS/",
    "MODULE.bazel",
    "MODULE.bazel.lock",
    "REPO.bazel",
    "third_party/",
    ".bazelversion",
    ".bazelrc",
    "talos.bazelrc",
) + WORKFLOW_SELF

# Kept in sync with tools/prepush.sh's dependent_paths (verified by ci_changes_test).
# Any `*.bazelrc` file also matches via `is_robot_repo_path`.
ROBOT_REPO_PATHS = (
    "MODULE.bazel",
    "MODULE.bazel.lock",
    "BUILD.bazel",
    "REPO.bazel",
    ".bazelignore",
    ".bazelrc",
    ".gitattributes",
    "talos.bazelrc",
    ".bazelversion",
    "third_party/",
    "talOS/",
    "studio/",
    "tools/",
    "controller_processor/",
    "docs/REQUIREMENTS.md",
    "examples/robot_repo/",
    "examples/wrist_repo/",
) + WORKFLOW_SELF

# Held in bidirectional parity with the `buildifier` job's `git diff` pathspecs
# in continuous-integration.yaml (verified by ci_changes_test). `REPO.bazel`
# and `*.BUILD.bazel` are excluded from both because buildifier's default
# filename detection parses them as `.bzl` libraries.
BUILDIFIER_BASENAMES = frozenset({"BUILD", "BUILD.bazel", "MODULE.bazel"})
BUILDIFIER_SUFFIXES = (".bzl",)
BUILDIFIER_EXTRA = ("tools/setup.sh",) + WORKFLOW_SELF

CPP_SUFFIXES = (".c", ".cc", ".cpp", ".h", ".hpp", ".m", ".mm")
CPP_BASENAMES = frozenset({".clang-format", ".clang-tidy"})
CPP_EXTRA = (
    ".bazelignore",
    "MODULE.bazel",
    "tools/run_clang_tidy.py",
    "tools/format.sh",
    "third_party/",
) + WORKFLOW_SELF

# Strict skip-allowlist of paths that cannot affect Bazel C++ ASan/TSan targets.
# Anything outside this set (including unknown files, `.toml`, `.bzl`, `.py`,
# `.cc`/`.h`, and `BUILD*` files under `studio/`) emits `sanitizers=true`.
NON_SANITIZER_STUDIO_WEB_SUFFIXES = (
    ".ts",
    ".tsx",
    ".js",
    ".jsx",
    ".mjs",
    ".cjs",
    ".css",
    ".html",
    ".json",
    ".svg",
    ".png",
    ".ico",
)
NON_SANITIZER_STUDIO_ROOT_SUFFIXES = (
    ".html",
    ".css",
    ".ts",
    ".tsx",
    ".json",
    ".yaml",
    ".cjs",
    ".mjs",
)
NON_SANITIZER_EXACT = frozenset({
    ".gitignore",
    ".clang-format",
    ".github/workflows/nightly.yaml",
    ".github/workflows/retry-unacquired.yaml",
    ".github/workflows/soak.yaml",
    ".github/workflows/ci-cd.yml",
})


def _normalize(path: str) -> str:
    while path.startswith("./"):
        path = path[2:]
    return path


def _matches_any(path: str, entries: tuple[str, ...]) -> bool:
    for entry in entries:
        if entry.endswith("/"):
            if path.startswith(entry):
                return True
        elif path == entry:
            return True
    return False


def is_rio_in_the_loop_path(path: str) -> bool:
    p = _normalize(path)
    return p.endswith(".bazelrc") or _matches_any(p, RIO_IN_THE_LOOP_PATHS)


def is_robot_repo_path(path: str) -> bool:
    p = _normalize(path)
    return p.endswith(".bazelrc") or _matches_any(p, ROBOT_REPO_PATHS)


def is_buildifier_path(path: str) -> bool:
    p = _normalize(path)
    base = os.path.basename(p)
    return (
        base in BUILDIFIER_BASENAMES
        or p.endswith(BUILDIFIER_SUFFIXES)
        or _matches_any(p, BUILDIFIER_EXTRA)
    )


def is_cpp_path(path: str) -> bool:
    p = _normalize(path)
    return (
        p.endswith(CPP_SUFFIXES)
        or p.endswith(".bazelrc")
        or os.path.basename(p) in CPP_BASENAMES
        or _matches_any(p, CPP_EXTRA)
    )


def is_non_sanitizer_only_path(path: str) -> bool:
    """True iff `path` is in the strict skip-allowlist for ASan/TSan targets."""
    p = _normalize(path)
    if not p:
        return False
    if p.endswith(".md"):
        return True
    if p in NON_SANITIZER_EXACT:
        return True
    if p.startswith("studio/src/") and p.endswith(NON_SANITIZER_STUDIO_WEB_SUFFIXES):
        return True
    # Top-level studio/tests/ and studio/agent/ hold Node/TypeScript tests and
    # scripts; nested subdirectories (studio/tests/browser/, studio/tests/faults/,
    # studio/agent/examples/) hold .toml, .bzl, and .py files exercised by Bazel
    # targets and stay excluded here so they always emit sanitizers=true.
    for prefix in ("studio/tests/", "studio/agent/"):
        if p.startswith(prefix):
            rest = p[len(prefix):]
            if "/" not in rest and rest.endswith(NON_SANITIZER_STUDIO_WEB_SUFFIXES):
                return True
    if p.startswith("studio/"):
        rest = p[len("studio/"):]
        if "/" not in rest and rest.endswith(NON_SANITIZER_STUDIO_ROOT_SUFFIXES):
            return True
    return False


def all_true() -> dict[str, bool]:
    return {k: True for k in OUTPUT_KEYS}


def classify_changes(
    changed_paths: Iterable[str],
    *,
    event: str,
    base_ref: str = "",
) -> tuple[dict[str, bool], str]:
    """Return `(flags, reason)` for the given event and changed file list."""
    if event != "pull_request":
        return all_true(), f"event={event!r} (non-PR enables every key)"
    if base_ref != "main":
        return (
            all_true(),
            f"base_ref={base_ref!r} != 'main' (stacked PR enables every key)",
        )

    paths = [_normalize(p) for p in changed_paths if p]
    if not paths:
        return all_true(), "empty diff (fail closed: every key true)"

    flags = {
        "rio_adapter": any(_matches_any(p, RIO_ADAPTER_PATHS) for p in paths),
        "rio_in_the_loop": any(is_rio_in_the_loop_path(p) for p in paths),
        "robot_repo": any(is_robot_repo_path(p) for p in paths),
        "buildifier": any(is_buildifier_path(p) for p in paths),
        "cpp": any(is_cpp_path(p) for p in paths),
        "sanitizers": any(not is_non_sanitizer_only_path(p) for p in paths),
    }

    return flags, f"pull_request -> main ({len(paths)} changed path(s))"


def git_changed_paths(
    repo_dir: str, base_sha: str, head_ref: str = "HEAD"
) -> list[str]:
    """Return all paths touched between `base_sha` and `head_ref`, expanding renames."""
    if not base_sha or base_sha.startswith("-"):
        raise ValueError(f"invalid base revision: {base_sha!r}")
    if not head_ref or head_ref.startswith("-"):
        raise ValueError(f"invalid head revision: {head_ref!r}")
    proc = subprocess.run(
        [
            "git",
            "-C",
            repo_dir,
            "diff",
            "--name-only",
            "-z",
            "--no-renames",
            base_sha,
            head_ref,
            "--",
        ],
        capture_output=True,
        check=False,
    )
    if proc.returncode != 0:
        err = proc.stderr.decode("utf-8", errors="replace").strip()
        raise RuntimeError(f"git diff {base_sha}..{head_ref} failed: {err}")
    raw = proc.stdout.split(b"\0")
    return [os.fsdecode(item) for item in raw if item]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--event", required=True, help="GitHub event_name")
    parser.add_argument(
        "--base-ref", default="", help="GitHub base_ref (PR target branch)"
    )
    parser.add_argument("--base-sha", default="", help="Diff base commit SHA")
    parser.add_argument(
        "--head-ref", default="HEAD", help="Diff head ref (default HEAD)"
    )
    parser.add_argument("--repo", default=".", help="Git repository root")
    parser.add_argument(
        "--github-output", default="", help="Path to $GITHUB_OUTPUT file"
    )
    args = parser.parse_args(argv)

    if args.event != "pull_request" or args.base_ref != "main":
        paths: list[str] = []
    else:
        try:
            paths = git_changed_paths(args.repo, args.base_sha, args.head_ref)
        except (RuntimeError, ValueError) as err:
            print(f"ci_changes: {err}", file=sys.stderr)
            return 1

    flags, reason = classify_changes(
        paths,
        event=args.event,
        base_ref=args.base_ref,
    )

    would_skip = [key for key in OUTPUT_KEYS if not flags[key]]
    print(f"ci_changes: {reason}")
    if would_skip:
        print(f"ci_changes (observing): would skip {', '.join(would_skip)}")
    else:
        print("ci_changes (observing): would run all path-filtered jobs")
    for key in OUTPUT_KEYS:
        print(f"  {key}={str(flags[key]).lower()}")

    if args.github_output:
        with open(args.github_output, "a", encoding="utf-8") as out:
            for key in OUTPUT_KEYS:
                out.write(f"{key}={str(flags[key]).lower()}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
