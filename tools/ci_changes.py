#!/usr/bin/env python3
"""Observing-mode PR path classifier for .github/workflows/continuous-integration.yaml.

Reads the NUL-delimited, rename-expanded diff (`git diff --name-only -z
--no-renames <base> HEAD`) and emits boolean job recommendations for
`rio_adapter`, `rio_in_the_loop`, `robot_repo`, `buildifier`, `cpp`, and
`sanitizers`.

Classification semantics (REQ-DEV-52):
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
3. `linux`, `macos`, and `lint` are never classified here.
4. Every one of the 6 keys uses a strict fail-closed skip-allowlist
   (`can_skip_<key>`): a key emits `false` ONLY when every changed path is
   explicitly proved unable to affect that job. Any unknown top-level file,
   unknown directory, new `.github/workflows/*.yaml`, `sim.sh`, `tools/clang18.sh`,
   `tools/setup.sh`, `scripts/build-ci-image.sh`, malformed/traversal path, or
   file under `tools/prepush.sh`'s matching path lists or the workflow's
   `buildifier`/`clang-format` globs fails closed and emits `true`.
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from collections.abc import Callable, Iterable

OUTPUT_KEYS = (
    "rio_adapter",
    "rio_in_the_loop",
    "robot_repo",
    "buildifier",
    "cpp",
    "sanitizers",
)

WORKFLOW_SELF = frozenset({
    "tools/ci_changes.py",
    ".github/workflows/continuous-integration.yaml",
    ".github/actions/gcp-spot-run/action.yml",
    "scripts/gcp-spot-run.sh",
    "scripts/gcp-cicd.env.sh",
})

# Exact non-CI root dotfiles and sibling workflow files that cannot affect any
# of the 6 path-gated jobs in continuous-integration.yaml. Any new or unknown
# workflow under `.github/workflows/` is outside this set and fails closed.
NON_CI_EXACT = frozenset({
    ".gitignore",
    ".github/workflows/nightly.yaml",
    ".github/workflows/retry-unacquired.yaml",
    ".github/workflows/soak.yaml",
    ".github/workflows/ci-cd.yml",
})

# Held in bidirectional parity with the `buildifier` job's `git diff` pathspecs
# in continuous-integration.yaml (verified by ci_changes_test). `REPO.bazel`
# and `*.BUILD.bazel` are excluded from both because buildifier's default
# filename detection parses them as `.bzl` libraries.
BUILDIFIER_BASENAMES = frozenset({"BUILD", "BUILD.bazel", "MODULE.bazel"})
BUILDIFIER_SUFFIXES = (".bzl",)

CPP_SUFFIXES = (".c", ".cc", ".cpp", ".h", ".hpp", ".m", ".mm")
CPP_BASENAMES = frozenset({".clang-format", ".clang-tidy"})

# Strict web-asset extensions under `studio/src/`, top-level `studio/`,
# `studio/tests/`, and `studio/agent/` that cannot affect Bazel C++ ASan/TSan
# targets or clang-format. Nested subdirectories (`studio/tests/browser/`,
# `studio/tests/faults/`, `studio/agent/examples/`) hold `.toml`, `.bzl`, and
# `.py` files exercised by Bazel targets and stay excluded here.
STUDIO_WEB_SUFFIXES = (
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
STUDIO_ROOT_SUFFIXES = (
    ".html",
    ".css",
    ".ts",
    ".tsx",
    ".json",
    ".yaml",
    ".cjs",
    ".mjs",
)

# Exact root files never read by GradleRIO (`controller_processor/rio`) or
# `tools/run_rio_clang_tidy.py`.
RIO_ADAPTER_SKIP_ROOT_FILES = frozenset({
    ".clang-format",
    "BUILD.bazel",
    "MODULE.bazel",
    "MODULE.bazel.lock",
    "REPO.bazel",
    ".bazelignore",
    ".bazelversion",
    ".bazelrc",
    "talos.bazelrc",
})
RIO_ADAPTER_SKIP_PREFIXES = (
    "bench/",
    "studio/",
    "examples/",
    "tools/scaffold_testdata/",
)

# Exact root files never read by the RoboRIO-in-the-loop job.
RIO_IN_THE_LOOP_SKIP_ROOT_FILES = frozenset({
    ".clang-format",
    ".clang-tidy",
})
RIO_IN_THE_LOOP_SKIP_PREFIXES = (
    "studio/",
    "examples/",
    "tools/scaffold_testdata/",
)

# Exact root files and sibling subtrees never read by `examples/robot_repo`,
# `examples/wrist_repo`, or `tools/check_robot_repo_scaffold.sh`. Unknown new
# directories under `examples/` stay outside this tuple so they fail closed.
ROBOT_REPO_SKIP_ROOT_FILES = frozenset({
    ".clang-format",
    ".clang-tidy",
})
ROBOT_REPO_SKIP_PREFIXES = (
    "bench/",
    "examples/external_subsystem/",
    "examples/mujoco_rig/",
    "examples/superstructure/",
)

# Known source/config trees where explicitly enumerated non-Starlark or non-C++
# extensions are safe to skip for `buildifier` / `cpp`. Unknown top-level files,
# new directories, `scripts/`, `.github/`, `third_party/`, and `.sh` scripts
# stay outside these allowlists so they fail closed.
KNOWN_SOURCE_TREES = (
    "bench/",
    "controller_processor/",
    "examples/",
    "studio/",
    "talOS/",
)
NON_STARLARK_SOURCE_SUFFIXES = (
    ".c",
    ".cc",
    ".cpp",
    ".h",
    ".hpp",
    ".m",
    ".mm",
    ".py",
    ".fbs",
    ".toml",
    ".json",
    ".xml",
    ".traj",
    ".stl",
    ".obj",
    ".bin",
    ".txt",
    ".ts",
    ".tsx",
    ".js",
    ".jsx",
    ".mjs",
    ".cjs",
    ".css",
    ".html",
    ".svg",
    ".png",
    ".ico",
    ".gradle",
    ".properties",
    ".bat",
    ".jar",
)
BUILDIFIER_SKIP_EXACT = frozenset({
    ".clang-format",
    ".clang-tidy",
    "REPO.bazel",
    ".bazelignore",
    ".bazelversion",
    ".bazelrc",
    "talos.bazelrc",
    "MODULE.bazel.lock",
    "studio/pnpm-lock.yaml",
    "studio/.gitignore",
    "studio/bridge/.clang-tidy",
    "controller_processor/rio/.gitignore",
    "controller_processor/rio/gradlew",
    "examples/robot_repo/.bazelrc",
    "examples/robot_repo/.bazelversion",
    "examples/wrist_repo/.bazelrc",
    "examples/wrist_repo/.bazelversion",
})

NON_CPP_SOURCE_SUFFIXES = (
    ".py",
    ".fbs",
    ".toml",
    ".json",
    ".xml",
    ".traj",
    ".stl",
    ".obj",
    ".bin",
    ".txt",
    ".bzl",
    ".gradle",
    ".properties",
    ".bat",
    ".jar",
)
NON_CPP_TREE_BASENAMES = frozenset({"BUILD", "BUILD.bazel"})
CPP_SKIP_EXACT = frozenset({
    "REPO.bazel",
    "studio/.gitignore",
    "controller_processor/rio/.gitignore",
    "controller_processor/rio/gradlew",
    "examples/robot_repo/MODULE.bazel",
    "examples/robot_repo/.bazelversion",
    "examples/wrist_repo/MODULE.bazel",
    "examples/wrist_repo/.bazelversion",
})


def _normalize(path: str) -> str:
    while path.startswith("./"):
        path = path[2:]
    return path


def _is_clean_relative(path: str) -> bool:
    if not path or path.startswith("/") or path.endswith("/") or "//" in path:
        return False
    if any(ord(c) < 0x20 or ord(c) == 0x7F for c in path):
        return False
    parts = path.split("/")
    return "." not in parts and ".." not in parts


def _is_studio_web_asset(path: str) -> bool:
    if path.startswith("studio/src/") and path.endswith(STUDIO_WEB_SUFFIXES):
        return True
    for prefix in ("studio/tests/", "studio/agent/"):
        if path.startswith(prefix):
            rest = path[len(prefix) :]
            if "/" not in rest and rest.endswith(STUDIO_WEB_SUFFIXES):
                return True
    if path.startswith("studio/"):
        rest = path[len("studio/") :]
        if "/" not in rest and rest.endswith(STUDIO_ROOT_SUFFIXES):
            return True
    return False


def _is_tools_non_runtime_file(path: str) -> bool:
    """Top-level `tools/*_test.py` and `tools/*.txt` never executed by CI setup steps."""
    if not path.startswith("tools/"):
        return False
    rest = path[len("tools/") :]
    return "/" not in rest and (rest.endswith("_test.py") or rest.endswith(".txt"))


def is_buildifier_target(path: str) -> bool:
    """True iff `path` matches the `buildifier` job's git-diff Starlark pathspecs."""
    p = _normalize(path)
    return os.path.basename(p) in BUILDIFIER_BASENAMES or p.endswith(BUILDIFIER_SUFFIXES)


def is_cpp_target(path: str) -> bool:
    """True iff `path` is a C/C++/ObjC source or clang-format/clang-tidy config."""
    p = _normalize(path)
    return p.endswith(CPP_SUFFIXES) or os.path.basename(p) in CPP_BASENAMES


def can_skip_sanitizers(path: str) -> bool:
    """True iff `path` is in the strict skip-allowlist for ASan/TSan targets."""
    p = _normalize(path)
    if not _is_clean_relative(p) or p in WORKFLOW_SELF:
        return False
    if p.endswith(".md"):
        return True
    if p in NON_CI_EXACT or p == ".clang-format":
        return True
    return _is_studio_web_asset(p)


def can_skip_rio_adapter(path: str) -> bool:
    """True iff `path` is in the strict skip-allowlist for `rio-adapter`."""
    p = _normalize(path)
    if not _is_clean_relative(p) or p in WORKFLOW_SELF:
        return False
    if p in NON_CI_EXACT or p in RIO_ADAPTER_SKIP_ROOT_FILES:
        return True
    if p.endswith(".md") and not p.startswith(("controller_processor/", "talOS/")):
        return True
    if p.startswith(RIO_ADAPTER_SKIP_PREFIXES):
        return True
    if _is_tools_non_runtime_file(p) or p in ("tools/BUILD", "tools/sync_manifest.bzl"):
        return True
    return False


def can_skip_rio_in_the_loop(path: str) -> bool:
    """True iff `path` is in the strict skip-allowlist for `rio-in-the-loop`."""
    p = _normalize(path)
    if not _is_clean_relative(p) or p in WORKFLOW_SELF:
        return False
    if p in NON_CI_EXACT or p in RIO_IN_THE_LOOP_SKIP_ROOT_FILES:
        return True
    if p.endswith(".md") and not p.startswith(
        ("bench/", "controller_processor/", "talOS/", "third_party/")
    ):
        return True
    if p.startswith(RIO_IN_THE_LOOP_SKIP_PREFIXES):
        return True
    if _is_tools_non_runtime_file(p):
        return True
    return False


def can_skip_robot_repo(path: str) -> bool:
    """True iff `path` is in the strict skip-allowlist for `robot-repo`."""
    p = _normalize(path)
    if not _is_clean_relative(p) or p in WORKFLOW_SELF:
        return False
    if p in NON_CI_EXACT or p in ROBOT_REPO_SKIP_ROOT_FILES:
        return True
    if (
        p.endswith(".md")
        and p != "docs/REQUIREMENTS.md"
        and not p.startswith((
            "third_party/",
            "talOS/",
            "studio/",
            "tools/",
            "controller_processor/",
            "examples/robot_repo/",
            "examples/wrist_repo/",
        ))
    ):
        return True
    if p.startswith(ROBOT_REPO_SKIP_PREFIXES):
        return True
    return False


def can_skip_buildifier(path: str) -> bool:
    """True iff `path` is in the strict skip-allowlist for `buildifier`."""
    p = _normalize(path)
    if (
        not _is_clean_relative(p)
        or p in WORKFLOW_SELF
        or p == "tools/setup.sh"
        or is_buildifier_target(p)
    ):
        return False
    if p.endswith(".md"):
        return True
    if p in NON_CI_EXACT or p in BUILDIFIER_SKIP_EXACT:
        return True
    if p.startswith(KNOWN_SOURCE_TREES) and p.endswith(NON_STARLARK_SOURCE_SUFFIXES):
        return True
    if p.startswith("tools/scaffold_testdata/") and p.endswith(
        NON_STARLARK_SOURCE_SUFFIXES
    ):
        return True
    if _is_tools_non_runtime_file(p):
        return True
    return False


def can_skip_cpp(path: str) -> bool:
    """True iff `path` is in the strict skip-allowlist for `clang-format` (`cpp`)."""
    p = _normalize(path)
    if not _is_clean_relative(p) or p in WORKFLOW_SELF or is_cpp_target(p):
        return False
    if p.endswith(".md"):
        return True
    if p in NON_CI_EXACT or p in CPP_SKIP_EXACT:
        return True
    if _is_studio_web_asset(p):
        return True
    if p.startswith(KNOWN_SOURCE_TREES) and (
        p.endswith(NON_CPP_SOURCE_SUFFIXES)
        or os.path.basename(p) in NON_CPP_TREE_BASENAMES
    ):
        return True
    if p.startswith("tools/scaffold_testdata/") and (
        p.endswith(NON_CPP_SOURCE_SUFFIXES)
        or os.path.basename(p) in NON_CPP_TREE_BASENAMES
    ):
        return True
    if _is_tools_non_runtime_file(p) or p in ("tools/BUILD", "tools/sync_manifest.bzl"):
        return True
    return False


SKIP_PREDICATES: dict[str, Callable[[str], bool]] = {
    "rio_adapter": can_skip_rio_adapter,
    "rio_in_the_loop": can_skip_rio_in_the_loop,
    "robot_repo": can_skip_robot_repo,
    "buildifier": can_skip_buildifier,
    "cpp": can_skip_cpp,
    "sanitizers": can_skip_sanitizers,
}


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

    paths = [_normalize(p) for p in changed_paths]
    if not paths:
        return all_true(), "empty diff (fail closed: every key true)"

    flags = {
        key: any(not SKIP_PREDICATES[key](p) for p in paths) for key in OUTPUT_KEYS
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
