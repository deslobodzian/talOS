"""`robot lint` verb: cross-platform no-Bazel source and commissioning lints.

Replaces `tools/robot_source_lints.sh`. Works identically on macOS, Linux, and
Windows from both a dependent robot repository (e.g. `2025-talos-robot`) and
`talOS` itself.

Strictly Python 3.9+ stdlib syntax.
"""

import argparse
import os
import shutil
import subprocess
import sys
from typing import Dict, List, Optional


def _git_toplevel(cwd: str) -> Optional[str]:
    try:
        proc = subprocess.run(
            ["git", "rev-parse", "--show-toplevel"],
            cwd=cwd,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            check=False,
        )
    except OSError:
        return None
    if proc.returncode != 0:
        return None
    out = proc.stdout.strip()
    return out if out else None


def _git_ref_exists(cwd: str, ref: str) -> bool:
    try:
        proc = subprocess.run(
            ["git", "rev-parse", "--verify", "--quiet", ref],
            cwd=cwd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
    except OSError:
        return False
    return proc.returncode == 0


def _resolve_repo_root(args: argparse.Namespace, repo_dir: str) -> str:
    explicit = getattr(args, "repo_root", None) or ""
    if explicit:
        root = explicit
    elif getattr(args, "repo", ""):
        root = args.repo
    elif os.environ.get("ROBOT_REPO_ROOT"):
        root = os.environ["ROBOT_REPO_ROOT"]
    else:
        start = repo_dir or os.getcwd()
        top = _git_toplevel(start)
        root = top if top else start
    if not root or not os.path.isdir(root):
        raise ValueError(
            "source-lints: cannot resolve robot repository root "
            "(pass --repo-root DIR or set ROBOT_REPO_ROOT)"
        )
    return os.path.realpath(root)


def _resolve_talos_dir(repo_root: str) -> str:
    """Find the talOS checkout supplying the lint scripts."""
    own_talos = os.path.dirname(
        os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    )
    candidates = [
        os.path.join(repo_root, "talos"),
        repo_root,
        own_talos,
    ]
    for cand in candidates:
        if os.path.isfile(os.path.join(cand, "tools", "check_layers.py")):
            return os.path.realpath(cand)
    raise FileNotFoundError(
        f"source-lints: cannot locate talOS tools directory from {repo_root}"
    )


def _is_talos_repo(repo_root: str) -> bool:
    return os.path.isdir(os.path.join(repo_root, "talOS")) and os.path.isfile(
        os.path.join(repo_root, "talos.bazelrc")
    )


def _run_lint(
    name: str,
    argv: List[str],
    cwd: str,
    env: Dict[str, str],
) -> bool:
    proc = subprocess.run(argv, cwd=cwd, env=env, check=False)
    if proc.returncode == 0:
        sys.stdout.write(f"source-lints: {name} ok\n")
        sys.stdout.flush()
        return True
    cmd_str = " ".join(argv)
    sys.stdout.write(f"source-lints: {name} FAILED ({cmd_str})\n")
    sys.stdout.flush()
    return False


def select_python_311_or_newer() -> str:
    """Prefer TALOS_PYTHON, else sys.executable (or Python 3.11+ for tomllib tools)."""
    explicit = os.environ.get("TALOS_PYTHON")
    if explicit:
        return explicit
    if sys.version_info >= (3, 11):
        return sys.executable
    for cand in ("python3.11", "python3.12", "python3.13", "python3.14", "/opt/homebrew/bin/python3"):
        found = shutil.which(cand)
        if found:
            try:
                proc = subprocess.run(
                    [found, "-c", "import sys; sys.exit(sys.version_info < (3, 11))"],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    check=False,
                )
                if proc.returncode == 0:
                    return found
            except OSError:
                continue
    return sys.executable


def cmd_lint(args: argparse.Namespace, repo_dir: str) -> int:
    try:
        root = _resolve_repo_root(args, repo_dir)
        talos_dir = _resolve_talos_dir(root)
    except (ValueError, FileNotFoundError) as exc:
        sys.stderr.write(f"{exc}\n")
        return 2

    python = select_python_311_or_newer()
    env = dict(os.environ)
    # Ensure child tools judge `root` rather than an ambient Bazel workspace env var.
    env.pop("BUILD_WORKSPACE_DIRECTORY", None)
    env.pop("BUILD_WORKING_DIRECTORY", None)

    tools_dir = os.path.join(talos_dir, "tools")
    base = getattr(args, "base", "") or ""
    allowlist = getattr(args, "allowlist", None)
    file_sizes_baseline = getattr(args, "file_sizes_baseline", None)
    node_matrix_baseline = getattr(args, "node_matrix_baseline", None)
    node_matrix_paths: List[str] = list(getattr(args, "node_matrix_path", None) or [])
    is_talos = _is_talos_repo(root)

    failed = 0

    if not _run_lint(
        "layers-src",
        [python, os.path.join(tools_dir, "check_layers.py"), "--source-only", "--root", "."],
        root,
        env,
    ):
        failed = 1

    if not _run_lint(
        "links",
        [python, os.path.join(tools_dir, "check_links.py"), "--root", "."],
        root,
        env,
    ):
        failed = 1

    test_time_cmd = [python, os.path.join(tools_dir, "lint_test_time.py"), "--root", "."]
    if allowlist is not None:
        test_time_cmd.extend(["--allowlist", allowlist])
    elif os.path.isfile(os.path.join(root, "tools", "lint_test_time_allowlist.txt")):
        test_time_cmd.extend(["--allowlist", os.path.join("tools", "lint_test_time_allowlist.txt")])
    if base:
        test_time_cmd.extend(["--base", base])
    if not _run_lint("test-time", test_time_cmd, root, env):
        failed = 1

    file_sizes_cmd = [python, os.path.join(tools_dir, "check_file_sizes.py"), "--root", "."]
    if file_sizes_baseline is not None:
        file_sizes_cmd.extend(["--baseline", file_sizes_baseline])
    elif os.path.isfile(os.path.join(root, "tools", "check_file_sizes_baseline.txt")):
        file_sizes_cmd.extend(["--baseline", os.path.join("tools", "check_file_sizes_baseline.txt")])
    if base:
        file_sizes_cmd.extend(["--base", base])
    if not _run_lint("file-sizes", file_sizes_cmd, root, env):
        failed = 1

    node_matrix_cmd = [python, os.path.join(tools_dir, "check_node_matrix.py")]
    if node_matrix_baseline is not None:
        node_matrix_cmd.extend(["--baseline", node_matrix_baseline])
    elif os.path.isfile(os.path.join(root, "tools", "check_node_matrix_baseline.txt")):
        node_matrix_cmd.extend(["--baseline", os.path.join("tools", "check_node_matrix_baseline.txt")])
    if node_matrix_paths:
        node_matrix_cmd.extend(node_matrix_paths)
    elif not is_talos and os.path.isdir(os.path.join(root, "main_processor")):
        node_matrix_cmd.append("main_processor")
    if not _run_lint("node-matrix", node_matrix_cmd, root, env):
        failed = 1

    trace_cmd = [python, os.path.join(tools_dir, "trace.py"), "--check"]
    if not is_talos:
        trace_cmd.append("--talos-catalogue")
    if not _run_lint("trace", trace_cmd, root, env):
        failed = 1

    comm_base = base
    if not comm_base and _git_ref_exists(root, "origin/main"):
        comm_base = "origin/main"
    if comm_base:
        comm_cmd = [python, os.path.join(tools_dir, "check_commissioning.py"), "--base", comm_base]
        if not _run_lint("commissioning", comm_cmd, root, env):
            failed = 1
    else:
        sys.stdout.write("source-lints: commissioning skipped (no --base and no origin/main)\n")
        sys.stdout.flush()

    return failed
