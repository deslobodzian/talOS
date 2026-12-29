"""`robot prepush` verb: cross-platform pre-push commissioning check and git hook installer.

Replaces `tools/robot_prepush.sh`. Installs pure-Python (`#!/usr/bin/env python3`)
git `pre-push` hooks with zero `.sh` / `.cmd` / `.ps1` wrappers, and runs
`tools/check_commissioning.py` directly across macOS, Linux, and Windows.

Strictly Python 3.9+ stdlib syntax.
"""

import argparse
import os
import re
import select
import shutil
import stat
import subprocess
import sys
from typing import List, Optional, Tuple

from . import lint as _lint

_PREPUSH_STDIN_RE = re.compile(
    r"^.+[ \t]+(?:[0-9a-fA-F]{40}|[0-9a-fA-F]{64})[ \t]+\S+[ \t]+(?:[0-9a-fA-F]{40}|[0-9a-fA-F]{64})$"
)

_HOOK_MARKER = "# Written by robot prepush --install."
_CHAINED_HOOK_MARKER = "# Written by robot prepush --install (chaining pre-push.local)."


def _git_stdout(cwd: str, *args: str) -> Optional[str]:
    try:
        proc = subprocess.run(
            ["git", *args],
            cwd=cwd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            check=False,
        )
    except OSError:
        return None
    if proc.returncode != 0:
        return None
    return proc.stdout.strip()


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
        top = _git_stdout(start, "rev-parse", "--show-toplevel")
        root = top if top else start
    if not root or not os.path.isdir(root):
        raise ValueError(
            "prepush: cannot resolve repository root "
            "(pass --repo-root DIR or set ROBOT_REPO_ROOT)"
        )
    return os.path.realpath(root)


def _find_check_commissioning_script(repo_root: str) -> Optional[str]:
    own_talos = os.path.dirname(
        os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    )
    for cand in (
        os.path.join(repo_root, "talos", "tools", "check_commissioning.py"),
        os.path.join(repo_root, "tools", "check_commissioning.py"),
        os.path.join(own_talos, "tools", "check_commissioning.py"),
    ):
        if os.path.isfile(cand):
            return os.path.realpath(cand)
    return None


def _hook_body() -> str:
    return (
        "#!/usr/bin/env python3\n"
        f"{_HOOK_MARKER}\n"
        "import os, shutil, subprocess, sys\n"
        "\n"
        "def _robot_cmd():\n"
        "    exe = shutil.which('robot')\n"
        "    if exe:\n"
        "        return [exe]\n"
        "    for rel in ('talos/tools/robot.py', 'tools/robot.py'):\n"
        "        p = os.path.abspath(rel)\n"
        "        if os.path.isfile(p):\n"
        "            return [sys.executable, p]\n"
        "    sys.stderr.write('prepush: robot CLI not found on PATH; run `python talos/tools/setup.py`\\n')\n"
        "    sys.exit(2)\n"
        "\n"
        "sys.exit(subprocess.call(_robot_cmd() + ['prepush', '--hook', *sys.argv[1:]]))\n"
    )


def _chained_hook_body() -> str:
    return (
        "#!/usr/bin/env python3\n"
        f"{_CHAINED_HOOK_MARKER}\n"
        "import os, shutil, stat, subprocess, sys\n"
        "\n"
        "def _is_pipe():\n"
        "    if sys.stdin.isatty():\n"
        "        return False\n"
        "    if os.name != 'nt':\n"
        "        try:\n"
        "            return stat.S_ISFIFO(os.fstat(0).st_mode)\n"
        "        except OSError:\n"
        "            return False\n"
        "    return True\n"
        "\n"
        "if not _is_pipe():\n"
        "    sys.stderr.write('prepush: hook expects git pre-push stdin pipe\\n')\n"
        "    sys.exit(2)\n"
        "payload = sys.stdin.buffer.read()\n"
        "hook_dir = os.path.dirname(os.path.abspath(__file__))\n"
        "local_hook = os.path.join(hook_dir, 'pre-push.local')\n"
        "p1 = subprocess.run([local_hook, *sys.argv[1:]], input=payload)\n"
        "if p1.returncode != 0:\n"
        "    sys.exit(1)\n"
        "exe = shutil.which('robot')\n"
        "if exe:\n"
        "    cmd = [exe]\n"
        "else:\n"
        "    cmd = None\n"
        "    for rel in ('talos/tools/robot.py', 'tools/robot.py'):\n"
        "        p = os.path.abspath(rel)\n"
        "        if os.path.isfile(p):\n"
        "            cmd = [sys.executable, p]\n"
        "            break\n"
        "    if cmd is None:\n"
        "        sys.stderr.write('prepush: robot CLI not found on PATH; run `python talos/tools/setup.py`\\n')\n"
        "        sys.exit(2)\n"
        "p2 = subprocess.run(cmd + ['prepush', '--hook', *sys.argv[1:]], input=payload)\n"
        "sys.exit(1 if p2.returncode != 0 else 0)\n"
    )


def _old_sh_hook_bodies(prefix: str) -> Tuple[str, ...]:
    return (
        f"#!/bin/sh\n# Written by {prefix}prepush.sh --install.\nexec bash ./{prefix}prepush.sh\n",
        f"#!/bin/sh\n# Written by {prefix}prepush.sh --install.\nexec bash \"./{prefix}prepush.sh\" --hook \"$@\"\n",
    )


def _write_hook_atomic(dest: str, content: str) -> None:
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    tmp = f"{dest}.tmp.{os.getpid()}"
    try:
        with open(tmp, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(content)
        if os.name != "nt":
            os.chmod(tmp, 0o755)
        os.replace(tmp, dest)
    except OSError:
        try:
            if os.path.exists(tmp):
                os.remove(tmp)
        except OSError:
            pass
        raise


def _install_hook(repo_root: str) -> int:
    hooks_dir = _git_stdout(repo_root, "rev-parse", "--path-format=absolute", "--git-path", "hooks")
    prefix = _git_stdout(repo_root, "rev-parse", "--show-prefix")
    if hooks_dir is None or prefix is None:
        sys.stderr.write("prepush: not inside a git work tree\n")
        return 2
    hook = os.path.join(hooks_dir, "pre-push")
    local_hook = os.path.join(hooks_dir, "pre-push.local")
    body = _hook_body()
    chained = _chained_hook_body()
    old_bodies = _old_sh_hook_bodies(prefix)

    for path, label in ((hook, "overwrite"), (local_hook, "use")):
        if os.path.islink(path):
            sys.stderr.write(f"prepush: {path} is a symlink; refusing to {label} it\n")
            return 2
        if os.path.exists(path) and not os.path.isfile(path):
            sys.stderr.write(f"prepush: {path} is not a regular file; refusing to {label} it\n")
            return 2

    if not os.path.exists(hook):
        if os.path.exists(local_hook):
            sys.stderr.write(
                f"prepush: {local_hook} exists without a chained {hook}; "
                "move or remove it before re-running --install\n"
            )
            return 2
        _write_hook_atomic(hook, body)
        sys.stdout.write(f"prepush: installed {hook}\n")
        return 0

    try:
        with open(hook, encoding="utf-8") as fh:
            existing = fh.read()
    except OSError:
        existing = ""

    if existing == body or existing in old_bodies:
        if os.path.exists(local_hook):
            sys.stderr.write(
                f"prepush: {local_hook} exists without a chained {hook}; "
                "move or remove it before re-running --install\n"
            )
            return 2
        _write_hook_atomic(hook, body)
        sys.stdout.write(f"prepush: installed {hook}\n")
        return 0

    if existing == chained:
        if not os.path.isfile(local_hook) or (os.name != "nt" and not os.access(local_hook, os.X_OK)):
            sys.stderr.write(
                f"prepush: {hook} chains {local_hook}, which is missing or not executable; "
                "fix or remove it before re-running --install\n"
            )
            return 2
        _write_hook_atomic(hook, chained)
        sys.stdout.write(f"prepush: installed {hook} (chaining {local_hook})\n")
        return 0

    if os.name != "nt" and not os.access(hook, os.X_OK):
        sys.stderr.write(
            f'prepush: {hook} exists and is not executable; remove or `chmod +x "{hook}"` '
            "before re-running --install\n"
        )
        return 2

    for line in existing.splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            continue
        if ("prepush.sh" in stripped or "robot prepush" in stripped) and "--hook" not in stripped:
            sys.stderr.write(
                f"prepush: {hook} already invokes prepush without --hook; "
                f"remove that line from {hook} before re-running `robot prepush --install`\n"
            )
            return 2

    if os.path.exists(local_hook):
        sys.stderr.write(f"prepush: {local_hook} already exists; refusing to overwrite it\n")
        return 2

    shutil.copy2(hook, local_hook)
    try:
        _write_hook_atomic(hook, chained)
    except OSError:
        try:
            os.remove(local_hook)
        except OSError:
            pass
        raise
    sys.stdout.write(
        f'prepush: moved existing {hook} to {local_hook} and installed chained {hook} '
        f'(undo: mv "{local_hook}" "{hook}")\n'
    )
    return 0


def _stdin_is_pipe() -> bool:
    if sys.stdin.isatty():
        return False
    if os.name != "nt":
        try:
            return stat.S_ISFIFO(os.fstat(0).st_mode)
        except OSError:
            return False
    return True


def _run_check_commissioning(repo_root: str, check_args: List[str]) -> int:
    script = _find_check_commissioning_script(repo_root)
    if script:
        python = _lint.select_python_311_or_newer()
        env = dict(os.environ)
        env.pop("BUILD_WORKSPACE_DIRECTORY", None)
        env.pop("BUILD_WORKING_DIRECTORY", None)
        proc = subprocess.run([python, script, *check_args], cwd=repo_root, env=env, check=False)
        return proc.returncode
    proc = subprocess.run(
        [
            "bazel",
            "run",
            "--ui_event_filters=-info",
            "--noshow_progress",
            "@talos//tools:check_commissioning",
            "--",
            *check_args,
        ],
        cwd=repo_root,
        check=False,
    )
    return proc.returncode


def _check_stale_manual_invocation(repo_root: str) -> Optional[str]:
    hooks_dir = _git_stdout(repo_root, "rev-parse", "--path-format=absolute", "--git-path", "hooks")
    prefix = _git_stdout(repo_root, "rev-parse", "--show-prefix")
    if hooks_dir and prefix is not None:
        hook = os.path.join(hooks_dir, "pre-push")
        if os.path.isfile(hook) and not os.path.islink(hook):
            try:
                with open(hook, encoding="utf-8") as fh:
                    content = fh.read()
            except OSError:
                content = ""
            stale = f"#!/bin/sh\n# Written by {prefix}prepush.sh --install.\nexec bash ./{prefix}prepush.sh\n"
            if content == stale:
                return (
                    f"prepush: {hook} is an older hook that checks HEAD instead of pushed refs; "
                    "re-run `robot prepush --install`"
                )
    if not sys.stdin.isatty():
        first_line = ""
        try:
            if os.name != "nt":
                ready, _, _ = select.select([sys.stdin], [], [], 0.2)
                if ready:
                    first_line = sys.stdin.readline().strip()
        except (OSError, ValueError):
            first_line = ""
        if first_line and _PREPUSH_STDIN_RE.match(first_line):
            return "prepush: called as a hook without --hook; re-run `robot prepush --install`"
    return None


def cmd_prepush(args: argparse.Namespace, repo_dir: str) -> int:
    try:
        root = _resolve_repo_root(args, repo_dir)
    except ValueError as exc:
        sys.stderr.write(f"{exc}\n")
        return 2

    install = bool(getattr(args, "install", False))
    hook = bool(getattr(args, "hook", False))
    hook_args: List[str] = list(getattr(args, "hook_args", None) or [])

    if install and hook:
        sys.stderr.write("usage: robot prepush [--install | --hook [REMOTE [URL]]]\n")
        return 2

    if install:
        if hook_args:
            sys.stderr.write("usage: robot prepush [--install]\n")
            return 2
        try:
            return _install_hook(root)
        except OSError as exc:
            sys.stderr.write(f"prepush: failed to install hook: {exc}\n")
            return 2

    if hook:
        if len(hook_args) > 2:
            sys.stderr.write("usage: robot prepush [--install | --hook [REMOTE [URL]]]\n")
            return 2
        if not _stdin_is_pipe():
            sys.stderr.write(
                "prepush: --hook is for git's pre-push hook; run 'robot prepush' to check by hand; "
                "a client that runs hooks without stdin cannot be checked\n"
            )
            return 2
        check_args = ["--pre-push"]
        if hook_args and hook_args[0]:
            check_args.append(f"--remote={hook_args[0]}")
        return _run_check_commissioning(root, check_args)

    if hook_args:
        sys.stderr.write("usage: robot prepush [--install]\n")
        return 2

    stale_err = _check_stale_manual_invocation(root)
    if stale_err:
        sys.stderr.write(stale_err + "\n")
        return 2

    base = getattr(args, "base", None) or "origin/main"
    return _run_check_commissioning(root, ["--base", base])
