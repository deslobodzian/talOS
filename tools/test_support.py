"""Scaffolding the tools/ Python tests share: file trees, scratch git
repositories, PATH stubs and CLI runs.

Standard library only, Python 3.9+. Every helper that makes a directory owns a
`tempfile.TemporaryDirectory` and removes it on `close()` (or on leaving its
`with` block), so a test pairs each with `self.addCleanup(x.close)` or a
`with` statement.
"""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from typing import Iterable, Mapping, Optional, Sequence, Union

StrPath = Union[str, os.PathLike]

EXECUTABLE_MODE = 0o755
DEFAULT_TIMEOUT_S = 30
SCRATCH_GIT_BRANCH = "main"
SCRATCH_GIT_NAME = "t"
SCRATCH_GIT_EMAIL = "t@example.com"


def write_tree(root: StrPath, files: Mapping[str, str], *,
               executable: Iterable[str] = ()) -> Path:
    """Writes each `files` entry (a `/`-separated path relative to `root`)
    as UTF-8 text, creating parent directories, and marks the `executable`
    ones 0o755. Returns `root` as a Path.

    A path that is absolute or climbs out of `root`, or an `executable`
    entry `files` does not hold, raises ValueError before anything is
    written.
    """
    root = Path(root)
    executable = set(executable)
    missing = executable.difference(files)
    if missing:
        raise ValueError(f"executable paths not in files: {sorted(missing)}")
    for rel in files:
        parts = Path(rel).parts
        if not parts or Path(rel).is_absolute() or ".." in parts:
            raise ValueError(f"path escapes the tree root: {rel!r}")
    for rel, text in files.items():
        path = root / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
        if rel in executable:
            path.chmod(EXECUTABLE_MODE)
    return root


def run_cli(cmd: Sequence[StrPath], *, cwd: Optional[StrPath] = None,
            env: Optional[Mapping[str, str]] = None,
            input: Optional[str] = None,
            timeout: float = DEFAULT_TIMEOUT_S
            ) -> "subprocess.CompletedProcess[str]":
    """Runs `cmd` to completion with text stdout and stderr captured.

    The exit status is the caller's to assert (no `check`), so a failing
    run's output reaches the assertion message; `timeout` bounds a hung
    command, raising subprocess.TimeoutExpired.
    """
    return subprocess.run([os.fspath(arg) for arg in cmd], cwd=cwd, env=env,
                          input=input, capture_output=True, text=True,
                          timeout=timeout, check=False)


class _ScratchDir:
    """A private temporary directory removed on close()."""

    def __init__(self, prefix: str) -> None:
        self._tmp = tempfile.TemporaryDirectory(prefix=prefix)
        # Resolved, as macOS's /var -> /private/var link would otherwise
        # make paths a tool prints differ from the ones the test built.
        self.root = Path(os.path.realpath(self._tmp.name))

    def close(self) -> None:
        self._tmp.cleanup()

    def __enter__(self):
        return self

    def __exit__(self, *exc_info) -> None:
        self.close()


def _isolated_git_env(home: Path) -> dict:
    """The environment with no inherited GIT_* variable (a hook's GIT_DIR
    would redirect every command) and no global or system configuration."""
    env = {key: value for key, value in os.environ.items()
           if not key.startswith("GIT_")}
    env.update(HOME=str(home), GIT_CONFIG_GLOBAL=os.devnull,
               GIT_CONFIG_NOSYSTEM="1")
    return env


class ScratchGitRepo(_ScratchDir):
    """A git repository in a temporary directory, on branch `main`, with a
    local identity and no hooks, isolated from the host's git configuration.

    `path` is the work tree; `env` is the isolated environment its commands
    run under, for a test to pass to the tool it runs there. `files`, when
    given, is written and committed as "initial".
    """

    def __init__(self, files: Optional[Mapping[str, str]] = None, *,
                 executable: Iterable[str] = ()) -> None:
        self._layout()
        try:
            template = self.root / "template"  # Empty: no sample hooks.
            template.mkdir()
            self._run("-c", f"init.defaultBranch={SCRATCH_GIT_BRANCH}", "init",
                      "-q", f"--template={template}", str(self.path),
                      cwd=self.root)
            self.git("config", "user.name", SCRATCH_GIT_NAME)
            self.git("config", "user.email", SCRATCH_GIT_EMAIL)
            self.git("config", "commit.gpgsign", "false")
            if files is not None:
                self.commit("initial", files, executable=executable)
        except BaseException:
            self.close()
            raise

    def _layout(self) -> None:
        super().__init__(prefix="scratch_git_")
        self.path = self.root / "repo"
        home = self.root / "home"
        home.mkdir()
        self.env = _isolated_git_env(home)

    def _run(self, *args: str, cwd: Path, check: bool = True) -> str:
        proc = subprocess.run(["git", *args], cwd=cwd, env=self.env,
                              capture_output=True, text=True,
                              timeout=DEFAULT_TIMEOUT_S, check=False)
        if check and proc.returncode != 0:
            raise AssertionError(
                f"git {' '.join(args)} exited {proc.returncode}:\n"
                f"{proc.stdout}{proc.stderr}")
        return proc.stdout

    def git(self, *args: str, check: bool = True) -> str:
        """Runs `git *args` in the work tree and returns its stdout; a
        nonzero exit raises AssertionError with git's output unless
        `check` is False."""
        return self._run(*args, cwd=self.path, check=check)

    def write_tree(self, files: Mapping[str, str], *,
                   executable: Iterable[str] = ()) -> Path:
        """write_tree() into the work tree, staging nothing."""
        return write_tree(self.path, files, executable=executable)

    def commit(self, message: str, files: Optional[Mapping[str, str]] = None,
               *, executable: Iterable[str] = ()) -> str:
        """Writes `files` (if any), stages every change and commits it;
        returns the new HEAD's full object id."""
        if files is not None:
            self.write_tree(files, executable=executable)
        self.git("add", "-A")
        self.git("commit", "-q", "-m", message)
        return self.git("rev-parse", "HEAD").strip()

    def copy(self) -> "ScratchGitRepo":
        """An independent repository in its own temporary directory holding
        this one's history, index and work tree: cheaper than replaying
        commits when every test of a class starts from one fixture."""
        clone = ScratchGitRepo.__new__(ScratchGitRepo)
        clone._layout()
        try:
            shutil.copytree(self.path, clone.path, symlinks=True)
        except BaseException:
            clone.close()
            raise
        return clone


class FakeBinDir(_ScratchDir):
    """A temporary directory of executable stubs to put first on PATH.

    `add()` writes a stub; `env()` is an environment whose PATH finds the
    stubs before any real command of the same name.
    """

    def __init__(self) -> None:
        super().__init__(prefix="fake_bin_")
        self.path = self.root

    def add(self, name: str, body: str) -> Path:
        """Writes the executable stub `name`. A `body` starting with `#!`
        is written as is; any other is a /bin/sh script body."""
        if not name or os.sep in name or name in (".", ".."):
            raise ValueError(f"stub name is not a plain file name: {name!r}")
        script = body if body.startswith("#!") else "#!/bin/sh\n" + body
        return write_tree(self.path, {name: script}, executable=[name]) / name

    def env(self, base: Optional[Mapping[str, str]] = None,
            **overrides: str) -> dict:
        """A copy of `base` (default os.environ) with the stubs first on
        PATH, then `overrides` applied."""
        env = dict(os.environ if base is None else base)
        inherited = env.get("PATH")
        env["PATH"] = (str(self.path) if not inherited
                       else str(self.path) + os.pathsep + inherited)
        env.update(overrides)
        return env
