"""Shared stdlib-only git workspace, tracked-file, and merge-base helpers.

Provides fail-closed git subprocess execution (`git`), repository root and
Bazel/CLI `--root` discovery (`repo_root`, `resolve_cli_root`), submodule-safe
tracked-file enumeration (`tracked_files`), and shrink-only baseline ratchet
helpers (`base_blob_from_git`, `rename_map_from_git`) enforcing revision
flag-injection guards, regular-file mode checks (`100644`/`100755`), and
`--root` subdirectory prefix stripping.

Imported as `tools.git_workspace` under Bazel and as `git_workspace` when a
script is invoked directly as `python3 tools/<script>.py`.
"""

import os
import subprocess

REGULAR_FILE_MODES = frozenset({"100644", "100755"})
GITLINK_MODE = b"160000"


class GitError(RuntimeError):
    """Raised when a git query or workspace verification fails closed."""


def _decode_text(data):
    if isinstance(data, bytes):
        return data.decode("utf-8", errors="replace")
    return data


def git(root, *args, stdin_bytes=None, binary=False, error_cls=GitError,
        error_prefix=""):
    """Runs `git <args>` in `root`, raising `error_cls` on OSError or nonzero
    exit. Handles mocked `subprocess.CompletedProcess` with str or bytes."""
    try:
        proc = subprocess.run(
            ["git", *args], cwd=root, input=stdin_bytes, capture_output=True)
    except OSError as exc:
        raise error_cls(f"{error_prefix}git: {exc}") from exc
    if proc.returncode:
        err = _decode_text(proc.stderr).strip()
        raise error_cls(f"{error_prefix}git {' '.join(args)}: {err}")
    if binary:
        if isinstance(proc.stdout, bytes):
            return proc.stdout
        return proc.stdout.encode("utf-8")
    return _decode_text(proc.stdout)


def repo_root(root=None, *, verify_toplevel=False, error_cls=GitError,
              error_prefix=""):
    """Returns `git rev-parse --show-toplevel` for `root` (default cwd).

    When `verify_toplevel` is True, fails closed unless `root` itself is the
    top of the git work tree.
    """
    raw = git(root, "rev-parse", "--show-toplevel", binary=True,
              error_cls=error_cls, error_prefix=error_prefix).strip()
    top = os.fsdecode(raw)
    if verify_toplevel:
        target = os.getcwd() if root is None else root
        if os.path.realpath(top) != os.path.realpath(target):
            raise error_cls(
                f"{error_prefix}{target} is not the top of a git work tree")
    return top


def resolve_cli_root(root_arg, *, fallback_to_toplevel=False,
                     require_dir=True, error_cls=GitError):
    """Resolves a CLI `--root` argument with Bazel `BUILD_WORKSPACE_DIRECTORY`
    and `BUILD_WORKING_DIRECTORY` awareness."""
    workspace = os.environ.get("BUILD_WORKSPACE_DIRECTORY") or None
    working = os.environ.get("BUILD_WORKING_DIRECTORY") or None
    if root_arg is None:
        if fallback_to_toplevel:
            return repo_root(workspace or os.getcwd(), error_cls=error_cls)
        return workspace
    if os.path.isabs(root_arg):
        root = root_arg
    else:
        root = os.path.join(working, root_arg) if working else root_arg
    if require_dir and not os.path.isdir(root):
        raise error_cls(f"--root is not a directory: {root}")
    return root


def tracked_files(root=None, *, exclude_submodules=True,
                  recurse_submodules=False, fail_on_empty=False,
                  error_cls=GitError):
    """Returns tracked POSIX paths under `root`.

    By default (`exclude_submodules=True`) runs `git ls-files -s -z` and omits
    `160000` gitlink submodule entries. When `recurse_submodules=True`, runs
    `git ls-files --recurse-submodules -z` to include files inside initialized
    submodules. When `fail_on_empty=True`, raises `error_cls` if empty.
    """
    if recurse_submodules:
        raw = git(root, "ls-files", "--recurse-submodules", "-z",
                  binary=True, error_cls=error_cls)
        files = [os.fsdecode(p) for p in raw.split(b"\0") if p]
    elif exclude_submodules:
        raw = git(root, "ls-files", "-s", "-z",
                  binary=True, error_cls=error_cls)
        files = []
        seen = set()
        for entry in raw.split(b"\0"):
            if not entry:
                continue
            meta, sep, raw_path = entry.partition(b"\t")
            if not sep or not raw_path:
                continue
            parts = meta.split()
            if not parts or parts[0] == GITLINK_MODE:
                continue
            path = os.fsdecode(raw_path)
            if path not in seen:
                seen.add(path)
                files.append(path)
    else:
        raw = git(root, "ls-files", "-z", binary=True, error_cls=error_cls)
        files = [os.fsdecode(p) for p in raw.split(b"\0") if p]
    if fail_on_empty and not files:
        raise error_cls("git ls-files returned no tracked files (fail closed)")
    return files


def strip_repo_prefix(path, prefix):
    """Strips a repository-relative subdirectory `prefix` from `path`, or
    returns None if `path` lies outside `prefix`."""
    if not prefix:
        return path
    return path[len(prefix) + 1:] if path.startswith(prefix + "/") else None


def repo_root_and_prefix(root=None, *, error_cls=GitError, error_prefix=""):
    """Returns `(real_toplevel, posix_prefix)` verifying `root` lies inside
    its git work tree."""
    toplevel = os.path.realpath(
        repo_root(root, error_cls=error_cls, error_prefix=error_prefix))
    target = os.path.realpath(os.getcwd() if root is None else root)
    rel_root = os.path.relpath(target, toplevel).replace(os.sep, "/")
    prefix = "" if rel_root == "." else rel_root
    if prefix == ".." or prefix.startswith("../"):
        raise error_cls(f"{error_prefix}--root is outside git worktree: {root}")
    return toplevel, prefix


def merge_base(root, base_rev, *, error_cls=GitError, error_prefix=""):
    """Resolves `git merge-base <base_rev> HEAD`, rejecting flag-like revs."""
    if not base_rev or not isinstance(base_rev, str) or base_rev.startswith("-"):
        raise error_cls(f"--base {base_rev!r}: invalid revision")
    return git(root, "merge-base", base_rev, "HEAD",
               error_cls=error_cls, error_prefix=error_prefix).strip()


def rename_map_from_git(toplevel, rev, *, prefix="", error_cls=GitError,
                        error_prefix=""):
    """Returns `{new_path: old_path}` for git-detected renames from `rev` to
    the working tree, with optional `--root` subdirectory `prefix` stripped."""
    raw = git(toplevel, "diff", "-M", "--name-status", "-z", rev, "--",
              binary=True, error_cls=error_cls, error_prefix=error_prefix)
    fields = [os.fsdecode(part) for part in raw.split(b"\0")]
    renames, idx = {}, 0
    while idx < len(fields) and fields[idx]:
        if fields[idx][:1] in ("R", "C"):
            if fields[idx][0] == "R":
                old_p = strip_repo_prefix(fields[idx + 1], prefix)
                new_p = strip_repo_prefix(fields[idx + 2], prefix)
                if old_p is not None and new_p is not None:
                    renames[new_p] = old_p
            idx += 3
        else:
            idx += 2
    return renames


def base_blob_from_git(root, base_rev, relpath, *, error_cls=GitError):
    """Loads `(merge_base_rev, blob_text_or_None, rename_map)` for `relpath`
    at `merge-base(base_rev, HEAD)`.

    Guards against revision option injection (`base_rev.startswith("-")`),
    verifies `root` and `relpath` stay inside the git work tree, strips any
    `--root` subdirectory prefix from rename paths, and rejects non-regular
    blobs (such as `120000` symlinks or `160000` gitlinks).
    """
    if not base_rev or not isinstance(base_rev, str) or base_rev.startswith("-"):
        raise error_cls(f"--base {base_rev!r}: invalid revision")
    err_prefix = f"--base {base_rev}: "
    toplevel, prefix = repo_root_and_prefix(
        root, error_cls=error_cls, error_prefix=err_prefix)
    if os.path.isabs(relpath):
        norm_abs = os.path.join(
            os.path.realpath(os.path.dirname(relpath)),
            os.path.basename(relpath),
        )
        git_relpath = os.path.relpath(norm_abs, toplevel).replace(os.sep, "/")
        if git_relpath == ".." or git_relpath.startswith("../"):
            raise error_cls(
                f"--base {base_rev}: baseline `{relpath}` is outside git repo "
                f"`{toplevel}`")
    else:
        rel_posix = relpath.replace(os.sep, "/")
        git_relpath = f"{prefix}/{rel_posix}" if prefix else rel_posix

    rev = merge_base(
        toplevel, base_rev, error_cls=error_cls, error_prefix=err_prefix)
    renames = rename_map_from_git(
        toplevel, rev, prefix=prefix, error_cls=error_cls,
        error_prefix=err_prefix)
    ls = git(toplevel, "ls-tree", rev, "--", git_relpath,
             error_cls=error_cls, error_prefix=err_prefix).strip()
    if not ls:
        return rev, None, renames
    parts = ls.split(None, 3)
    if (len(parts) < 3 or parts[1] != "blob" or
            parts[0] not in REGULAR_FILE_MODES):
        raise error_cls(
            f"--base {base_rev}: {git_relpath} at {rev} is not a regular file")
    text = git(toplevel, "show", f"{rev}:{git_relpath}",
               error_cls=error_cls, error_prefix=err_prefix)
    return rev, text, renames
