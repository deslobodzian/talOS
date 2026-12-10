"""Classifies a `bazel query --keep_going` exit 3 for the tools that query.

`tools/check_layers.py` and `tools/slow_tests.py` run `bazel query
--keep_going`, which exits 3 when some package cannot load; some external
packages cannot load on every host (opencv's Android branch;
docs/DEVELOPMENT.md §5). Each accepts an exit 3 only when
`exit_3_is_external_only` says every error came from an external `@`
repository.

The scripts import it as `tools.bazel_query` under Bazel and as
`bazel_query` when run as `python3 tools/<script>.py`.
"""

import os
import re

_ANSI_ESCAPE_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|\r")
_BAZEL_ERROR_LINE_RE = re.compile(r"^ERROR:\s*(.+)$")
_BAZEL_FATAL_RE = re.compile(r"^FATAL:")
_BAZEL_TRANSITIVE_SUMMARY_RE = re.compile(
    r"^Evaluation of query .* failed: errors were encountered while computing "
    r"transitive closure$")
_BAZEL_MAIN_REPO_PKG_RE = re.compile(
    r"^(?:error loading package|no such package|Skipping)\s+"
    r"'@@?(?:talos(?:[+~][^'/]*)?|_main)?//")
_BAZEL_WORKSPACE_REF_RE = re.compile(
    r"referenced by '(?:@@?(?:talos(?:[+~][^'/]*)?|_main)?)?//")
_BAZEL_EXTERNAL_PATH_RE = re.compile(
    r"^(?:[A-Za-z]:[/\\]|/)[^\s:]*[/\\]external[/\\][^/\\:]+[/\\]")
_BAZEL_EXTERNAL_TALOS_PATH_RE = re.compile(
    r"[/\\]external[/\\]talos(?:[+~][^/\\:]*)?[/\\]")
_BAZEL_EXTERNAL_PKG_RE = re.compile(
    r"^(?:error loading package|no such package|Skipping) '@@?[^'/@]+//")
_BAZEL_DOTDOT_RE = re.compile(r"(?:^|[/\\])\.\.(?:[/\\]|$)")
_BAZEL_ERROR_PATH_PREFIX_RE = re.compile(r"^(?:[A-Za-z]:)?[^:]*")


def exit_3_is_external_only(stderr, cwd=None, protected_repos=()):
    """True only when every ERROR line in `stderr` from a `bazel query` exit 3
    belongs to an external `@` repository (plus Bazel's transitive-closure
    summary line).

    Fails closed (returns False) on:
    - empty stderr or stderr with no recognized external-repository error,
    - `FATAL:` lines anywhere in stderr,
    - main-repo apparent/canonical labels (`@talos//`, `@@talos+//`,
      `@@_main//`, `@_main//`, `@@//`, `@//`) or any `protected_repos`,
    - workspace/protected `referenced by` clauses on any line (including
      multiline error continuations),
    - errors under `cwd` (or `os.getcwd()` when `cwd` is None),
    - `/external/talos+/` or `/external/<protected>/` paths,
    - `..` path traversal inside `/external/` paths, or any unknown error.
    """
    base_dir = os.getcwd() if cwd is None else cwd
    workspace_prefixes = {
        os.path.realpath(base_dir) + os.sep,
        os.path.abspath(base_dir) + os.sep,
    }
    protected_pkg_res = []
    protected_ref_res = []
    protected_path_res = []
    for repo in protected_repos:
        if not repo:
            continue
        esc = re.escape(repo)
        protected_pkg_res.append(re.compile(
            rf"^(?:error loading package|no such package|Skipping)\s+"
            rf"'@@?{esc}//"))
        protected_ref_res.append(re.compile(
            rf"referenced by '@@?{esc}//"))
        protected_path_res.append(re.compile(
            rf"[/\\]external[/\\]{esc}[/\\]"))

    saw_external = False
    saw_any_error = False
    for raw_line in stderr.splitlines():
        line = _ANSI_ESCAPE_RE.sub("", raw_line).strip()
        if not line:
            continue
        if _BAZEL_FATAL_RE.match(line):
            return False
        if _BAZEL_WORKSPACE_REF_RE.search(line):
            return False
        if any(rx.search(line) for rx in protected_ref_res):
            return False
        m = _BAZEL_ERROR_LINE_RE.match(line)
        if not m:
            continue
        saw_any_error = True
        body = m.group(1)
        if _BAZEL_TRANSITIVE_SUMMARY_RE.match(body):
            continue
        if any(body.startswith(p) for p in workspace_prefixes):
            return False
        if _BAZEL_MAIN_REPO_PKG_RE.match(body):
            return False
        if any(rx.match(body) for rx in protected_pkg_res):
            return False
        path_part = _BAZEL_ERROR_PATH_PREFIX_RE.match(body).group(0)
        if _BAZEL_EXTERNAL_TALOS_PATH_RE.search(path_part):
            return False
        if any(rx.search(path_part) for rx in protected_path_res):
            return False
        if ("external/" in path_part or "external\\" in path_part) and (
                _BAZEL_DOTDOT_RE.search(path_part)):
            return False
        if (_BAZEL_EXTERNAL_PATH_RE.match(body) or
                _BAZEL_EXTERNAL_PKG_RE.match(body)):
            saw_external = True
            continue
        return False
    return saw_any_error and saw_external
