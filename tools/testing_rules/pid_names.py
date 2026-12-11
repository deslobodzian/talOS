"""PID-derived shared-name lint (docs/TESTING.md §6.4).

Direct check refusing PID API calls in `TALOS_SHM_NAMESPACE` or `/tmp` or
`/dev/shm` paths outside `TEST_TMPDIR`-guarded helpers/files across Python,
C-family, and shell test sources.
"""

import ast
import re

from .common import (
    SHELL_SUFFIXES,
    _call_name,
    _is_test_source,
    _test_build_files,
    strip_cpp,
)
from .pid_ports import (
    _C_PID_RE,
    _PID_HINT_RE,
    _py_pid_info,
    _shell_code_lines,
    _strip_c_preproc,
)

_NAMESPACE_VAR = "TALOS_SHM_NAMESPACE"
_SHARED_DIR_RE = re.compile(r"^/(?:tmp|dev/shm)(?:/|$)")
_C_SHARED_DIR_RE = re.compile(r'"/(?:tmp|dev/shm)(?:/|")')
_C_DECL_RE = re.compile(r"\b([A-Za-z_]\w*)\s*(?:\[[^\]\n]*\]\s*)?=(?!=)")
_PY_PATH_BUILDERS = frozenset({"join", "Path", "PurePath", "PosixPath"})
_SH_PID_RE = re.compile(r"\$\$|\$\{\$\}|\$\{?(?:BASHPID|PPID)\b")
_SH_SHARED_RE = re.compile(
    r"(?:^|[\s\"'=])/(?:tmp|dev/shm)/\S*(?:\$\$|\$\{\$\}|\$\{?(?:BASHPID|PPID)\b)")


def _py_pid_name_lines(tree):
    """Line numbers of Python code putting a PID in `TALOS_SHM_NAMESPACE` or a
    `/tmp` or `/dev/shm` path outside a function naming `TEST_TMPDIR`."""
    parents, pid_vars, is_call, _ = _py_pid_info(tree)
    tainted, shared_dirs, ns_keys = set(pid_vars), set(), set()

    carries = lambda n: any(
        is_call(x) or (isinstance(x, ast.Name) and x.id in tainted)
        for x in ast.walk(n))
    is_ns_key = lambda n: (
        (isinstance(n, ast.Constant) and n.value == _NAMESPACE_VAR) or
        (isinstance(n, ast.Name) and n.id in ns_keys))

    def in_shared_dir(node):
        while isinstance(node, ast.BinOp):
            node = node.left
        if isinstance(node, ast.JoinedStr) and node.values:
            node = node.values[0]
            if isinstance(node, ast.FormattedValue):
                node = node.value
        if isinstance(node, ast.Constant):
            return isinstance(node.value, str) and bool(_SHARED_DIR_RE.match(node.value))
        if isinstance(node, ast.Call):
            return (_call_name(node.func) in _PY_PATH_BUILDERS and
                    bool(node.args) and in_shared_dir(node.args[0]))
        return isinstance(node, ast.Name) and node.id in shared_dirs and node.id not in tainted

    assigns = [n for n in ast.walk(tree)
               if isinstance(n, (ast.Assign, ast.AnnAssign)) and n.value]
    for _ in range(2):
        for node in assigns:
            for t in (node.targets if isinstance(node, ast.Assign) else [node.target]):
                if isinstance(t, ast.Name):
                    if carries(node.value):
                        tainted.add(t.id)
                    if in_shared_dir(node.value):
                        shared_dirs.add(t.id)
                    if is_ns_key(node.value):
                        ns_keys.add(t.id)

    def guarded(node):
        scope = node
        while scope in parents and not isinstance(
                scope, (ast.FunctionDef, ast.AsyncFunctionDef)):
            scope = parents[scope]
        return any(isinstance(n, ast.Constant) and n.value == "TEST_TMPDIR"
                   for n in ast.walk(scope))

    hits = set()
    for node in ast.walk(tree):
        matched = (
            (isinstance(node, (ast.Assign, ast.AnnAssign)) and node.value and
             any(isinstance(t, ast.Subscript) and is_ns_key(t.slice)
                 for t in (node.targets if isinstance(node, ast.Assign) else [node.target]))
             and carries(node.value))
            or (isinstance(node, ast.Dict) and any(
                k is not None and is_ns_key(k) and carries(v)
                for k, v in zip(node.keys, node.values)))
            or (isinstance(node, ast.Call) and (
                any(k.arg == _NAMESPACE_VAR and carries(k.value) for k in node.keywords)
                or (any(is_ns_key(a) for a in node.args) and
                    any(carries(a) for a in node.args if not is_ns_key(a)))
                or (in_shared_dir(node) and carries(node))))
            or (isinstance(node, (ast.JoinedStr, ast.BinOp)) and
                in_shared_dir(node) and carries(node))
        )
        if matched and not guarded(node):
            hits.add(node.lineno)
    return hits


def _c_in_test_tmpdir_block(code, pos):
    """True when `pos` sits inside an enclosing `{ ... }` block mentioning `"TEST_TMPDIR"`."""
    k = pos
    for _ in range(4):
        depth = 0
        while k > 0:
            k -= 1
            depth += (1 if code[k] == "}" else -1 if code[k] == "{" else 0)
            if depth < 0:
                break
        else:
            return False
        depth, end = 0, len(code)
        for j in range(k, len(code)):
            depth += (1 if code[j] == "{" else -1 if code[j] == "}" else 0)
            if depth == 0:
                end = j
                break
        if '"TEST_TMPDIR"' in code[k:end]:
            return True
    return False


def _c_pid_name_lines(path, text):
    """Line numbers of C-family statements combining a PID with
    `TALOS_SHM_NAMESPACE` or `/tmp` or `/dev/shm`, outside `TEST_TMPDIR`."""
    code = _strip_c_preproc(path, strip_cpp(text))
    stmts = [(m.start(), m.end()) for m in re.finditer(r"[^;{}]+", code)]
    tainted, shared = set(), set()
    pat_of = lambda ns: (
        re.compile(r"(?<![\w.])\b(?:" + "|".join(re.escape(n) for n in sorted(ns)) + r")\b")
        if ns else None)
    has_shared = lambda part, s_re: bool(
        f'"{_NAMESPACE_VAR}"' in part or _C_SHARED_DIR_RE.search(part) or
        (s_re and any(x.group(0) not in tainted for x in s_re.finditer(part))))

    for _ in range(2):
        t_re, s_re = pat_of(tainted), pat_of(shared)
        for a, b in stmts:
            if (m := _C_DECL_RE.search(code[a:b])):
                rhs = code[a + m.end():b]
                if _C_PID_RE.search(rhs) or (t_re and t_re.search(rhs)):
                    tainted.add(m.group(1))
                if has_shared(rhs, s_re):
                    shared.add(m.group(1))

    t_re, s_re = pat_of(tainted), pat_of(shared)
    hits = set()
    for a, b in stmts:
        part = code[a:b]
        if ((_C_PID_RE.search(part) or (t_re and t_re.search(part)))
                and has_shared(part, s_re) and not _c_in_test_tmpdir_block(code, a)):
            hits.add(code.count("\n", 0, a + len(part) - len(part.lstrip())) + 1)
    return hits


def _shell_pid_name_lines(text):
    if "TEST_TMPDIR" in text:
        return set()
    return {lineno for lineno, line in _shell_code_lines(text)
            if (_NAMESPACE_VAR + "=" in line and _SH_PID_RE.search(line)) or
            _SH_SHARED_RE.search(line)}


def check_pid_names(files, read, test_build_files=None):
    """docs/TESTING.md §6.4: a test names nothing outside `TEST_TMPDIR` after
    its process id (not `TALOS_SHM_NAMESPACE`, `/tmp`, or `/dev/shm`)."""
    problems = []
    if test_build_files is None:
        test_build_files = _test_build_files(files, read)
    for path in sorted(files):
        if not _is_test_source(path, test_build_files):
            continue
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError):
            continue
        if not _PID_HINT_RE.search(text):
            continue
        if path.endswith(".py"):
            try:
                hits = _py_pid_name_lines(ast.parse(text, filename=path))
            except (SyntaxError, ValueError):
                continue
        else:
            hits = (_shell_pid_name_lines(text) if path.endswith(SHELL_SUFFIXES)
                    else _c_pid_name_lines(path, text))
        for lineno in sorted(hits):
            problems.append(
                f"{path}:{lineno}: names a TALOS_SHM_NAMESPACE or a /tmp or "
                "/dev/shm path after the process id, which repeats across "
                "concurrent sandboxed test runs (docs/TESTING.md §6.4): "
                "name it under TEST_TMPDIR, from a random value, or only "
                "where TEST_TMPDIR is unset")
    return problems
