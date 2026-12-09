"""PID-derived shared-name lint (docs/TESTING.md §6.4).

Refuses putting a PID-derived value into `TALOS_SHM_NAMESPACE` or a `/tmp` or
`/dev/shm` path outside a function/file guarded by `TEST_TMPDIR`, across
Python, C-family, and shell test sources (`check_pid_names`).
"""

import ast
import re

from .common import (
    SHELL_SUFFIXES,
    _C_PREPROCESSED_SUFFIXES,
    _call_name,
    _is_test_source,
    _test_build_files,
    strip_cpp,
)
from .pid_ports import (
    _C_KEYWORDS,
    _C_PID_SOURCE_RE,
    _PID_HINT_RE,
    _PyPidUses,
    _c_enclosing_function,
    _c_function_block,
    _shell_code_lines,
)

# Names built from a process id that leave the run's own TEST_TMPDIR: the
# environment variable that names the shared-memory namespace, and paths
# in the host's shared temporary directories.
_NAMESPACE_VARIABLE = "TALOS_SHM_NAMESPACE"
_SHARED_DIR_RE = re.compile(r"^/(?:tmp|dev/shm)(?:/|$)")
_C_SHARED_DIR_RE = re.compile(r"\"/(?:tmp|dev/shm)(?:/|\")")
# Python calls whose first argument starts the path they build.
_PY_PATH_BUILDERS = frozenset({"join", "Path", "PurePath", "PosixPath"})


def _py_pid_name_lines(tree):
    """Line numbers of Python code putting a pid-derived value in
    TALOS_SHM_NAMESPACE, or a pid into a /tmp or /dev/shm path, outside a
    function that names TEST_TMPDIR."""
    uses = _PyPidUses(tree)
    tainted = set()

    def carries(node):
        return any(uses.is_pid(n) or uses._key(n) in tainted
                   for n in ast.walk(node)
                   if isinstance(n, (ast.Call, ast.Attribute, ast.Name)))

    assigns = [n for n in ast.walk(tree)
               if isinstance(n, (ast.Assign, ast.AnnAssign, ast.NamedExpr))
               and n.value is not None]
    # Names holding a shared directory's path (`d = "/tmp/"`) or the
    # namespace variable's name (`NS = "TALOS_SHM_NAMESPACE"`); one that
    # also carries the pid is a finished name, found where it was built.
    shared_dirs, namespace_keys = set(), set()

    def is_variable(node):
        if (isinstance(node, ast.Constant) and
                node.value == _NAMESPACE_VARIABLE):
            return True
        return uses._key(node) in namespace_keys

    def in_shared_dir(node):
        """Whether a path expression starts in /tmp or /dev/shm."""
        while isinstance(node, ast.BinOp):
            node = node.left
        if isinstance(node, ast.JoinedStr) and node.values:
            node = node.values[0]
            if isinstance(node, ast.FormattedValue):
                node = node.value
        if isinstance(node, ast.Constant):
            return (isinstance(node.value, str) and
                    bool(_SHARED_DIR_RE.match(node.value)))
        if isinstance(node, ast.Call):
            return (_call_name(node.func) in _PY_PATH_BUILDERS and
                    bool(node.args) and in_shared_dir(node.args[0]))
        key = uses._key(node)
        return key in shared_dirs and key not in tainted

    changed = True
    while changed:
        changed = False
        for node in assigns:
            targets = (node.targets if isinstance(node, ast.Assign)
                       else [node.target])
            for target in targets:
                key = uses._key(target)
                if not key:
                    continue
                for names, holds in ((tainted, carries),
                                     (shared_dirs, in_shared_dir),
                                     (namespace_keys, is_variable)):
                    if key not in names and holds(node.value):
                        names.add(key)
                        changed = True

    def guarded(node):
        scope = node
        while scope in uses.parents and not isinstance(
                scope, (ast.FunctionDef, ast.AsyncFunctionDef)):
            scope = uses.parents[scope]
        return any(isinstance(n, ast.Constant) and n.value == "TEST_TMPDIR"
                   for n in ast.walk(scope))

    hits = set()
    for node in ast.walk(tree):
        found = None
        if isinstance(node, (ast.Assign, ast.AnnAssign)):
            targets = (node.targets if isinstance(node, ast.Assign)
                       else [node.target])
            if any(isinstance(t, ast.Subscript) and is_variable(t.slice)
                   for t in targets) and carries(node.value):
                found = node
        elif isinstance(node, ast.Dict):
            if any(k is not None and is_variable(k) and carries(v)
                   for k, v in zip(node.keys, node.values)):
                found = node
        elif isinstance(node, ast.Call):
            if any(k.arg == _NAMESPACE_VARIABLE and carries(k.value)
                   for k in node.keywords):
                found = node
            elif any(is_variable(a) for a in node.args) and any(
                    carries(a) for a in node.args if not is_variable(a)):
                found = node
            elif in_shared_dir(node) and carries(node):
                found = node
        elif isinstance(node, (ast.JoinedStr, ast.BinOp)):
            if in_shared_dir(node) and carries(node):
                found = node
        if found is not None and not guarded(found):
            hits.add(found.lineno)
    return hits


def _c_pid_name_lines(path, text):
    """Line numbers of C-family statements that carry a pid (a pid call or
    a name assigned from one) into TALOS_SHM_NAMESPACE or a "/tmp" or
    "/dev/shm" literal, outside a function that names TEST_TMPDIR."""
    code = strip_cpp(text)
    if path.endswith(_C_PREPROCESSED_SUFFIXES):
        code = "\n".join("" if line.lstrip().startswith("#") else line
                         for line in code.split("\n"))
    # Strings blanked to spaces, so offsets in `bare` are offsets in `code`.
    bare = re.sub(r'"(?:\\.|[^"\\\n])*"',
                  lambda m: '"' + " " * (len(m.group()) - 2) + '"', code)
    statements = [(m.start(), m.end())
                  for m in re.finditer(r"[^;{}]+", bare)]
    # Names carrying a pid: variables assigned one, and functions or
    # lambdas of the file that return one (`int Pid() { return getpid(); }`).
    tainted = set()
    # Names holding a shared directory's path (`std::string d = "/tmp/"`)
    # or the namespace variable's name (`kNs[] = "TALOS_SHM_NAMESPACE"`).
    shared = set()

    def names_re(names):
        if not names:
            return None
        return re.compile(r"(?<![\w.])\b(?:" +
                          "|".join(re.escape(n) for n in sorted(names)) +
                          r")\b")

    tainted_re = shared_re = None

    def carries(a, b):
        return bool(_C_PID_SOURCE_RE.search(bare, a, b) or (
            tainted_re is not None and tainted_re.search(bare, a, b)))

    def shared_source(a, b):
        """A shared path or the namespace variable, as a literal or a
        name holding one that carries no pid itself (a finished name is
        found where it was built)."""
        part = code[a:b]
        if f'"{_NAMESPACE_VARIABLE}"' in part or _C_SHARED_DIR_RE.search(
                part):
            return True
        return shared_re is not None and any(
            m.group(0) not in tainted
            for m in shared_re.finditer(bare, a, b))

    declared = re.compile(r"(\w+)\s*(?:\[[^\]\n]*\]\s*)?(?:=(?!=)|\{)")
    assignments = [(m.group(1), m.end(), b) for m, b in
                   ((declared.search(bare, a, b), b) for a, b in statements)
                   if m and m.group(1) not in _C_KEYWORDS]
    returns = [(a, b) for a, b in statements
               if re.match(r"\s*return\b", bare[a:b])]
    changed = True
    while changed:
        changed = False
        for name, a, b in assignments:
            if name not in tainted and carries(a, b):
                tainted.add(name)
                changed = True
            if name not in shared and shared_source(a, b):
                shared.add(name)
                changed = True
        for a, b in returns:
            function = _c_enclosing_function(bare, a)
            if (function and function not in tainted and
                    function not in _C_KEYWORDS and carries(a, b)):
                tainted.add(function)
                changed = True
        if changed:
            tainted_re = names_re(tainted)
            shared_re = names_re(shared)
    hits = set()
    for a, b in statements:
        part = code[a:b]
        if not (shared_source(a, b) and carries(a, b)):
            continue
        _, open_ = _c_function_block(bare, a)
        if open_ is not None:
            depth, end = 0, len(bare)
            for k in range(open_, len(bare)):
                if bare[k] == "{":
                    depth += 1
                elif bare[k] == "}":
                    depth -= 1
                    if depth == 0:
                        end = k
                        break
            if '"TEST_TMPDIR"' in code[open_:end]:
                continue
        start = a + len(part) - len(part.lstrip())
        hits.add(code.count("\n", 0, start) + 1)
    return hits


def _shell_pid_name_lines(text):
    """Line numbers of shell code putting `$$`, `$BASHPID` or `$PPID` in
    TALOS_SHM_NAMESPACE or a /tmp or /dev/shm path, in a script that does
    not name TEST_TMPDIR."""
    if "TEST_TMPDIR" in text:
        return set()
    pid = re.compile(r"\$\$|\$\{\$\}|\$\{?(?:BASHPID|PPID)\b")
    shared = re.compile(r"(?:^|[\s\"'=])/(?:tmp|dev/shm)/\S*(?:\$\$|"
                        r"\$\{\$\}|\$\{?(?:BASHPID|PPID)\b)")
    return {lineno for lineno, line in _shell_code_lines(text)
            if (_NAMESPACE_VARIABLE + "=" in line and pid.search(line)) or
            shared.search(line)}


def check_pid_names(files, read, test_build_files=None):
    """docs/TESTING.md §6.4: a test names nothing outside its TEST_TMPDIR
    after its process id: not TALOS_SHM_NAMESPACE (ShmObjectName already
    isolates a run by TEST_TMPDIR) and not a path in /tmp or /dev/shm,
    unless the function that does it names TEST_TMPDIR (the fallback for a
    run outside Bazel). Refuses every hit; returns the list of problems."""
    problems = []
    if test_build_files is None:
        test_build_files = _test_build_files(files, read)
    for path in sorted(files):
        if not _is_test_source(path, test_build_files):
            continue
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError):
            continue  # check_pid_ports reports it
        if not _PID_HINT_RE.search(text):
            continue
        if path.endswith(".py"):
            try:
                hits = _py_pid_name_lines(ast.parse(text, filename=path))
            except (SyntaxError, ValueError):
                continue  # check_pid_ports reports it
        elif path.endswith(SHELL_SUFFIXES):
            hits = _shell_pid_name_lines(text)
        else:
            hits = _c_pid_name_lines(path, text)
        for lineno in sorted(hits):
            problems.append(
                f"{path}:{lineno}: names a TALOS_SHM_NAMESPACE or a /tmp or "
                "/dev/shm path after the process id, which repeats across "
                "concurrent sandboxed test runs (docs/TESTING.md §6.4): "
                "name it under TEST_TMPDIR, from a random value, or only "
                "where TEST_TMPDIR is unset")
    return problems
