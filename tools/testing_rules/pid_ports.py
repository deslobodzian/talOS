"""PID port-arithmetic lint and shared PID helpers (docs/TESTING.md §6.4).

Direct check refusing numbers computed from process/parent/thread/group/session
IDs (`getpid`, `os.getpid`, `$$`, `process.pid`, `ProcessHandle.current().pid`)
across Python, C-family, and shell test sources, honoring
`tools/pid_arithmetic_exemptions.txt`.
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

PID_EXEMPTIONS = "tools/pid_arithmetic_exemptions.txt"

_PY_PID_FUNCS = frozenset({
    "getpid", "getppid", "gettid", "get_native_id", "getpgrp", "getpgid",
    "getsid",
})
_PY_PROCESS_FUNCS = frozenset({"current_process", "parent_process", "Process"})
_PY_NUM_WRAPPERS = frozenset({"int", "abs", "round", "float"})
_PID_NUMBER_SINKS = frozenset({
    "htons", "htonl", "seed", "srand", "srandom", "Random", "RandomState",
    "default_rng", "mt19937", "mt19937_64", "minstd_rand", "minstd_rand0",
    "default_random_engine", "divmod", "div", "ldiv", "lldiv", "fmod",
    "remainder", "floorMod", "hash",
})
_PROC_SELF_RE = re.compile(r"^/proc/(?:thread-)?self/stat(?:us)?$")
_PROC_LINK_RE = re.compile(r"^/proc/(?:thread-)?self/?$")
_PROC_READERS = frozenset({
    "readlink", "realpath", "Path", "PurePath", "PosixPath",
    "read_symlink", "canonical", "weakly_canonical",
})
_HOST_RE = re.compile(r"^(?:|localhost|[0-9a-fA-F.:]*[.:][0-9a-fA-F.:]*)$")

_C_PID_RE = re.compile(
    r"\bsyscall\s*\(\s*(?:SYS|__NR)_(?:getpid|getppid|gettid)\s*\)"
    r"|(?:(?:\bstd\s*)?::\s*)?\b(?:getpid|getppid|gettid|getpgrp)\s*\(\s*\)"
    r"|(?:(?:\bstd\s*)?::\s*)?\b(?:getpgid|getsid)\s*\([^()]*\)"
    r"|\bprocess\s*\.\s*p?pid\b"
    r"|\bProcessHandle\s*\.\s*current\s*\(\s*\)\s*\.\s*pid\s*\(\s*\)"
)
_C_PROC_SELF_RE = re.compile(
    r'"/proc/(?:thread-)?self/stat(?:us)?"'
    r'|\b(?:readlink|realpath|read_symlink|canonical|weakly_canonical)\s*'
    r'\(\s*"/proc/(?:thread-)?self/?"'
    r"|:\$\{[^}\n]*\bprocess\s*\.\s*p?pid\b"
)
_C_PID_ASSIGN_RE = re.compile(
    r"\b([A-Za-z_]\w*)\s*=\s*(?:(?:static|reinterpret)_cast<[^>]+>\s*\(\s*)?"
    r"(?:" + _C_PID_RE.pattern + r")\s*\)?\s*[;,]"
)
_C_CAST_WRAP_RE = re.compile(
    r"(?:static_cast|reinterpret_cast|narrow_cast|numeric_cast)\s*<[^>]+>\s*$"
    r"|\(\s*(?:const\s+)?(?:(?:std\s*::\s*)?(?:unsigned|signed|short|long|"
    r"int|char|size_t|ssize_t|pid_t|u?int(?:8|16|32|64)_t|in_port_t)\s*)+\)\s*$"
)
_C_SINK_RE = re.compile(
    r"\b(?:" + "|".join(sorted(_PID_NUMBER_SINKS)) + r")\s*\(\s*$"
)
_PID_HINT_RE = re.compile(
    r"getpid|getppid|gettid|get_native_id|current_process|parent_process"
    r"|getpgrp|getpgid|getsid|/proc/self|/proc/thread-self"
    r"|\.\s*p?pid\b|\$\$|\$\{\$\}|BASHPID|PPID"
)
_SHELL_ASSIGN_RE = re.compile(
    r"(?:^|[\s;&|(])(?:(?:local|readonly|export)\s+)?"
    r"([A-Za-z_]\w*)=([\"']?)(?:\$\$|\$\{\$\}|\$\{?(?:BASHPID|PPID)\}?)(\2)(?=\s|;|$)"
)


def parse_pid_exemptions(text):
    """Returns `({(path, stripped_line): reason}, [errors])` from PID_EXEMPTIONS."""
    exemptions, errors = {}, []
    for number, line in enumerate(text.removeprefix("\ufeff").split("\n"), 1):
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        fields = [f.strip() for f in line.split("\t")]
        key = tuple(fields[:2])
        if len(fields) != 3 or not all(fields) or key in exemptions:
            errors.append(
                f"{PID_EXEMPTIONS}:{number}: want one `<path>\\t<line>\\t"
                f"<reason>` per exempted line, each once: {line.strip()}")
            continue
        exemptions[key] = fields[2]
    return exemptions, errors


def _py_pid_info(tree):
    """Returns `(parents, pid_vars, is_direct_pid_call)` for a Python AST."""
    parents, pid_funcs = {}, set(_PY_PID_FUNCS)
    for node in ast.walk(tree):
        for child in ast.iter_child_nodes(node):
            parents[child] = node
        if isinstance(node, ast.ImportFrom):
            for alias in node.names:
                if alias.name in _PY_PID_FUNCS:
                    pid_funcs.add(alias.asname or alias.name)

    def unwrap(node):
        while (isinstance(node, ast.Call) and len(node.args) == 1 and
               not node.keywords and _call_name(node.func) in _PY_NUM_WRAPPERS):
            node = node.args[0]
        return node

    def is_direct_pid_call(node):
        node = unwrap(node)
        if isinstance(node, ast.Call):
            fn = _call_name(node.func)
            return fn in pid_funcs and (
                not node.args or fn in ("getpgid", "getsid") or fn not in _PY_PID_FUNCS)
        return (isinstance(node, ast.Attribute) and node.attr == "pid" and
                isinstance(node.value, ast.Call) and not node.value.args and
                _call_name(node.value.func) in _PY_PROCESS_FUNCS)

    pid_vars = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Assign, ast.AnnAssign, ast.NamedExpr)) and node.value:
            for t in (node.targets if isinstance(node, ast.Assign) else [node.target]):
                if not isinstance(t, ast.Name):
                    continue
                if isinstance(node.value, (ast.Name, ast.Attribute)) and (
                        _call_name(node.value) in pid_funcs):
                    pid_funcs.add(t.id)
                elif is_direct_pid_call(node.value):
                    pid_vars.add(t.id)
    return parents, pid_vars, is_direct_pid_call, unwrap


def _py_pid_lines(tree):
    """Line numbers of Python code computing a number from a process id."""
    parents, pid_vars, is_call, unwrap = _py_pid_info(tree)
    is_pid = lambda n: is_call(n) or (isinstance(unwrap(n), ast.Name) and unwrap(n).id in pid_vars)

    hits = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.BinOp) and not (
                isinstance(node.op, ast.Mod) and
                (isinstance(node.left, ast.JoinedStr) or
                 (isinstance(node.left, ast.Constant) and isinstance(node.left.value, str)))):
            hits.update(s.lineno for s in (node.left, node.right) if is_pid(s))
        elif isinstance(node, ast.AugAssign) and (is_pid(node.value) or is_pid(node.target)):
            hits.add(node.lineno)
        elif isinstance(node, ast.UnaryOp) and not isinstance(node.op, ast.Not) and is_pid(node.operand):
            hits.add(node.lineno)
        elif isinstance(node, ast.Call) and _call_name(node.func) in _PID_NUMBER_SINKS:
            if any(is_pid(a) for a in (*node.args, *(k.value for k in node.keywords))):
                hits.add(node.lineno)
        elif isinstance(node, ast.JoinedStr):
            for before, val in zip(node.values, node.values[1:]):
                if (isinstance(val, ast.FormattedValue) and is_pid(val.value)
                        and isinstance(before, ast.Constant)
                        and str(before.value).endswith(":")):
                    hits.add(val.value.lineno)
        elif (isinstance(node, ast.Tuple) and len(node.elts) == 2 and
              isinstance(node.elts[0], ast.Constant) and
              isinstance(node.elts[0].value, str) and
              _HOST_RE.match(node.elts[0].value) and is_pid(node.elts[1])):
            hits.add(node.lineno)
        elif isinstance(node, ast.Constant) and isinstance(node.value, str):
            parent = parents.get(node)
            if _PROC_SELF_RE.match(node.value) or (
                    _PROC_LINK_RE.match(node.value) and isinstance(parent, ast.Call)
                    and _call_name(parent.func) in _PROC_READERS):
                hits.add(node.lineno)
    return hits


def _c_has_arithmetic(s, a, b):
    """True when `s[a:b]` (expanded over casts/parens) sits in arithmetic or
    a numeric sink call."""
    while True:
        pre, post = s[:a].rstrip(), s[b:].lstrip()
        if pre.endswith("(") and post.startswith(")"):
            m = _C_CAST_WRAP_RE.search(pre[:-1])
            if m:
                a, b = m.start(), len(s) - len(post) + 1
                continue
            inner_pre = pre[:-1].rstrip()
            if not inner_pre or not (inner_pre[-1].isalnum() or inner_pre[-1] == "_"):
                a, b = len(pre) - 1, len(s) - len(post) + 1
                continue
        m = _C_CAST_WRAP_RE.search(pre)
        if m and m.group(0).startswith("("):
            a = m.start()
            continue
        break
    if _C_SINK_RE.search(pre):
        return True
    stream = pre.endswith("<<") and not pre.endswith("<<=")
    if pre.endswith(("<<=", ">>=", ">>", "+=", "-=", "*=", "/=", "%=", "^=", "|=", "&=")):
        return True
    if not pre.endswith(("<<", "==", "!=", "<=", ">=", "&&", "||", "->")):
        if pre[-1:] in "+-%/^|~":
            return True
        if pre[-1:] in "*&" and (prev := pre[:-1].rstrip()) and (
                prev[-1].isalnum() or prev[-1] in "_)]"):
            return True
    if post.startswith(("->", "==", "!=", "<=", ">=", "&&", "||")):
        return False
    return (not stream if post.startswith("<<") else
            post[:1] in "+-*/%^|&" or post.startswith(">>"))


def _strip_c_preproc(path, code):
    if not path.endswith(_C_PREPROCESSED_SUFFIXES):
        return code
    return "\n".join("" if line.lstrip().startswith("#") else line
                     for line in code.split("\n"))


def _c_pid_lines(path, text):
    """Line numbers of C-family/Java/JS/TS code computing with a process id."""
    stripped = _strip_c_preproc(path, strip_cpp(text, strip_strings=True))
    spans = [(m.start(), m.end()) for m in _C_PID_RE.finditer(stripped)]
    for m in _C_PID_ASSIGN_RE.finditer(stripped):
        pat = re.compile(r"(?<![\w.$#])(?<!->)(?<!::)\b" + re.escape(m.group(1)) +
                         r"\b(?!\s*\()")
        spans.extend((v.start(), v.end()) for v in pat.finditer(stripped))
    hits = {stripped.count("\n", 0, a) + 1
            for a, b in spans if _c_has_arithmetic(stripped, a, b)}
    with_strings = strip_cpp(text)
    hits.update(with_strings.count("\n", 0, m.start()) + 1
                for m in _C_PROC_SELF_RE.finditer(with_strings))
    return hits


def _shell_code_lines(text):
    for lineno, line in enumerate(text.split("\n"), 1):
        if not line.lstrip().startswith("#"):
            c = re.search(r"(?:^|\s)#", line)
            yield lineno, line[:c.start()] if c else line


def _shell_pid_lines(text):
    """Line numbers of shell code computing with `$$`, `$BASHPID`, `$PPID`."""
    lines = list(_shell_code_lines(text))
    names = {"BASHPID", "PPID"} | {
        m.group(1) for _, line in lines for m in _SHELL_ASSIGN_RE.finditer(line)
    }
    token = re.compile(
        r"\$\$|\$\{\$\}|(?<![\w])(?:" +
        "|".join(re.escape(n) for n in sorted(names)) + r")\b")
    hits = set()
    for lineno, line in lines:
        regions = [line[m.end():(e if (e := line.find("))", m.end())) >= 0 else len(line))]
                   for m in re.finditer(r"\(\(", line)]
        regions += [line[m.end():(e if (e := line.find("]", m.end())) >= 0 else len(line))]
                    for m in re.finditer(r"\$\[", line)]
        if (m := re.search(r"(?:^|[\s;&|(`])(?:let|expr)\s", line)):
            regions.append(line[m.end():])
        if re.search(r"\|\s*(?:bc|awk)\b", line):
            regions.append(line)
        if any(token.search(r) for r in regions):
            hits.add(lineno)
    return hits


def check_pid_ports(files, read, exemptions=None, test_build_files=None):
    """docs/TESTING.md §6.4: a test computes no number from a process id."""
    problems = []
    if exemptions is None:
        exemptions, problems = parse_pid_exemptions(
            read(PID_EXEMPTIONS) if PID_EXEMPTIONS in files else "")
    used, scanned = set(), 0
    if test_build_files is None:
        test_build_files = _test_build_files(files, read)
    for path in sorted(files):
        if not _is_test_source(path, test_build_files):
            continue
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError) as exc:
            problems.append(f"{path}: cannot read test source: {exc}")
            continue
        scanned += 1
        if path.endswith(".py"):
            try:
                tree = ast.parse(text, filename=path)
            except (SyntaxError, ValueError) as exc:
                loc = f":{exc.lineno}" if getattr(exc, "lineno", None) else ""
                problems.append(f"{path}{loc}: cannot parse test source: "
                                f"{getattr(exc, 'msg', exc)}")
                continue
            hits = _py_pid_lines(tree) if _PID_HINT_RE.search(text) else set()
        elif not _PID_HINT_RE.search(text):
            continue
        else:
            hits = (_shell_pid_lines(text) if path.endswith(SHELL_SUFFIXES)
                    else _c_pid_lines(path, text))
        source_lines = text.split("\n")
        for lineno in sorted(hits):
            key = (path, source_lines[lineno - 1].strip())
            if key in exemptions:
                used.add(key)
            else:
                problems.append(
                    f"{path}:{lineno}: computes a number from the process id "
                    "(or parent or thread id), which repeats across concurrent "
                    "sandboxed test runs (docs/TESTING.md §6.4): bind port 0, "
                    "or reserve below the ephemeral range from a random start "
                    "(talOS/build/udp_ports.py, "
                    "talOS/launcher/testdata/udp_ports.h)")
    for path, line in sorted(set(exemptions) - used):
        problems.append(
            f"{path}: pid exemption matches no line computing with a "
            f"process id, remove it from {PID_EXEMPTIONS}: {line}")
    return problems, scanned
