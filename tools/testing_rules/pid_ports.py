"""PID port-arithmetic lint and shared PID analysis helpers (docs/TESTING.md §6.4).

Refuses computing numbers (ports, RNG seeds, byte-order conversions, divisions)
from process/parent/thread/group/session IDs across Python, C-family, and shell
test sources, parses `tools/pid_arithmetic_exemptions.txt`, and provides shared
PID tracking helpers (`_PyPidUses`, `_c_function_block`,
`_c_enclosing_function`, `_shell_code_lines`) used by `pid_names`.
"""

import ast
import re

from .common import (
    SHELL_SUFFIXES,
    _C_PREPROCESSED_SUFFIXES,
    _call_name,
    _is_ident_char,
    _is_test_source,
    _test_build_files,
    strip_cpp,
)

# Python functions returning a process, thread, process group or session id,
# by name in any module. Bazel's sandbox gives each run its own PID
# namespace, which repeats all of them.
_PY_PID_FUNCTIONS = frozenset({"getpid", "getppid", "gettid", "get_native_id",
                               "getpgrp", "getpgid", "getsid"})
# Those taking the process they ask about (0: this one).
_PY_PID_ARGUMENT_FUNCTIONS = frozenset({"getpgid", "getsid"})
# Files that hold the process's own id: /proc/self's stat and status, and
# the /proc/self link itself where it is read (_PROC_LINK_READERS).
_PROC_SELF_RE = re.compile(r"^/proc/(?:thread-)?self/stat(?:us)?$")
_PROC_LINK_RE = re.compile(r"^/proc/(?:thread-)?self/?$")
_PROC_LINK_READERS = frozenset({"readlink", "realpath", "Path", "PurePath",
                                "PosixPath", "read_symlink", "canonical",
                                "weakly_canonical"})
# `<f>().pid`: multiprocessing's and psutil's process objects.
_PY_PROCESS_FUNCTIONS = frozenset({"current_process", "parent_process",
                                   "Process"})
_PY_NUMBER_CONVERSIONS = frozenset({"int", "abs", "round", "float"})
# Calls that turn a pid argument into a number a port can come from: byte
# order, seeding a generator, division.
_PID_NUMBER_SINKS = frozenset({
    "htons", "htonl", "seed", "srand", "srandom", "Random", "RandomState",
    "default_rng", "mt19937", "mt19937_64", "minstd_rand", "minstd_rand0",
    "default_random_engine", "ranlux24", "ranlux48", "divmod", "div", "ldiv",
    "lldiv", "fmod", "remainder", "floorMod", "hash",
})
_C_INTEGER_WORDS = frozenset({
    "int", "long", "short", "unsigned", "signed", "char", "size_t",
    "ssize_t", "pid_t", "uint8_t", "uint16_t", "uint32_t", "uint64_t",
    "int8_t", "int16_t", "int32_t", "int64_t", "intptr_t", "uintptr_t",
    "in_port_t", "u_short", "u_int", "Number", "BigInt", "parseInt", "abs",
    "labs", "llabs", "toIntExact",
})
_C_CAST_FUNCTIONS = frozenset({"static_cast", "reinterpret_cast",
                               "narrow_cast", "numeric_cast", "bit_cast",
                               "implicit_cast"})
_C_KEYWORDS = frozenset({"return", "if", "while", "switch", "case", "for",
                         "co_return", "throw", "and", "or", "not", "sizeof"})
_C_CAST_TYPE_RE = re.compile(
    r"^\s*(?:const\s+)?(?:(?:std\s*::\s*)?(?:" +
    "|".join(sorted(_C_INTEGER_WORDS)) + r")\s*)+$")
_C_PID_SOURCE_RE = re.compile(
    r"\bsyscall\s*\(\s*(?:SYS|__NR)_(?:getpid|getppid|gettid)\s*\)"
    r"|(?:(?:\bstd\s*)?::\s*)?\b(?:getpid|getppid|gettid|getpgrp)\s*"
    r"\(\s*\)"
    r"|(?:(?:\bstd\s*)?::\s*)?\b(?:getpgid|getsid)\s*\([^()]*\)"
    r"|\bprocess\s*\.\s*p?pid\b"
    r"|\bProcessHandle\s*\.\s*current\s*\(\s*\)\s*\.\s*pid\s*\(\s*\)")
# A pid function named without a call (`&getpid`, `using ::getpid`): the
# value it reaches cannot be followed.
_C_PID_REFERENCE_RE = re.compile(
    r"\b(?:getpid|getppid|gettid|getpgrp|getpgid|getsid)\b(?!\s*\()")
# A string literal naming a _PROC_SELF_RE file, in C-family code.
_C_PROC_SELF_RE = re.compile(
    r"\"/proc/(?:thread-)?self/stat(?:us)?\""
    r"|\b(?:readlink|realpath|read_symlink|canonical|weakly_canonical)\s*"
    r"\(\s*\"/proc/(?:thread-)?self/?\"")
_SHELL_PID_NAMES = ("BASHPID", "PPID")
_HOST_RE = re.compile(r"^(?:|localhost|[0-9a-fA-F.:]*[.:][0-9a-fA-F.:]*)$")
_PID_HINT_RE = re.compile(
    r"getpid|getppid|gettid|get_native_id|current_process|parent_process"
    r"|getpgrp|getpgid|getsid|/proc/self|/proc/thread-self"
    r"|\.\s*p?pid\b|\$\$|\$\{\$\}|BASHPID|PPID")
# Test lines that compute with a process id for a reason other than a
# port, read from the linted tree's own file: one `<path>\t<the line
# stripped>\t<reason>` per line (tab-separated; `#` starts a comment
# line). A tree without the file exempts nothing. An entry no finding
# matches is a finding, so the file only holds lines that exist.
PID_EXEMPTIONS = "tools/pid_arithmetic_exemptions.txt"


def parse_pid_exemptions(text):
    """({(path, stripped line): reason}, [errors]) from PID_EXEMPTIONS's
    text; a line without three nonempty tab-separated fields, or repeating
    an entry, is an error."""
    exemptions, errors = {}, []
    for number, line in enumerate(text.removeprefix("\ufeff").split("\n"),
                                  1):
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        fields = [field.strip() for field in line.split("\t")]
        key = tuple(fields[:2])
        if len(fields) != 3 or not all(fields) or key in exemptions:
            errors.append(
                f"{PID_EXEMPTIONS}:{number}: want one `<path>\\t<line>\\t"
                f"<reason>` per exempted line, each once: {line.strip()}")
            continue
        exemptions[key] = fields[2]
    return exemptions, errors


class _PyPidUses:
    """A Python test source's process ids: calls of a pid function
    (_PY_PID_FUNCTIONS, any module or alias, `X = os.getpid` included, and
    a function, method or lambda of the same file that returns a pid),
    `current_process().pid`, and the variables (`name`, `self.name`)
    assigned one."""

    def __init__(self, tree):
        self.functions = set()
        self.names = set()
        self.parents = {}
        for node in ast.walk(tree):
            for child in ast.iter_child_nodes(node):
                self.parents[child] = node
            if isinstance(node, ast.ImportFrom):
                for alias in node.names:
                    if alias.name in _PY_PID_FUNCTIONS:
                        self.functions.add(alias.asname or alias.name)
        assigns = [n for n in ast.walk(tree)
                   if isinstance(n, (ast.Assign, ast.AnnAssign, ast.NamedExpr))
                   and n.value is not None]
        returns = {}  # a function's name: what its returns give
        for node in ast.walk(tree):
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                returns.setdefault(node.name, []).extend(
                    r.value for r in ast.walk(node)
                    if isinstance(r, ast.Return) and r.value is not None)
        changed = True
        while changed:
            changed = False
            for name, values in returns.items():
                if name in self.functions or not any(
                        self.is_pid(v) for v in values):
                    continue
                self.functions |= {name, "self." + name}
                changed = True
            for node in assigns:
                targets = (node.targets if isinstance(node, ast.Assign)
                           else [node.target])
                for target in targets:
                    key = self._key(target)
                    if key is None:
                        continue
                    if ((self.is_function(node.value) or
                         isinstance(node.value, ast.Lambda) and
                         self.is_pid(node.value.body)) and
                            key not in self.functions):
                        self.functions.add(key)
                        changed = True
                    elif self.is_pid(node.value) and key not in self.names:
                        self.names.add(key)
                        changed = True

    @staticmethod
    def _key(node):
        if isinstance(node, ast.Name):
            return node.id
        if (isinstance(node, ast.Attribute) and
                isinstance(node.value, ast.Name) and node.value.id == "self"):
            return "self." + node.attr
        return None

    def is_function(self, node):
        if isinstance(node, ast.Name):
            return node.id in _PY_PID_FUNCTIONS or node.id in self.functions
        if isinstance(node, ast.Attribute):
            return (node.attr in _PY_PID_FUNCTIONS or
                    self._key(node) in self.functions)
        return False

    def is_pid(self, node):
        while (isinstance(node, ast.Call) and len(node.args) == 1 and
               not node.keywords and
               _call_name(node.func) in _PY_NUMBER_CONVERSIONS):
            node = node.args[0]
        if isinstance(node, ast.Call):
            return self.is_function(node.func) and (
                not node.args or
                _call_name(node.func) not in _PY_PID_FUNCTIONS or
                _call_name(node.func) in _PY_PID_ARGUMENT_FUNCTIONS)
        if (isinstance(node, ast.Attribute) and node.attr == "pid" and
                isinstance(node.value, ast.Call) and not node.value.args and
                _call_name(node.value.func) in _PY_PROCESS_FUNCTIONS):
            return True
        key = self._key(node)
        return key is not None and key in self.names

    def _is_followed_reference(self, node):
        """A pid function named where the lint follows it: called, bound
        to a name it tracks, or imported."""
        parent = self.parents.get(node)
        if isinstance(parent, ast.Call) and parent.func is node:
            return True
        if (isinstance(parent, (ast.Assign, ast.AnnAssign, ast.NamedExpr))
                and parent.value is node):
            targets = (parent.targets if isinstance(parent, ast.Assign)
                       else [parent.target])
            return all(self._key(t) is not None for t in targets)
        return False

    def lines(self, tree):
        """Line numbers computing a number from a process id."""
        hits = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.BinOp):
                formatting = (isinstance(node.op, ast.Mod) and
                              (isinstance(node.left, ast.JoinedStr) or
                               (isinstance(node.left, ast.Constant) and
                                isinstance(node.left.value, str))))
                for side in (node.left, node.right):
                    if not formatting and self.is_pid(side):
                        hits.add(side.lineno)
            elif isinstance(node, ast.AugAssign):
                if self.is_pid(node.value) or self.is_pid(node.target):
                    hits.add(node.lineno)
            elif isinstance(node, ast.UnaryOp):
                if (not isinstance(node.op, ast.Not) and
                        self.is_pid(node.operand)):
                    hits.add(node.lineno)
            elif isinstance(node, ast.Call):
                name = _call_name(node.func)
                args = list(node.args) + [k.value for k in node.keywords]
                if name in _PID_NUMBER_SINKS and any(
                        self.is_pid(a) for a in args):
                    hits.add(node.lineno)
                if name == "getattr" and any(
                        isinstance(a, ast.Constant) and
                        a.value in _PY_PID_FUNCTIONS for a in node.args):
                    hits.add(node.lineno)
            elif isinstance(node, ast.JoinedStr):
                for before, value in zip(node.values, node.values[1:]):
                    if (isinstance(value, ast.FormattedValue) and
                            self.is_pid(value.value) and
                            isinstance(before, ast.Constant) and
                            str(before.value).endswith(":")):
                        hits.add(value.value.lineno)
            elif isinstance(node, ast.Tuple):
                # A socket address: (host, pid).
                if (len(node.elts) == 2 and
                        isinstance(node.elts[0], ast.Constant) and
                        isinstance(node.elts[0].value, str) and
                        _HOST_RE.match(node.elts[0].value) and
                        self.is_pid(node.elts[1])):
                    hits.add(node.lineno)
            elif (isinstance(node, ast.Constant) and
                  isinstance(node.value, str) and
                  (_PROC_SELF_RE.match(node.value) or
                   _PROC_LINK_RE.match(node.value) and
                   isinstance(self.parents.get(node), ast.Call) and
                   _call_name(self.parents[node].func) in
                   _PROC_LINK_READERS)):
                hits.add(node.lineno)  # a pid read back from /proc
            elif isinstance(node, (ast.Name, ast.Attribute)):
                if (isinstance(node.ctx, ast.Load) and
                        self.is_function(node) and
                        not self._is_followed_reference(node)):
                    hits.add(node.lineno)
        return hits


def _py_pid_lines(tree):
    return _PyPidUses(tree).lines(tree)


def _skip_space_back(s, i):
    while i > 0 and s[i - 1].isspace():
        i -= 1
    return i


def _skip_space(s, i):
    while i < len(s) and s[i].isspace():
        i += 1
    return i


def _match_back(s, close, open_ch, close_ch):
    """Index of the `open_ch` matching `s[close]`, or -1."""
    depth = 0
    for k in range(close, -1, -1):
        if s[k] == close_ch:
            depth += 1
        elif s[k] == open_ch:
            depth -= 1
            if depth == 0:
                return k
    return -1


def _word_before(s, i):
    """The identifier ending at `i` (after spaces), extended over `::` and
    `.` qualifiers, as (last component, start of the qualified name)."""
    end = _skip_space_back(s, i)
    start = end
    while start > 0 and _is_ident_char(s[start - 1]):
        start -= 1
    word = s[start:end]
    qualified = start
    while True:
        k = _skip_space_back(s, qualified)
        if k >= 2 and s[k - 2:k] == "::":
            k -= 2
        elif k >= 1 and s[k - 1] == ".":
            k -= 1
        else:
            break
        k = _skip_space_back(s, k)
        j = k
        while j > 0 and _is_ident_char(s[j - 1]):
            j -= 1
        qualified = j
        if j == k:
            break
    return word, qualified


def _c_callee(s, word, start):
    """The function a call `word(...)` names: for a declaration that
    constructs `Type word(...)`, its type."""
    if not word:
        return None
    if word not in _PID_NUMBER_SINKS:
        type_word = _word_before(s, start)[0]
        if type_word in _PID_NUMBER_SINKS:
            return type_word
    return word


def _c_expand(s, a, b):
    """Widens the pid expression `s[a:b]` over grouping parentheses and
    integer casts. Returns (a, b, callee): callee is the function the
    expression is an argument of, else None."""
    while True:
        left = _skip_space_back(s, a)
        right = _skip_space(s, b)
        if left > 0 and s[left - 1] == ")":
            open_ = _match_back(s, left - 1, "(", ")")
            before = _skip_space_back(s, open_) if open_ >= 0 else 0
            if (open_ >= 0 and _C_CAST_TYPE_RE.match(s[open_ + 1:left - 1])
                    and not (before > 0 and (_is_ident_char(s[before - 1]) or
                                             s[before - 1] in ")]"))):
                a = open_
                continue
        if left > 0 and s[left - 1] == "(" and right < len(s) and \
                s[right] == ")":
            open_ = left - 1
            before = _skip_space_back(s, open_)
            if before > 0 and s[before - 1] == ">":
                lt = _match_back(s, before - 1, "<", ">")
                word, start = _word_before(s, lt) if lt >= 0 else ("", 0)
                if word in _C_CAST_FUNCTIONS:
                    a, b = start, right + 1
                    continue
                return a, b, None
            word, start = _word_before(s, open_)
            if not word or word in _C_KEYWORDS:
                a, b = open_, right + 1
                continue
            if word in _C_INTEGER_WORDS or word in _C_CAST_FUNCTIONS:
                a, b = start, right + 1
                continue
            return a, b, _c_callee(s, word, start)
        if left > 0 and s[left - 1] in "(,":
            depth = 0
            for k in range(left - 1, -1, -1):
                if s[k] in ")]}":
                    depth += 1
                elif s[k] in "([{":
                    if depth == 0:
                        if s[k] != "(":
                            return a, b, None
                        word, start = _word_before(s, k)
                        return a, b, _c_callee(s, word, start)
                    depth -= 1
                elif s[k] == ";" and depth == 0:
                    return a, b, None
        return a, b, None


def _c_operand_before(s, i):
    k = _skip_space_back(s, i)
    return k > 0 and (_is_ident_char(s[k - 1]) or s[k - 1] in ")]")


def _c_is_arithmetic(s, a, b):
    """Whether an operator next to `s[a:b]` computes with it (`<<` with the
    expression on its right, a stream insertion, does not)."""
    left = _skip_space_back(s, a)
    right = _skip_space(s, b)
    before = s[max(0, left - 3):left]
    after = s[right:right + 3]
    stream = before.endswith("<<") and not before.endswith("<<=")
    if before.endswith(("<<=", ">>=", ">>", "+=", "-=", "*=", "/=", "%=",
                        "^=", "|=", "&=")):
        return True
    if before.endswith(("<<", "==", "!=", "<=", ">=", "&&", "||", "->")):
        pass
    elif before[-1:] in ("+", "-", "%", "/", "^", "|", "~"):
        return True
    elif before[-1:] in ("*", "&") and _c_operand_before(s, left - 1):
        return True
    if after.startswith(("->", "==", "!=", "<=", ">=", "&&", "||")):
        return False
    if after.startswith("<<"):
        return not stream
    return after[:1] in ("+", "-", "*", "/", "%", "^", "|", "&") or \
        after.startswith(">>")


_C_BLOCK_WORDS = frozenset({"if", "for", "while", "switch", "catch", "else",
                            "do", "try"})
# What may stand between a function's `)` and its `{`.
_C_FUNCTION_SUFFIX_RE = re.compile(
    r"(?:\s|\bconst\b|\bnoexcept\b|\boverride\b|\bfinal\b|"
    r"\bmutable\b|\bconstexpr\b|->\s*[\w:<>*&\s]+?)*$")


def _c_function_block(s, i):
    """(name, index of its `{`) of the function or lambda (`auto name =
    [...](...) {`) whose body holds `s[i]`, passing over the blocks of
    statements in it; name is None when the lint cannot follow it, and
    the index None when no block holds `s[i]`."""
    k = i
    while True:
        depth = 0
        while k > 0:
            k -= 1
            if s[k] == "}":
                depth += 1
            elif s[k] == "{":
                if depth == 0:
                    break
                depth -= 1
        else:
            return None, None
        suffix = _C_FUNCTION_SUFFIX_RE.search(s, max(0, k - 200), k)
        j = suffix.start() if suffix else k
        if j > 0 and s[j - 1] == "]":
            lambda_open = _match_back(s, j - 1, "[", "]")
        elif j > 0 and s[j - 1] == ")":
            open_ = _match_back(s, j - 1, "(", ")")
            if open_ < 0:
                return None, k
            before = _skip_space_back(s, open_)
            if before > 0 and s[before - 1] == "]":
                lambda_open = _match_back(s, before - 1, "[", "]")
            else:
                word = _word_before(s, open_)[0]
                if word in _C_BLOCK_WORDS:
                    continue  # a statement's block: look further out
                return word or None, k
        else:
            word = _word_before(s, j)[0]
            if word in _C_BLOCK_WORDS or (
                    j > 0 and s[_skip_space_back(s, j) - 1:
                                _skip_space_back(s, j)] in (";", "{", "}")):
                continue
            return None, k
        if lambda_open < 0:
            return None, k
        before = _skip_space_back(s, lambda_open)
        if before > 0 and s[before - 1] == "=":
            return _word_before(s, before - 1)[0] or None, k
        return None, k


def _c_enclosing_function(s, i):
    """The name of the function or lambda whose body holds `s[i]`, or
    None (_c_function_block)."""
    return _c_function_block(s, i)[0]


def _c_pid_lines(path, text):
    """Line numbers of C, C++, Objective-C, Java or JavaScript code (comments
    and strings removed) computing a number from a process id, and of a pid
    function named without a call."""
    stripped = strip_cpp(text, strip_strings=True)
    if path.endswith(_C_PREPROCESSED_SUFFIXES):
        stripped = "\n".join("" if line.lstrip().startswith("#") else line
                             for line in stripped.split("\n"))
    hits = set()

    def line_of(i):
        return stripped.count("\n", 0, i) + 1

    for m in _C_PID_REFERENCE_RE.finditer(stripped):
        hits.add(line_of(m.start()))
    names = set()
    functions = set()
    spans = [(m.start(), m.end())
             for m in _C_PID_SOURCE_RE.finditer(stripped)]
    seen = set()
    while spans:
        new_names = set()
        new_functions = set()
        for a0, b0 in spans:
            if (a0, b0) in seen:
                continue
            seen.add((a0, b0))
            a, b, callee = _c_expand(stripped, a0, b0)
            if (_c_is_arithmetic(stripped, a, b) or
                    callee in _PID_NUMBER_SINKS):
                hits.add(line_of(a0))
                continue
            left = _skip_space_back(stripped, a)
            right = _skip_space(stripped, b)
            end = stripped[right:right + 1]
            if (left > 0 and stripped[left - 1] == "=" and end in (";", ",")
                    and stripped[left - 2:left - 1] not in tuple("=!<>")):
                word = _word_before(stripped, left - 1)[0]
            elif (left > 0 and stripped[left - 1] == "{" and end == "}"):
                word, start = _word_before(stripped, left - 1)
                if (_c_callee(stripped, word, start) in _PID_NUMBER_SINKS or
                        stripped[max(0, left - 3):left] == ":${"):
                    hits.add(line_of(a0))
                    continue
            elif end == ";" and _word_before(stripped, a)[0] == "return":
                function = _c_enclosing_function(stripped, a)
                if function is None:
                    hits.add(line_of(a0))  # returned where it cannot be seen
                elif function not in functions:
                    new_functions.add(function)
                continue
            else:
                word = ""
            if word and word not in names and word not in _C_KEYWORDS:
                new_names.add(word)
        names |= new_names
        functions |= new_functions
        spans = []
        for name in new_names:
            pattern = re.compile(
                r"(?<![\w.$#])(?<!->)(?<!::)\b" + re.escape(name) +
                r"\b(?!\s*\()")
            spans += [(m.start(), m.end())
                      for m in pattern.finditer(stripped)]
        for name in new_functions:
            pattern = re.compile(r"(?<![\w.$#])\b" + re.escape(name) +
                                 r"\s*\(\s*\)")
            spans += [(m.start(), m.end())
                      for m in pattern.finditer(stripped)]
    with_strings = strip_cpp(text)
    for m in _C_PROC_SELF_RE.finditer(with_strings):
        hits.add(with_strings.count("\n", 0, m.start()) + 1)
    return hits


def _shell_code_lines(text):
    for lineno, line in enumerate(text.split("\n"), 1):
        if line.lstrip().startswith("#"):
            continue
        comment = re.search(r"(?:^|\s)#", line)
        yield lineno, line[:comment.start()] if comment else line


def _shell_arithmetic_regions(line):
    """Text of each arithmetic context on a shell line: `$((...))`,
    `((...))`, `$[...]`, and the rest of the line after `let`, `expr`, or
    when it pipes to `bc` or `awk`."""
    regions = []
    for m in re.finditer(r"\(\(", line):
        end = line.find("))", m.end())
        regions.append(line[m.end():end if end >= 0 else len(line)])
    for m in re.finditer(r"\$\[", line):
        end = line.find("]", m.end())
        regions.append(line[m.end():end if end >= 0 else len(line)])
    m = re.search(r"(?:^|[\s;&|(`])(?:let|expr)\s", line)
    if m:
        regions.append(line[m.end():])
    if re.search(r"\|\s*(?:bc|awk)\b", line):
        regions.append(line)
    return regions


def _shell_pid_lines(text):
    """Line numbers of shell code computing with `$$`, `$BASHPID`, `$PPID`
    or a variable assigned one, in an arithmetic context."""
    lines = list(_shell_code_lines(text))
    names = set(_SHELL_PID_NAMES)
    changed = True
    while changed:
        changed = False
        alternatives = "|".join(re.escape(n) for n in sorted(names))
        value = (r"(?:\$\$|\$\{\$\}|\$(?:" + alternatives + r")\b|\$\{(?:" +
                 alternatives + r")\})")
        assign = re.compile(
            r"(?:^|[\s;&|(])(?:(?:local|readonly|export|declare(?:\s+-\w+)*)"
            r"\s+)?([A-Za-z_]\w*)=([\"']?)" + value + r"\2(?=\s|;|$)")
        for _, line in lines:
            for m in assign.finditer(line):
                if m.group(1) not in names:
                    names.add(m.group(1))
                    changed = True
    alternatives = "|".join(re.escape(n) for n in sorted(names))
    token = re.compile(r"\$\$|\$\{\$\}|(?<![\w])(?:" + alternatives +
                       r")\b")
    hits = set()
    for lineno, line in lines:
        if any(token.search(region)
               for region in _shell_arithmetic_regions(line)):
            hits.add(lineno)
    return hits


def check_pid_ports(files, read, exemptions=None, test_build_files=None):
    """docs/TESTING.md §6.4: a test computes no number from a process id.
    Under Bazel's linux-sandbox every test process has its own PID
    namespace, so concurrent runs see the same small pid (and parent pid,
    and main-thread id), while the network namespace is the host's: a port
    computed from one collides. A pid may name a file, a shared-memory
    segment or a log line (text), or be signalled and compared. Lines in
    `exemptions` ({(path, stripped line): reason}; by default the tree's
    own PID_EXEMPTIONS, read through `read`) compute with a pid for a
    stated reason other than a port; an exemption matching no finding is
    itself one. Returns (problems, number of test sources read)."""
    problems = []
    if exemptions is None:
        exemptions, problems = parse_pid_exemptions(
            read(PID_EXEMPTIONS) if PID_EXEMPTIONS in files else "")
    used = set()
    scanned = 0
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
                lineno = getattr(exc, "lineno", None)
                loc = f":{lineno}" if lineno else ""
                problems.append(f"{path}{loc}: cannot parse test source: "
                                f"{getattr(exc, 'msg', exc)}")
                continue
            # Every pid source names a _PID_HINT_RE word.
            hits = (_py_pid_lines(tree) if _PID_HINT_RE.search(text)
                    else set())
        elif not _PID_HINT_RE.search(text):
            continue
        elif path.endswith(SHELL_SUFFIXES):
            hits = _shell_pid_lines(text)
        else:
            hits = _c_pid_lines(path, text)
        source_lines = text.split("\n")
        for lineno in sorted(hits):
            key = (path, source_lines[lineno - 1].strip())
            if key in exemptions:
                used.add(key)
                continue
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
