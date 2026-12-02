"""Static lint for docs/TESTING.md §6.4 (no port from a process id), §6.7
(perf host qualification), §8.2 (e2e/soak failure artifact preservation)
and §8.5 (a sanitizer opt-out gives its reason).

    python3 tools/check_testing_rules.py [--base REV]   # from the root

Standard library only; no Bazel. Over the tracked BUILD / BUILD.bazel files
(outside third_party/):

1. Host qualification for `perf`-tagged targets (docs/TESTING.md §6.7):
   - Every `perf`-tagged C++ test target (`cc_test` or a rule whose `srcs`
     include C++ sources) must:
       (a) declare `//talOS/process:host_qualification` (or
           `:host_qualification` inside `talOS/process`) unconditionally in
           `deps` (in every `select(...)` branch when `select` is used);
       (b) reference `StallMeter` in its C++ source code (outside comments and
           string literals);
       (c) record both `"host_unqualified"` and `[HOST_UNQUALIFIED]` in its
           source (outside comments).
   - Any non-C++ `perf`-tagged target must record `[HOST_UNQUALIFIED]` in its
     source (outside comments and Python docstrings).

2. Failure artifact preservation for `e2e`- and `soak`-tagged targets and
   `talos_sim_test` rules (docs/TESTING.md §8.2):
   - `talOS/build/sim_check.py` itself must reference
     `TEST_UNDECLARED_OUTPUTS_DIR` outside comments and docstrings.
   - Every `talos_sim_test` rule satisfies §8.2 through `sim_check.py`.
   - Every other target carrying tag `"e2e"` or `"soak"` must, in its own
     test source(s) (excluding `talOS/build/sim_check.py`), either:
       (a) reference `TEST_UNDECLARED_OUTPUTS_DIR` outside comments and Python
           docstrings, or
       (b) include `talOS/build/sim_check.py` in `srcs` and call
           `sim_check.preserve_failure_artifacts(...)` or
           `sim_check.check(...)` (or `preserve_failure_artifacts(...)`
           imported from `sim_check`).

3. No number from a process id (docs/TESTING.md §6.4), over every tracked
   test source outside third_party/: a Python, C, C++, Objective-C, Java,
   JavaScript, TypeScript or shell file with `test`, `harness` or
   `fixture` in any path component (any case), or named in srcs, hdrs,
   data or main (literal or `glob`) of a test rule or `testonly` target.
   A process id is a call of `getpid`, `getppid`, `gettid`, `getpgrp`,
   `getpgid` or `getsid` (Python: also `get_native_id` and
   `current_process().pid`, in any module or under any alias,
   `X = os.getpid` included; C/C++: `syscall(SYS_getpid)` and its kin;
   JavaScript `process.pid`; Java `ProcessHandle.current().pid()`), shell
   `$$`, `$BASHPID` or `$PPID`, a variable assigned one, or a call of a
   function of the same file that returns one (Python: a `def`, method or
   lambda; C/C++: a function or a lambda bound to a name; a `return` of
   one from a function the lint cannot name is a finding). Refused,
   outside comments and strings:
   - a process id as an operand of an arithmetic operator (`+`, `%`, `<<`,
     ..., augmented and unary forms; through parentheses and integer
     casts), or in a shell arithmetic context (`$((...))`, `((...))`,
     `$[...]`, `let`, `expr`, a pipe to `bc` or `awk`);
   - one passed to a byte-order, seeding or division call (`htons`,
     `random.Random`, `srand`, `std::mt19937`, `divmod`, ...), used as the
     port of a `(host, pid)` tuple or after a `:` in an f-string or a
     template literal;
   - a pid function named without being called or bound (`&getpid`,
     `partial(os.getpid)`, `getattr(os, "getpid")`): what it reaches
     cannot be followed;
   - a read of the process's id from /proc: `/proc/self/stat` or
     `/proc/self/status` (`thread-self` too) named in code, or
     `/proc/self` passed to `readlink`, `realpath`, `Path`, ...
     (Python and C-family; not shell).
   Allowed: text (`str(pid)`, `std::to_string`, `"%d" % pid`, a stream
   `<< pid`, an f-string), signals and comparisons. A line computing with
   a pid for a reason other than a port is listed with its reason in
   tools/pid_arithmetic_exemptions.txt of the linted tree (none when it
   is absent); an entry matching no finding is a finding.
   Not seen: a pid that reaches a number through a call the lint does not
   list (`int(str(pid)[-3:])`), a container, or a function of another
   file that returns one; a helper
   only a non-test library names, or that a test reaches through a label
   the BUILD scan cannot resolve (a variable, a macro's own list). A test
   source that is not UTF-8, and a Python one that does not parse, is a
   finding: what the lint cannot read it cannot clear.

   No pid-derived shared name (§6.4, the same test sources): a value
   carrying a process id (a pid call, a variable or statement assigned
   from one, or a call of a function of the same file that returns one:
   Python as rule 3 follows it; C-family a function or a lambda bound to
   a name) set as TALOS_SHM_NAMESPACE, or put in a path under /tmp or
   /dev/shm, outside a function (Python: or, at module level, a file)
   that names TEST_TMPDIR. The variable's name and the directory may be
   literals or held in a variable of the same file (`NS =
   "TALOS_SHM_NAMESPACE"`, `d = "/tmp/"`, then `os.environ[NS]` or
   `d + s`); Python paths also through `os.path.join` and `Path`. A name
   is found once, where it is built: its later uses are not counted
   again. Not seen: a name, directory, key or pid helper defined in
   another file, a pid in a container or brace initializer (`v{getpid()}`),
   and a C-family helper the lint cannot name (an unbound lambda).
   Observing: a file passes
   while its hits equal its count in tools/pid_name_baseline.txt of the
   linted tree (none when it is absent), so a fixed hit lowers its line,
   and a line with no hit left fails. With `--base REV`, a line that the
   list at the merge base with REV lacks, or whose count has risen since,
   fails too, so the list only shrinks (a renamed file's line moves at
   its count or lower); without it, or when the merge base has no list,
   the comparison is not made and the summary says so.

4. A sanitizer opt-out gives its reason (docs/TESTING.md §8.5): every
   `no_asan`, `no_tsan` or `no_macos_sanitizer` string in a tracked BUILD,
   BUILD.bazel or .bzl file has a comment of five words or more (a word
   is two or more letters; three of them different words of four or
   more) on its line or directly above it (above it in its tag list, or above the line
   that opens the list, with only other items between). The rule's own
   leading comment does not count. A tag is written as its literal: a
   `+`, `%` or `.format` that can produce one, and a string that is its
   first or last three or more characters (`"no_"`, `"_tsan"`), are
   refused.

Fail-closed guarantees:
- BUILD/BUILD.bazel syntax errors, unreadable/non-UTF-8 files, unresolvable
  `tags` or `**kwargs` on test rules, and unresolvable `srcs`/`main` on
  `perf`/`e2e`/`soak` targets are reported as errors.
- `select(...)` in `tags` is unioned (so a tag in any branch triggers the
  rule); `select(...)` in `deps` is intersected (so a required dep must appear
  in every branch).

Prints each finding; exits 1 on any finding, 0 when every target complies.
"""

import ast
import fnmatch
import io
import os
import posixpath
import re
import subprocess
import sys
import tokenize

SIM_CHECK_PATH = "talOS/build/sim_check.py"
HOST_QUALIFICATION_DEP = "//talOS/process:host_qualification"
CPP_SUFFIXES = (".cc", ".cpp", ".cxx", ".mm")
SHELL_SUFFIXES = (".sh", ".bash")
CC_TEST_RULES = frozenset({"cc_test", "talos_cc_test"})
SIM_TEST_RULES = frozenset({"talos_sim_test"})
KNOWN_TEST_RULES = frozenset({
    "cc_test",
    "py_test",
    "sh_test",
    "js_test",
    "talos_cc_test",
    "talos_py_test",
    "talos_sim_test",
    "talos_graph_test",
    "manifest_sync_test",
})
STALL_METER_RE = re.compile(r"\bStallMeter\b")
HOST_UNQUALIFIED_MARKER = "[HOST_UNQUALIFIED]"
HOST_UNQUALIFIED_PROP = '"host_unqualified"'
UNDECLARED_OUTPUTS_ENV = "TEST_UNDECLARED_OUTPUTS_DIR"
PID_SOURCE_SUFFIXES = (".py", ".c", ".cc", ".cpp", ".cxx", ".h", ".hh",
                       ".hpp", ".m", ".mm", ".java", ".js", ".mjs", ".cjs",
                       ".ts", ".tsx", ".sh", ".bash")
# A path component holding one of these words marks a test or its helper.
_TEST_PATH_WORDS = ("test", "harness", "fixture")
# Attributes of a test rule or testonly target that name its files.
_TEST_FILE_ATTRS = ("srcs", "hdrs", "textual_hdrs", "data", "main")
_C_PREPROCESSED_SUFFIXES = (".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp",
                            ".m", ".mm")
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


class _Unresolvable:
    """Sentinel for a binding whose static value cannot be proven."""


_UNRESOLVABLE = _Unresolvable()


class _BoundExpr:
    """AST expression captured with the bindings active at definition time."""

    __slots__ = ("node", "env")

    def __init__(self, node, env):
        self.node = node
        self.env = env


class _AugBinding:
    """Augmented binding (`NAME += rhs` or `NAME |= rhs`)."""

    __slots__ = ("left", "right", "is_add")

    def __init__(self, left, right, is_add=True):
        self.left = left
        self.right = right
        self.is_add = is_add


def _is_build_file(path):
    return (not path.startswith("third_party/") and
            os.path.basename(path) in ("BUILD", "BUILD.bazel"))


def _eval_str_binding(val):
    if isinstance(val, _Unresolvable):
        return None
    if isinstance(val, _BoundExpr):
        return _eval_str(val.node, val.env)
    if isinstance(val, _AugBinding):
        if not val.is_add:
            return None
        left = _eval_str_binding(val.left)
        right = _eval_str_binding(val.right)
        if left is not None and right is not None:
            return left + right
        return None
    return None


def _eval_str(node, bindings):
    """Evaluates a static Starlark string expression, or returns None."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    if isinstance(node, ast.Name) and node.id in bindings:
        return _eval_str_binding(bindings[node.id])
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _eval_str(node.left, bindings)
        right = _eval_str(node.right, bindings)
        if left is not None and right is not None:
            return left + right
    return None


def _resolve_dict_binding(val):
    if isinstance(val, _BoundExpr):
        if isinstance(val.node, ast.Dict):
            return val.node, val.env
        if isinstance(val.node, ast.Name) and val.node.id in val.env:
            return _resolve_dict_binding(val.env[val.node.id])
    return None, None


def _resolve_dict(node, bindings):
    if isinstance(node, ast.Dict):
        return node, bindings
    if isinstance(node, ast.Name) and node.id in bindings:
        return _resolve_dict_binding(bindings[node.id])
    return None, None


def _call_rule_name(call):
    """Returns the rule/macro identifier for an ast.Call, or None."""
    if isinstance(call.func, ast.Name):
        return call.func.id
    if isinstance(call.func, ast.Attribute):
        return call.func.attr
    return None


def _is_test_rule(rule_name, test_rule_names):
    if not rule_name:
        return False
    return rule_name in test_rule_names or rule_name.endswith("_test")


def _possible_strings_binding(val):
    if isinstance(val, _Unresolvable):
        return set(), False
    if isinstance(val, _BoundExpr):
        return _possible_strings(val.node, val.env)
    if isinstance(val, _AugBinding):
        l_vals, l_ok = _possible_strings_binding(val.left)
        r_vals, r_ok = _possible_strings_binding(val.right)
        return l_vals | r_vals, l_ok and r_ok
    return set(), False


def _possible_strings(node, bindings):
    """Returns (set_of_strings, resolved_bool) for all string values a
    Starlark expression can produce (for `tags`).

    Unions branches of `select({...})`, dict `.get(...)` values, list
    concatenations, and conditionals so a tag appearing in any branch triggers
    the lint. Returns `(found_so_far, False)` when an opaque expression cannot
    be statically proven free of lane tags.
    """
    s = _eval_str(node, bindings)
    if s is not None:
        return {s}, True

    if isinstance(node, ast.Name):
        if node.id in bindings:
            return _possible_strings_binding(bindings[node.id])
        return set(), False

    if isinstance(node, (ast.List, ast.Tuple, ast.Set)):
        out = set()
        ok = True
        for elt in node.elts:
            vals, elt_ok = _possible_strings(elt, bindings)
            out |= vals
            ok = ok and elt_ok
        return out, ok

    if isinstance(node, ast.Dict):
        out = set()
        ok = True
        for val in node.values:
            vals, val_ok = _possible_strings(val, bindings)
            out |= vals
            ok = ok and val_ok
        return out, ok

    if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.BitOr)):
        l_vals, l_ok = _possible_strings(node.left, bindings)
        r_vals, r_ok = _possible_strings(node.right, bindings)
        return l_vals | r_vals, l_ok and r_ok

    if isinstance(node, ast.IfExp):
        b_vals, b_ok = _possible_strings(node.body, bindings)
        e_vals, e_ok = _possible_strings(node.orelse, bindings)
        return b_vals | e_vals, b_ok and e_ok

    if isinstance(node, ast.ListComp):
        comp_bindings = dict(bindings)
        for gen in node.generators:
            for target_node in ast.walk(gen.target):
                if isinstance(target_node, ast.Name):
                    comp_bindings[target_node.id] = _UNRESOLVABLE
        return _possible_strings(node.elt, comp_bindings)

    if isinstance(node, ast.Call):
        # select({...}) -> union of all branch values.
        if (isinstance(node.func, ast.Name) and node.func.id == "select" and
                len(node.args) == 1 and not node.keywords):
            dict_node, dict_env = _resolve_dict(node.args[0], bindings)
            if dict_node is not None:
                return _possible_strings(dict_node, dict_env)
            return set(), False
        # DICT.get(key[, default]) -> union of all dict values and default.
        if (isinstance(node.func, ast.Attribute) and node.func.attr == "get"
                and not node.keywords and 1 <= len(node.args) <= 2):
            dict_node, dict_env = _resolve_dict(node.func.value, bindings)
            if dict_node is not None:
                vals, ok = _possible_strings(dict_node, dict_env)
                if len(node.args) == 2:
                    d_vals, d_ok = _possible_strings(node.args[1], bindings)
                    vals |= d_vals
                    ok = ok and d_ok
                return vals, ok
        return set(), False

    return set(), False


def _guaranteed_strings_binding(val):
    if isinstance(val, _Unresolvable):
        return set()
    if isinstance(val, _BoundExpr):
        return _guaranteed_strings(val.node, val.env)
    if isinstance(val, _AugBinding):
        if not val.is_add:
            return set()
        return (_guaranteed_strings_binding(val.left) |
                _guaranteed_strings_binding(val.right))
    return set()


def _guaranteed_strings(node, bindings):
    """Returns the set of strings guaranteed to be present in a Starlark list
    expression (for `deps`).

    Intersects branches of `select({...})` so a required dep placed in only
    one branch fails closed. Unknown/dynamic expressions yield an empty set.
    """
    if isinstance(node, (ast.List, ast.Tuple)):
        out = set()
        for elt in node.elts:
            val = _eval_str(elt, bindings)
            if val is not None:
                out.add(val)
        return out

    if isinstance(node, ast.Name):
        if node.id in bindings:
            return _guaranteed_strings_binding(bindings[node.id])
        return set()

    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        return (_guaranteed_strings(node.left, bindings) |
                _guaranteed_strings(node.right, bindings))

    if isinstance(node, ast.Call):
        if (isinstance(node.func, ast.Name) and node.func.id == "select" and
                len(node.args) == 1 and not node.keywords):
            dict_node, dict_env = _resolve_dict(node.args[0], bindings)
            if dict_node is None or not dict_node.values:
                return set()
            if any(k is None for k in dict_node.keys):
                return set()
            branch_sets = [
                _guaranteed_strings(val, dict_env)
                for val in dict_node.values
            ]
            return set.intersection(*branch_sets) if branch_sets else set()

    return set()


def _resolve_string_list_binding(val):
    if isinstance(val, _Unresolvable):
        return None
    if isinstance(val, _BoundExpr):
        return _resolve_string_list(val.node, val.env)
    if isinstance(val, _AugBinding):
        if not val.is_add:
            return None
        left = _resolve_string_list_binding(val.left)
        right = _resolve_string_list_binding(val.right)
        if left is not None and right is not None:
            return left + right
        return None
    return None


def _resolve_string_list(node, bindings):
    """Resolves a static list of strings (supporting `Name` and `+`), or
    returns None if any element or container cannot be resolved statically."""
    if isinstance(node, (ast.List, ast.Tuple)):
        out = []
        for elt in node.elts:
            val = _eval_str(elt, bindings)
            if val is None:
                return None
            out.append(val)
        return out
    if isinstance(node, ast.Name):
        if node.id in bindings:
            return _resolve_string_list_binding(bindings[node.id])
        return None
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _resolve_string_list(node.left, bindings)
        right = _resolve_string_list(node.right, bindings)
        if left is not None and right is not None:
            return left + right
        return None
    return None


def _normalize_dep_label(package, label):
    """Normalizes a Bazel dep label to canonical `//pkg:target` form."""
    if label.startswith("@talos//"):
        label = label[len("@talos"):]
    if label.startswith("@"):
        return label
    if label.startswith("//"):
        body = label[2:]
        if ":" in body:
            pkg, target = body.split(":", 1)
            return f"//{pkg}:{target}"
        target = posixpath.basename(body)
        return f"//{body}:{target}"
    if label.startswith(":"):
        return f"//{package}:{label[1:]}"
    return f"//{package}:{label}"


def _normalize_src_path(package, src):
    """Workspace-relative path for a file label in `srcs`/`main`, or None."""
    if not src:
        return None
    if src.startswith("@talos//"):
        src = src[len("@talos"):]
    if src.startswith("@"):
        return None
    if src.startswith("//"):
        body = src[2:]
        if ":" in body:
            target_pkg, name = body.split(":", 1)
            candidate = posixpath.join(target_pkg, name) if target_pkg else name
        else:
            candidate = body
    else:
        rel = src[1:] if src.startswith(":") else src
        if not rel:
            return None
        candidate = posixpath.join(package, rel) if package else rel
    norm = posixpath.normpath(candidate)
    if norm in ("", ".") or norm == ".." or norm.startswith("../"):
        return None
    return norm


def _is_ident_char(ch):
    return (ch == "_" or ("a" <= ch <= "z") or ("A" <= ch <= "Z") or
            ("0" <= ch <= "9"))


def strip_cpp(text, strip_strings=False):
    """Strips C/C++ comments (and optionally string/char literals) while
    preserving newlines, handling raw string literals R\"delim(...)delim\" and
    C++14 numeric digit separators (1'000)."""
    out = []
    i = 0
    n = len(text)
    while i < n:
        ch = text[i]
        # Line comment //
        if ch == "/" and i + 1 < n and text[i + 1] == "/":
            i += 2
            while i < n and text[i] != "\n":
                i += 1
            out.append(" ")
            continue
        # Block comment /* ... */
        if ch == "/" and i + 1 < n and text[i + 1] == "*":
            i += 2
            while i + 1 < n and not (text[i] == "*" and text[i + 1] == "/"):
                if text[i] == "\n":
                    out.append("\n")
                i += 1
            i = min(n, i + 2)
            out.append(" ")
            continue
        # Identifier or raw string literal [u8|u|U|L]R"delim(...)delim"
        if ch == "_" or ("a" <= ch <= "z") or ("A" <= ch <= "Z"):
            j = i + 1
            while j < n and _is_ident_char(text[j]):
                j += 1
            ident = text[i:j]
            if (ident in ("R", "u8R", "uR", "UR", "LR") and j < n and
                    text[j] == '"'):
                k = j + 1
                while k < n and text[k] not in ("(", "\\", "\n", " ", "\t"):
                    k += 1
                if k < n and text[k] == "(":
                    delim = text[j + 1:k]
                    end_seq = ")" + delim + '"'
                    end = text.find(end_seq, k + 1)
                    end_idx = n if end == -1 else end + len(end_seq)
                    chunk = text[i:end_idx]
                    if strip_strings:
                        out.append("\n" * chunk.count("\n") + " ")
                    else:
                        out.append(chunk)
                    i = end_idx
                    continue
            out.append(ident)
            i = j
            continue
        # pp-number (consumes C++14 digit separators such as 1'000'000).
        nxt = text[i + 1] if i + 1 < n else ""
        if ("0" <= ch <= "9") or (ch == "." and "0" <= nxt <= "9"):
            start = i
            if ch == ".":
                i += 1
            i += 1
            while i < n:
                c = text[i]
                c_next = text[i + 1] if i + 1 < n else ""
                if c == "'" and c_next and _is_ident_char(c_next):
                    i += 2
                    continue
                if c in ("e", "E", "p", "P") and c_next in ("+", "-"):
                    i += 2
                    continue
                if _is_ident_char(c) or c == ".":
                    i += 1
                    continue
                break
            out.append(text[start:i])
            continue
        # Normal string or char literal
        if ch in ('"', "'"):
            quote = ch
            j = i + 1
            while j < n:
                if text[j] == "\\" and j + 1 < n:
                    j += 2
                    continue
                if text[j] == quote:
                    j += 1
                    break
                if text[j] == "\n":
                    break
                j += 1
            chunk = text[i:j]
            if strip_strings:
                out.append("\n" * chunk.count("\n") + " ")
            else:
                out.append(chunk)
            i = j
            continue
        out.append(ch)
        i += 1
    return "".join(out)


def _docstring_nodes(tree):
    """Returns the set of ast.Constant nodes that serve as Python docstrings."""
    docs = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef,
                             ast.AsyncFunctionDef)):
            if (node.body and isinstance(node.body[0], ast.Expr) and
                    isinstance(node.body[0].value, ast.Constant) and
                    isinstance(node.body[0].value.value, str)):
                docs.add(node.body[0].value)
    return docs


def _py_non_docstring_strings(tree):
    """Yields every non-docstring string constant value in a Python AST."""
    docs = _docstring_nodes(tree)
    for node in ast.walk(tree):
        if (isinstance(node, ast.Constant) and isinstance(node.value, str) and
                node not in docs):
            yield node.value


def _py_calls_sim_check_preservation(tree):
    """True when a Python module calls `sim_check.preserve_failure_artifacts`,
    `sim_check.check`, or an imported `preserve_failure_artifacts`."""
    sim_check_aliases = {"sim_check"}
    direct_helpers = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            mod = node.module or ""
            if mod == "talOS.build" or mod.endswith(".build"):
                for alias in node.names:
                    if alias.name == "sim_check":
                        sim_check_aliases.add(alias.asname or alias.name)
            elif mod.endswith("sim_check"):
                for alias in node.names:
                    if alias.name in ("preserve_failure_artifacts", "check"):
                        direct_helpers.add(alias.asname or alias.name)
        elif isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name == "sim_check" or alias.name.endswith(".sim_check"):
                    sim_check_aliases.add(alias.asname or alias.name)

    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if isinstance(func, ast.Attribute):
            if func.attr == "preserve_failure_artifacts":
                if (isinstance(func.value, ast.Name) and
                        func.value.id in sim_check_aliases):
                    return True
            elif func.attr == "check":
                if (isinstance(func.value, ast.Name) and
                        func.value.id in sim_check_aliases):
                    return True
        elif isinstance(func, ast.Name) and func.id in direct_helpers:
            return True
    return False


def _sim_check_preserves_artifacts(files_set, read):
    """Verifies that talOS/build/sim_check.py itself preserves artifacts under
    TEST_UNDECLARED_OUTPUTS_DIR."""
    if SIM_CHECK_PATH not in files_set:
        return False, f"{SIM_CHECK_PATH}: missing from workspace"
    try:
        text = read(SIM_CHECK_PATH)
    except (OSError, UnicodeDecodeError) as exc:
        return False, f"{SIM_CHECK_PATH}: cannot read file: {exc}"
    try:
        tree = ast.parse(text, filename=SIM_CHECK_PATH)
    except SyntaxError as exc:
        return False, f"{SIM_CHECK_PATH}: cannot parse Python: {exc.msg}"
    has_env = any(
        UNDECLARED_OUTPUTS_ENV in s for s in _py_non_docstring_strings(tree)
    )
    fn_names = {
        node.name for node in tree.body if isinstance(node, ast.FunctionDef)
    }
    if not has_env or "preserve_failure_artifacts" not in fn_names:
        return (
            False,
            f"{SIM_CHECK_PATH}: must preserve failure artifacts under "
            f"{UNDECLARED_OUTPUTS_ENV} in preserve_failure_artifacts()",
        )
    return True, None


def _source_mentions_marker(path, text, marker, allow_sim_check=False):
    """Checks one source file for `marker` (outside comments & Python
    docstrings), and optionally for a sim_check preservation call.

    Returns (matched_bool, error_or_None).
    """
    if path.endswith(".py"):
        try:
            tree = ast.parse(text, filename=path)
        except SyntaxError as exc:
            return False, f"{path}:{exc.lineno or 1}: cannot parse Python: {exc.msg}"
        if any(marker in s for s in _py_non_docstring_strings(tree)):
            return True, None
        if allow_sim_check and _py_calls_sim_check_preservation(tree):
            return True, None
        return False, None

    if path.endswith(CPP_SUFFIXES + (".h", ".hpp")):
        no_comments = strip_cpp(text, strip_strings=False)
        return marker in no_comments, None

    if path.endswith(SHELL_SUFFIXES):
        for line in text.splitlines():
            code = line.split("#", 1)[0]
            if marker in code:
                return True, None
        return False, None

    # Generic fallback (e.g., JS/TS): strip C-style comments.
    no_comments = strip_cpp(text, strip_strings=False)
    return marker in no_comments, None


def _check_perf_target(label, build_path, lineno, is_cpp, kws, package,
                       bindings, files_set, read, default_srcs=None):
    """Checks a `perf`-tagged target against docs/TESTING.md §6.7."""
    problems = []

    if default_srcs and "srcs" not in kws and "main" not in kws:
        srcs, src_err = list(default_srcs), None
    else:
        srcs, src_err = _extract_target_sources(
            label, build_path, lineno, kws, package, bindings)
    if src_err:
        problems.append(src_err)
        return problems

    if not is_cpp:
        is_cpp = any(s.endswith(CPP_SUFFIXES) for s in srcs)

    if is_cpp:
        deps_node = kws.get("deps")
        guaranteed = (
            _guaranteed_strings(deps_node, bindings)
            if deps_node is not None else set()
        )
        normalized_deps = {
            _normalize_dep_label(package, d) for d in guaranteed
        }
        if HOST_QUALIFICATION_DEP not in normalized_deps:
            problems.append(
                f"{build_path}:{lineno}: {label} (perf) must unconditionally "
                f"depend on {HOST_QUALIFICATION_DEP} (docs/TESTING.md §6.7)"
            )

        has_stall_meter = False
        has_marker = False
        has_prop = False
        for src in srcs:
            if src not in files_set:
                problems.append(
                    f"{build_path}:{lineno}: {label} (perf) source {src} "
                    f"not found in workspace"
                )
                continue
            try:
                text = read(src)
            except (OSError, UnicodeDecodeError) as exc:
                problems.append(f"{src}: cannot read source: {exc}")
                continue
            code_only = strip_cpp(text, strip_strings=True)
            no_comments = strip_cpp(text, strip_strings=False)
            if STALL_METER_RE.search(code_only):
                has_stall_meter = True
            if HOST_UNQUALIFIED_MARKER in no_comments:
                has_marker = True
            if HOST_UNQUALIFIED_PROP in no_comments:
                has_prop = True
        if not has_stall_meter:
            problems.append(
                f"{build_path}:{lineno}: {label} (perf) must use StallMeter "
                f"in its source (docs/TESTING.md §6.7)"
            )
        if not has_marker or not has_prop:
            missing = []
            if not has_marker:
                missing.append(HOST_UNQUALIFIED_MARKER)
            if not has_prop:
                missing.append(HOST_UNQUALIFIED_PROP)
            problems.append(
                f"{build_path}:{lineno}: {label} (perf) must record "
                f"{' and '.join(missing)} on host stall (docs/TESTING.md §6.7)"
            )
        return problems

    # Non-C++ perf target: must record [HOST_UNQUALIFIED].
    has_marker = False
    for src in srcs:
        if src not in files_set:
            problems.append(
                f"{build_path}:{lineno}: {label} (perf) source {src} "
                f"not found in workspace"
            )
            continue
        try:
            text = read(src)
        except (OSError, UnicodeDecodeError) as exc:
            problems.append(f"{src}: cannot read source: {exc}")
            continue
        matched, err = _source_mentions_marker(
            src, text, HOST_UNQUALIFIED_MARKER)
        if err:
            problems.append(err)
        elif matched:
            has_marker = True
    if not has_marker:
        problems.append(
            f"{build_path}:{lineno}: {label} (perf) must record "
            f"{HOST_UNQUALIFIED_MARKER} on host stall (docs/TESTING.md §6.7)"
        )
    return problems


def _extract_target_sources(label, build_path, lineno, kws, package, bindings):
    """Returns ([workspace_relative_src, ...], error_or_None)."""
    srcs = []
    if "srcs" in kws:
        raw = _resolve_string_list(kws["srcs"], bindings)
        if raw is None:
            return [], (
                f"{build_path}:{lineno}: {label}: srcs must be statically "
                f"resolvable"
            )
        for item in raw:
            norm = _normalize_src_path(package, item)
            if norm is not None and norm not in srcs:
                srcs.append(norm)
    if "main" in kws:
        main_val = _eval_str(kws["main"], bindings)
        if main_val is None:
            return [], (
                f"{build_path}:{lineno}: {label}: main must be a static string"
            )
        norm = _normalize_src_path(package, main_val)
        if norm is not None and norm not in srcs:
            srcs.append(norm)
    if not srcs:
        return [], (
            f"{build_path}:{lineno}: {label}: declares no resolvable source "
            f"files"
        )
    return srcs, None


def _check_e2e_target(label, build_path, lineno, kws, package, bindings,
                      files_set, read, sim_check_ok, sim_check_err):
    """Checks an `e2e`- or `soak`-tagged target against docs/TESTING.md §8.2."""
    problems = []
    srcs, src_err = _extract_target_sources(
        label, build_path, lineno, kws, package, bindings)
    if src_err:
        problems.append(src_err)
        return problems

    uses_sim_check_src = SIM_CHECK_PATH in srcs
    own_srcs = [s for s in srcs if s != SIM_CHECK_PATH]
    if not own_srcs:
        # Target directly runs sim_check.py as its sole source.
        if not sim_check_ok:
            problems.append(
                f"{build_path}:{lineno}: {label} (e2e): {sim_check_err}"
            )
        return problems

    preserved = False
    delegated_to_sim_check = False
    for src in own_srcs:
        if src not in files_set:
            problems.append(
                f"{build_path}:{lineno}: {label} (e2e) source {src} "
                f"not found in workspace"
            )
            continue
        try:
            text = read(src)
        except (OSError, UnicodeDecodeError) as exc:
            problems.append(f"{src}: cannot read source: {exc}")
            continue
        direct, err = _source_mentions_marker(
            src, text, UNDECLARED_OUTPUTS_ENV, allow_sim_check=False)
        if err:
            problems.append(err)
            continue
        if direct:
            preserved = True
            continue
        if uses_sim_check_src:
            via_sim, err = _source_mentions_marker(
                src, text, UNDECLARED_OUTPUTS_ENV, allow_sim_check=True)
            if err:
                problems.append(err)
            elif via_sim:
                delegated_to_sim_check = True

    if delegated_to_sim_check and not sim_check_ok:
        problems.append(
            f"{build_path}:{lineno}: {label} (e2e) delegates to "
            f"{SIM_CHECK_PATH}, but {sim_check_err}"
        )
        return problems

    if not preserved and not delegated_to_sim_check:
        problems.append(
            f"{build_path}:{lineno}: {label} (e2e) must preserve failure "
            f"artifacts under {UNDECLARED_OUTPUTS_ENV} (directly or via "
            f"sim_check.preserve_failure_artifacts / sim_check.check; "
            f"docs/TESTING.md §8.2)"
        )
    return problems


class _BuildState:
    """Statement-order evaluation state for one BUILD file."""

    def __init__(self, path, package, files_set, read, sim_check_ok,
                 sim_check_err):
        self.path = path
        self.package = package
        self.files_set = files_set
        self.read = read
        self.sim_check_ok = sim_check_ok
        self.sim_check_err = sim_check_err
        self.bindings = {}
        self.alias_group = {}
        self.next_alias_id = 1
        self.contained_names = {}
        self.cc_names = set(CC_TEST_RULES)
        self.sim_names = set(SIM_TEST_RULES)
        self.test_rule_names = set(KNOWN_TEST_RULES)
        self.problems = []
        self.perf_count = 0
        self.e2e_count = 0

    def clone_scope(self):
        copy = _BuildState(
            self.path, self.package, self.files_set, self.read,
            self.sim_check_ok, self.sim_check_err,
        )
        copy.bindings = dict(self.bindings)
        copy.alias_group = dict(self.alias_group)
        copy.next_alias_id = self.next_alias_id
        copy.contained_names = {
            k: set(v) for k, v in self.contained_names.items()
        }
        copy.cc_names = set(self.cc_names)
        copy.sim_names = set(self.sim_names)
        copy.test_rule_names = set(self.test_rule_names)
        return copy

    def merge_results(self, other):
        self.problems.extend(other.problems)
        self.perf_count += other.perf_count
        self.e2e_count += other.e2e_count

    def discard_rule_aliases(self, name):
        self.cc_names.discard(name)
        self.sim_names.discard(name)
        self.test_rule_names.discard(name)

    def alloc_alias_id(self):
        gid = self.next_alias_id
        self.next_alias_id += 1
        return gid

    def alias_members(self, name):
        gid = self.alias_group.get(name)
        if gid is None:
            return {name}
        return {k for k, v in self.alias_group.items() if v == gid}

    def invalidate_with_aliases(self, name, include_self=True,
                                include_contained=False):
        """Marks `name`'s alias group (and optionally embedded container refs)
        as `_UNRESOLVABLE`, returning all affected variable names."""
        visited = set()
        queue = list(self.alias_members(name))
        if include_contained:
            for member in list(queue):
                queue.extend(self.contained_names.get(member, ()))
        while queue:
            cur = queue.pop()
            if cur in visited:
                continue
            visited.add(cur)
            for member in self.alias_members(cur):
                if member not in visited:
                    queue.append(member)
            if include_contained:
                for inner in self.contained_names.get(cur, ()):
                    if inner not in visited:
                        queue.append(inner)
        affected = set()
        for var in visited:
            if not include_self and var == name:
                continue
            self.bindings[var] = _UNRESOLVABLE
            self.discard_rule_aliases(var)
            affected.add(var)
        return affected


MUTATING_METHODS = frozenset({
    "append",
    "extend",
    "insert",
    "pop",
    "remove",
    "clear",
    "update",
    "setdefault",
})


def _expr_ref_names(node):
    """Variable names referenced in an expression (skipping bare Call.func
    names like `dict(...)` so rule/builtin names do not pollute aliases)."""
    if node is None:
        return set()
    skip = set()
    for n in ast.walk(node):
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Name):
            skip.add(id(n.func))
    return {
        n.id for n in ast.walk(node)
        if isinstance(n, ast.Name) and id(n) not in skip
    }


def _container_ref_names(node):
    """Variable names embedded inside expressions that may hold or alias
    mutable containers (literals, BinOp, IfExp, comprehensions, Call)."""
    if isinstance(node, (ast.List, ast.Tuple, ast.Set, ast.Dict,
                         ast.ListComp, ast.SetComp, ast.DictComp,
                         ast.IfExp, ast.Call)):
        return _expr_ref_names(node)
    if isinstance(node, ast.BinOp) and isinstance(
        node.op, (ast.Add, ast.BitOr, ast.Mult)
    ):
        return (
            _container_ref_names(node.left) | _container_ref_names(node.right)
            | (_expr_ref_names(node.left)
               if isinstance(node.left, (ast.Name, ast.Subscript)) else set())
            | (_expr_ref_names(node.right)
               if isinstance(node.right, (ast.Name, ast.Subscript)) else set())
        )
    return set()


def _subscript_root_name(node):
    cur = node
    while isinstance(cur, ast.Subscript):
        cur = cur.value
    return cur.id if isinstance(cur, ast.Name) else None


def _apply_load(call, state):
    """Registers test-rule aliases introduced by a Starlark `load(...)` call."""
    for arg in call.args[1:]:
        if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
            sym = arg.value
            if sym in CC_TEST_RULES:
                state.cc_names.add(sym)
                state.test_rule_names.add(sym)
            elif sym in SIM_TEST_RULES:
                state.sim_names.add(sym)
                state.test_rule_names.add(sym)
            elif sym in KNOWN_TEST_RULES or sym.endswith("_test"):
                state.test_rule_names.add(sym)
    for kw in call.keywords:
        if not (kw.arg and isinstance(kw.value, ast.Constant) and
                isinstance(kw.value.value, str)):
            continue
        orig = kw.value.value
        local = kw.arg
        state.discard_rule_aliases(local)
        state.bindings.pop(local, None)
        if orig in CC_TEST_RULES:
            state.cc_names.add(local)
            state.test_rule_names.add(local)
        elif orig in SIM_TEST_RULES:
            state.sim_names.add(local)
            state.test_rule_names.add(local)
        elif orig in KNOWN_TEST_RULES or orig.endswith("_test"):
            state.test_rule_names.add(local)


def _check_call(call, state):
    if isinstance(call.func, ast.Name) and call.func.id == "load":
        _apply_load(call, state)
        return

    rule_name = _call_rule_name(call)
    lineno = getattr(call, "lineno", 1)
    kws = {kw.arg: kw.value for kw in call.keywords if kw.arg is not None}
    star_kwargs = [kw.value for kw in call.keywords if kw.arg is None]

    name_val = (
        _eval_str(kws["name"], state.bindings)
        if "name" in kws else None
    )
    target_name = name_val or f"<dynamic:line{lineno}>"
    label = (
        f"//{state.package}:{target_name}"
        if state.package else f"//:{target_name}"
    )

    is_sim_test = rule_name in state.sim_names
    if is_sim_test:
        # talos_sim_test implicitly tags its underlying py_test with "e2e"
        # and runs talOS/build/sim_check.py. Still fall through so dynamic
        # tags/**kwargs or explicit "perf" tags are checked.
        state.e2e_count += 1
        if not state.sim_check_ok:
            state.problems.append(
                f"{state.path}:{lineno}: {label} (talos_sim_test): "
                f"{state.sim_check_err}"
            )

    possible_tags = set()
    tags_resolved = True
    if "tags" in kws:
        t_vals, t_ok = _possible_strings(kws["tags"], state.bindings)
        possible_tags |= t_vals
        tags_resolved = tags_resolved and t_ok
    for kw_node in star_kwargs:
        k_vals, k_ok = _possible_strings(kw_node, state.bindings)
        possible_tags |= k_vals
        tags_resolved = tags_resolved and k_ok

    if not tags_resolved and _is_test_rule(rule_name, state.test_rule_names):
        state.problems.append(
            f"{state.path}:{lineno}: {label}: tags/kwargs on test rule "
            f"{rule_name} must be statically resolvable"
        )

    if "perf" in possible_tags:
        state.perf_count += 1
        default_srcs = [SIM_CHECK_PATH] if is_sim_test else None
        state.problems.extend(_check_perf_target(
            label, state.path, lineno, rule_name in state.cc_names, kws,
            state.package, state.bindings, state.files_set, state.read,
            default_srcs=default_srcs,
        ))

    if not is_sim_test and ("e2e" in possible_tags or "soak" in possible_tags):
        state.e2e_count += 1
        state.problems.extend(_check_e2e_target(
            label, state.path, lineno, kws, state.package, state.bindings,
            state.files_set, state.read, state.sim_check_ok,
            state.sim_check_err,
        ))


def _iter_calls_postorder(node):
    for child in ast.iter_child_nodes(node):
        yield from _iter_calls_postorder(child)
    if isinstance(node, ast.Call):
        yield node


def _walk_expr_calls(expr, state):
    """Checks all calls in `expr` in Starlark evaluation order (arguments
    before enclosing call) and applies any mutating method calls, returning
    the set of variable names modified."""
    modified = set()
    for call in _iter_calls_postorder(expr):
        _check_call(call, state)
        modified |= _apply_mutating_call(call, state)
    return modified


def _apply_assign(targets, value, state):
    snap_env = dict(state.bindings)
    prev_cc = set(state.cc_names)
    prev_sim = set(state.sim_names)
    prev_test = set(state.test_rule_names)

    alias_of = None
    if isinstance(value, ast.Name):
        alias_of = value.id
    elif isinstance(value, ast.Attribute):
        alias_of = value.attr

    alias_source = None
    if isinstance(value, ast.Name):
        alias_source = value.id
    elif isinstance(value, ast.Subscript):
        alias_source = _subscript_root_name(value)

    contained = _container_ref_names(value)
    shared_gid = None
    if alias_source is not None:
        shared_gid = state.alias_group.get(alias_source)
        if shared_gid is None:
            shared_gid = state.alloc_alias_id()
            state.alias_group[alias_source] = shared_gid

    modified = set()
    for target in targets:
        if isinstance(target, ast.Name):
            tid = target.id
            modified.add(tid)
            state.bindings[tid] = _BoundExpr(value, snap_env)
            if shared_gid is not None:
                state.alias_group[tid] = shared_gid
            else:
                state.alias_group[tid] = state.alloc_alias_id()
            if contained:
                state.contained_names[tid] = set(contained)
            else:
                state.contained_names.pop(tid, None)
            state.discard_rule_aliases(tid)
            if alias_of:
                if alias_of in prev_cc:
                    state.cc_names.add(tid)
                    state.test_rule_names.add(tid)
                if alias_of in prev_sim:
                    state.sim_names.add(tid)
                    state.test_rule_names.add(tid)
                if alias_of in prev_test or alias_of.endswith("_test"):
                    state.test_rule_names.add(tid)
        elif isinstance(target, ast.Subscript):
            root = _subscript_root_name(target)
            if root:
                modified |= state.invalidate_with_aliases(
                    root, include_self=True, include_contained=True)
                inserted = _expr_ref_names(value)
                if inserted:
                    state.contained_names.setdefault(root, set()).update(
                        inserted)
        else:
            for node in ast.walk(target):
                if isinstance(node, ast.Name):
                    modified.add(node.id)
                    state.bindings[node.id] = _UNRESOLVABLE
                    state.alias_group[node.id] = state.alloc_alias_id()
                    state.contained_names.pop(node.id, None)
                    state.discard_rule_aliases(node.id)
    return modified


def _apply_aug_assign(target, op, value, state):
    snap_env = dict(state.bindings)
    modified = set()
    if isinstance(target, ast.Name):
        tid = target.id
        modified.add(tid)
        state.discard_rule_aliases(tid)
        if isinstance(op, (ast.Add, ast.BitOr)):
            prev = state.bindings.get(tid, _UNRESOLVABLE)
            state.bindings[tid] = _AugBinding(
                prev, _BoundExpr(value, snap_env),
                is_add=isinstance(op, ast.Add),
            )
            # In Starlark, `A += [...]` mutates a list in place, so any
            # variable aliased to `tid` (or embedded in an aliased container)
            # may observe the mutation.
            modified |= state.invalidate_with_aliases(
                tid, include_self=False, include_contained=True)
            inserted = _expr_ref_names(value)
            if inserted:
                state.contained_names.setdefault(tid, set()).update(inserted)
        else:
            modified |= state.invalidate_with_aliases(
                tid, include_self=True, include_contained=True)
    elif isinstance(target, ast.Subscript):
        root = _subscript_root_name(target)
        if root:
            modified |= state.invalidate_with_aliases(
                root, include_self=True, include_contained=True)
            inserted = _expr_ref_names(value)
            if inserted:
                state.contained_names.setdefault(root, set()).update(inserted)
    return modified


def _apply_mutating_call(expr, state):
    """Tracks in-place list/dict mutations like `TAGS.append('perf')`,
    including across variable aliases and subscripted containers."""
    if not isinstance(expr, ast.Call):
        return set()
    func = expr.func
    if not isinstance(func, ast.Attribute):
        return set()
    method = func.attr
    if method not in MUTATING_METHODS:
        return set()
    inserted = set()
    for arg in expr.args:
        inserted |= _expr_ref_names(arg)
    for kw in expr.keywords:
        inserted |= _expr_ref_names(kw.value)
    if isinstance(func.value, ast.Name):
        target = func.value.id
        if target not in state.bindings and target not in state.alias_group:
            return set()
        if (method in ("append", "extend") and len(expr.args) == 1
                and not expr.keywords and target in state.bindings):
            snap_env = dict(state.bindings)
            state.bindings[target] = _AugBinding(
                state.bindings[target], _BoundExpr(expr.args[0], snap_env),
                is_add=True,
            )
            modified = {target}
            modified |= state.invalidate_with_aliases(
                target, include_self=False, include_contained=True)
            if inserted:
                state.contained_names.setdefault(target, set()).update(inserted)
            return modified
        modified = state.invalidate_with_aliases(
            target, include_self=True, include_contained=True)
        if inserted:
            state.contained_names.setdefault(target, set()).update(inserted)
        return modified
    if isinstance(func.value, ast.Subscript):
        root = _subscript_root_name(func.value)
        if root and (root in state.bindings or root in state.alias_group):
            modified = state.invalidate_with_aliases(
                root, include_self=True, include_contained=True)
            if inserted:
                state.contained_names.setdefault(root, set()).update(inserted)
            return modified
    return set()


def _walk_statements(stmts, state):
    """Evaluates BUILD statements in source order, returning names modified."""
    modified = set()
    for stmt in stmts:
        if isinstance(stmt, ast.Expr):
            modified |= _walk_expr_calls(stmt.value, state)
        elif isinstance(stmt, ast.Assign):
            for target in stmt.targets:
                modified |= _walk_expr_calls(target, state)
            modified |= _walk_expr_calls(stmt.value, state)
            modified |= _apply_assign(stmt.targets, stmt.value, state)
        elif isinstance(stmt, ast.AugAssign):
            modified |= _walk_expr_calls(stmt.target, state)
            modified |= _walk_expr_calls(stmt.value, state)
            modified |= _apply_aug_assign(
                stmt.target, stmt.op, stmt.value, state)
        elif isinstance(stmt, ast.AnnAssign):
            modified |= _walk_expr_calls(stmt.target, state)
            if stmt.value is not None:
                modified |= _walk_expr_calls(stmt.value, state)
                modified |= _apply_assign([stmt.target], stmt.value, state)
        elif isinstance(stmt, ast.For):
            modified |= _walk_expr_calls(stmt.iter, state)
            loop_state = state.clone_scope()
            for node in ast.walk(stmt.target):
                if isinstance(node, ast.Name):
                    loop_state.bindings[node.id] = _UNRESOLVABLE
                    loop_state.discard_rule_aliases(node.id)
                    modified.add(node.id)
            inner_mod = _walk_statements(stmt.body, loop_state)
            inner_mod |= _walk_statements(stmt.orelse, loop_state)
            state.merge_results(loop_state)
            for name in inner_mod:
                modified |= state.invalidate_with_aliases(
                    name, include_self=True)
        elif isinstance(stmt, ast.If):
            modified |= _walk_expr_calls(stmt.test, state)
            then_state = state.clone_scope()
            else_state = state.clone_scope()
            inner_mod = _walk_statements(stmt.body, then_state)
            inner_mod |= _walk_statements(stmt.orelse, else_state)
            state.merge_results(then_state)
            state.merge_results(else_state)
            for name in inner_mod:
                modified |= state.invalidate_with_aliases(
                    name, include_self=True)
        elif isinstance(stmt, ast.FunctionDef):
            fn_state = state.clone_scope()
            for arg in (stmt.args.posonlyargs + stmt.args.args +
                        stmt.args.kwonlyargs):
                fn_state.bindings[arg.arg] = _UNRESOLVABLE
                fn_state.discard_rule_aliases(arg.arg)
            if stmt.args.vararg:
                fn_state.bindings[stmt.args.vararg.arg] = _UNRESOLVABLE
            if stmt.args.kwarg:
                fn_state.bindings[stmt.args.kwarg.arg] = _UNRESOLVABLE
            _walk_statements(stmt.body, fn_state)
            state.merge_results(fn_state)
        else:
            modified |= _walk_expr_calls(stmt, state)
    return modified


def _test_build_files(files, read):
    """Files that a test rule (a known test rule or one whose name ends in
    `_test`) or a `testonly = True` target names in its srcs, hdrs, data or
    main, string literals and `glob` patterns alike. A BUILD file that
    cannot be read or parsed contributes nothing here; `check` reports
    it."""
    files_set = set(files)
    found = set()
    for path in files:
        if path.startswith("third_party/") or not _is_build_file(path):
            continue
        try:
            tree = ast.parse(read(path), filename=path)
        except (OSError, UnicodeDecodeError, SyntaxError):
            continue
        package = posixpath.dirname(path)
        in_package = [f for f in files_set
                      if f.startswith(package + "/" if package else "")]
        for call in ast.walk(tree):
            if not isinstance(call, ast.Call):
                continue
            rule = _call_name(call.func) or ""
            keywords = {k.arg: k.value for k in call.keywords if k.arg}
            testonly = keywords.get("testonly")
            if not (rule in KNOWN_TEST_RULES or rule.endswith("_test") or
                    (isinstance(testonly, ast.Constant) and
                     testonly.value is True)):
                continue
            for attr in _TEST_FILE_ATTRS:
                for node in ast.walk(keywords.get(attr, ast.List(elts=[]))):
                    if not (isinstance(node, ast.Constant) and
                            isinstance(node.value, str)):
                        continue
                    if "*" in node.value:
                        pattern = posixpath.join(package, node.value)
                        found.update(f for f in in_package
                                     if fnmatch.fnmatchcase(f, pattern))
                        continue
                    norm = _normalize_src_path(package, node.value)
                    if norm in files_set:
                        found.add(norm)
    return found


def _is_test_source(path, test_build_files=frozenset()):
    if (path.startswith("third_party/") or
            not path.endswith(PID_SOURCE_SUFFIXES)):
        return False
    return path in test_build_files or any(
        word in part.lower()
        for part in path.split("/") for word in _TEST_PATH_WORDS)


def _call_name(func):
    if isinstance(func, ast.Name):
        return func.id
    if isinstance(func, ast.Attribute):
        return func.attr
    return None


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


# Names built from a process id that leave the run's own TEST_TMPDIR: the
# environment variable that names the shared-memory namespace, and paths
# in the host's shared temporary directories.
_NAMESPACE_VARIABLE = "TALOS_SHM_NAMESPACE"
_SHARED_DIR_RE = re.compile(r"^/(?:tmp|dev/shm)(?:/|$)")
_C_SHARED_DIR_RE = re.compile(r"\"/(?:tmp|dev/shm)(?:/|\")")
# Python calls whose first argument starts the path they build.
_PY_PATH_BUILDERS = frozenset({"join", "Path", "PurePath", "PosixPath"})
# Today's hits, from the linted tree's own file: one `<path> <count>` per
# file, exact (docs/TESTING.md §6.4). A tree without it has none.
PID_NAME_BASELINE = "tools/pid_name_baseline.txt"


def parse_pid_name_baseline(text):
    """({path: count}, [errors]) from PID_NAME_BASELINE's text."""
    baseline, errors = {}, []
    for number, line in enumerate(text.removeprefix("﻿").split("\n"),
                                  1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        fields = line.split()
        if (len(fields) != 2 or not fields[1].isdigit() or
                int(fields[1]) < 1 or fields[0] in baseline):
            errors.append(f"{PID_NAME_BASELINE}:{number}: want one "
                          f"`<path> <count>` per file, each once: {line}")
            continue
        baseline[fields[0]] = int(fields[1])
    return baseline, errors


def pid_name_baseline_growth(current, base, renames=None):
    """Problems for lines of the baseline (`current`, {path: count}) that
    the baseline at the merge base (`base`, the same) lacks or holds at a
    lower count: the list only shrinks, so a commit cannot add a hit and
    raise its line together (AGENTS.md "Verification practice" 4). A file
    renamed since (`renames`, {new path: old path}) keeps its old line's
    count or less."""
    renames = renames or {}
    problems = []
    for path, count in sorted(current.items()):
        old = path if path in base else renames.get(path)
        if old not in base:
            problems.append(
                f"{PID_NAME_BASELINE}: `{path} {count}` is not in the list "
                "at the base; the list only shrinks: name it under "
                "TEST_TMPDIR instead")
        elif count > base[old]:
            problems.append(
                f"{PID_NAME_BASELINE}: `{path} {count}`, {base[old]} at the "
                "base; the list only shrinks: name the new one under "
                "TEST_TMPDIR instead")
    return problems


def pid_name_base(base):
    """({path: count} of PID_NAME_BASELINE at the merge base with `base`,
    {new path: old path} of the renames from it to the work tree) for
    `--base REV`; ValueError when git cannot say. The dict is None when
    the merge base has no list: the branch introduces it, and its lines
    are held by the exact counts alone."""

    def git(*args):
        proc = subprocess.run(["git", *args], capture_output=True)
        if proc.returncode:
            raise ValueError(f"--base {base}: git {' '.join(args)}: "
                             f"{proc.stderr.decode(errors='replace').strip()}")
        return proc.stdout.decode("utf-8", errors="replace")

    rev = git("merge-base", base, "HEAD").strip()
    if not git("ls-tree", rev, "--", PID_NAME_BASELINE).strip():
        return None, {}
    counts, errors = parse_pid_name_baseline(
        git("show", f"{rev}:{PID_NAME_BASELINE}"))
    if errors:
        raise ValueError(f"--base {base}: the list at {rev} does not "
                         f"parse: {errors[0]}")
    fields = git("diff", "-M", "--name-status", "-z", rev, "--").split("\0")
    renames, i = {}, 0
    while i < len(fields) and fields[i]:
        if fields[i][:1] in "RC":
            if fields[i][0] == "R":
                renames[fields[i + 2]] = fields[i + 1]
            i += 3
        else:
            i += 2
    return counts, renames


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


def check_pid_names(files, read, baseline=None, test_build_files=None):
    """docs/TESTING.md §6.4: a test names nothing outside its TEST_TMPDIR
    after its process id: not TALOS_SHM_NAMESPACE (ShmObjectName already
    isolates a run by TEST_TMPDIR) and not a path in /tmp or /dev/shm,
    unless the function that does it names TEST_TMPDIR (the fallback for a
    run outside Bazel). It starts by observing: a file's hits pass while
    they equal its count in `baseline` ({path: count}; by default the
    tree's own PID_NAME_BASELINE). Returns (problems, number of baselined
    hits)."""
    problems = []
    if baseline is None:
        baseline, problems = parse_pid_name_baseline(
            read(PID_NAME_BASELINE) if PID_NAME_BASELINE in files else "")
    if test_build_files is None:
        test_build_files = _test_build_files(files, read)
    found = {}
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
        if hits:
            found[path] = sorted(hits)
    baselined = 0
    for path in sorted(set(found) | set(baseline)):
        lines = found.get(path, [])
        if len(lines) == baseline.get(path, 0):
            baselined += len(lines)
            continue
        if path in baseline:
            problems.append(
                f"{path}: {len(lines)} pid-derived name(s), and "
                f"{PID_NAME_BASELINE} says {baseline[path]}: set its line "
                f"to {len(lines)}" + (", or delete it" if not lines else ""))
        for lineno in lines:
            problems.append(
                f"{path}:{lineno}: names a TALOS_SHM_NAMESPACE or a /tmp or "
                "/dev/shm path after the process id, which repeats across "
                "concurrent sandboxed test runs (docs/TESTING.md §6.4): "
                "name it under TEST_TMPDIR, from a random value, or only "
                "where TEST_TMPDIR is unset")
    return problems, baselined


SANITIZER_OPT_OUTS = frozenset({"no_asan", "no_tsan", "no_macos_sanitizer"})
# A reason is prose: at least _REASON_MIN_WORDS words (runs of two or more
# letters), _REASON_MIN_LONG_WORDS of them different words of four or more
# letters, so `# a b c d e` and `# slow slow slow slow slow` say nothing.
# The tree's shortest, "~70 resolver starts; single-threaded; see above",
# has six and five.
_REASON_MIN_WORDS = 5
_REASON_MIN_LONG_WORDS = 3
# A string that is the first or last three or more characters of an
# opt-out ("no_", "_tsan") is a piece of one.
_OPT_OUT_FRAGMENTS = frozenset(
    piece for tag in SANITIZER_OPT_OUTS for i in range(3, len(tag))
    for piece in (tag[:i], tag[-i:]))
_PERCENT_SPEC_RE = re.compile(
    r"%(?:\([^)]*\))?[-#0 +]*\d*(?:\.\d+)?[a-zA-Z%]")
_FORMAT_FIELD_RE = re.compile(r"\{[^{}]*\}")
# A line of a tag list that holds no reason of its own: `tags = [`, a
# variable's `NAME = [`, or one string item.
_TAG_LIST_LINE_RE = re.compile(
    r'^\s*(?:\w+\s*[+]?=\s*\[|"[^"]*"\s*,?|\'[^\']*\'\s*,?)\s*$')


def _comments_by_line(path, text):
    """{line number: comment text} of a Starlark file; raises SyntaxError
    when it does not tokenize."""
    comments = {}
    try:
        tokens = list(tokenize.generate_tokens(io.StringIO(text).readline))
    except (tokenize.TokenError, IndentationError) as exc:
        raise SyntaxError(f"cannot tokenize: {exc}") from exc
    for token in tokens:
        if token.type == tokenize.COMMENT:
            comments[token.start[0]] = token.string.lstrip("#").strip()
    return comments


def _has_reason(comment):
    if comment is None:
        return False
    words = re.findall(r"[A-Za-z]{2,}", comment)
    return (len(words) >= _REASON_MIN_WORDS and
            len({w.lower() for w in words if len(w) >= 4}) >=
            _REASON_MIN_LONG_WORDS)


def _formatted_pattern(template, field_re):
    """(regex, has a literal character) for what a `%` or `.format`
    template can produce: each field matches anything."""
    parts = field_re.split(template)
    return ".*".join(re.escape(part) for part in parts), any(parts)


def _string_pattern(node):
    """(regex, has a literal character) for what a Starlark string
    expression can evaluate to; anything but a string literal, or a `+`,
    `%` or `.format` of literals, matches anything."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return re.escape(node.value), bool(node.value)
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left, left_literal = _string_pattern(node.left)
        right, right_literal = _string_pattern(node.right)
        return left + right, left_literal or right_literal
    if (isinstance(node, ast.BinOp) and isinstance(node.op, ast.Mod) and
            isinstance(node.left, ast.Constant) and
            isinstance(node.left.value, str)):
        return _formatted_pattern(node.left.value, _PERCENT_SPEC_RE)
    if (isinstance(node, ast.Call) and
            isinstance(node.func, ast.Attribute) and
            node.func.attr == "format" and
            isinstance(node.func.value, ast.Constant) and
            isinstance(node.func.value.value, str)):
        return _formatted_pattern(node.func.value.value, _FORMAT_FIELD_RE)
    return ".*", False


def _builds_opt_out(node):
    """Whether an expression assembles a sanitizer opt-out tag from
    parts: a `+`, `%` or `.format` that can produce one, or a string that
    is a piece of one."""
    if isinstance(node, ast.Constant):
        return node.value in _OPT_OUT_FRAGMENTS
    if not (isinstance(node, ast.BinOp) and
            isinstance(node.op, (ast.Add, ast.Mod)) or
            isinstance(node, ast.Call)):
        return False
    pattern, literal = _string_pattern(node)
    return literal and any(
        re.fullmatch(pattern, tag, re.DOTALL) for tag in SANITIZER_OPT_OUTS)


def _reason_above(number, comments, lines):
    """The comment block directly above line `number`, past the lines of
    its tag list, joined into one text; None when there is none."""
    above = number - 1
    while above >= 1:
        if above in comments:
            if not lines[above - 1].strip().startswith("#"):
                return None  # a trailing comment is that line's own reason
            block = []
            while above >= 1 and above in comments and lines[
                    above - 1].strip().startswith("#"):
                block.insert(0, comments[above])
                above -= 1
            return " ".join(block)
        if not _TAG_LIST_LINE_RE.match(lines[above - 1]):
            return None
        above -= 1
    return None


def check_sanitizer_reasons(files, read):
    """docs/TESTING.md §8.5: a sanitizer opt-out tag (`no_asan`, `no_tsan`,
    `no_macos_sanitizer`) in a tracked BUILD, BUILD.bazel or .bzl file gives
    its reason, of _REASON_MIN_WORDS words or more (_has_reason), in a
    comment on its own line or directly above it: above it in its tag
    list, or above the `tags = [` (or `NAME = [`) that opens the list,
    with only other items between; a comment block wrapped over lines is read whole. A comment
    above the rule does not count: it describes the target, not the
    opt-out. A tag is written as its literal: a `+`, `%` or `.format` that
    can produce one, and a string that is its first or last three or more
    characters, are refused. Not seen: a tag built only from names holding
    its middle pieces, or through another call (`.lower()`). Returns
    (problems, number of opt-out tags read)."""
    problems = []
    seen = 0
    for path in sorted(files):
        if not (_is_build_file(path) or path.endswith(".bzl")):
            continue
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError) as exc:
            problems.append(f"{path}: cannot read BUILD file: {exc}")
            continue
        try:
            tree = ast.parse(text, filename=path)
            comments = _comments_by_line(path, text)
        except SyntaxError as exc:
            loc = f":{exc.lineno}" if exc.lineno else ""
            problems.append(f"{path}{loc}: cannot parse BUILD file: {exc.msg}")
            continue
        lines = text.split("\n")
        built = set()
        for node in ast.walk(tree):
            if _builds_opt_out(node) and node.lineno not in built:
                built.add(node.lineno)
                problems.append(
                    f"{path}:{node.lineno}: builds a sanitizer opt-out tag "
                    "from parts: write \"no_asan\", \"no_tsan\" or "
                    "\"no_macos_sanitizer\" as that literal, with its "
                    "reason (docs/TESTING.md §8.5)")
            if not (isinstance(node, ast.Constant) and
                    node.value in SANITIZER_OPT_OUTS):
                continue
            seen += 1
            number = node.lineno
            if _has_reason(comments.get(number)) or _has_reason(
                    _reason_above(number, comments, lines)):
                continue
            problems.append(
                f"{path}:{number}: \"{node.value}\" gives no reason: put "
                "why the test cannot run under that sanitizer, in "
                f"{_REASON_MIN_WORDS} words or more, in a comment on its "
                "line or directly above it (docs/TESTING.md §8.5)")
    return problems, seen


def check(files, read):
    """Returns (problems, stats) across the workspace's tracked files."""
    files_set = set(files)
    problems = []
    perf_count = 0
    e2e_count = 0

    sim_check_ok, sim_check_err = _sim_check_preserves_artifacts(
        files_set, read)

    for path in sorted(files):
        if not _is_build_file(path):
            continue
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError) as exc:
            problems.append(f"{path}: cannot read BUILD file: {exc}")
            continue
        try:
            tree = ast.parse(text, filename=path)
        except SyntaxError as exc:
            loc = f":{exc.lineno}" if exc.lineno else ""
            problems.append(f"{path}{loc}: cannot parse BUILD file: {exc.msg}")
            continue

        package = os.path.dirname(path)
        state = _BuildState(
            path, package, files_set, read, sim_check_ok, sim_check_err)
        _walk_statements(tree.body, state)
        problems.extend(state.problems)
        perf_count += state.perf_count
        e2e_count += state.e2e_count

    return problems, {"perf": perf_count, "e2e": e2e_count}


def tracked_files():
    out = subprocess.check_output(["git", "ls-files", "-z"])
    return [p.decode("utf-8") for p in out.split(b"\0") if p]


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    base = None
    if args:
        if len(args) != 2 or args[0] != "--base" or not args[1]:
            print("usage: check_testing_rules.py [--base REV]",
                  file=sys.stderr)
            return 2
        base = args[1]
    files = tracked_files()

    def read(path):
        with open(path, encoding="utf-8") as f:
            return f.read()

    problems, stats = check(files, read)
    test_build_files = _test_build_files(files, read)
    pid_port_problems, test_sources = check_pid_ports(
        files, read, test_build_files=test_build_files)
    problems += pid_port_problems
    pid_name_problems, baselined_names = check_pid_names(
        files, read, test_build_files=test_build_files)
    problems += pid_name_problems
    growth = "not compared: no --base"
    if base is not None:
        try:
            base_counts, renames = pid_name_base(base)
        except ValueError as exc:
            print(exc)
            return 1
        if base_counts is None:
            growth = "not compared: the base has no list"
        else:
            current, _ = parse_pid_name_baseline(
                read(PID_NAME_BASELINE) if PID_NAME_BASELINE in files
                else "")
            problems += pid_name_baseline_growth(current, base_counts,
                                                 renames)
            growth = "none added or raised since the base"
    sanitizer_problems, opt_outs = check_sanitizer_reasons(files, read)
    problems += sanitizer_problems
    for problem in problems:
        print(problem)
    if problems:
        return 1
    print(
        f"testing-rules: {stats['perf']} perf target(s) host-qualified, "
        f"{stats['e2e']} e2e/soak target(s) preserve failure artifacts, "
        f"{test_sources} test source(s) hold no pid arithmetic of the "
        f"shapes it reads, {baselined_names} pid-derived shared name(s) "
        f"in {PID_NAME_BASELINE} and none new ({growth}), "
        f"{opt_outs} sanitizer opt-out(s) give their reason"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
