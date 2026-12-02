"""Static lint for docs/TESTING.md §6.7 (perf host qualification, and the
macOS sanitizer exclusion of host-gated tests) and §8.2 (e2e/soak failure
artifact preservation).

    python3 tools/check_testing_rules.py   # from the workspace root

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
   - Every test target that names `//talOS/process:host_qualification` in
     any attribute (in any `select(...)` branch, through variables, `+`,
     `**kwargs` or a call wrapping them; spelled `//`, `@//`, `@@//`,
     `@talos//`, `@@talos//` or `@@talos+//`) must carry
     `no_macos_sanitizer` in its own `tags` (in every branch), since the
     macOS sanitizer runner fails its host gate before the product is judged.
     The helper's own unit test, `//talOS/process:host_qualification_test`,
     is exempt. Test rules whose `deps` cannot be resolved are errors.
   - Only a test depends on the helper, directly: any other rule naming it
     (a library, alias, binary, or any macro, `*_test` ones included: only
     the rules in KNOWN_TEST_RULES count as tests) is an error, and so is a
     `.bzl` or `.scl` file naming it (third_party/ included), since either
     would carry it into tests this lint cannot see. The header
     `host_qualification.h`, named by any target but the helper, is the
     helper. Constants a BUILD file loads from a `.bzl`/`.scl` in this
     repository are evaluated.
   - The helper's own `visibility` must be an explicit list of
     `//<package>:__pkg__` entries outside third_party/, so Bazel refuses a
     dependent in any other package and a new one is an edit to
     `talOS/process/BUILD`. In those packages and `talOS/process`, every
     attribute of every rule must be statically resolvable, so no opaque
     value can name the helper.
   - Review only: the body of a macro called in one of those packages (a
     label it assembles from pieces is not seen), and the header reached
     by an opaque value from a package outside the list (the header is a
     source file, which the helper's visibility does not cover).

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
import os
import posixpath
import re
import subprocess
import sys

SIM_CHECK_PATH = "talOS/build/sim_check.py"
HOST_QUALIFICATION_DEP = "//talOS/process:host_qualification"
HOST_QUALIFICATION_PACKAGE = "talOS/process"
HOST_QUALIFICATION_NAME = "host_qualification"
HOST_QUALIFICATION_TEXT = "host_qualification"
# The helper's header, which any other target exporting would make a second
# helper.
HOST_QUALIFICATION_HEADER = "//talOS/process:host_qualification.h"
HOST_QUALIFICATION_HEADER_NAME = "host_qualification.h"
# Starlark modules a BUILD file can load (Bazel 8 loads .scl as well).
STARLARK_MODULE_SUFFIXES = (".bzl", ".scl")
# Spellings of a label in this repository (talOS is `@talos` to a robot).
MAIN_REPO_PREFIXES = ("@@talos+//", "@@talos//", "@talos//", "@@//", "@//")
# Calls that build values, not targets: a mention inside one is judged at
# the rule that receives the value.
VALUE_CALLS = frozenset({"select", "dict", "struct", "list", "len", "str"})
PKG_VISIBILITY_RE = re.compile(r"//[A-Za-z0-9_./-]*:__pkg__")
MACOS_SANITIZER_TAG = "no_macos_sanitizer"
# The helper's own unit test judges its percentile and StallMeter code, not
# the host, so it stays in the macOS sanitizer lanes.
HOST_QUALIFICATION_SELF_TESTS = frozenset(
    {"//talOS/process:host_qualification_test"})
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
    """Normalizes a Bazel dep label to canonical `//pkg:target` form; a label
    in this repository however spelled (`@//`, `@@//`, `@talos//`,
    `@@talos//`, `@@talos+//`) is the same `//` label."""
    for prefix in MAIN_REPO_PREFIXES:
        if label.startswith(prefix):
            label = label[len(prefix) - 2:]
            break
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


def _names_helper(package, value):
    """Whether a label names the helper or its header."""
    return _normalize_dep_label(package, value) in (
        HOST_QUALIFICATION_DEP, HOST_QUALIFICATION_HEADER)


def _glob_may_match_header(call, package, bindings):
    """Whether a `glob(...)` in the helper's package can match its header
    (the include patterns, excludes ignored; unresolvable patterns count)."""
    if package != HOST_QUALIFICATION_PACKAGE:
        return False
    include = call.args[0] if call.args else None
    for kw in call.keywords:
        if kw.arg == "include":
            include = kw.value
    patterns = (_resolve_string_list(include, bindings)
                if include is not None else None)
    if patterns is None:
        return True
    return any(fnmatch.fnmatchcase(HOST_QUALIFICATION_HEADER_NAME, p)
               for p in patterns)


def _mentions_host_qualification(nodes, package, bindings):
    """Whether any string any sub-expression of `nodes` can produce (a
    literal, a variable, a concatenation, inside any call or comprehension)
    names the host-qualification helper or its header. Syntactic and
    over-approximate, so an opaque wrapper (`fn(DEPS)`, `Label(...)`) does
    not hide it."""
    for root in nodes:
        for node in ast.walk(root):
            if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                    and node.func.id == "glob"
                    and _glob_may_match_header(node, package, bindings)):
                return True
            if not isinstance(node, (ast.Constant, ast.Name, ast.BinOp)):
                continue
            values, _ = _possible_strings(node, bindings)
            if any(_names_helper(package, v)
                   for v in values if isinstance(v, str)):
                return True
    return False


def _static_binding_known(val):
    if isinstance(val, _BoundExpr):
        return _statically_known(val.node, val.env)
    if isinstance(val, _AugBinding):
        return (_static_binding_known(val.left)
                and _static_binding_known(val.right))
    return False


def _statically_known(node, bindings):
    """Whether the lint knows every value `node` can take: constants, lists,
    dicts, `+`/`|`, conditionals, `select` and `glob` with known arguments,
    and names bound to those (constants loaded from .bzl/.scl included).
    A `glob` yields files of its own package only, so it names no other
    package's target; in the helper's package it is matched against the
    header."""
    if isinstance(node, ast.Constant):
        return True
    if isinstance(node, ast.Name):
        if node.id in bindings:
            return _static_binding_known(bindings[node.id])
        return False
    if isinstance(node, (ast.List, ast.Tuple, ast.Set)):
        return all(_statically_known(e, bindings) for e in node.elts)
    if isinstance(node, ast.Dict):
        return all(k is not None and _statically_known(k, bindings)
                   for k in node.keys) and all(
                       _statically_known(v, bindings) for v in node.values)
    if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.BitOr)):
        return (_statically_known(node.left, bindings)
                and _statically_known(node.right, bindings))
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
        return _statically_known(node.operand, bindings)
    if isinstance(node, ast.IfExp):
        return (_statically_known(node.body, bindings)
                and _statically_known(node.orelse, bindings))
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
            and node.func.id in ("select", "glob")):
        return all(_statically_known(a, bindings) for a in node.args) and all(
            kw.arg is not None and _statically_known(kw.value, bindings)
            for kw in node.keywords)
    return False


def _helper_visible_to(ctx, package):
    """Whether Bazel lets `package` depend on the helper: its own package,
    and the packages its visibility lists (every package when that list is
    unknown)."""
    visible = ctx.get("visible", frozenset())
    return (package == HOST_QUALIFICATION_PACKAGE or visible is None
            or package in visible)


def _check_host_gated_target(label, build_path, lineno, call, rule_name,
                             is_test, package, bindings, visible):
    """Only a test may depend on the host-qualification helper, directly,
    and it carries `no_macos_sanitizer` (docs/TESTING.md §6.7, §8.5). A
    library, alias, binary or macro that is not a test would carry the
    helper into tests this lint cannot see. `is_test` is true only for the
    rules in KNOWN_TEST_RULES (a macro merely named `*_test` may drop its
    tags). In a package the helper is `visible` to, every value of every
    rule must be known, so no opaque value can hide the helper."""
    if (label in HOST_QUALIFICATION_SELF_TESTS
            or label == HOST_QUALIFICATION_DEP):
        return []
    kws = {kw.arg: kw.value for kw in call.keywords if kw.arg is not None}
    star_kwargs = [kw.value for kw in call.keywords if kw.arg is None]
    values = (list(call.args) + [v for k, v in kws.items() if k != "name"]
              + star_kwargs)
    if visible and not all(_statically_known(v, bindings) for v in values):
        return [
            f"{build_path}:{lineno}: {label} ({rule_name}): every attribute "
            f"of a rule in a package {HOST_QUALIFICATION_DEP} is visible to "
            f"must be statically resolvable (docs/TESTING.md §6.7: an "
            f"opaque value could name the helper)"
        ]
    mentioned = _mentions_host_qualification(values, package, bindings)
    if not is_test:
        if not mentioned:
            return []
        return [
            f"{build_path}:{lineno}: {label} ({rule_name}) names "
            f"{HOST_QUALIFICATION_DEP} or its header; only a test rule may "
            f"depend on it, directly, and only "
            f"{', '.join(sorted(KNOWN_TEST_RULES))} count as test rules here "
            f"(docs/TESTING.md §6.7: a library, alias, binary or other "
            f"macro would carry it into tests that do not carry "
            f"{MACOS_SANITIZER_TAG})"
        ]
    deps_resolved = True
    for node in ([kws["deps"]] if "deps" in kws else []) + star_kwargs:
        _, ok = _possible_strings(node, bindings)
        deps_resolved = deps_resolved and ok
    if not deps_resolved:
        return [
            f"{build_path}:{lineno}: {label}: deps/kwargs on a test rule must "
            f"be statically resolvable (docs/TESTING.md §6.7: a dependent of "
            f"{HOST_QUALIFICATION_DEP} carries {MACOS_SANITIZER_TAG})"
        ]
    if not mentioned:
        return []
    guaranteed_tags = (
        _guaranteed_strings(kws["tags"], bindings) if "tags" in kws else set()
    )
    if MACOS_SANITIZER_TAG in guaranteed_tags:
        return []
    return [
        f"{build_path}:{lineno}: {label} depends on {HOST_QUALIFICATION_DEP} "
        f"and must carry the tag {MACOS_SANITIZER_TAG} in its own tags "
        f"(docs/TESTING.md §6.7: the macOS sanitizer runner fails its host "
        f"gate before the product is judged)"
    ]


def _check_host_qualification_visibility(build_path, lineno, kws, bindings,
                                        ctx):
    """The helper's Bazel visibility is an explicit list of `__pkg__`
    entries outside third_party/ (whose BUILD files this lint does not read),
    so every new dependent package is an edit to its BUILD file and Bazel
    refuses a dependent anywhere else. Records the packages in `ctx`
    (None, every package, when the list is not such a list)."""
    values, ok = (_possible_strings(kws["visibility"], bindings)
                  if "visibility" in kws else (set(), False))
    if ok and values and all(PKG_VISIBILITY_RE.fullmatch(v) for v in values):
        packages = {v[2:-len(":__pkg__")] for v in values}
        third_party = sorted(
            p for p in packages
            if p == "third_party" or p.startswith("third_party/"))
        ctx["visible"] = frozenset(packages)
        if not third_party:
            return []
        return [
            f"{build_path}:{lineno}: {HOST_QUALIFICATION_DEP} is visible to "
            f"{', '.join('//' + p for p in third_party)}; third_party BUILD "
            f"files are not read by tools/check_testing_rules.py, so no "
            f"third_party package may see the helper (docs/TESTING.md §6.7)"
        ]
    ctx["visible"] = None
    return [
        f"{build_path}:{lineno}: {HOST_QUALIFICATION_DEP} must set visibility "
        f"to an explicit list of \"//<package>:__pkg__\" entries (no "
        f"public, __subpackages__ or package group), one per package whose "
        f"tests use it (docs/TESTING.md §6.7)"
    ]


def _check_bzl_mentions(files, read):
    """A .bzl or .scl file naming the helper would hand it to rules the
    BUILD analysis cannot see; only BUILD files may name it. third_party/
    included: a module there is loadable from any package."""
    problems = []
    for path in sorted(files):
        if not path.endswith(STARLARK_MODULE_SUFFIXES):
            continue
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError) as exc:
            problems.append(f"{path}: cannot read Starlark module: {exc}")
            continue
        if HOST_QUALIFICATION_TEXT in text:
            problems.append(
                f"{path}: names {HOST_QUALIFICATION_TEXT}; only a test rule in "
                f"a BUILD file may depend on {HOST_QUALIFICATION_DEP} "
                f"(docs/TESTING.md §6.7)")
    return problems


def _module_path(package, label):
    """Workspace path of a loaded module in this repository, or None for
    another repository's."""
    for prefix in MAIN_REPO_PREFIXES:
        if label.startswith(prefix):
            label = label[len(prefix) - 2:]
            break
    if label.startswith("@"):
        return None
    if label.startswith("//"):
        body = label[2:]
        pkg, _, name = body.partition(":")
        return posixpath.join(pkg, name) if pkg else name
    if label.startswith(":"):
        return posixpath.join(package, label[1:]) if package else label[1:]
    return None


def _module_constants(path, files_set, read, cache, depth=0):
    """Top-level constants of a .bzl/.scl module (its own loads followed),
    as bindings; a name bound by anything but a plain assignment, or a
    module that cannot be read, is left out (so its value stays unknown)."""
    if path in cache:
        return cache[path]
    cache[path] = {}
    if path not in files_set or depth > 16:
        return cache[path]
    try:
        tree = ast.parse(read(path), filename=path)
    except (OSError, UnicodeDecodeError, SyntaxError):
        return cache[path]
    env = {}
    module_package = posixpath.dirname(path)
    for stmt in tree.body:
        if (isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call)
                and isinstance(stmt.value.func, ast.Name)
                and stmt.value.func.id == "load" and stmt.value.args
                and isinstance(stmt.value.args[0], ast.Constant)):
            sub = _module_path(module_package, str(stmt.value.args[0].value))
            sub_env = (_module_constants(sub, files_set, read, cache,
                                         depth + 1) if sub else {})
            for local, orig in _load_symbols(stmt.value):
                if orig in sub_env:
                    env[local] = sub_env[orig]
                else:
                    env.pop(local, None)
        elif (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1
              and isinstance(stmt.targets[0], ast.Name)):
            env[stmt.targets[0].id] = _BoundExpr(stmt.value, dict(env))
        elif (isinstance(stmt, ast.AugAssign)
              and isinstance(stmt.target, ast.Name)
              and isinstance(stmt.op, ast.Add)):
            env[stmt.target.id] = _AugBinding(
                env.get(stmt.target.id, _UNRESOLVABLE),
                _BoundExpr(stmt.value, dict(env)))
        else:
            for node in ast.walk(stmt):
                if isinstance(node, ast.Name) and isinstance(
                        node.ctx, ast.Store):
                    env[node.id] = _UNRESOLVABLE
            if isinstance(stmt, ast.FunctionDef):
                env[stmt.name] = _UNRESOLVABLE
    cache[path] = env
    return env


def _load_symbols(call):
    """(local name, exported name) pairs of a `load(...)` call."""
    out = []
    for arg in call.args[1:]:
        if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
            out.append((arg.value, arg.value))
    for kw in call.keywords:
        if (kw.arg and isinstance(kw.value, ast.Constant)
                and isinstance(kw.value.value, str)):
            out.append((kw.arg, kw.value.value))
    return out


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
                 sim_check_err, ctx=None):
        self.path = path
        # Shared across BUILD files: the helper's visible packages and the
        # loaded modules' constants.
        self.ctx = ctx if ctx is not None else {}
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
        # Names bound to a rule in KNOWN_TEST_RULES: the only tests the
        # host-qualification rule trusts.
        self.known_test_names = set(KNOWN_TEST_RULES)
        self.problems = []
        self.perf_count = 0
        self.e2e_count = 0

    def clone_scope(self):
        copy = _BuildState(
            self.path, self.package, self.files_set, self.read,
            self.sim_check_ok, self.sim_check_err, self.ctx,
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
        copy.known_test_names = set(self.known_test_names)
        return copy

    def merge_results(self, other):
        self.problems.extend(other.problems)
        self.perf_count += other.perf_count
        self.e2e_count += other.e2e_count

    def discard_rule_aliases(self, name):
        self.cc_names.discard(name)
        self.sim_names.discard(name)
        self.test_rule_names.discard(name)
        self.known_test_names.discard(name)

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
    """Registers test-rule aliases introduced by a Starlark `load(...)` call,
    and binds the constants it loads from a .bzl/.scl in this repository."""
    module = None
    if call.args and isinstance(call.args[0], ast.Constant):
        module = _module_path(state.package, str(call.args[0].value))
    constants = (_module_constants(
        module, state.files_set, state.read,
        state.ctx.setdefault("modules", {})) if module else {})
    for local, orig in _load_symbols(call):
        state.discard_rule_aliases(local)
        if orig in constants:
            state.bindings[local] = constants[orig]
        else:
            state.bindings.pop(local, None)
        if orig in KNOWN_TEST_RULES:
            state.known_test_names.add(local)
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

    if rule_name not in VALUE_CALLS:
        state.problems.extend(_check_host_gated_target(
            label, state.path, lineno, call, rule_name,
            rule_name in state.known_test_names, state.package,
            state.bindings, _helper_visible_to(state.ctx, state.package)))
    if label == HOST_QUALIFICATION_DEP:
        state.problems.extend(_check_host_qualification_visibility(
            state.path, lineno, kws, state.bindings, state.ctx))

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
    prev_known = set(state.known_test_names)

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
                if alias_of in prev_known:
                    state.known_test_names.add(tid)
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


def check(files, read):
    """Returns (problems, stats) across the workspace's tracked files."""
    files_set = set(files)
    problems = []
    perf_count = 0
    e2e_count = 0

    sim_check_ok, sim_check_err = _sim_check_preserves_artifacts(
        files_set, read)

    problems.extend(_check_bzl_mentions(files, read))
    # The helper's own BUILD file first: it decides which packages may see
    # the helper (none, when it is absent).
    ctx = {"visible": frozenset()}
    helper_build = {f"{HOST_QUALIFICATION_PACKAGE}/BUILD",
                    f"{HOST_QUALIFICATION_PACKAGE}/BUILD.bazel"}
    for path in sorted(files, key=lambda p: (p not in helper_build, p)):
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
            path, package, files_set, read, sim_check_ok, sim_check_err, ctx)
        _walk_statements(tree.body, state)
        problems.extend(state.problems)
        perf_count += state.perf_count
        e2e_count += state.e2e_count

    return problems, {"perf": perf_count, "e2e": e2e_count}


def tracked_files():
    out = subprocess.check_output(["git", "ls-files", "-z"])
    return [p.decode("utf-8") for p in out.split(b"\0") if p]


def main():
    files = tracked_files()

    def read(path):
        with open(path, encoding="utf-8") as f:
            return f.read()

    problems, stats = check(files, read)
    for problem in problems:
        print(problem)
    if problems:
        return 1
    print(
        f"testing-rules: {stats['perf']} perf target(s) host-qualified, "
        f"{stats['e2e']} e2e/soak target(s) preserve failure artifacts"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
