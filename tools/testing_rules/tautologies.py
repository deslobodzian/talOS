"""Literal assertion tautology & bare unittest assert lint (docs/TESTING.md §4).

Refuses literal tautologies across C/C++ (`EXPECT_TRUE(true)`,
`ASSERT_FALSE(false)`, `EXPECT_EQ(lit, lit)`) and Python (`assert True`,
`self.assertTrue(True)`, `self.assertFalse(False)`,
`self.assertEqual(lit, lit)`) test sources, and refuses bare `assert`
statements inside `unittest.TestCase` `test_*` methods (`check_tautologies`).
"""

import ast
import re

from .common import (
    _C_PREPROCESSED_SUFFIXES,
    _is_test_source,
    _test_build_files,
    strip_cpp,
)

_CPP_TAUTOLOGY_RE = re.compile(
    r"\b(?:EXPECT|ASSERT)_TRUE\s*\(\s*true\s*\)"
    r"|\b(?:EXPECT|ASSERT)_FALSE\s*\(\s*false\s*\)"
    r"|\b(?:EXPECT|ASSERT)_EQ\s*\(\s*"
    r"(?P<lit>true|false|[-+]?(?:0[xX][0-9a-fA-F](?:'?[0-9a-fA-F])*|"
    r"0[bB][01](?:'?[01])*|[0-9](?:'?[0-9])*)[uUlLzZ]*)"
    r"\s*,\s*(?P=lit)\s*\)"
)


def _cpp_tautologies(text):
    """Returns sorted (lineno, matched_text) for C/C++ literal tautologies."""
    stripped = strip_cpp(text, strip_strings=True)
    hits = []
    for match in _CPP_TAUTOLOGY_RE.finditer(stripped):
        lineno = stripped.count("\n", 0, match.start()) + 1
        collapsed = " ".join(match.group(0).split())
        hits.append((lineno, collapsed))
    return hits


def _py_call_arg(node, index, kw_name):
    if index < len(node.args):
        return node.args[index]
    for kw in node.keywords:
        if kw.arg == kw_name:
            return kw.value
    return None


def _py_tautologies(tree):
    """Returns sorted (lineno, description) for Python literal tautologies."""
    hits = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Assert):
            if isinstance(node.test, ast.Constant) and node.test.value is True:
                hits.append((node.lineno, "assert True"))
        elif isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
            if not (isinstance(node.func.value, ast.Name) and
                    node.func.value.id == "self"):
                continue
            if (any(isinstance(a, ast.Starred) for a in node.args) or
                    any(k.arg is None for k in node.keywords)):
                continue
            attr = node.func.attr
            if attr == "assertTrue":
                arg = _py_call_arg(node, 0, "expr")
                if isinstance(arg, ast.Constant) and arg.value is True:
                    hits.append((node.lineno, "self.assertTrue(True)"))
            elif attr == "assertFalse":
                arg = _py_call_arg(node, 0, "expr")
                if isinstance(arg, ast.Constant) and arg.value is False:
                    hits.append((node.lineno, "self.assertFalse(False)"))
            elif attr == "assertEqual":
                a = _py_call_arg(node, 0, "first")
                b = _py_call_arg(node, 1, "second")
                if (isinstance(a, ast.Constant) and
                        isinstance(b, ast.Constant) and
                        type(a.value) is type(b.value) and
                        a.value == b.value):
                    hits.append((
                        node.lineno,
                        f"self.assertEqual({a.value!r}, {b.value!r})",
                    ))
    return sorted(set(hits))


def _is_unittest_testcase(cls):
    for base in cls.bases:
        if isinstance(base, ast.Name) and base.id == "TestCase":
            return True
        if isinstance(base, ast.Attribute) and base.attr == "TestCase":
            return True
    return False


def _py_bare_test_asserts(tree):
    """Returns sorted (lineno, expr) for bare `assert` statements inside
    unittest.TestCase test_* methods (stripped under `python -O`)."""
    hits = []
    for node in ast.walk(tree):
        if not (isinstance(node, ast.ClassDef) and _is_unittest_testcase(node)):
            continue
        for item in node.body:
            if not (isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef)) and
                    item.name.startswith("test_")):
                continue
            for sub in ast.walk(item):
                if isinstance(sub, ast.Assert):
                    # Tautology `assert True` is reported by _py_tautologies.
                    if isinstance(sub.test, ast.Constant) and sub.test.value is True:
                        continue
                    hits.append((sub.lineno, "bare assert in unittest test_*"))
    return sorted(set(hits))


def check_tautologies(files, read, test_build_files=None):
    """Refuses literal tautologies across test sources (C/C++
    EXPECT_/ASSERT_TRUE(true), _FALSE(false), and _EQ(X, X) with identical
    integer or boolean literals; Python assert True, self.assertTrue(True),
    self.assertFalse(False), self.assertEqual(lit, lit)) and bare `assert`
    statements inside unittest.TestCase test_* methods (stripped under
    `python -O`). Returns list of problems."""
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
        if path.endswith(".py"):
            try:
                tree = ast.parse(text, filename=path)
            except (SyntaxError, ValueError):
                continue  # check_pid_ports reports it
            hits = _py_tautologies(tree)
            for lineno, desc in _py_bare_test_asserts(tree):
                problems.append(
                    f"{path}:{lineno}: {desc} is skipped under python -O; "
                    "use self.assert* instead"
                )
        elif path.endswith(_C_PREPROCESSED_SUFFIXES):
            hits = _cpp_tautologies(text)
        else:
            continue
        for lineno, expr in hits:
            problems.append(
                f"{path}:{lineno}: tautological assertion `{expr}` cannot fail"
            )
    return problems
