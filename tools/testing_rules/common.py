"""Shared constants, C/C++ comment/string stripping, and test-source discovery.

Lowest layer of `tools/testing_rules/` (standard library only): defines target
and source path constants, Bazel label/source normalization, C/C++ comment and
literal stripping (`strip_cpp`), and BUILD-plus-path test-source discovery.
"""

import ast
import fnmatch
import os
import posixpath

if __package__ and "." in __package__:
    from .. import build_ast_eval as _build_ast_eval
    from .. import cpp_lex as _cpp_lex
else:
    import build_ast_eval as _build_ast_eval
    import cpp_lex as _cpp_lex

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
PID_SOURCE_SUFFIXES = (".py", ".c", ".cc", ".cpp", ".cxx", ".h", ".hh",
                       ".hpp", ".m", ".mm", ".java", ".js", ".mjs", ".cjs",
                       ".ts", ".tsx", ".sh", ".bash")
# A path component holding one of these words marks a test or its helper.
_TEST_PATH_WORDS = ("test", "harness", "fixture")
# Attributes of a test rule or testonly target that name its files.
_TEST_FILE_ATTRS = ("srcs", "hdrs", "textual_hdrs", "data", "main")
_C_PREPROCESSED_SUFFIXES = (".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp",
                            ".m", ".mm")


def _is_build_file(path):
    return (not path.startswith("third_party/") and
            os.path.basename(path) in ("BUILD", "BUILD.bazel"))


_normalize_dep_label = _build_ast_eval.normalize_dep_label
_normalize_src_path = _build_ast_eval.normalize_src_path


def _call_name(func):
    if isinstance(func, ast.Name):
        return func.id
    if isinstance(func, ast.Attribute):
        return func.attr
    return None


_is_ident_char = _cpp_lex.is_ident_char


def strip_cpp(text, strip_strings=False):
    """Strips C/C++ comments (and optionally string/char literals) while
    preserving newlines, handling raw string literals R\"delim(...)delim\" and
    C++14 numeric digit separators (1'000)."""
    return _cpp_lex.strip_cpp(text, strip_strings=strip_strings)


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
