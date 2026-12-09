"""Shared constants, C/C++ comment/string stripping, and test-source discovery.

Lowest layer of `tools/testing_rules/` (standard library only): defines target
and source path constants, Bazel label/source normalization, C/C++ comment and
literal stripping (`strip_cpp`), and BUILD-plus-path test-source discovery.
"""

import ast
import fnmatch
import os
import posixpath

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


def _call_name(func):
    if isinstance(func, ast.Name):
        return func.id
    if isinstance(func, ast.Attribute):
        return func.attr
    return None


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
