"""C++ and Starlark devices-layer bypass scans (RULES.md 1, 2, 8; REQ-SAFE-27).

Scans tracked C++ sources and BUILD/`.bzl` files outside `talOS/` for
forbidden internal `#include` directives, computed/non-C++ includes, forbidden
internal and safety symbols, token pasting (`##`/`%:%:`), trigraphs, universal
character names, forbidden compiler flags (`-include`, `-I`, `-isystem`, ...),
and non-empty or dynamic `includes`/`**kwargs` splats.
"""

import ast
import os
import posixpath
import re
import sys

from .policy import (
    FORBIDDEN_SYMBOLS,
    NEVER_EXEMPT_INCLUDES_LOWER,
    NON_NODE_CLI_FILES,
    ROBOT_SAFETY_CPP_SYMBOLS,
    STARLARK_BASENAMES,
    SourceViolation,
    _is_forbidden_include,
    _is_in_scanned_tree,
    _is_non_cpp_file,
    _is_non_cpp_include,
    _is_plugin_test_cpp,
    _is_starlark_file,
    _is_test_or_fixture_path,
    _normalize_include,
    _owning_bazel_package,
)
from .starlark import (
    _collect_shadowed_names,
    _collect_starlark_bindings,
    _eval_starlark_str,
    _extract_starlark_header_candidates,
    _function_mutates_kwarg,
    _glob_to_regex,
    _is_empty_starlark_includes,
    _is_safe_starlark_kwargs_dict,
    _resolve_build_label,
    scan_frc_library_only_nodes,
    verify_cli_envelope_files,
)


INCLUDE_DIRECTIVE_RE = re.compile(
    r"^[ \t\v\f]*(?:#|%:)[ \t\v\f]*(include(?:_next)?|import)\b(.*)$")
HEADER_NAME_RE = re.compile(r'^(?:"([^"]*)"|<([^>]*)>)')
TOKEN_PASTE_RE = re.compile(r"##|%:%:")
TRIGRAPH_RE = re.compile(r"\?\?[=/'()!<>-]")
UCN_RE = re.compile(r"\\(?:u[0-9a-fA-F]{4}|U[0-9a-fA-F]{8})")
FORBIDDEN_COPT_FLAG_RE = re.compile(
    r"^(?:--?(?:include|imacros|f?trigraphs|fms-(?:extensions|compatibility)|"
    r"iquote|(?:cxx-)?isystem|idirafter|iwithprefix|iwithsysroot|"
    r"isysroot|sysroot|iprefix|iframework(?:withsysroot)?|ansi$)|-I)"
)
FORBIDDEN_COPT_ADJACENT_FLAGS = frozenset({
    "-include", "--include",
    "-imacros", "--imacros",
    "-I",
    "-iquote", "--iquote",
    "-isystem", "--isystem",
    "-cxx-isystem", "--cxx-isystem",
    "-idirafter", "--idirafter",
    "--include-directory", "--include-directory-after",
    "-iwithprefix", "-iwithprefixbefore", "-iwithsysroot",
    "-isysroot", "--isysroot", "--sysroot",
    "-iprefix", "-iframework", "-iframeworkwithsysroot",
})


def _is_ascii_digit(ch):
    return "0" <= ch <= "9"


def _is_ident_char(ch):
    return ch.isalnum() or ch == "_"


def _strip_cpp_comments(text):
    """Splices C++ line continuations and strips comments, preserving line numbers.

    Returns `(with_strings, no_strings, line_map, errors)`:
    - `with_strings`: comment-stripped source with normal string literals kept
      (used to parse `#include "..."` directives);
    - `no_strings`: same length, with string/char literal bodies blanked to
      spaces (used to find forbidden identifier references);
    - `line_map`: 1-based original line number for every character;
    - `errors`: list of `(line, kind, detail)` for fail-closed lex errors
      (unterminated block comment or raw string).
    """
    # Normalize CRLF and bare CR line terminators (GCC and Clang treat bare
    # '\r' as a newline, ending `//` comments and starting `#include` lines).
    text = text.replace("\r\n", "\n").replace("\r", "\n")
    n = len(text)
    line_of = [0] * (n + 1)
    lineno = 1
    for idx, ch in enumerate(text):
        line_of[idx] = lineno
        if ch == "\n":
            lineno += 1
    line_of[n] = lineno

    def peek(pos):
        """Returns `(ch, next_pos, char_pos)` after C++ phase-2 splicing of
        backslash-newline continuations (including optional trailing horizontal
        whitespace). Not used inside raw string bodies, where C++11+ reverts
        phase-2 splicing."""
        while pos < n and text[pos] == "\\":
            j = pos + 1
            while j < n and text[j] in (" ", "\t", "\v", "\f"):
                j += 1
            if j < n and text[j] == "\n":
                pos = j + 1
                continue
            break
        if pos >= n:
            return "", n, n
        return text[pos], pos + 1, pos

    with_strings = []
    no_strings = []
    line_map = []
    errors = []
    # Tracks whether the current output line is at beginning-of-line ("bol"),
    # inside a preprocessing directive ("directive"), or has non-directive
    # tokens ("code").
    line_state = "bol"

    def emit(ch_ws, ch_ns, ln):
        nonlocal line_state
        with_strings.append(ch_ws)
        no_strings.append(ch_ns)
        line_map.append(ln)
        if ch_ws == "\n":
            line_state = "bol"
        elif line_state == "bol" and ch_ws not in (" ", "\t", "\v", "\f"):
            line_state = "directive" if ch_ws == "#" else "code"

    def quoted_literal(start_pos, next_pos, quote, kind):
        """Emits the `quote`-delimited literal starting at `start_pos`,
        delimiters kept and interior blanked in `no_strings`, returning the
        index after it. Refuses `??/` inside it: phase-1 `??/` -> `\\` can
        escape the closing quote or splice lines under trigraph-enabling flags
        and desync the lexer."""
        emit(quote, quote, line_of[start_pos])
        lit_chars = []
        lit_positions = []
        pos = next_pos
        while True:
            c, nxt_pos, c_pos = peek(pos)
            if not c:
                pos = nxt_pos
                break
            if c == "\\":
                emit(c, " ", line_of[c_pos])
                lit_chars.append(c)
                lit_positions.append(c_pos)
                ec, nxt2, ec_pos = peek(nxt_pos)
                if ec and ec != "\n":
                    emit(ec, " ", line_of[ec_pos])
                    lit_chars.append(ec)
                    lit_positions.append(ec_pos)
                    pos = nxt2
                else:
                    pos = nxt_pos
                continue
            if c == quote:
                emit(quote, quote, line_of[c_pos])
                pos = nxt_pos
                break
            if c == "\n":
                emit("\n", "\n", line_of[c_pos])
                pos = nxt_pos
                break
            emit(c, " ", line_of[c_pos])
            lit_chars.append(c)
            lit_positions.append(c_pos)
            pos = nxt_pos
        lit_text = "".join(lit_chars)
        found = lit_text.find("??/")
        while found != -1:
            errors.append((
                line_of[lit_positions[found]],
                "trigraph",
                f"uses C++ trigraph `??/` in {kind} "
                "(can escape quotes or splice lines under -trigraphs)",
            ))
            found = lit_text.find("??/", found + 3)
        return pos

    pos = 0
    while True:
        ch, nxt_pos, ch_pos = peek(pos)
        if not ch:
            break
        nxt, nxt2_pos, nxt_char_pos = peek(nxt_pos)
        # Line comment: replace with space, leave '\n' intact.
        if ch == "/" and nxt == "/":
            emit(" ", " ", line_of[ch_pos])
            comment_chars = []
            comment_positions = []
            pos = nxt2_pos
            while True:
                c, c_nxt, c_pos = peek(pos)
                if not c or c == "\n":
                    pos = c_pos
                    break
                comment_chars.append(c)
                comment_positions.append(c_pos)
                pos = c_nxt
            comment_text = "".join(comment_chars)
            for tm in TRIGRAPH_RE.finditer(comment_text):
                errors.append((
                    line_of[comment_positions[tm.start()]],
                    "trigraph",
                    f"uses C++ trigraph `{tm.group(0)}` in comment "
                    f"(can splice lines or close comments under -trigraphs)",
                ))
            continue
        # Block comment: replace with a single space inside a directive or on a
        # single line, and with '\n' when it spans a newline outside a
        # directive (so `int x; /*\n*/ #include ...` starts a directive line as
        # GCC/Clang do, while `# /*\n*/ include ...` stays on one line).
        if ch == "/" and nxt == "*":
            comment_chars = []
            comment_positions = []
            saw_newline = False
            closed = False
            end_pos = nxt2_pos
            scan = nxt2_pos
            while True:
                c, c_nxt, c_pos = peek(scan)
                if not c:
                    break
                if c == "*":
                    c2, c2_nxt, _ = peek(c_nxt)
                    if c2 == "/":
                        closed = True
                        end_pos = c2_nxt
                        break
                if c == "\n":
                    saw_newline = True
                comment_chars.append(c)
                comment_positions.append(c_pos)
                scan = c_nxt
            if not closed:
                errors.append((line_of[ch_pos], "unterminated-comment",
                               "unterminated block comment"))
                break
            comment_text = "".join(comment_chars)
            for tm in TRIGRAPH_RE.finditer(comment_text):
                errors.append((
                    line_of[comment_positions[tm.start()]],
                    "trigraph",
                    f"uses C++ trigraph `{tm.group(0)}` in comment "
                    f"(can splice lines or close comments under -trigraphs)",
                ))
            if saw_newline and line_state != "directive":
                emit("\n", "\n", line_of[end_pos])
            else:
                emit(" ", " ", line_of[ch_pos])
            pos = end_pos
            continue
        # Digraph `%:` at beginning of line starts a preprocessing directive.
        if line_state == "bol" and ch == "%" and nxt == ":":
            emit("%", "%", line_of[ch_pos])
            emit(":", ":", line_of[nxt_char_pos])
            line_state = "directive"
            pos = nxt2_pos
            continue
        # Identifier, or raw string literal: [u8|u|U|L]R"delim(...)delim".
        if ch == "_" or ch.isalpha():
            ident_chars = [ch]
            ident_positions = [ch_pos]
            scan = nxt_pos
            while True:
                c, c_nxt, c_pos = peek(scan)
                if c and _is_ident_char(c):
                    ident_chars.append(c)
                    ident_positions.append(c_pos)
                    scan = c_nxt
                else:
                    break
            ident = "".join(ident_chars)
            q_ch, _, q_pos = peek(scan)
            if ident in ("R", "u8R", "uR", "UR", "LR") and q_ch == '"':
                # C++11+ [lex.phases]: revert phase-2 line splicing inside raw
                # string delimiters and bodies by scanning raw `text`.
                paren = text.find("(", q_pos + 1)
                delim = text[q_pos + 1:paren] if paren != -1 else ""
                if (paren == -1 or len(delim) > 16 or
                        any(c in (" ", "\t", "\v", "\f", "\r", "\n", "\\", ")")
                            for c in delim)):
                    errors.append((line_of[ch_pos], "unterminated-string",
                                   "malformed raw string literal"))
                    break
                for tm in TRIGRAPH_RE.finditer(delim):
                    errors.append((
                        line_of[q_pos + 1 + tm.start()],
                        "trigraph",
                        f"uses C++ trigraph `{tm.group(0)}` in raw string "
                        f"delimiter",
                    ))
                closing = ")" + delim + '"'
                end = text.find(closing, paren + 1)
                if end == -1:
                    errors.append((line_of[ch_pos], "unterminated-string",
                                   "unterminated raw string literal"))
                    break
                stop = end + len(closing)
                for k in range(ch_pos, stop):
                    c = "\n" if text[k] == "\n" else " "
                    emit(c, c, line_of[k])
                line_state = "code"
                pos = stop
                continue
            for c, c_pos in zip(ident_chars, ident_positions):
                emit(c, c, line_of[c_pos])
            pos = scan
            continue
        # pp-number (C++14+ [lex.ppnumber]): starts with an ASCII digit or
        # '.' followed by an ASCII digit. Only here is '\'' a digit separator,
        # so tokens like `case'"':` or `return'"';` still lex `'"'` as a char
        # literal rather than opening a fake string.
        if _is_ascii_digit(ch) or (ch == "." and _is_ascii_digit(nxt)):
            if ch == ".":
                emit(ch, ch, line_of[ch_pos])
                emit(nxt, nxt, line_of[nxt_char_pos])
                pos = nxt2_pos
            else:
                emit(ch, ch, line_of[ch_pos])
                pos = nxt_pos
            while True:
                c, c_nxt, c_pos = peek(pos)
                if not c:
                    pos = c_nxt
                    break
                c_next, c_nxt2, c_next_pos = peek(c_nxt)
                if c == "'" and c_next and _is_ident_char(c_next):
                    emit(c, c, line_of[c_pos])
                    emit(c_next, c_next, line_of[c_next_pos])
                    pos = c_nxt2
                    continue
                if c in ("e", "E", "p", "P") and c_next in ("+", "-"):
                    emit(c, c, line_of[c_pos])
                    emit(c_next, c_next, line_of[c_next_pos])
                    pos = c_nxt2
                    continue
                if _is_ident_char(c) or c == ".":
                    emit(c, c, line_of[c_pos])
                    pos = c_nxt
                    continue
                break
            continue
        # Normal string literal: preserve in `with_strings` (for #include),
        # blank interior in `no_strings`. Character literal likewise
        # (pp-number digit separators were already consumed).
        if ch == '"':
            pos = quoted_literal(ch_pos, nxt_pos, '"', "string literal")
            continue
        if ch == "'":
            pos = quoted_literal(ch_pos, nxt_pos, "'", "character literal")
            continue
        emit(ch, ch, line_of[ch_pos])
        pos = nxt_pos

    return "".join(with_strings), "".join(no_strings), line_map, errors


def scan_cpp_text(path, text, *, mujoco_plugin=False, is_test_cpp=False,
                  exempt_cli=None):
    """Returns a list of SourceViolation found in one C++ source/header."""
    # GCC and Clang accept a leading UTF-8 BOM before line-1 directives.
    text = text.removeprefix("\ufeff")
    violations = []
    with_strings, no_strings, line_map, errors = _strip_cpp_comments(text)
    for lineno, kind, detail in errors:
        violations.append(SourceViolation(path, lineno, kind, detail))

    # Check every logical line for #include / #include_next directives.
    # Split only on '\n' (not str.splitlines(), which splits on \v and \f —
    # horizontal whitespace in GCC/Clang preprocessor directives).
    offset = 0
    total_len = len(with_strings)
    while offset < total_len:
        nl = with_strings.find("\n", offset)
        end = total_len if nl == -1 else nl + 1
        line_text = with_strings[offset:end].rstrip("\r\n")
        m = INCLUDE_DIRECTIVE_RE.match(line_text)
        if m:
            lineno = line_map[offset + m.start()] if line_map else 1
            directive = m.group(1)
            rest = m.group(2).strip(" \t\v\f")
            hm = HEADER_NAME_RE.match(rest)
            if not hm:
                violations.append(SourceViolation(
                    path, lineno, "computed-include",
                    f"#{directive} {rest or '<empty>'} (computed #include "
                    f"cannot be verified statically)"))
            else:
                raw_header = hm.group(1) if hm.group(1) is not None else hm.group(2)
                norm = _normalize_include(raw_header)
                if _is_forbidden_include(norm, mujoco_plugin=mujoco_plugin,
                                         is_test_cpp=is_test_cpp):
                    violations.append(SourceViolation(
                        path, lineno, "forbidden-include",
                        f"#{directive} \"{raw_header}\" (normalized: {norm})",
                        header=norm))
                elif _is_non_cpp_include(norm):
                    violations.append(SourceViolation(
                        path, lineno, "non-cpp-include",
                        f"#{directive} \"{raw_header}\" (non-C++ filename "
                        f"cannot be included; bypasses source discovery)"))
        offset = end

    # Check non-comment, non-string code for forbidden internal symbols.
    for symbol, pattern in FORBIDDEN_SYMBOLS:
        for m in pattern.finditer(no_strings):
            lineno = line_map[m.start()] if line_map else 1
            violations.append(SourceViolation(
                path, lineno, "forbidden-symbol",
                f"references forbidden framework internal `{symbol}`"))

    # Check non-test, non-CLI robot code for RULES.md 1 & 8 symbols.
    in_cli = (path in NON_NODE_CLI_FILES) if exempt_cli is None else bool(
        exempt_cli)
    if not _is_test_or_fixture_path(path) and not in_cli:
        for _, pattern, kind, detail, rule in ROBOT_SAFETY_CPP_SYMBOLS:
            for m in pattern.finditer(no_strings):
                lineno = line_map[m.start()] if line_map else 1
                violations.append(SourceViolation(
                    path, lineno, kind, detail, rule=rule))

    # Refuse preprocessor token pasting (## and %:%:) outside comments and
    # strings so macros cannot assemble NodeAccess/HardwareAccess identifiers.
    for m in TOKEN_PASTE_RE.finditer(no_strings):
        lineno = line_map[m.start()] if line_map else 1
        violations.append(SourceViolation(
            path, lineno, "token-paste",
            f"uses preprocessor token pasting `{m.group(0)}` (can assemble "
            f"forbidden framework internals)"))

    # Refuse C++ trigraphs in code (comments and `??/` in literals were
    # checked in `_strip_cpp_comments`).
    for m in TRIGRAPH_RE.finditer(no_strings):
        lineno = line_map[m.start()] if line_map else 1
        violations.append(SourceViolation(
            path, lineno, "trigraph",
            f"uses C++ trigraph `{m.group(0)}` (can assemble directives, "
            f"token pasting, or line splices under -trigraphs)"))

    # Refuse C++ Universal Character Names (\uXXXX / \UXXXXXXXX) outside
    # comments and string/char literals, where they can spell forbidden
    # identifiers such as `Node\u0041ccess`.
    for m in UCN_RE.finditer(no_strings):
        lineno = line_map[m.start()] if line_map else 1
        violations.append(SourceViolation(
            path, lineno, "ucn-identifier",
            f"uses C++ universal character name `{m.group(0)}` in code "
            f"(can spell forbidden framework internals)"))

    violations.sort(key=lambda v: (v.line, v.kind, v.detail))
    return violations


def scan_starlark_ast(path, tree, *, mujoco_plugin=False):
    """Refuses BUILD / `.bzl` string constants carrying bypass symbols,
    token pasting, C++ trigraphs, forbidden header paths, or forbidden
    `-include`/`-imacros`/`-trigraphs`/`-ftrigraphs`/include-path compiler
    flags, as well as non-empty (or dynamic/mutated) `includes` keyword
    arguments and dynamic/mutated `**kwargs` splats."""
    shadowed_names = _collect_shadowed_names(tree)
    shadowed_builtins, shadowed_rules = shadowed_names
    bindings = _collect_starlark_bindings(tree, shadowed_names=shadowed_names)
    safe_bindings = _collect_starlark_bindings(
        tree, container_safe=True, shadowed_names=shadowed_names)
    violations = []
    seen_keys = set()
    reported_flag_nodes = set()

    def add(lineno, kind, detail, header=""):
        key = (lineno, kind, detail)
        if key not in seen_keys:
            seen_keys.add(key)
            violations.append(SourceViolation(path, lineno, kind, detail,
                                              header=header))

    # Refuse non-empty (or dynamic/mutated) `includes = ...` attributes and
    # non-literal/mutated `**kwargs` splats on rule/macro calls: Bazel
    # translates `includes` into `-isystem` search paths that can shorten
    # `#include` paths past static header checks. Unmodified `.bzl` macro
    # `**kwargs` pass-through stays allowed because call sites are checked.
    def check_calls(node, passthrough_kwargs):
        if isinstance(node, ast.FunctionDef):
            shadowed = {
                arg.arg
                for arg in (list(node.args.posonlyargs) +
                            list(node.args.args) +
                            list(node.args.kwonlyargs))
            }
            if node.args.vararg:
                shadowed.add(node.args.vararg.arg)
            if node.args.kwarg:
                shadowed.add(node.args.kwarg.arg)
            inner_kwargs = set(passthrough_kwargs) - shadowed
            if (node.args.kwarg and not _function_mutates_kwarg(
                    node, node.args.kwarg.arg,
                    shadowed_builtins, shadowed_rules)):
                inner_kwargs.add(node.args.kwarg.arg)
            for default in node.args.defaults:
                check_calls(default, passthrough_kwargs)
            for default in node.args.kw_defaults:
                if default is not None:
                    check_calls(default, passthrough_kwargs)
            for dec in node.decorator_list:
                check_calls(dec, passthrough_kwargs)
            inner_frozen = frozenset(inner_kwargs)
            for stmt in node.body:
                check_calls(stmt, inner_frozen)
            return
        if isinstance(node, ast.Lambda):
            shadowed = {
                arg.arg
                for arg in (list(node.args.posonlyargs) +
                            list(node.args.args) +
                            list(node.args.kwonlyargs))
            }
            if node.args.vararg:
                shadowed.add(node.args.vararg.arg)
            if node.args.kwarg:
                shadowed.add(node.args.kwarg.arg)
            for default in node.args.defaults:
                check_calls(default, passthrough_kwargs)
            for default in node.args.kw_defaults:
                if default is not None:
                    check_calls(default, passthrough_kwargs)
            check_calls(node.body, passthrough_kwargs - shadowed)
            return
        if isinstance(node, ast.Call):
            for kw in node.keywords:
                if kw.arg == "includes":
                    if not _is_empty_starlark_includes(kw.value, safe_bindings):
                        lineno = getattr(
                            kw, "lineno", getattr(node, "lineno", 1))
                        add(lineno, "starlark-forbidden-includes",
                            "Starlark call sets `includes` (adds -isystem "
                            "search paths that can shorten #include paths)")
                elif kw.arg is None:
                    if (isinstance(kw.value, ast.Name) and
                            kw.value.id in passthrough_kwargs):
                        continue
                    if not _is_safe_starlark_kwargs_dict(
                            kw.value, safe_bindings, bindings):
                        lineno = getattr(
                            kw, "lineno", getattr(node, "lineno", 1))
                        add(lineno, "starlark-forbidden-includes",
                            "Starlark call sets `includes` or uses "
                            "dynamic/mutated **kwargs (adds -isystem search "
                            "paths or cannot verify statically that `includes` "
                            "is unset)")
        for child in ast.iter_child_nodes(node):
            check_calls(child, passthrough_kwargs)

    check_calls(tree, frozenset())

    # First detect adjacent flag+arg list/tuple pairs like `["-include", "foo"]`.
    for node in ast.walk(tree):
        if isinstance(node, (ast.List, ast.Tuple)):
            elts = node.elts
            for idx in range(len(elts) - 1):
                flag = _eval_starlark_str(elts[idx], bindings)
                if flag in FORBIDDEN_COPT_ADJACENT_FLAGS:
                    arg = _eval_starlark_str(elts[idx + 1], bindings)
                    if arg is not None:
                        lineno = getattr(elts[idx], "lineno", 1)
                        add(lineno, "starlark-forbidden-copt",
                            f"Starlark list uses forbidden compiler flag "
                            f"`{flag}` with `{arg}`")
                        reported_flag_nodes.add(id(elts[idx]))

    # Inspect every string constant (and constant string concatenation/join).
    for node in ast.walk(tree):
        if not isinstance(node, (ast.Constant, ast.BinOp, ast.Call)):
            continue
        val = _eval_starlark_str(node, bindings)
        if val is None:
            continue
        lineno = getattr(node, "lineno", 1)

        for symbol, pattern in FORBIDDEN_SYMBOLS:
            if pattern.search(val):
                add(lineno, "starlark-forbidden-symbol",
                    f"Starlark string references forbidden framework internal "
                    f"`{symbol}`")

        for m in TOKEN_PASTE_RE.finditer(val):
            add(lineno, "starlark-token-paste",
                f"Starlark string uses preprocessor token pasting "
                f"`{m.group(0)}` (can assemble forbidden framework internals)")

        for m in TRIGRAPH_RE.finditer(val):
            add(lineno, "starlark-trigraph",
                f"Starlark string uses C++ trigraph `{m.group(0)}` (can "
                f"assemble token pasting or directives in compiler defines)")

        for m in UCN_RE.finditer(val):
            add(lineno, "starlark-ucn-identifier",
                f"Starlark string uses C++ universal character name "
                f"`{m.group(0)}` (can spell forbidden framework internals in "
                f"compiler defines)")

        if id(node) not in reported_flag_nodes:
            for tok in re.findall(r"[^\s,]+", val):
                if FORBIDDEN_COPT_FLAG_RE.match(tok):
                    add(lineno, "starlark-forbidden-copt",
                        f"Starlark string uses forbidden compiler flag `{tok}`")

        for cand in _extract_starlark_header_candidates(val):
            norm = _normalize_include(cand)
            if _is_forbidden_include(norm, starlark=True,
                                     mujoco_plugin=mujoco_plugin):
                add(lineno, "starlark-forbidden-include",
                    f"Starlark string references forbidden header `{norm}`",
                    header=norm)

    violations.sort(key=lambda v: (v.line, v.kind, v.detail))
    return violations


def _extract_build_referenced_files(build_path, tree, tracked_set, pkg_files):
    """Extracts tracked files referenced in BUILD `hdrs` or `textual_hdrs`
    (expanding same-package `filegroup`s), so even a file whose suffix is on
    `NON_CPP_SUFFIXES` is scanned as C++ if explicitly included as a header."""
    pkg = os.path.dirname(build_path)
    bindings = _collect_starlark_bindings(tree)

    def extract_strings(node, seen=frozenset()):
        val = _eval_starlark_str(node, bindings, seen)
        if val is not None:
            yield val
            return
        if isinstance(node, ast.Name) and node.id in bindings:
            if node.id not in seen:
                yield from extract_strings(bindings[node.id], seen | {node.id})
            return
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
                node.func.id == "glob"):
            inc_patterns = []
            exc_patterns = []
            if node.args:
                inc_patterns.extend(extract_strings(node.args[0], seen))
            for kw in node.keywords:
                if kw.arg == "include":
                    inc_patterns.extend(extract_strings(kw.value, seen))
                elif kw.arg == "exclude":
                    exc_patterns.extend(extract_strings(kw.value, seen))
            inc_res = [_glob_to_regex(p) for p in inc_patterns]
            exc_res = [_glob_to_regex(p) for p in exc_patterns]
            for rel in pkg_files:
                if (any(r.match(rel) for r in inc_res) and
                        not any(r.match(rel) for r in exc_res)):
                    yield rel
            return
        for child in ast.iter_child_nodes(node):
            yield from extract_strings(child, seen)

    # Index same-package filegroups so `textual_hdrs = [":fg"]` expands `fg`.
    filegroups = {}
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
                node.func.id == "filegroup"):
            fg_name = None
            fg_srcs = []
            for kw in node.keywords:
                if kw.arg == "name":
                    fg_name = _eval_starlark_str(kw.value, bindings)
                elif kw.arg == "srcs":
                    fg_srcs.extend(extract_strings(kw.value))
            if fg_name:
                filegroups[fg_name] = fg_srcs

    def resolve_with_filegroups(raw, seen_fg=frozenset()):
        candidate = _resolve_build_label(pkg, raw)
        if not candidate:
            return
        if candidate in tracked_set:
            yield candidate
            return
        # Check same-package filegroup target name (`:fg`, `fg`, `//pkg:fg`).
        fg_key = None
        if raw.startswith(":"):
            fg_key = raw[1:]
        elif raw.startswith("//"):
            body = raw[2:]
            if ":" in body:
                target_pkg, target_name = body.split(":", 1)
                if target_pkg == pkg:
                    fg_key = target_name
        elif "/" not in raw:
            fg_key = raw
        if fg_key and fg_key in filegroups and fg_key not in seen_fg:
            for src in filegroups[fg_key]:
                yield from resolve_with_filegroups(src, seen_fg | {fg_key})

    found = set()
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        for kw in node.keywords:
            if kw.arg not in ("hdrs", "textual_hdrs"):
                continue
            for raw in extract_strings(kw.value):
                for candidate in resolve_with_filegroups(raw):
                    if not _is_in_scanned_tree(candidate):
                        continue
                    if _is_starlark_file(candidate):
                        continue
                    found.add(candidate)
    return found


def discover_scanned_files(files, read):
    """Discovers every tracked source file and Starlark (`BUILD`, `BUILD.bazel`,
    `.bzl`) file under `bench/`, `examples/`, `tools/scaffold_testdata/`, and
    any other robot tree outside `talOS/`.

    Returns `(cpp_files, starlark_trees, read_errors)` where:
    - `cpp_files`: sorted list of files to scan as C++ (every tracked file
      not on `NON_CPP_BASENAMES`/`NON_CPP_SUFFIXES`, plus any file referenced
      via BUILD `hdrs`/`textual_hdrs`);
    - `starlark_trees`: sorted list of `(path, ast_tree)` pairs for every
      `BUILD`, `BUILD.bazel`, and `.bzl` file under the scanned roots;
    - `read_errors`: list of `(path, detail)` for any Starlark file that could
      not be read, decoded as UTF-8, or parsed (fail closed).
    """
    tracked_set = set(files)
    by_pkg = {}
    for path in files:
        if not _is_in_scanned_tree(path):
            continue
        # Record every file under each ancestor directory so package globs see
        # subdirectory files (e.g. `glob(["inc/*"])`).
        parts = path.split("/")
        for depth in range(len(parts)):
            pkg = "/".join(parts[:depth])
            rel = "/".join(parts[depth:])
            by_pkg.setdefault(pkg, []).append(rel)

    cpp_files = set()
    starlark_trees = []
    read_errors = []
    for path in sorted(files):
        if not _is_in_scanned_tree(path):
            continue
        if _is_starlark_file(path):
            try:
                content = read(path).removeprefix("\ufeff")
            except (OSError, UnicodeDecodeError) as exc:
                read_errors.append((path, f"cannot read Starlark file: {exc}"))
                continue
            try:
                tree = ast.parse(content, filename=path)
            except SyntaxError as exc:
                read_errors.append((path, f"cannot parse Starlark file: {exc}"))
                continue
            starlark_trees.append((path, tree))
            if os.path.basename(path) in STARLARK_BASENAMES:
                pkg = os.path.dirname(path)
                cpp_files.update(_extract_build_referenced_files(
                    path, tree, tracked_set, by_pkg.get(pkg, ())))
            continue
        if not _is_non_cpp_file(path):
            cpp_files.add(path)
    return sorted(cpp_files), starlark_trees, read_errors


def _is_exempt_cli_violation(violation, exempt_cli_files):
    allowed_headers = exempt_cli_files.get(violation.path)
    if not allowed_headers:
        return False
    if violation.kind != "forbidden-include":
        return False
    if violation.header.lower() in NEVER_EXEMPT_INCLUDES_LOWER:
        return False
    return violation.header in allowed_headers


def run_source_checks(files, read, exempt_cli_files=None, out=sys.stdout,
                      is_symlink=None, mujoco_plugin_packages=frozenset(),
                      cli_envelope_files=frozenset(),
                      exempt_test_files=None):
    """Scans C++ sources and BUILD/`.bzl` files outside `talOS/` for RULES.md 2
    bypasses. Returns the number of failures."""
    if exempt_cli_files is None:
        exempt_cli_files = NON_NODE_CLI_FILES
    exempt_test_map = {} if exempt_test_files is None else exempt_test_files
    cli_envelope_set = frozenset(cli_envelope_files)
    failures = 0
    non_symlink_files = []
    for path in files:
        if (is_symlink is not None and _is_in_scanned_tree(path) and
                is_symlink(path)):
            failures += 1
            print(f"VIOLATION {path}: symlink under scanned tree cannot be "
                  f"verified statically (fail closed)", file=out)
            continue
        non_symlink_files.append(path)

    cpp_files, starlark_trees, read_errors = discover_scanned_files(
        non_symlink_files, read)
    for path, detail in read_errors:
        failures += 1
        print(f"VIOLATION {path}: {detail} (fail closed)", file=out)

    verified_cli_envelope, cli_errors = verify_cli_envelope_files(
        cli_envelope_set, cpp_files, starlark_trees)
    for detail in cli_errors:
        failures += 1
        print(f"VIOLATION {detail}", file=out)

    build_pkgs = frozenset(
        posixpath.dirname(p) for p in non_symlink_files
        if _is_in_scanned_tree(p) and
        posixpath.basename(p) in STARLARK_BASENAMES)

    for path, tree in starlark_trees:
        is_plugin_build = (
            posixpath.basename(path) in STARLARK_BASENAMES and
            posixpath.dirname(path) in mujoco_plugin_packages)
        for violation in scan_starlark_ast(path, tree,
                                           mujoco_plugin=is_plugin_build):
            failures += 1
            print(f"VIOLATION {violation.path}:{violation.line}: "
                  f"{violation.detail} (RULES.md 2 / REQ-SAFE-27)", file=out)
        for violation in scan_frc_library_only_nodes(path, tree):
            failures += 1
            print(f"VIOLATION {violation.path}:{violation.line}: "
                  f"{violation.detail} (REQ-CONTRACT-15)", file=out)

    for path, allowed_headers in sorted(exempt_cli_files.items()):
        if not allowed_headers:
            failures += 1
            print(f"STALE non-node CLI exemption {path}: empty header list; "
                  f"delete the entry", file=out)
            continue
        for header in sorted(allowed_headers):
            if header.lower() in NEVER_EXEMPT_INCLUDES_LOWER:
                failures += 1
                print(f"VIOLATION {path}: exemption cannot allow {header} "
                      f"(NEVER_EXEMPT_INCLUDES)", file=out)

    for path, allowed_headers in sorted(exempt_test_map.items()):
        if not path.endswith("_test.cc"):
            failures += 1
            print(f"VIOLATION {path}: parity test header exemption only "
                  f"allows *_test.cc sources (fail closed)", file=out)
            continue
        if not allowed_headers:
            failures += 1
            print(f"STALE parity test exemption {path}: empty header list; "
                  f"delete the entry", file=out)
            continue
        for header in sorted(allowed_headers):
            if header.lower() in NEVER_EXEMPT_INCLUDES_LOWER:
                failures += 1
                print(f"VIOLATION {path}: exemption cannot allow {header} "
                      f"(NEVER_EXEMPT_INCLUDES)", file=out)

    used_exemptions = set()
    used_test_exemptions = set()
    used_cli_envelope = set()
    for path in cpp_files:
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError) as exc:
            failures += 1
            print(f"VIOLATION {path}: cannot read source file: {exc} "
                  f"(fail closed)", file=out)
            continue
        in_plugin_pkg = (
            bool(mujoco_plugin_packages) and
            _owning_bazel_package(path, build_pkgs) in mujoco_plugin_packages)
        for violation in scan_cpp_text(
                path, text,
                mujoco_plugin=in_plugin_pkg,
                is_test_cpp=_is_plugin_test_cpp(path),
                exempt_cli=(path in exempt_cli_files)):
            if _is_exempt_cli_violation(violation, exempt_cli_files):
                used_exemptions.add((path, violation.header))
                continue
            if (path.endswith("_test.cc") and
                    _is_exempt_cli_violation(violation, exempt_test_map)):
                used_test_exemptions.add((path, violation.header))
                continue
            if (path in verified_cli_envelope and
                    violation.kind == "forbidden-target-envelope"):
                used_cli_envelope.add(path)
                continue
            failures += 1
            rule = violation.rule or "RULES.md 2 / REQ-SAFE-27"
            print(f"VIOLATION {violation.path}:{violation.line}: "
                  f"{violation.detail} ({rule})", file=out)

    for path in sorted(verified_cli_envelope):
        if path not in used_cli_envelope:
            failures += 1
            print(f"STALE CLI TargetEnvelope allowlist entry {path}: "
                  f"no TargetEnvelope hit left; delete the entry", file=out)

    for path, allowed_headers in sorted(exempt_test_map.items()):
        if not path.endswith("_test.cc"):
            continue
        for header in sorted(allowed_headers):
            if header.lower() in NEVER_EXEMPT_INCLUDES_LOWER:
                continue
            if (path, header) not in used_test_exemptions:
                failures += 1
                print(f"STALE parity test exemption {path} ({header}): "
                      f"no exempted hit left; delete the entry", file=out)

    for path, allowed_headers in sorted(exempt_cli_files.items()):
        for header in sorted(allowed_headers):
            if header.lower() in NEVER_EXEMPT_INCLUDES_LOWER:
                continue
            if (path, header) not in used_exemptions:
                failures += 1
                print(f"STALE non-node CLI exemption {path} ({header}): "
                      f"no exempted hit left; delete the entry", file=out)

    exempt_header_count = sum(len(h) for h in exempt_cli_files.values())
    if failures:
        print(f"{failures} RULES.md 2 C++ bypass check(s) failed", file=out)
    else:
        print(f"C++ devices-layer bypass check passed "
              f"({len(cpp_files)} source file(s), "
              f"{len(starlark_trees)} Starlark file(s), "
              f"{exempt_header_count} allowlisted CLI header(s))", file=out)
    return failures
