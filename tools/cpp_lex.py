"""Canonical stdlib-only C++ comment, string, raw-string, and pp-number lexer.

Provides `splice_cpp_continuations`, `strip_cpp_with_lines`, and `strip_cpp`
for source lints (`tools/test_time`, `tools/testing_rules`, `tools/node_matrix`,
and `tools/check_wire_byte_order`).

Handles:
- Optional C++ translation phase-2 backslash-newline splicing with exact
  1-based original line maps (`splice_continuations=True`),
- `//` line comments and `/* ... */` block comments (replaced with spaces,
  preserving newlines),
- C++11 prefixed raw string literals (`[u8|u|U|L]R"delim(...)delim"`) with the
  16-character delimiter cap and forbidden-delimiter checks (` \t\v\f\r\n\\()`),
- Identifiers lexed whole before pp-numbers so `case'"':` / `return'"';` are
  never misparsed as C++14 digit separators,
- C++14 pp-numbers with digit separators (including leading-dot `.5'0`,
  hex/binary literals, and `e`/`E`/`p`/`P` signed exponents),
- Normal string and character literals (keeping outer quotes and blanking
  interiors with spaces/newlines when `strip_strings=True`).

Imported as `tools.cpp_lex` under Bazel and as `cpp_lex` when a script is
invoked directly as `python3 tools/<script>.py`.
"""

RAW_STRING_PREFIXES = frozenset({"R", "u8R", "uR", "UR", "LR"})
RAW_STRING_DELIM_MAX_LEN = 16
_RAW_STRING_DELIM_FORBIDDEN = frozenset(" \t\v\f\r\n\\()")


def is_ident_char(ch):
    """True for ASCII identifier characters (`[A-Za-z0-9_]`)."""
    return (ch == "_" or ("a" <= ch <= "z") or ("A" <= ch <= "Z") or
            ("0" <= ch <= "9"))


def splice_cpp_continuations(text):
    """C++ translation phase 2: removes backslash-newline continuations
    (including optional trailing horizontal whitespace) and returns
    `(spliced_text, line_map)` mapping each output character index to its
    1-based original line number."""
    spliced = []
    line_map = []
    line = 1
    i = 0
    n = len(text)
    while i < n:
        ch = text[i]
        if ch == "\\":
            j = i + 1
            while j < n and text[j] in (" ", "\t", "\v", "\f"):
                j += 1
            if j < n and text[j] == "\r":
                j += 1
            if j < n and text[j] == "\n":
                i = j + 1
                line += 1
                continue
        spliced.append(ch)
        line_map.append(line)
        if ch == "\n":
            line += 1
        i += 1
    return "".join(spliced), line_map


def _build_line_map(text):
    line_map = []
    line = 1
    for ch in text:
        line_map.append(line)
        if ch == "\n":
            line += 1
    return line_map


def _strip_cpp_impl(text, *, strip_strings=False, strip_raw_strings=False,
                    splice_continuations=False, track_lines=False,
                    collapse_directive_comments=False, errors=None):
    if splice_continuations:
        src, src_lines = splice_cpp_continuations(text)
        if not track_lines:
            src_lines = None
    else:
        src = text
        src_lines = _build_line_map(text) if track_lines else None

    out = []
    out_lines = [] if track_lines else None
    i = 0
    n = len(src)
    at_bol = True
    in_directive = False

    def emit(s, line_no):
        nonlocal at_bol, in_directive
        out.append(s)
        if out_lines is not None:
            out_lines.extend([line_no] * len(s))
        if collapse_directive_comments:
            for ch_e in s:
                if ch_e == "\n":
                    at_bol = True
                    in_directive = False
                elif at_bol and ch_e not in (" ", "\t"):
                    in_directive = ch_e == "#"
                    at_bol = False

    def emit_slice(start, end):
        nonlocal at_bol, in_directive
        chunk = src[start:end]
        out.append(chunk)
        if out_lines is not None:
            out_lines.extend(src_lines[start:end])
        if collapse_directive_comments:
            for ch_e in chunk:
                if ch_e == "\n":
                    at_bol = True
                    in_directive = False
                elif at_bol and ch_e not in (" ", "\t"):
                    in_directive = ch_e == "#"
                    at_bol = False

    while i < n:
        ch = src[i]
        nxt = src[i + 1] if i + 1 < n else ""
        ln = src_lines[i] if src_lines is not None else 0

        # Line comment `// ...`.
        if ch == "/" and nxt == "/":
            start = i
            while i < n and src[i] != "\n":
                i += 1
            out.append(" " * (i - start))
            if out_lines is not None:
                out_lines.extend(src_lines[start:i])
            continue

        # Block comment `/* ... */`.
        if ch == "/" and nxt == "*":
            emit("  ", ln) if src_lines is None else (
                emit(" ", ln), emit(" ", src_lines[i + 1]))
            i += 2
            closed = False
            while i < n:
                if src[i] == "*" and i + 1 < n and src[i + 1] == "/":
                    if src_lines is None:
                        out.append("  ")
                    else:
                        emit(" ", src_lines[i])
                        emit(" ", src_lines[i + 1])
                    i += 2
                    closed = True
                    break
                nl_rep = (" " if (collapse_directive_comments and in_directive)
                          else "\n")
                emit(nl_rep if src[i] == "\n" else " ",
                     src_lines[i] if src_lines is not None else 0)
                i += 1
            if not closed and errors is not None:
                errors.append((ln, "unterminated-comment",
                               "unterminated block comment"))
            continue

        # Identifier or C++11 prefixed raw string `[u8|u|U|L]R"delim(...)delim"`.
        # Lexed whole before pp-numbers so `case'"':` / `return'"';` are never
        # mistaken for a C++14 digit separator.
        if ch == "_" or ch.isalpha():
            j = i + 1
            while j < n and (src[j].isalnum() or src[j] == "_"):
                j += 1
            ident = src[i:j]
            if (ident in RAW_STRING_PREFIXES and j < n and src[j] == '"'):
                paren = src.find("(", j + 1)
                if paren != -1 and paren - (j + 1) <= RAW_STRING_DELIM_MAX_LEN:
                    delim = src[j + 1:paren]
                    if not any(c in _RAW_STRING_DELIM_FORBIDDEN for c in delim):
                        end_marker = ")" + delim + '"'
                        end = src.find(end_marker, paren + 1)
                        if end != -1:
                            end_idx = end + len(end_marker)
                            if strip_strings or strip_raw_strings:
                                emit('"', ln)
                                for k in range(i + 1, end_idx - 1):
                                    emit(
                                        "\n" if src[k] == "\n" else " ",
                                        src_lines[k]
                                        if src_lines is not None else 0,
                                    )
                                emit(
                                    '"',
                                    src_lines[end_idx - 1]
                                    if src_lines is not None else 0,
                                )
                            else:
                                emit_slice(i, end_idx)
                            i = end_idx
                            continue
                        if errors is not None:
                            errors.append((ln, "unterminated-string",
                                           "unterminated raw string literal"))
                            i = n
                            continue
            emit_slice(i, j)
            i = j
            continue

        # C++ pp-number (including leading-dot `.5'0`, C++14 `'` digit
        # separators, and `e`/`E`/`p`/`P` signed exponents).
        if ch.isdigit() or (ch == "." and nxt.isdigit()):
            start = i
            i += 2 if ch == "." else 1
            while i < n:
                c = src[i]
                c_next = src[i + 1] if i + 1 < n else ""
                if c == "'" and c_next and (c_next.isalnum() or c_next == "_"):
                    i += 2
                    continue
                if c in ("e", "E", "p", "P") and c_next in ("+", "-"):
                    i += 2
                    continue
                if c.isalnum() or c in ("_", "."):
                    i += 1
                    continue
                break
            emit_slice(start, i)
            continue

        # Normal string or character literal (`"..."`, `'...'`).
        if ch in ('"', "'"):
            quote = ch
            emit(quote, ln)
            i += 1
            while i < n:
                c = src[i]
                c_ln = src_lines[i] if src_lines is not None else 0
                i += 1
                if c == "\\" and i < n:
                    escaped = src[i]
                    e_ln = src_lines[i] if src_lines is not None else 0
                    i += 1
                    if strip_strings:
                        emit("\n" if escaped == "\n" else " ", c_ln)
                        if escaped != "\n":
                            emit(" ", e_ln)
                    else:
                        emit(c, c_ln)
                        emit(escaped, e_ln)
                    continue
                if c == quote or c == "\n":
                    emit(c, c_ln)
                    break
                emit(" " if strip_strings else c, c_ln)
            continue

        emit(ch, ln)
        i += 1

    return "".join(out), out_lines


def strip_cpp_with_lines(text, *, strip_strings=False, strip_raw_strings=False,
                         splice_continuations=False,
                         collapse_directive_comments=False, errors=None):
    """Strips C++ comments (and optionally string/char/raw-string interiors),
    returning `(stripped_text, line_map)` with 1-based original line numbers.
    When `errors` (a list) is provided, appends `(line, kind, detail)` tuples
    for unterminated block comments or raw string literals."""
    return _strip_cpp_impl(
        text, strip_strings=strip_strings, strip_raw_strings=strip_raw_strings,
        splice_continuations=splice_continuations, track_lines=True,
        collapse_directive_comments=collapse_directive_comments, errors=errors)


def strip_cpp(text, *, strip_strings=False, splice_continuations=False):
    """Strips C++ comments (and optionally string/char/raw-string interiors)
    while preserving newlines."""
    return _strip_cpp_impl(
        text, strip_strings=strip_strings,
        splice_continuations=splice_continuations, track_lines=False)[0]
