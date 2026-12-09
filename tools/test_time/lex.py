"""Language-aware comment and string literal stripping with 1-based line maps.

Leaf module of `tools/test_time` (standard library only): strips C/C++/TS
`//` and `/* ... */` comments (handling C++ translation phase-2 backslash-
newline splicing, prefixed raw strings, C++14 digit separators, and keeping
TypeScript template literals verbatim) and `#` comments in Python/Starlark/
shell/YAML (splicing explicit Python line continuations and keeping f-strings
verbatim) while preserving exact 1-based source line numbers.
"""

import os

C_COMMENT_SUFFIXES = (".cc", ".h", ".cpp", ".hpp", ".ts", ".tsx")
PY_COMMENT_SUFFIXES = (".py", ".bzl")
PY_COMMENT_NAMES = ("BUILD", "BUILD.bazel")


def _copy_quoted(text, i, quote, out, blank, escapes=True, multiline=False):
    """Appends to `out` the rest of a quoted literal whose interior starts at
    `text[i]`, through its closing `quote`, and returns the index after it. A
    newline ends it unless `multiline`; a backslash escapes the next
    character when `escapes`. With `blank`, the interior becomes spaces (two
    for an escape), newlines kept."""
    n = len(text)
    while i < n:
        c = text[i]
        i += 1
        if c == "\\" and escapes and i < n:
            escaped = text[i]
            i += 1
            if blank:
                out.append("\n" if escaped == "\n" else "  ")
            else:
                out.append(c)
                out.append(escaped)
            continue
        if c == quote or (c == "\n" and not multiline):
            out.append(c)
            break
        out.append(("\n" if c == "\n" else " ") if blank else c)
    return i


def _is_line_continuation(text, i):
    r"""True when the backslash at `text[i]` (outside strings) ends its line
    but for spaces, tabs or `\r`. The strippers replace it with a space,
    keeping `\n`, so multiline invocations match `\s*` and 1-based line
    numbers stay exact."""
    n = len(text)
    j = i + 1
    while j < n and text[j] in (" ", "\t", "\r"):
        j += 1
    return j < n and text[j] == "\n"


def _splice_cpp_continuations(text):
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


def _strip_c_comments_with_lines(text, is_ts=False, strip_strings=False):
    """Replaces `// ...` and `/* ... */` comments (and, when `strip_strings` is
    set, non-template string/char literal interiors) with spaces, returning
    `(stripped, line_map)` with exact 1-based original line numbers."""
    if is_ts:
        src = text
        src_lines = None
    else:
        src, src_lines = _splice_cpp_continuations(text)

    out = []
    out_lines = [] if src_lines is not None else None
    i = 0
    n = len(src)

    def emit(s, line_no):
        out.append(s)
        if out_lines is not None:
            out_lines.extend([line_no] * len(s))

    def copy_quoted_tracked(start, quote, blank, multiline=False):
        idx = start
        while idx < n:
            c = src[idx]
            ln = src_lines[idx] if src_lines is not None else 0
            idx += 1
            if c == "\\" and idx < n:
                escaped = src[idx]
                ln2 = src_lines[idx] if src_lines is not None else 0
                idx += 1
                if blank:
                    emit("\n" if escaped == "\n" else " ", ln)
                    if escaped != "\n":
                        emit(" ", ln2)
                else:
                    emit(c, ln)
                    emit(escaped, ln2)
                continue
            if c == quote or (c == "\n" and not multiline):
                emit(c, ln)
                break
            emit(("\n" if c == "\n" else " ") if blank else c, ln)
        return idx

    while i < n:
        ch = src[i]
        nxt = src[i + 1] if i + 1 < n else ""
        ln = src_lines[i] if src_lines is not None else 0
        # Line comment `// ...`.
        if ch == "/" and nxt == "/":
            while i < n and src[i] != "\n":
                emit(" ", src_lines[i] if src_lines is not None else 0)
                i += 1
            continue
        # Block comment `/* ... */` (multi-line state tracked across newlines).
        if ch == "/" and nxt == "*":
            emit(" ", ln)
            emit(" ", src_lines[i + 1] if src_lines is not None else 0)
            i += 2
            while i < n:
                if src[i] == "*" and i + 1 < n and src[i + 1] == "/":
                    emit(" ", src_lines[i] if src_lines is not None else 0)
                    emit(" ", src_lines[i + 1] if src_lines is not None else 0)
                    i += 2
                    break
                emit("\n" if src[i] == "\n" else " ",
                     src_lines[i] if src_lines is not None else 0)
                i += 1
            continue
        # C++ identifier or raw string literal `[u8|u|U|L]R"delim(...)delim"`
        # so quotes or comment tokens inside prefixed raw strings never desync
        # lexing or swallow the rest of the file.
        if not is_ts and (ch == "_" or ch.isalpha()):
            j = i + 1
            while j < n and (src[j].isalnum() or src[j] == "_"):
                j += 1
            ident = src[i:j]
            if (ident in ("R", "u8R", "uR", "UR", "LR") and
                    j < n and src[j] == '"'):
                paren = src.find("(", j + 1)
                if paren != -1 and paren - (j + 1) <= 16:
                    delim = src[j + 1:paren]
                    if not any(c in delim for c in " \t\v\f\r\n\\()"):
                        end_marker = ")" + delim + '"'
                        end = src.find(end_marker, paren + 1)
                        if end != -1:
                            end_idx = end + len(end_marker)
                            if strip_strings:
                                emit('"', src_lines[i])
                                for k in range(i + 1, end_idx - 1):
                                    emit("\n" if src[k] == "\n" else " ",
                                         src_lines[k])
                                emit('"', src_lines[end_idx - 1])
                            else:
                                for k in range(i, end_idx):
                                    emit(src[k], src_lines[k])
                            i = end_idx
                            continue
            for k in range(i, j):
                emit(src[k], src_lines[k])
            i = j
            continue
        # C++ numeric literal with optional `'` digit separators (e.g. `1'000`)
        # so a digit separator is never mistaken for a character literal.
        if (not is_ts and ch.isdigit() and
                (i == 0 or not (src[i - 1].isalnum() or src[i - 1] == "_"))):
            emit(ch, ln)
            i += 1
            while i < n:
                c = src[i]
                c_next = src[i + 1] if i + 1 < n else ""
                if c == "'" and (c_next.isalnum() or c_next == "_"):
                    emit(c, src_lines[i])
                    emit(c_next, src_lines[i + 1])
                    i += 2
                    continue
                if c in ("e", "E", "p", "P") and c_next in ("+", "-"):
                    emit(c, src_lines[i])
                    emit(c_next, src_lines[i + 1])
                    i += 2
                    continue
                if c.isalnum() or c in ("_", "."):
                    emit(c, src_lines[i])
                    i += 1
                    continue
                break
            continue
        # Quoted string / char / template literals: keep delimiters so `/*` or
        # `//` inside a literal does not start a comment; blank out interior
        # characters when `strip_strings` is set (except TS template literals,
        # which can evaluate `${...}`).
        if ch in ('"', "'") or (is_ts and ch == "`"):
            blank = strip_strings and ch != "`"
            emit(ch, ln)
            i = copy_quoted_tracked(i + 1, ch, blank, multiline=ch == "`")
            continue
        if is_ts and ch == "\\" and _is_line_continuation(src, i):
            emit(" ", ln)
            i += 1
            continue
        emit(ch, ln)
        i += 1
    return "".join(out), out_lines


def _strip_c_comments(text, is_ts=False, strip_strings=False):
    """Replaces `// ...` and `/* ... */` comments (and, when `strip_strings` is
    set, non-template string/char literal interiors) with spaces."""
    return _strip_c_comments_with_lines(
        text, is_ts=is_ts, strip_strings=strip_strings)[0]


def _strip_hash_comments_with_lines(text, python_strings=True,
                                    strip_strings=False):
    """Replaces `# ...` comments (and, when `strip_strings` is set, non-f-string
    Python string literal interiors) with spaces, splicing Python explicit `\\`
    line continuations while returning a per-character 1-based original line map."""
    out = []
    out_lines = []
    line = 1
    i = 0
    n = len(text)

    def emit(ch, ln):
        out.append(ch)
        out_lines.append(ln)

    def emit_str(s, ln):
        for c in s:
            emit(c, ln)

    while i < n:
        ch = text[i]
        if ch == "#" and (
                python_strings or i == 0 or text[i - 1] in (" ", "\t", "\n")):
            while i < n and text[i] != "\n":
                emit(" ", line)
                i += 1
            continue
        if ch in ('"', "'"):
            # Python f-strings (`f"..."`, `rf"..."`, `fr"..."`, case-insensitive)
            # can execute arbitrary code inside `{...}`, so keep them verbatim.
            blank = False
            if python_strings and strip_strings:
                p = i
                while p > 0 and text[p - 1] in "rRuUbBfF" and i - p < 2:
                    p -= 1
                is_fstring = (
                    p < i and
                    (p == 0 or not (text[p - 1].isalnum() or text[p - 1] == "_"))
                    and text[p:i].lower() in ("f", "fr", "rf")
                )
                blank = not is_fstring
            if python_strings and text[i:i + 3] == ch * 3:
                quote = ch * 3
                emit_str(quote, line)
                i += 3
                while i < n:
                    if text[i] == "\\" and i + 1 < n:
                        escaped = text[i + 1]
                        if escaped == "\n":
                            if blank:
                                emit("\n", line)
                            else:
                                emit("\\", line)
                                emit("\n", line)
                            line += 1
                        else:
                            if blank:
                                emit(" ", line)
                                emit(" ", line)
                            else:
                                emit(text[i], line)
                                emit(escaped, line)
                        i += 2
                        continue
                    if text[i:i + 3] == quote:
                        emit_str(quote, line)
                        i += 3
                        break
                    c = text[i]
                    if c == "\n":
                        emit("\n", line)
                        line += 1
                    else:
                        emit(" " if blank else c, line)
                    i += 1
                continue
            emit(ch, line)
            i += 1
            escapes = python_strings or ch == '"'
            while i < n:
                c = text[i]
                if escapes and c == "\\" and i + 1 < n:
                    escaped = text[i + 1]
                    if escaped == "\n":
                        if blank:
                            emit("\n", line)
                        else:
                            emit("\\", line)
                            emit("\n", line)
                        line += 1
                    else:
                        if blank:
                            emit(" ", line)
                            emit(" ", line)
                        else:
                            emit(c, line)
                            emit(escaped, line)
                    i += 2
                    continue
                if c == ch:
                    emit(c, line)
                    i += 1
                    break
                if c == "\n":
                    emit("\n", line)
                    line += 1
                    i += 1
                    break
                emit(" " if blank else c, line)
                i += 1
            continue
        if ch == "\\" and _is_line_continuation(text, i):
            if python_strings:
                # Splice explicit Python line continuations (`\` [ws] `\r?\n`)
                # into a single space while tracking original line numbers so
                # `from mod import \` / `import \` across lines cannot bypass
                # single-line import regexes.
                emit(" ", line)
                i += 1
                while i < n and text[i] in (" ", "\t", "\r"):
                    i += 1
                if i < n and text[i] == "\n":
                    line += 1
                    i += 1
                continue
            emit(" ", line)
            i += 1
            continue
        if ch == "\n":
            emit("\n", line)
            line += 1
            i += 1
            continue
        emit(ch, line)
        i += 1
    return "".join(out), out_lines


def _strip_hash_comments(text, python_strings=True, strip_strings=False):
    """Replaces `# ...` comments (and, when `strip_strings` is set, non-f-string
    Python string literal interiors) with spaces."""
    return _strip_hash_comments_with_lines(
        text, python_strings=python_strings, strip_strings=strip_strings)[0]


def _strip_comments_with_lines(text, path, strip_strings=False):
    text = text.removeprefix("\ufeff")
    if path.endswith(C_COMMENT_SUFFIXES):
        return _strip_c_comments_with_lines(
            text, is_ts=path.endswith((".ts", ".tsx")),
            strip_strings=strip_strings)
    name = os.path.basename(path)
    python_strings = (path.endswith(PY_COMMENT_SUFFIXES) or
                      name in PY_COMMENT_NAMES)
    return _strip_hash_comments_with_lines(
        text, python_strings=python_strings, strip_strings=strip_strings)


def strip_comments(text, path, strip_strings=False):
    """Strips comments (and optionally non-executing string literals) from
    `text` according to `path`'s syntax while keeping exact line numbers."""
    return _strip_comments_with_lines(text, path, strip_strings=strip_strings)[0]


def _line_starts(text):
    """0-based starting character offsets for each 1-based line in `text`."""
    starts = [0]
    idx = text.find("\n")
    while idx != -1:
        starts.append(idx + 1)
        idx = text.find("\n", idx + 1)
    return starts
