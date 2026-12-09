"""C++ lexical stripping, multi-host preprocessing, and brace-aware unit parsing.

Parses stripped C++ files on each build host (`HOSTS`: Linux, macOS) using
`tools/trace_lib/attach_cpp` preprocessor literal rules, splitting each file
into certain (`CODE`) and guarded (`CODE | GUARDED`) projections and structured
declarations, definitions, class hierarchies, `SetUp` hooks, and quoted
`#include`s.
"""

import re

if __package__ and "." in __package__:
    from ..trace_lib import attach_cpp as _trace_cpp
else:
    from trace_lib import attach_cpp as _trace_cpp

CC_CALL_NAME = re.compile(r"\b([A-Za-z_]\w*)\s*\(")
# A named lambda bound inside a scope or body.
CC_NAMED_LAMBDA = re.compile(
    r"\b([A-Za-z_]\w*)\s*=\s*\[[^\]]*\]\s*"
    r"(?:\((?:[^(){};]|\([^(){};]*\))*\))?[^{;=]*\{")
CC_KEYWORDS = frozenset({"if", "for", "while", "switch", "catch", "return",
                         "sizeof", "alignof", "decltype", "noexcept",
                         "requires", "static_assert", "TEST", "TEST_F",
                         "TEST_P"})
# A statement that runs only under a condition starts with one of these.
CC_CONDITIONAL = re.compile(r"^(?:if|else|for|while|switch|case|default|do)"
                            r"\b")
# ... unless the condition is a literal truth.
CC_ALWAYS = re.compile(r"^if\s*(?:constexpr\s*)?\(\s*(?:true|1)\s*\)\s*$")
# The hosts a talOS build runs on (ARCHITECTURE.md: a Linux or macOS host),
# each with the platform macro that selects it. The lint decides a
# preprocessor condition on a host only when it is a literal or a test of
# one of these macros (`#ifdef __linux__`, `#if !defined(__APPLE__)`).
HOSTS = {"Linux": "__linux__", "macOS": "__APPLE__"}
CC_DEFINED = re.compile(r"(!?)\s*defined\s*(?:\(\s*(\w+)\s*\)|\s+(\w+))")
CC_INCLUDE = re.compile(r'^[ \t]*#[ \t]*include[ \t]*"([^"\n]+)"')
# A line's state on a host (_host_lines).
CODE, GUARDED, DEAD = "code", "guarded", "dead"

_BRACES = re.compile(r"[{}]")
_PUNCT = re.compile(r"[(){};]")


def _cpp_calls(body):
    """Yields `(pos, name)` for each unqualified or `this->` call in `body`,
    skipping member calls whose preceding non-whitespace token is `.`, `->`,
    `.*`, or `->*` (except `this->`, including with spaces or newlines)."""
    for m in CC_CALL_NAME.finditer(body):
        pos = m.start()
        i = pos - 1
        while i >= 0 and body[i].isspace():
            i -= 1
        if i >= 0 and body[i] == ".":
            continue
        if i >= 1 and body[i - 1:i + 1] == "->":
            j = i - 2
            while j >= 0 and body[j].isspace():
                j -= 1
            if (j >= 3 and body[j - 3:j + 1] == "this" and
                    (j == 3 or not (body[j - 4].isalnum() or
                                    body[j - 4] == "_"))):
                yield j - 3, m.group(1)
            continue
        if i >= 1 and body[i] == "*" and (
                body[i - 1] == "." or
                (i >= 2 and body[i - 2:i] == "->")):
            continue
        yield pos, m.group(1)


def _strip_cpp_comments_and_strings(text):
    """Strips C++ comments and string/char literal bodies (including raw
    strings) while preserving newlines so commented-out or quoted TEST(...)
    macros never count as real tests."""
    out = []
    i = 0
    n = len(text)
    while i < n:
        ch = text[i]
        nxt = text[i + 1] if i + 1 < n else ""
        if ch == "/" and nxt == "/":
            while i < n and text[i] != "\n":
                out.append(" ")
                i += 1
            continue
        if ch == "/" and nxt == "*":
            out.append("  ")
            i += 2
            while i < n:
                if text[i] == "*" and i + 1 < n and text[i + 1] == "/":
                    out.append("  ")
                    i += 2
                    break
                out.append("\n" if text[i] == "\n" else " ")
                i += 1
            continue
        if ch == "_" or ch.isalpha():
            j = i + 1
            while j < n and (text[j].isalnum() or text[j] == "_"):
                j += 1
            ident = text[i:j]
            if (ident in ("R", "u8R", "uR", "UR", "LR") and
                    j < n and text[j] == '"'):
                paren = text.find("(", j + 1)
                if paren != -1 and paren - (j + 1) <= 16:
                    delim = text[j + 1:paren]
                    if not any(c in delim for c in " \t\v\f\r\n\\()"):
                        end_marker = ")" + delim + '"'
                        end = text.find(end_marker, paren + 1)
                        if end != -1:
                            end_idx = end + len(end_marker)
                            out.append('"')
                            for c in text[i + 1:end_idx - 1]:
                                out.append("\n" if c == "\n" else " ")
                            out.append('"')
                            i = end_idx
                            continue
            out.append(ident)
            i = j
            continue
        if ch.isdigit() and (
                i == 0 or not (text[i - 1].isalnum() or text[i - 1] == "_")):
            out.append(ch)
            i += 1
            while i < n:
                c = text[i]
                c_next = text[i + 1] if i + 1 < n else ""
                if c == "'" and (c_next.isalnum() or c_next == "_"):
                    out.append(c)
                    out.append(c_next)
                    i += 2
                    continue
                if c in ("e", "E", "p", "P") and c_next in ("+", "-"):
                    out.append(c)
                    out.append(c_next)
                    i += 2
                    continue
                if c.isalnum() or c in ("_", "."):
                    out.append(c)
                    i += 1
                    continue
                break
            continue
        if ch in ('"', "'"):
            out.append(ch)
            i += 1
            while i < n:
                c = text[i]
                i += 1
                if c == "\\" and i < n:
                    escaped = text[i]
                    i += 1
                    out.append("\n" if escaped == "\n" else "  ")
                    continue
                if c == ch or c == "\n":
                    out.append(c)
                    break
                out.append(" ")
            continue
        out.append(ch)
        i += 1
    return "".join(out)


def _host_condition(kind, condition, host):
    """True or False when the directive `kind` (`if`, `ifdef`, `elif`, ...)
    on `condition` is decided on `host`: a literal (trace's `_cc_literal`)
    or a test of a platform macro of HOSTS; else None."""
    condition = condition.strip()
    while condition.startswith("(") and condition.endswith(")"):
        condition = condition[1:-1].strip()
    if kind in ("ifdef", "ifndef", "elifdef", "elifndef"):
        if condition not in HOSTS.values():
            return None
        return (condition == HOSTS[host]) == kind.endswith("ifdef")
    literal = _trace_cpp._cc_literal(condition)
    if literal is not None:
        return literal
    test = CC_DEFINED.fullmatch(condition)
    macro = test and (test.group(2) or test.group(3))
    if macro not in HOSTS.values():
        return None
    return (macro == HOSTS[host]) != bool(test.group(1))


def _host_lines(lines, host):
    """The state of each of `lines` (comments and strings stripped) when
    compiled on `host`: CODE, compiled; DEAD, not compiled (a conditional
    directive, or in a branch ruled out there); GUARDED, in a branch whose
    condition the lint cannot decide there (`#ifdef TALOS_X`, an `#else`
    after one), compiled or not by the build. Each open conditional holds
    [this branch's value, an earlier branch was taken, an earlier branch's
    value was undecided]."""
    states, stack, continued = [], [], False
    for line in lines:
        if continued:  # a directive's backslash-continued condition
            continued = line.rstrip().endswith("\\")
            states.append(DEAD)
            continue
        directive = _trace_cpp.CC_DIRECTIVE.match(line)
        if not directive:
            branches = [group[0] for group in stack]
            states.append(DEAD if False in branches else
                          GUARDED if None in branches else CODE)
            continue
        kind, condition = directive.groups()
        continued = line.rstrip().endswith("\\")
        value = None if continued else _host_condition(kind, condition, host)
        if kind in ("if", "ifdef", "ifndef"):
            stack.append([value, False, False])
        elif stack and kind != "endif":  # #elif..., #else
            branch, taken, unsure = stack[-1]
            taken, unsure = taken or branch is True, unsure or branch is None
            value = True if kind == "else" else value
            stack[-1] = [False if taken else
                         value if not unsure or value is False else None,
                         taken, unsure]
        elif stack:
            stack.pop()
        states.append(DEAD)
    return states


def _project(text, states, keep):
    """`text` with each line whose state is not in `keep` blanked to
    spaces, so offsets and line numbers stay those of `text`."""
    return "\n".join(line if state in keep else " " * len(line)
                     for line, state in zip(text.split("\n"), states))


def _block_end(text, start):
    """The index just past the `}` closing the `{` at `start - 1`."""
    depth = 1
    for m in _BRACES.finditer(text, start):
        depth += 1 if m.group() == "{" else -1
        if depth == 0:
            return m.end()
    return len(text)


def _unconditional(body, position):
    """Whether the statement at `position` of a function `body` (the text
    inside its braces) runs whenever the body runs: neither it nor a block
    enclosing it is the branch of an if, loop or switch, a lambda's body or
    a call's argument (`if (true)` counts as no condition)."""
    def plain(prefix):
        prefix = prefix.strip()
        return not CC_CONDITIONAL.match(prefix) or bool(
            CC_ALWAYS.match(prefix))

    statement, parens, blocks = 0, 0, []
    for m in _PUNCT.finditer(body, 0, position):
        ch = m.group()
        i = m.start()
        if ch == "(":
            parens += 1
        elif ch == ")":
            parens -= 1
        elif ch == "{":
            # A bare block, `try` or `if (true)` always runs; any other
            # (a branch, a loop, a lambda, an initializer) may not.
            prefix = body[statement:i].strip()
            blocks.append(parens == 0 and (
                prefix in ("", "try") or bool(CC_ALWAYS.match(prefix))))
            statement = i + 1
        elif ch == "}":
            if blocks:
                blocks.pop()
            statement = i + 1
        elif parens == 0:
            statement = i + 1
    return parens == 0 and all(blocks) and plain(body[statement:position])


def _first_unconditional(body, pattern):
    """The position of the first match of `pattern` in `body` that runs
    whenever the body runs, or None."""
    return next((m.start() for m in pattern.finditer(body)
                 if _unconditional(body, m.start())), None)


def _blank_preprocessor(text):
    """Blanks `#...` preprocessor directive lines (including backslash
    continuations) while keeping newlines, so directives never merge into
    the next C++ declaration."""
    out = []
    continued = False
    for line in text.split("\n"):
        if continued or line.lstrip().startswith("#"):
            continued = line.rstrip().endswith("\\")
            out.append(" " * len(line))
        else:
            out.append(line)
    return "\n".join(out)


def _strip_leading_template(header):
    """Strips a leading `template <...>` clause from a C++ declaration or
    definition header."""
    s = header.lstrip()
    while s.startswith("template"):
        rest = s[len("template"):]
        if rest and (rest[0].isalnum() or rest[0] == "_"):
            break
        rest = rest.lstrip()
        if not rest.startswith("<"):
            break
        depth, i = 1, 1
        while i < len(rest) and depth:
            if rest[i] == "<":
                depth += 1
            elif rest[i] == ">":
                depth -= 1
            i += 1
        s = rest[i:].lstrip()
    return s


def _strip_leading_attributes(header):
    """Strips leading C++11 `[[...]]` attributes."""
    s = header.lstrip()
    while s.startswith("[["):
        end = s.find("]]", 2)
        if end == -1:
            break
        s = s[end + 2:].lstrip()
    return s


def _find_matching(text, open_pos, open_ch, close_ch):
    """Index just past the matching `close_ch` for `open_ch` at `open_pos`."""
    depth = 1
    i = open_pos + 1
    n = len(text)
    while i < n and depth:
        ch = text[i]
        if ch == open_ch:
            depth += 1
        elif ch == close_ch:
            depth -= 1
        i += 1
    return i


def _parse_func_sig(header, require_return_type=False):
    """Parses `(qual, name)` from a C++ function header (before `{` or `;`),
    or None if `header` is not a function signature."""
    s = _strip_leading_attributes(_strip_leading_template(header))
    if not s:
        return None
    # Reject variable/alias/control statements; `operator` handled separately.
    if re.match(r"^(?:using|typedef|friend|namespace|return|static_assert|"
                r"if|for|while|switch|catch|else|do|enum|union)\b", s):
        return None
    # Locate the function name and parameter list `(...)` outside template
    # args and before any `=` or `:` initializer list.
    depth_angle = 0
    i, n = 0, len(s)
    paren_pos = None
    while i < n:
        ch = s[i]
        if ch == "<":
            depth_angle += 1
        elif ch == ">" and depth_angle > 0:
            depth_angle -= 1
        elif ch == "=" and depth_angle == 0:
            return None  # variable initializer before `(`
        elif ch == "(" and depth_angle == 0:
            prefix = s[:i].rstrip()
            m = re.search(r"((?:[A-Za-z_]\w*(?:<[^<>]*>)?\s*::\s*)*)"
                          r"(~?[A-Za-z_]\w*)$", prefix)
            if m and m.group(2) not in CC_KEYWORDS:
                paren_pos = i
                qual_raw, name = m.group(1), m.group(2)
                before_name = prefix[:m.start()].strip()
                break
            # Skip parenthesized specifier like `alignas(...)` or `decltype(...)`.
            close = _find_matching(s, i, "(", ")")
            i = close
            continue
        i += 1
    if paren_pos is None or name.startswith("~"):
        return None
    if require_return_type and not before_name:
        return None
    close = _find_matching(s, paren_pos, "(", ")")
    tail = s[close:].strip()
    if tail and not re.match(
            r"^(?:(?:const|volatile|override|final|&|&&|"
            r"noexcept(?:\s*\([^)]*\))?|requires\b[^:{;]*|"
            r"->\s*[^:{;=]+)\s*)*"
            r"(?::[\s\S]*|=\s*(?:0|default|delete))?$", tail):
        return None
    qual = None
    if qual_raw:
        # Take the innermost non-empty qualifier segment before `::`.
        segs = [seg.strip() for seg in qual_raw.split("::") if seg.strip()]
        if segs:
            last = re.sub(r"<[^>]*>", "", segs[-1]).strip()
            if last:
                qual = last
    return qual, name


def _cpp_parse(text):
    """Brace-aware parse of stripped C++ `text` into free function
    definitions, free function declarations, class/struct hierarchies and
    member definitions/declarations, out-of-line qualified definitions, and
    namespace names."""
    cleaned = _blank_preprocessor(text)
    result = {
        "free": {},
        "free_decls": set(),
        "methods": {},
        "method_decls": {},
        "out_of_line": [],
        "bases": {},
        "classes": set(),
        "namespaces": set(),
        "set_ups": {},
    }

    def walk(segment, scope_kind, class_name):
        i, n = 0, len(segment)
        stmt_start = 0
        parens = 0
        while i < n:
            ch = segment[i]
            if ch == "(":
                parens += 1
                i += 1
                continue
            if ch == ")":
                parens = max(0, parens - 1)
                i += 1
                continue
            if parens > 0:
                i += 1
                continue
            if ch == ":" and scope_kind == "class":
                # Reset statement start after `public:` / `protected:` / `private:`.
                if (i + 1 >= n or segment[i + 1] != ":") and (
                        i == 0 or segment[i - 1] != ":"):
                    if segment[stmt_start:i].strip() in (
                            "public", "protected", "private"):
                        stmt_start = i + 1
                        i += 1
                        continue
            if ch == ";":
                stmt = segment[stmt_start:i].strip()
                stmt_start = i + 1
                i += 1
                if not stmt:
                    continue
                s = _strip_leading_attributes(_strip_leading_template(stmt))
                fwd = re.match(r"^(?:class|struct)\s+(\w+)\s*$", s)
                if fwd:
                    result["classes"].add(fwd.group(1))
                    continue
                sig = _parse_func_sig(stmt, require_return_type=True)
                if sig is not None:
                    qual, name = sig
                    if scope_kind == "class":
                        result["method_decls"].setdefault(
                            class_name, set()).add(name)
                    elif not qual:
                        result["free_decls"].add(name)
                continue
            if ch == "{":
                header = segment[stmt_start:i].strip()
                close = _find_matching(segment, i, "{", "}")
                body = segment[i + 1:close - 1]
                stmt_start = close
                i = close
                s = _strip_leading_attributes(_strip_leading_template(header))
                ns = re.match(r"^(?:inline\s+)?namespace\b([^;{}]*)$", s)
                if ns:
                    for seg in re.findall(r"\b([A-Za-z_]\w*)\b", ns.group(1)):
                        if seg != "inline":
                            result["namespaces"].add(seg)
                    walk(body, "namespace", None)
                    continue
                if re.match(r'^extern\s+"[^"]*"\s*$', s):
                    walk(body, "namespace", None)
                    continue
                cls = re.match(
                    r"^(?:class|struct)\s+(?:alignas\s*\([^)]*\)\s*)*"
                    r"(\w+)\s*(?:final\s*)?(?::\s*([\s\S]*))?$", s)
                if cls:
                    cname = cls.group(1)
                    bases = re.findall(
                        r"(\w+)\s*(?:<[^>]*>)?\s*(?:,|$)",
                        cls.group(2) or "")
                    result["classes"].add(cname)
                    result["bases"].setdefault(cname, []).extend(bases)
                    walk(body, "class", cname)
                    continue
                if re.match(r"^(?:enum(?:\s+(?:class|struct))?|union)\b", s):
                    continue
                if re.match(r"^TEST(?:_F|_P)?\s*\(", s):
                    continue
                lam = CC_NAMED_LAMBDA.search(header + "{")
                if lam:
                    lname = lam.group(1)
                    if lname not in CC_KEYWORDS:
                        if scope_kind == "class":
                            result["methods"].setdefault(
                                class_name, {}).setdefault(
                                    lname, []).append(body)
                        else:
                            result["free"].setdefault(lname, []).append(body)
                    continue
                sig = _parse_func_sig(header, require_return_type=False)
                if sig is not None:
                    qual, name = sig
                    if scope_kind == "class":
                        result["methods"].setdefault(
                            class_name, {}).setdefault(name, []).append(body)
                        if name in ("SetUp", "SetUpTestSuite",
                                    "SetUpTestCase"):
                            result["set_ups"].setdefault(
                                class_name, []).append(body)
                    elif qual:
                        result["out_of_line"].append((qual, name, body))
                    else:
                        result["free"].setdefault(name, []).append(body)
                continue
            i += 1

    walk(cleaned, "namespace", None)
    return result


def _cpp_file(raw, host):
    """What the analysis reads of one C++ file compiled on `host`, its
    comments and strings stripped: the lines compiled there (`sure`), and
    those with the guarded ones (`maybe`), the parsed declarations and
    definitions of each, and its quoted `#include`s outside dead lines, each
    with its line's state."""
    stripped = _strip_cpp_comments_and_strings(raw)
    states = _host_lines(stripped.split("\n"), host)
    unit = {"includes": []}
    for raw_line, line, state in zip(raw.split("\n"), stripped.split("\n"),
                                     states):
        include = CC_INCLUDE.match(raw_line)
        # The stripped line keeps the directive unless it is commented.
        if include and state != DEAD and "include" in line:
            unit["includes"].append((include.group(1), state))
    unit["sure"] = _project(stripped, states, (CODE,))
    unit["maybe"] = _project(stripped, states, (CODE, GUARDED))
    unit["sure_parsed"] = _cpp_parse(unit["sure"])
    unit["maybe_parsed"] = (
        unit["sure_parsed"] if unit["maybe"] == unit["sure"]
        else _cpp_parse(unit["maybe"]))
    return unit


def _merge_cpp_parsed(a, b):
    """Combines two `_cpp_parse` dicts (a header and its paired `.cc`) into
    one logical unit so definitions in the implementation resolve
    declarations in the header."""
    merged = {
        "free": {k: list(v) for k, v in a["free"].items()},
        "free_decls": set(a["free_decls"]) | set(b["free_decls"]),
        "methods": {c: {m: list(bs) for m, bs in ms.items()}
                    for c, ms in a["methods"].items()},
        "method_decls": {c: set(ds) for c, ds in a["method_decls"].items()},
        "out_of_line": list(a["out_of_line"]) + list(b["out_of_line"]),
        "bases": {c: list(ps) for c, ps in a["bases"].items()},
        "classes": set(a["classes"]) | set(b["classes"]),
        "namespaces": set(a["namespaces"]) | set(b["namespaces"]),
        "set_ups": {c: list(bs) for c, bs in a["set_ups"].items()},
    }
    for k, v in b["free"].items():
        merged["free"].setdefault(k, []).extend(v)
    for c, ms in b["methods"].items():
        dst = merged["methods"].setdefault(c, {})
        for m, bs in ms.items():
            dst.setdefault(m, []).extend(bs)
    for c, ds in b["method_decls"].items():
        merged["method_decls"].setdefault(c, set()).update(ds)
    for c, ps in b["bases"].items():
        merged["bases"].setdefault(c, []).extend(ps)
    for c, bs in b["set_ups"].items():
        merged["set_ups"].setdefault(c, []).extend(bs)
    return merged
