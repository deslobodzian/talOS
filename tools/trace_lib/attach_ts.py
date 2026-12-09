"""TypeScript (`node:test` / Vitest) test-case tag attachment and skip analysis.

Depends only on `attach_cpp` for shared comment/string masking and bracket
helpers. Detects disabled suites/cases (`.skip`, `.todo`, `.skipIf`, `.runIf`,
`x`-prefixed, `{skip}`/`{todo}` options, literal `if` branches, short-circuit
`&&`/`||` guards, and callback `<ctx>.skip()` calls).
"""

import bisect
import re

from .attach_cpp import (
    C_COMMENT,
    _blocks_above,
    _mask_code,
    _match_paren,
    _reasons_above,
)

# A node:test or vitest case or suite, and the calls that disable every case
# inside them: `.skip`, `.todo`, `.skipIf(...)`, `.runIf(...)`, `x`-prefixed.
TS_TEST_HEAD = re.compile(
    r"^\s*(?:\(\s*)*(it|test|describe)(?:\.only)?\s*\(")
TS_SHORTCIRCUIT_HEAD = re.compile(
    r"^\s*[^;{}]*?(?:&&|\|\|)\s*(?:\(\s*)*(it|test|describe)(?:\.only)?\s*\(")
TS_DISABLED = re.compile(
    r"\b(?:x(?:describe|it|test)\s*\(|(?:describe|it|test|suite)\s*\.\s*"
    r"(skip|todo|skipIf|runIf)\b)")
TS_SKIP_KEY = re.compile(
    r"""(?:^|[{,])\s*(?:(['"])(skip|todo)\1|(skip|todo))\s*(?::\s*([^,}]*))?"""
    r"""(?=[,}]|$)""", re.S)
TS_IF = re.compile(r"\bif\s*\(")


def _split_arguments(masked, start, end):
    """(start, end) of each top-level comma-separated argument."""
    spans, depth, begin = [], 0, start
    for i in range(start, end):
        if masked[i] in "([{":
            depth += 1
        elif masked[i] in ")]}":
            depth -= 1
        elif masked[i] == "," and depth == 0:
            spans.append((begin, i))
            begin = i + 1
    if masked[begin:end].strip():
        spans.append((begin, end))
    return spans


def _ts_literal(code):
    """True or False for a literal JavaScript value's truth (`false`, `0`,
    `null`, `undefined`, an empty string; `true`, another integer, a
    non-empty string), parenthesized or not, else None."""
    code = code.strip()
    while code.startswith("(") and code.endswith(")"):
        code = code[1:-1].strip()
    if re.fullmatch(r"false|null|undefined|0+|''|\"\"|``", code):
        return False
    if re.fullmatch(r"true|0*[1-9][\d_]*|'[^'\\]+'|\"[^\"\\]+\"", code):
        return True
    return None


def _expression_end(masked, index, stops):
    """Index of the first of `stops` at bracket depth 0 from `index`, or of
    the bracket that closes an enclosing one."""
    depth = 0
    for k in range(index, len(masked)):
        if masked[k] in "([{":
            depth += 1
        elif masked[k] in ")]}":
            if depth == 0:
                return k
            depth -= 1
        elif depth == 0 and masked[k] in stops:
            return k
    return len(masked)


def _ts_options_reason(text, masked, open_index, close_index):
    """(why a case's own options disable it or cannot be read, why they
    leave it to run time whether it runs), each None when they do not."""
    arguments = _split_arguments(masked, open_index + 1, close_index)
    kinds, maybe = [], None
    for start, end in arguments[1:]:
        code = masked[start:end].strip()
        if code.startswith("{"):
            if re.search(r"(?:^|[{,])\s*\.\.\.", code):
                return ("its options spread an object the tool cannot read",
                        None)
            for key in TS_SKIP_KEY.finditer(text, start, end):
                name = key.group(2) or key.group(3)
                value = None  # `{skip}`: a variable's value
                if key.group(4) is not None:
                    value_end = _expression_end(masked, key.start(4), ",")
                    value = _ts_literal(text[key.start(4):value_end])
                if value is True:
                    return f"its options set `{name}`", None
                if value is None:
                    maybe = maybe or (f"its `{name}` option is decided at "
                                      f"run time")
            kinds.append("options")
        elif (code.startswith(("(", "async", "function")) or
              re.match(r"\w+\s*=>", code)):
            kinds.append("function")
        elif re.fullmatch(r"[\d_.eE+-]+", code):
            kinds.append("number")
        else:
            kinds.append("name")
    if len(kinds) >= 2 and "name" in kinds:
        return "its options are in a variable the tool cannot read", None
    return None, maybe


def _ts_branches(text, masked, starts):
    """(open, close, line, truth) of each branch of an `if` statement: its
    own (truth True when its condition holds) and its `else`'s; truth is
    None when the condition is no literal."""

    def statement(index):
        """(start, end) of the block or statement starting at `index`."""
        while index < len(masked) and masked[index].isspace():
            index += 1
        if index < len(masked) and masked[index] == "{":
            return index, _match_paren(masked, index)
        return index, _expression_end(masked, index, ";\n")

    branches = []
    for match in TS_IF.finditer(masked):
        open_paren = match.end() - 1
        close_paren = _match_paren(masked, open_paren)
        holds = _ts_literal(text[open_paren + 1:close_paren])
        line = bisect.bisect_right(starts, match.start())
        begin, end = statement(close_paren + 1)
        branches.append((begin, end, line, holds))
        orelse = re.match(r"\s*;?\s*else\b", masked[end + 1:])
        if orelse:
            begin, end = statement(end + 1 + orelse.end())
            branches.append((begin, end, line,
                             None if holds is None else not holds))
    return branches


def _ts_shortcircuit_reason(text, masked, call_start):
    """(why a short-circuit `&&`/`||` guard before `call_start` prevents the
    case from running, why it leaves it to run time), each None when no
    guard precedes the call or a literal guard lets it run."""
    j = call_start - 1
    while j >= 0 and (masked[j].isspace() or masked[j] == "("):
        j -= 1
    if j < 1 or masked[j - 1:j + 1] not in ("&&", "||"):
        return None, None
    op = masked[j - 1:j + 1]
    k = j - 2
    while k >= 0 and masked[k].isspace():
        k -= 1
    lhs_end = k + 1
    depth = 0
    while k >= 0:
        ch = masked[k]
        if ch in ")]}":
            depth += 1
        elif ch in "([{":
            if depth == 0:
                break
            depth -= 1
        elif depth == 0 and ch in ";,=":
            break
        elif depth == 0 and ch == "\n":
            prev = masked[:k].rstrip()
            if (masked[k + 1:lhs_end].strip() and
                    not prev.endswith(("&&", "||", "(", "[", "!", "?"))):
                break
        k -= 1
    lhs = text[k + 1:lhs_end].strip()
    holds = _ts_literal(lhs)
    if holds is None and op in lhs:
        # Chained `a && false` or `a || true` at top level.
        parts, buf, d, idx = [], [], 0, 0
        while idx < len(lhs):
            c = lhs[idx]
            if c in "([{":
                d += 1
            elif c in ")]}":
                d = max(0, d - 1)
            if d == 0 and lhs[idx:idx + 2] == op:
                parts.append("".join(buf))
                buf = []
                idx += 2
                continue
            buf.append(c)
            idx += 1
        parts.append("".join(buf))
        if op == "&&" and any(_ts_literal(p) is False for p in parts):
            holds = False
        elif op == "||" and any(_ts_literal(p) is True for p in parts):
            holds = True
    if op == "&&":
        if holds is False:
            return f"guarded by `{op}` whose condition is false", None
        if holds is None:
            return None, f"guarded by `{op}` decided at run time"
    else:
        if holds is True:
            return f"guarded by `{op}` whose condition is true", None
        if holds is None:
            return None, f"guarded by `{op}` decided at run time"
    return None, None


def _ts_skip_angle(masked, start, limit):
    """Index past a balanced `<...>` type argument list starting at `start`,
    or `start` if none closes before `limit`."""
    depth = 0
    i = start
    while i < limit:
        if masked[i:i + 2] == "=>":
            i += 2
            continue
        if masked[i] == "<":
            depth += 1
        elif masked[i] == ">":
            depth -= 1
            if depth == 0:
                return i + 1
        i += 1
    return start


def _ts_callback(masked, arg_start, arg_end):
    """`(first_param, body_start)` for an arrow or `function` callback in
    `masked[arg_start:arg_end]` (with optional TypeScript parameter and
    return-type annotations), else `None`."""
    i = arg_start
    while i < arg_end and masked[i].isspace():
        i += 1
    m_async = re.match(r"async\b\s*", masked[i:arg_end])
    if m_async:
        i += m_async.end()
    m_func = re.match(r"function\b\s*", masked[i:arg_end])
    if m_func:
        i += m_func.end()
        # Optional function name and type parameters before `(`.
        m_name = re.match(r"[A-Za-z_$][\w$]*\s*", masked[i:arg_end])
        if m_name:
            i += m_name.end()
        if i < arg_end and masked[i] == "<":
            i = _ts_skip_angle(masked, i, arg_end)
            while i < arg_end and masked[i].isspace():
                i += 1
        if i >= arg_end or masked[i] != "(":
            return None
        m_param = re.match(r"\(\s*([A-Za-z_$][\w$]*)", masked[i:arg_end])
        if not m_param:
            return None
        param = m_param.group(1)
        pos = _match_paren(masked, i) + 1
        while pos < arg_end and masked[pos].isspace():
            pos += 1
        if pos < arg_end and masked[pos] == ":":
            pos += 1
            depth, angle = 0, 0
            while pos < arg_end:
                if masked[pos:pos + 2] == "=>":
                    pos += 2
                    continue
                ch = masked[pos]
                if ch in "([":
                    depth += 1
                elif ch in ")]":
                    depth = max(0, depth - 1)
                elif ch == "<":
                    angle += 1
                elif ch == ">":
                    angle = max(0, angle - 1)
                elif ch == "{" and depth == 0 and angle == 0:
                    close_b = _match_paren(masked, pos)
                    after = close_b + 1
                    while after < arg_end and masked[after].isspace():
                        after += 1
                    if after < arg_end and masked[after] in "{|&":
                        pos = close_b + 1
                        continue
                    return param, pos
                pos += 1
            return None
        if pos < arg_end and masked[pos] == "{":
            return param, pos
        return None
    # Bare-identifier arrow: `t => ...`
    m_bare = re.match(r"([A-Za-z_$][\w$]*)\s*=>\s*", masked[i:arg_end])
    if m_bare:
        return m_bare.group(1), i + m_bare.end()
    # Parenthesized arrow (optional generic type params and return type).
    if i < arg_end and masked[i] == "<":
        i = _ts_skip_angle(masked, i, arg_end)
        while i < arg_end and masked[i].isspace():
            i += 1
    if i >= arg_end or masked[i] != "(":
        return None
    m_param = re.match(r"\(\s*([A-Za-z_$][\w$]*)", masked[i:arg_end])
    if not m_param:
        return None
    param = m_param.group(1)
    pos = _match_paren(masked, i) + 1
    while pos < arg_end and masked[pos].isspace():
        pos += 1
    if pos < arg_end and masked[pos] == ":":
        pos += 1
        depth, angle = 0, 0
        while pos < arg_end:
            if masked[pos:pos + 2] == "=>" and depth == 0 and angle == 0:
                pos += 2
                while pos < arg_end and masked[pos].isspace():
                    pos += 1
                return param, pos
            if masked[pos:pos + 2] == "=>":
                pos += 2
                continue
            ch = masked[pos]
            if ch in "([{":
                depth += 1
            elif ch in ")]}":
                depth = max(0, depth - 1)
            elif ch == "<":
                angle += 1
            elif ch == ">":
                angle = max(0, angle - 1)
            pos += 1
        return None
    if masked[pos:pos + 2] == "=>":
        pos += 2
        while pos < arg_end and masked[pos].isspace():
            pos += 1
        return param, pos
    return None


def _ts_preceded_by_control(before, up_to):
    """True when the code ending at `up_to` in `before` is the head of a
    control statement (`if`, `for`, `while`, `else`, `do`) or a conditional
    operator (`&&`, `||`, `?`, `:`)."""
    s = before[:up_to].rstrip()
    if not s:
        return False
    if s.endswith(("&&", "||", "?", ":")):
        return True
    if re.search(r"\b(?:else|do)\s*$", s):
        return True
    if s.endswith(")"):
        depth = 0
        for idx in range(len(s) - 1, -1, -1):
            if s[idx] == ")":
                depth += 1
            elif s[idx] == "(":
                depth -= 1
                if depth == 0:
                    head = s[:idx].rstrip()
                    if re.search(r"\b(?:if|for|while)\s*$", head):
                        return True
                    break
    return False


def _ts_body_skip(masked, starts, open_index, close_index):
    """(why a node:test callback's `<ctx>.skip()` always skips, why it may
    skip at run time), each None when none appears."""
    arguments = _split_arguments(masked, open_index + 1, close_index)
    if len(arguments) < 2:
        return None, None
    arg_start, arg_end = arguments[-1]
    cb = _ts_callback(masked, arg_start, arg_end)
    if not cb:
        return None, None
    param, body_start = cb
    skip_pat = re.compile(rf"\b{re.escape(param)}\s*\.\s*skip\s*\(")
    if body_start < arg_end and masked[body_start] == "{":
        body_end = _match_paren(masked, body_start)
        maybe = None
        for m in skip_pat.finditer(masked, body_start + 1, body_end):
            # Ignore property access like `other.t.skip(`.
            pre_idx = m.start() - 1
            while pre_idx > body_start and masked[pre_idx].isspace():
                pre_idx -= 1
            if pre_idx > body_start and masked[pre_idx] == ".":
                continue
            line = bisect.bisect_right(starts, m.start())
            before = masked[body_start + 1:m.start()]
            if (before.count("{") == before.count("}") and
                    before.count("(") == before.count(")")):
                stmt_start = max(before.rfind(c) for c in ";{}") + 1
                stmt = before[stmt_start:]
                kw = re.search(
                    r"(?:^|\s)(?:return\s+await|return|await)\s*$", stmt)
                if kw:
                    prefix_end = (stmt_start + kw.start() +
                                  (1 if kw.group(0)[0].isspace() else 0))
                else:
                    prefix_end = len(before)
                prefix = before[stmt_start:prefix_end]
                uncond = (
                    (not prefix.strip())
                    or (prefix.rstrip(" \t\r").endswith("\n")
                        and not _ts_preceded_by_control(before, prefix_end)))
                if uncond:
                    return (f"its body skips unconditionally: {param}.skip() "
                            f"on line {line}", None)
            maybe = maybe or f"{param}.skip() on line {line} is conditional"
        return None, maybe
    # Expression-bodied arrow: `(t) => t.skip(...)`
    maybe = None
    for m in skip_pat.finditer(masked, body_start, arg_end):
        pre_idx = m.start() - 1
        while pre_idx >= body_start and masked[pre_idx].isspace():
            pre_idx -= 1
        if pre_idx >= body_start and masked[pre_idx] == ".":
            continue
        line = bisect.bisect_right(starts, m.start())
        prefix = masked[body_start:m.start()].strip()
        if prefix in ("", "void", "await"):
            return (f"its body skips unconditionally: {param}.skip() on "
                    f"line {line}", None)
        maybe = maybe or f"{param}.skip() on line {line} is conditional"
    return None, maybe


def _ts_attachment(text, lines):
    masked = _mask_code(text, cpp=False)
    starts, offset = [], 0
    for line in text.splitlines(keepends=True):
        starts.append(offset)
        offset += len(line)
    # (open, close, line, why) of every call whose cases never run.
    disabled = []
    for match in TS_DISABLED.finditer(masked):
        open_index = (match.end() - 1 if masked[match.end() - 1] == "("
                      else masked.find("(", match.end()))
        if open_index < 0:
            continue
        if match.group(1) in ("skipIf", "runIf"):
            open_index = masked.find("(", _match_paren(masked, open_index))
            if open_index < 0:
                continue
        line = bisect.bisect_right(starts, match.start())
        disabled.append((open_index, _match_paren(masked, open_index), line,
                         f"inside the disabled call on line {line}"))
    # (open, close, line, why) of every span whose cases run only on a
    # condition decided at run time.
    conditional = []
    for begin, end, line, holds in _ts_branches(text, masked, starts):
        if holds is False:
            disabled.append((begin, end, line, f"inside a branch of the `if` "
                             f"on line {line} that never runs"))
        elif holds is None:
            conditional.append((begin, end, line, f"inside a branch of the "
                                f"`if` on line {line}"))
    heads, dead, maybe = set(), {}, {}
    for number, line in enumerate(masked.splitlines(), 1):
        head = TS_TEST_HEAD.match(line) or TS_SHORTCIRCUIT_HEAD.match(line)
        if not head:
            continue
        kind = head.group(1)
        call_start = starts[number - 1] + head.start(1)
        open_index = starts[number - 1] + head.end() - 1
        close_index = _match_paren(masked, open_index)
        why = next((reason for begin, end, _, reason in disabled
                    if begin < open_index <= end), None)
        sc_why, sc_may = ((None, None) if why else
                          _ts_shortcircuit_reason(text, masked, call_start))
        why = why or sc_why
        opt_why, opt_may = ((None, None) if why else
                            _ts_options_reason(text, masked, open_index,
                                               close_index))
        why = why or opt_why
        body_why, body_may = (
            (None, None) if (why or kind == "describe") else
            _ts_body_skip(masked, starts, open_index, close_index))
        why = why or body_why
        may = (sc_may or opt_may or body_may or
               next((reason for begin, end, _, reason in conditional
                     if begin < open_index <= end), None))
        if why:
            dead[number] = why
            disabled.append((open_index, close_index, number,
                             f"inside the disabled case on line {number}"))
        else:
            heads.add(number)
            if may:
                maybe[number] = may
                conditional.append((open_index, close_index, number,
                                    f"inside the case on line {number}, "
                                    f"which may skip"))
    return (_blocks_above(lines, heads, C_COMMENT),
            _reasons_above(lines, dead, C_COMMENT),
            _reasons_above(lines, maybe, C_COMMENT))
