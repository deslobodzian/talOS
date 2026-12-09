"""Shared comment/string masking helpers and C++ (GoogleTest) tag attachment.

Leaf module of `tools/trace_lib` (standard library only): provides shared
comment-block/masking/bracket helpers used across language analyzers, plus
C++ preprocessor literal evaluation, `GTEST_SKIP` detection, fixture `SetUp`
inheritance propagation, and `_cc_attachment`.
"""

import bisect
import re

# A gtest case: `TEST`, `TEST_F`, `TEST_P`, `TYPED_TEST`, `TYPED_TEST_P`,
# its suite and name (the head may wrap), or a fixture class.
CC_TEST_HEAD = re.compile(
    r"^\s*(TEST|TEST_F|TEST_P|TYPED_TEST|TYPED_TEST_P)\s*\(\s*(\w+)\s*,"
    r"\s*(\w+)\s*\)")
CC_TEST_START = re.compile(
    r"^\s*(?:TEST|TEST_F|TEST_P|TYPED_TEST|TYPED_TEST_P)\s*\(")
CC_FIXTURE_HEAD = re.compile(
    r"^\s*(?:class|struct)\s+(\w+)\s*(?:final\s*)?:\s*(?:public\s+)?"
    r"(?:::)?testing::(?:Test|TestWithParam)\b")
CC_CLASS_DEF = re.compile(
    r"\b(?:class|struct)\s+(?:alignas\s*\([^)]*\)\s*)*(\w+)\s*"
    r"(?:final\s*)?(?::\s*([^{;]*))?\{")
CC_SETUP_DEF = re.compile(
    r"\bvoid\s+(SetUp(?:TestSuite|TestCase)?)\s*\(\s*(?:void\s*)?\)[^{;]*\{")
CC_OUT_OF_LINE_SETUP = re.compile(
    r"\bvoid\s+(\w+)\s*::\s*(SetUp(?:TestSuite|TestCase)?)\s*\(\s*"
    r"(?:void\s*)?\)[^{;]*\{")
CC_DIRECTIVE = re.compile(
    r"^\s*#\s*(ifdef|ifndef|if|elifdef|elifndef|elif|else|endif)\b(.*)")
CC_RAW_STRING = re.compile(r'(?:u8|[uUL])?R"([^()\\\s"]{0,16})\(')
CC_SKIP = re.compile(r"\bGTEST_SKIP\b")
C_COMMENT = re.compile(r"^\s*//")
PY_COMMENT = re.compile(r"^\s*#")
# What str.splitlines() breaks on; masking keeps them so line numbers hold.
LINE_BREAKS = frozenset("\n\r\v\f\x1c\x1d\x1e\x85\u2028\u2029")


def _blocks_above(lines, heads, comment):
    """Lines of the comment block directly above each line in `heads`."""
    attached = set()
    for head in heads:
        number = head - 1
        while number >= 1 and comment.match(lines[number - 1]):
            attached.add(number)
            number -= 1
    return attached


def _reasons_above(lines, dead, comment):
    """{line: why} for the comment block above each `{head line: why}`."""
    reasons = {}
    for head, why in dead.items():
        for number in _blocks_above(lines, {head}, comment):
            reasons.setdefault(number, why)
    return reasons


def _mask_code(text, cpp):
    """`text` with every comment, string and character literal (C++ raw
    strings, TypeScript template literals) blanked to spaces; line breaks
    stay, so offsets and line numbers are those of `text`."""
    out = list(text)
    n = len(text)

    def blank(start, end):
        for k in range(start, min(end, n)):
            if out[k] not in LINE_BREAKS:
                out[k] = " "

    i = 0
    while i < n:
        c = text[i]
        if text.startswith("//", i):
            end = text.find("\n", i)
            end = n if end < 0 else end
            blank(i, end)
            i = end
            continue
        if text.startswith("/*", i):
            end = text.find("*/", i + 2)
            end = n if end < 0 else end + 2
            blank(i, end)
            i = end
            continue
        if cpp and (i == 0 or not (text[i - 1].isalnum() or
                                   text[i - 1] == "_")):
            raw = CC_RAW_STRING.match(text, i)
            if raw:
                close = ")" + raw.group(1) + '"'
                end = text.find(close, raw.end())
                end = n if end < 0 else end + len(close)
                blank(i, end)
                i = end
                continue
        if c in "\"'" or (c == "`" and not cpp):
            if cpp and c == "'":
                # A digit separator (1'000) is no character literal.
                k = i - 1
                while k >= 0 and (text[k].isalnum() or text[k] in "_'"):
                    k -= 1
                if text[k + 1:i][:1].isdigit():
                    i += 1
                    continue
            j = i + 1
            while j < n:
                if text[j] == "\\":
                    j += 2
                    continue
                if text[j] == c:
                    j += 1
                    break
                if text[j] == "\n" and c != "`":
                    break
                j += 1
            blank(i, j)
            i = j
            continue
        i += 1
    return "".join(out)


def _match_paren(masked, open_index):
    """Index of the bracket closing the one at `open_index`, or len."""
    depth = 0
    for i in range(open_index, len(masked)):
        if masked[i] in "([{":
            depth += 1
        elif masked[i] in ")]}":
            depth -= 1
            if depth == 0:
                return i
    return len(masked)


def _cc_literal(condition):
    """True or False for an `#if` condition that is a literal (`0`, `1`,
    `false`, `true`, parenthesized), else None."""
    condition = condition.strip()
    while condition.startswith("(") and condition.endswith(")"):
        condition = condition[1:-1].strip()
    if re.fullmatch(r"(?:0+|0[xX]0+|false)[uUlL]*", condition):
        return False
    if re.fullmatch(r"(?:[1-9]\d*|0[xX][0-9a-fA-F]*[1-9a-fA-F][0-9a-fA-F]*|"
                    r"true)[uUlL]*", condition):
        return True
    return None


def _cc_dead_lines(masked_lines):
    """Line numbers in a preprocessor branch a literal condition rules out.
    Each open conditional holds [this branch dead, a branch was literally
    taken]."""
    dead, stack = set(), []
    for number, line in enumerate(masked_lines, 1):
        directive = CC_DIRECTIVE.match(line)
        if directive:
            kind, condition = directive.group(1), directive.group(2)
            if kind in ("if", "ifdef", "ifndef"):
                literal = _cc_literal(condition) if kind == "if" else None
                stack.append([literal is False, literal is True])
            elif kind.startswith("elif") and stack:
                literal = _cc_literal(condition) if kind == "elif" else None
                taken = stack[-1][1]
                stack[-1] = [taken or literal is False, taken or literal is True]
            elif kind == "else" and stack:
                stack[-1] = [stack[-1][1], True]
            elif kind == "endif" and stack:
                stack.pop()
            continue
        if any(branch_dead for branch_dead, _ in stack):
            dead.add(number)
    return dead


def _cc_guarded_lines(masked_lines):
    """Line numbers in a preprocessor branch that no literal condition
    selects (`#ifdef X`, `#if defined(Y)`, their `#elif` and `#else`):
    code there compiles on some hosts or builds only."""
    guarded, stack = set(), []
    for number, line in enumerate(masked_lines, 1):
        directive = CC_DIRECTIVE.match(line)
        if directive:
            kind, condition = directive.group(1), directive.group(2)
            if kind in ("if", "ifdef", "ifndef"):
                stack.append(kind == "if" and
                             _cc_literal(condition) is not None)
            elif kind.startswith("elif") and stack:
                stack[-1] = (stack[-1] and kind == "elif" and
                             _cc_literal(condition) is not None)
            elif kind == "endif" and stack:
                stack.pop()
            continue
        if not all(stack):
            guarded.add(number)
    return guarded


def _cc_brace_skip(masked, starts, brace, guarded, dead_lines=frozenset()):
    """(always, line) for `GTEST_SKIP` statements inside the `{ ... }` block
    starting at `brace`, or None if none appears."""
    found = None
    for skip in CC_SKIP.finditer(masked, brace + 1,
                                 _match_paren(masked, brace)):
        line = bisect.bisect_right(starts, skip.start())
        if line in dead_lines:
            continue
        before = masked[brace + 1:skip.start()]
        statement = before[max(before.rfind(c) for c in ";{}") + 1:]
        # A directive line between statements (`#endif`) is no condition;
        # the branch it closes or opens is in `guarded`.
        code = [s for s in statement.splitlines()
                if not s.lstrip().startswith("#")]
        if (before.count("{") == before.count("}") and
                not "".join(code).strip() and line not in guarded):
            return True, line
        found = found or (False, line)
    return found


def _cc_body_skip(masked, starts, number, guarded, dead_lines=frozenset()):
    """(always, why) for the `GTEST_SKIP` statements in the body of the
    case whose head starts on line `number`: always when one is a statement
    of the body itself, outside any block, condition or preprocessor
    branch; else (False, why) when one sits under a condition, so whether
    the case runs is decided at run time; None when the body has none."""
    open_index = masked.find("(", starts[number - 1])
    brace = _match_paren(masked, open_index) + 1
    while brace < len(masked) and masked[brace].isspace():
        brace += 1
    if brace >= len(masked) or masked[brace] != "{":
        return None
    skip = _cc_brace_skip(masked, starts, brace, guarded, dead_lines)
    if skip is None:
        return None
    always, line = skip
    if always:
        return True, (f"its body skips unconditionally: GTEST_SKIP() on "
                      f"line {line}")
    return False, f"GTEST_SKIP() on line {line} is conditional"


def _cc_fixture_skips(masked, starts, dead_lines, guarded):
    """({fixture: why} always skipping, {fixture: why} may skip) for fixture
    classes in `masked` whose `SetUp`, `SetUpTestSuite` or `SetUpTestCase`
    (or an inherited one not overridden by the class) contains `GTEST_SKIP`."""
    bases = {}
    own_bodies = {}  # (cls, kind) -> [(brace, body_text, skip)]
    classes = set()
    for match in CC_CLASS_DEF.finditer(masked):
        line = bisect.bisect_right(starts, match.start())
        if line in dead_lines:
            continue
        name = match.group(1)
        classes.add(name)
        base_str = match.group(2) or ""
        parsed_bases = []
        for seg in base_str.split(","):
            seg = re.sub(r"<[^>]*>", "", seg).strip()
            seg = re.sub(r"\b(?:public|protected|private|virtual)\b", "",
                         seg).strip()
            ident = seg.split("::")[-1].strip()
            if ident and re.fullmatch(r"\w+", ident):
                parsed_bases.append(ident)
        bases.setdefault(name, []).extend(parsed_bases)
        open_brace = match.end() - 1
        close_brace = _match_paren(masked, open_brace)
        for setup in CC_SETUP_DEF.finditer(masked, open_brace + 1, close_brace):
            s_line = bisect.bisect_right(starts, setup.start())
            if s_line in dead_lines:
                continue
            prefix = masked[open_brace + 1:setup.start()]
            if prefix.count("{") != prefix.count("}"):
                continue
            kind = setup.group(1)
            s_brace = setup.end() - 1
            s_close = _match_paren(masked, s_brace)
            skip = _cc_brace_skip(masked, starts, s_brace, guarded, dead_lines)
            own_bodies.setdefault((name, kind), []).append(
                (s_brace, masked[s_brace + 1:s_close], skip))
    for setup in CC_OUT_OF_LINE_SETUP.finditer(masked):
        s_line = bisect.bisect_right(starts, setup.start())
        if s_line in dead_lines:
            continue
        name, kind = setup.group(1), setup.group(2)
        classes.add(name)
        s_brace = setup.end() - 1
        s_close = _match_paren(masked, s_brace)
        skip = _cc_brace_skip(masked, starts, s_brace, guarded, dead_lines)
        own_bodies.setdefault((name, kind), []).append(
            (s_brace, masked[s_brace + 1:s_close], skip))

    # Effective skip per (cls, kind): (always, why), propagating from bases
    # when cls does not define `kind` or calls `Base::kind()`.
    eff = {}
    for (name, kind), items in own_bodies.items():
        for _, _, skip in items:
            if skip is None:
                continue
            always, line = skip
            if always:
                eff[(name, kind)] = (
                    True, f"fixture {name}'s {kind} skips unconditionally: "
                          f"GTEST_SKIP() on line {line}")
                break
            eff.setdefault(
                (name, kind),
                (False, f"fixture {name}'s {kind} may skip: "
                        f"GTEST_SKIP() on line {line} is conditional"))
    kinds = ("SetUp", "SetUpTestSuite", "SetUpTestCase")
    changed = True
    while changed:
        changed = False
        for name in classes:
            for kind in kinds:
                cur = eff.get((name, kind))
                if cur and cur[0]:
                    continue
                own = own_bodies.get((name, kind))
                for base in bases.get(name, ()):
                    b_eff = eff.get((base, kind))
                    if b_eff is None:
                        continue
                    if own:
                        call_pat = re.compile(
                            rf"\b{re.escape(base)}\s*::\s*{kind}\s*\(")
                        has_live_call = False
                        uncond = False
                        for s_brace, body, _ in own:
                            for m in call_pat.finditer(body):
                                call_line = bisect.bisect_right(
                                    starts, s_brace + 1 + m.start())
                                if call_line in dead_lines:
                                    continue
                                has_live_call = True
                                pre = body[:m.start()]
                                stmt = pre[max(pre.rfind(c)
                                               for c in ";{}") + 1:]
                                code = [s for s in stmt.splitlines()
                                        if not s.lstrip().startswith("#")]
                                if (pre.count("{") == pre.count("}") and
                                        not "".join(code).strip() and
                                        call_line not in guarded):
                                    uncond = True
                                    break
                            if uncond:
                                break
                        if not has_live_call:
                            continue
                        b_always, b_why = b_eff
                        cand = ((True, b_why) if (b_always and uncond)
                                else (False, b_why))
                    else:
                        cand = b_eff
                    if cur is None or (cand[0] and not cur[0]):
                        eff[(name, kind)] = cand
                        cur = cand
                        changed = True
    always_map, may_map = {}, {}
    for (name, _), (always, why) in eff.items():
        if always:
            always_map.setdefault(name, why)
        else:
            may_map.setdefault(name, why)
    for name in always_map:
        may_map.pop(name, None)
    return always_map, may_map


def _cc_attachment(text, lines):
    masked = _mask_code(text, cpp=True).splitlines()
    dead_lines = _cc_dead_lines(masked)
    guarded = _cc_guarded_lines(masked)
    masked_text = "\n".join(masked)
    starts, offset = [], 0
    for line in masked:
        starts.append(offset)
        offset += len(line) + 1
    fixture_always, fixture_may = _cc_fixture_skips(
        masked_text, starts, dead_lines, guarded)
    never = "in a preprocessor branch a literal condition rules out"
    heads, dead, maybe, fixtures, used = set(), {}, {}, [], set()
    for number, line in enumerate(masked, 1):
        fixture = CC_FIXTURE_HEAD.match(line)
        if fixture:
            fixtures.append((number, fixture.group(1)))
            continue
        if not CC_TEST_START.match(line):
            continue
        # The head and the start of its body.
        following = " ".join(masked[number - 1:number + 30])
        match = CC_TEST_HEAD.match(following)
        if not match:
            continue
        macro, suite = match.group(1), match.group(2)
        skip = _cc_body_skip(masked_text, starts, number, guarded, dead_lines)
        if number in dead_lines:
            dead[number] = never
        elif any(name.startswith("DISABLED_") for name in match.groups()[1:]):
            dead[number] = "disabled (`DISABLED_`)"
        elif macro != "TEST" and suite in fixture_always:
            dead[number] = fixture_always[suite]
        elif skip and skip[0]:
            dead[number] = skip[1]
        else:
            heads.add(number)
            if skip:
                maybe[number] = skip[1]
            elif macro != "TEST" and suite in fixture_may:
                maybe[number] = fixture_may[suite]
            if macro != "TEST":
                used.add(suite)
    for number, name in fixtures:
        if number in dead_lines:
            dead[number] = never
        elif name in fixture_always:
            dead[number] = fixture_always[name]
        elif name not in used:
            dead[number] = (f"fixture class {name} is the suite of no live "
                            f"TEST_F, TEST_P or TYPED_TEST")
        else:
            heads.add(number)
            if name in fixture_may:
                maybe[number] = fixture_may[name]
    return (_blocks_above(lines, heads, C_COMMENT),
            _reasons_above(lines, dead, C_COMMENT),
            _reasons_above(lines, maybe, C_COMMENT))
