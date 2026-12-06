"""Ties tests to requirements: docs/TESTING.md §3, docs/DESIGN.md §6.

    python3 tools/trace.py --check [--base REV]  # CI lint job, from the root
    python3 tools/trace.py --report   # requirement -> tagged tests

Standard library only; no Bazel. Over the tracked files:

Tags. A test source is a `*_test.{cc,cpp,py,ts,tsx}`, `test_*.py`, `test.cc`
or `*.test.{ts,tsx}` file. A tag line is a line of a test source whose text,
after an optional `//` or `#`, starts with a `REQ-<AREA>-<NN>` ID; every ID on
that line is a tag. An ID mentioned mid-sentence is prose, not a tag. This is
the reading the existing tags follow (`// REQ-SAFE-09`, `# REQ-A, REQ-B: why`).
A tag is attached to a test case when its line is in the comment block
directly above one, or in a Python test's docstring (`attached_lines` gives
each language's cases: only ones that run; a disabled, skipped or
compiled-out case, or one no runner collects, holds none, and the check
names why); only an attached tag counts. A case whose skip is decided at
run time (a conditional skip, a skip condition that is no literal) holds
its tags, and `--report` marks each one and each row all of whose tagged
cases are such. Constructs outside what the check reads and left to review:
a skip inside a helper function (outside the case's own body and a C++/Python
fixture's `SetUp`/`setUp`/`setUpClass`), a C++ macro alias for `GTEST_SKIP`,
and an early `return`.

`--check` fails on:

- a tag naming an ID docs/REQUIREMENTS.md's catalogue lacks (file:line),
  and every framework catalogue's too (below);
- a tag attached to no test case (file:line) that tools/trace_unattached.txt
  does not list, and a line of that list whose count is not the number of
  such tags left (`<path> <REQ-ID> <count>`), or that is listed twice. With
  `--base REV` (tools/source_lints.sh passes CI's and prepush's), also a
  line the list at the merge base with REV lacks, or one whose count has
  risen since, so the list only shrinks (`baseline_growth`; a renamed
  file's line moves at its count or lower; a merge base lacking the list
  holds an empty one, so every line introduced fails); without `--base`,
  the comparison is not made, and says so. A listed tag still counts, and every unattached
  tag is printed. A robot repository (`--framework-catalogue`) has no list:
  its unattached tags are printed and count;
- a SAFE or CONTRACT requirement, or any P0, with no tagged test, or
  tagged tests only on cases that may skip at run time, and no
  verification cited: an open TODO.md item's ID (`- [ ] **ID`) in its row,
  or (when its `Cheapest tier` names no runnable tier) a quoted BRINGUP.md
  heading after `BR` or a BENCH.md heading after `BENCH.md` in its
  `Cheapest tier` cell. Tags in the sources of a quarantined target do not
  count (TESTING.md §8.3);
- a SAFE, CONTRACT or P0 requirement whose `Cheapest tier` names a
  Bazel-runnable tier (`unit`, `component`, `contract`, `fuzz`/`property`,
  `integration`, `e2e`) and that has tagged tests (and no open TODO.md
  citation tracking the gap) but no tagged test at or below that tier; or
  whose `Cheapest tier` contains an unrecognized or missing tier token.
  Bazel test targets are parsed with `ast.parse` from `BUILD` / `BUILD.bazel`
  and mapped to lanes from their literal `tags` (`fast` untagged, `heavy`,
  `integration`, `e2e`, `perf`, or `soak` when `manual`; non-literal `tags`
  or `srcs`, unwired files, and BUILD syntax errors fail closed as `unknown`).
  GradleRIO `controller_processor/rio/src/test/cpp/*` and Studio node:test
  (`tsx --test`) `studio/tests/*.test.ts*` and `studio/auto/tests/*.test.ts*` map to `fast`. Higher-tier composition tags remain
  allowed as additional evidence;
- a target tagged `quarantine` in a BUILD file without an open TODO.md item
  naming its label (`//pkg:name`), or whose latest date (YYYY-MM-DD) is past
  or more than 14 days out;
- a Bazel package (a directory with a BUILD file, outside `third_party` and
  `*testdata*` directories) that no entry of REQUIREMENTS.md's "Package
  scope" table names or contains, and an entry naming no tracked directory.
  An entry is a backticked path from the repository root;
  `a/{b,c}` expands.

Framework catalogues. A robot repository keeps its own rows in its
docs/REQUIREMENTS.md and tags its tests with talOS's rows too. Each
`--framework-catalogue PATH` (repeatable) names another catalogue whose IDs
are valid tags here; its rows need no tagged test here, and its scope table,
sources and waivers are not checked. An ID in two catalogues fails, naming
both (IDs are one numbering). `--talos-catalogue` names the
docs/REQUIREMENTS.md of the talOS checkout this file is in. With a framework
catalogue and no docs/REQUIREMENTS.md here, the repository has no rows and
no scope table: only tags are checked, until it adds one.

`--root-of FILE` checks the repository holding FILE, links followed: a
Bazel test's files are links into the source tree, so a robot repository's
`py_test` runs `@talos//tools:trace.py` with `--root-of
$(rootpath MODULE.bazel) --talos-catalogue` (examples/robot_repo/BUILD.bazel).

Waivers. tools/trace_waivers.txt lists known gaps, one
`<REQ-ID | package path> <YYYY-MM-DD> <TODO-ID> [note]` per line: the date the
gap was written down and the open TODO.md item that will close it. A waived
gap passes. A waiver fails when its subject is no longer a gap (the
requirement has a tagged test or a cited verification, the package is in the
table), names an unknown requirement or a closed TODO item, or is dated in
the future, so the list only shrinks.
"""

import argparse
import ast
import bisect
import datetime
import os
import posixpath
import re
import subprocess
import sys

REQUIREMENTS = "docs/REQUIREMENTS.md"
TODO = "TODO.md"
BENCH = "docs/BENCH.md"
BRINGUP = "docs/BRINGUP.md"
WAIVERS = "tools/trace_waivers.txt"
UNATTACHED = "tools/trace_unattached.txt"

REQ_ID = re.compile(r"\bREQ-[A-Z]+-\d+\b")
TAG_LINE = re.compile(r"^\s*(?:(?://+|#)\s*)?REQ-[A-Z]+-\d+\b")
TEST_SOURCE = re.compile(r"(^|/)(\w+_test\.(cc|cpp|py|ts|tsx)|test_\w*\.py|"
                         r"test\.cc|[\w.-]+\.test\.(ts|tsx))$")
TODO_ITEM = re.compile(r"^- \[ \] \*\*([A-Z][A-Z0-9]*-\d+)\b")
TODO_ID = re.compile(r"(?<![\w-])([A-Z][A-Z0-9]*-\d+)\b")
DATE = re.compile(r"\b(\d{4}-\d{2}-\d{2})\b")
QUARANTINE_DAYS = 14

# Bazel lane -> numeric rank (docs/TESTING.md §9). Lower rank is cheaper.
# `fast` covers unit, component, contract and bounded fuzz; `heavy` covers
# CPU-bound deterministic component/contract tests; `soak`/`manual` and
# `unknown` (a test source wired to no test rule) never satisfy a runnable
# cheapest tier.
LANE_RANK = {
    "fast": 0,
    "heavy": 1,
    "integration": 2,
    "e2e": 3,
    "perf": 4,
    "soak": 5,
}
UNKNOWN_LANE_RANK = 99

# Cheapest-tier token (from docs/REQUIREMENTS.md's "Cheapest tier" column)
# -> (canonical tier name, maximum allowed lane rank, max lane display name).
RUNNABLE_TIERS = {
    "unit": ("unit", 0, "fast"),
    "component": ("component", 1, "heavy"),
    "contract": ("contract", 1, "heavy"),
    "fuzz": ("fuzz/property", 1, "heavy"),
    "property": ("fuzz/property", 1, "heavy"),
    "integration": ("integration", 2, "integration"),
    "e2e": ("e2e", 3, "e2e"),
}

# Explicit non-runnable tier tokens allowed in docs/REQUIREMENTS.md's
# "Cheapest tier" column (outside parenthetical notes). Any other word fails
# closed so typos such as `unt` or `integraton` cannot silently skip tier
# enforcement.
NON_RUNNABLE_TIERS = frozenset({
    "bench",
    "bringup",
    "build",
    "hardware",
    "manual",
    "perf",
    "review",
    "robot",
    "soak",
})


class Requirement:

    def __init__(self, req_id, priority, cells):
        self.id = req_id
        self.priority = priority
        self.area = req_id.split("-")[1]
        self.tier = cells[-1]
        self.row = " | ".join(cells)

    def must_verify(self):
        return self.area in ("SAFE", "CONTRACT") or self.priority == "P0"


# A cell boundary: a pipe Markdown does not escape (`\|` is a pipe in a cell).
CELL_BOUNDARY = re.compile(r"(?<!\\)\|")


def split_row(line):
    """A table row's cells; the outer pipes are optional, as in Markdown."""
    cells = [cell.strip() for cell in CELL_BOUNDARY.split(line.strip())]
    if len(cells) > 1 and not cells[0]:
        cells = cells[1:]
    if len(cells) > 1 and not cells[-1]:
        cells = cells[:-1]
    return cells


OPEN_FENCE = re.compile(r"^\s{0,3}(`{3,}|~{3,})(.*)$")
CLOSE_FENCE = re.compile(r"^\s{0,3}(`{3,}|~{3,})[ \t]*$")


def parse_requirements(text):
    """({id: Requirement}, [package scope entries], [(line_no, req_id)])."""
    catalogue, scope, duplicates, section = {}, [], [], None
    fence_char, fence_len = None, 0
    for number, line in enumerate(text.splitlines(), 1):
        if fence_char is not None:
            close = CLOSE_FENCE.match(line)
            if close and close.group(1)[0] == fence_char and len(close.group(1)) >= fence_len:
                fence_char, fence_len = None, 0
            continue
        open_m = OPEN_FENCE.match(line)
        if open_m:
            marker, info = open_m.group(1), open_m.group(2)
            if not (marker[0] == "`" and "`" in info):
                fence_char, fence_len = marker[0], len(marker)
                continue
        if line.startswith("## "):
            section = line[3:].strip()
            continue
        if not line.startswith("|"):
            continue
        cells = split_row(line)
        if section == "Catalogue" and len(cells) >= 3 and REQ_ID.fullmatch(cells[0]):
            req_id = cells[0]
            if req_id in catalogue:
                duplicates.append((number, req_id))
            else:
                catalogue[req_id] = Requirement(req_id, cells[2], cells)
        elif (section == "Package scope" and len(cells) >= 2 and
              cells[0] not in ("Package", "---")):
            # A parenthesis qualifies the entry before it; it names no
            # package of its own.
            package_cell = re.sub(r"\([^)]*\)", "", cells[0])
            for token in re.findall(r"`([^`]+)`", package_cell):
                scope.extend(expand_braces(token))
    return catalogue, scope, duplicates


def expand_braces(token):
    match = re.search(r"\{([^}]*)\}", token)
    if not match:
        return [token.rstrip("/")]
    head, tail = token[:match.start()], token[match.end():]
    return [path for part in match.group(1).split(",")
            for path in expand_braces(head + part.strip() + tail)]


def open_todo_items(text):
    """{ID: the item's text} for every open TODO.md item."""
    items, current = {}, None
    for line in text.splitlines():
        match = TODO_ITEM.match(line)
        if match:
            current = match.group(1)
            items[current] = line
        elif line.startswith(("- ", "#")):
            current = None
        elif current:
            items[current] += "\n" + line
    return items


def headings(text):
    return [line.lstrip("#").strip().lower() for line in text.splitlines()
            if line.startswith("#")]


def cited_verification(req, todo_items, bench_headings, bringup_headings):
    """What the row cites that verifies it (TODO item, bench/bringup section),
    or None.

    An open TODO.md item may appear anywhere in the row. A BRINGUP.md
    (`BR "..."`) or BENCH.md heading counts only when cited in `req.tier` and
    `req.tier` names no runnable tier, never from the Source/Doc column."""
    for todo_id in TODO_ID.findall(req.row):
        if todo_id in todo_items:
            return f"TODO.md {todo_id}"
    if parse_cheapest_tier(req.tier)[0] is None:
        for name in re.findall(r'\bBR "([^"]+)"', req.tier):
            if name.lower() in bringup_headings:
                return f'BRINGUP.md "{name}"'
        for after in re.findall(r"\bBENCH\.md\b([^;|]*)", req.tier):
            for heading in bench_headings:
                if heading and heading in after.lower():
                    return f'BENCH.md "{heading}"'
    return None


def find_tags(files, read, reasons=None, may_skip=None):
    """[(path, line number, id, attached)] for every tag in a test source;
    `attached` is whether the tag line is one of a test case's own
    (`attached_lines`). `reasons`, when given, receives `{(path, line):
    why}` for each tag line above a test case that never runs, and
    `may_skip` the same for each attached tag line whose case may skip on
    a condition decided at run time."""
    tags = []
    for path in files:
        if not TEST_SOURCE.search(path):
            continue
        text = read(path)
        attached, why, maybe = attachment(path, text)
        for number, line in enumerate(text.splitlines(), 1):
            if TAG_LINE.match(line):
                tags.extend((path, number, i, number in attached)
                            for i in REQ_ID.findall(line))
                if reasons is not None and number in why:
                    reasons[(path, number)] = why[number]
                if may_skip is not None and number in maybe:
                    may_skip[(path, number)] = maybe[number]
    return tags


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
C_COMMENT = re.compile(r"^\s*//")
PY_COMMENT = re.compile(r"^\s*#")
# What str.splitlines() breaks on; masking keeps them so line numbers hold.
LINE_BREAKS = frozenset("\n\r\v\f\x1c\x1d\x1e\x85  ")


def attached_lines(path, text):
    """Line numbers of `text` on which a tag is attached to a test case that
    runs:

    - C++ (`.cc`, `.cpp`): the `//` comment block directly above a gtest
      case, or above a fixture class (`testing::Test` or `TestWithParam`
      base) that a live `TEST_F`, `TEST_P` or `TYPED_TEST` of the file uses
      (no blank line between). Comments, string literals and raw strings
      are no code. Not a case whose suite or name starts with `DISABLED_`,
      whose body or fixture `SetUp` / `SetUpTestSuite` / `SetUpTestCase`
      (same-file inheritance included) has a `GTEST_SKIP` statement of its
      own (outside any block, condition or preprocessor branch), or that
      sits in a preprocessor branch a literal condition rules out (`#if 0`,
      `#if false`, the `#else` of `#if 1`); a branch on anything else
      (`#ifdef __linux__`, `#if defined(__APPLE__)`) is a platform guard
      that compiles on some CI host, and its cases count;
    - TypeScript: the `//` comment block directly above an `it(`, `test(`
      or `describe(` call, not one inside a disabled suite's call
      (`describe.skip(`, `.todo(`, `.skipIf(...)(`, `.runIf(...)(`,
      `xdescribe(`) or one disabled itself, by its name (`.skip`, `.todo`,
      `x`), by a `skip` or `todo` option (any quoting) whose value is a
      literal true one (`true`, a nonzero integer, a non-empty string), by
      an unconditional `<ctx>.skip()` statement in its callback body
      (node:test's `t.skip()`), by an enclosing `if` branch a literal
      condition rules out (`if (false)`, the `else` of `if (true)`), or by
      a short-circuit guard a literal rules out (`false && test(...)`,
      `true || test(...)`); an option object with a spread, or options in
      a variable (a third argument that is not a literal or a function),
      fail closed;
    - Python, as unittest collects: the `#` comment block directly above a
      `test*` method of a `unittest.TestCase` class (its decorators
      included), a line of its docstring, or the same for the class itself
      when it has such a method. A class is a TestCase when a base resolves
      to `unittest.TestCase` (any import alias), names a class ending in
      `TestCase`, or is a TestCase class of the same file; a method of a
      plain class of the file counts when a TestCase class there inherits
      it. Not a case that a skip decorator holds (`skip`, `skipIf`,
      `skipUnless`, `expectedFailure`, under any import alias, on the method,
      its class or a base class of the file; `skipIf` / `skipUnless` /
      `pytest.mark.skipif` skip only on a literal condition that skips, and
      one made of `sys.platform`, `os.name` and `platform.system()` alone is
      a platform guard that runs it), whose body or whose class's `setUp` /
      `setUpClass` has a statement of its own (a `with` block's included)
      that is a `skipTest(` or `pytest.skip(` call or `raise SkipTest`,
      that a later definition of the same name replaces or a `del` removes,
      or that is defined anywhere unittest does not collect (a module-level
      function, a nested function or class, a method of a class no TestCase
      inherits, a branch of an `if` whose condition is neither literal nor
      a platform guard).

    Anything else (a file header, a helper, a note between tests, a tag
    inside a test's body) is not attached.

    A case may also skip on a condition decided at run time, which
    `attachment` names: a skip statement of those kinds under a condition,
    a loop or a preprocessor branch (including a gtest fixture's `SetUp` or
    a node:test callback's `<ctx>.skip()`); a skip decorator, `skip` or
    `todo` option, enclosing TypeScript `if`, or short-circuit `&&`/`||`
    guard whose condition is no literal (a platform guard runs it). Such a
    case holds its tags. Left to review (not read): a skip inside a helper
    function, a C++ macro alias for `GTEST_SKIP`, and an early `return`."""
    return attachment(path, text)[0]


def attachment(path, text):
    """(`attached_lines`, {line: why} for each line of the comment block
    above a test case that never runs, {line: why} for each attached line
    whose case may skip on a condition decided at run time)."""
    lines = text.splitlines()
    if path.endswith(".py"):
        return _python_attachment(text, lines)
    if path.endswith((".ts", ".tsx")):
        return _ts_attachment(text, lines)
    return _cc_attachment(text, lines)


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


_UNITTEST_SKIPS = frozenset({"skip", "skipIf", "skipUnless",
                             "expectedFailure"})
_UNITTEST_CASES = frozenset({"TestCase", "IsolatedAsyncioTestCase"})


def _dotted(node):
    """`a.b.c` for a name or attribute chain, else None."""
    parts = []
    while isinstance(node, ast.Attribute):
        parts.append(node.attr)
        node = node.value
    if not isinstance(node, ast.Name):
        return None
    return ".".join([node.id] + parts[::-1])


def _py_platform(node):
    """Whether `node` is made of `sys.platform`, `os.name`,
    `platform.system()` / `platform.machine()`, constants and comparisons,
    with at least one platform reference."""
    found = []

    def walk(n):
        if isinstance(n, ast.Constant):
            return True
        if isinstance(n, (ast.Tuple, ast.List)):
            return all(isinstance(e, ast.Constant) for e in n.elts)
        if _dotted(n) in ("sys.platform", "os.name"):
            found.append(n)
            return True
        if isinstance(n, ast.Call) and not n.keywords:
            name = _dotted(n.func)
            if name in ("platform.system", "platform.machine") and not n.args:
                found.append(n)
                return True
            return (isinstance(n.func, ast.Attribute) and
                    n.func.attr in ("startswith", "endswith", "lower") and
                    walk(n.func.value) and all(walk(a) for a in n.args))
        if isinstance(n, ast.Compare):
            return walk(n.left) and all(walk(c) for c in n.comparators)
        if isinstance(n, ast.BoolOp):
            return all(walk(v) for v in n.values)
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, ast.Not):
            return walk(n.operand)
        return False

    return walk(node) and bool(found)


def _py_condition(node):
    """True or False for a literal condition, "platform" for a platform
    guard, None for anything else."""
    try:
        return bool(ast.literal_eval(node))
    except (ValueError, TypeError, SyntaxError, MemoryError, RecursionError):
        pass
    return "platform" if _py_platform(node) else None


class _PyNames:
    """What a test file's names mean for unittest: the names bound to the
    module, and names bound to one of its attributes (`from unittest import
    skip as s`, or a module-level `s = unittest.skip`)."""

    def __init__(self, tree):
        self.modules = {"unittest"}
        self.names = {}
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    if alias.name == "unittest" and alias.asname:
                        self.modules.add(alias.asname)
            elif isinstance(node, ast.ImportFrom) and node.module == "unittest":
                for alias in node.names:
                    if alias.name == "*":
                        self.names.update(
                            (n, n) for n in _UNITTEST_SKIPS | _UNITTEST_CASES |
                            {"SkipTest"})
                    else:
                        self.names[alias.asname or alias.name] = alias.name
        for stmt in tree.body:
            if (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 and
                    isinstance(stmt.targets[0], ast.Name)):
                meaning = self.resolve(stmt.value)
                if meaning:
                    self.names[stmt.targets[0].id] = meaning

    def resolve(self, node):
        """The unittest attribute `node` names (`skip`, `TestCase`), or
        None."""
        if isinstance(node, ast.Name):
            return self.names.get(node.id)
        if (isinstance(node, ast.Attribute) and
                isinstance(node.value, ast.Name) and
                node.value.id in self.modules):
            return node.attr
        return None

    def skip_reason(self, decorators):
        """(why these decorators always skip what they decorate, why they
        skip it on a condition decided at run time), each or None."""
        maybe = None
        for decorator in decorators:
            call = decorator if isinstance(decorator, ast.Call) else None
            target = call.func if call else decorator
            kind = self.resolve(target)
            name = ast.unparse(target)
            if kind in ("skip", "expectedFailure") or re.search(
                    r"(?:^|\.)mark\.(?:skip|xfail)$", name):
                return f"decorated `@{name}`", None
            if kind in ("skipIf", "skipUnless") or re.search(
                    r"(?:^|\.)mark\.skipif$", name):
                condition = call.args[0] if call and call.args else None
                value = (_py_condition(condition) if condition is not None
                         else None)
                if value is None:
                    maybe = maybe or (f"`@{name}` skips on a condition "
                                      f"decided at run time")
                    continue
                if value == "platform":
                    continue
                if value != (kind == "skipUnless"):
                    return (f"`@{name}({ast.unparse(condition)})` always "
                            f"skips", None)
        return None, maybe

    def is_skip(self, stmt):
        """Whether a statement skips the running case: a `skipTest(` or
        `pytest.skip(` call, or `raise SkipTest`."""
        if isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call):
            func = stmt.value.func
            return ((isinstance(func, ast.Attribute) and
                     func.attr == "skipTest") or
                    _dotted(func) == "pytest.skip")
        if isinstance(stmt, ast.Raise) and stmt.exc is not None:
            exc = stmt.exc.func if isinstance(stmt.exc, ast.Call) else stmt.exc
            return self.resolve(exc) == "SkipTest"
        return False

    def body_skip(self, body):
        """(why a function body always skips: a skip among its own
        statements, a `with` block's included; why it may: a skip anywhere
        else in it, under a condition, a loop or a `try`), each or None."""
        def top(stmts):
            for stmt in stmts:
                if self.is_skip(stmt):
                    return stmt
                if isinstance(stmt, (ast.With, ast.AsyncWith)):
                    found = top(stmt.body)
                    if found:
                        return found
            return None

        first = top(body)
        if first is not None:
            return f"a skip on line {first.lineno} always runs", None
        for node in (n for stmt in body for n in ast.walk(stmt)):
            if self.is_skip(node):
                return None, f"a conditional skip on line {node.lineno}"
        return None, None


def _py_bound_names(stmt):
    """Names a module-level statement binds or deletes."""
    if isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
        return {stmt.name}
    if isinstance(stmt, (ast.Import, ast.ImportFrom)):
        return {(a.asname or a.name).split(".")[0] for a in stmt.names}
    targets = []
    if isinstance(stmt, (ast.Assign, ast.Delete)):
        targets = stmt.targets
    elif isinstance(stmt, (ast.AnnAssign, ast.AugAssign)):
        targets = [stmt.target]
    return {n.id for t in targets for n in ast.walk(t)
            if isinstance(n, ast.Name)}


def _py_reachable(stmts, why, out):
    """Appends (statement, why it is never collected or None) for the
    module-level statements of `stmts`, through `if` and `try`."""
    for stmt in stmts:
        if isinstance(stmt, ast.If):
            value = _py_condition(stmt.test)
            test = ast.unparse(stmt.test)
            if value is None:
                body_why = else_why = (f"defined under `if {test}`, which the "
                                       f"tool cannot evaluate")
            elif value == "platform":
                body_why = else_why = None
            else:
                body_why = None if value else f"under `if {test}`, never true"
                else_why = f"in the `else` of `if {test}`" if value else None
            _py_reachable(stmt.body, why or body_why, out)
            _py_reachable(stmt.orelse, why or else_why, out)
        elif isinstance(stmt, ast.Try):
            for block in (stmt.body, stmt.orelse, stmt.finalbody):
                _py_reachable(block, why, out)
            for handler in stmt.handlers:
                _py_reachable(handler.body,
                              why or "defined in an `except` handler", out)
        else:
            out.append((stmt, why))


def _python_attachment(text, lines):
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return set(), {}, {}
    names = _PyNames(tree)
    reachable = []
    _py_reachable(tree.body, None, reachable)
    # Each module-level class, and why it is never collected (unreachable,
    # or replaced by a later binding of its name).
    classes, class_why = {}, {}
    for index, (stmt, why) in enumerate(reachable):
        if not isinstance(stmt, ast.ClassDef):
            continue
        later = next((s for s, _ in reachable[index + 1:]
                      if stmt.name in _py_bound_names(s)), None)
        if later is not None and not why:
            why = (f"{stmt.name} is rebound or deleted on line "
                   f"{later.lineno}, so unittest never sees this one")
        class_why[stmt] = why
        if not why:
            classes[stmt.name] = stmt

    def is_case(cls, seen=()):
        for base in cls.bases:
            if names.resolve(base) in _UNITTEST_CASES:
                return True
            dotted = _dotted(base) or ""
            local = classes.get(dotted)
            if local is not None and local not in seen:
                if is_case(local, seen + (cls,)):
                    return True
            elif dotted.split(".")[-1].endswith("TestCase"):
                return True
        return False

    def ancestors(cls, seen=()):
        """`cls` and its base classes defined in this file, nearest first."""
        found = [cls]
        for base in cls.bases:
            local = classes.get(_dotted(base) or "")
            if local is not None and local not in seen and local is not cls:
                found.extend(a for a in ancestors(local, seen + (cls,))
                             if a not in found)
        return found

    def class_skip(cls):
        """(why every case of `cls` never runs, why each may skip at run
        time), each or None."""
        maybe = None
        for klass in ancestors(cls):
            why, may = names.skip_reason(klass.decorator_list)
            if why:
                return f"its class {klass.name} is {why}", None
            maybe = maybe or (may and f"its class {klass.name}: {may}")
            for stmt in klass.body:
                if (isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef))
                        and stmt.name in ("setUp", "setUpClass")):
                    why, may = names.body_skip(stmt.body)
                    if why:
                        return f"{klass.name}.{stmt.name}: {why}", None
                    maybe = maybe or (may and
                                      f"{klass.name}.{stmt.name}: {may}")
        return None, maybe

    def methods(cls):
        """{test method: (why it never runs, why it may skip at run time)}
        of `cls`'s own body."""
        found = {}
        body = cls.body
        for index, stmt in enumerate(body):
            if not (isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef))
                    and stmt.name.startswith("test")):
                continue
            later = next((s for s in body[index + 1:]
                          if stmt.name in _py_bound_names(s)), None)
            if later is not None:
                found[stmt] = (f"{cls.name}.{stmt.name} is defined again on "
                               f"line {later.lineno}", None)
                continue
            why, may = names.skip_reason(stmt.decorator_list)
            if not why:
                in_body, body_may = names.body_skip(stmt.body)
                why = in_body and f"its body: {in_body}"
                may = may or body_may
            found[stmt] = (why, None if why else may)
        return found

    status = {}  # test-like definition -> why it never runs, or None
    # A case that runs -> why it may skip at run time, for each live class
    # that runs it (None when that one runs it whatever happens).
    maybe_of = {}
    live_cases = [cls for cls in classes.values()
                  if is_case(cls) and not class_skip(cls)[0]]
    for cls in live_cases:
        class_maybe = class_skip(cls)[1]
        for klass in ancestors(cls):
            for method, (why, may) in methods(klass).items():
                if status.get(method, "unset") is not None:
                    status[method] = why
                if why is None:
                    maybe_of.setdefault(method, []).append(may or class_maybe)
    for cls in classes.values():
        if not is_case(cls):
            continue
        why, class_maybe = class_skip(cls)
        live = [m for k in ancestors(cls) for m in methods(k)
                if status.get(m, "x") is None]
        if not why and not live:
            why = f"{cls.name} has no test method that runs"
        status[cls] = why
        if not why:
            # The class's tag may skip when every case under it may.
            every = all(all(maybe_of[m]) for m in live)
            maybe_of[cls] = [class_maybe or (maybe_of[live[0]][0]
                                             if every else None)]
    for cls, why in class_why.items():
        if why:
            status.setdefault(cls, why)

    # Every other test-like definition is one unittest never runs.
    parents = {}
    for node in ast.walk(tree):
        for child in ast.iter_child_nodes(node):
            parents[child] = node
    for node in ast.walk(tree):
        if node in status:
            continue
        parent = parents.get(node)
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            if not node.name.startswith("test"):
                continue
            if isinstance(parent, ast.Module):
                status[node] = ("a module-level function: unittest runs only "
                                "the test methods of a TestCase class")
            elif isinstance(parent, ast.ClassDef):
                status[node] = status.get(parent) or (
                    f"{parent.name} is not a unittest.TestCase that runs")
            else:
                status[node] = "defined where no test runner collects it"
        elif isinstance(node, ast.ClassDef) and (
                node.name.startswith("Test") or is_case(node)):
            status[node] = (class_why.get(node) or
                            "not a module-level unittest.TestCase that runs")

    heads, dead = {}, {}
    for node, why in status.items():
        start = min([node.lineno] + [d.lineno for d in node.decorator_list])
        own = {n for n in range(start, node.lineno)
               if PY_COMMENT.match(lines[n - 1])}
        docstring = node.body[0] if node.body else None
        if (isinstance(docstring, ast.Expr) and
                isinstance(docstring.value, ast.Constant) and
                isinstance(docstring.value.value, str)):
            own.update(range(docstring.lineno, docstring.end_lineno + 1))
        own |= _blocks_above(lines, {start}, PY_COMMENT)
        may = maybe_of.get(node, [None])
        may = may[0] if all(may) else None
        for number in own:
            if why is None:
                heads.setdefault(number, []).append(may)
            else:
                dead.setdefault(number, why)
    return (set(heads), {n: w for n, w in dead.items() if n not in heads},
            {n: may[0] for n, may in heads.items() if all(may)})


def _parse_build_file(path, text):
    """(ast.Module | None, error_str | None) for a BUILD / BUILD.bazel file."""
    try:
        return ast.parse(text, filename=path), None
    except SyntaxError as exc:
        loc = f" (line {exc.lineno})" if exc.lineno else ""
        return None, f"{path}: cannot parse BUILD file: {exc.msg}{loc}"


def _build_calls(tree):
    """Yields every named function call in a BUILD AST in source order."""
    calls = [node for node in ast.walk(tree)
             if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)]
    calls.sort(key=lambda n: (getattr(n, "lineno", 0),
                              getattr(n, "col_offset", 0)))
    return calls


def _literal_string(node):
    """Returns str if `node` is a string constant, else None."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    return None


def _literal_string_list(node):
    """Returns [str, ...] if `node` is a list/tuple of string constants,
    else None (non-literal expression)."""
    if not isinstance(node, (ast.List, ast.Tuple)):
        return None
    values = []
    for elt in node.elts:
        val = _literal_string(elt)
        if val is None:
            return None
        values.append(val)
    return values


class _MutatedBinding:
    """Sentinel for a BUILD binding mutated in a way that cannot be statically
    proven free of `quarantine`."""


_MUTATED = _MutatedBinding()


class _BoundExpr:
    """AST expression captured with the bindings active at definition time."""

    __slots__ = ("node", "env")

    def __init__(self, node, env):
        self.node = node
        self.env = env


class _AugBinding:
    """Augmented binding (`NAME += rhs`, `NAME |= rhs`, `NAME.append(rhs)`)."""

    __slots__ = ("left", "right", "is_add")

    def __init__(self, left, right, is_add=True):
        self.left = left
        self.right = right
        self.is_add = is_add


_MUTATING_METHODS = frozenset({
    "append",
    "extend",
    "insert",
    "pop",
    "remove",
    "clear",
    "update",
    "setdefault",
})


def _subscript_root_name(node):
    cur = node
    while isinstance(cur, ast.Subscript):
        cur = cur.value
    return cur.id if isinstance(cur, ast.Name) else None


def _is_static_value_binding(val, seen=frozenset()):
    if isinstance(val, _MutatedBinding):
        return False
    if isinstance(val, _BoundExpr):
        return _is_static_value(val.node, val.env, seen)
    if isinstance(val, _AugBinding):
        return (_is_static_value_binding(val.left, seen) and
                _is_static_value_binding(val.right, seen))
    if isinstance(val, ast.AST):
        return _is_static_value(val, {}, seen)
    return False


def _is_static_value(node, bindings, seen=frozenset()):
    """True when `node` evaluates purely from static literals/bindings."""
    if isinstance(node, ast.Constant):
        return True
    if isinstance(node, ast.Name):
        if node.id in bindings and node.id not in seen:
            return _is_static_value_binding(bindings[node.id], seen | {node.id})
        return False
    if isinstance(node, (ast.List, ast.Tuple, ast.Set)):
        return all(_is_static_value(e, bindings, seen) for e in node.elts)
    if isinstance(node, ast.Dict):
        return all(
            (k is not None and _is_static_value(k, bindings, seen) and
             _is_static_value(v, bindings, seen))
            for k, v in zip(node.keys, node.values)
        )
    if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.BitOr)):
        return (_is_static_value(node.left, bindings, seen) and
                _is_static_value(node.right, bindings, seen))
    if isinstance(node, ast.IfExp):
        return (_is_static_value(node.body, bindings, seen) and
                _is_static_value(node.orelse, bindings, seen))
    return False


def _eval_str_binding(val, seen=frozenset()):
    if isinstance(val, _MutatedBinding):
        return None
    if isinstance(val, _BoundExpr):
        return _eval_str(val.node, val.env, seen)
    if isinstance(val, _AugBinding):
        if not val.is_add:
            return None
        left = _eval_str_binding(val.left, seen)
        right = _eval_str_binding(val.right, seen)
        if left is not None and right is not None:
            return left + right
        return None
    if isinstance(val, ast.AST):
        return _eval_str(val, {}, seen)
    return None


def _eval_str(node, bindings, seen=frozenset()):
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    if isinstance(node, ast.Name) and node.id in bindings and node.id not in seen:
        return _eval_str_binding(bindings[node.id], seen | {node.id})
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _eval_str(node.left, bindings, seen)
        right = _eval_str(node.right, bindings, seen)
        if left is not None and right is not None:
            return left + right
    return None


def _contains_string_constant_binding(val, target, seen=frozenset()):
    if isinstance(val, _MutatedBinding):
        return True
    if isinstance(val, _BoundExpr):
        return _contains_string_constant(val.node, target, val.env, seen)
    if isinstance(val, _AugBinding):
        return (_contains_string_constant_binding(val.left, target, seen) or
                _contains_string_constant_binding(val.right, target, seen))
    if isinstance(val, ast.AST):
        return _contains_string_constant(val, target, {}, seen)
    return False


def _contains_string_constant(node, target, bindings=None, seen=frozenset()):
    """Whether any static string value reachable from `node` (following
    statement-order bindings and `+` string concatenation) equals `target`,
    or fails closed when `node` references a mutated binding."""
    bindings = bindings or {}
    val = _eval_str(node, bindings, seen)
    if val is not None:
        return val == target
    if isinstance(node, ast.Name) and node.id in bindings and node.id not in seen:
        return _contains_string_constant_binding(
            bindings[node.id], target, seen | {node.id})
    return any(
        _contains_string_constant(child, target, bindings, seen)
        for child in ast.iter_child_nodes(node)
    )


def _expr_ref_names(node):
    """Variable names referenced in an expression (skipping bare Call.func
    names like `dict(...)`)."""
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


class _QuarantineEvalState:
    """Statement-order binding tracker for `quarantined_targets()`."""

    def __init__(self, package, build_path):
        self.package = package
        self.build_path = build_path
        self.bindings = {}
        self.alias_group = {}
        self.contained_names = {}
        self.next_alias_id = 1
        self.targets = []

    def clone_scope(self):
        copy = _QuarantineEvalState(self.package, self.build_path)
        copy.bindings = dict(self.bindings)
        copy.alias_group = dict(self.alias_group)
        copy.contained_names = {
            k: set(v) for k, v in self.contained_names.items()
        }
        copy.next_alias_id = self.next_alias_id
        copy.targets = self.targets
        return copy

    def alloc_alias_id(self):
        gid = self.next_alias_id
        self.next_alias_id += 1
        return gid

    def alias_members(self, name):
        gid = self.alias_group.get(name)
        if gid is None:
            return {name}
        return {k for k, v in self.alias_group.items() if v == gid}

    def mark_mutated(self, name, include_self=True, include_contained=True):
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
        for member in visited:
            if not include_self and member == name:
                continue
            self.bindings[member] = _MUTATED
            affected.add(member)
        return affected


def _iter_calls_postorder(node):
    for child in ast.iter_child_nodes(node):
        yield from _iter_calls_postorder(child)
    if isinstance(node, ast.Call):
        yield node


def _apply_quarantine_mutating_call(call, state):
    func = call.func
    if not isinstance(func, ast.Attribute):
        return set()
    method = func.attr
    if method not in _MUTATING_METHODS:
        return set()
    inserted = set()
    for arg in call.args:
        inserted |= _expr_ref_names(arg)
    for kw in call.keywords:
        inserted |= _expr_ref_names(kw.value)
    if isinstance(func.value, ast.Name):
        target = func.value.id
        if target not in state.bindings and target not in state.alias_group:
            return set()
        if (method in ("append", "extend") and len(call.args) == 1
                and not call.keywords and target in state.bindings
                and _is_static_value(call.args[0], state.bindings)):
            snap_env = dict(state.bindings)
            state.bindings[target] = _AugBinding(
                state.bindings[target], _BoundExpr(call.args[0], snap_env),
                is_add=True,
            )
            modified = {target}
            modified |= state.mark_mutated(target, include_self=False)
            if inserted:
                state.contained_names.setdefault(target, set()).update(inserted)
            return modified
        modified = state.mark_mutated(target, include_self=True)
        if inserted:
            state.contained_names.setdefault(target, set()).update(inserted)
        return modified
    if isinstance(func.value, ast.Subscript):
        root = _subscript_root_name(func.value)
        if root and (root in state.bindings or root in state.alias_group):
            modified = state.mark_mutated(root, include_self=True)
            if inserted:
                state.contained_names.setdefault(root, set()).update(inserted)
            return modified
    return set()


def _check_quarantine_call(call, state):
    if not isinstance(call.func, ast.Name):
        return
    kws = {kw.arg: kw.value for kw in call.keywords if kw.arg is not None}
    tags_node = kws.get("tags")
    is_quarantined = False
    if tags_node is not None:
        parsed_tags = _literal_string_list(tags_node)
        is_quarantined = (
            "quarantine" in parsed_tags if parsed_tags is not None
            else _contains_string_constant(tags_node, "quarantine",
                                           state.bindings))
    if not is_quarantined:
        is_quarantined = any(
            _contains_string_constant(kw.value, "quarantine", state.bindings)
            for kw in call.keywords if kw.arg is None
        )
    if not is_quarantined:
        return
    name = _literal_string(kws.get("name"))
    if name is None:
        name = f"<dynamic:line{getattr(call, 'lineno', 0)}>"
    sources = []
    non_literal_srcs = False
    if "srcs" in kws:
        parsed_srcs = _literal_string_list(kws["srcs"])
        if parsed_srcs is None:
            non_literal_srcs = True
        else:
            for src in parsed_srcs:
                norm = _normalize_pkg_src(state.package, src)
                if norm is not None:
                    sources.append(norm)
    if "main" in kws:
        main_src = _literal_string(kws["main"])
        if main_src is None:
            non_literal_srcs = True
        else:
            norm = _normalize_pkg_src(state.package, main_src)
            if norm is not None and norm not in sources:
                sources.append(norm)
    if ("srcs" not in kws and "main" not in kws and
            any(kw.arg is None for kw in call.keywords)):
        non_literal_srcs = True
    state.targets.append((f"//{state.package}:{name}", state.build_path,
                          sources, non_literal_srcs))


def _walk_quarantine_expr(expr, state):
    modified = set()
    for call in _iter_calls_postorder(expr):
        _check_quarantine_call(call, state)
        modified |= _apply_quarantine_mutating_call(call, state)
    return modified


def _walk_quarantine_stmts(stmts, state):
    modified = set()
    for stmt in stmts:
        if isinstance(stmt, ast.Expr):
            modified |= _walk_quarantine_expr(stmt.value, state)
        elif isinstance(stmt, ast.Assign):
            for target in stmt.targets:
                modified |= _walk_quarantine_expr(target, state)
            modified |= _walk_quarantine_expr(stmt.value, state)
            snap_env = dict(state.bindings)
            alias_source = None
            if isinstance(stmt.value, ast.Name):
                alias_source = stmt.value.id
            elif isinstance(stmt.value, ast.Subscript):
                alias_source = _subscript_root_name(stmt.value)
            contained = _container_ref_names(stmt.value)
            shared_gid = None
            if alias_source is not None:
                shared_gid = state.alias_group.get(alias_source)
                if shared_gid is None:
                    shared_gid = state.alloc_alias_id()
                    state.alias_group[alias_source] = shared_gid
            for target in stmt.targets:
                if isinstance(target, ast.Name):
                    tid = target.id
                    modified.add(tid)
                    state.bindings[tid] = _BoundExpr(stmt.value, snap_env)
                    state.alias_group[tid] = (
                        shared_gid if shared_gid is not None
                        else state.alloc_alias_id()
                    )
                    if contained:
                        state.contained_names[tid] = set(contained)
                    else:
                        state.contained_names.pop(tid, None)
                elif isinstance(target, ast.Subscript):
                    root = _subscript_root_name(target)
                    if root:
                        modified |= state.mark_mutated(root, include_self=True)
                        inserted = _expr_ref_names(stmt.value)
                        if inserted:
                            state.contained_names.setdefault(
                                root, set()).update(inserted)
                else:
                    for node in ast.walk(target):
                        if isinstance(node, ast.Name):
                            modified.add(node.id)
                            state.bindings[node.id] = _MUTATED
                            state.alias_group[node.id] = state.alloc_alias_id()
                            state.contained_names.pop(node.id, None)
        elif isinstance(stmt, ast.AugAssign):
            modified |= _walk_quarantine_expr(stmt.target, state)
            modified |= _walk_quarantine_expr(stmt.value, state)
            if isinstance(stmt.target, ast.Name):
                tid = stmt.target.id
                modified.add(tid)
                if (isinstance(stmt.op, (ast.Add, ast.BitOr))
                        and _is_static_value(stmt.value, state.bindings)):
                    snap_env = dict(state.bindings)
                    prev = state.bindings.get(tid, _MUTATED)
                    state.bindings[tid] = _AugBinding(
                        prev, _BoundExpr(stmt.value, snap_env),
                        is_add=isinstance(stmt.op, ast.Add),
                    )
                    modified |= state.mark_mutated(tid, include_self=False)
                    inserted = _expr_ref_names(stmt.value)
                    if inserted:
                        state.contained_names.setdefault(tid, set()).update(
                            inserted)
                else:
                    modified |= state.mark_mutated(tid, include_self=True)
            elif isinstance(stmt.target, ast.Subscript):
                root = _subscript_root_name(stmt.target)
                if root:
                    modified |= state.mark_mutated(root, include_self=True)
                    inserted = _expr_ref_names(stmt.value)
                    if inserted:
                        state.contained_names.setdefault(root, set()).update(
                            inserted)
        elif isinstance(stmt, ast.AnnAssign):
            modified |= _walk_quarantine_expr(stmt.target, state)
            if stmt.value is not None:
                modified |= _walk_quarantine_expr(stmt.value, state)
                snap_env = dict(state.bindings)
                if isinstance(stmt.target, ast.Name):
                    tid = stmt.target.id
                    modified.add(tid)
                    state.bindings[tid] = _BoundExpr(stmt.value, snap_env)
                    state.alias_group[tid] = state.alloc_alias_id()
                elif isinstance(stmt.target, ast.Subscript):
                    root = _subscript_root_name(stmt.target)
                    if root:
                        modified |= state.mark_mutated(root, include_self=True)
        elif isinstance(stmt, ast.For):
            modified |= _walk_quarantine_expr(stmt.iter, state)
            loop_state = state.clone_scope()
            for node in ast.walk(stmt.target):
                if isinstance(node, ast.Name):
                    loop_state.bindings[node.id] = _MUTATED
                    modified.add(node.id)
            inner_mod = _walk_quarantine_stmts(stmt.body, loop_state)
            inner_mod |= _walk_quarantine_stmts(stmt.orelse, loop_state)
            for name in inner_mod:
                modified |= state.mark_mutated(name, include_self=True)
        elif isinstance(stmt, ast.If):
            modified |= _walk_quarantine_expr(stmt.test, state)
            then_state = state.clone_scope()
            else_state = state.clone_scope()
            inner_mod = _walk_quarantine_stmts(stmt.body, then_state)
            inner_mod |= _walk_quarantine_stmts(stmt.orelse, else_state)
            for name in inner_mod:
                modified |= state.mark_mutated(name, include_self=True)
        elif isinstance(stmt, ast.FunctionDef):
            fn_state = state.clone_scope()
            for arg in (stmt.args.posonlyargs + stmt.args.args +
                        stmt.args.kwonlyargs):
                fn_state.bindings[arg.arg] = _MUTATED
            if stmt.args.vararg:
                fn_state.bindings[stmt.args.vararg.arg] = _MUTATED
            if stmt.args.kwarg:
                fn_state.bindings[stmt.args.kwarg.arg] = _MUTATED
            _walk_quarantine_stmts(stmt.body, fn_state)
        else:
            modified |= _walk_quarantine_expr(stmt, state)
    return modified


def _normalize_pkg_src(package, src):
    """Workspace-relative repo path for a file label in `srcs`/`main`, or None
    for an external label (`@...`) or path escaping the workspace."""
    if not src or src.startswith("@"):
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


def _todo_mentions_label(text, label):
    """True when `text` names `label` as a whole Bazel target label token."""
    pattern = re.compile(
        r"(?<![\w./:@+-])" + re.escape(label) +
        r"(?![\w/@+-]|[.:](?=[\w/@+-]))"
    )
    return pattern.search(text) is not None


def quarantined_targets(files, read):
    """[(label, BUILD path, [source paths], has_non_literal_srcs)] of targets
    tagged quarantine."""
    targets = []
    for path in files:
        if os.path.basename(path) not in ("BUILD", "BUILD.bazel"):
            continue
        tree, _ = _parse_build_file(path, read(path))
        if tree is None:
            continue
        state = _QuarantineEvalState(os.path.dirname(path), path)
        _walk_quarantine_stmts(tree.body, state)
        targets.extend(state.targets)
    return targets


def rule_lane(rule_tags):
    """The Bazel lane of a test rule from its tags (docs/TESTING.md §9)."""
    if "manual" in rule_tags:
        return "soak"
    # Fail closed: if multiple lane tags appear on one rule, take the
    # costliest (highest rank) lane.
    for lane in ("perf", "e2e", "integration", "heavy"):
        if lane in rule_tags:
            return lane
    return "fast"


def test_source_lanes(files, read):
    """{source_path: {lane, ...}} for every non-quarantined test source."""
    lanes = {}
    for path in files:
        if os.path.basename(path) in ("BUILD", "BUILD.bazel"):
            tree, _ = _parse_build_file(path, read(path))
            if tree is None:
                continue
            package = os.path.dirname(path)
            for call in _build_calls(tree):
                if not call.func.id.endswith("_test"):
                    continue
                kws = {kw.arg: kw.value for kw in call.keywords
                       if kw.arg is not None}
                has_splat = any(kw.arg is None for kw in call.keywords)
                if "tags" in kws:
                    parsed_tags = _literal_string_list(kws["tags"])
                    if parsed_tags is None:
                        # Fail closed on non-literal tags (variable, select(),
                        # list concatenation, etc.).
                        lane = "unknown"
                    else:
                        rule_tags = set(parsed_tags)
                        if "quarantine" in rule_tags:
                            continue
                        lane = rule_lane(rule_tags)
                elif has_splat:
                    # `**kwargs` may pass lane/quarantine tags dynamically.
                    lane = "unknown"
                else:
                    lane = "fast"

                rel_srcs = []
                if "srcs" in kws:
                    parsed_srcs = _literal_string_list(kws["srcs"])
                    if parsed_srcs is not None:
                        rel_srcs.extend(parsed_srcs)
                if "main" in kws:
                    main_src = _literal_string(kws["main"])
                    if main_src is not None:
                        rel_srcs.append(main_src)
                for src in rel_srcs:
                    joined = _normalize_pkg_src(package, src)
                    if joined is not None:
                        lanes.setdefault(joined, set()).add(lane)
        elif path.startswith("controller_processor/rio/src/test/cpp/"):
            lanes.setdefault(path, set()).add("fast")
        elif (path.startswith(("studio/tests/", "studio/auto/tests/")) and
              re.search(r"\.test\.tsx?$", path)):
            lanes.setdefault(path, set()).add("fast")
    return lanes


def parse_cheapest_tier(tier_text):
    """(cheapest_runnable, unknown_tokens, has_known_tier) for a
    docs/REQUIREMENTS.md "Cheapest tier" cell.

    Parenthetical qualifiers (including nested parentheses) are stripped; every
    remaining word must appear in RUNNABLE_TIERS or NON_RUNNABLE_TIERS.
    """
    stripped = tier_text
    while True:
        reduced = re.sub(r"\([^()]*\)", "", stripped)
        if reduced == stripped:
            break
        stripped = reduced
    tokens = re.findall(r"[a-z0-9]+", stripped.lower())
    runnable = [RUNNABLE_TIERS[token] for token in tokens
                if token in RUNNABLE_TIERS]
    known_non_runnable = [token for token in tokens
                          if token in NON_RUNNABLE_TIERS]
    unknown = [token for token in tokens
               if token not in RUNNABLE_TIERS
               and token not in NON_RUNNABLE_TIERS]
    cheapest = min(runnable, key=lambda item: item[1]) if runnable else None
    return cheapest, unknown, bool(runnable or known_non_runnable)


def cheapest_runnable_tier(tier_text):
    """(tier_name, max_lane_rank, max_lane_name) for the cheapest
    Bazel-runnable tier named in `tier_text`, or None if it names no
    runnable tier."""
    return parse_cheapest_tier(tier_text)[0]


def bazel_packages(files):
    packages = set()
    for path in files:
        if os.path.basename(path) not in ("BUILD", "BUILD.bazel"):
            continue
        package = os.path.dirname(path)
        parts = package.split("/")
        if package and parts[0] != "third_party" and not any(
                "testdata" in part for part in parts):
            packages.add(package)
    return packages


def tracked_directories(files):
    dirs = set()
    for path in files:
        parts = path.split("/")[:-1]
        for i in range(1, len(parts) + 1):
            dirs.add("/".join(parts[:i]))
    return dirs


def in_scope(package, scope):
    return any(package == entry or package.startswith(entry + "/")
               for entry in scope)


def parse_waivers(text, today):
    """({subject: (date, todo id, line number)}, [errors])."""
    waivers, errors = {}, []
    for number, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        fields = line.split(None, 3)
        where = f"{WAIVERS}:{number}"
        if len(fields) < 3:
            errors.append(f"{where}: want `<REQ-ID|package> <YYYY-MM-DD> "
                          f"<TODO-ID> [note]`: {line}")
            continue
        subject, date, todo_id = fields[:3]
        try:
            when = datetime.date.fromisoformat(date)
        except ValueError:
            errors.append(f"{where}: `{date}` is not a YYYY-MM-DD date")
            continue
        if when > today:
            errors.append(f"{where}: {subject} is dated in the future "
                          f"({date})")
        if subject in waivers:
            errors.append(f"{where}: {subject} is waived twice")
        waivers[subject] = (date, todo_id, number)
    return waivers, errors


def parse_unattached_baseline(text):
    """({(path, id): (count, line number)}, [errors]) from UNATTACHED."""
    baseline, errors = {}, []
    for number, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        fields = line.split()
        where = f"{UNATTACHED}:{number}"
        if (len(fields) != 3 or not REQ_ID.fullmatch(fields[1]) or
                not fields[2].isdigit() or int(fields[2]) < 1):
            errors.append(f"{where}: want `<path> <REQ-ID> <count>`: {line}")
            continue
        key = (fields[0], fields[1])
        if key in baseline:
            errors.append(f"{where}: {fields[0]} {fields[1]} is listed twice")
        baseline[key] = (int(fields[2]), number)
    return baseline, errors


def baseline_growth(current, base, renames):
    """A failure for each line of UNATTACHED (`current`, as
    `parse_unattached_baseline` gives it) that the list at the merge base
    (`base`, the same) lacks or lists with a lower count: the list only
    shrinks. `renames` maps each path git found renamed since then to its
    old path; the new path's line may carry the old path's entry, at its
    count or lower, once the old path's line is gone."""
    failures = []
    for (path, req_id), (count, number) in sorted(current.items()):
        where = f"{UNATTACHED}:{number}: {path} {req_id}"
        if (path, req_id) in base:
            was = base[(path, req_id)][0]
            if count > was:
                failures.append(
                    f"{where} lists {count} unattached tag(s), {was} at the "
                    f"base; the list only shrinks: attach the tag to the "
                    f"test case it proves (docs/TESTING.md §3)")
            continue
        old = renames.get(path)
        if (old is not None and (old, req_id) in base and
                (old, req_id) not in current and
                count <= base[(old, req_id)][0]):
            continue
        failures.append(
            f"{where} is not in the list at the base; the list only "
            f"shrinks: attach the tag to the test case it proves "
            f"(docs/TESTING.md §3)")
    return failures


def base_baseline(base):
    """(merge base, UNATTACHED's text there, {new path: old path} of the
    renames from it to the work tree) for `--base REV`; ValueError when git
    cannot say or UNATTACHED at the base is not a regular file. A merge
    base with no list holds an empty one (""), so every line a branch
    introduces fails under `--base`."""

    def git(*args):
        proc = subprocess.run(["git", *args], capture_output=True)
        if proc.returncode:
            raise ValueError(f"--base {base}: git {' '.join(args)}: "
                             f"{proc.stderr.decode(errors='replace').strip()}")
        return proc.stdout.decode(errors="replace")

    if not base or base.startswith("-"):
        raise ValueError(f"--base {base!r}: invalid revision")
    rev = git("merge-base", base, "HEAD").strip()
    ls = git("ls-tree", rev, "--", UNATTACHED).strip()
    if not ls:
        text = ""
    else:
        parts = ls.split(None, 3)
        if len(parts) < 3 or parts[1] != "blob" or parts[0] not in (
                "100644", "100755"):
            raise ValueError(
                f"--base {base}: {UNATTACHED} at {rev} is not a regular file")
        text = git("show", f"{rev}:{UNATTACHED}")
    fields = git("diff", "-M", "--name-status", "-z", rev, "--").split("\0")
    renames, i = {}, 0
    while i < len(fields) and fields[i]:
        if fields[i][:1] in "RC":
            if fields[i][0] == "R":
                renames[fields[i + 2]] = fields[i + 1]
            i += 3
        else:
            i += 2
    return rev, text, renames


def framework_ids(catalogue, frameworks, read):
    """({id: the framework catalogue holding it}, [failures]): a framework
    catalogue with no rows, duplicate IDs, or an ID in two catalogues fail."""
    owners, failures = {}, []
    for path in frameworks:
        ids, _, duplicates = parse_requirements(read(path))
        for number, req_id in duplicates:
            failures.append(f"{path}:{number}: duplicate requirement {req_id}")
        if not ids:
            failures.append(f"{path}: framework catalogue holds no "
                            f"requirement")
        for req_id in ids:
            other = REQUIREMENTS if req_id in catalogue else owners.get(req_id)
            if other:
                failures.append(f"{other}: {req_id} is also in {path}; IDs "
                                f"are one numbering across catalogues")
            owners.setdefault(req_id, path)
    return owners, failures


def trace(files, read, today, frameworks=(), base=None):
    """(failures, {id: [(path, line)]}, {id: citation}, catalogue,
    {(path, id): [line]} of tags attached to no test). `base` is
    `base_baseline`'s answer for `--base`: UNATTACHED is then held to the
    list at that merge base (`baseline_growth`)."""
    failures = []
    catalogue, scope, duplicates = parse_requirements(read(REQUIREMENTS))
    for number, req_id in duplicates:
        failures.append(
            f"{REQUIREMENTS}:{number}: duplicate requirement {req_id}")
    # A repository with no catalogue of its own has no scope table either.
    check_scope = REQUIREMENTS in files or not frameworks
    framework, errors = framework_ids(catalogue, frameworks, read)
    failures.extend(errors)
    catalogues = " or ".join(([REQUIREMENTS] if check_scope else []) +
                             list(frameworks))
    todo_text = read(TODO)
    todo_items = open_todo_items(todo_text)
    bench_headings = headings(read(BENCH))
    bringup_headings = headings(read(BRINGUP))
    waivers, errors = parse_waivers(read(WAIVERS), today)
    failures.extend(errors)

    for path in files:
        if os.path.basename(path) in ("BUILD", "BUILD.bazel"):
            _, err = _parse_build_file(path, read(path))
            if err:
                failures.append(err)

    quarantined = quarantined_targets(files, read)
    quarantined_sources = {s for _, _, sources, _ in quarantined for s in sources}
    source_lanes = test_source_lanes(files, read)
    tests = {}
    # A robot repository (one checked against a framework catalogue) only
    # reports unattached tags; talOS refuses one its baseline does not list.
    enforce_attachment = not frameworks
    baseline, errors = parse_unattached_baseline(read(UNATTACHED))
    failures.extend(errors)
    unattached, reasons, may_skip = {}, {}, {}
    for path, number, req_id, attached in find_tags(files, read, reasons,
                                                    may_skip):
        if req_id not in catalogue and req_id not in framework:
            failures.append(f"{path}:{number}: tag {req_id} is not in "
                            f"{catalogues}")
            continue
        if not attached:
            unattached.setdefault((path, req_id), []).append(number)
            if enforce_attachment and (path, req_id) not in baseline:
                why = reasons.get((path, number))
                failures.append(
                    f"{path}:{number}: tag {req_id} is not attached to a "
                    f"test" + (f" that runs ({why})" if why else "") +
                    f": put it in the comment directly above the test "
                    f"case it proves (docs/TESTING.md §3)")
                continue
        if req_id in catalogue and path not in quarantined_sources:
            tests.setdefault(req_id, []).append((path, number))
    if enforce_attachment:
        for (path, req_id), (count, number) in sorted(baseline.items()):
            found = len(unattached.get((path, req_id), ()))
            if found < count:
                failures.append(
                    f"{UNATTACHED}:{number}: {path} {req_id} lists {count} "
                    f"unattached tag(s), {found} remain; lower the count or "
                    f"delete the line")
            elif found > count:
                failures.extend(
                    f"{path}:{line}: tag {req_id} is not attached to a test "
                    f"({UNATTACHED}:{number} lists {count} in this file)"
                    for line in unattached[(path, req_id)])
        if base is not None:
            base_rev, base_text, renames = base
            base_entries, base_errors = parse_unattached_baseline(
                base_text or "")
            failures.extend(f"base {base_rev[:12]}: {err}"
                            for err in base_errors)
            failures.extend(baseline_growth(baseline, base_entries, renames))

    for label, build, _, non_literal_srcs in quarantined:
        if non_literal_srcs:
            failures.append(
                f"{build}: {label} is tagged quarantine with non-literal "
                f"srcs/main; list literal source paths so its tags can be "
                f"excluded (docs/TESTING.md §8.3)")
        entries = [text for text in todo_items.values()
                   if _todo_mentions_label(text, label)]
        raw_dates = sorted(d for text in entries for d in DATE.findall(text))
        if not raw_dates:
            failures.append(f"{build}: {label} is tagged quarantine without "
                            f"an open, dated {TODO} item naming it "
                            f"(docs/TESTING.md §8.3)")
            continue
        parsed_dates = []
        invalid_dates = []
        for raw in raw_dates:
            try:
                parsed_dates.append((datetime.date.fromisoformat(raw), raw))
            except ValueError:
                invalid_dates.append(raw)
        if invalid_dates:
            failures.append(
                f"{build}: {label}'s quarantine {TODO} item has invalid "
                f"date(s): {', '.join(invalid_dates)}")
            continue
        expiry, expiry_str = max(parsed_dates)
        if expiry < today:
            failures.append(f"{build}: {label}'s quarantine expired on "
                            f"{expiry_str}: fix or delete it "
                            f"(docs/TESTING.md §8.3)")
        elif (expiry - today).days > QUARANTINE_DAYS:
            failures.append(f"{build}: {label}'s quarantine date {expiry_str} "
                            f"is more than {QUARANTINE_DAYS} days out")

    citations = {}
    for req in catalogue.values():
        citation = cited_verification(req, todo_items, bench_headings,
                                      bringup_headings)
        if citation:
            citations[req.id] = citation
        has_todo_citation = bool(citation and citation.startswith("TODO.md "))
        # A case that may skip on a condition decided at run time counts,
        # but not alone: a row it must verify needs a case that runs.
        may_only = may_skip_only(tests.get(req.id), may_skip)
        missing_test = (req.must_verify() and
                        (req.id not in tests or may_only) and not citation)
        tier_gap_msg = None
        if req.must_verify():
            required, unknown_tiers, has_known_tier = parse_cheapest_tier(
                req.tier)
            if unknown_tiers:
                unknown_text = ", ".join(f"`{t}`" for t in unknown_tiers)
                failures.append(
                    f"{REQUIREMENTS}: {req.id} ({req.priority}, {req.area}) "
                    f"has unrecognized Cheapest tier token(s): {unknown_text} "
                    f"in `{req.tier}`")
            elif not has_known_tier:
                failures.append(
                    f"{REQUIREMENTS}: {req.id} ({req.priority}, {req.area}) "
                    f"has no recognized Cheapest tier token in `{req.tier}`")
            elif (required is not None and req.id in tests and
                  not has_todo_citation):
                tier_name, max_rank, max_lane = required
                found_lanes = set()
                for path, _ in tests[req.id]:
                    found_lanes.update(source_lanes.get(path, {"unknown"}))
                min_rank = min(LANE_RANK.get(lane, UNKNOWN_LANE_RANK)
                               for lane in found_lanes)
                if min_rank > max_rank:
                    lanes_text = ", ".join(sorted(found_lanes))
                    files_text = ", ".join(sorted({p for p, _ in tests[req.id]}))
                    tier_gap_msg = (
                        f"{REQUIREMENTS}: {req.id} ({req.priority}, {req.area}) "
                        f"requires cheapest tier `{tier_name}` (lane <= `{max_lane}`), "
                        f"but only has tagged tests in: {lanes_text} ({files_text}); "
                        f"add a test at or below `{tier_name}` "
                        f"(docs/TESTING.md §2, §3)")
        gap = missing_test or (tier_gap_msg is not None)
        waiver = waivers.pop(req.id, None)
        if gap and not waiver:
            if missing_test and may_only:
                path, number = tests[req.id][0]
                failures.append(
                    f"{REQUIREMENTS}: {req.id} ({req.priority}, {req.area}) "
                    f"has tagged tests only on cases that may skip at run "
                    f"time ({path}:{number}: {may_skip[(path, number)]}); "
                    f"tag a case that runs whatever the host, or cite an open "
                    f"TODO.md item or bench section (docs/TESTING.md §3)")
            elif missing_test:
                failures.append(
                    f"{REQUIREMENTS}: {req.id} ({req.priority}, {req.area}) has "
                    f"no tagged test and cites no open TODO.md item or bench "
                    f"section; tag the test that proves it (docs/TESTING.md §3)")
            else:
                failures.append(tier_gap_msg)
        elif waiver and not gap:
            why = ("needs no test by this check" if not req.must_verify() else
                   "now has a tagged test at or below its cheapest tier "
                   "or a cited verification")
            failures.append(f"{WAIVERS}:{waiver[2]}: stale waiver: {req.id} "
                            f"{why}; delete the line")

    packages = bazel_packages(files) if check_scope else set()
    for package in sorted(packages):
        waiver = waivers.pop(package, None)
        if not in_scope(package, scope) and not waiver:
            failures.append(f"{REQUIREMENTS}: package {package} is missing "
                            f"from the package scope table "
                            f"(docs/DESIGN.md §6)")
        elif waiver and in_scope(package, scope):
            failures.append(f"{WAIVERS}:{waiver[2]}: stale waiver: package "
                            f"{package} is in the scope table; delete the "
                            f"line")
    directories = tracked_directories(files)
    for entry in sorted(set(scope)):
        if entry not in directories:
            failures.append(f"{REQUIREMENTS}: package scope entry `{entry}` "
                            f"names no tracked directory")

    for subject, (_, _, number) in sorted(waivers.items()):
        failures.append(f"{WAIVERS}:{number}: {subject} is neither a "
                        f"catalogue requirement nor a Bazel package")
    for subject, (_, todo_id, number) in sorted(
            parse_waivers(read(WAIVERS), today)[0].items()):
        if todo_id not in todo_items:
            failures.append(f"{WAIVERS}:{number}: {subject}'s {todo_id} is "
                            f"not an open {TODO} item")
    return failures, tests, citations, catalogue, unattached, may_skip


def may_skip_only(tagged, may_skip):
    """Whether every one of the tagged `(path, line)`s is on a case that may
    skip at run time (`find_tags`' `may_skip`)."""
    return bool(tagged) and all(tag in may_skip for tag in tagged)


def check(files, read, today, out=sys.stdout, frameworks=(), base=None):
    """Prints each failure; returns how many there were."""
    failures, tests, _, catalogue, unattached, may_skip = trace(
        files, read, today, frameworks, base)
    for failure in failures:
        print(failure, file=out)
    listed = [f"{path}:{line} {req_id}"
              for (path, req_id), lines in sorted(unattached.items())
              for line in lines]
    if listed:
        where = (f"listed in {UNATTACHED}" if not frameworks else
                 "reported only in a robot repository")
        print(f"trace: {len(listed)} tag(s) not attached to a test "
              f"({where}; docs/TESTING.md §3):", file=out)
        for entry in listed:
            print(f"    {entry}", file=out)
    if not failures:
        waived = len(parse_waivers(read(WAIVERS), today)[0])
        print(f"trace: {len(catalogue)} requirements, {len(tests)} with "
              f"tagged tests, {waived} waived; cheapest tier enforced; "
              f"{len(may_skip)} tag line(s) on cases that may skip at run "
              f"time (--report marks them)" +
              "".join(f"; tags of {path} accepted" for path in frameworks),
              file=out)
    if not frameworks:
        note = (f"compared with the list at {base[0][:12]}" if base else
                "not compared with a base (no --base)")
        print(f"trace: {UNATTACHED} {note}", file=out)
    return len(failures)


def report(files, read, today, out=sys.stdout, frameworks=()):
    failures, tests, citations, catalogue, _, may_skip = trace(
        files, read, today, frameworks)
    for req in catalogue.values():
        print(f"{req.id} {req.priority} [{req.tier}]" +
              (" (every tagged case may skip)"
               if may_skip_only(tests.get(req.id), may_skip) else ""),
              file=out)
        for path, number in tests.get(req.id, []):
            why = may_skip.get((path, number))
            print(f"    {path}:{number}" + (f" (may skip: {why})" if why
                                            else ""), file=out)
        if req.id in citations:
            print(f"    cites {citations[req.id]}", file=out)
        if req.id not in tests and req.id not in citations:
            print("    (none)", file=out)
    for failure in failures:
        print(f"FAIL {failure}", file=out)


def tracked_files():
    """git's tracked files; outside a git work tree (a repository new_robot
    has just written), every file but Bazel's output links, hidden
    directories and what .bazelignore names."""
    try:
        inside = subprocess.run(["git", "rev-parse", "--is-inside-work-tree"],
                                capture_output=True).returncode == 0
    except OSError:
        inside = False
    if inside:
        listing = subprocess.run(["git", "ls-files", "-z"],
                                 capture_output=True, check=True).stdout
        return [path for path in listing.decode().split("\0") if path]
    ignored = {line.strip().rstrip("/") for line in
               read_file(".bazelignore").splitlines()
               if line.strip() and not line.startswith("#")}
    files = []
    for top, dirs, names in os.walk("."):
        top = os.path.relpath(top)
        dirs[:] = sorted(
            d for d in dirs if not d.startswith((".", "bazel-")) and
            os.path.normpath(os.path.join(top, d)) not in ignored)
        files.extend(os.path.normpath(os.path.join(top, name))
                     for name in sorted(names))
    return files


def read_file(path):
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return f.read()
    except (FileNotFoundError, IsADirectoryError):
        return ""


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true")
    mode.add_argument("--report", action="store_true")
    parser.add_argument("--framework-catalogue", action="append", default=[],
                        metavar="PATH")
    parser.add_argument("--talos-catalogue", action="store_true")
    parser.add_argument("--root-of", metavar="FILE")
    parser.add_argument("--base", metavar="REV",
                        help=f"hold {UNATTACHED} to its merge base with REV")
    args = parser.parse_args()
    frameworks = [os.path.abspath(p) for p in args.framework_catalogue]
    if args.talos_catalogue:
        talos = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        frameworks.append(os.path.join(talos, REQUIREMENTS))
    if args.root_of:
        os.chdir(os.path.dirname(os.path.realpath(args.root_of)))
    files, today = tracked_files(), datetime.date.today()
    if args.report:
        report(files, read_file, today, frameworks=frameworks)
        return 0
    base = None
    if args.base is not None and not frameworks:
        try:
            base = base_baseline(args.base)
        except ValueError as error:
            print(f"trace: {error}", file=sys.stderr)
            return 1
    return 1 if check(files, read_file, today, frameworks=frameworks,
                      base=base) else 0


if __name__ == "__main__":
    sys.exit(main())
