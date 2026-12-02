"""Checks node tests against the node test matrix (docs/TESTING.md §7).

    bazel run //tools:check_node_matrix -- [PATH...]
    python3 tools/check_node_matrix.py --baseline tools/check_node_matrix_baseline.txt

Each PATH is a node test file (`*_test.cc`, `*_test.py`) or a directory,
relative to the workspace. With none it checks every node package under
examples, tools/scaffold_testdata and each in-tree robot's root (a
top-level directory holding main_processor/configuration/robot.toml, as
`new_robot` writes it: bench, and any robot it generated; the rule is
check_layers.robot_roots over `git ls-files`, which must list something),
and every package a config's manifest (`*_manifest.bzl` `NODES`) under them
launches, such as //talOS/teleop and //talOS/telemetry. A node package is a directory whose
BUILD file declares a node (talos_cc_node, talos_py_node,
talos_cc_shared_node). Each of its test files in the language of its nodes (a
Python test of a C++ node tests the binding), or each file given, is checked
for the cases its role requires, by the matrix's names (Python:
test_<snake_case>). A test counts only when it asserts and is not skipped:
the part of it that runs (up to an unconditional return) holds an assertion
(C++: an `EXPECT_*`/`ASSERT_*` macro, `FAIL`, `ADD_FAILURE`; Python: an
`assert`, an `assert*` or `fail` call, `raises`) or calls a function defined
in the same file that does, matched by name; and nothing disables it (C++:
`DISABLED_`, `#if 0`) or always skips it (C++: a `GTEST_SKIP` in a statement
that runs whenever the body does, directly, through a function of the file,
or in its fixture's or a base fixture's SetUp; Python: a skip decorator on it
or its class, or a skip in it, in a function of the file it calls, or in its
class's setUp). An assertion of a literal truth (`EXPECT_TRUE(true)`,
`ASSERT_FALSE(0)`, `assert True`, `assertTrue(True)`) is no assertion.
Not seen: assertions only in another file's helpers; an assertion that
cannot fail in any other way (`EXPECT_EQ(1, 1)`); and one after a
conditional return (`if (x) return;`), which counts though it may never
run. The lint narrows a test that proves nothing to these; whether a case
asserts what the matrix asks is for review. The role comes from the
package's non-test sources and its configs, the stricter of the two:

- actuator: a TOML config in the workspace runs the package's node with a
  motor, digital output or PWM output (`[motors.*]`, `[digital_outputs.*]`,
  `[pwm_outputs.*]` in its subsystem file, that file's or the entry's
  `defaults` file, a `[subsystems.<name>]` table or a `[[subsystems]]`
  entry after the config's `include`s; the node resolved as config load
  resolves it, from either file's `[subsystem]` header or top level, the
  entry's `node` winning), or its sources construct a Motor, DigitalOutput or
  PwmOutput (`talos::`, `talos.`, `using namespace talos;`, a namespace
  alias of talos, `using talos::Motor;`), or a talOS/mechanisms block that
  owns a Motor (PositionMechanism, VelocityMechanism, RollerWithSensor);
- producer: otherwise it writes target lanes (TargetLane, OperatorArming,
  detail::TargetAccess);
- observer: otherwise;
- hosted: a Python package whose nodes are only `talos.cpp_node` wrappers,
  which is checked in the C++ package it hosts, so it requires no case.

A package whose node rules all set `testonly = True` is a test fixture: no
robot's bundle can carry it, since Bazel refuses a target that is not
testonly depending on one. It is skipped with a `[fixture]` row saying so.
A package with one ordinary node rule is checked.

Comments in the test file, each on its own line (`//` in C++, `#` in Python):

- `matrix: n/a <case>[, <case>] (reason)`: those cases do not apply.
- `matrix: role <role> (reason)`: overrides the inferred role. An actuator
  stays an actuator, and `hosted` is refused in a file that defines tests.
- `matrix: parity <case> <C++ test file> "<step>"[, "<step>"]` (Python
  only): the C++ twin's test file, beside this one, carries the case, and
  this file's `talos.parity` scenario runs the Python node through the
  named steps, compared with the C++ node. It is accepted only when this
  file calls `assert_same_behaviour` in a test that is not skipped (no
  skip decorator on it or its class, no skipTest in it), the C++ file has
  the case as a test, and each step names a step of the scenario that call
  runs (a list literal, or a name assigned one in the calling function, an
  enclosing one or the module, resolved as Python does, read with `ast`).
  A call in a skipped test, or whose scenario is not such a literal (one
  built from another), counts no steps. Whether that step exercises the
  case is for review.
  Several lines may claim one case; their steps add up. Cases 9 and 12
  cannot be claimed: a parity run compares neither construction nor
  allocation. A claim that does not hold fails, naming the case.

Case 12 never applies to a Python node. Prints one row per test file, then
each missing case or bad comment; exits 1 when there is any, 2 on a bad
argument.

`--baseline FILE` (relative to the workspace) lists cases known to be
missing, one test file (or node package without one) per line:
`<path> <case> [<case>...]`, `#` starting a comment. A missing case it lists
is not a failure; a missing case it does not list is, and so is a listed
case that is no longer missing, or a listed path that no longer exists, so
the baseline only shrinks. CI runs it this way.
"""

import argparse
import ast
import os
import re
import sys
import tomllib

try:  # under Bazel the workspace root is on sys.path
    from tools import check_layers
except ModuleNotFoundError:  # python3 tools/<script>.py: tools/ is sys.path[0]
    import check_layers

# Roots that hold node packages but no robot; every in-tree robot's root
# (check_layers.robot_roots) is checked besides them.
NON_ROBOT_ROOTS = ("examples", "tools/scaffold_testdata")

# Case number -> name, per role. The observer's stale-input case takes the
# number of the actuator's stale case.
CASES = {
    "actuator": {
        1: "DrivesAtALiveLane",
        2: "DisabledRobotGoesNeutral",
        3: "StaleLaneGoesNeutral",
        4: "ReleasedLaneGoesNeutral",
        5: "NeverSentGoesNeutral",
        6: "DriverStationLossGoesNeutral",
        7: "DisconnectedFeedbackGoesNeutral",
        8: "NonFiniteDemandGoesNeutral",
        9: "BadParameterFailsConstruction",
        10: "OtherModesLaneIsIgnored",
        11: "EarlierGenerationTargetIsIgnored",
        12: "UpdateDoesNotAllocate",
    },
    "producer": {
        1: "SendsAtALiveInput",
        2: "DisabledRobotReleasesItsLanes",
        6: "DriverStationLossReleasesItsLanes",
        9: "BadParameterFailsConstruction",
        11: "NewGenerationDisarms",
        12: "UpdateDoesNotAllocate",
    },
    "observer": {
        1: "PublishesFromALiveInput",
        3: "StaleInputClearsValidity",
        9: "BadParameterFailsConstruction",
        12: "UpdateDoesNotAllocate",
    },
    "hosted": {},
}
# Not a role: a package of testonly nodes only (is_fixture), skipped.
FIXTURE = "fixture"
PYTHON_EXEMPT = {12: "a Python tick allocates in the interpreter"}
CELL = {"present": "ok", "n/a": "na", "parity": "pa",
        "missing": "MISSING"}

NODE_RULE_LANG = {
    "talos_cc_node": "cpp",
    "talos_py_node": "py",
    "talos_cc_shared_node": "cpp",
}
NODES = re.compile(r"^NODES = \[(.*?)\]", re.MULTILINE | re.DOTALL)
LABEL = re.compile(r'"//([^:"]*):[^"]*"')
ACTUATORS = r"(?:Motor|DigitalOutput|PwmOutput)"
MECHANISMS = r"(?:PositionMechanism|VelocityMechanism|RollerWithSensor)"
ACTUATOR = (
    re.compile(rf"\btalos(?:::|\.(?:devices\.)?){ACTUATORS}\b"),
    # A talOS/mechanisms block constructs its Motor inside the library.
    re.compile(rf"\btalos(?:::mechanisms::|\.mechanisms\.){MECHANISMS}\b"),
    # Python: from talos import Motor / from talos.devices import (Motor, ...)
    re.compile(rf"(?:^|;)[ \t]*from\s+talos(?:\.devices)?\s+import\s+"
               rf"(?:\([^)]*|[^\n(]*)\b{ACTUATORS}\b", re.MULTILINE),
    # Python: from talos.mechanisms import PositionMechanism / (...)
    re.compile(rf"(?:^|;)[ \t]*from\s+talos\.mechanisms\s+import\s+"
               rf"(?:\([^)]*|[^\n(]*)\b{MECHANISMS}\b", re.MULTILINE),
)
PRODUCER = re.compile(r"\b(?:TargetLane|OperatorArming|TargetAccess)\b")
HOSTED = re.compile(r"\btalos\.cpp_node\(")
CLASS = re.compile(r"^class\s", re.MULTILINE)
# Directives are whole-line comments, so a string or docstring that quotes
# one is not read as one.
ROLE = re.compile(r"^[ \t]*(?://|#)[ \t]*matrix:[ \t]*role[ \t]+(\w+)(.*)$",
                  re.MULTILINE)
NOT_APPLICABLE = re.compile(
    r"^[ \t]*(?://|#)[ \t]*matrix:[ \t]*n/a[ \t]+(\d+(?:[ \t]*,[ \t]*\d+)*)"
    r"(.*)$", re.MULTILINE)
PARITY = re.compile(r"^[ \t]*#[ \t]*matrix:[ \t]*parity\b(.*)$",
                    re.MULTILINE)
PARITY_CLAIM = re.compile(
    r"^[ \t]+(\d+)[ \t]+([\w./-]+\.cc)[ \t]+"
    r"(\"[^\"]+\"(?:[ \t]*,[ \t]*\"[^\"]+\")*)[ \t]*$")
# A parity run compares the listed topics and outputs at every tick (each
# boundary of the node's period) and at each step's end (talos.parity), not
# a constructor or an allocation count.
NOT_PARITY = {9: "construction", 12: "allocation"}
CC_TEST = re.compile(r"^\s*TEST(?:_F|_P)?\(\s*(\w+)\s*,\s*(\w+)\s*\)\s*\{",
                     re.MULTILINE)
# What makes a C++ test assert: a gtest assertion (EXPECT_EQ, ASSERT_THAT,
# EXPECT_DEATH, ...) or an explicit failure.
CC_ASSERTION = re.compile(r"\b(?:(?:EXPECT|ASSERT)_[A-Z_]+|FAIL|ADD_FAILURE"
                          r"(?:_AT)?)\s*\(")
# An assertion of a literal truth, which cannot fail: no assertion at all.
CC_LITERAL_TRUTH = re.compile(
    r"\b(?:EXPECT|ASSERT)_(?:TRUE\s*\(\s*(?:true|1)|FALSE\s*\(\s*(?:false|0))"
    r"\s*\)")
CC_SKIP = re.compile(r"\bGTEST_SKIP\s*\(")
CC_RETURN = re.compile(r"\breturn\b")
CC_CALL = re.compile(r"\b([A-Za-z_]\w*)\s*\(")
# A function or member function defined in the file (its name, then its
# parameter list, qualifiers and body), or a lambda bound to a name.
CC_FUNCTION = re.compile(
    r"\b([A-Za-z_]\w*)\s*\((?:[^(){};]|\([^(){};]*\))*\)"
    r"(?:\s*(?:const|noexcept|override|final|&|&&))*"
    r"(?:\s*->\s*[\w:<>,\s*&]+?)?\s*\{"
    r"|\b([A-Za-z_]\w*)\s*=\s*\[[^\]]*\]\s*"
    r"(?:\((?:[^(){};]|\([^(){};]*\))*\))?[^{;=]*\{")
CC_CLASS = re.compile(r"\b(?:class|struct)\s+(\w+)\s*(?:final\s*)?"
                      r"(?::\s*([^{;]*))?\{")
CC_SET_UP = re.compile(r"\bSetUp(?:TestSuite|TestCase)?\s*\(\s*\)[^{;]*\{")
CC_KEYWORDS = frozenset({"if", "for", "while", "switch", "catch", "return",
                         "sizeof", "TEST", "TEST_F", "TEST_P"})
# A statement that runs only under a condition starts with one of these.
CC_CONDITIONAL = re.compile(r"^(?:if|else|for|while|switch|case|default|do)"
                            r"\b")
# ... unless the condition is a literal truth.
CC_ALWAYS = re.compile(r"^if\s*(?:constexpr\s*)?\(\s*(?:true|1)\s*\)\s*$")
CC_PREPROCESSOR = re.compile(r"^[ \t]*#[ \t]*(if|ifdef|ifndef|elif|else|"
                             r"endif)\b(.*)$")
# A Python test asserts with an assert statement, a unittest assertion
# (assertEqual, assertRaises, ...), talos.parity's assert_same_behaviour,
# fail(), or pytest.raises.
PY_ASSERTION_CALL = re.compile(r"^(?:assert\w*|fail|raises)$")
PY_TEST = re.compile(r"^\s*def\s+(test_\w+)\s*\(", re.MULTILINE)


class MatrixError(Exception):
    """A test file's matrix comments cannot be honoured."""


def snake(name):
    """DrivesAtALiveLane -> drives_at_a_live_lane."""
    return re.sub(r"(?<!^)(?=[A-Z])", "_", name).lower()


def language(path):
    return "py" if path.endswith(".py") else "cpp"


def reason(text):
    """The reason a directive gives after its operands, or ''."""
    return text.strip().lstrip("(-:–—").rstrip(")").strip()


TALOS_IMPORT_ALIAS = re.compile(
    r"(?:^|;)[ \t]*import\s+(?:[\w.]+(?:\s+as\s+\w+)?\s*,\s*)*"
    r"talos(?:\.(?:devices|mechanisms))?\s+as\s+(\w+)\b",
    re.MULTILINE,
)
TALOS_SUBMODULE_IMPORT = re.compile(
    r"(?:^|;)[ \t]*from\s+talos\s+import\s+"
    r"(?:\([^)]*|[^\n(]*)\b(devices|mechanisms)(?:\s+as\s+(\w+))?\b",
    re.MULTILINE,
)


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
        if ch.isdigit() and (i == 0 or not (text[i - 1].isalnum() or text[i - 1] == "_")):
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


def _strip_dead_preprocessor(text):
    """Blanks the lines an `#if 0` (or `#if false`) excludes, `#else`
    branches kept, preserving newlines. Other conditions are kept whole:
    which way they go depends on the build."""
    out, stack = [], []  # stack: (this branch dead, the #if was dead)
    for line in text.split("\n"):
        directive = CC_PREPROCESSOR.match(line)
        dead = any(branch for branch, _ in stack)
        if directive:
            kind, rest = directive.group(1), directive.group(2).strip()
            if kind.startswith("if"):
                never = kind == "if" and rest in ("0", "false")
                stack.append((never, never))
            elif stack and kind == "endif":
                stack.pop()
            elif stack:  # #else and #elif follow a dead #if 0 branch
                _, never = stack[-1]
                stack[-1] = (False if never else stack[-1][0], never)
            out.append("")
            continue
        out.append("" if dead else line)
    return "\n".join(out)


def _block_end(text, start):
    """The index just past the `}` closing the `{` at `start - 1`."""
    depth, i = 1, start
    while i < len(text) and depth:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return i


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
    for i in range(position):
        ch = body[i]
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
        elif ch == ";" and parens == 0:
            statement = i + 1
    return parens == 0 and all(blocks) and plain(body[statement:position])


def _first_unconditional(body, pattern):
    """The position of the first match of `pattern` in `body` that runs
    whenever the body runs, or None."""
    return next((m.start() for m in pattern.finditer(body)
                 if _unconditional(body, m.start())), None)


def _cpp_functions(text):
    """{name: [body]} of the functions, member functions and named lambdas
    `text` (comments and strings stripped) defines."""
    functions = {}
    for match in CC_FUNCTION.finditer(text):
        name = match.group(1) or match.group(2)
        if name in CC_KEYWORDS:
            continue
        functions.setdefault(name, []).append(
            text[match.end():_block_end(text, match.end()) - 1])
    return functions


def _live(body):
    """The part of `body` that runs: up to its first unconditional return."""
    end = _first_unconditional(body, CC_RETURN)
    return body if end is None else body[:end]


def _cpp_skips_and_asserts(functions):
    """({names that always skip}, {names that assert}) among `functions`:
    a function skips when its body takes a GTEST_SKIP, or calls a function
    that skips, unconditionally; it asserts when the part of it that runs
    holds an assertion or a call of a function that asserts, by name, to a
    fixed point."""
    skips, asserts = set(), set()
    changed = True
    while changed:
        changed = False
        for name, bodies in functions.items():
            for body in bodies:
                if name not in skips and _skips(body, skips):
                    skips.add(name)
                    changed = True
                if name not in asserts and _asserts(body, asserts):
                    asserts.add(name)
                    changed = True
    return skips, asserts


def _skips(body, skips):
    if _first_unconditional(body, CC_SKIP) is not None:
        return True
    return any(m.group(1) in skips and _unconditional(body, m.start())
               for m in CC_CALL.finditer(body))


def _asserts(body, asserts):
    body = _live(body)
    body = CC_LITERAL_TRUTH.sub("", body)
    return bool(CC_ASSERTION.search(body)) or any(
        m.group(1) in asserts for m in CC_CALL.finditer(body))


def _skipped_fixtures(text, skips):
    """Fixture classes whose SetUp (or SetUpTestSuite) always skips, or
    that derive from one that does: every TEST_F of theirs skips."""
    bases, skipped = {}, set()
    for match in CC_CLASS.finditer(text):
        name = match.group(1)
        bases[name] = re.findall(r"(\w+)\s*(?:<[^>]*>)?\s*(?:,|$)",
                                 match.group(2) or "")
        body = text[match.end():_block_end(text, match.end()) - 1]
        for set_up in CC_SET_UP.finditer(body):
            if _skips(body[set_up.end():
                           _block_end(body, set_up.end()) - 1], skips):
                skipped.add(name)
    changed = True
    while changed:
        changed = False
        for name, parents in bases.items():
            if name not in skipped and skipped & set(parents):
                skipped.add(name)
                changed = True
    return skipped


def _cpp_test_names(text):
    """The C++ tests `text` defines that assert something: the part of the
    body that runs holds a gtest assertion or calls a function of the file
    that asserts (_cpp_skips_and_asserts). A test is not counted, as a
    skipped Python test is not, when it is disabled (DISABLED_, or in an
    `#if 0`), or always skips: its body takes a GTEST_SKIP, or calls a
    function of the file that does, in a statement that runs whenever the
    body runs, or its fixture's SetUp does."""
    text = _strip_dead_preprocessor(_strip_cpp_comments_and_strings(text))
    skips, asserts = _cpp_skips_and_asserts(_cpp_functions(text))
    skipped_fixtures = _skipped_fixtures(text, skips)
    names = set()
    for match in CC_TEST.finditer(text):
        suite, name = match.group(1), match.group(2)
        body = text[match.end():_block_end(text, match.end()) - 1]
        if (suite.startswith("DISABLED_") or name.startswith("DISABLED_")
                or suite in skipped_fixtures or _skips(body, skips)
                or not _asserts(body, asserts)):
            continue
        names.add(name)
    return names


def _python_test_names(text):
    """The Python `test_*` functions and methods `text` defines that assert
    something and are not skipped. A test asserts when the part of it that
    runs (up to a `return` among its own statements) holds an assert
    statement, an assertion call (PY_ASSERTION_CALL) or a call of a function
    of the file that asserts, by name, to a fixed point. It is skipped by a
    skip decorator on it or its class, a skip call or `raise SkipTest` in
    it or in a function of the file it calls, or in its class's setUp or
    setUpClass. A def inside a docstring is no test."""
    text = text.removeprefix("\ufeff")
    try:
        tree = ast.parse(text)
    except SyntaxError as error:
        raise MatrixError(f"cannot parse the file: {error}") from error
    functions = {}
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            functions.setdefault(node.name, []).append(node)

    def live(fn):
        """Nodes of `fn` that run: its statements before its first
        top-level return, outside nested functions and classes."""
        for stmt in fn.body:
            if isinstance(stmt, ast.Return):
                break
            yield stmt
            if not isinstance(stmt, (*FUNCTION, ast.ClassDef)):
                yield from own_nodes(stmt)

    skips, asserts = set(), set()

    def skipping(fn):
        return any(_is_skip_node(n) or (isinstance(n, ast.Call)
                                        and callee(n) in skips)
                   for n in live(fn))

    def literal_truth(node):
        """`assert True`, `assertTrue(1)`, `assertFalse(False)`: an
        assertion of a constant, which cannot fail."""
        if isinstance(node, ast.Assert):
            return (isinstance(node.test, ast.Constant)
                    and bool(node.test.value))
        if not isinstance(node, ast.Call) or callee(node) not in (
                "assertTrue", "assertFalse"):
            return False
        args = node.args
        return (len(args) == 1 and isinstance(args[0], ast.Constant)
                and bool(args[0].value) == (callee(node) == "assertTrue"))

    def asserting(fn):
        return any(not literal_truth(n) and (isinstance(n, ast.Assert) or (
            isinstance(n, ast.Call) and (
                PY_ASSERTION_CALL.match(callee(n) or "")
                or callee(n) in asserts))) for n in live(fn))

    changed = True
    while changed:
        changed = False
        for name, fns in functions.items():
            if name not in skips and any(skipping(fn) for fn in fns):
                skips.add(name)
                changed = True
            if name not in asserts and any(asserting(fn) for fn in fns):
                asserts.add(name)
                changed = True
    names = set()

    def is_skipped_scope(node):
        return any(callee(d) in SKIPS for d in getattr(node, "decorator_list", ()))

    def set_up_skips(cls):
        return any(isinstance(s, (ast.FunctionDef, ast.AsyncFunctionDef))
                   and s.name in ("setUp", "setUpClass") and skipping(s)
                   for s in cls.body)

    def has_skip_call(fn):
        return any(_is_skip_node(n) or (isinstance(n, ast.Call)
                                        and callee(n) in skips)
                   for n in own_nodes(fn))

    def collect(body, class_skipped=False):
        for stmt in body:
            if isinstance(stmt, ast.ClassDef):
                collect(stmt.body, class_skipped or is_skipped_scope(stmt)
                        or set_up_skips(stmt))
            elif isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef)):
                if not stmt.name.startswith("test_"):
                    continue
                if class_skipped or is_skipped_scope(stmt) or has_skip_call(stmt):
                    continue
                if asserting(stmt):
                    names.add(stmt.name)

    collect(tree.body)
    return names


CC_USING_NAMESPACE = re.compile(r"\busing\s+namespace\s+(?:::)?talos"
                                r"(?:\s*::\s*mechanisms)?\s*;")
CC_USING_DECLARATION = re.compile(
    rf"\busing\s+(?:::)?talos\s*::\s*(?:mechanisms\s*::\s*)?"
    rf"(?:{ACTUATORS}|{MECHANISMS})\s*;")
CC_NAMESPACE_ALIAS = re.compile(r"\bnamespace\s+(\w+)\s*=\s*(?:::)?talos"
                                r"(?:\s*::\s*mechanisms)?\s*;")


def infer_role(sources):
    """The role of a node package from the text of its non-test sources."""
    sources = [text.removeprefix("\ufeff") for text in sources]
    if any(p.search(text) for p in ACTUATOR for text in sources):
        return "actuator"
    for text in sources:
        # C++ that names the device without `talos::` in front.
        if CC_USING_DECLARATION.search(text) or (
                CC_USING_NAMESPACE.search(text) and
                re.search(rf"\b(?:{ACTUATORS}|{MECHANISMS})\b", text)):
            return "actuator"
        for alias in CC_NAMESPACE_ALIAS.findall(text):
            if re.search(rf"\b{re.escape(alias)}\s*::\s*(?:mechanisms\s*::\s*)?"
                         rf"(?:{ACTUATORS}|{MECHANISMS})\b", text):
                return "actuator"
    for text in sources:
        for alias in TALOS_IMPORT_ALIAS.findall(text):
            if re.search(
                    rf"\b{re.escape(alias)}\."
                    rf"(?:(?:devices\.)?{ACTUATORS}"
                    rf"|(?:mechanisms\.)?{MECHANISMS})\b",
                    text):
                return "actuator"
        for submod, alias in TALOS_SUBMODULE_IMPORT.findall(text):
            name = alias or submod
            symbols = ACTUATORS if submod == "devices" else MECHANISMS
            if re.search(rf"\b{re.escape(name)}\.{symbols}\b", text):
                return "actuator"
    if any(PRODUCER.search(text) for text in sources):
        return "producer"
    if any(HOSTED.search(text) for text in sources) and not any(
            CLASS.search(text) for text in sources):
        return "hosted"
    return "observer"


FUNCTION = (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)
# unittest's skip decorators, TestCase.skipTest and SkipTest exception, plus
# pytest's skip marks and pytest.skip.
SKIPS = {"skip", "skipIf", "skipUnless", "skipif", "skipTest", "SkipTest"}


def _is_skip_node(node):
    """True for a skip helper/exception call or a bare `raise SkipTest`."""
    if isinstance(node, ast.Call) and callee(node) in SKIPS:
        return True
    if isinstance(node, ast.Raise) and node.exc is not None:
        return callee(node.exc) == "SkipTest"
    return False


def callee(node):
    """The name a call or decorator calls (`unittest.skip(...)` -> skip)."""
    node = node.func if isinstance(node, ast.Call) else node
    return getattr(node, "attr", getattr(node, "id", None))


def own_nodes(scope):
    """The nodes of a function's or module's body outside any function or
    class defined in it."""
    pending = list(ast.iter_child_nodes(scope))
    while pending:
        node = pending.pop()
        yield node
        if not isinstance(node, (*FUNCTION, ast.ClassDef)):
            pending.extend(ast.iter_child_nodes(node))


def binding(scope, name, before):
    """How `scope` (a function or the module) binds `name`: None when it
    does not, else the list literal its last assignment before line
    `before` gives it, or False when that is not readable (a parameter, a
    non-assignment binding or a non-literal value)."""
    if isinstance(scope, FUNCTION):
        args = scope.args
        if name in {a.arg for a in (*args.posonlyargs, *args.args,
                                    *args.kwonlyargs, args.vararg,
                                    args.kwarg) if a}:
            return False
    bound = []
    for node in own_nodes(scope):
        if isinstance(node, ast.Name) and node.id == name and isinstance(
                node.ctx, ast.Store):
            bound.append(node)
    if not bound:
        return None
    values = {}
    for node in own_nodes(scope):
        if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == name
                for t in node.targets):
            values[node.lineno] = node.value
    # Module-level names are read when the test runs, after the module.
    lines = [n.lineno for n in bound
             if not isinstance(scope, FUNCTION) or n.lineno < before]
    if not lines:
        return False
    value = values.get(max(lines))
    return value if isinstance(value, (ast.List, ast.Tuple)) else False


def scenario_steps(text):
    """The step names of the scenarios `text` passes to
    assert_same_behaviour (its fifth argument or `scenario=`): a list
    literal there, or a name the calling function, an enclosing one or the
    module last assigned one, resolved as Python does; None when the file
    has no such call. Returned with [why] for each call whose steps it
    does not count: one in a skipped test (a skip decorator on it or its
    class, or a skipTest call in it), whose steps never run, and one whose
    scenario is no such literal (built from another, say), whose steps
    cannot be read."""
    try:
        tree = ast.parse(text.removeprefix("\ufeff"))
    except SyntaxError as error:
        raise MatrixError(f"cannot parse the file: {error}")
    parents = {child: node for node in ast.walk(tree)
               for child in ast.iter_child_nodes(node)}
    steps, unread = None, []
    for call in ast.walk(tree):
        if not (isinstance(call, ast.Call)
                and callee(call) == "assert_same_behaviour"):
            continue
        enclosing = []
        node = call
        while node in parents:
            node = parents[node]
            enclosing.append(node)
        steps = steps or set()
        skipped = [node for scope in enclosing
                   for node in getattr(scope, "decorator_list", ())
                   if callee(node) in SKIPS]
        skipped += [node for scope in enclosing
                    if isinstance(scope, FUNCTION)
                    for node in own_nodes(scope)
                    if _is_skip_node(node)]
        if skipped:
            unread.append(f"line {call.lineno} is in a test skipped at line "
                          f"{min(n.lineno for n in skipped)}")
            continue
        scenario = next((k.value for k in call.keywords
                         if k.arg == "scenario"),
                        call.args[4] if len(call.args) > 4 else None)
        if isinstance(scenario, ast.Name):
            name, scenario = scenario.id, None
            for scope in [s for s in enclosing
                          if isinstance(s, (*FUNCTION, ast.Module))]:
                if (found := binding(scope, name, call.lineno)) is not None:
                    scenario = found or None
                    break
        if not isinstance(scenario, (ast.List, ast.Tuple)):
            unread.append(f"line {call.lineno}'s scenario is not a list "
                          f"literal or a name the test or its module "
                          f"assigns one")
            continue
        steps.update(step.elts[0].value for step in scenario.elts
                     if isinstance(step, ast.Tuple) and step.elts
                     and isinstance(step.elts[0], ast.Constant)
                     and isinstance(step.elts[0].value, str))
    return steps, unread


def parity_claims(text, role, sibling):
    """{case: detail} from a Python test's `matrix: parity` comments, each
    checked; `sibling(name)` is the text of a file beside the test, or None.
    Raises MatrixError naming the case of a claim that does not hold."""
    claims = {}
    steps_run = unread = None
    for match in PARITY.finditer(text):
        claim = PARITY_CLAIM.match(match.group(1))
        if not claim:
            raise MatrixError(
                f"matrix: parity{match.group(1)}: expected "
                f'\'parity <case> <C++ test file> "<step>"[, "<step>"]\'')
        case, cc_file = int(claim.group(1)), claim.group(2)
        steps = re.findall(r'"([^"]+)"', claim.group(3))
        if case in NOT_PARITY:
            raise MatrixError(f"matrix: parity {case}: a parity run does not "
                              f"compare {NOT_PARITY[case]}")
        if case not in CASES[role]:
            raise MatrixError(f"matrix: parity {case}: not a case of the "
                              f"{role} role")
        if unread is None:
            try:
                steps_run, unread = scenario_steps(text)
            except MatrixError as error:
                raise MatrixError(f"matrix: parity {case}: {error}")
        if steps_run is None:
            raise MatrixError(f"matrix: parity {case}: the file runs no "
                              f"talos.parity assert_same_behaviour")
        cc_text = sibling(cc_file)
        if cc_text is None:
            raise MatrixError(f"matrix: parity {case}: no C++ test file "
                              f"{cc_file}")
        name = CASES[role][case]
        if name not in _cpp_test_names(cc_text):
            raise MatrixError(f"matrix: parity {case}: {cc_file} has no "
                              f"test {name}")
        for step in steps:
            if step not in steps_run:
                raise MatrixError(
                    f"matrix: parity {case}: no step {step!r} in a scenario "
                    f"an assert_same_behaviour call runs"
                    + "".join(f"; not counted: {why}" for why in unread))
        claims.setdefault(case, (f"{cc_file} {name}", []))[1].extend(steps)
    return {case: f"{test}; steps " + ", ".join(repr(s) for s in steps)
            for case, (test, steps) in claims.items()}


def check(text, lang, role, sibling=lambda name: None):
    """(role, {case: (status, detail)}) for one test file's text, `role`
    being the package's inferred role: status is "present", "n/a", "parity"
    or "missing"; detail is the case's name in `lang`, the n/a reason or
    the parity claim. `sibling(name)` reads a file beside the test (None
    when there is none), for a parity claim's C++ test. Raises MatrixError
    for a role override or a parity claim the rules refuse."""
    text = text.removeprefix("\ufeff")
    names = _python_test_names(text) if lang == "py" else _cpp_test_names(text)
    for match in ROLE.finditer(text):
        override, why = match.group(1), reason(match.group(2))
        if override not in CASES:
            raise MatrixError(f"unknown matrix role {override!r}")
        if not why:
            raise MatrixError(f"matrix: role {override} gives no reason")
        if role == "actuator" and override != "actuator":
            raise MatrixError(
                f"matrix: role {override} on an actuator node: its sources "
                f"construct an output device")
        if override == "hosted" and names:
            raise MatrixError("matrix: role hosted in a file that defines "
                              "tests")
        role = override
    not_applicable = {}
    for match in NOT_APPLICABLE.finditer(text):
        for case in re.findall(r"\d+", match.group(1)):
            not_applicable[int(case)] = reason(match.group(2))
    parity = {}
    if lang == "py":
        for case, why in PYTHON_EXEMPT.items():
            not_applicable.setdefault(case, why)
        parity = parity_claims(text, role, sibling)
    result = {}
    for case, name in CASES[role].items():
        name = f"test_{snake(name)}" if lang == "py" else name
        if name in names:
            result[case] = ("present", name)
        elif case in parity:
            result[case] = ("parity", parity[case])
        elif not_applicable.get(case):
            result[case] = ("n/a", not_applicable[case])
        elif case in not_applicable:
            result[case] = ("missing", f"{name} (n/a without a reason)")
        else:
            result[case] = ("missing", name)
    return role, result


def read(path):
    with open(path, encoding="utf-8-sig") as f:
        return f.read()


def beside(path):
    """A reader of the files in `path`'s directory: their text, or None."""
    def read_beside(name):
        full = os.path.join(os.path.dirname(path), name)
        return read(full) if os.path.isfile(full) else None
    return read_beside


def is_test(name):
    return name.endswith(("_test.cc", "_test.py"))


def package_sources(directory):
    return [read(os.path.join(directory, f))
            for f in sorted(os.listdir(directory))
            if f.endswith((".h", ".cc", ".py")) and not is_test(f)
            and os.path.isfile(os.path.join(directory, f))]


def node_rules(directory):
    """[(language, testonly)] of the nodes `directory`'s BUILD file
    declares, parsed via AST (failing closed on SyntaxError)."""
    for build in ("BUILD", "BUILD.bazel"):
        path = os.path.join(directory, build)
        if os.path.isfile(path):
            text = read(path)
            try:
                tree = ast.parse(text, filename=path)
            except SyntaxError as error:
                raise MatrixError(
                    f"{path}: cannot parse BUILD file: {error}") from error
            aliases = dict(NODE_RULE_LANG)
            for node in ast.walk(tree):
                if isinstance(node, ast.Call) and callee(node) == "load":
                    for kw in node.keywords:
                        if (kw.arg and isinstance(kw.value, ast.Constant)
                                and kw.value.value in NODE_RULE_LANG):
                            aliases[kw.arg] = NODE_RULE_LANG[kw.value.value]
            rules = []
            for node in ast.walk(tree):
                if not isinstance(node, ast.Call):
                    continue
                lang = aliases.get(callee(node))
                if lang is None:
                    continue
                is_testonly = any(
                    kw.arg == "testonly"
                    and isinstance(kw.value, ast.Constant)
                    and kw.value.value is True
                    for kw in node.keywords)
                rules.append((lang, is_testonly))
            return rules
    return []


def node_languages(directory):
    """The languages of the nodes `directory`'s BUILD file declares."""
    return {lang for lang, _ in node_rules(directory)}


def declares_node(directory):
    return bool(node_rules(directory))


def is_fixture(directory):
    """Every node rule `directory`'s BUILD file declares is testonly."""
    rules = node_rules(directory)
    return bool(rules) and all(testonly for _, testonly in rules)


def walk(root):
    for directory, dirs, files in os.walk(root):
        dirs[:] = sorted(d for d in dirs if not d.startswith((".", "bazel-")))
        yield directory, files


def node_packages(workspace, root):
    """Node packages under `root`, then those a manifest under it launches
    from elsewhere in the workspace."""
    found = []
    for directory, files in walk(root):
        if declares_node(directory):
            found.append(directory)
        for f in files:
            if f.endswith("_manifest.bzl"):
                nodes = NODES.search(read(os.path.join(directory, f)))
                for package in LABEL.findall(nodes.group(1) if nodes else ""):
                    full = os.path.join(workspace, package)
                    if os.path.isdir(full) and declares_node(full):
                        found.append(full)
    return found


# Subsystem sections that give a node an output (ARCHITECTURE.md "The tick":
# a subsystem owning a motor, digital output or PWM output).
OUTPUT_SECTIONS = ("motors", "digital_outputs", "pwm_outputs")
CONFIG_LABEL = re.compile(r"(@talos)?//([\w./+-]*)(?::[\w./+-]+)?")
REPOSITORY_MARKERS = ("MODULE.bazel", "REPO.bazel", "WORKSPACE",
                      "WORKSPACE.bazel")
# Includes and defaults deeper than this are a cycle or a mistake the
# config loader refuses; the lint stops reading there.
CONFIG_DEPTH = 8


def _owns_outputs(table):
    return isinstance(table, dict) and any(
        isinstance(table.get(key), dict) and table[key]
        for key in OUTPUT_SECTIONS)


class _Configs:
    """Reads TOML files once each; unreadable ones read as None."""

    def __init__(self):
        self.docs = {}

    def load(self, path):
        path = os.path.normpath(path)
        if path not in self.docs:
            try:
                with open(path, "rb") as f:
                    self.docs[path] = tomllib.load(f)
            except (OSError, ValueError):
                self.docs[path] = None
        return self.docs[path]

    def _own(self, path):
        """(node or None, owns an output) of one subsystem file alone: its
        `node` in its [subsystem] header or at its top level (config load
        refuses both), and an output section in either."""
        doc = self.load(path)
        if not isinstance(doc, dict):
            return None, False
        header = doc.get("subsystem")
        header = header if isinstance(header, dict) else {}
        node = next((value for value in (header.get("node"), doc.get("node"))
                     if isinstance(value, str)), None)
        return node, _owns_outputs(doc) or _owns_outputs(header)

    def subsystem_file(self, path, defaults=None):
        """(node or None, owns an output) of a subsystem file merged over
        its defaults file as config load merges them
        (talOS/configuration/config_parser.cc): `defaults` (a
        `[[subsystems]]` entry's) or else the file's `[subsystem] defaults`,
        whose own defaults config load refuses; the file's node wins over
        the defaults file's, and an output in either counts."""
        node, owns = self._own(path)
        doc = self.load(path)
        header = doc.get("subsystem") if isinstance(doc, dict) else None
        if defaults is None and isinstance(header, dict) and isinstance(
                header.get("defaults"), str):
            defaults = os.path.join(os.path.dirname(path), header["defaults"])
        if defaults is not None:
            base_node, base_owns = self._own(defaults)
            node = node or base_node
            owns = owns or base_owns
        return node, owns

    def robot_config(self, path, depth=0):
        """{name: (node or None, owns an output)} of the subsystems a robot
        config declares, after its `include`s, an entry overriding the
        included entry of its name field by field."""
        doc = self.load(path)
        entries = {}
        if not isinstance(doc, dict) or depth > CONFIG_DEPTH:
            return entries
        here = os.path.dirname(path)
        includes = doc.get("include")
        for include in ([includes] if isinstance(includes, str) else
                        includes if isinstance(includes, list) else []):
            if isinstance(include, str):
                entries.update(self.robot_config(os.path.join(here, include),
                                                 depth + 1))
        subsystems = doc.get("subsystems")
        if isinstance(subsystems, dict):  # [subsystems.<name>] tables
            subsystems = [dict(table, name=name)
                          for name, table in subsystems.items()
                          if isinstance(table, dict)]
        for entry in subsystems if isinstance(subsystems, list) else []:
            if not isinstance(entry, dict):
                continue
            node, owns = entries.get(entry.get("name"), (None, False))
            defaults = entry.get("defaults")
            if isinstance(entry.get("path"), str):
                node, owns = self.subsystem_file(
                    os.path.join(here, entry["path"]),
                    os.path.join(here, defaults)
                    if isinstance(defaults, str) else None)
            owns = owns or _owns_outputs(entry)
            if isinstance(entry.get("node"), str):
                node = entry["node"]
            entries[entry.get("name")] = (node, owns)
        return entries


def _repository_root(workspace, path):
    """The root of the Bazel repository `path` is in: the nearest directory
    up to `workspace` holding a MODULE.bazel (or REPO.bazel, WORKSPACE)."""
    directory = os.path.dirname(path)
    while (os.path.commonpath([workspace, directory]) == workspace and
           directory != workspace):
        if any(os.path.isfile(os.path.join(directory, marker))
               for marker in REPOSITORY_MARKERS):
            return directory
        directory = os.path.dirname(directory)
    return workspace


def output_owners(workspace, files=()):
    """{real path of a node package: True} for every package a subsystem
    in a TOML config (`files` when given, else every `.toml` under
    `workspace`) runs with a motor, digital output or PWM output: in a
    subsystem file merged over its defaults file (`subsystem_file`: the node
    and the outputs may each come from either), a `[subsystems.<name>]`
    table, or a `[[subsystems]]` entry (its `path`, `defaults` and `node`,
    after the config's `include`s). A label names a package of the
    config's own Bazel repository, or with `@talos//` of `workspace`."""
    workspace = os.path.abspath(workspace)
    if files:
        tomls = [os.path.join(workspace, f) for f in files
                 if f.endswith(".toml")]
    else:
        tomls = []
        for directory, dirs, names in os.walk(workspace):
            dirs[:] = [d for d in dirs if not d.startswith((".", "bazel-"))
                       and d not in ("node_modules", "third_party")]
            tomls += [os.path.join(directory, f) for f in names
                      if f.endswith(".toml")]
    configs = _Configs()
    owners = {}
    for path in tomls:
        found = [configs.subsystem_file(path)]
        found += configs.robot_config(path).values()
        for node, owns in found:
            match = CONFIG_LABEL.fullmatch(node or "")
            if not owns or not match:
                continue
            root = (workspace if match.group(1) else
                    _repository_root(workspace, path))
            owners[os.path.realpath(os.path.join(root, match.group(2)))] = True
    return owners


def config_role(role, package, owners):
    """The stricter of the sources' `role` and the config's: a package a
    config runs with an output is an actuator. A fixture stays one, and so
    does a hosted Python package, which the C++ package it wraps answers
    for."""
    if role in (FIXTURE, "hosted"):
        return role
    return "actuator" if owners.get(os.path.realpath(package)) else role


def default_roots(files):
    """The roots checked when no PATH is given: NON_ROBOT_ROOTS and the
    in-tree robots among the tracked `files`."""
    return NON_ROBOT_ROOTS + check_layers.robot_roots(files)


def targets(workspace, paths, files=()):
    """[(test file, or a node package without one, its inferred role)] for
    `paths`, or with none for default_roots(files); a package of testonly
    nodes (is_fixture) is listed with FIXTURE."""
    found, seen = [], set()
    owners = output_owners(workspace, files)
    for path in paths or default_roots(files):
        full = os.path.join(workspace, path)
        if os.path.isfile(full):
            package = os.path.dirname(full)
            found.append((full, config_role(
                infer_role(package_sources(package)), package, owners)))
        elif os.path.isdir(full):
            for package in node_packages(workspace, full):
                key = os.path.realpath(package)
                if key in seen:
                    continue
                seen.add(key)
                if is_fixture(package):
                    found.append((package, FIXTURE))
                    continue
                role = config_role(infer_role(package_sources(package)),
                                   package, owners)
                # A test in another language than the package's nodes (a
                # Python test of a C++ node's binding) is not a node test.
                languages = node_languages(package)
                tests = [os.path.join(package, f)
                         for f in sorted(os.listdir(package))
                         if is_test(f) and language(f) in languages]
                found.extend((test, role) for test in tests or [package])
        else:
            raise FileNotFoundError(path)
    return found


def read_baseline(text):
    """{(path, case)} from baseline lines `<path> <case> [<case>...]`."""
    text = text.removeprefix("\ufeff")
    entries = set()
    for number, line in enumerate(text.splitlines(), 1):
        fields = line.split("#", 1)[0].split()
        if not fields:
            continue
        if len(fields) < 2 or not all(f.isdigit() for f in fields[1:]):
            raise MatrixError(f"baseline line {number}: expected "
                              f"'<path> <case> [<case>...]', got {line!r}")
        entries.update((fields[0], int(case)) for case in fields[1:])
    return entries


def stale_entries(baseline, missing, checked, exists):
    """Baseline entries that no longer hold: the path was checked and the
    case is not missing, or the path no longer exists."""
    return sorted(entry for entry in baseline - missing
                  if entry[0] in checked or not exists(entry[0]))


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    parser.add_argument("paths", nargs="*", metavar="PATH")
    parser.add_argument("--baseline", help="known missing cases, which may "
                        "only shrink (relative to the workspace)")
    args = parser.parse_args(argv)
    workspace = os.environ.get("BUILD_WORKSPACE_DIRECTORY", os.getcwd())
    try:
        files = []
        if not args.paths:
            os.chdir(workspace)
            files = check_layers.tracked_files()
        found = targets(workspace, args.paths, files)
    except RuntimeError as error:  # git ls-files failed or listed nothing
        print(f"check_node_matrix: {error}", file=sys.stderr)
        return 2
    except FileNotFoundError as missing:
        print(f"check_node_matrix: no such file or directory: {missing}",
              file=sys.stderr)
        return 2
    except MatrixError as error:
        print(f"check_node_matrix: {error}", file=sys.stderr)
        return 2
    baseline = set()
    if args.baseline:
        try:
            baseline = read_baseline(read(os.path.join(workspace,
                                                       args.baseline)))
        except FileNotFoundError as missing:
            print(f"check_node_matrix: no such file or directory: {missing}",
                  file=sys.stderr)
            return 2
        except MatrixError as error:
            print(f"check_node_matrix: {args.baseline}: {error}",
                  file=sys.stderr)
            return 2
    failed = False
    missing, checked = set(), set()
    for path, role in found:
        shown = os.path.relpath(path, workspace)
        checked.add(shown)
        if role == FIXTURE:
            print(f"{shown}  [{FIXTURE}]  skipped: every node rule is "
                  f"testonly = True")
            continue
        if os.path.isdir(path):
            # A node package with no test file has no case at all.
            result = {case: ("missing", "no test file")
                      for case in CASES[role]}
        else:
            try:
                role, result = check(read(path), language(path), role,
                                     beside(path))
            except MatrixError as error:
                failed = True
                print(f"{shown}  [{role}]  {error}")
                continue
        cells = " ".join(f"{case}:{CELL[status]}"
                         for case, (status, _) in result.items())
        print(f"{shown}  [{role}]  {cells}")
        for case, (status, detail) in result.items():
            if status != "missing":
                continue
            missing.add((shown, case))
            if (shown, case) not in baseline:
                failed = True
                print(f"  missing case {case}: {detail}")
    if args.baseline:
        stale = stale_entries(baseline, missing, checked, lambda p: (
            os.path.exists(os.path.join(workspace, p))))
        for path, case in stale:
            failed = True
            print(f"  {args.baseline}: {path} case {case} is no longer "
                  f"missing: remove it from the baseline")
        print(f"{len(missing & baseline)} missing cases in the baseline "
              f"({args.baseline}), {len(stale)} stale")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
