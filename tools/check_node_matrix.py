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
`assert`, an `assert*` or `fail` call, `raises`) or calls a function that
does; and nothing disables it (C++: `DISABLED_`) or always skips it (C++: a
`GTEST_SKIP` in a statement that runs whenever the body does, directly,
through a function it calls, or in its fixture's or a base fixture's SetUp;
Python: a skip decorator on it or its class, or a skip in it, in a function
it calls, or in its class's setUp). An assertion of a literal truth
(`EXPECT_TRUE(true)`, `ASSERT_FALSE(0)`, `assert True`, `assertTrue(True)`)
is no assertion. A function called is one of the file, matched by name, or
one another file holds whose body the lint finds (`Sources`): C++, a
free function or fixture method of a header a quoted `#include` of the
test (or of a header or paired source file it reaches) names, or of that
header's paired `.cc`/`.cpp`/`.cxx` implementation file, resolved from
the including file's directory, then its Bazel repository's root, then
the workspace (a name the test file defines is the test file's; one two
headers define asserts only when both definitions do; a class member
counts only for `TEST_F`/`TEST_P` of that class or a derived class, and
a declaration-only header with no definition in its paired source file
never borrows another header's definition); Python, a module-level
function of a module a module-level import names (`from m import f`,
`import m` then `m.f`) or a method inherited through an imported base
class / mixin (`self.check()`, `super().check()`, following MRO,
overrides, `setUp`/`setUpClass`, and class skip decorators). An include
or import that resolves to no file in the workspace, a declaration whose
body is in no paired source file, and a method of a non-base imported
class are not followed: such a case is missing.

C++ is read on each host a talOS build runs on (HOSTS: Linux, macOS). A
preprocessor condition is decided there when it is a literal (`#if 0`, `#if
1`, as tools/trace.py reads one) or a test of the host's platform macro
(`#ifdef __linux__`, `#if !defined(__APPLE__)`); a case counts only when on
every host a test of its name is compiled outside any branch the lint
cannot decide (a build macro, a compound or continued condition, an `#else`
after one) and runs. So a Linux-only case needs a macOS twin (its own
`#ifdef __APPLE__`, or the `#else`). A skip decided at run time, as
tools/trace.py reads one (a `GTEST_SKIP`, or a call of a function holding
one, under a condition or a loop, or a fixture's SetUp doing so), leaves the
case "may skip": counted for case 12 (MAY_SKIP), whose test a build that
cannot count allocations skips, and printed as such; missing for every
other case, since each guards a SAFE, CONTRACT or P0 row, which trace.py
refuses to rest only on cases that may skip. A skip on a guarded line is
read as compiled. Not seen: an
assertion that cannot fail in any other way (`EXPECT_EQ(1, 1)`); and one
after a conditional return (`if (x) return;`), which counts though it may
never run. The lint narrows a test that proves nothing to these; whether a
case asserts what the matrix asks is for review. The role comes from the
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

Case 12 never applies to a Python node. Prints one row per test file (`ok?`
for a case that may skip), then each case that may skip, missing case or
bad comment; exits 1 when one is missing or bad, 2 on a bad argument.

`--baseline FILE` (relative to the workspace) lists cases known to be
missing, one test file (or node package without one) per line:
`<path> <case> [<case>...]`, `#` starting a comment. A missing case it lists
is not a failure; a missing case it does not list is, and so is a listed
case that is no longer missing, or a listed path that no longer exists, so
the baseline only shrinks. CI runs it this way.
"""

import argparse
import ast
import functools
import os
import re
import sys
import tomllib

try:  # under Bazel the workspace root is on sys.path
    from tools import check_layers
    from tools import trace
except ModuleNotFoundError:  # python3 tools/<script>.py: tools/ is sys.path[0]
    import check_layers
    import trace  # tools/trace.py, ahead of the standard library's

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
CELL = {"present": "ok", "may skip": "ok?", "n/a": "na", "parity": "pa",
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
CC_TEST = re.compile(r"^\s*(TEST(?:_F|_P)?)\(\s*(\w+)\s*,\s*(\w+)\s*\)\s*\{",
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
CC_CALL_NAME = re.compile(r"\b([A-Za-z_]\w*)\s*\(")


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
# Cases whose test may rest on a skip decided at run time: a build that
# cannot count allocations (a sanitizer's) skips case 12, which guards
# REQ-RT-06 (P1). Every other case guards a SAFE, CONTRACT or P0 row, which
# tools/trace.py refuses to rest only on cases that may skip.
MAY_SKIP = {12}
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
    literal = trace._cc_literal(condition)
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
        directive = trace.CC_DIRECTIVE.match(line)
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


_BRACES = re.compile(r"[{}]")
_PUNCT = re.compile(r"[(){};]")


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


def _live(body):
    """The part of `body` that runs: up to its first unconditional return."""
    if "return" not in body:
        return body
    end = _first_unconditional(body, CC_RETURN)
    return body if end is None else body[:end]


def _without_named_lambdas(body):
    """`body` with the bodies of the lambdas it binds to a name blanked: a
    skip or assertion there is taken only through a call of that name."""
    if "[" not in body:
        return body
    for match in CC_NAMED_LAMBDA.finditer(body):
        end = _block_end(body, match.end()) - 1
        body = body[:match.end()] + " " * (end - match.end()) + body[end:]
    return body


def _local_lambdas(body):
    """{name: [lambda body]} for named lambdas declared inside `body`."""
    if "[" not in body:
        return {}
    found = {}
    for match in CC_NAMED_LAMBDA.finditer(body):
        name = match.group(1)
        if name in CC_KEYWORDS:
            continue
        found.setdefault(name, []).append(
            body[match.end():_block_end(body, match.end()) - 1])
    return found


def _skips(body, skips):
    if not skips and "GTEST_SKIP" not in body:
        return False
    lambdas = _local_lambdas(body)
    if lambdas:
        local = set(skips)
        changed = True
        while changed:
            changed = False
            for name, bodies in lambdas.items():
                if name not in local and any(_skips(b, local) for b in bodies):
                    local.add(name)
                    changed = True
        skips = local
        body = _without_named_lambdas(body)
    if "GTEST_SKIP" in body and _first_unconditional(body, CC_SKIP) is not None:
        return True
    if not skips:
        return False
    return any(name in skips and _unconditional(body, pos)
               for pos, name in _cpp_calls(body))


@functools.lru_cache(maxsize=16384)
def _body_assert_summary(body):
    """`(direct, calls)` for a C++ body without local lambdas, else `None`."""
    if _local_lambdas(body):
        return None
    live = _live(body)
    cleaned = CC_LITERAL_TRUTH.sub("", live)
    direct = bool(CC_ASSERTION.search(cleaned))
    calls = frozenset() if direct else frozenset(
        name for _, name in _cpp_calls(cleaned))
    return direct, calls


def _asserts(body, asserts):
    lambdas = _local_lambdas(body)
    if lambdas:
        local = set(asserts)
        changed = True
        while changed:
            changed = False
            for name, bodies in lambdas.items():
                if name not in local and all(
                        _asserts(b, local) for b in bodies):
                    local.add(name)
                    changed = True
        asserts = local
        body = _without_named_lambdas(body)
    body = _live(body)
    body = CC_LITERAL_TRUTH.sub("", body)
    return bool(CC_ASSERTION.search(body)) or (
        bool(asserts) and any(
            name in asserts for _, name in _cpp_calls(body)))


def _may_skip(body, may):
    """(offset, what) of the first statement of `body` that may skip: a
    GTEST_SKIP, or a call of a function in `may`; else None."""
    if not may and "GTEST_SKIP" not in body:
        return None
    lambdas = _local_lambdas(body)
    if lambdas:
        local = set(may)
        changed = True
        while changed:
            changed = False
            for name, bodies in lambdas.items():
                if name not in local and any(
                        _may_skip(b, local) is not None for b in bodies):
                    local.add(name)
                    changed = True
        may = local
    body = _without_named_lambdas(body)
    found = ([(m.start(), "GTEST_SKIP()") for m in CC_SKIP.finditer(body)]
             if "GTEST_SKIP" in body else [])
    if may:
        found += [(pos, f"{name}(), which may skip,")
                  for pos, name in _cpp_calls(body) if name in may]
    return min(found) if found else None


def _resolve_cpp_units(parsed_units):
    """Resolves out-of-line qualified definitions across `parsed_units`
    ([_cpp_parse]), returning per-unit `(free_defs, free_decls, methods,
    method_decls, set_ups)` plus the merged class inheritance map."""
    all_classes = set().union(*(u["classes"] for u in parsed_units))
    all_namespaces = set().union(*(u["namespaces"] for u in parsed_units))
    bases = {}
    resolved = []
    for u in parsed_units:
        free = {k: list(v) for k, v in u["free"].items()}
        methods = {c: {m: list(bs) for m, bs in ms.items()}
                   for c, ms in u["methods"].items()}
        set_ups = {c: list(bs) for c, bs in u["set_ups"].items()}
        for c, parents in u["bases"].items():
            bases.setdefault(c, []).extend(parents)
        for qual, name, body in u["out_of_line"]:
            if qual in all_classes or qual not in all_namespaces:
                methods.setdefault(qual, {}).setdefault(name, []).append(body)
                if name in ("SetUp", "SetUpTestSuite", "SetUpTestCase"):
                    set_ups.setdefault(qual, []).append(body)
            else:
                free.setdefault(name, []).append(body)
        resolved.append((free, u["free_decls"], methods, u["method_decls"],
                         set_ups))
    return resolved, bases


def _ancestors(cls, bases):
    """`cls` followed by its transitive base classes, cycle-safe."""
    order, seen = [], set()
    queue = [cls]
    while queue:
        cur = queue.pop(0)
        if cur in seen:
            continue
        seen.add(cur)
        order.append(cur)
        queue.extend(bases.get(cur, ()))
    return order


def _cpp_skips_and_asserts(parsed_units, need_skips=True, need_asserts=True):
    """Computes free-function and per-class method skip/assert sets across
    `parsed_units` (the test file first, then each reached file):
    - Free functions see only free functions (never class members). A free
      function declared without a body in a reached unit contributes an empty
      definition list so it cannot borrow another header's definition.
    - Class methods see free functions and methods of their own class and
      its transitive base classes (never unrelated classes)."""
    resolved, bases = _resolve_cpp_units(parsed_units)
    own_free = resolved[0][0]
    free_defs = {}
    for idx, (free, free_decls, _, _, _) in enumerate(resolved):
        for name, bodies in free.items():
            if idx == 0 or name not in own_free:
                free_defs.setdefault(name, []).append(bodies)
        for name in free_decls:
            if name not in free and (idx == 0 or name not in own_free):
                free_defs.setdefault(name, []).append([])

    own_methods = resolved[0][2]
    method_defs = {}  # (cls, name) -> [[bodies], ...]
    for idx, (_, _, methods, method_decls, _) in enumerate(resolved):
        for cls, ms in methods.items():
            own_cls = own_methods.get(cls, {})
            for name, bodies in ms.items():
                if idx == 0 or name not in own_cls:
                    method_defs.setdefault((cls, name), []).append(bodies)
        for cls, decls in method_decls.items():
            own_cls = own_methods.get(cls, {})
            cls_methods = methods.get(cls, {})
            for name in decls:
                if name not in cls_methods and (idx == 0 or name not in own_cls):
                    method_defs.setdefault((cls, name), []).append([])

    methods_by_cls = {}
    for cls, name in method_defs:
        methods_by_cls.setdefault(cls, []).append(name)

    all_classes = (set(bases) | set(methods_by_cls)
                   | {c for _, _, _, _, su in resolved for c in su})
    chain = {c: _ancestors(c, bases) for c in all_classes}

    free_skips, free_asserts = set(), set()
    method_skips_by_cls = {}   # cls -> set[name]
    method_asserts_by_cls = {}  # cls -> set[name]

    def visible_skips(cls):
        visible = set(free_skips)
        for anc in chain.get(cls, (cls,)):
            s = method_skips_by_cls.get(anc)
            if s:
                visible.update(s)
        return visible

    def visible_asserts(cls):
        # Nearest class in cls's inheritance chain that defines/declares m wins.
        visible = set(free_asserts)
        decided = set()
        for anc in chain.get(cls, (cls,)):
            names = methods_by_cls.get(anc)
            if not names:
                continue
            asserted = method_asserts_by_cls.get(anc, ())
            for m in names:
                if m not in decided:
                    decided.add(m)
                    if m in asserted:
                        visible.add(m)
        return visible

    def body_asserts(body, allowed):
        info = _body_assert_summary(body)
        if info is None:
            return _asserts(body, allowed)
        direct, calls = info
        return direct or (bool(allowed) and not calls.isdisjoint(allowed))

    changed = True
    while changed:
        changed = False
        for name, files in free_defs.items():
            if need_skips and name not in free_skips and any(
                    _skips(body, free_skips)
                    for bodies in files for body in bodies):
                free_skips.add(name)
                changed = True
            if need_asserts and name not in free_asserts and files and all(
                    any(body_asserts(body, free_asserts) for body in bodies)
                    for bodies in files):
                free_asserts.add(name)
                changed = True
        for cls, names in methods_by_cls.items():
            v_skips = visible_skips(cls) if need_skips else None
            v_asserts = visible_asserts(cls) if need_asserts else None
            c_skips = method_skips_by_cls.setdefault(cls, set())
            c_asserts = method_asserts_by_cls.setdefault(cls, set())
            for name in names:
                files = method_defs[(cls, name)]
                if need_skips and name not in c_skips and any(
                        _skips(body, v_skips)
                        for bodies in files for body in bodies):
                    c_skips.add(name)
                    v_skips.add(name)
                    changed = True
                if need_asserts and name not in c_asserts and files and all(
                        any(body_asserts(body, v_asserts) for body in bodies)
                        for bodies in files):
                    c_asserts.add(name)
                    v_asserts.add(name)
                    changed = True
    return (free_skips, free_asserts, visible_skips, visible_asserts,
            resolved, bases)


def _cpp_may_skip(parsed_units):
    """(free_may, visible_may_fn) of functions/methods that may skip at run
    time across `parsed_units`."""
    resolved, bases = _resolve_cpp_units(parsed_units)
    all_classes = (set(bases) | {c for _, _, ms, _, _ in resolved for c in ms}
                   | {c for _, _, _, _, su in resolved for c in su})
    chain = {c: _ancestors(c, bases) for c in all_classes}
    free_may = set()
    method_may_by_cls = {}

    def visible_may(cls):
        visible = set(free_may)
        for anc in chain.get(cls, (cls,)):
            s = method_may_by_cls.get(anc)
            if s:
                visible.update(s)
        return visible

    changed = True
    while changed:
        changed = False
        for free, _, methods, _, _ in resolved:
            for name, bodies in free.items():
                if name not in free_may and any(
                        _may_skip(b, free_may) is not None for b in bodies):
                    free_may.add(name)
                    changed = True
            for cls, ms in methods.items():
                v_may = visible_may(cls)
                c_may = method_may_by_cls.setdefault(cls, set())
                for name, bodies in ms.items():
                    if name not in c_may and any(
                            _may_skip(b, v_may) is not None for b in bodies):
                        c_may.add(name)
                        v_may.add(name)
                        changed = True
    return free_may, visible_may


def _fixtures(resolved, bases, skipping_for):
    """{fixture: why} of classes whose SetUp (or SetUpTestSuite)
    `skipping_for(cls, body)` holds for, or that derive from one that does."""
    found = {}
    for _, _, _, _, set_ups in resolved:
        for cls, bodies in set_ups.items():
            if any(skipping_for(cls, body) for body in bodies):
                found.setdefault(cls, f"fixture {cls}'s SetUp")
    changed = True
    while changed:
        changed = False
        for cls, parents in bases.items():
            parent = next((p for p in parents if p in found), None)
            if cls not in found and parent:
                found[cls] = found[parent]
                changed = True
    return found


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


def _cpp_units(text, path, sources, host):
    """[_cpp_file] of the test file `text` and of each file its quoted
    `#include`s reach (Sources.include, paired with any matching
    `.cc`/`.cpp`/`.cxx` implementation file via Sources.cpp_implementation)
    on `host`, the test file first. A file reached only through a guarded
    include has no sure part."""
    units, seen = [], set()
    empty_parsed = _cpp_parse("")

    def visit(file_path, unit, certain):
        impl_path = (sources.cpp_implementation(file_path)
                     if sources is not None and file_path is not None
                     else None)
        impl_unit = None
        if impl_path and impl_path not in seen:
            seen.add(impl_path)
            impl_unit = sources.cpp(impl_path, host)
        if impl_unit is not None:
            units.append({
                "includes": list(unit["includes"]),
                "sure": unit["sure"],
                "maybe": unit["maybe"],
                "sure_parsed": (
                    _merge_cpp_parsed(unit["sure_parsed"],
                                      impl_unit["sure_parsed"])
                    if certain else empty_parsed),
                "maybe_parsed": _merge_cpp_parsed(unit["maybe_parsed"],
                                                  impl_unit["maybe_parsed"]),
            })
        else:
            units.append(unit if certain else dict(
                unit, sure=" " * len(unit["sure"]), sure_parsed=empty_parsed))
        if sources is None or file_path is None:
            return
        for inc_path, inc_unit in ((file_path, unit), (impl_path, impl_unit)):
            if inc_unit is None:
                continue
            for name, state in inc_unit["includes"]:
                target = sources.include(inc_path, name)
                if target and target not in seen:
                    seen.add(target)
                    included = sources.cpp(target, host)
                    if included is not None:
                        visit(target, included, certain and state == CODE)

    if path is not None:
        seen.add(os.path.realpath(path))
    visit(path, _cpp_file(text, host), True)
    return units


def _host_cases(units):
    """({test name: why}, {guarded test names}) of the test file, the first
    of `units` (_cpp_units' for one host). Listed: each test compiled
    there that asserts (_cpp_skips_and_asserts) and is neither disabled
    (DISABLED_) nor always skipped (its body takes a GTEST_SKIP, or calls a
    function that does, in a statement that runs whenever the body runs, or
    its fixture's SetUp does, a guarded line read as compiled); why is ""
    when nothing in it may skip, else the first statement that may (a
    GTEST_SKIP, or a call of a function with one, under a condition or a
    loop), or its fixture's SetUp that may. A name listed with "" once is
    present.
    Guarded: the tests compiled there only under a condition the lint
    cannot decide."""
    _, free_asserts, _, visible_asserts, _, _ = _cpp_skips_and_asserts(
        [unit["sure_parsed"] for unit in units],
        need_skips=False, need_asserts=True)
    # A skip on a guarded line is read as compiled: always taken when its
    # statement runs whenever the body does.
    (free_skips, _, visible_skips, _, maybe_resolved,
     maybe_bases) = _cpp_skips_and_asserts(
         [unit["maybe_parsed"] for unit in units],
         need_skips=True, need_asserts=False)
    free_may, visible_may = _cpp_may_skip(
        [unit["maybe_parsed"] for unit in units])
    skipped = _fixtures(
        maybe_resolved, maybe_bases,
        lambda cls, body: _skips(body, visible_skips(cls)))
    may_fixtures = _fixtures(
        maybe_resolved, maybe_bases,
        lambda cls, body: _may_skip(body, visible_may(cls)) is not None)
    sure, maybe = units[0]["sure"], units[0]["maybe"]
    cases = {}
    for match in CC_TEST.finditer(sure):
        macro, suite, name = match.group(1), match.group(2), match.group(3)
        body = sure[match.end():_block_end(sure, match.end()) - 1]
        compiled = maybe[match.end():_block_end(maybe, match.end()) - 1]
        is_fixture = macro in ("TEST_F", "TEST_P")
        allowed_asserts = (visible_asserts(suite) if is_fixture
                           else free_asserts)
        allowed_skips = visible_skips(suite) if is_fixture else free_skips
        allowed_may = visible_may(suite) if is_fixture else free_may
        if (suite.startswith("DISABLED_") or name.startswith("DISABLED_")
                or (is_fixture and suite in skipped)
                or _skips(compiled, allowed_skips)
                or not _asserts(body, allowed_asserts)):
            continue
        skip = _may_skip(compiled, allowed_may)
        why = ""
        if skip:
            line = maybe.count("\n", 0, match.end() + skip[0]) + 1
            why = f"{skip[1]} on line {line} is conditional"
        elif is_fixture and suite in may_fixtures:
            why = f"{may_fixtures[suite]} may skip"
        if cases.get(name) != "":
            cases[name] = why
    guarded = {match.group(3) for match in CC_TEST.finditer(maybe)
               if not sure[match.start():match.end()].strip()}
    return cases, guarded


def _cpp_cases(text, path=None, sources=None):
    """{test name: (status, why)} of the C++ tests `text` defines, read on
    each of HOSTS (_host_cases): "present" when on every host a test of
    that name runs and nothing in it may skip; "may skip", with why, when
    on every host one runs but may skip at run time; "missing", with why,
    when on some host none runs: none is compiled there, or only under a
    condition the lint cannot decide. A test that never runs is not
    listed. `path` and `sources` (Sources) let it follow includes."""
    found, guarded = {}, {}
    for host in HOSTS:
        found[host], guarded[host] = _host_cases(
            _cpp_units(text, path, sources, host))
    cases = {}
    for name in set().union(*found.values(), *guarded.values()):
        absent = [host for host in HOSTS if name not in found[host]]
        if absent:
            cases[name] = ("missing", "; ".join(
                f"compiled on {host} only under a preprocessor condition "
                f"the lint cannot decide" if name in guarded[host] else
                f"none runs on {host}" for host in absent))
            continue
        why = next((found[host][name] for host in HOSTS
                    if found[host][name]), "")
        cases[name] = ("may skip", why) if why else ("present", "")
    return cases


def _cpp_test_names(text, path=None, sources=None):
    """The C++ tests of `text` that run on every host (_cpp_cases), whether
    or not they may skip at run time."""
    return {name for name, (status, _) in _cpp_cases(
        text, path, sources).items() if status != "missing"}


def _py_literal_truth(node):
    """`assert True`, `assertTrue(1)`, `assertFalse(False)`: an assertion
    of a constant, which cannot fail."""
    if isinstance(node, ast.Assert):
        return isinstance(node.test, ast.Constant) and bool(node.test.value)
    if not isinstance(node, ast.Call) or callee(node) not in (
            "assertTrue", "assertFalse"):
        return False
    args = node.args
    return (len(args) == 1 and isinstance(args[0], ast.Constant)
            and bool(args[0].value) == (callee(node) == "assertTrue"))


def _py_live(fn):
    """Nodes of `fn` that run: its statements before its first top-level
    return, outside nested functions and classes."""
    for stmt in fn.body:
        if isinstance(stmt, ast.Return):
            break
        yield stmt
        if not isinstance(stmt, (*FUNCTION, ast.ClassDef)):
            yield from own_nodes(stmt)


def _dotted(node):
    """`a.b.c` for a chain of names and attributes, else None."""
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        base = _dotted(node.value)
        return base and f"{base}.{node.attr}"
    return None


def _py_imports(tree, path, sources):
    """({local name: (module file, function name)}, {local or dotted name:
    module file}) of the module-level imports of `tree` (the file at
    `path`) that Sources.module resolves: `from m import f [as g]`, `from p
    import m [as n]` (a module), `import m [as n]`."""
    functions, modules = {}, {}
    for node in tree.body:
        if isinstance(node, ast.Import):
            for alias in node.names:
                found = sources.module(path, alias.name)
                if found:
                    modules[alias.asname or alias.name] = found
        elif isinstance(node, ast.ImportFrom):
            for alias in node.names:
                local = alias.asname or alias.name
                base = f"{node.module}." if node.module else ""
                found = sources.module(path, base + alias.name, node.level)
                if found:
                    modules[local] = found
                elif (found := sources.module(path, node.module or "",
                                              node.level)):
                    functions[local] = (found, alias.name)
    return functions, modules


def _py_top_functions(tree):
    """{name: [def]} of top-level functions in `tree`."""
    found = {}
    for node in tree.body:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            found.setdefault(node.name, []).append(node)
    return found


def _py_module_analysis(tree, path=None, sources=None):
    """(top_functions, top_skips, top_any_skips, top_asserts, outside) for
    module-level functions and imports of `tree`."""
    functions = _py_top_functions(tree)
    imported, modules = (_py_imports(tree, path, sources)
                         if sources is not None and path is not None
                         else ({}, {}))

    def outside(call):
        name = _dotted(call.func)
        if not name or name in functions:
            return False, False, False
        target = imported.get(name)
        if target is None and "." in name:
            prefix, attribute = name.rsplit(".", 1)
            target = prefix in modules and (modules[prefix], attribute)
        if not target:
            return False, False, False
        asserting, skipping, any_skipping = sources.summary(target[0])
        return (target[1] in asserting, target[1] in skipping,
                target[1] in any_skipping)

    skips, any_skips, asserts = set(), set(), set()

    def skipping(fn):
        return any(_is_skip_node(n) or (isinstance(n, ast.Call) and (
            callee(n) in skips or outside(n)[1])) for n in _py_live(fn))

    def has_any_skip(fn):
        return any(_is_skip_node(n) or (isinstance(n, ast.Call) and (
            callee(n) in any_skips or outside(n)[2])) for n in own_nodes(fn))

    def asserting(fn):
        return any(not _py_literal_truth(n) and (isinstance(n, ast.Assert) or (
            isinstance(n, ast.Call) and (
                PY_ASSERTION_CALL.match(callee(n) or "")
                or callee(n) in asserts or outside(n)[0])))
            for n in _py_live(fn))

    changed = True
    while changed:
        changed = False
        for name, fns in functions.items():
            if name not in skips and any(skipping(fn) for fn in fns):
                skips.add(name)
                changed = True
            if name not in any_skips and any(has_any_skip(fn) for fn in fns):
                any_skips.add(name)
                changed = True
            if name not in asserts and any(asserting(fn) for fn in fns):
                asserts.add(name)
                changed = True
    return (functions, skips, any_skips, asserts, outside, skipping,
            has_any_skip, asserting, imported, modules)


def _resolve_py_base(mod_path, base_expr, local_classes, imported, modules,
                     sources, seen=frozenset()):
    """Resolves a base-class expression in `mod_path` to
    `(target_mod_path, ast.ClassDef)`, or None if unresolved."""
    name = _dotted(base_expr)
    if not name:
        return None
    if "." not in name:
        if name in local_classes:
            return mod_path, local_classes[name]
        if sources is None or name not in imported:
            return None
        tgt_file, orig = imported[name]
    else:
        if sources is None:
            return None
        prefix, orig = name.rsplit(".", 1)
        if prefix not in modules:
            return None
        tgt_file = modules[prefix]
    key = (tgt_file, orig)
    if key in seen:
        return None
    info = sources.py_module(tgt_file)
    if info is None:
        return None
    _, tgt_imported, tgt_modules, tgt_classes = info
    if orig in tgt_classes:
        return tgt_file, tgt_classes[orig]
    if orig in tgt_imported:
        return _resolve_py_base(
            tgt_file, ast.Name(id=orig), tgt_classes, tgt_imported,
            tgt_modules, sources, seen | {key})
    return None


def _c3_merge(seqs):
    """Python C3 linearization merge; returns None on an inconsistent MRO."""
    result = []
    seqs = [list(s) for s in seqs if s]
    while seqs:
        for seq in seqs:
            cand = seq[0]
            if all(cand not in other[1:] for other in seqs):
                result.append(cand)
                for other in seqs:
                    if other[0] == cand:
                        other.pop(0)
                seqs = [s for s in seqs if s]
                break
        else:
            return None
    return result


def _py_mro(mod_path, cls_node, local_classes, imported, modules, sources):
    """[(mod_path, ast.ClassDef)] for `cls_node` and its resolved transitive
    base classes in Python C3 MRO order; returns None on a cycle or
    inconsistent hierarchy (fail closed)."""
    by_key = {}
    memo = {}
    active = set()

    def linearize(cur_path, cur_cls, cur_classes, cur_imported, cur_modules):
        key = (cur_path, cur_cls.name)
        if key in memo:
            return memo[key]
        if key in active:
            return None
        active.add(key)
        by_key[key] = (cur_path, cur_cls)
        parent_mros = []
        parent_keys = []
        for base_expr in cur_cls.bases:
            resolved = _resolve_py_base(
                cur_path, base_expr, cur_classes, cur_imported, cur_modules,
                sources)
            if resolved is None:
                continue
            b_path, b_cls = resolved
            b_key = (b_path, b_cls.name)
            if b_path == cur_path:
                b_mro = linearize(
                    b_path, b_cls, cur_classes, cur_imported, cur_modules)
            else:
                info = sources.py_module(b_path) if sources else None
                if info is None:
                    continue
                _, b_imp, b_mod, b_cls_map = info
                b_mro = linearize(b_path, b_cls, b_cls_map, b_imp, b_mod)
            if b_mro is None:
                active.discard(key)
                return None
            parent_mros.append(b_mro)
            parent_keys.append(b_key)
        active.discard(key)
        merged = _c3_merge([*parent_mros, parent_keys]) if parent_keys else []
        if merged is None:
            return None
        memo[key] = [key, *merged]
        return memo[key]

    keys = linearize(mod_path, cls_node, local_classes, imported, modules)
    return None if keys is None else [by_key[k] for k in keys]


def _py_call_kind(call):
    """Classifies a call inside a Python method:
    ('self', attr) for `self.attr(...)` or `cls.attr(...)`,
    ('super', attr) for `super(...).attr(...)`, or ('other', None)."""
    func = call.func
    if isinstance(func, ast.Attribute):
        if isinstance(func.value, ast.Name) and func.value.id in ("self",
                                                                  "cls"):
            return "self", func.attr
        if isinstance(func.value, ast.Call) and callee(func.value) == "super":
            return "super", func.attr
    return "other", None


def _python_test_names(text, path=None, sources=None):
    """The Python `test_*` functions and methods `text` defines (or inherits
    from resolved base classes) that assert something and are not skipped. A
    test asserts when the part of it that runs (up to a `return` among its
    own statements) holds an assert statement, an assertion call
    (PY_ASSERTION_CALL) or a call of a helper that asserts: a module-level
    function of the file or of an imported module, or a method of the test
    class or a resolved base class / mixin (`self.check()`, `super().check()`,
    respecting MRO overrides). It is skipped by a skip decorator on it, its
    class, or a resolved base class, a skip call or `raise SkipTest` in it or
    a helper it calls, or in the winning MRO `setUp` / `setUpClass`."""
    text = text.removeprefix("﻿")
    try:
        tree = ast.parse(text)
    except SyntaxError as error:
        raise MatrixError(f"cannot parse the file: {error}") from error
    (_, _, top_any_skips, top_asserts, top_outside, _,
     top_has_any_skip, top_asserting, imported, modules) = _py_module_analysis(
         tree, path, sources)
    local_classes = {node.name: node for node in tree.body
                     if isinstance(node, ast.ClassDef)}
    names = set()

    def is_skipped_scope(node):
        return any(callee(d) in SKIPS
                   for d in getattr(node, "decorator_list", ()))

    mod_cache = {}

    def mod_env(m_path):
        if m_path == path:
            return top_any_skips, top_asserts, top_outside
        if m_path not in mod_cache:
            info = sources.py_module(m_path) if sources else None
            if info is None:
                mod_cache[m_path] = (set(), set(), lambda c: (False, False, False))
            else:
                m_tree = info[0]
                _, _, m_any, m_ass, m_out, _, _, _, _, _ = _py_module_analysis(
                    m_tree, m_path, sources)
                mod_cache[m_path] = (m_any, m_ass, m_out)
        return mod_cache[m_path]

    def collect_class(cls_node, outer_skipped=False):
        mro = _py_mro(path, cls_node, local_classes, imported, modules,
                      sources)
        if mro is None:
            return  # inconsistent or cyclic MRO (fail closed)
        class_skipped = outer_skipped or any(
            is_skipped_scope(c) for _, c in mro)
        # Collect methods in MRO order (last def per class body wins, matching
        # Python's class dict): name -> [(mro_idx, m_path, fn_node)].
        mro_methods = {}
        entries = []  # (mro_idx, m_path, name, fn_node)
        for mro_idx, (m_path, c_node) in enumerate(mro):
            cls_defs = {}
            for stmt in c_node.body:
                if isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef)):
                    cls_defs[stmt.name] = stmt
            for name, stmt in cls_defs.items():
                mro_methods.setdefault(name, []).append(
                    (mro_idx, m_path, stmt))
                entries.append((mro_idx, m_path, name, stmt))

        m_asserts = set()    # (mro_idx, name)
        m_any_skips = set()  # (mro_idx, name)

        def resolve_method_call(mro_idx, call):
            kind, attr = _py_call_kind(call)
            if kind == "self":
                candidates = mro_methods.get(attr)
                if candidates:
                    return candidates[0][0], attr
                return None
            if kind == "super":
                for c_idx, _, _ in mro_methods.get(attr, ()):
                    if c_idx > mro_idx:
                        return c_idx, attr
                return None
            return None

        def method_asserts(mro_idx, m_path, fn_node):
            _, m_top_asserts, m_outside = mod_env(m_path)
            for n in _py_live(fn_node):
                if _py_literal_truth(n):
                    continue
                if isinstance(n, ast.Assert):
                    return True
                if isinstance(n, ast.Call):
                    if PY_ASSERTION_CALL.match(callee(n) or ""):
                        return True
                    target = resolve_method_call(mro_idx, n)
                    if target is not None:
                        if target in m_asserts:
                            return True
                    else:
                        kind, _ = _py_call_kind(n)
                        if kind == "other":
                            if isinstance(n.func, ast.Name) and (
                                    n.func.id in m_top_asserts):
                                return True
                            if m_outside(n)[0]:
                                return True
            return False

        def method_any_skips(mro_idx, m_path, fn_node):
            m_top_skips, _, m_outside = mod_env(m_path)
            for n in own_nodes(fn_node):
                if _is_skip_node(n):
                    return True
                if isinstance(n, ast.Call):
                    target = resolve_method_call(mro_idx, n)
                    if target is not None:
                        if target in m_any_skips:
                            return True
                    else:
                        kind, _ = _py_call_kind(n)
                        if kind == "other":
                            if isinstance(n.func, ast.Name) and (
                                    n.func.id in m_top_skips):
                                return True
                            if m_outside(n)[2]:
                                return True
            return False

        changed = True
        while changed:
            changed = False
            for mro_idx, m_path, m_name, fn_node in entries:
                key = (mro_idx, m_name)
                if key not in m_any_skips and method_any_skips(
                        mro_idx, m_path, fn_node):
                    m_any_skips.add(key)
                    changed = True
                if key not in m_asserts and method_asserts(
                        mro_idx, m_path, fn_node):
                    m_asserts.add(key)
                    changed = True

        for hook in ("setUp", "setUpClass"):
            if hook in mro_methods:
                top_idx = mro_methods[hook][0][0]
                if (top_idx, hook) in m_any_skips:
                    class_skipped = True

        for m_name, candidates in mro_methods.items():
            if not m_name.startswith("test_"):
                continue
            win_idx, _, win_fn = candidates[0]
            if (class_skipped or is_skipped_scope(win_fn) or
                    (win_idx, m_name) in m_any_skips):
                continue
            if (win_idx, m_name) in m_asserts:
                names.add(m_name)

        # Nested classes inside cls_node.
        for stmt in cls_node.body:
            if isinstance(stmt, ast.ClassDef):
                collect_class(stmt, class_skipped)

    for stmt in tree.body:
        if isinstance(stmt, ast.ClassDef):
            collect_class(stmt, False)
        elif isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef)):
            if not stmt.name.startswith("test_"):
                continue
            if is_skipped_scope(stmt) or top_has_any_skip(stmt):
                continue
            if top_asserting(stmt):
                names.add(stmt.name)
    return names


class Sources:
    """The files a test reaches outside itself, read from `workspace`: the
    headers its quoted `#include`s name and the modules its imports name.
    A name resolves to the first existing file among: (an include) the
    including file's directory; then the root of the Bazel repository the
    file is in (_repository_root) and the workspace. A file outside the
    workspace, or none, resolves to None and is not followed."""

    def __init__(self, workspace):
        self.workspace = os.path.realpath(workspace)
        self.texts, self.summaries, self.units, self.py_mods = {}, {}, {}, {}
        self._impls, self._includes, self._repo_roots = {}, {}, {}

    def text(self, path):
        if path not in self.texts:
            try:
                self.texts[path] = read(path)
            except (OSError, UnicodeDecodeError):
                self.texts[path] = None
        return self.texts[path]

    def cpp(self, path, host):
        """_cpp_file of the C++ file `path` on `host`, or None."""
        text = self.text(path)
        if text is None:
            return None
        key = (path, host) if ("__linux__" in text or "__APPLE__" in text) else (path, None)
        if key not in self.units:
            self.units[key] = _cpp_file(text, host)
        return self.units[key]

    def cpp_implementation(self, header):
        """Paired C++ source file (`.cc`, `.cpp`, `.cxx`) beside `header`,
        or None."""
        if header not in self._impls:
            stem, ext = os.path.splitext(header)
            if ext not in (".h", ".hh", ".hpp", ".hxx"):
                self._impls[header] = None
            else:
                self._impls[header] = self._first(
                    stem + suffix for suffix in (".cc", ".cpp", ".cxx"))
        return self._impls[header]

    def _first(self, candidates):
        for candidate in candidates:
            real = os.path.realpath(candidate)
            if os.path.isfile(real) and os.path.commonpath(
                    [self.workspace, real]) == self.workspace:
                return real
        return None

    def _roots(self, path):
        real = os.path.realpath(path)
        if real not in self._repo_roots:
            self._repo_roots[real] = [
                _repository_root(self.workspace, real), self.workspace]
        return self._repo_roots[real]

    def include(self, includer, name):
        """The file `#include "name"` in `includer` reads, or None."""
        if os.path.isabs(name):
            return None
        key = (includer, name)
        if key not in self._includes:
            self._includes[key] = self._first(
                os.path.join(root, name) for root in
                [os.path.dirname(os.path.realpath(includer))]
                + self._roots(includer))
        return self._includes[key]

    def module(self, importer, dotted, level=0):
        """The file of module `dotted` (relative `level` dots up) imported
        by `importer`, or None."""
        parts = dotted.split(".") if dotted else []
        if level:
            base = os.path.dirname(os.path.realpath(importer))
            for _ in range(level - 1):
                base = os.path.dirname(base)
            bases = [base]
        else:
            bases = self._roots(importer)
        if not parts and not level:
            return None
        return self._first(
            candidate for base in bases for candidate in (
                os.path.join(base, *parts) + ".py",
                os.path.join(base, *parts, "__init__.py")))

    def py_module(self, path):
        """(tree, imported_symbols, imported_modules, classes) of Python file
        `path`, or None if unreadable or unparsable."""
        if path not in self.py_mods:
            self.py_mods[path] = None
            text = self.text(path)
            if text is not None:
                try:
                    tree = ast.parse(text.removeprefix("﻿"))
                except SyntaxError:
                    return None
                imported, modules = _py_imports(tree, path, self)
                classes = {n.name: n for n in tree.body
                           if isinstance(n, ast.ClassDef)}
                self.py_mods[path] = (tree, imported, modules, classes)
        return self.py_mods[path]

    def summary(self, path):
        """({functions that assert}, {functions that always skip},
        {functions that may skip}) among the module-level functions of the
        Python file `path`; empty for a file that cannot be read or parsed,
        or while it is being read (an import cycle)."""
        if path not in self.summaries:
            self.summaries[path] = (set(), set(), set())
            info = self.py_module(path)
            if info is None:
                return self.summaries[path]
            tree = info[0]
            _, skips, any_skips, asserts, _, _, _, _, _, _ = _py_module_analysis(
                tree, path, self)
            top = {node.name for node in tree.body if isinstance(
                node, (ast.FunctionDef, ast.AsyncFunctionDef))}
            self.summaries[path] = (asserts & top, skips & top,
                                    any_skips & top)
        return self.summaries[path]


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


def parity_claims(text, role, sibling, path=None, sources=None):
    """{case: detail} from a Python test's `matrix: parity` comments, each
    checked; `sibling(name)` is the text of a file beside the test, or None;
    `path` and `sources` let the C++ file's includes be followed.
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
        cc_path = path and os.path.join(os.path.dirname(path), cc_file)
        if name not in _cpp_test_names(cc_text, cc_path, sources):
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


def check(text, lang, role, sibling=lambda name: None, path=None,
          sources=None):
    """(role, {case: (status, detail)}) for one test file's text, `role`
    being the package's inferred role: status is "present", "may skip"
    (a case of MAY_SKIP whose test runs but may skip at run time), "n/a",
    "parity" or "missing"; detail is the case's name in `lang` (with why it
    may skip, or why it is missing when a test of that name exists), the
    n/a reason or the parity claim. `sibling(name)` reads a file beside the
    test (None when there is none), for a parity claim's C++ test; `path`,
    the test file's, and `sources` (Sources) let helpers in the files it
    includes or imports be followed. Raises MatrixError for a role override
    or a parity claim the rules refuse."""
    text = text.removeprefix("\ufeff")
    if lang == "py":
        cases = {name: ("present", "")
                 for name in _python_test_names(text, path, sources)}
    else:
        cases = _cpp_cases(text, path, sources)
    names = {name for name, (status, _) in cases.items()
             if status != "missing"}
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
        parity = parity_claims(text, role, sibling, path, sources)
    result = {}
    for case, name in CASES[role].items():
        name = f"test_{snake(name)}" if lang == "py" else name
        status, why = cases.get(name, ("missing", ""))
        if status == "may skip":
            why = f"may skip at run time: {why}"
        if status == "present":
            result[case] = ("present", name)
        elif status == "may skip" and case in MAY_SKIP:
            result[case] = ("may skip", f"{name} ({why})")
        elif case in parity:
            result[case] = ("parity", parity[case])
        elif not_applicable.get(case):
            result[case] = ("n/a", not_applicable[case])
        elif case in not_applicable:
            result[case] = ("missing", f"{name} (n/a without a reason)")
        else:
            result[case] = ("missing", f"{name} ({why})" if why else name)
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
    sources = Sources(workspace)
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
                                     beside(path), path, sources)
            except MatrixError as error:
                failed = True
                print(f"{shown}  [{role}]  {error}")
                continue
        cells = " ".join(f"{case}:{CELL[status]}"
                         for case, (status, _) in result.items())
        print(f"{shown}  [{role}]  {cells}")
        for case, (status, detail) in result.items():
            if status == "may skip":
                print(f"  case {case}: {detail}")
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
