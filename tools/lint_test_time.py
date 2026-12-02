"""Lints tests and node code for wall-clock time, randomness, blocking I/O,
locks, and test retries.

    python3 tools/lint_test_time.py   # from the workspace root

RULES.md 3, docs/TESTING.md §6.1 and §8.1, docs/METHODOLOGY.md §9 and §10
(REQ-RT-06, REQ-RT-17). Over the tracked files it finds:

- `sleep`: a sleep call (`sleep_for`, `sleep_until`, `usleep`, `nanosleep`,
  `clock_nanosleep`, `sleep(`, `time.sleep(`, `asyncio.sleep(`), a wait on
  no descriptor with a nonzero timeout (`poll(nullptr, 0, 20)`, `ppoll`,
  `select(0, nullptr, nullptr, nullptr, &tv)`,
  `select.select([], [], [], t)`) or a `threading.Timer(` in a test source
  or a node package's source;
- `clock`: a wall-clock read (`steady_clock::now`, `system_clock::now`,
  `high_resolution_clock::now`, the same through an alias the file declares,
  `using Clock = std::chrono::steady_clock;` then `Clock::now()`,
  `time.time(`, `time.monotonic(`) in test sources and node code, in test
  sources also `clock_gettime(`, `gettimeofday(`, `timespec_get(` and
  Python `time.clock_gettime[_ns](`, `time.time_ns(`, `time.monotonic_ns(`,
  `time.perf_counter[_ns](`, `time.process_time[_ns](`, and in node
  code additionally `clock_gettime(`, `gettimeofday(`, `timespec_get(`,
  `Poller::now(` (and aliases of `Poller`), `steady_now(`, `std::time(` /
  `::time(` / bare `time(`, `utc_clock`/`tai_clock`/`gps_clock`/
  `file_clock::now(`, and Python `time.monotonic_ns(`, `time.time_ns(`,
  `time.perf_counter[_ns](`, `time.process_time[_ns](`, `datetime.now(`,
  `datetime.utcnow(`, `datetime.today(`, `date.today(`, `import time`,
  `from time import`, `import datetime`, and `from datetime import` of
  `datetime`/`date`/`*`;
- `random`: a randomness API in node code (`std::rand`/`rand`/`srand`,
  `drand48`/`lrand48`/`mrand48`, `arc4random*`, `getrandom`, `getentropy`,
  C++ `<random>` `random_device` and engines `mt19937[_64]`,
  `default_random_engine`, `minstd_rand[0]`, `ranlux*`, `knuth_b`, and in
  Python `random.*`, `import [numpy.]random`, `from [numpy.]random import`,
  `from numpy import random`, `urandom(`, `getrandom(`, `secrets.*`,
  `uuid1(`/ `uuid4(`, and corresponding `from os/secrets/uuid import`);
- `io`: blocking I/O, logging, or `print` in node code (C++ `std::cout`/
  `cerr`/`clog`/`cin`, `printf`/`fprintf`/`puts`/`fopen`,
  `std::ifstream`/`ofstream`/`fstream`, bare POSIX `socket`/`bind`/`listen`/
  `accept`/`connect`/`sendto`/`recvfrom`; Python `print(`, bare `open(`,
  imports of `socket`/`urllib`/`requests`/`subprocess`/`logging`);
- `lock`: mutexes or condition variables in node code (C++ `std::mutex`/
  `shared_mutex`/`recursive_mutex`/`lock_guard`/`unique_lock`/`scoped_lock`/
  `condition_variable[_any]`, `pthread_mutex_lock`; Python
  `threading.Lock`/`RLock`/`Semaphore`/`BoundedSemaphore`/`Condition`);
- `retry`: `flaky = True` or `--flaky_test_attempts` in a BUILD or `.bzl`
  file, `.bazelrc` (or any `*.bazelrc`), a workflow or a shell script.

A test source is a `*_test.cc`, `*_test.cpp`, `*_test.py`, `test_*.py`,
`test.cc`, `test.cpp` or `test.py` file (`*_test.cpp`: the RoboRIO program's
GradleRIO tests), and so is a
test helper a test includes or imports: a source whose stem ends in
`_test_support`, `_test_helpers` or `_testing`, or is `testing` (the
framework's `Sim` headers and module, which own simulated time), or a
header under a `testdata` directory. A node
package is a directory whose BUILD declares a node (talos_cc_node,
talos_py_node, talos_cc_shared_node) under bench, examples,
tools/scaffold_testdata or an in-tree robot's root (a top-level directory
holding main_processor/configuration/robot.toml, as new_robot writes it), or
one of the framework nodes' packages
(talOS/teleop, talOS/telemetry); a node package's tests are test sources.
Other talOS packages that declare a node (talOS/launcher, talOS/node,
talOS/node_api) do so only for test fixtures beside framework code that
runs on the real clock, so only their test sources are scanned.
Studio's TypeScript tests (`studio/tests/**/*.ts`, `*.tsx`) are test
sources too: there `sleep` is a `setTimeout(` call and `clock` a
`Date.now(` or `performance.now(` call. Comments and non-executing string
literals in C++/Python sources are skipped.

An integration, e2e, soak or perf test may use the real clock (§2), and
non-`update()` helpers (such as construction-only setup or a CLI beside a
node) may use I/O or locks; each is listed in
tools/lint_test_time_allowlist.txt, one `<path> <kind> [<count>] <reason>`
per line, where kind is sleep, clock, random, io, lock or retry and count, a
positive number, is how many lines of that file hit that kind (a reason
therefore does not start with a digit). A hit not listed fails, and so does
a listed (path, kind) with no hit left; with a count, so do more hits than
it, or fewer (lower the count), so the list only shrinks. A line whose
reason starts `baseline:` records, with its count, hits a pattern found when
the lint learned it, observed rather than reviewed; it may sit beside one
reviewed line of the same path and kind, and their counts add. The baseline
is closed: a `baseline:` line fails unless FROZEN_BASELINE below holds its
path and kind with a count at least its own, and a FROZEN_BASELINE key with
no `baseline:` line fails, so the frozen set shrinks with the baseline. A reviewed line for a test
source, test helper or Studio test fails unless its reason's first word is
a lane (`integration: ...`; fast, heavy, integration, e2e, perf, soak), and
the lane fails when a Bazel test rule whose own source the path is (its
`main`, its `<name>.py`, else its `srcs`) carries tags that put it in
another lane (trace.rule_lane); a file no test rule owns (a helper header, a
GradleRIO or Studio test, a module a test imports) has no lane to compare.
Node code has no test lane, so its lines need none.
Exits 1 on any.
"""

import ast
import bisect
import os
import re
import subprocess
import sys

try:
    from tools import trace
except ImportError:  # run as a script: tools/ is sys.path[0]
    import trace

ALLOWLIST = "tools/lint_test_time_allowlist.txt"

NODE_ROOTS = ("bench/", "examples/", "tools/scaffold_testdata/")
# A top-level directory holding this file is an in-tree robot, the layout
# `new_robot` writes, and a node root too (check_layers.robot_roots).
ROBOT_CONFIG = "main_processor/configuration/robot.toml"
# Framework nodes: packages outside NODE_ROOTS whose sources are node code.
FRAMEWORK_NODE_PACKAGES = ("talOS/teleop", "talOS/telemetry")
STUDIO_TESTS = "studio/tests/"
NODE_MACRO_NAMES = frozenset({
    "talos_cc_node",
    "talos_py_node",
    "talos_cc_shared_node",
})
NODE_MACRO = re.compile(r"\b(talos_cc_node|talos_py_node|talos_cc_shared_node)"
                        r"\s*\(")
SOURCE_SUFFIXES = (".cc", ".h", ".cpp", ".hpp", ".py")

_NULL = r"(?:nullptr|NULL|0|None)"
TIME_PATTERNS = {
    "sleep": re.compile(
        r"\b(sleep_for|sleep_until|usleep|nanosleep|clock_nanosleep|sleep)"
        r"\s*\(" +
        # A wait on no descriptor with a nonzero timeout is a sleep:
        # poll(nullptr, 0, 20), ppoll(nullptr, 0, &ts, ...),
        # select(0, nullptr, nullptr, nullptr, &tv),
        # Python select.select([], [], [], 0.02).
        rf"|\bp?poll\s*\(\s*{_NULL}\s*,\s*0\s*,(?!\s*{_NULL}\s*[,)])" +
        rf"|(?<![.\w])select\s*\(\s*0\s*,\s*{_NULL}\s*,\s*{_NULL}\s*,"
        rf"\s*{_NULL}\s*,(?!\s*{_NULL}\s*\))" +
        r"|\bselect\s*\.\s*select\s*\(\s*\[\s*\]\s*,\s*\[\s*\]\s*,"
        r"\s*\[\s*\]\s*,(?!\s*0\s*\))" +
        # A timer thread runs its function after a wall-clock delay.
        r"|\bthreading\s*\.\s*Timer\s*\(", re.MULTILINE),
    "clock": re.compile(r"\b(steady_clock|system_clock|high_resolution_clock)"
                        r"\s*::\s*now\s*\(|\btime\s*\.\s*(time|monotonic)\s*\(",
                        re.MULTILINE),
}
# Test sources additionally read the clock through POSIX and Python's other
# clocks (node code has its own, wider list below).
TEST_TIME_PATTERNS = {
    "sleep": TIME_PATTERNS["sleep"],
    "clock": re.compile(
        TIME_PATTERNS["clock"].pattern +
        r"|(?<![.>\w])(?:clock_gettime|gettimeofday|timespec_get)\s*\(" +
        r"|\btime\s*\.\s*clock_gettime(?:_ns)?\s*\(" +
        r"|\btime\s*\.\s*(?:time_ns|monotonic_ns|perf_counter(?:_ns)?|"
        r"process_time(?:_ns)?)\s*\(",
        re.MULTILINE),
}
# Node code (non-test sources in node packages) is additionally barred from
# POSIX/Poller/Python wall-clock APIs, randomness (REQ-RT-17; METHODOLOGY §9),
# and blocking I/O, locks, logging, or print (RULES.md 3; METHODOLOGY §10;
# REQ-RT-06, REQ-RT-17).
NODE_TIME_PATTERNS = {
    "sleep": TIME_PATTERNS["sleep"],
    "clock": re.compile(
        TIME_PATTERNS["clock"].pattern +
        r"|\b(?:utc_clock|tai_clock|gps_clock|file_clock)\s*::\s*now\s*\(" +
        r"|(?:\bstd\s*::\s*|(?<![\w.>])::\s*|(?<![.>])(?<!::)\b)"
        r"(?:clock_gettime|gettimeofday|timespec_get)\s*\(" +
        r"|\bPoller\s*::\s*now\s*\(" +
        r"|(?<![.>])\bsteady_now\s*\(" +
        r"|(?:\bstd\s*::\s*|(?<![\w.>])::\s*)time\s*\(" +
        r"|(?:^|[=({\[,);?!~+\-*/%&|^<}]|(?<!-)>|(?<!:):(?!:)|"
        r"\b(?:return|else|do|throw|case|co_return|co_yield)\b)"
        r"[ \t]*\btime\s*\(\s*[^)\s]" +
        r"|\btime\s*\.\s*(?:time_ns|monotonic_ns|perf_counter(?:_ns)?|"
        r"process_time(?:_ns)?)\s*\(" +
        r"|\bdatetime\s*\.\s*(?:now|utcnow|today)\s*\(" +
        r"|\bdate\s*\.\s*today\s*\(",
        re.MULTILINE,
    ),
    "random": re.compile(
        r"(?<![.>])\b(?:std\s*::\s*)?(?:s?rand|drand48|lrand48|mrand48|"
        r"arc4random(?:_uniform|_buf)?)\s*\(" +
        r"|(?:(?<![\w.>])::\s*|(?<![.>])(?<!::)\b)"
        r"(?:getrandom|getentropy)\s*\(" +
        r"|\b(?:std\s*::\s*)?(?:random_device|mt19937(?:_64)?|"
        r"default_random_engine|minstd_rand0?|ranlux24_base|"
        r"ranlux48_base|ranlux24|ranlux48|knuth_b)\b",
        re.MULTILINE,
    ),
    "io": re.compile(
        r"\bstd\s*::\s*(?:cout|cerr|clog|cin|ifstream|ofstream|fstream)\b" +
        r"|(?:\bstd\s*::\s*|(?<![\w.>])::\s*|(?<![.>])(?<!::)\b)"
        r"(?:printf|fprintf|puts|fopen)\s*\(" +
        r"|(?:(?<![\w.>])::\s*|(?<![.>])(?<!::)\b)"
        r"(?:socket|bind|listen|accept|connect|sendto|recvfrom)\s*\(",
        re.MULTILINE,
    ),
    "lock": re.compile(
        r"\bstd\s*::\s*(?:mutex|shared_mutex|recursive_mutex|"
        r"lock_guard|unique_lock|scoped_lock|condition_variable(?:_any)?)\b" +
        r"|\bpthread_mutex_lock\b",
        re.MULTILINE,
    ),
}
# Python-only node patterns (scoped to `.py` files so C++ struct members such
# as `random.value` never false-positive).
PY_NODE_CLOCK_EXTRA = re.compile(
    r"(?:^|[;:])[ \t]*from\s+time\s+import\b"
    r"|(?:^|[;:])[ \t]*import\s+(?:[\w.]+(?:\s+as\s+\w+)?\s*,\s*)*time\b"
    r"|(?:^|[;:])[ \t]*import\s+(?:[\w.]+(?:\s+as\s+\w+)?\s*,\s*)*datetime\b"
    r"|(?:^|[;:])[ \t]*from\s+datetime\s+import(?:\s*\([^)]*?\b"
    r"(?:datetime|date)\b|[^\n;#]*(?:\b(?:datetime|date)\b|\*))",
    re.MULTILINE,
)
PY_NODE_RANDOM_PATTERN = re.compile(
    r"\brandom\s*\.\s*\w+"
    r"|(?:^|[;:])[ \t]*from\s+(?:[\w.]+\.)?random\s+import\b"
    r"|(?:^|[;:])[ \t]*from\s+numpy\s+import(?:\s*\([^)]*?\brandom\b|"
    r"[^\n;#]*\brandom\b)"
    r"|(?:^|[;:])[ \t]*import\s+(?:[\w.]+(?:\s+as\s+\w+)?\s*,\s*)*"
    r"(?:[\w.]+\.)?random\b"
    r"|(?<!def )\b(?:urandom|getrandom|uuid[14])\s*\("
    r"|(?:^|[;:])[ \t]*from\s+os\s+import(?:\s*\([^)]*?\b"
    r"(?:urandom|getrandom)\b|[^\n;#]*\b(?:urandom|getrandom)\b)"
    r"|\bsecrets\s*\.\s*\w+"
    r"|(?:^|[;:])[ \t]*from\s+secrets\s+import\b"
    r"|(?:^|[;:])[ \t]*import\s+(?:[\w.]+(?:\s+as\s+\w+)?\s*,\s*)*secrets\b"
    r"|(?:^|[;:])[ \t]*from\s+uuid\s+import(?:\s*\([^)]*?\buuid[14]\b|"
    r"[^\n;#]*(?:\buuid[14]\b|\*))",
    re.MULTILINE,
)
PY_NODE_IO_PATTERN = re.compile(
    r"(?<!\.)(?<!def )\b(?:print|open)\s*\("
    r"|(?:^|[;:])[ \t]*from\s+(?:socket|urllib|requests|subprocess|logging)"
    r"(?:\.[\w.]+)?\s+import\b"
    r"|(?:^|[;:])[ \t]*import\s+(?:[\w.]+(?:\s+as\s+\w+)?\s*,\s*)*"
    r"(?:socket|urllib|requests|subprocess|logging)\b",
    re.MULTILINE,
)
PY_NODE_LOCK_PATTERN = re.compile(
    r"\bthreading\s*\.\s*(?:Lock|RLock|Semaphore|BoundedSemaphore|Condition)\b"
    r"|(?:^|[;:])[ \t]*from\s+threading\s+import(?:\s*\([^)]*?\b"
    r"(?:Lock|RLock|Semaphore|BoundedSemaphore|Condition)\b"
    r"|[^\n;#]*\b(?:Lock|RLock|Semaphore|BoundedSemaphore|Condition)\b)",
    re.MULTILINE,
)
# `using Clock = std::chrono::steady_clock;` or a typedef of one: the alias's
# `::now(` is a clock read too.
CLOCK_ALIAS = re.compile(r"\busing\s+(\w+)\s*=\s*(?:std\s*::\s*)?"
                         r"(?:chrono\s*::\s*)?"
                         r"(?:steady_clock|system_clock|high_resolution_clock)"
                         r"\s*;|\btypedef\s+(?:std\s*::\s*)?"
                         r"(?:chrono\s*::\s*)?"
                         r"(?:steady_clock|system_clock|high_resolution_clock)"
                         r"\s+(\w+)\s*;")
# `using P = talos::event::Poller;` (or C++20 clocks) in node code: `P::now()`
# reads the clock.
NODE_CLOCK_ALIAS = re.compile(
    r"\busing\s+(\w+)\s*=\s*(?:(?:talos|event)\s*::\s*)*Poller\s*;"
    r"|\btypedef\s+(?:(?:talos|event)\s*::\s*)*Poller\s+(\w+)\s*;"
    r"|\busing\s+(\w+)\s*=\s*(?:std\s*::\s*)?(?:chrono\s*::\s*)?"
    r"(?:utc_clock|tai_clock|gps_clock|file_clock)\s*;"
    r"|\btypedef\s+(?:std\s*::\s*)?(?:chrono\s*::\s*)?"
    r"(?:utc_clock|tai_clock|gps_clock|file_clock)\s+(\w+)\s*;"
)
TS_TIME_PATTERNS = {
    "sleep": re.compile(r"\bsetTimeout\s*\(", re.MULTILINE),
    "clock": re.compile(r"\b(Date|performance)\s*\.\s*now\s*\(", re.MULTILINE),
}
RETRY_PATTERN = re.compile(r"\bflaky\s*=\s*(?:True|1)\b|--flaky_test_attempts",
                           re.MULTILINE)


def is_test_source(path):
    name = os.path.basename(path)
    return (name in ("test.cc", "test.cpp", "test.py") or
            name.endswith(("_test.cc", "_test.cpp", "_test.py")) or
            (name.startswith("test_") and name.endswith(".py")))


def is_test_helper(path):
    stem, suffix = os.path.splitext(os.path.basename(path))
    return suffix in SOURCE_SUFFIXES and (
        stem == "testing" or
        stem.endswith(("_test_support", "_test_helpers", "_testing")) or
        (suffix in (".h", ".hpp") and "testdata" in path.split("/")[:-1]))


def is_studio_test(path):
    return path.startswith(STUDIO_TESTS) and path.endswith((".ts", ".tsx"))


def is_retry_config(path):
    name = os.path.basename(path)
    return (name in ("BUILD", "BUILD.bazel") or
            name.endswith((".bazelrc", ".bzl", ".sh")) or
            (path.startswith(".github/workflows/") and
             name.endswith((".yaml", ".yml"))))


def _build_declares_node(text):
    """True when a BUILD file invokes any node macro (directly or via an
    aliased `load()`). Falls back to regex on SyntaxError to fail closed."""
    text = text.removeprefix("\ufeff")
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return bool(NODE_MACRO.search(text))
    aliases = set(NODE_MACRO_NAMES)
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
                node.func.id == "load"):
            for kw in node.keywords:
                if (kw.arg and isinstance(kw.value, ast.Constant) and
                        kw.value.value in NODE_MACRO_NAMES):
                    aliases.add(kw.arg)
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
                node.func.id in aliases):
            return True
    return False


def node_packages(files, read):
    """Directories under NODE_ROOTS or an in-tree robot's root whose BUILD
    declares a node, and the framework nodes' packages."""
    packages = set(FRAMEWORK_NODE_PACKAGES)
    roots = NODE_ROOTS + tuple(
        path.split("/", 1)[0] + "/" for path in files
        if path.count("/") == ROBOT_CONFIG.count("/") + 1
        and path.split("/", 1)[1] == ROBOT_CONFIG)
    for path in files:
        if (path.startswith(roots) and
                os.path.basename(path) in ("BUILD", "BUILD.bazel") and
                _build_declares_node(read(path))):
            packages.add(os.path.dirname(path))
    return packages


def in_package(path, packages, build_dirs=None):
    """True when `path` belongs to one of `packages` (directly in it, or in a
    subdirectory below it with no intervening BUILD/BUILD.bazel boundary)."""
    directory = os.path.dirname(path)
    while True:
        if directory in packages:
            return True
        if build_dirs is not None and directory in build_dirs:
            return False
        parent = os.path.dirname(directory)
        if parent == directory:
            return False
        directory = parent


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


def scan(files, read):
    """{(path, kind): [line numbers]} of every hit in `files`."""
    read_clean = lambda p: read(p).removeprefix("\ufeff")
    hits = {}
    packages = node_packages(files, read_clean)
    build_dirs = {
        os.path.dirname(path)
        for path in files
        if os.path.basename(path) in ("BUILD", "BUILD.bazel")
    }
    for path in files:
        patterns = {}
        stripped = None
        line_map = None
        is_test = is_test_source(path) or is_test_helper(path)
        is_node = (not is_test and path.endswith(SOURCE_SUFFIXES) and
                   in_package(path, packages, build_dirs))
        if is_test:
            patterns.update(TEST_TIME_PATTERNS)
        elif is_node:
            patterns.update(NODE_TIME_PATTERNS)
            if path.endswith(".py"):
                patterns["clock"] = re.compile(
                    patterns["clock"].pattern + "|" +
                    PY_NODE_CLOCK_EXTRA.pattern, re.MULTILINE)
                patterns["random"] = PY_NODE_RANDOM_PATTERN
                patterns["io"] = PY_NODE_IO_PATTERN
                patterns["lock"] = PY_NODE_LOCK_PATTERN
        if is_test or is_node:
            stripped, line_map = _strip_comments_with_lines(
                read_clean(path), path, strip_strings=True)
            aliases = {a or b for a, b in CLOCK_ALIAS.findall(stripped)}
            if is_node:
                aliases |= {
                    name
                    for groups in NODE_CLOCK_ALIAS.findall(stripped)
                    for name in groups if name
                }
            if aliases:
                patterns["clock"] = re.compile(
                    patterns["clock"].pattern + r"|\b(" +
                    "|".join(sorted(aliases)) + r")\s*::\s*now\s*\(",
                    re.MULTILINE)
        if is_studio_test(path):
            patterns.update(TS_TIME_PATTERNS)
        if is_retry_config(path):
            patterns["retry"] = RETRY_PATTERN
        if not patterns:
            continue
        if stripped is None:
            stripped, line_map = _strip_comments_with_lines(
                read_clean(path), path)
        starts = None if line_map is not None else _line_starts(stripped)
        for kind, pattern in patterns.items():
            lines = []
            last_line = 0
            for match in pattern.finditer(stripped):
                if line_map is not None:
                    number = line_map[match.start()] if line_map else 1
                else:
                    number = bisect.bisect_right(starts, match.start())
                if number != last_line:
                    lines.append(number)
                    last_line = number
            if lines:
                hits[(path, kind)] = lines
    return hits


ALLOWED_KINDS = ("sleep", "clock", "random", "io", "lock", "retry")


# A test's reviewed reason starts with one of these, the lane of the test
# the line is for (docs/TESTING.md \u00a79).
LANES = ("fast", "heavy", "integration", "e2e", "perf", "soak")


def claimed_lane(reason):
    """The lane a reason's first word names (`integration: ...`), or None."""
    word = reason.split(None, 1)[0].rstrip(":,;").lower() if reason else ""
    return word if word in LANES else None


def test_rule_lanes(files, read):
    """{path: {(label, lane), ...}} for every Bazel test rule's own source:
    a rule with `main` owns that file, a rule with a `<name>.py` source owns
    that one, any other test rule owns all its `srcs`. A module a test only
    imports is not its own source. The lane is trace.rule_lane of the rule's
    tags, `unknown` when they are not a literal list or `**kwargs` may pass
    them."""
    owned = {}
    for path in files:
        if os.path.basename(path) not in ("BUILD", "BUILD.bazel"):
            continue
        try:
            tree = ast.parse(read(path).removeprefix("\ufeff"))
        except SyntaxError:
            continue
        package = os.path.dirname(path)
        for call in ast.walk(tree):
            if not (isinstance(call, ast.Call) and
                    isinstance(call.func, ast.Name) and
                    call.func.id.endswith("_test")):
                continue
            kws = {kw.arg: kw.value for kw in call.keywords if kw.arg}
            name = kws.get("name")
            name = name.value if isinstance(name, ast.Constant) else "?"
            tags = _string_list(kws["tags"]) if "tags" in kws else []
            if tags is None or any(kw.arg is None for kw in call.keywords):
                lane = "unknown"
            else:
                lane = trace.rule_lane(set(tags))
            srcs = _string_list(kws.get("srcs")) or []
            main = kws.get("main")
            if isinstance(main, ast.Constant) and isinstance(main.value, str):
                own = [main.value]
            elif f"{name}.py" in srcs:
                own = [f"{name}.py"]
            else:
                own = srcs
            for src in own:
                if src.startswith(("@", "//")):
                    continue
                src = os.path.normpath(
                    os.path.join(package, src.removeprefix(":")))
                owned.setdefault(src, set()).add((f"//{package}:{name}", lane))
    return owned


def _string_list(node):
    """The strings of a literal list or tuple of string constants, else
    None."""
    if not isinstance(node, (ast.List, ast.Tuple)):
        return None
    values = [elt.value for elt in node.elts
              if isinstance(elt, ast.Constant) and isinstance(elt.value, str)]
    return values if len(values) == len(node.elts) else None


BASELINE = "baseline:"

# The baseline is closed: every (path, kind) a `baseline:` line may name,
# with the most hits it may hold. They are the hits each pattern already had
# when the lint learned it (AGENTS.md "Verification practice" 9). A new hit
# is fixed or reviewed with a lane and a reason, never baselined, so adding
# a key or raising a count here loosens the judge (practice 4). A key whose
# line is gone, or a line below its count, is the baseline shrinking.
FROZEN_BASELINE = {
    ("bench/main_processor/simulation/cpp_full_graph_sim_test.py", "clock"): 1,
    ("bench/main_processor/simulation/soak_test.py", "clock"): 1,
    ("examples/mujoco_rig/shot_test.py", "clock"): 1,
    ("studio/bridge/bandwidth_test.py", "clock"): 2,
    ("talOS/launcher/session_report_live_test.py", "clock"): 3,
    ("talOS/mechanisms/stall_homing_sim_test.py", "clock"): 1,
    ("talOS/rtms/test.cc", "clock"): 2,
    ("talOS/simulation/bench_faults_test.py", "clock"): 1,
    ("talOS/simulation/sim_gateway_test.py", "clock"): 2,
    ("tools/scaffold_sim_test.py", "clock"): 1,
    ("tools/test_rio_in_the_loop.py", "clock"): 4,
}


def parse_allowlist(text):
    """({(path, kind): count or None}, [errors], {(path, kind): reason},
    {(path, kind): baseline count}) from the allowlist's text. A line whose
    reason starts `baseline:` records hits observed unreviewed when a
    pattern was added: it needs a count, may sit beside one reviewed line
    of the same file and kind, and the two counts add up."""
    text = text.removeprefix("\ufeff")
    entries, errors, reasons, baseline = {}, [], {}, {}
    for number, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        fields = line.split(None, 2)
        count = None
        if len(fields) == 3 and fields[2][:1].isdigit():
            first, _, reason = fields[2].partition(" ")
            count = int(first) if first.isdigit() and int(first) > 0 else 0
            fields[2] = reason.strip()
        if (len(fields) < 3 or not fields[2] or count == 0 or
                fields[1] not in ALLOWED_KINDS):
            errors.append(f"{ALLOWLIST}:{number}: want `<path> sleep|clock|"
                          f"random|io|lock|retry [<count>] <reason>`: {line}")
            continue
        key = (fields[0], fields[1])
        observed = fields[2].startswith(BASELINE)
        if key in (baseline if observed else reasons):
            errors.append(f"{ALLOWLIST}:{number}: duplicate entry for "
                          f"`{fields[0]} {fields[1]}`")
            continue
        if observed and count is None:
            errors.append(f"{ALLOWLIST}:{number}: a baseline line needs its "
                          f"count: {line}")
            continue
        if observed:
            baseline[key] = count
        else:
            reasons[key] = fields[2]
            entries[key] = count
    for key, count in baseline.items():
        if key in entries and entries[key] is None:
            errors.append(f"{ALLOWLIST}: `{key[0]} {key[1]}` has a baseline "
                          f"line beside a line with no count")
        entries[key] = (entries.get(key) or 0) + count
    return entries, errors, reasons, baseline


def lint(files, read, allowlist_text, out=sys.stdout):
    """Prints each failure; returns how many there were."""
    hits = scan(files, read)
    allowed, errors, reasons, baseline = parse_allowlist(allowlist_text)
    for error in errors:
        print(error, file=out)
    failures = len(errors)
    for (path, kind), count in sorted(baseline.items()):
        frozen = FROZEN_BASELINE.get((path, kind))
        if frozen is None:
            failures += 1
            print(f"{ALLOWLIST}: `{path} {kind}` is no hit the baseline "
                  f"froze (FROZEN_BASELINE in tools/lint_test_time.py); a "
                  f"new hit is removed, or reviewed above with its lane and "
                  f"reason, not baselined", file=out)
        elif count > frozen:
            failures += 1
            print(f"{ALLOWLIST}: `{path} {kind}` baseline {count} is above "
                  f"its frozen {frozen}; the baseline only shrinks", file=out)
    # Judged once the allowlist parses: a malformed baseline line is not
    # yet a missing one.
    for path, kind in sorted(set(FROZEN_BASELINE) - set(baseline)
                             if not errors else ()):
        failures += 1
        print(f"{ALLOWLIST}: `{path} {kind}` is frozen with no baseline "
              f"line; delete its key from FROZEN_BASELINE in "
              f"tools/lint_test_time.py, so the frozen set shrinks with the "
              f"baseline", file=out)
    owned = test_rule_lanes(files, read)
    for (path, kind), reason in sorted(reasons.items()):
        lane = claimed_lane(reason)
        if lane is None and (is_test_source(path) or is_test_helper(path) or
                             is_studio_test(path)):
            failures += 1
            rules = sorted(f"{label} ({rule_lane})"
                           for label, rule_lane in owned.get(path, ()))
            print(f"{ALLOWLIST}: `{path} {kind}` names no lane; a test's "
                  f"reason starts with its lane ({', '.join(LANES)}), the "
                  f"one its target's tags put it in (docs/TESTING.md §9)" +
                  (f": {', '.join(rules)}" if rules else ""), file=out)
            continue
        wrong = sorted(f"{label} ({rule_lane})"
                       for label, rule_lane in owned.get(path, ())
                       if lane and rule_lane != lane)
        if wrong:
            failures += 1
            print(f"{ALLOWLIST}: `{path} {kind}` says {lane}, but its test "
                  f"is in another lane: {', '.join(wrong)} (docs/TESTING.md "
                  f"§9: a target's lane is its tag). Tag the target or "
                  f"correct the reason.", file=out)
    for (path, kind), lines in sorted(hits.items()):
        where = ", ".join(str(n) for n in lines)
        if (path, kind) not in allowed:
            failures += 1
            if kind == "random":
                print(f"{path}:{where}: {kind} (METHODOLOGY.md §9; REQ-RT-17)."
                      f" Node code must be deterministic; remove randomness "
                      f"or list it in {ALLOWLIST} with its reason.",
                      file=out)
            elif kind in ("io", "lock"):
                print(f"{path}:{where}: {kind} (RULES.md 3; METHODOLOGY.md §10;"
                      f" REQ-RT-06, REQ-RT-17). Node code must not do blocking"
                      f" I/O, locks, logging, or print; move it out of node"
                      f" code or list non-update() uses in {ALLOWLIST} with a"
                      f" count and reason.", file=out)
            else:
                print(f"{path}:{where}: {kind} (docs/TESTING.md §6.1, §8.1; "
                      f"METHODOLOGY.md §9). Wait on an event, take the clock "
                      f"as a parameter, or list it in {ALLOWLIST} with its "
                      f"reason.", file=out)
            continue
        count = allowed[(path, kind)]
        if count is not None and len(lines) > count:
            failures += 1
            if kind in ("io", "lock"):
                print(f"{path}:{where}: {len(lines)} {kind} hits, {count} "
                      f"allowed by {ALLOWLIST} (RULES.md 3; METHODOLOGY.md "
                      f"§10).", file=out)
            elif kind == "random":
                print(f"{path}:{where}: {len(lines)} {kind} hits, {count} "
                      f"allowed by {ALLOWLIST} (METHODOLOGY.md §9; REQ-RT-17).",
                      file=out)
            else:
                print(f"{path}:{where}: {len(lines)} {kind} hits, {count} "
                      f"allowed by {ALLOWLIST} (docs/TESTING.md §6.1, §8.1). "
                      f"Wait on an event or take the clock as a parameter.",
                      file=out)
        elif count is not None and len(lines) < count:
            failures += 1
            observed = baseline.get((path, kind), 0)
            if observed:
                fewer = count - len(lines)
                lower = (f"lower its baseline line to {observed - fewer}"
                         if fewer < observed else
                         f"delete its baseline line and lower the other to "
                         f"{len(lines)}")
                print(f"{ALLOWLIST}: `{path} {kind}` allows {count} hits "
                      f"(baseline {observed}), more than its {len(lines)}; "
                      f"{lower}", file=out)
            else:
                print(f"{ALLOWLIST}: `{path} {kind} {count}` allows more than "
                      f"its {len(lines)} hits; lower it to {len(lines)}",
                      file=out)
    for path, kind in sorted(set(allowed) - set(hits)):
        failures += 1
        print(f"{ALLOWLIST}: stale entry `{path} {kind}`: no such hit left; "
              f"delete the line", file=out)
    if not failures:
        print(f"no new test-time or retry hits ({len(allowed)} allowlisted)",
              file=out)
    return failures


def tracked_files():
    listing = subprocess.run(["git", "ls-files", "-z"], capture_output=True,
                             check=True).stdout.decode()
    return [path for path in listing.split("\0")
            if path and not path.startswith("third_party/")]


def read_file(path):
    try:
        with open(path, encoding="utf-8-sig", errors="replace") as f:
            return f.read()
    except (FileNotFoundError, IsADirectoryError):
        return ""


def main():
    files = tracked_files()
    return 1 if lint(files, read_file, read_file(ALLOWLIST)) else 0


if __name__ == "__main__":
    sys.exit(main())
