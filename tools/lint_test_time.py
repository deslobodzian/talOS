"""Lints tests and node code for wall-clock time, randomness, blocking I/O,
locks, and test retries.

    python3 tools/lint_test_time.py [--base REV] [--root DIR] [--allowlist PATH]

RULES.md 3, docs/TESTING.md §6.1 and §8.1, docs/METHODOLOGY.md §9 and §10
(REQ-RT-06, REQ-RT-17). Over the tracked files it finds:

- `sleep`: a sleep call (`sleep_for`, `sleep_until`, `usleep`, `nanosleep`,
  `clock_nanosleep`, `sleep(`, `time.sleep(`, `asyncio.sleep(`), a wait on
  no descriptor with a nonzero timeout (`poll(nullptr, 0, 20)`, `ppoll`,
  `select(0, nullptr, nullptr, nullptr, &tv)`,
  `select.select([], [], [], t)`) or a `threading.Timer(` in a test source
  or a node package's source, and in a C++ test source a
  `RealtimeEventLoop`'s `run_for(` (`x.run_for(` or `x->run_for(` where the
  nearest declaration of `x` above it names `RealtimeEventLoop` or an alias
  the file declares of it, as its type, its first template argument
  (`std::unique_ptr<...>`) or an `auto` initializer's type; `f().run_for(`
  where `f` is so declared to return one; a temporary's; not through a
  template parameter or a declaration below the call: REALTIME_LOOP's
  comment; a `SimulatedEventLoop`'s is simulated time);
- `clock`: a wall-clock read (`steady_clock::now`, `system_clock::now`,
  `high_resolution_clock::now`, the same through an alias the file declares,
  `using Clock = std::chrono::steady_clock;` then `Clock::now()`,
  `time.time(`, `time.monotonic(`) in test sources and node code, in test
  sources also `clock_gettime(`, `gettimeofday(`, `timespec_get(`,
  `Poller::now(` (and aliases of `Poller`) and Python
  `time.clock_gettime[_ns](`, `time.time_ns(`, `time.monotonic_ns(`,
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
is closed: a `baseline:` line fails unless the tree's
tools/lint_test_time_frozen.txt holds its path and kind with exactly its
count, and a frozen key with no `baseline:` line fails, so the frozen set
shrinks with the baseline and a lowered line cannot grow back; a tree
without that file has no baseline. With `--base REV` (tools/source_lints.sh
passes CI's and prepush's), each frozen entry is also held to its count at
the merge base with `REV` (a base without the file holds no entry; a true
rename may keep its old count or lower once the old key is gone), so one
commit cannot raise both files together; without `--base` the summary says
no base comparison ran. A reviewed line for a test
source, test helper or Studio test fails unless its reason's first word is
a lane (`integration: ...`; fast, heavy, integration, e2e, perf, soak) or
names the build that runs it outside Bazel (`gradle:`, `script:`). Node
code has no test lane, so its lines need none.

A Bazel lane is verified against the BUILD files' text (BuildGraph): the
test rules that run the file are those that list it (`srcs`, `hdrs`,
`textual_hdrs`, `main`, a js_test's `entry_point` and `fixed_args`, the
latter beside its runner) and those that depend (`deps`,
`implementation_deps`, through libraries and aliases) on a library that
lists it; the claim must be the cheapest of their lanes (trace.rule_lane;
a rule's lane is `unknown` when its tags are not readable, a select(), or
`**kwargs` may pass them). The lint reads a file's literals, its own
names, `+`, `select()` (every branch), `glob()` over the tracked files, a
dict's `get`/`items`/`keys`/`values`, and a comprehension over those, so a
test rule per entry of a dict is read. It fails a claim (fail closed) when
no rule runs the file, when a rule of the file's package that is a test or
of a kind it does not know has files it cannot read (a name loaded from a
.bzl file, a call it does not evaluate), when a rule of a kind it does not
know lists the file (a test macro whose name does not end `_test`, or one
loaded under another rule's name: kinds are classified by the loaded
symbol), or when the file's BUILD does not parse. Where it cannot follow
(a known non-test rule such as a cc_binary builds the file, a library of
the package lists files it cannot read, or a rule's deps cannot be read),
it prints the claim as `unverified lane claim` and counts it in the
summary line. `gradle:` fails unless a tracked build.gradle sits above a
`src/test/` directory holding the file and no Bazel test runs it;
`script:` fails unless a file under .github/workflows/ names it and no
Bazel test rule's own source it is (its `main`, a py_test's `<name>.py`,
a js_test's `fixed_args`, else its `srcs`), and is printed unverified when
a Bazel test imports it. The lint does not see a rule outside the file's
package that may list it through a value it cannot read, nor a test in
another repository (a robot repository) that depends on a public helper.
Exits 1 on any failure.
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
        r"|\bPoller\s*::\s*now\s*\(" +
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
# In a test source, an alias of the Poller: `P::now()` reads the node clock.
POLLER_ALIAS = re.compile(
    r"\busing\s+(\w+)\s*=\s*(?:(?:talos|event)\s*::\s*)*Poller\s*;"
    r"|\btypedef\s+(?:(?:talos|event)\s*::\s*)*Poller\s+(\w+)\s*;")
# A RealtimeEventLoop's run_for(d) waits d of real time; a
# SimulatedEventLoop's advances simulated time. A test source's
# `x.run_for(` or `x->run_for(` is a sleep when the nearest declaration of
# `x` above it names RealtimeEventLoop, or an alias the file declares of
# it (`using RecordingLoop = RealtimeEventLoop<log::LogWriter>;`), as its
# type or its type's first template argument (`std::unique_ptr<...>`), or
# declares it `auto` from one (`auto x = RealtimeEventLoop<>{env};`,
# `auto x = std::make_unique<RealtimeEventLoop<>>(env);`). So is
# `f().run_for(` or `f()->run_for(` (also `obj.f()` and `this->f()`) when
# the nearest declaration of `f` above it returns one, and a temporary,
# `RealtimeEventLoop<>{env}.run_for(`. Not followed: a template parameter,
# a declaration below the call (a method defined after its use), an
# accessor whose arguments hold parentheses, and `auto` from any other
# call (`auto x = MakeLoop();`).
REALTIME_LOOP = "RealtimeEventLoop"
REALTIME_LOOP_ALIAS = re.compile(
    r"\busing\s+(\w+)\s*=\s*(?:\w+\s*::\s*)*" + REALTIME_LOOP + r"\b[^;]*;"
    r"|\btypedef\s+(?:\w+\s*::\s*)*" + REALTIME_LOOP + r"\b[^;]*?(\w+)\s*;")
RUN_FOR_CALL = re.compile(
    r"(?:(?<![\w.>])(\w+)"
    r"|(?<!\w)(\w+)\s*(?:<[^;{}()]*>)?\s*(?:\([^(){};]*\)|\{[^{}();]*\}))"
    r"\s*(?:\.|->)\s*run_for\s*\(")
# The type an `auto` declaration's initializer makes: a smart pointer's
# argument (`std::make_unique<T>(`) or the type it names (`T{...}`).
AUTO_INITIALIZER = re.compile(
    r"\s*(?:(?:std\s*::\s*)?make_(?:unique|shared)\s*<\s*(?:const\s+)?"
    r"(?:\w+\s*::\s*)*(\w+)|(?:\w+\s*::\s*)*(\w+))")
TEMPLATE_ARGUMENT = re.compile(r"<\s*(?:const\s+)?(?:\w+\s*::\s*)*(\w+)")
NOT_A_TYPE = frozenset({"return", "co_return", "throw", "delete", "new",
                        "case", "else", "goto", "sizeof", "do"})


def realtime_run_for(stripped):
    """Offsets of each `x.run_for(` (or `f().run_for(`) in C++ source
    `stripped` whose `x` (or `f`'s result) is, by its nearest declaration
    above, a RealtimeEventLoop, and of each such call on a temporary."""
    realtime = {REALTIME_LOOP} | {
        a or b for a, b in REALTIME_LOOP_ALIAS.findall(stripped)}
    offsets, declarations = [], {}

    def declares_realtime(declared):
        if declared.group(2) in realtime:
            return True
        argument = TEMPLATE_ARGUMENT.match(declared.group(3) or "")
        if argument and argument.group(1) in realtime:
            return True
        if declared.group(2) == "auto" and stripped[declared.end() - 1] == "=":
            made = AUTO_INITIALIZER.match(stripped, declared.end())
            return bool(made) and (made.group(1) or made.group(2)) in realtime
        return False

    for call in RUN_FOR_CALL.finditer(stripped):
        name = call.group(1) or call.group(2)
        if call.group(2) and name in realtime:
            offsets.append(call.start())  # a temporary
            continue
        if name not in declarations:
            declarations[name] = re.compile(
                r"(?<![\w.>:])((?:\w+\s*::\s*)*(\w+))\s*(<[^;{}()]*>)?"
                r"\s*(?:const\s*)?[&*]*\s*\b" + re.escape(name) +
                r"\s*[{(;=,)]")
        last = None
        for declared in declarations[name].finditer(stripped, 0,
                                                    call.start()):
            if declared.group(2) not in NOT_A_TYPE:
                last = declared
        if last is not None and declares_realtime(last):
            offsets.append(call.start())
    return offsets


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
    """Directories under NODE_ROOTS, an in-tree robot's root, or a standalone
    robot's root (`main_processor/configuration/robot.toml` at top level)
    whose BUILD declares a node, and the framework nodes' packages."""
    packages = set(FRAMEWORK_NODE_PACKAGES)
    roots = NODE_ROOTS + tuple(
        path.split("/", 1)[0] + "/" for path in files
        if path.count("/") == ROBOT_CONFIG.count("/") + 1
        and path.split("/", 1)[1] == ROBOT_CONFIG)
    if ROBOT_CONFIG in files:
        roots += ("main_processor/",)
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
            aliases |= {
                name
                for groups in (NODE_CLOCK_ALIAS if is_node else
                               POLLER_ALIAS).findall(stripped)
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
        extra = {}
        if is_test and path.endswith((".cc", ".h", ".cpp", ".hpp")):
            extra["sleep"] = realtime_run_for(stripped)
        for kind, pattern in patterns.items():
            lines = []
            last_line = 0
            offsets = sorted([match.start()
                              for match in pattern.finditer(stripped)] +
                             extra.get(kind, []))
            for offset in offsets:
                if line_map is not None:
                    number = line_map[offset] if line_map else 1
                else:
                    number = bisect.bisect_right(starts, offset)
                if number != last_line:
                    lines.append(number)
                    last_line = number
            if lines:
                hits[(path, kind)] = lines
    return hits


ALLOWED_KINDS = ("sleep", "clock", "random", "io", "lock", "retry")


# A test's reviewed reason starts with one of these, the lane of the test
# the line is for (docs/TESTING.md §9).
LANES = ("fast", "heavy", "integration", "e2e", "perf", "soak")
# A test no Bazel rule runs names the build that runs it instead: `gradle`
# for a GradleRIO test (`./gradlew test` under a build.gradle's src/test),
# `script` for a program a CI workflow runs directly.
OUTSIDE_BAZEL = ("gradle", "script")
WORKFLOWS = ".github/workflows/"

# Rule kinds the lane check knows. A kind ending `_test` is a test rule; a
# library's tests are the test rules that depend on it, through other
# libraries and aliases (`deps`, `implementation_deps`, an alias's
# `actual`); an inert rule only names files; any other known kind builds or
# runs code that is no test target of its own. A kind the lint does not
# know may be a test macro, so a claim it may run cannot be verified.
LIBRARY_KINDS = frozenset({"alias", "cc_library", "js_library",
                           "objc_library", "py_library"})
INERT_KINDS = frozenset({"exports_files", "filegroup", "package",
                         "test_suite"})
NOT_TEST_KINDS = frozenset({
    "cc_binary", "cc_shared_library", "copy_to_bin", "flatbuffer_cc_library",
    "genrule", "js_binary", "js_run_binary", "npm_link_all_packages",
    "py_binary", "rio_stage_manifest", "stamped_web_dist", "studio_webroot",
    "talos_bundle", "talos_cc_node", "talos_cc_shared_node", "talos_messages",
    "talos_py_node", "talos_sim", "talos_topic_problem", "vite_binary",
})
# The attributes whose files a rule compiles or runs; `entry_point` and
# `fixed_args` are a js_test's, the first resolved against its `chdir`, the
# second beside its entry point.
LISTING_ATTRS = ("srcs", "hdrs", "textual_hdrs", "main", "entry_point",
                 "fixed_args")
DEP_ATTRS = ("deps", "implementation_deps", "actual")


def claimed_lane(reason):
    """The lane a reason's first word names (`integration: ...`), or None."""
    word = reason.split(None, 1)[0].rstrip(":,;").lower() if reason else ""
    return word if word in LANES + OUTSIDE_BAZEL else None


class Unknown:
    """A BUILD value the lint cannot read, and why."""

    def __init__(self, why):
        self.why = why


class Select:
    """A `select()`: every branch's value, any of which a build may take."""

    def __init__(self, branches):
        self.branches = branches


def _glob(patterns, exclude, package_files):
    """The files of a package (`package_files`, paths relative to it, no
    subpackage's) a Bazel glob matches: `*` within a segment, `**` across
    any number of them."""

    def regex(pattern):
        segments = pattern.split("/")
        out = ""
        for i, segment in enumerate(segments):
            last = i == len(segments) - 1
            if segment == "**":
                out += "(?:[^/]+/)*" + ("[^/]+" if last else "")
            else:
                out += (re.escape(segment).replace(r"\*", "[^/]*") +
                        ("" if last else "/"))
        return re.compile(out + "$")

    include = [regex(p) for p in patterns]
    excluded = [regex(p) for p in exclude]
    return [f for f in sorted(package_files)
            if any(r.match(f) for r in include) and
            not any(r.match(f) for r in excluded)]


def _add(left, right):
    if isinstance(left, Unknown):
        return left
    if isinstance(right, Unknown):
        return right
    if isinstance(left, Select):
        return Select([_add(b, right) for b in left.branches])
    if isinstance(right, Select):
        return Select([_add(left, b) for b in right.branches])
    if isinstance(left, list) and isinstance(right, list):
        return left + right
    if isinstance(left, str) and isinstance(right, str):
        return left + right
    return Unknown("a `+` the lint cannot add")


def _eval(node, env, package_files):
    """The value of a BUILD expression: constants, lists, dicts, the file's
    own names, `+`, `select()`, `glob()` over the tracked files, a dict's
    `get`, `items`, `keys` and `values`; anything else is Unknown."""
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, (ast.List, ast.Tuple)):
        items = [_eval(e, env, package_files) for e in node.elts]
        for item in items:
            if isinstance(item, Unknown):
                return item
            if isinstance(item, Select):
                return Unknown("a select() inside a list")
        return items
    if isinstance(node, ast.Dict):
        if any(k is None for k in node.keys):
            return Unknown("a `**` in a dict")
        keys = [_eval(k, env, package_files) for k in node.keys]
        values = [_eval(v, env, package_files) for v in node.values]
        for item in keys + values:
            if isinstance(item, (Unknown, Select)):
                return Unknown("a dict holding a value the lint cannot read")
        if not all(isinstance(k, (str, int, bool)) for k in keys):
            return Unknown("a dict with a key the lint cannot read")
        return dict(zip(keys, values))
    if isinstance(node, ast.Name):
        return env.get(node.id, Unknown(f"`{node.id}`, a name the file does "
                                        f"not define"))
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        return _add(_eval(node.left, env, package_files),
                    _eval(node.right, env, package_files))
    if isinstance(node, ast.Call):
        func = node.func
        args = [_eval(a, env, package_files) for a in node.args]
        kws = {kw.arg: _eval(kw.value, env, package_files)
               for kw in node.keywords if kw.arg}
        if any(kw.arg is None for kw in node.keywords) or any(
                isinstance(v, (Unknown, Select))
                for v in args + list(kws.values())):
            return Unknown(f"`{ast.unparse(func)}()` of a value the lint "
                           f"cannot read")
        if isinstance(func, ast.Name) and func.id == "select" and args:
            if isinstance(args[0], dict):
                return Select(list(args[0].values()))
        if (isinstance(func, ast.Name) and func.id == "glob" and
                package_files is not None and args and
                isinstance(args[0], list) and
                all(isinstance(p, str) for p in args[0]) and
                set(kws) <= {"exclude", "allow_empty"} and
                all(isinstance(p, str) for p in kws.get("exclude", []))):
            return _glob(args[0], kws.get("exclude", []), package_files)
        if isinstance(func, ast.Attribute) and not kws:
            obj = _eval(func.value, env, package_files)
            if isinstance(obj, dict):
                if func.attr == "items" and not args:
                    return [[k, v] for k, v in obj.items()]
                if func.attr == "keys" and not args:
                    return list(obj)
                if func.attr == "values" and not args:
                    return list(obj.values())
                if (func.attr == "get" and 1 <= len(args) <= 2 and
                        isinstance(args[0], (str, int, bool))):
                    return obj.get(args[0], args[1] if len(args) == 2 else
                                   None)
        return Unknown(f"`{ast.unparse(func)}()`")
    return Unknown(f"`{ast.unparse(node)}`")


class Rule:
    """One rule a BUILD file instantiates, its attributes evaluated."""

    def __init__(self, kind, package, attrs, splat=False, why=None):
        self.kind = kind
        self.package = package
        self.attrs = attrs
        self.splat = splat
        # Set when the rule's attributes could not be read at all (a
        # comprehension over a value the lint cannot read).
        self.why = why
        name = attrs.get("name")
        self.label = f"//{package}:{name if isinstance(name, str) else '?'}"

    @property
    def is_test(self):
        return self.kind.endswith("_test")

    def lane(self):
        """trace.rule_lane of its tags, `unknown` when they cannot be read
        (not a literal list, a select(), or `**kwargs` may pass them)."""
        tags = self.attrs.get("tags", Unknown("`**kwargs`") if self.splat
                              else [])
        if (self.why or not isinstance(tags, list) or
                not all(isinstance(t, str) for t in tags)):
            return "unknown"
        return trace.rule_lane(set(tags))

    def _strings(self, value):
        if isinstance(value, Select):
            out = set()
            for branch in value.branches:
                strings = self._strings(branch)
                if isinstance(strings, Unknown):
                    return strings
                out |= strings
            return out
        if isinstance(value, str):
            return {value}
        if isinstance(value, list) and all(isinstance(v, str) for v in value):
            return set(value)
        if isinstance(value, Unknown):
            return value
        return Unknown("not a list of strings")

    def listed(self):
        """(paths, None) of the files the rule names in LISTING_ATTRS, or
        (None, why) when one of them cannot be read."""
        if self.why:
            return None, self.why
        if self.splat and not {"srcs", "main"} <= set(self.attrs):
            return None, "`**kwargs`, which may pass its srcs"
        chdir = self.attrs.get("chdir")
        chdir = chdir if isinstance(chdir, str) else self.package
        entry = self.attrs.get("entry_point")
        # A js_test's runner imports its argument from its own directory
        # (studio/tests/run.mjs).
        runner = (os.path.dirname(_label_path(entry, chdir) or chdir)
                  if isinstance(entry, str) else chdir)
        paths = set()
        for attr in LISTING_ATTRS:
            if attr not in self.attrs:
                continue
            strings = self._strings(self.attrs[attr])
            if isinstance(strings, Unknown):
                return None, f"its {attr}, {strings.why}"
            base = {"entry_point": chdir,
                    "fixed_args": runner}.get(attr, self.package)
            for value in strings:
                path = _label_path(value, base)
                if path:
                    paths.add(path)
        return paths, None

    def own(self):
        """The files that are the test's own source: its `main`, else a
        py_test's `<name>.py`, else a js_test's `fixed_args`, else every
        `srcs`. A module a test only imports is not its own source."""
        paths, _ = self.listed()
        if not paths:
            return set()
        main = self.attrs.get("main")
        name = self.attrs.get("name")
        srcs = self._strings(self.attrs.get("srcs", []))
        if isinstance(main, str):
            return {_label_path(main, self.package)}
        if isinstance(srcs, set) and f"{name}.py" in srcs:
            return {_label_path(f"{name}.py", self.package)}
        if "fixed_args" in self.attrs:
            fixed, _ = Rule(self.kind, self.package, {
                key: self.attrs[key]
                for key in ("fixed_args", "chdir", "entry_point")
                if key in self.attrs}).listed()
            return (fixed or set()) - Rule(self.kind, self.package, {
                key: self.attrs[key] for key in ("chdir", "entry_point")
                if key in self.attrs}).listed()[0] or set()
        return {_label_path(s, self.package)
                for s in (srcs if isinstance(srcs, set) else ())} - {None}

    def deps(self):
        """(labels, None) of what it depends on through DEP_ATTRS, every
        select() branch included, or (None, why)."""
        if self.why:
            return None, self.why
        if self.splat and not {"deps", "implementation_deps"} <= set(
                self.attrs):
            return None, "`**kwargs`, which may pass its deps"
        labels = set()
        for attr in DEP_ATTRS:
            if attr not in self.attrs:
                continue
            strings = self._strings(self.attrs[attr])
            if isinstance(strings, Unknown):
                return None, f"its {attr}, {strings.why}"
            labels |= {lbl for lbl in (_label(s, self.package)
                                       for s in strings) if lbl}
        return labels, None


def _label(value, package):
    """A dependency's label as `//pkg:name`, None for another repository."""
    if value.startswith("@talos//"):
        value = value.removeprefix("@talos")
    if value.startswith("@"):
        return None
    if value.startswith("//"):
        pkg, _, name = value[2:].partition(":")
        return f"//{pkg}:{name or os.path.basename(pkg)}"
    return f"//{package}:{value.removeprefix(':')}"


def _label_path(value, package):
    """The workspace path a file in a rule's attribute names, None for
    another repository's."""
    if value.startswith("@talos//"):
        value = value.removeprefix("@talos")
    if value.startswith("@"):
        return None
    if value.startswith("//"):
        pkg, _, name = value[2:].partition(":")
        return os.path.normpath(os.path.join(pkg, name or
                                             os.path.basename(pkg)))
    return os.path.normpath(os.path.join(package, value.removeprefix(":")))


def _rules_of_build(path, text, package_files):
    """The rules a BUILD file instantiates, at its top level or in a
    comprehension over its own literals, or None when it does not parse."""
    package = os.path.dirname(path)
    try:
        tree = ast.parse(text.removeprefix("﻿"))
    except SyntaxError:
        return None
    env, kinds, rules = {}, {}, []

    def kind_of(func):
        if isinstance(func, ast.Name):
            return kinds.get(func.id, func.id)
        if isinstance(func, ast.Attribute):
            return func.attr
        return "?"

    def rule(call, scope):
        attrs = {kw.arg: _eval(kw.value, scope, package_files)
                 for kw in call.keywords if kw.arg}
        return Rule(kind_of(call.func), package, attrs,
                    splat=any(kw.arg is None for kw in call.keywords))

    for stmt in tree.body:
        value = getattr(stmt, "value", None)
        if (isinstance(stmt, ast.Expr) and isinstance(value, ast.Call) and
                isinstance(value.func, ast.Name) and value.func.id == "load"):
            for arg in value.args[1:]:
                if isinstance(arg, ast.Constant):
                    env[arg.value] = Unknown(f"`{arg.value}`, loaded from a "
                                             f".bzl file")
                    kinds[arg.value] = arg.value
            for kw in value.keywords:
                if kw.arg and isinstance(kw.value, ast.Constant):
                    env[kw.arg] = Unknown(f"`{kw.arg}`, loaded from a .bzl "
                                          f"file")
                    kinds[kw.arg] = kw.value.value
        elif (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 and
              isinstance(stmt.targets[0], ast.Name)):
            env[stmt.targets[0].id] = _eval(value, env, package_files)
        elif isinstance(stmt, ast.Expr) and isinstance(value, ast.Call):
            rules.append(rule(value, env))
        elif (isinstance(stmt, ast.Expr) and
              isinstance(value, ast.ListComp) and
              isinstance(value.elt, ast.Call)):
            rules.extend(_comprehension(value, env, package_files, rule,
                                        kind_of, package))
    return rules


def _comprehension(comp, env, package_files, rule, kind_of, package):
    """One rule per binding of a comprehension over a value the file
    defines; one unreadable rule when its iteration cannot be read."""

    def unreadable(why):
        return [Rule(kind_of(comp.elt.func), package, {},
                     why=f"a comprehension over {why}")]

    if len(comp.generators) != 1 or comp.generators[0].is_async:
        return unreadable("more than one `for`")
    gen = comp.generators[0]
    items = _eval(gen.iter, env, package_files)
    if not isinstance(items, list):
        return unreadable(items.why if isinstance(items, Unknown) else
                          "a value that is not a list")
    if isinstance(gen.target, ast.Name):
        names = [gen.target.id]
    elif (isinstance(gen.target, ast.Tuple) and
          all(isinstance(e, ast.Name) for e in gen.target.elts)):
        names = [e.id for e in gen.target.elts]
    else:
        return unreadable("a target the lint cannot bind")
    rules = []
    for item in items:
        if len(names) == 1:
            values = [item]
        elif isinstance(item, list) and len(item) == len(names):
            values = item
        else:
            return unreadable("items that do not unpack")
        scope = {**env, **dict(zip(names, values))}
        keep = True
        for condition in gen.ifs:
            result = _eval(condition, scope, package_files)
            if isinstance(result, (Unknown, Select)):
                return unreadable("a condition the lint cannot read")
            keep = keep and bool(result)
        if keep:
            rules.append(rule(comp.elt, scope))
    return rules


class BuildGraph:
    """Every rule of the tree's BUILD files, for the lane check."""

    def __init__(self, files, read):
        builds = [p for p in files
                  if os.path.basename(p) in ("BUILD", "BUILD.bazel")]
        self.packages = {os.path.dirname(p) for p in builds}
        by_package = {}
        for path in files:
            package = self.package_of(path)
            if package is not None:
                by_package.setdefault(package, []).append(
                    path[len(package) + 1:] if package else path)
        self.rules = []
        # Packages whose BUILD file does not parse: any file in one may be
        # listed by a rule the lint cannot see.
        self.unparsed = set()
        for path in builds:
            package = os.path.dirname(path)
            rules = _rules_of_build(path, read(path),
                                    by_package.get(package, []))
            if rules is None:
                self.unparsed.add(package)
            else:
                self.rules.extend(rules)
        # {path: [rule]} of the rules naming each file, and {package:
        # [(rule, why)]} of the rules whose files cannot be read.
        self.listing, self.unreadable = {}, {}
        for rule in self.rules:
            paths, why = rule.listed()
            if paths is None:
                if rule.kind not in INERT_KINDS:
                    self.unreadable.setdefault(rule.package, []).append(
                        (rule, why))
                continue
            for path in paths:
                self.listing.setdefault(path, []).append(rule)
        self.dependents = {}
        # Rules whose dependencies cannot be read: any library's test may be
        # one of them.
        self.unread_deps = []
        for rule in self.rules:
            labels, why = rule.deps()
            if labels is None:
                if rule.kind not in INERT_KINDS:
                    self.unread_deps.append((rule, why))
                continue
            for label in labels:
                self.dependents.setdefault(label, []).append(rule)

    def package_of(self, path):
        """The package a file belongs to: its nearest directory holding a
        BUILD file, or None."""
        directory = os.path.dirname(path)
        while True:
            if directory in self.packages:
                return directory
            if not directory:
                return None
            directory = os.path.dirname(directory)

    def reach(self, path):
        """What runs `path`: ({(label, lane)} of test rules that list it or
        depend on a library that does, [why the lint cannot verify],
        [why the lint cannot follow])."""
        tests, unknown, unverified = set(), [], []
        package = self.package_of(path)
        if package in self.unparsed:
            unknown.append(f"{package}'s BUILD file does not parse")
        libraries = []
        # A rule of its package whose files cannot be read may list it.
        for rule, why in self.unreadable.get(package, ()):
            if rule.is_test or rule.kind not in (LIBRARY_KINDS |
                                                 NOT_TEST_KINDS):
                unknown.append(f"{rule.label} may run it: {why}")
            elif rule.kind in LIBRARY_KINDS:
                unverified.append(f"{rule.label} may list it: {why}")
        for rule in self.listing.get(path, ()):
            self._classify(rule, tests, unknown, unverified, libraries)
        seen = set()
        while libraries:
            library = libraries.pop()
            if library.label in seen:
                continue
            seen.add(library.label)
            if self.unread_deps:
                rule, why = self.unread_deps[0]
                unverified.append(
                    f"{rule.label}'s deps cannot be read ({why}), so a test "
                    f"may reach {library.label} through it")
            for rule in self.dependents.get(library.label, ()):
                self._classify(rule, tests, unknown, unverified, libraries,
                               via=library.label)
        return tests, unknown, unverified

    @staticmethod
    def _classify(rule, tests, unknown, unverified, libraries, via=None):
        through = f" through {via}" if via else ""
        if rule.is_test:
            tests.add((rule.label, rule.lane()))
        elif rule.kind in LIBRARY_KINDS:
            libraries.append(rule)
        elif rule.kind in INERT_KINDS:
            pass
        elif rule.kind in NOT_TEST_KINDS:
            unverified.append(f"{rule.label}, a {rule.kind}, builds it"
                              f"{through}, and the lint does not follow it to "
                              f"a test")
        else:
            unknown.append(f"{rule.label}{through} is a {rule.kind}, which "
                           f"the lint cannot tell is a test")

    def owners(self, path):
        """{(label, lane)} of the test rules whose own source `path` is."""
        return {(rule.label, rule.lane()) for rule in self.rules
                if rule.is_test and path in rule.own()}


def test_rule_lanes(files, read):
    """{path: {(label, lane), ...}} for every Bazel test rule's own source
    (Rule.own)."""
    owned = {}
    for rule in BuildGraph(files, read).rules:
        if rule.is_test:
            for path in rule.own():
                owned.setdefault(path, set()).add((rule.label, rule.lane()))
    return owned


def _is_gradle_test(path, files):
    """True when `path` is under a src/test directory beside a tracked
    build.gradle."""
    directory = os.path.dirname(path)
    while directory:
        if (f"{directory}/build.gradle" in files and
                path.startswith(f"{directory}/src/test/")):
            return True
        directory = os.path.dirname(directory)
    return False


def check_lane(path, lane, graph, files, read):
    """([failure], [unverified]) for a test file's claimed lane."""
    tests, unknown, unverified = graph.reach(path)
    owners = graph.owners(path)
    listed = ", ".join(sorted(f"{label} ({rule_lane})"
                              for label, rule_lane in tests))
    if lane == "gradle":
        if not _is_gradle_test(path, files):
            return [f"says gradle, but it is not a GradleRIO test (no "
                    f"build.gradle above a src/test directory holding it)"], []
        if tests or unknown:
            return [f"says gradle, but Bazel may run it: "
                    f"{'; '.join(sorted(unknown) + ([listed] if listed else []))}"], []
        return [], []
    if lane == "script":
        if owners:
            return [f"says script, but "
                    f"{', '.join(sorted(label for label, _ in owners))} runs "
                    f"it; name that test's lane"], []
        if not any(path in read(f) for f in files
                   if f.startswith(WORKFLOWS) and f.endswith((".yaml",
                                                                ".yml"))):
            return [f"says script, but no workflow runs it (no file under "
                    f"{WORKFLOWS} names it)"], []
        notes = sorted(set(unknown + unverified))
        if tests:
            notes.append(f"Bazel tests import it, and may run its hits: "
                         f"{listed}")
        return [], notes
    if unknown:
        return [f"says {lane}, but the lint cannot verify it: "
                f"{'; '.join(sorted(unknown))}. List it literally in its test "
                f"rule's srcs"], []
    if not tests and not unverified:
        return [f"says {lane}, but no Bazel rule runs it: list it literally in "
                f"its test rule's srcs (main), or in a library its tests "
                f"depend on; a test outside Bazel names its build "
                f"({', '.join(OUTSIDE_BAZEL)})"], []
    # The claim is the cheapest lane that runs the file: a real-clock hit
    # is judged by the fastest test that compiles or imports it.
    rank = {name: i for i, name in enumerate(LANES)}
    lanes = {rule_lane for _, rule_lane in tests}
    cheapest = (None if "unknown" in lanes or not lanes else
                min(lanes, key=rank.get))
    wrong = sorted(f"{label} ({rule_lane})" for label, rule_lane in tests
                   if cheapest is None and rule_lane == "unknown" or
                   cheapest is not None and cheapest != lane and
                   rank[rule_lane] <= rank[cheapest])
    if wrong:
        return [f"says {lane}, but its test is in another lane: "
                f"{', '.join(wrong)} (docs/TESTING.md §9: a target's lane is "
                f"its tag). Tag the target or correct the reason."], []
    return [], sorted(set(unverified))


BASELINE = "baseline:"

# The baseline is closed: the file below, in the tree being linted, holds
# every (path, kind) a `baseline:` line may name with its exact count (its
# header says why). It is the tree's own, so a tree without it (a fixture,
# another repository running these lints) has no baseline, and every
# `baseline:` line there fails.
FROZEN = "tools/lint_test_time_frozen.txt"


def parse_frozen(text):
    """({(path, kind): count}, [errors]) from the frozen baseline's text."""
    frozen, errors = {}, []
    for number, line in enumerate((text or "").removeprefix(
            "﻿").splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        fields = line.split()
        if (len(fields) != 3 or fields[1] not in ALLOWED_KINDS or
                not fields[2].isdigit() or int(fields[2]) < 1 or
                (fields[0], fields[1]) in frozen):
            errors.append(f"{FROZEN}:{number}: want one `<path> sleep|clock|"
                          f"random|io|lock|retry <count>` per key: {line}")
            continue
        frozen[(fields[0], fields[1])] = int(fields[2])
    return frozen, errors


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


def frozen_growth(current, base, renames=None):
    """Findings for lines of FROZEN (`current`, {(path, kind): count}) that
    the frozen baseline at the merge base (`base`, the same) lacks or holds
    at a lower count: the baseline only shrinks, so one commit cannot raise
    a baseline count in both ALLOWLIST and FROZEN together. `renames` maps
    each path git found renamed since the base to its old path; a renamed
    path may carry its old path's count or lower once the old key is gone."""
    renames = renames or {}
    failures = []
    for (path, kind), count in sorted(current.items()):
        if (path, kind) in base:
            was = base[(path, kind)]
            if count > was:
                failures.append(
                    f"{FROZEN}: `{path} {kind}` count {count} is above {was} "
                    f"at the base; the baseline only shrinks")
            continue
        old = renames.get(path)
        if old is not None and (old, kind) in base and (old,
                                                        kind) not in current:
            was = base[(old, kind)]
            if count > was:
                failures.append(
                    f"{FROZEN}: `{path} {kind}` (renamed from `{old}`) count "
                    f"{count} is above {was} at the base; the baseline only "
                    f"shrinks")
            continue
        failures.append(
            f"{FROZEN}: `{path} {kind} {count}` is not in the frozen list at "
            f"the base; the baseline only shrinks")
    return failures


def base_frozen(base, root=None):
    """({(path, kind): count} of FROZEN at the merge base with `base`,
    {new path: old path} of renames from it to the work tree) for
    `--base REV`; ValueError when git cannot say or the base file is
    malformed or not a regular file. A merge base without FROZEN holds no
    entry, so every line a branch introduces fails under --base."""

    def git(*args):
        proc = subprocess.run(["git", *args], cwd=root, capture_output=True)
        if proc.returncode:
            raise ValueError(f"--base {base}: git {' '.join(args)}: "
                             f"{proc.stderr.decode(errors='replace').strip()}")
        return proc.stdout.decode("utf-8", errors="replace")

    rev = git("merge-base", base, "HEAD").strip()
    ls = git("ls-tree", rev, "--", FROZEN).strip()
    if not ls:
        return {}, {}
    parts = ls.split(None, 3)
    if len(parts) < 3 or parts[1] != "blob" or parts[0] == "120000":
        raise ValueError(
            f"--base {base}: {FROZEN} at {rev} is not a regular file")
    counts, errors = parse_frozen(git("show", f"{rev}:{FROZEN}"))
    if errors:
        raise ValueError(f"--base {base}: {FROZEN} at {rev} does not parse: "
                         f"{errors[0]}")
    fields = git("diff", "-M", "--name-status", "-z", rev, "--").split("\0")
    renames, i = {}, 0
    while i < len(fields) and fields[i]:
        if fields[i][:1] in "RC":
            if fields[i][0] == "R":
                renames[fields[i + 2]] = fields[i + 1]
            i += 3
        else:
            i += 2
    return counts, renames


def lint(files, read, allowlist_text, out=sys.stdout, base=None):
    """Prints each failure; returns how many there were. The frozen
    baseline is the tree's own FROZEN file, read through `read`. `base` is
    `base_frozen`'s answer for `--base`: FROZEN is then held against the
    merge base (`frozen_growth`)."""
    hits = scan(files, read)
    allowed, errors, reasons, baseline = parse_allowlist(allowlist_text)
    frozen_set, frozen_errors = parse_frozen(
        read(FROZEN) if FROZEN in files else "")
    errors += frozen_errors
    if base is not None:
        base_counts, renames = base
        errors += frozen_growth(frozen_set, base_counts, renames)
    for error in errors:
        print(error, file=out)
    failures = len(errors)
    for (path, kind), count in sorted(baseline.items()):
        frozen = frozen_set.get((path, kind))
        if frozen is None:
            failures += 1
            print(f"{ALLOWLIST}: `{path} {kind}` is no hit the baseline "
                  f"froze ({FROZEN}); a new hit is removed, or reviewed "
                  f"above with its lane and reason, not baselined", file=out)
        elif count > frozen:
            failures += 1
            print(f"{ALLOWLIST}: `{path} {kind}` baseline {count} is above "
                  f"its frozen {frozen}; the baseline only shrinks", file=out)
        elif count < frozen:
            failures += 1
            print(f"{ALLOWLIST}: `{path} {kind}` baseline {count} is below "
                  f"its frozen {frozen}; lower its line in {FROZEN} to "
                  f"{count}, so the baseline cannot grow back", file=out)
    # Judged once the allowlist parses: a malformed baseline line is not
    # yet a missing one.
    for path, kind in sorted(set(frozen_set) - set(baseline)
                             if not errors else ()):
        failures += 1
        print(f"{ALLOWLIST}: `{path} {kind}` is frozen with no baseline "
              f"line; delete its line from {FROZEN}, so the frozen set "
              f"shrinks with the baseline", file=out)
    graph = BuildGraph(files, read)
    tracked = set(files)
    unverified = 0
    for (path, kind), reason in sorted(reasons.items()):
        if not (is_test_source(path) or is_test_helper(path) or
                is_studio_test(path)):
            continue
        lane = claimed_lane(reason)
        if lane is None:
            failures += 1
            rules = sorted(f"{label} ({rule_lane})"
                           for label, rule_lane in graph.reach(path)[0])
            print(f"{ALLOWLIST}: `{path} {kind}` names no lane; a test's "
                  f"reason starts with its lane ({', '.join(LANES)}), the "
                  f"one its target's tags put it in (docs/TESTING.md §9), "
                  f"or the build that runs it outside Bazel "
                  f"({', '.join(OUTSIDE_BAZEL)})" +
                  (f": {', '.join(rules)}" if rules else ""), file=out)
            continue
        wrong, notes = check_lane(path, lane, graph, tracked, read)
        for problem in wrong:
            failures += 1
            print(f"{ALLOWLIST}: `{path} {kind}` {problem}", file=out)
        if notes and not wrong:
            unverified += 1
            print(f"unverified lane claim: `{path} {kind}` says {lane}: "
                  f"{'; '.join(notes)}", file=out)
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
        note = (" (frozen baseline held to base)" if base is not None
                else " (frozen baseline not compared: no --base)")
        print(f"no new test-time or retry hits ({len(allowed)} allowlisted, "
              f"{unverified} unverified lane claims){note}", file=out)
    return failures


def tracked_files(root=None):
    listing = subprocess.run(["git", "ls-files", "-z"], cwd=root,
                             capture_output=True, check=True).stdout.decode()
    return [path for path in listing.split("\0")
            if path and not path.startswith("third_party/")]


def read_file(path, root=None):
    full = os.path.join(root, path) if root is not None else path
    try:
        with open(full, encoding="utf-8-sig", errors="replace") as f:
            return f.read()
    except (FileNotFoundError, IsADirectoryError):
        return ""


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    base, root, allowlist_path = None, None, None
    i = 0
    while i < len(args):
        flag = args[i]
        if flag in ("--base", "--root", "--allowlist"):
            if i + 1 >= len(args) or not args[i + 1]:
                print(
                    "usage: lint_test_time.py [--base REV] [--root DIR] "
                    "[--allowlist PATH]", file=sys.stderr)
                return 2
            value = args[i + 1]
            if flag == "--base":
                base = value
            elif flag == "--root":
                root = value
            else:
                allowlist_path = value
            i += 2
        else:
            print(
                "usage: lint_test_time.py [--base REV] [--root DIR] "
                "[--allowlist PATH]", file=sys.stderr)
            return 2
    workspace = os.environ.get("BUILD_WORKSPACE_DIRECTORY") or None
    working = os.environ.get("BUILD_WORKING_DIRECTORY") or None
    if root is None:
        root = workspace
    elif root and not os.path.isabs(root) and working is not None:
        root = os.path.join(working, root)
    if root is not None and not os.path.isdir(root):
        print(f"lint_test_time: --root is not a directory: {root}",
              file=sys.stderr)
        return 2
    try:
        files = tracked_files(root)
    except subprocess.CalledProcessError as exc:
        print(f"lint_test_time: git ls-files failed: "
              f"{exc.stderr.decode(errors='replace').strip()}",
              file=sys.stderr)
        return 2
    frozen_full = os.path.join(root, FROZEN) if root is not None else FROZEN
    if FROZEN in files and os.path.islink(frozen_full):
        print(f"lint_test_time: refusing symlinked {FROZEN}", file=sys.stderr)
        return 2
    base_state = None
    if base is not None:
        try:
            base_state = base_frozen(base, root=root)
        except ValueError as exc:
            print(f"lint_test_time: {exc}", file=sys.stderr)
            return 2
    if allowlist_path is not None:
        resolved_allowlist = allowlist_path
        if not os.path.isabs(allowlist_path):
            base_dir = os.environ.get("BUILD_WORKING_DIRECTORY") or workspace
            if base_dir is not None:
                resolved_allowlist = os.path.join(base_dir, allowlist_path)
        try:
            with open(resolved_allowlist, encoding="utf-8-sig",
                      errors="replace") as f:
                allowlist_text = f.read()
        except OSError as exc:
            print(f"lint_test_time: cannot read --allowlist {allowlist_path}: "
                  f"{exc}", file=sys.stderr)
            return 2
    else:
        allowlist_text = read_file(ALLOWLIST, root=root)
    reader = (lambda p: read_file(p, root=root))
    return 1 if lint(files, reader, allowlist_text, base=base_state) else 0


if __name__ == "__main__":
    sys.exit(main())
