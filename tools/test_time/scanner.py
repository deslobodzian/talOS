"""Source classification, node-package discovery, patterns, and scanner.

Depends only on `.lex` and the Python standard library. Classifies test
sources, test helpers, Studio tests, retry configs, and Bazel node packages;
holds the wall-clock, sleep, randomness, blocking-I/O, lock, and retry pattern
catalogs plus C++ `RealtimeEventLoop::run_for` tracking; and exposes `scan()`
over a repository's tracked files.
"""

import ast
import bisect
import os
import re

from .lex import _line_starts, _strip_comments_with_lines

ALLOWED_KINDS = ("sleep", "clock", "random", "io", "lock", "retry")

NODE_ROOTS = ("bench/", "examples/", "frc/", "tools/scaffold_testdata/")
# A top-level directory holding this file is an in-tree robot, the layout
# `new_robot` writes, and a node root too (check_layers.robot_roots).
ROBOT_CONFIG = "main_processor/configuration/robot.toml"
# Framework nodes and real-time FRC component libraries whose non-test sources
# execute inside robot node ticks and stay subject to NODE_TIME_PATTERNS
# (no wall clock, sleep, randomness, blocking I/O, or locks).
FRAMEWORK_NODE_PACKAGES = (
    "talOS/teleop",
    "talOS/telemetry",
    "frc/driver",
    "frc/drivetrain",
    "frc/pose_estimator",
)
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
