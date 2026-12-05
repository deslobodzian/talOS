"""Unit tests for tools/lint_test_time.py on in-memory files."""

import io
import os
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from tools import lint_test_time

# Built by concatenation so this file holds no hit of its own.
SLEEP = "std::this_thread::sleep" + "_for(1ms);\n"
PY_SLEEP = "time.sleep" + "(0.1)\n"
CLOCK = "auto t = std::chrono::steady_clock::" + "now();\n"
ALIAS_CLOCK = ("using Clock = std::chrono::steady_clock; auto t = Clock::" +
               "now();\n")
PY_CLOCK = "t = time." + "time()\n"
TS_SLEEP = "await new Promise(r => set" + "Timeout(r, 150));\n"
TS_CLOCK = "const t = performance." + "now();\n"
FLAKY = "    flaky = " + "True,\n"
ATTEMPTS = "bazel test --flaky" + "_test_attempts=3 //...\n"

NODE_BUILD = 'talos_cc_node(\n    name = "node",\n)\n'
# The integration test rule a reviewed `talOS/launcher/launcher_test.cc`
# line's lane is checked against.
LAUNCHER_BUILD = {"talOS/launcher/BUILD": (
    'cc_test(\n    name = "launcher_test",\n'
    '    srcs = ["launcher_test.cc"],\n'
    '    tags = ["integration"],\n)\n')}
PY_NODE_BUILD = 'talos_py_node(\n    name = "node",\n)\n'

# Node-only wall-clock and randomness snippets (built by concatenation so this
# file holds no hit of its own).
CLOCK_GETTIME = "clock_" + "gettime(CLOCK_MONOTONIC, &ts);\n"
GETTIMEOFDAY = "get" + "timeofday(&tv, nullptr);\n"
POLLER_NOW = "auto t = talos::event::Poller::" + "now();\n"
POLLER_ALIAS = ("using P = talos::event::Poller; auto t = P::" + "now();\n")
STD_TIME = "auto t = std::" + "time(nullptr);\n"
PY_MONOTONIC_NS = "t = time." + "monotonic_ns()\n"
PY_TIME_NS = "t = time." + "time_ns()\n"
PY_PERF_COUNTER = "t = time." + "perf_counter()\n"
PY_PERF_COUNTER_NS = "t = time." + "perf_counter_ns()\n"
PY_PROCESS_TIME = "t = time." + "process_time()\n"
PY_DATETIME_NOW = "t = datetime." + "now()\n"
PY_DATETIME_UTCNOW = "t = datetime." + "utcnow()\n"
PY_FROM_TIME = "from " + "time import monotonic_ns\n"
PY_IMPORT_TIME = "import " + "time as wall_clock\n"

STD_RAND = "int x = std::" + "rand();\n"
BARE_RAND = "int x = " + "rand();\n"
STD_MT19937 = "std::" + "mt19937 rng{42};\n"
STD_MT19937_64 = "std::" + "mt19937_64 rng{42};\n"
STD_DEFAULT_RNG = "std::" + "default_random_engine rng{42};\n"
STD_MINSTD_RAND = "std::" + "minstd_rand rng{42};\n"
PY_RANDOM_CALL = "x = random." + "random()\n"
PY_NP_RANDOM = "x = np.random." + "rand()\n"
PY_IMPORT_RANDOM = "import " + "random\n"
PY_FROM_RANDOM = "from " + "random import randint\n"
PY_URANDOM = "b = os." + "urandom(8)\n"
PY_SECRETS = "b = secrets." + "token_bytes(8)\n"

# Node-only blocking I/O and lock snippets (RULES.md 3; METHODOLOGY.md §10).
STD_COUT = "std::" + "cout << 1;\n"
STD_CERR = "std::" + "cerr << 1;\n"
STD_CLOG = "std::" + "clog << 1;\n"
STD_CIN = "std::" + "cin >> x;\n"
BARE_PRINTF = "prin" + 'tf("%d\\n", x);\n'
STD_PRINTF = "std::prin" + 'tf("%d\\n", x);\n'
GLOBAL_PRINTF = "::prin" + 'tf("%d\\n", x);\n'
STD_FPRINTF = "std::fprin" + 'tf(stderr, "%s\\n", msg);\n'
BARE_PUTS = "pu" + 'ts("hi");\n'
BARE_FOPEN = "FILE* f = fo" + 'pen("a.txt", "r");\n'
STD_IFSTREAM = "std::if" + 'stream in("a.txt");\n'
STD_OFSTREAM = "std::of" + 'stream out("a.txt");\n'
STD_FSTREAM = "std::f" + 'stream io("a.txt");\n'
POSIX_SOCKET = "int fd = sock" + "et(AF_INET, SOCK_DGRAM, 0);\n"
POSIX_GLOBAL_SOCKET = "int fd = ::sock" + "et(AF_INET, SOCK_DGRAM, 0);\n"
POSIX_BIND = "bi" + "nd(fd, addr, len);\n"
POSIX_LISTEN = "list" + "en(fd, 5);\n"
POSIX_ACCEPT = "acc" + "ept(fd, nullptr, nullptr);\n"
POSIX_CONNECT = "conn" + "ect(fd, addr, len);\n"
POSIX_SENDTO = "send" + "to(fd, buf, n, 0, addr, len);\n"
POSIX_RECVFROM = "recv" + "from(fd, buf, n, 0, addr, &len);\n"

PY_PRINT = "pri" + 'nt("hi")\n'
PY_OPEN = "f = op" + 'en("a.txt")\n'
PY_FSTRING_OPEN = 's = f"{op' + "en('a.txt')}\"\n"
PY_IMPORT_SOCKET = "import " + "socket\n"
PY_IMPORT_URLLIB = "import " + "urllib.request\n"
PY_IMPORT_REQUESTS = "import " + "requests\n"
PY_IMPORT_SUBPROCESS = "import " + "subprocess\n"
PY_IMPORT_LOGGING = "import " + "logging\n"
PY_IMPORT_MULTI_LOGGING = "import os, " + "logging as log\n"
PY_FROM_SOCKET = "from " + "socket import AF_INET\n"
PY_FROM_URLLIB = "from " + "urllib.request import urlopen\n"
PY_FROM_REQUESTS = "from " + "requests import get\n"
PY_FROM_SUBPROCESS = "from " + "subprocess import run\n"
PY_FROM_LOGGING = "from " + "logging import getLogger\n"

STD_MUTEX = "std::" + "mutex mu_;\n"
STD_SHARED_MUTEX = "std::" + "shared_mutex mu_;\n"
STD_RECURSIVE_MUTEX = "std::" + "recursive_mutex mu_;\n"
STD_LOCK_GUARD = "std::" + "lock_guard<int> lk(mu_);\n"
STD_UNIQUE_LOCK = "std::" + "unique_lock<int> lk(mu_);\n"
STD_SCOPED_LOCK = "std::" + "scoped_lock lk(mu_);\n"
STD_CONDVAR = "std::" + "condition_variable cv_;\n"
PTHREAD_LOCK = "pthread_" + "mutex_lock(&mu_);\n"

PY_THREADING_LOCK = "mu = threading." + "Lock()\n"
PY_THREADING_RLOCK = "mu = threading." + "RLock()\n"
PY_THREADING_SEMAPHORE = "sem = threading." + "Semaphore(1)\n"
PY_THREADING_CONDITION = "cv = threading." + "Condition()\n"
PY_FROM_THREADING_LOCK = "from threading import " + "Lock\n"
PY_FROM_THREADING_MULTI = "from threading import Event, " + "RLock\n"


def lint(files, allowlist="", frozen=None):
    """Lints in-memory `files`; `frozen`, {(path, kind): count}, becomes the
    tree's frozen baseline file (none by default)."""
    out = io.StringIO()
    if frozen is not None:
        files = {**files, lint_test_time.FROZEN: "".join(
            f"{path} {kind} {count}\n"
            for (path, kind), count in frozen.items())}
    failures = lint_test_time.lint(sorted(files), files.get, allowlist, out)
    return failures, out.getvalue()


class LintTestTimeTest(unittest.TestCase):
    # REQ-RT-17
    def test_new_wall_clock_or_retry_fails_naming_the_file(self):
        for path, text, extra in (
                ("talOS/rtms/rtms_test.cc", SLEEP, {}),
                ("talOS/rtms/alias_test.cc", ALIAS_CLOCK, {}),
                ("controller_processor/rio/src/test/cpp/"
                 "Loop_test.cpp", CLOCK, {}),
                ("talOS/python/test_node.py", PY_CLOCK, {}),
                ("studio/bridge/thing_test.py", PY_SLEEP, {}),
                ("bench/main_processor/motor/motor.cc", CLOCK,
                 {"bench/main_processor/motor/BUILD": NODE_BUILD}),
                ("examples/arm/arm.py", PY_SLEEP,
                 {"examples/arm/BUILD.bazel":
                  "talos_py_node(name = 'node')\n"}),
                # A framework node's own source is node code.
                ("talOS/teleop/node.cc", SLEEP, {}),
                ("talOS/telemetry/node.cc", CLOCK, {}),
                ("studio/tests/agent.test.ts", TS_SLEEP, {}),
                ("studio/tests/view.test.tsx", TS_CLOCK, {}),
                ("talOS/node/BUILD", FLAKY, {}),
                (".github/workflows/ci.yaml", ATTEMPTS, {}),
                (".bazelrc", "test " + ATTEMPTS.split(" ", 2)[2], {})):
            with self.subTest(path):
                failures, out = lint({path: text, **extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:1:", out)

    # REQ-RT-17: exact-basename test files (`test.cc`, `test.cpp`, `test.py`)
    # are test sources too; a non-test suffix like `contest.cc` is not.
    def test_exact_test_basename_sources_are_scanned(self):
        for path, text in (
                ("talOS/rtms/test.cc", CLOCK),
                ("talOS/rtms/test.cc", SLEEP),
                ("controller_processor/rio/src/test/cpp/test.cpp", CLOCK),
                ("talOS/python/test.py", PY_SLEEP),
                ("test.cc", CLOCK)):
            with self.subTest(path=path, text=text.strip()):
                failures, out = lint({path: text})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:1:", out)
        failures, out = lint({"talOS/rtms/contest.cc": CLOCK + SLEEP})
        self.assertEqual(failures, 0, out)

    # REQ-RT-17: a wait moved out of a test into the header or module it
    # includes is still the test's wait.
    def test_a_test_helper_is_held_to_the_same_rule(self):
        for path, text in (
                ("talOS/protocol/udp_test_helpers.h", SLEEP),
                ("talOS/bridge/node_test_support.h", CLOCK),
                ("talOS/events/log/gap_testing.h", ALIAS_CLOCK),
                ("bench/main_processor/deploy_test_support.py", PY_SLEEP),
                ("talOS/node/testing.h", CLOCK),
                ("talOS/launcher/testdata/supervision_events.h", CLOCK),
                ("talOS/python/talos/testing.py", PY_CLOCK)):
            with self.subTest(path):
                failures, out = lint({path: text})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:1:", out)

    def test_real_clock_outside_tests_and_nodes_passes(self):
        # Framework code, a package without a node, and comments may name
        # the clock; only tests and node code are held to node.now().
        failures, out = lint({
            "talOS/launcher/launcher.cc": SLEEP + CLOCK,
            "examples/lib/helper.cc": CLOCK,
            "examples/lib/BUILD": "cc_library(name = 'helper')\n",
            "talOS/rtms/rtms_test.cc": (
                "// " + SLEEP +
                "/* " + CLOCK.rstrip("\n") + " */\n" +
                "/*\n" + SLEEP + " * " + CLOCK + " */\n"
            ),
            "talOS/python/test_comment.py": "# " + PY_CLOCK + "x = 1  # " + PY_SLEEP,
            "studio/src/worker.ts": TS_SLEEP + TS_CLOCK,
            "studio/tests/view.test.tsx": (
                "// " + TS_SLEEP +
                "/*\n" + TS_CLOCK + "*/\n"
            ),
        })
        self.assertEqual(failures, 0, out)

    # REQ-RT-17: inline block comments and leading `*` dereferences must not
    # hide real-clock or sleep calls.
    def test_block_comment_prefix_and_pointer_deref_do_not_hide_hits(self):
        ptr_clock = "*ptr = std::chrono::steady_clock::" + "now();\n"
        cases = (
            ("inline_block_comment_before_sleep",
             "talOS/rtms/rtms_test.cc", "/* ok */ " + SLEEP, 1),
            ("pointer_deref_clock",
             "talOS/rtms/rtms_test.cc", ptr_clock, 1),
            ("multiline_block_comment_trailing_code",
             "talOS/rtms/rtms_test.cc", "/* line 1\n * line 2 */ " + SLEEP, 2),
            ("code_before_block_comment",
             "talOS/rtms/rtms_test.cc", SLEEP.rstrip("\n") + " /* ok\n*/\n", 1),
            ("ts_inline_block_comment",
             "studio/tests/agent.test.ts", "/* ok */ " + TS_SLEEP, 1),
            ("py_code_before_hash_comment",
             "talOS/python/test_node.py", PY_SLEEP.rstrip("\n") + "  # ok\n", 1),
            ("cpp_define_not_a_comment",
             "talOS/rtms/rtms_test.cc", "#define WAIT() " + SLEEP, 1),
        )
        for name, path, text, expected_line in cases:
            with self.subTest(name):
                failures, out = lint({path: text})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:{expected_line}:", out)

    def test_allowlist_needs_a_reason_and_only_shrinks(self):
        files = {"talOS/launcher/launcher_test.cc": SLEEP, **LAUNCHER_BUILD}
        for allowlist, expected in (
                ("talOS/launcher/launcher_test.cc sleep integration: spawns",
                 0),
                ("talOS/launcher/launcher_test.cc sleep", 2),
                ("talOS/launcher/launcher_test.cc sleep integration: spawns\n"
                 "talOS/launcher/launcher_test.cc clock integration: gone",
                 1)):
            with self.subTest(allowlist):
                failures, out = lint(files, allowlist)
                self.assertEqual(failures, expected, out)

    # docs/TESTING.md §6.1, §9: a test's reviewed reason starts with its
    # lane, checked against the tags of the test rule the file belongs to,
    # so an untagged target the fast lane runs cannot be listed as an
    # integration test, nor listed with no lane at all.
    def test_a_reason_naming_a_lane_must_match_the_targets_tags(self):
        path = "talOS/events/loop_test.cc"
        rule = ('cc_test(\n    name = "loop_test",\n'
                '    srcs = ["loop_test.cc"],\n{tags})\n')
        for tags, reason, expected in (
                ("", "integration: real timers", 1),
                ('    tags = ["integration"],\n', "integration: real timers",
                 0),
                ('    tags = ["integration"],\n', "fast: real timers", 1),
                ("", "fast: real timers", 0),
                # Tags that are not a literal list cannot be read: fail.
                ("    tags = LANE,\n", "integration: real timers", 1),
                ("", "spawns a child", 1),
                ('    tags = ["integration"],\n', "real clock needed", 1)):
            with self.subTest(tags=tags, reason=reason):
                failures, out = lint(
                    {path: SLEEP,
                     "talOS/events/BUILD": rule.format(tags=tags)},
                    f"{path} sleep 1 {reason}")
                self.assertEqual(failures, expected, out)
                if expected:
                    self.assertIn("//talOS/events:loop_test", out)
        # A test helper and a Studio test name their lane too; node code
        # beside a node has no test lane to name.
        for path, text, reason, expected in (
                ("talOS/bridge/node_test_support.h", CLOCK,
                 "helpers: bound a hang", 1),
                ("talOS/bridge/node_test_support.h", CLOCK,
                 "integration helpers: bound a hang", 0),
                ("studio/tests/agent.test.ts", TS_SLEEP, "polls an agent", 1),
                ("studio/tests/agent.test.ts", TS_SLEEP,
                 "integration: polls an agent", 0),
                ("bench/main_processor/motor/send.cc", CLOCK,
                 "operator CLI beside the node", 0)):
            with self.subTest(path=path, reason=reason):
                failures, out = lint(
                    {path: text,
                     "bench/main_processor/motor/BUILD": NODE_BUILD,
                     "talOS/bridge/BUILD": (
                         'cc_test(\n    name = "node_test",\n'
                         '    srcs = ["node_test_support.h"],\n'
                         '    tags = ["integration"],\n)\n'),
                     "studio/BUILD.bazel": (
                         'js_test(\n    name = "agent_test",\n'
                         '    srcs = ["tests/agent.test.ts"],\n'
                         '    tags = ["integration"],\n)\n')},
                    f"{path} {'sleep' if 'Timeout' in text else 'clock'} 1 "
                    f"{reason}")
                self.assertEqual(failures, expected, out)
                if expected:
                    self.assertIn(f"`{path}", out)
                    self.assertIn("names no lane", out)
        # A py_test owns its main only, not a module it imports.
        files = {"tools/probe.py": "", "tools/probe_test.py": "",
                 "tools/BUILD": ('py_test(\n    name = "probe_test",\n'
                                 '    srcs = ["probe.py", "probe_test.py"],\n'
                                 '    main = "probe_test.py",\n)\n')}
        owned = lint_test_time.test_rule_lanes(sorted(files), files.get)
        self.assertEqual(owned, {"tools/probe_test.py":
                                 {("//tools:probe_test", "fast")}})

    # REQ-RT-17 (docs/TESTING.md §6.1, §9; AGENTS.md "Verification practice"
    # 7): a lane claim the lint cannot check against the rule that runs the
    # file fails, or is printed as unverified; it never passes silently.
    def test_a_lane_claim_no_rule_can_confirm_fails_closed(self):
        path = "talOS/events/loop_test.cc"
        claim = f"{path} sleep 1 integration: real timers"
        load = 'load("//talOS/build:x.bzl", "EXTRA", "LANE")\n'
        for name, build, expected, said in (
                # A glob is read over the package's tracked files.
                ("glob srcs",
                 'cc_test(\n    name = "loop_test",\n'
                 '    srcs = glob(["*_test.cc"]),\n)\n', 1,
                 "//talOS/events:loop_test (fast)"),
                ("glob srcs excluding it",
                 'cc_test(\n    name = "loop_test",\n'
                 '    srcs = glob(["**/*.cc"], exclude = ["loop_*"]),\n'
                 '    tags = ["integration"],\n)\n', 1,
                 "no Bazel rule runs it"),
                ("concatenated loaded srcs",
                 load + 'cc_test(\n    name = "loop_test",\n'
                 '    srcs = ["loop_test.cc"] + EXTRA,\n)\n', 1,
                 "cannot verify"),
                # A concatenation of the file's own literals is read.
                ("concatenated literal srcs",
                 'EXTRA = []\ncc_test(\n    name = "loop_test",\n'
                 '    srcs = ["loop_test.cc"] + EXTRA,\n)\n', 1,
                 "//talOS/events:loop_test (fast)"),
                ("macro not named *_test",
                 'my_gtest(\n    name = "loop_test",\n'
                 '    srcs = ["loop_test.cc"],\n)\n', 1, "cannot verify"),
                ("test macro loaded under a library's name",
                 'load("//talOS/build:x.bzl", cc_library = "my_gtest")\n'
                 'cc_library(\n    name = "loop_test",\n'
                 '    srcs = ["loop_test.cc"],\n)\n', 1, "cannot verify"),
                ("no rule lists it", 'cc_library(name = "other")\n', 1,
                 "no Bazel rule runs it"),
                ("tags a select()",
                 'cc_test(\n    name = "loop_test",\n'
                 '    srcs = ["loop_test.cc"],\n'
                 '    tags = select({"//c:a": ["integration"]}),\n)\n', 1,
                 "(unknown)"),
                ("tags a loaded name",
                 load + 'cc_test(\n    name = "loop_test",\n'
                 '    srcs = ["loop_test.cc"],\n    tags = LANE,\n)\n', 1,
                 "(unknown)"),
                ("tags a literal name",
                 'LANE = ["integration"]\ncc_test(\n    name = "loop_test",\n'
                 '    srcs = ["loop_test.cc"],\n    tags = LANE,\n)\n', 0,
                 "no new"),
                ("two rules, one in another lane",
                 'cc_test(\n    name = "loop_test",\n'
                 '    srcs = ["loop_test.cc"],\n'
                 '    tags = ["integration"],\n)\n'
                 'cc_test(\n    name = "loop_fast_test",\n'
                 '    srcs = ["loop_test.cc"],\n)\n', 1,
                 "//talOS/events:loop_fast_test (fast)")):
            with self.subTest(name):
                failures, out = lint(
                    {path: SLEEP, "talOS/events/BUILD": build}, claim)
                self.assertEqual(failures, expected, out)
                self.assertIn(said, out)
        # A file moved without its line: the old line is stale and claims a
        # file no rule runs, and the moved hit is unlisted.
        failures, out = lint(
            {"talOS/events/moved_test.cc": SLEEP,
             "talOS/events/BUILD": 'cc_test(\n    name = "moved_test",\n'
                                   '    srcs = ["moved_test.cc"],\n'
                                   '    tags = ["integration"],\n)\n'},
            claim)
        self.assertEqual(failures, 3, out)
        self.assertIn(f"stale entry `{path} sleep`", out)
        self.assertIn("talOS/events/moved_test.cc:1: sleep", out)

    # REQ-RT-17: one rule per file from a comprehension over a dict of the
    # BUILD file's own literals (Studio's js_test list) is read.
    def test_a_lane_claim_is_checked_through_a_comprehension(self):
        path = "studio/tests/agent.test.ts"
        build = ('TESTS = {\n    "agent_test": "agent.test.ts",\n'
                 '    "view_test": "view.test.tsx",\n}\n'
                 'TAGS = {"agent_test": ["integration"]}\n'
                 '[\n    js_test(\n        name = name,\n'
                 '        chdir = "studio",\n'
                 '        entry_point = "tests/run.mjs",\n'
                 '        fixed_args = [test_file],\n'
                 '        tags = TAGS.get(name, []),\n    )\n'
                 '    for name, test_file in TESTS.items()\n]\n')
        for lane, expected, said in (
                ("integration", 0, "no new"),
                ("fast", 1, "//studio:agent_test (integration)")):
            with self.subTest(lane):
                failures, out = lint(
                    {path: TS_SLEEP, "studio/BUILD.bazel": build},
                    f"{path} sleep 1 {lane}: polls an agent")
                self.assertEqual(failures, expected, out)
                self.assertIn(said, out)
        failures, out = lint(
            {path: TS_SLEEP, "studio/BUILD.bazel": build.replace(
                "TESTS.items()", "LOADED.items()")},
            f"{path} sleep 1 integration: polls an agent")
        self.assertEqual(failures, 1, out)
        self.assertIn("cannot verify", out)

    # REQ-RT-17: a helper's lane holds for every test that compiles it,
    # through the libraries and aliases between them; one it cannot follow
    # is printed as unverified and counted.
    def test_a_helper_claim_holds_for_every_test_that_reaches_it(self):
        path = "talOS/bridge/node_test_support.h"
        library = ('cc_library(\n    name = "node_test_support",\n'
                   '    testonly = True,\n'
                   '    hdrs = ["node_test_support.h"],\n)\n'
                   'alias(\n    name = "support",\n'
                   '    actual = ":node_test_support",\n)\n')
        slow = ('cc_test(\n    name = "slow_test",\n'
                '    srcs = ["slow_test.cc"],\n'
                '    tags = ["integration"],\n'
                '    deps = [":node_test_support"],\n)\n')
        fast = ('cc_test(\n    name = "quick_test",\n'
                '    srcs = ["quick_test.cc"],\n'
                '    deps = ["//talOS/bridge:support"],\n)\n')
        claim = f"{path} clock 1 integration helpers: bound a hang"
        for name, build, expected, said in (
                ("one integration test", library + slow, 0,
                 "(1 allowlisted, 0 unverified lane claims)"),
                ("and a fast one through an alias", library + slow + fast, 1,
                 "//talOS/bridge:quick_test (fast)"),
                ("no test reaches it", library, 1, "no Bazel rule runs it")):
            with self.subTest(name):
                failures, out = lint(
                    {path: CLOCK, "talOS/bridge/BUILD": build}, claim)
                self.assertEqual(failures, expected, out)
                self.assertIn(said, out)
        # The claim is the cheapest lane that compiles it.
        failures, out = lint(
            {path: CLOCK, "talOS/bridge/BUILD": library + slow + fast},
            f"{path} clock 1 fast: quick_test compiles it")
        self.assertEqual(failures, 0, out)
        failures, out = lint(
            {path: CLOCK, "talOS/bridge/BUILD": library + slow +
             'cc_binary(\n    name = "tool",\n'
             '    deps = [":node_test_support"],\n)\n'}, claim)
        self.assertEqual(failures, 0, out)
        self.assertIn(f"unverified lane claim: `{path} clock`", out)
        self.assertIn("//talOS/bridge:tool", out)
        self.assertIn("(1 allowlisted, 1 unverified lane claims)", out)

    # REQ-RT-17: a test no Bazel rule runs names the build that runs it
    # (gradle:, script:), and that word is checked against where the file
    # is, so a Bazel test cannot take one to dodge its lane.
    def test_a_test_outside_bazel_names_its_build_and_cannot_be_bazels(self):
        gradle = "controller_processor/rio/src/test/cpp/Store_test.cpp"
        rio = {gradle: CLOCK,
               "controller_processor/rio/build.gradle": "",
               "controller_processor/rio/BUILD.bazel":
               'filegroup(\n    name = "src",\n'
               '    srcs = glob(["src/**"]),\n)\n'}
        bazel = "talOS/rtms/rtms_test.cc"
        rtms = {bazel: CLOCK, "talOS/rtms/BUILD": (
            'cc_test(\n    name = "rtms_test",\n'
            '    srcs = ["rtms_test.cc"],\n)\n')}
        script = "tools/test_in_the_loop.py"
        workflow = ".github/workflows/ci.yaml"
        tools = {script: PY_CLOCK,
                 workflow: f"      run: python3 {script} --wpilib\n",
                 "tools/BUILD": ('py_test(\n    name = "loop_judge_test",\n'
                                 '    srcs = [\n        "loop_judge_test.py",\n'
                                 f'        "{os.path.basename(script)}",\n'
                                 '    ],\n'
                                 '    main = "loop_judge_test.py",\n)\n')}
        for name, files, line, expected, said in (
                ("gradle test", rio, f"{gradle} clock 1 gradle: simulator",
                 0, "no new"),
                ("gradle test claiming a Bazel lane", rio,
                 f"{gradle} clock 1 integration: simulator", 1,
                 "no Bazel rule runs it"),
                ("Bazel test claiming gradle", rtms,
                 f"{bazel} clock 1 gradle: dodge", 1, "not a GradleRIO test"),
                ("script a workflow runs", tools,
                 f"{script} clock 1 script: the program in the loop", 0,
                 f"unverified lane claim: `{script} clock`"),
                ("script no workflow runs",
                 {**tools, workflow: "      run: true\n"},
                 f"{script} clock 1 script: the program in the loop", 1,
                 "no workflow runs it"),
                ("Bazel test claiming script",
                 {**rtms, workflow: f"      run: {bazel}\n"},
                 f"{bazel} clock 1 script: dodge", 1,
                 "//talOS/rtms:rtms_test runs it")):
            with self.subTest(name):
                failures, out = lint(files, line)
                self.assertEqual(failures, expected, out)
                self.assertIn(said, out)

    # REQ-RT-17, docs/TESTING.md §6.1: a RealtimeEventLoop's run_for waits
    # real time and Poller::now() reads the node clock, so a test source
    # using either hits; a SimulatedEventLoop's run_for is simulated time,
    # and the loop is judged by the nearest declaration of its name.
    def test_a_realtime_loops_run_for_and_the_poller_clock_hit_in_tests(self):
        path = "talOS/node/loop_test.cc"
        run = "run" + "_for"
        realtime = "Realtime" + "EventLoop"
        for name, text, kind, line in (
                ("loop", f"{realtime}<> loop;\nloop.{run}(10ms);\n",
                 "sleep", 2),
                ("pointer", f"event::{realtime}<>* loop{{nullptr}};\n"
                 f"loop->{run}(1s);\n", "sleep", 2),
                ("alias", f"using RecordingLoop = {realtime}<log::LogWriter>;"
                 f"\nRecordingLoop loop{{writer}};\nloop.{run}(1s);\n",
                 "sleep", 3),
                ("parameter", f"void Run({realtime}<>& loop, int n) {{\n"
                 f"  loop.{run}(1s);\n}}\n", "sleep", 2),
                ("redeclared", f"SimulatedEventLoop<> loop{{env}};\n"
                 f"{realtime}<> loop;\nloop.{run}(1s);\n", "sleep", 3),
                # Held through a smart pointer, or made by one under auto.
                ("unique_ptr", f"std::unique_ptr<event::{realtime}<>> loop;\n"
                 f"loop->{run}(10s);\n", "sleep", 2),
                ("shared_ptr alias",
                 f"using RecordingLoop = {realtime}<log::LogWriter>;\n"
                 f"std::shared_ptr<const RecordingLoop> loop;\n"
                 f"loop->{run}(1s);\n", "sleep", 3),
                ("make_unique", f"auto loop = std::make_unique<{realtime}<>>"
                 f"(env);\nloop->{run}(1s);\n", "sleep", 2),
                ("auto", f"auto loop = event::{realtime}<>{{env}};\n"
                 f"loop.{run}(1s);\n", "sleep", 2),
                # A temporary, and a loop returned by an accessor.
                ("temporary", f"{realtime}<>{{env}}.{run}(1s);\n", "sleep",
                 1),
                ("accessor", f"{realtime}<>& Loop() {{ return *loop_; }}\n"
                 f"TEST(A, B) {{ Loop().{run}(1s); }}\n", "sleep", 2),
                ("member accessor",
                 f"struct F {{ std::unique_ptr<{realtime}<>> loop_;\n"
                 f"  {realtime}<>* loop() {{ return loop_.get(); }} }};\n"
                 f"TEST_F(F, B) {{ this->loop()->{run}(1s); }}\n", "sleep",
                 3),
                ("poller", POLLER_NOW, "clock", 1),
                ("poller alias", POLLER_ALIAS, "clock", 1)):
            with self.subTest(name):
                failures, out = lint({path: text})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:{line}: {kind}", out)
        failures, out = lint({
            path: (f"SimulatedEventLoop<> loop{{env}};\nloop.{run}(1ms);\n"
                   f"using Loop = SimulatedEventLoop<log::LogWriter>;\n"
                   f"Loop sim{{env}};\nsim.{run}(2ms);\n"
                   f"void A() {{ {realtime}<> rt; }}\n"
                   f"void B() {{ SimulatedEventLoop<> rt{{env}}; "
                   f"rt.{run}(1ms); }}\n"
                   f"{run}(10'000'000, false);\n"
                   f"std::unique_ptr<SimulatedEventLoop<>> sp;\n"
                   f"sp->{run}(1ms);\n"
                   f"auto sa = std::make_unique<SimulatedEventLoop<>>(env);\n"
                   f"sa->{run}(1ms);\n"
                   f"SimulatedEventLoop<>& Sim() {{ return *sp; }}\n"
                   f"Sim().{run}(1ms);\n"
                   f"SimulatedEventLoop<>{{env}}.{run}(1ms);\n"
                   f"// loop.{run}(1s); with a {realtime}\n"),
            # Outside a test source the framework's own loop runs for real.
            "talOS/node/node.cc": (f"{realtime}<> loop;\nloop.{run}(1s);\n"
                                   + POLLER_NOW),
        })
        self.assertEqual(failures, 0, out)

    # docs/TESTING.md §6.1: a wait on no descriptor is a sleep, a timer
    # thread waits on the wall clock, and POSIX or Python's other clocks
    # are clock reads; a wait on a descriptor, or with no timeout, is not.
    def test_descriptorless_waits_and_other_clocks_are_caught_in_tests(self):
        path = "talOS/launcher/edge_test.cc"
        py_path = "talOS/launcher/edge_test.py"
        for text, where, kind in (
                ("::p" + "oll(nullptr, 0, 20);\n", path, "sleep"),
                ("p" + "poll(NULL, 0, &ts, nullptr);\n", path, "sleep"),
                ("::se" + "lect(0, nullptr, nullptr, nullptr, &tv);\n", path,
                 "sleep"),
                ("se" + "lect.select([], [], [], 0.02)\n", py_path, "sleep"),
                ("threading." + "Timer(1.0, fire).start()\n", py_path,
                 "sleep"),
                ("::clock_" + "gettime(CLOCK_MONOTONIC, &ts);\n", path,
                 "clock"),
                ("get" + "timeofday(&tv, nullptr);\n", path, "clock"),
                ("t = time.clock_" + "gettime_ns(CLOCK)\n", py_path, "clock"),
                (PY_PERF_COUNTER, py_path, "clock"),
                (PY_MONOTONIC_NS, py_path, "clock"),
                (PY_TIME_NS, py_path, "clock")):
            with self.subTest(text.strip()):
                failures, out = lint({where: text})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{where}:1: {kind}", out)
        failures, out = lint({
            path: ("::p" + "oll(&entry, 1, 20);\n"
                   "::p" + "oll(nullptr, 0, 0);\n"
                   "se" + "lect(fd + 1, &set, nullptr, nullptr, &tv);\n"
                   "obj.clock_" + "gettime(1);\n"),
            py_path: ("se" + "lect.select([fd], [], [], 5.0)\n"
                      "se" + "lect.select([], [], [], 0)\n"),
        })
        self.assertEqual(failures, 0, out)

    # AGENTS.md "Verification practice" 9: a widened pattern's existing hits
    # are a baseline with exact counts, added to the reviewed line of the
    # same file and kind; one more hit fails, and so does a stale count.
    def test_a_baseline_line_admits_exactly_the_observed_hits(self):
        path = "talOS/launcher/launcher_test.cc"
        reviewed = f"{path} sleep 1 integration: spawns\n"
        observed = f"{path} sleep 2 baseline: recorded unreviewed\n"
        for hits, allowlist, expected, said in (
                (3, reviewed + observed, 0, "no new"),
                (4, reviewed + observed, 1, "4 sleep hits, 3 allowed"),
                (2, reviewed + observed, 1, "lower its baseline line to 1"),
                (1, reviewed + observed, 1, "delete its baseline line"),
                (2, observed, 0, "no new"),
                (2, f"{path} sleep baseline: no count\n", 2,
                 "a baseline line needs its count"),
                (2, f"{path} sleep integration: spawns\n" + observed, 1,
                 "beside a line with no count"),
                (2, observed + observed, 1, "duplicate entry")):
            with self.subTest(hits=hits, allowlist=allowlist):
                failures, out = lint({path: SLEEP * hits, **LAUNCHER_BUILD},
                                     allowlist,
                                     frozen={(path, "sleep"): 2})
                self.assertEqual(failures, expected, out)
                self.assertIn(said, out)

    # AGENTS.md "Verification practice" 4 and 9: the baseline is closed. A
    # new hit cannot be baselined, in a new file or by raising a frozen
    # count; a baseline line may go, or become a reviewed line, and its
    # frozen key goes with it, so the key cannot later re-admit a hit.
    def test_the_baseline_only_shrinks_from_its_frozen_set(self):
        path = "talOS/launcher/launcher_test.cc"
        frozen = {(path, "sleep"): 2}
        build = {"talOS/launcher/BUILD": (
            'cc_test(\n    name = "launcher_test",\n'
            '    srcs = ["launcher_test.cc"],\n'
            '    tags = ["integration"],\n)\n')}
        other = "talOS/launcher/other_test.cc"
        for name, files, allowlist, expected, said in (
                ("frozen count", {path: SLEEP * 2},
                 f"{path} sleep 2 baseline: observed\n", 0, "no new"),
                ("new file", {path: SLEEP * 2, other: SLEEP},
                 f"{path} sleep 2 baseline: observed\n"
                 f"{other} sleep 1 baseline: observed\n", 1,
                 f"`{other} sleep` is no hit the baseline froze"),
                ("new kind", {path: SLEEP * 2 + CLOCK},
                 f"{path} sleep 2 baseline: observed\n"
                 f"{path} clock 1 baseline: observed\n", 1,
                 f"`{path} clock` is no hit the baseline froze"),
                ("raised count", {path: SLEEP * 3},
                 f"{path} sleep 3 baseline: observed\n", 1,
                 "baseline 3 is above its frozen 2"),
                # A lowered line lowers its frozen count with it, so it
                # cannot later be raised back.
                ("lowered count", {path: SLEEP},
                 f"{path} sleep 1 baseline: observed\n", 1,
                 "baseline 1 is below its frozen 2; lower its line in "
                 "tools/lint_test_time_frozen.txt to 1"),
                ("line removed", {path: ""}, "", 1,
                 f"`{path} sleep` is frozen with no baseline line; delete "
                 f"its line from tools/lint_test_time_frozen.txt"),
                ("reviewed instead", {path: SLEEP * 2, **build},
                 f"{path} sleep 2 integration: spawns\n", 1,
                 f"`{path} sleep` is frozen with no baseline line")):
            with self.subTest(name):
                failures, out = lint(files, allowlist, frozen=frozen)
                self.assertEqual(failures, expected, out)
                self.assertIn(said, out)
        # Lowered with its frozen count: passes.
        failures, out = lint({path: SLEEP},
                             f"{path} sleep 1 baseline: observed\n",
                             frozen={(path, "sleep"): 1})
        self.assertEqual(failures, 0, out)

    # AGENTS.md "Verification practice" 4: the frozen baseline is the linted
    # tree's own file. A tree without one (a fixture, another repository
    # running these lints with its own allowlist) is not held to talOS's
    # keys, and has no baseline, so a baseline line there still fails; a
    # malformed frozen line fails.
    def test_the_frozen_baseline_is_the_linted_trees_own(self):
        path = "talOS/launcher/launcher_test.cc"
        for name, files, allowlist, expected, said in (
                ("foreign tree, no baseline", {"tools/wait.py": ""}, "", 0,
                 "no new"),
                ("foreign tree, a baseline line", {path: SLEEP},
                 f"{path} sleep 1 baseline: observed\n", 1,
                 "is no hit the baseline froze"),
                ("malformed frozen line",
                 {path: SLEEP, lint_test_time.FROZEN: f"{path} sleep\n"},
                 f"{path} sleep 1 baseline: observed\n", 2,
                 "tools/lint_test_time_frozen.txt:1: want one")):
            with self.subTest(name):
                failures, out = lint(files, allowlist)
                self.assertEqual(failures, expected, out)
                self.assertIn(said, out)

    # REQ-RT-17: a file allowed two waits may not gain a third, and once one
    # is gone the count comes down with it.
    def test_an_allowlist_count_bounds_the_hits_and_only_shrinks(self):
        path = "talOS/launcher/launcher_test.cc"
        files = {path: SLEEP + "int x;\n" + SLEEP, **LAUNCHER_BUILD}
        for count, expected, said in (("2", 0, "no new"),
                                      ("1", 1, f"{path}:1, 3: 2 sleep hits, "
                                               "1 allowed"),
                                      ("3", 1, "lower it to 2")):
            with self.subTest(count):
                failures, out = lint(files,
                                     f"{path} sleep {count} integration: spawns")
                self.assertEqual(failures, expected, out)
                self.assertIn(said, out)


    # REQ-RT-17: node code may not read any wall clock (POSIX, Poller, Python
    # high-res/datetime clocks) or make random decisions.
    def test_node_code_catches_wall_clock_and_random_apis(self):
        cc_node = ("bench/main_processor/motor/motor.cc",
                   {"bench/main_processor/motor/BUILD": NODE_BUILD})
        py_node = ("examples/arm/arm.py",
                   {"examples/arm/BUILD.bazel": PY_NODE_BUILD})
        framework_node = ("talOS/teleop/node.cc", {})
        cases = (
            ("clock_gettime", *cc_node, CLOCK_GETTIME, "clock"),
            ("gettimeofday", *cc_node, GETTIMEOFDAY, "clock"),
            ("poller_now", *cc_node, POLLER_NOW, "clock"),
            ("poller_alias", *cc_node, POLLER_ALIAS, "clock"),
            ("std_time", *cc_node, STD_TIME, "clock"),
            ("framework_clock_gettime", *framework_node, CLOCK_GETTIME,
             "clock"),
            ("py_monotonic_ns", *py_node, PY_MONOTONIC_NS, "clock"),
            ("py_time_ns", *py_node, PY_TIME_NS, "clock"),
            ("py_perf_counter", *py_node, PY_PERF_COUNTER, "clock"),
            ("py_perf_counter_ns", *py_node, PY_PERF_COUNTER_NS, "clock"),
            ("py_process_time", *py_node, PY_PROCESS_TIME, "clock"),
            ("py_datetime_now", *py_node, PY_DATETIME_NOW, "clock"),
            ("py_datetime_utcnow", *py_node, PY_DATETIME_UTCNOW, "clock"),
            ("py_from_time", *py_node, PY_FROM_TIME, "clock"),
            ("py_import_time", *py_node, PY_IMPORT_TIME, "clock"),
            ("std_rand", *cc_node, STD_RAND, "random"),
            ("bare_rand", *cc_node, BARE_RAND, "random"),
            ("std_mt19937", *cc_node, STD_MT19937, "random"),
            ("std_mt19937_64", *cc_node, STD_MT19937_64, "random"),
            ("std_default_random_engine", *cc_node, STD_DEFAULT_RNG, "random"),
            ("std_minstd_rand", *cc_node, STD_MINSTD_RAND, "random"),
            ("framework_mt19937", *framework_node, STD_MT19937, "random"),
            ("py_random_call", *py_node, PY_RANDOM_CALL, "random"),
            ("py_np_random", *py_node, PY_NP_RANDOM, "random"),
            ("py_import_random", *py_node, PY_IMPORT_RANDOM, "random"),
            ("py_from_random", *py_node, PY_FROM_RANDOM, "random"),
            ("py_os_urandom", *py_node, PY_URANDOM, "random"),
            ("py_secrets", *py_node, PY_SECRETS, "random"),
        )
        for name, path, extra, text, kind in cases:
            with self.subTest(name):
                failures, out = lint({path: text, **extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:1: {kind}", out)

    # REQ-RT-17: a clock alias in node code must not drop the node-only wall
    # clock patterns on the same file.
    def test_clock_alias_preserves_node_clock_patterns(self):
        path = "bench/main_processor/motor/motor.cc"
        text = ("using Clock = std::chrono::steady_clock;\n" +
                CLOCK_GETTIME)
        failures, out = lint({
            path: text,
            "bench/main_processor/motor/BUILD": NODE_BUILD,
        })
        self.assertEqual(failures, 1, out)
        self.assertIn(f"{path}:2: clock", out)

    # REQ-RT-17: node-only wall-clock and randomness patterns apply to node
    # code, not test sources (even inside a node package), comments, or
    # unrelated C++ member names.
    def test_node_only_patterns_exclude_tests_comments_and_non_node_code(self):
        failures, out = lint({
            "bench/main_processor/motor/BUILD": NODE_BUILD,
            # A test inside a node package is a test source, not node code:
            # seeded RNG belongs to tests, not node code.
            "bench/main_processor/motor/node_test.cc": (
                STD_MT19937 + STD_DEFAULT_RNG
            ),
            "talOS/python/messages_test.py": (
                PY_IMPORT_RANDOM + PY_RANDOM_CALL
            ),
            # Non-node library code is unscanned.
            "examples/lib/BUILD": "cc_library(name = 'helper')\n",
            "examples/lib/helper.cc": CLOCK_GETTIME + STD_MT19937 + STD_RAND,
            # Comments and unrelated C++ member accesses do not hit.
            "bench/main_processor/motor/motor.cc": (
                "// " + CLOCK_GETTIME +
                "/* " + STD_MT19937.rstrip("\n") + " */\n" +
                "int a = helper.rand();\n" +
                "int b = ptr->rand();\n" +
                "int c = random.value;\n"
            ),
            "examples/arm/BUILD.bazel": PY_NODE_BUILD,
            "examples/arm/arm.py": (
                "# " + PY_DATETIME_NOW +
                "# " + PY_RANDOM_CALL +
                "from mypkg import time\n" +
                "from mypkg import random\n"
            ),
        })
        self.assertEqual(failures, 0, out)

    # REQ-RT-17: random hits follow the same allowlist format and shrink-only
    # count enforcement as sleep and clock.
    def test_random_allowlist_entry_is_supported(self):
        path = "bench/main_processor/motor/motor.cc"
        files = {
            path: STD_MT19937,
            "bench/main_processor/motor/BUILD": NODE_BUILD,
        }
        failures, out = lint(files, f"{path} random 1 documented exception")
        self.assertEqual(failures, 0, out)

    # REQ-RT-06, REQ-RT-17: node code may not do blocking I/O, logging, print,
    # or take locks (RULES.md 3; METHODOLOGY.md §10).
    def test_node_code_catches_io_and_lock_apis(self):
        cc_node = ("bench/main_processor/motor/motor.cc",
                   {"bench/main_processor/motor/BUILD": NODE_BUILD})
        py_node = ("examples/arm/arm.py",
                   {"examples/arm/BUILD.bazel": PY_NODE_BUILD})
        framework_node = ("talOS/teleop/node.cc", {})
        cases = (
            ("std_cout", *cc_node, STD_COUT, "io"),
            ("std_cerr", *cc_node, STD_CERR, "io"),
            ("std_clog", *cc_node, STD_CLOG, "io"),
            ("std_cin", *cc_node, STD_CIN, "io"),
            ("bare_printf", *cc_node, BARE_PRINTF, "io"),
            ("std_printf", *cc_node, STD_PRINTF, "io"),
            ("global_printf", *cc_node, GLOBAL_PRINTF, "io"),
            ("std_fprintf", *cc_node, STD_FPRINTF, "io"),
            ("bare_puts", *cc_node, BARE_PUTS, "io"),
            ("bare_fopen", *cc_node, BARE_FOPEN, "io"),
            ("std_ifstream", *cc_node, STD_IFSTREAM, "io"),
            ("std_ofstream", *cc_node, STD_OFSTREAM, "io"),
            ("std_fstream", *cc_node, STD_FSTREAM, "io"),
            ("posix_socket", *cc_node, POSIX_SOCKET, "io"),
            ("posix_global_socket", *cc_node, POSIX_GLOBAL_SOCKET, "io"),
            ("posix_bind", *cc_node, POSIX_BIND, "io"),
            ("posix_listen", *cc_node, POSIX_LISTEN, "io"),
            ("posix_accept", *cc_node, POSIX_ACCEPT, "io"),
            ("posix_connect", *cc_node, POSIX_CONNECT, "io"),
            ("posix_sendto", *cc_node, POSIX_SENDTO, "io"),
            ("posix_recvfrom", *cc_node, POSIX_RECVFROM, "io"),
            ("framework_std_cerr", *framework_node, STD_CERR, "io"),
            ("py_print", *py_node, PY_PRINT, "io"),
            ("py_open", *py_node, PY_OPEN, "io"),
            ("py_fstring_open", *py_node, PY_FSTRING_OPEN, "io"),
            ("py_import_socket", *py_node, PY_IMPORT_SOCKET, "io"),
            ("py_import_urllib", *py_node, PY_IMPORT_URLLIB, "io"),
            ("py_import_requests", *py_node, PY_IMPORT_REQUESTS, "io"),
            ("py_import_subprocess", *py_node, PY_IMPORT_SUBPROCESS, "io"),
            ("py_import_logging", *py_node, PY_IMPORT_LOGGING, "io"),
            ("py_import_multi_logging", *py_node, PY_IMPORT_MULTI_LOGGING,
             "io"),
            ("py_from_socket", *py_node, PY_FROM_SOCKET, "io"),
            ("py_from_urllib", *py_node, PY_FROM_URLLIB, "io"),
            ("py_from_requests", *py_node, PY_FROM_REQUESTS, "io"),
            ("py_from_subprocess", *py_node, PY_FROM_SUBPROCESS, "io"),
            ("py_from_logging", *py_node, PY_FROM_LOGGING, "io"),
            ("std_mutex", *cc_node, STD_MUTEX, "lock"),
            ("std_shared_mutex", *cc_node, STD_SHARED_MUTEX, "lock"),
            ("std_recursive_mutex", *cc_node, STD_RECURSIVE_MUTEX, "lock"),
            ("std_lock_guard", *cc_node, STD_LOCK_GUARD, "lock"),
            ("std_unique_lock", *cc_node, STD_UNIQUE_LOCK, "lock"),
            ("std_scoped_lock", *cc_node, STD_SCOPED_LOCK, "lock"),
            ("std_condvar", *cc_node, STD_CONDVAR, "lock"),
            ("pthread_mutex_lock", *cc_node, PTHREAD_LOCK, "lock"),
            ("framework_std_mutex", *framework_node, STD_MUTEX, "lock"),
            ("inline_comment_before_mutex", *cc_node, "/* ok */ " + STD_MUTEX,
             "lock"),
            ("py_threading_lock", *py_node, PY_THREADING_LOCK, "lock"),
            ("py_threading_rlock", *py_node, PY_THREADING_RLOCK, "lock"),
            ("py_threading_semaphore", *py_node, PY_THREADING_SEMAPHORE,
             "lock"),
            ("py_threading_condition", *py_node, PY_THREADING_CONDITION,
             "lock"),
            ("py_from_threading_lock", *py_node, PY_FROM_THREADING_LOCK,
             "lock"),
            ("py_from_threading_multi", *py_node, PY_FROM_THREADING_MULTI,
             "lock"),
        )
        for name, path, extra, text, kind in cases:
            with self.subTest(name):
                failures, out = lint({path: text, **extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:1: {kind}", out)

    # REQ-RT-06, REQ-RT-17: io and lock patterns exclude test sources,
    # non-node libraries, comments, non-executing strings, member calls,
    # qualified non-POSIX calls, and unrelated identifiers.
    def test_node_io_and_lock_exclude_tests_comments_strings_and_members(self):
        failures, out = lint({
            "bench/main_processor/motor/BUILD": NODE_BUILD,
            # Test sources in a node package are not held to node io/lock rules.
            "bench/main_processor/motor/node_test.cc": (
                STD_COUT + STD_MUTEX + POSIX_SOCKET + PTHREAD_LOCK
            ),
            "examples/arm/BUILD.bazel": PY_NODE_BUILD,
            "examples/arm/arm_test.py": (
                PY_PRINT + PY_OPEN + PY_IMPORT_LOGGING + PY_THREADING_LOCK
            ),
            # Non-node library code is unscanned.
            "examples/lib/BUILD": "cc_library(name = 'helper')\n",
            "examples/lib/helper.cc": STD_COUT + STD_MUTEX + BARE_PRINTF,
            # C++ comments, strings, raw strings, headers, member calls, and
            # non-POSIX qualified calls do not hit.
            "bench/main_processor/motor/motor.cc": (
                "#include <fstream>\n"
                "#include <mutex>\n"
                "#include <sys/socket.h>\n"
                "// " + STD_COUT +
                "// " + STD_MUTEX +
                "/* " + POSIX_CONNECT.rstrip("\n") + " */\n"
                "/*\n * " + STD_LOCK_GUARD + " */\n"
                'const char* a = "' + STD_COUT.rstrip("\n") + '";\n'
                'const char* b = "' + STD_MUTEX.rstrip("\n") + '";\n'
                'const char* c = R"(std::ifstream x; connect(fd, a, l);)";\n'
                "obj.connect(1);\n"
                "ptr->bind(1);\n"
                "obj.listen(1);\n"
                "ptr->accept(1);\n"
                "obj.printf(\"ok\");\n"
                "ptr->fopen(\"x\", \"r\");\n"
                "auto fn = std::bind(&Foo::bar, this);\n"
                "my_ns::connect(1);\n"
                "std::ostringstream ss;\n"
                "std::snprintf(buf, sizeof(buf), \"%d\", 1);\n"
                "int mutex = 0;\n"
            ),
            # Python comments, plain/triple/raw strings, method calls, method
            # definitions, and unrelated imports do not hit.
            "examples/arm/arm.py": (
                "# " + PY_PRINT +
                "# " + PY_OPEN +
                "# " + PY_THREADING_LOCK +
                'msg = "' + PY_PRINT.rstrip("\n") + '"\n'
                "path = '" + PY_OPEN.rstrip("\n") + "'\n"
                'doc = """\n' + PY_IMPORT_SOCKET + PY_THREADING_LOCK + '"""\n'
                'raw = r"open(x) print(y)"\n'
                "class Gripper:\n"
                "    def open(self):\n"
                "        pass\n"
                "obj.open('x')\n"
                "self.print('x')\n"
                "reopen('x')\n"
                "from mypkg import socket\n"
                "from mypkg import logging\n"
                "from mypkg import Lock\n"
                "import my_logging\n"
                "x = obj.Lock()\n"
            ),
        })
        self.assertEqual(failures, 0, out)

    # REQ-RT-06, REQ-RT-17: io and lock allowlist entries enforce exact
    # shrink-only counts just like sleep, clock, and random.
    def test_io_and_lock_allowlist_counts_only_shrink(self):
        path = "bench/main_processor/motor/motor.cc"
        extra = {"bench/main_processor/motor/BUILD": NODE_BUILD}
        for kind, snippet in (("io", STD_CERR), ("lock", STD_MUTEX)):
            files = {path: snippet + "int x;\n" + snippet, **extra}
            for count, expected, said in (
                    ("2", 0, "no new"),
                    ("1", 1, f"{path}:1, 3: 2 {kind} hits, 1 allowed"),
                    ("3", 1, "lower it to 2")):
                with self.subTest(kind=kind, count=count):
                    failures, out = lint(
                        files, f"{path} {kind} {count} construction-only")
                    self.assertEqual(failures, expected, out)
                    self.assertIn(said, out)
            with self.subTest(kind=kind, case="stale"):
                failures, out = lint(
                    {path: "int x;\n", **extra},
                    f"{path} {kind} 1 construction-only")
                self.assertEqual(failures, 1, out)
                self.assertIn(f"stale entry `{path} {kind}`", out)

    # REQ-RT-17: files in subdirectories of a node package belong to that node
    # package up to any nested BUILD / BUILD.bazel boundary.
    def test_node_package_subdirectories_scanned_up_to_nested_build_boundary(
            self):
        for path, text, kind, extra in (
                ("bench/arm/detail/helper.cc", CLOCK_GETTIME, "clock",
                 {"bench/arm/BUILD": NODE_BUILD}),
                ("bench/arm/sub/deep/helper.h", STD_MUTEX, "lock",
                 {"bench/arm/BUILD": NODE_BUILD}),
                ("examples/arm/internal/util.py", PY_IMPORT_RANDOM, "random",
                 {"examples/arm/BUILD.bazel": PY_NODE_BUILD}),
                ("talOS/teleop/detail/helper.cc", STD_CERR, "io", {})):
            with self.subTest(caught=path):
                failures, out = lint({path: text, **extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:1: {kind}", out)

        # A nested BUILD or BUILD.bazel starts a separate non-node package.
        failures, out = lint({
            "bench/arm/BUILD": NODE_BUILD,
            "bench/arm/subpkg/BUILD": 'cc_library(name = "sub")\n',
            "bench/arm/subpkg/tool.cc": CLOCK_GETTIME + STD_MUTEX + STD_COUT,
            "bench/arm/subpkg/inner/tool.cc": STD_RAND + SLEEP,
            "talOS/teleop/subpkg/BUILD.bazel": 'cc_library(name = "sub")\n',
            "talOS/teleop/subpkg/helper.cc": STD_CERR + STD_MUTEX,
        })
        self.assertEqual(failures, 0, out)

    # REQ-RT-17: multiline invocations split across lines (or comments) are
    # still caught for clock, sleep, random, io, and lock.
    def test_multiline_invocations_are_caught(self):
        cc_node = ("bench/main_processor/motor/motor.cc",
                   {"bench/main_processor/motor/BUILD": NODE_BUILD})
        py_node = ("examples/arm/arm.py",
                   {"examples/arm/BUILD.bazel": PY_NODE_BUILD})
        cases = (
            ("cc_multiline_clock", *cc_node,
             "auto t = std::chrono::steady_clock::\n    " + "now();\n",
             "clock", 1),
            ("cc_multiline_sleep", *cc_node,
             "std::this_thread::sleep" + "_for\n    (1ms);\n",
             "sleep", 1),
            ("cc_multiline_random", *cc_node,
             "int x = std::" + "rand\n    ();\n",
             "random", 1),
            ("cc_multiline_io_stream", *cc_node,
             "std::\n    " + "cout << 1;\n",
             "io", 1),
            ("cc_multiline_io_printf", *cc_node,
             "prin" + 'tf\n    ("%d", x);\n',
             "io", 1),
            ("cc_multiline_lock", *cc_node,
             "std::\n    " + "mutex mu_;\n",
             "lock", 1),
            ("py_multiline_clock", *py_node,
             "t = (\n    time\n    ." + "monotonic()\n)\n",
             "clock", 2),
            ("py_multiline_sleep", *py_node,
             "time.sleep \\\n    " + "(0.1)\n",
             "sleep", 1),
            ("py_multiline_from_os_urandom", *py_node,
             "from os import (\n    path,\n    " + "urandom,\n)\n",
             "random", 1),
            ("py_multiline_io_print", *py_node,
             "pri" + 'nt \\\n    ("hi")\n',
             "io", 1),
            ("py_multiline_from_threading_lock", *py_node,
             "from threading import (\n    Event,\n    " + "Lock,\n)\n",
             "lock", 1),
            ("py_multiline_threading_lock_attr", *py_node,
             "mu = (\n    threading\n    ." + "Lock()\n)\n",
             "lock", 2),
        )
        for name, path, extra, text, kind, expected_line in cases:
            with self.subTest(name=name):
                failures, out = lint({path: text, **extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:{expected_line}: {kind}", out)

    # REQ-RT-17: C++ line splices, prefixed raw strings, aliased node loads,
    # numeric flaky=1, and duplicate allowlist lines must not slip past.
    def test_lexer_bypasses_aliased_node_load_and_duplicate_allowlist_fail(self):
        # 1. C++ phase-2 backslash-newline splice inside an identifier.
        spliced_sleep = "std::this_thread::sleep_\\\n" + "for(1ms);\n"
        failures, out = lint({"talOS/rtms/rtms_test.cc": spliced_sleep})
        self.assertEqual(failures, 1, out)
        self.assertIn("talOS/rtms/rtms_test.cc:1: sleep", out)

        # 2. Prefixed C++ raw strings (`u8R`, `LR`, `uR`, `UR`) containing
        #    quotes and `/*` must not open a block comment that swallows EOF.
        for prefix in ("LR", "u8R", "uR", "UR"):
            with self.subTest(prefix=prefix):
                src = (
                    f'const auto* s = {prefix}"(quote " /* not a comment)";\n'
                    + SLEEP
                )
                failures, out = lint({"talOS/rtms/rtms_test.cc": src})
                self.assertEqual(failures, 1, out)
                self.assertIn("talOS/rtms/rtms_test.cc:2: sleep", out)

        # 3. Aliased `load()` of `talos_cc_node` still marks the node package.
        aliased_build = (
            'load("//talOS/build:contract.bzl", my_node = "talos_cc_node")\n'
            'my_node(name = "node", srcs = ["motor.cc"])\n'
        )
        failures, out = lint({
            "bench/main_processor/motor/BUILD": aliased_build,
            "bench/main_processor/motor/motor.cc": CLOCK_GETTIME,
        })
        self.assertEqual(failures, 1, out)
        self.assertIn("bench/main_processor/motor/motor.cc:1: clock", out)

        # 4. Bazel accepts integer `flaky = 1` as truthy on test rules.
        failures, out = lint({"talOS/node/BUILD": "    fla" + "ky = 1,\n"})
        self.assertEqual(failures, 1, out)
        self.assertIn("talOS/node/BUILD:1: retry", out)

        # 5. Duplicate allowlist entries for the same (path, kind) fail closed.
        path = "talOS/launcher/launcher_test.cc"
        dup_allowlist = (
            f"{path} sleep 1 first reason\n"
            f"{path} sleep 2 widened reason\n"
        )
        failures, out = lint({path: SLEEP + SLEEP}, dup_allowlist)
        self.assertGreaterEqual(failures, 1, out)
        self.assertIn("duplicate", out.lower())

    # REQ-RT-06, REQ-RT-17: leading UTF-8 BOM must not bypass line-1 Python
    # node imports or BUILD parsing, and any `*.bazelrc` must be scanned for
    # retry flags (RULES.md 3, RULES.md 12).
    def test_utf8_bom_and_named_bazelrc_files_are_caught(self):
        py_extra = {"examples/arm/BUILD.bazel": "\ufeff" + PY_NODE_BUILD}
        for name, text, kind in (
            ("bom_import_subprocess", "\ufeff" + PY_IMPORT_SUBPROCESS, "io"),
            ("bom_from_time_import",
             "\ufefffrom " + "time import sleep as s\n", "clock"),
            ("bom_import_random", "\ufeff" + PY_IMPORT_RANDOM, "random"),
            ("bom_from_threading_lock",
             "\ufeff" + PY_FROM_THREADING_LOCK, "lock"),
        ):
            with self.subTest(name=name):
                failures, out = lint({"examples/arm/arm.py": text, **py_extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"examples/arm/arm.py:1: {kind}", out)

        # Disk read via read_file strips raw UTF-8 BOM bytes.
        with tempfile.TemporaryDirectory(
                dir=os.environ.get("TEST_TMPDIR")) as root:
            py_path = os.path.join(root, "arm.py")
            with open(py_path, "wb") as f:
                f.write(b"\xef\xbb\xbf" + PY_IMPORT_SUBPROCESS.encode("utf-8"))
            text = lint_test_time.read_file(py_path)
            self.assertFalse(text.startswith("\ufeff"))
            failures, out = lint({"examples/arm/arm.py": text, **py_extra})
            self.assertEqual(failures, 1, out)
            self.assertIn("examples/arm/arm.py:1: io", out)

        # Named `*.bazelrc` files (such as `talos.bazelrc`) are retry configs.
        retry_line = "test --flaky" + "_test_attempts=3\n"
        for rc_path in ("talos.bazelrc", "ci.bazelrc",
                        "examples/robot_repo/.bazelrc"):
            with self.subTest(rc=rc_path):
                self.assertTrue(lint_test_time.is_retry_config(rc_path))
                failures, out = lint({rc_path: retry_line})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{rc_path}:1: retry", out)

    # REQ-RT-17: steady_now, random_device, getrandom/getentropy,
    # clock_nanosleep, timespec_get, bare/::time(, and Python clock/random
    # import & alias bypasses must all be caught without false positives.
    def test_req_rt_17_wall_clock_sleep_and_random_bypasses_are_caught(self):
        cc_node = ("bench/main_processor/motor/motor.cc",
                   {"bench/main_processor/motor/BUILD": NODE_BUILD})
        py_node = ("examples/arm/arm.py",
                   {"examples/arm/BUILD.bazel": PY_NODE_BUILD})
        framework_node = ("talOS/teleop/node.cc", {})
        test_cc = ("talOS/rtms/rtms_test.cc", {})

        cases = (
            # C++ steady_now()
            ("cc_qualified_steady_now", *cc_node,
             "auto t = talos::event::steady_" + "now();\n", "clock", 1),
            ("cc_short_steady_now", *cc_node,
             "auto t = event::steady_" + "now();\n", "clock", 1),
            ("cc_bare_steady_now", *cc_node,
             "auto t = steady_" + "now();\n", "clock", 1),
            ("framework_steady_now", *framework_node,
             "auto t = talos::event::steady_" + "now();\n", "clock", 1),
            # C++ random_device, getrandom, getentropy
            ("cc_std_random_device_decl", *cc_node,
             "std::random_" + "device rd;\n", "random", 1),
            ("cc_std_random_device_temp", *cc_node,
             "auto x = std::random_" + "device{}();\n", "random", 1),
            ("cc_bare_random_device", *cc_node,
             "random_" + "device rd;\n", "random", 1),
            ("cc_getrandom", *cc_node,
             "auto n = get" + "random(buf, sizeof(buf), 0);\n", "random", 1),
            ("cc_global_getrandom", *cc_node,
             "auto n = ::get" + "random(buf, sizeof(buf), 0);\n", "random", 1),
            ("cc_getentropy", *cc_node,
             "int rc = get" + "entropy(buf, sizeof(buf));\n", "random", 1),
            ("cc_global_getentropy", *cc_node,
             "int rc = ::get" + "entropy(buf, sizeof(buf));\n", "random", 1),
            # C++ clock_nanosleep (both tests and node code)
            ("cc_node_clock_nanosleep", *cc_node,
             "clock_" + "nanosleep(CLOCK_MONOTONIC, 0, &ts, nullptr);\n",
             "sleep", 1),
            ("cc_test_clock_nanosleep", *test_cc,
             "::clock_" + "nanosleep(CLOCK_MONOTONIC, 0, &ts, nullptr);\n",
             "sleep", 1),
            # C++ timespec_get
            ("cc_timespec_get", *cc_node,
             "timespec_" + "get(&ts, TIME_UTC);\n", "clock", 1),
            ("cc_std_timespec_get", *cc_node,
             "std::timespec_" + "get(&ts, TIME_UTC);\n", "clock", 1),
            ("cc_global_timespec_get", *cc_node,
             "::timespec_" + "get(&ts, TIME_UTC);\n", "clock", 1),
            # C++ bare time( and ::time(
            ("cc_bare_time_assign", *cc_node,
             "auto t = ti" + "me(nullptr);\n", "clock", 1),
            ("cc_bare_time_stmt", *cc_node,
             "ti" + "me(&now);\n", "clock", 1),
            ("cc_bare_time_return", *cc_node,
             "return ti" + "me(0);\n", "clock", 1),
            ("cc_bare_time_cast", *cc_node,
             "auto t = (long)ti" + "me(nullptr);\n", "clock", 1),
            ("cc_bare_time_if", *cc_node,
             "if (ok) ti" + "me(&now);\n", "clock", 1),
            ("cc_bare_time_multiline", *cc_node,
             "auto t = ti" + "me(\n    nullptr);\n", "clock", 1),
            ("cc_global_time", *cc_node,
             "auto t = ::ti" + "me(nullptr);\n", "clock", 1),
            # Python aliased time/datetime/random/os.getrandom/uuid imports
            ("py_from_time_as", *py_node,
             "from ti" + "me import monotonic as mono\n", "clock", 1),
            ("py_inline_suite_import_time_as", *py_node,
             "if True: import ti" + "me as wall\n", "clock", 1),
            ("py_inline_suite_from_time_as", *py_node,
             "if True: from ti" + "me import sleep as nap\n", "clock", 1),
            ("py_from_datetime_as", *py_node,
             "from date" + "time import datetime as dt\n", "clock", 1),
            ("py_from_datetime_date_as", *py_node,
             "from date" + "time import date as d\n", "clock", 1),
            ("py_from_datetime_star", *py_node,
             "from date" + "time import *\n", "clock", 1),
            ("py_from_datetime_multiline", *py_node,
             "from date" + "time import (\n    timedelta,\n    datetime as dt,\n)\n",
             "clock", 1),
            ("py_import_datetime_as", *py_node,
             "import date" + "time as dt\n", "clock", 1),
            ("py_import_multi_datetime", *py_node,
             "import math, date" + "time as dt\n", "clock", 1),
            ("py_date_today", *py_node,
             "d = da" + "te.today()\n", "clock", 1),
            ("py_import_random_as", *py_node,
             "import ran" + "dom as rng\n", "random", 1),
            ("py_from_random_as", *py_node,
             "from ran" + "dom import randint as ri\n", "random", 1),
            ("py_inline_suite_import_random_as", *py_node,
             "if True: import ran" + "dom as rng\n", "random", 1),
            ("py_import_numpy_random_as", *py_node,
             "import numpy.ran" + "dom as nr\n", "random", 1),
            ("py_from_numpy_random", *py_node,
             "from numpy.ran" + "dom import default_rng as dr\n", "random", 1),
            ("py_from_numpy_import_random_as", *py_node,
             "from numpy import ran" + "dom as nr\n", "random", 1),
            ("py_os_getrandom", *py_node,
             "b = os.get" + "random(4)\n", "random", 1),
            ("py_aliased_os_getrandom", *py_node,
             "import os as o\nb = o.get" + "random(4)\n", "random", 2),
            ("py_from_os_getrandom_as", *py_node,
             "from os import get" + "random as gr\n", "random", 1),
            ("py_from_os_getrandom_multiline", *py_node,
             "from os import (\n    path,\n    get" + "random,\n)\n",
             "random", 1),
            ("py_uuid4", *py_node,
             "u = uuid.uu" + "id4()\n", "random", 1),
            ("py_aliased_uuid4", *py_node,
             "import uuid as u\nx = u.uu" + "id4()\n", "random", 2),
            ("py_uuid1", *py_node,
             "u = uuid.uu" + "id1()\n", "random", 1),
            ("py_from_uuid4_as", *py_node,
             "from uuid import uu" + "id4 as u4\n", "random", 1),
            ("py_from_uuid_star", *py_node,
             "from uuid import *\n", "random", 1),
            ("py_from_datetime_backslash_cont", *py_node,
             "from datetime import \\\n    datetime as dt\n", "clock", 1),
            ("py_from_os_backslash_cont", *py_node,
             "from os import \\\n    get" + "random as gr\n", "random", 1),
            ("py_from_uuid_backslash_cont", *py_node,
             "from uuid import \\\n    uu" + "id4 as u4\n", "random", 1),
            ("py_from_numpy_backslash_cont", *py_node,
             "from numpy import \\\n    random as nr\n", "random", 1),
            ("py_from_threading_backslash_cont", *py_node,
             "from threading import \\\n    Lock as L\n", "lock", 1),
        )
        for name, path, extra, text, kind, expected_line in cases:
            with self.subTest(name=name):
                failures, out = lint({path: text, **extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:{expected_line}: {kind}", out)

        # Negative cases: member calls, qualified non-std calls, C++/Python
        # function definitions, comments, strings, non-clock datetime/uuid
        # imports, and test-only uses must not false-positive.
        failures, out = lint({
            "bench/main_processor/motor/BUILD": NODE_BUILD,
            "bench/main_processor/motor/motor.cc": (
                "// steady_" + "now(); std::random_" + "device rd;\n"
                "/* ti" + "me(nullptr); timespec_" + "get(&ts, 0); */\n"
                'const char* s = "ti' + 'me(nullptr) get' + 'random(b, 4, 0)";\n'
                "auto a = obj.time();\n"
                "auto b = obj.time(1);\n"
                "auto c = ptr->time();\n"
                "auto d = ptr->time(1);\n"
                "auto e = my_ns::time(nullptr);\n"
                "auto f = Clock::time(0);\n"
                "double time() const { return 0.0; }\n"
                "double time(int x) const { return x; }\n"
                "void time(std::int64_t t);\n"
                "auto g = my_time(0);\n"
                "auto h = obj.steady_now();\n"
                "auto i = ptr->steady_now();\n"
                "auto j = obj.getrandom(buf, 4, 0);\n"
                "auto k = ptr->getentropy(buf, 4);\n"
                "auto l = my_ns::getrandom(buf, 4, 0);\n"
                "auto m = obj.timespec_get(&ts, 0);\n"
                "auto n = my_ns::timespec_get(&ts, 0);\n"
            ),
            # Tests may use node-only APIs (steady_now, random_device, etc.).
            "bench/main_processor/motor/node_test.cc": (
                "auto t = event::steady_" + "now();\n"
                "std::random_" + "device rd;\n"
                "auto n = get" + "random(buf, 4, 0);\n"
                "auto s = ti" + "me(nullptr);\n"
            ),
            "examples/arm/BUILD.bazel": PY_NODE_BUILD,
            "examples/arm/arm.py": (
                "class Timer:\n"
                "    def time(self):\n"
                "        return 0\n"
                "    def time_at(self, x):\n"
                "        return self.time()\n"
                "def time(x):\n"
                "    return x\n"
                "y = obj.time(1)\n"
                "from datetime import timedelta, timezone\n"
                "from uuid import UUID, uuid5\n"
                "from mypkg import datetime\n"
                "from mypkg import uuid\n"
                "import my_datetime\n"
            ),
        })
        self.assertEqual(failures, 0, out)

    # AGENTS.md "Verification practice" 4: under --base, tools/lint_test_time_frozen.txt
    # is held against its counts at the merge base so a single commit cannot
    # grow both the allowlist's baseline: count and the frozen count together.
    def test_the_frozen_baseline_never_grows_past_its_base(self):
        path = "talOS/launcher/launcher_test.cc"
        other = "talOS/launcher/other_test.cc"
        renamed = "talOS/launcher/renamed_test.cc"
        base_frozen = {(path, "sleep"): 2}
        for name, current, renames, expected in (
                ("unchanged", {(path, "sleep"): 2}, {}, 0),
                ("lowered", {(path, "sleep"): 1}, {}, 0),
                ("deleted", {}, {}, 0),
                ("renamed same count", {(renamed, "sleep"): 2},
                 {renamed: path}, 0),
                ("renamed lowered", {(renamed, "sleep"): 1},
                 {renamed: path}, 0),
                ("raised count", {(path, "sleep"): 3}, {}, 1),
                ("added key", {(path, "sleep"): 2, (other, "sleep"): 1},
                 {}, 1),
                ("added kind", {(path, "sleep"): 2, (path, "clock"): 1},
                 {}, 1),
                ("introduced against empty base", {(path, "sleep"): 1},
                 {}, 1),
                ("renamed raised count", {(renamed, "sleep"): 3},
                 {renamed: path}, 1),
                ("renamed keeps old key too",
                 {(path, "sleep"): 1, (renamed, "sleep"): 1},
                 {renamed: path}, 1),
                ("copy not rename", {(other, "sleep"): 1}, {}, 1)):
            with self.subTest(name):
                base = ({} if name == "introduced against empty base"
                        else base_frozen)
                problems = lint_test_time.frozen_growth(
                    current, base, renames)
                self.assertEqual(len(problems), expected, problems)

        # Through lint(): growing both allowlist and frozen in one change
        # passes without base and fails with base.
        files = {
            path: SLEEP * 3,
            lint_test_time.FROZEN: f"{path} sleep 3\n",
        }
        allowlist = f"{path} sleep 3 baseline: observed\n"
        out_no_base = io.StringIO()
        self.assertEqual(
            lint_test_time.lint(sorted(files), files.get, allowlist,
                                out=out_no_base), 0, out_no_base.getvalue())
        self.assertIn("no --base", out_no_base.getvalue())
        out_base = io.StringIO()
        self.assertEqual(
            lint_test_time.lint(sorted(files), files.get, allowlist,
                                out=out_base, base=(base_frozen, {})),
            1, out_base.getvalue())
        self.assertIn("above 2 at the base", out_base.getvalue())

    # AGENTS.md "Verification practice" 4: end-to-end --base in git catches
    # raising both allowlist and frozen counts in one commit, introducing a
    # frozen entry where the merge base had none, merge commits, and fails
    # closed on bad arguments, unknown revisions, or symlinked frozen files;
    # --root checks a repository outside cwd.
    def test_cli_base_and_root_hold_frozen_baseline_to_merge_base(self):
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "lint_test_time.py")
        env = {k: v for k, v in os.environ.items()
               if not k.startswith("GIT_")
               and k not in ("BUILD_WORKSPACE_DIRECTORY",
                             "BUILD_WORKING_DIRECTORY")}
        env.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
                   GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
                   GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")
        with tempfile.TemporaryDirectory() as tmp:
            repo = os.path.join(tmp, "repo")
            path = "talOS/launcher/launcher_test.cc"
            renamed = "talOS/launcher/moved_test.cc"

            def git(*args):
                return subprocess.run(
                    ["git", *args], cwd=repo, env=env, check=True,
                    capture_output=True, text=True).stdout.strip()

            def put(rel, text):
                full = os.path.join(repo, rel)
                os.makedirs(os.path.dirname(full), exist_ok=True)
                with open(full, "w", encoding="utf-8") as f:
                    f.write(text)

            def run(*args, cwd=repo):
                proc = subprocess.run([sys.executable, script, *args],
                                      cwd=cwd, env=env, capture_output=True,
                                      text=True)
                return proc.returncode, proc.stdout + proc.stderr

            os.makedirs(repo)
            git("init", "-q", "--template=", "-b", "main")
            put(lint_test_time.ALLOWLIST, "")
            put(path, "int ok = 0;\n")
            git("add", ".")
            git("commit", "-qm", "no frozen file yet")
            empty_base = git("rev-parse", "HEAD")

            # Introducing a baseline+frozen entry in one commit passes without
            # --base and fails under --base against a base without the file.
            put(path, SLEEP * 2)
            put(lint_test_time.ALLOWLIST,
                f"{path} sleep 2 baseline: observed\n")
            put(lint_test_time.FROZEN, f"{path} sleep 2\n")
            git("add", ".")
            git("commit", "-qm", "introduce frozen baseline")
            code, out = run()
            self.assertEqual(code, 0, out)
            code, out = run("--base", empty_base)
            self.assertEqual(code, 1, out)
            self.assertIn("not in the frozen list at the base", out)

            with_frozen = git("rev-parse", "HEAD")

            # Raising the frozen count alongside allowlist fails under --base,
            # including through --root from outside the repo.
            put(path, SLEEP * 3)
            put(lint_test_time.ALLOWLIST,
                f"{path} sleep 3 baseline: observed\n")
            put(lint_test_time.FROZEN, f"{path} sleep 3\n")
            git("add", ".")
            git("commit", "-qm", "raise frozen count")
            code, out = run("--base", with_frozen)
            self.assertEqual(code, 1, out)
            self.assertIn("above 2 at the base", out)
            code, out = run("--root", repo, "--base", with_frozen, cwd=tmp)
            self.assertEqual(code, 1, out)
            self.assertIn("above 2 at the base", out)

            # A merge commit bringing in a branch that raised frozen still
            # fails against main.
            git("checkout", "-q", "-b", "feature", "HEAD")
            git("checkout", "-q", "main")
            git("reset", "--hard", "-q", with_frozen)
            put("docs/note.md", "main moves on\n")
            git("add", ".")
            git("commit", "-qm", "main unrelated")
            git("checkout", "-q", "feature")
            git("merge", "-q", "--no-ff", "-m", "merge main", "main")
            code, out = run("--base", "main")
            self.assertEqual(code, 1, out)
            self.assertIn("above 2 at the base", out)

            # Renaming the file and lowering the count passes under --base.
            git("checkout", "-q", "main")
            git("mv", path, renamed)
            put(renamed, SLEEP)
            put(lint_test_time.ALLOWLIST,
                f"{renamed} sleep 1 baseline: observed\n")
            put(lint_test_time.FROZEN, f"{renamed} sleep 1\n")
            git("add", ".")
            git("commit", "-qm", "rename and shrink")
            code, out = run("--base", with_frozen)
            self.assertEqual(code, 0, out)
            code, out = run("--root", repo, "--base", with_frozen, cwd=tmp)
            self.assertEqual(code, 0, out)
            # Without --root, `bazel run @talos//tools:lint_test_time` defaults
            # to BUILD_WORKSPACE_DIRECTORY and resolves relative --allowlist
            # against BUILD_WORKING_DIRECTORY; relative --root (`.` or a
            # relative subdir) also resolves against BUILD_WORKING_DIRECTORY.
            other = os.path.join(tmp, "other")
            os.makedirs(other)
            ws_env = {**env, "BUILD_WORKSPACE_DIRECTORY": repo,
                      "BUILD_WORKING_DIRECTORY": repo}
            ws_proc = subprocess.run(
                [sys.executable, script, "--base", with_frozen,
                 "--allowlist", lint_test_time.ALLOWLIST],
                cwd=other, env=ws_env, capture_output=True, text=True)
            self.assertEqual(ws_proc.returncode, 0,
                             ws_proc.stdout + ws_proc.stderr)
            for rel_root, work_dir in ((".", repo), ("repo", tmp)):
                with self.subTest(rel_root=rel_root):
                    rel_proc = subprocess.run(
                        [sys.executable, script, "--root", rel_root,
                         "--base", with_frozen],
                        cwd=other,
                        env={**env, "BUILD_WORKING_DIRECTORY": work_dir},
                        capture_output=True, text=True)
                    self.assertEqual(rel_proc.returncode, 0,
                                     rel_proc.stdout + rel_proc.stderr)

            # Symlinked frozen file fails closed.
            os.unlink(os.path.join(repo, lint_test_time.FROZEN))
            os.symlink(lint_test_time.ALLOWLIST,
                       os.path.join(repo, lint_test_time.FROZEN))
            code, out = run("--base", with_frozen)
            self.assertEqual(code, 2, out)
            git("checkout", "-q", "--", lint_test_time.FROZEN)

            # Bad arguments, missing --root dir, and unknown --base fail closed.
            for bad in (["--base"], ["--base", ""], ["--root", "/no/such/dir"],
                        ["--unknown"], ["--base", "no-such-rev"]):
                with self.subTest(bad=bad):
                    code, out = run(*bad)
                    self.assertNotEqual(code, 0, out)

    # Standalone robot repositories hold main_processor/configuration/robot.toml
    # at repo root; node packages under main_processor/ are still scanned.
    def test_standalone_root_robot_config_scans_main_processor_nodes(self):
        failures, out = lint({
            "main_processor/configuration/robot.toml": "[robot]\n",
            "main_processor/arm/BUILD": NODE_BUILD,
            "main_processor/arm/arm.cc": "std::cout << 1;\n",
        })
        self.assertEqual(failures, 1, out)
        self.assertIn("main_processor/arm/arm.cc:1: io", out)


if __name__ == "__main__":
    unittest.main()
