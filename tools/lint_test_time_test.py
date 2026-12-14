"""Unit tests for tools/lint_test_time.py on in-memory files."""

import io
import os
import subprocess
import sys
import tempfile
import unittest

from tools.lint_test_time_test_support import (
    ALIAS_CLOCK,
    ATTEMPTS,
    CLOCK,
    FLAKY,
    LAUNCHER_BUILD,
    NODE_BUILD,
    POLLER_ALIAS,
    POLLER_NOW,
    PY_CLOCK,
    PY_MONOTONIC_NS,
    PY_PERF_COUNTER,
    PY_SLEEP,
    PY_TIME_NS,
    SLEEP,
    TS_CLOCK,
    TS_SLEEP,
    lint,
)
from tools.test_time import build_graph, engine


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
        owned = build_graph.test_rule_lanes(sorted(files), files.get)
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
                 {path: SLEEP, engine.FROZEN: f"{path} sleep\n"},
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
                problems = engine.frozen_growth(
                    current, base, renames)
                self.assertEqual(len(problems), expected, problems)

        # Through lint(): growing both allowlist and frozen in one change
        # passes without base and fails with base.
        files = {
            path: SLEEP * 3,
            engine.FROZEN: f"{path} sleep 3\n",
        }
        allowlist = f"{path} sleep 3 baseline: observed\n"
        out_no_base = io.StringIO()
        self.assertEqual(
            engine.lint(sorted(files), files.get, allowlist,
                                out=out_no_base), 0, out_no_base.getvalue())
        self.assertIn("no --base", out_no_base.getvalue())
        out_base = io.StringIO()
        self.assertEqual(
            engine.lint(sorted(files), files.get, allowlist,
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
            put(engine.ALLOWLIST, "")
            put(path, "int ok = 0;\n")
            git("add", ".")
            git("commit", "-qm", "no frozen file yet")
            empty_base = git("rev-parse", "HEAD")

            # Introducing a baseline+frozen entry in one commit passes without
            # --base and fails under --base against a base without the file.
            put(path, SLEEP * 2)
            put(engine.ALLOWLIST,
                f"{path} sleep 2 baseline: observed\n")
            put(engine.FROZEN, f"{path} sleep 2\n")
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
            put(engine.ALLOWLIST,
                f"{path} sleep 3 baseline: observed\n")
            put(engine.FROZEN, f"{path} sleep 3\n")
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
            put(engine.ALLOWLIST,
                f"{renamed} sleep 1 baseline: observed\n")
            put(engine.FROZEN, f"{renamed} sleep 1\n")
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
                 "--allowlist", engine.ALLOWLIST],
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
            os.unlink(os.path.join(repo, engine.FROZEN))
            os.symlink(engine.ALLOWLIST,
                       os.path.join(repo, engine.FROZEN))
            code, out = run("--base", with_frozen)
            self.assertEqual(code, 2, out)
            git("checkout", "-q", "--", engine.FROZEN)

            # Bad arguments, missing --root dir, and unknown --base fail closed.
            for bad in (["--base"], ["--base", ""], ["--root", "/no/such/dir"],
                        ["--unknown"], ["--base", "no-such-rev"]):
                with self.subTest(bad=bad):
                    code, out = run(*bad)
                    self.assertNotEqual(code, 0, out)


if __name__ == "__main__":
    unittest.main()
