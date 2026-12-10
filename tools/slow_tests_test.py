"""Unit tests for tools/slow_tests.py on fixture test results."""

import contextlib
import io
import json
import os
import subprocess
import tempfile
import unittest
from unittest import mock

from tools import slow_tests

# googletest's own file: the binary's time, to the millisecond.
GTEST_XML = """<?xml version="1.0" encoding="UTF-8"?>
<testsuites tests="2" failures="0" time="12.164" name="AllTests">
  <testsuite name="ReplayInputsTest" tests="2" time="12.164">
    <testcase name="A" status="run" time="10.1" classname="ReplayInputsTest" />
    <testcase name="B" status="run" time="2.064" classname="ReplayInputsTest" />
  </testsuite>
</testsuites>
"""

# What Bazel writes for a test that writes none: whole seconds of the action,
# and the test's log, here Python unittest's.
GENERATED_XML = """<?xml version="1.0" encoding="UTF-8"?>
<testsuites>
  <testsuite name="pkg/sim/startup_test" tests="1" failures="0" errors="0">
    <testcase name="pkg/sim/startup_test" status="run" duration="9" time="9"></testcase>
    <system-out><![CDATA[.....
----------------------------------------------------------------------
Ran 5 tests in 9.800s

OK]]></system-out>
  </testsuite>
</testsuites>
"""

FAST_XML = GENERATED_XML.replace('"9"', '"1"').replace("9.800s", "1.2s")

# What Bazel writes for a shell test: whole seconds, no unittest summary.
SHELL_XML = """<?xml version="1.0" encoding="UTF-8"?>
<testsuites>
  <testsuite name="pkg/sh_test" tests="1" failures="0" errors="0">
    <testcase name="pkg/sh_test" status="run" duration="5" time="5"></testcase>
    <system-out><![CDATA[PASS]]></system-out>
  </testsuite>
</testsuites>
"""


def varint(value):
    out = bytearray()
    while True:
        out.append(value & 0x7F | (0x80 if value > 0x7F else 0))
        value >>= 7
        if not value:
            return bytes(out)


def cache_status(run_duration_millis):
    """A test.cache_status (Bazel's TestResultData) with the fields Bazel
    writes around run_duration_millis (12): test_passed (2), passed_log (10),
    test_process_times (11), start_time_millis_epoch (15)."""
    log = b"/execroot/_main/bazel-out/k8-fastbuild/testlogs/pkg/test.log"
    return (b"\x10\x01" + b"\x52" + varint(len(log)) + log +
            b"\x58" + varint(run_duration_millis) +
            b"\x60" + varint(run_duration_millis) +
            b"\x78" + varint(1794541817011))


def write_tree(root, files):
    for path, content in files:
        full = os.path.join(root, path)
        os.makedirs(os.path.dirname(full), exist_ok=True)
        with open(full, "wb" if isinstance(content, bytes) else "w") as handle:
            handle.write(content)


class SlowTestsTest(unittest.TestCase):
    def test_testlogs_report_each_action_over_the_threshold_slowest_first(self):
        with tempfile.TemporaryDirectory(dir=os.environ.get("TEST_TMPDIR")) as root:
            for path, text in (
                    ("talOS/launcher/replay_inputs_test/test.xml", GTEST_XML),
                    ("pkg/sim/startup_test/shard_2_of_3/test.xml", GENERATED_XML),
                    ("pkg/sim/fast_test/test.xml", FAST_XML),
                    ("pkg/sim/broken_test/test.xml", "<testsuites")):
                os.makedirs(os.path.dirname(os.path.join(root, path)), exist_ok=True)
                with open(os.path.join(root, path), "w", encoding="utf-8") as handle:
                    handle.write(text)
            results = slow_tests.from_testlogs(root)
            out = io.StringIO()
            slow = slow_tests.report(results, 3.0, out)
        self.assertEqual(slow, [
            ("//talOS/launcher:replay_inputs_test", 12.164),
            ("//pkg/sim:startup_test (shard_2_of_3)", 9.8)])
        self.assertIn("2 of 3 test actions over 3 s", out.getvalue())

    def test_bep_reads_milliseconds_names_the_run_and_takes_lanes_from_tags(self):
        lines = [
            json.dumps({"id": {"targetCompleted": {"label": "//a:slow_test"}},
                        "completed": {"success": True,
                                      "tag": ["integration", "exclusive"]}}),
            json.dumps({"id": {"testResult": {"label": "//a:slow_test", "run": 2,
                                              "shard": 1, "attempt": 1}},
                        "testResult": {"testAttemptDurationMillis": "4250"}}),
            json.dumps({"id": {"targetCompleted": {"label": "//a:new_test"}},
                        "completed": {"success": True, "tag": ["no_tsan"]}}),
            json.dumps({"id": {"testResult": {"label": "//a:new_test", "run": 1,
                                              "shard": 1, "attempt": 1}},
                        "testResult": {"testAttemptDuration": "3.5s"}}),
            # proto3 JSON omits an empty repeated field: an untagged target.
            json.dumps({"id": {"targetCompleted": {"label": "//a:unit_test"}},
                        "completed": {"success": True}}),
            json.dumps({"id": {"progress": {}}, "progress": {}}),
            ""]
        results, lanes = slow_tests.from_bep(lines)
        self.assertEqual(results, [("//a:slow_test (run 2)", 4.25),
                                   ("//a:new_test", 3.5)])
        self.assertEqual(lanes, {"//a:slow_test": "integration",
                                 "//a:new_test": "fast", "//a:unit_test": "fast"})

    def test_check_fails_an_enforced_overrun_without_bazel_query(self):
        # CI's event file: most fast-lane targets carry no tag, so their
        # targetCompleted event has no `tag` field. The lanes must come from
        # the events alone; a query that cannot run must not pass the check.
        events = [
            ({"targetCompleted": {"label": "//a:unit_test"}}, {"success": True}),
            ({"testResult": {"label": "//a:unit_test"}},
             {"testAttemptDurationMillis": "1000"}),
            ({"targetCompleted": {"label": "//a:sim_test"}},
             {"success": True, "tag": ["integration"]}),
            ({"testResult": {"label": "//a:sim_test"}},
             {"testAttemptDurationMillis": "45000"})]
        with tempfile.TemporaryDirectory(dir=os.environ.get("TEST_TMPDIR")) as root:
            bep = os.path.join(root, "events.json")
            with open(bep, "w", encoding="utf-8") as handle:
                for key, body in events:
                    name = next(iter(key))
                    event = {"id": key,
                             "completed" if name == "targetCompleted" else name: body}
                    handle.write(json.dumps(event) + "\n")
            unavailable = subprocess.CompletedProcess([], 2, stdout="", stderr="")
            with mock.patch.object(slow_tests.subprocess, "run",
                                   return_value=unavailable), \
                    contextlib.redirect_stdout(io.StringIO()) as out:
                code = slow_tests.main(["--check", "--bep", bep,
                                        "--enforce", "integration"])
        self.assertEqual(code, 1, out.getvalue())
        self.assertIn("over the integration lane's 30 s", out.getvalue())

    def test_lane_query_fails_loudly_when_bazel_query_fails_or_finds_nothing(self):
        for returncode, stdout in ((2, "//a:sim_test\n"), (0, ""), (3, "")):
            result = subprocess.CompletedProcess([], returncode, stdout=stdout,
                                                 stderr="ERROR: no server")
            with self.subTest(returncode=returncode, stdout=stdout):
                with mock.patch.object(slow_tests.subprocess, "run",
                                       return_value=result), \
                        self.assertRaises(SystemExit) as raised, \
                        contextlib.redirect_stderr(io.StringIO()):
                    slow_tests.query_lanes()
                self.assertNotEqual(raised.exception.code, 0)

    # Targets carrying multiple lane tags must fail closed rather
    # than picking a looser budget or dodging `--enforce`.
    def test_multiple_lane_tags_fail_closed(self):
        for tags in (
                ["heavy", "integration"],
                ["heavy", "e2e", "perf"],
                ["integration", "perf"],
                ["e2e", "perf"]):
            with self.subTest(tags=tags):
                with self.assertRaisesRegex(ValueError, "multiple lane tags"):
                    slow_tests.lane_of(tags)

        # BEP events carrying multiple lane tags fail closed in from_bep and
        # in main(--check --enforce integration).
        bep_events = [
            json.dumps({"id": {"targetCompleted": {"label": "//a:dual_test"}},
                        "completed": {"success": True,
                                      "tag": ["heavy", "integration"]}}),
            json.dumps({"id": {"testResult": {"label": "//a:dual_test"}},
                        "testResult": {"testAttemptDurationMillis": "45000"}}),
        ]
        with self.assertRaisesRegex(ValueError, "//a:dual_test"):
            slow_tests.from_bep(bep_events)

        with tempfile.TemporaryDirectory(
                dir=os.environ.get("TEST_TMPDIR")) as root:
            bep = os.path.join(root, "events.json")
            with open(bep, "w", encoding="utf-8") as handle:
                handle.write("\n".join(bep_events) + "\n")
            with self.assertRaises(SystemExit) as raised, \
                    contextlib.redirect_stderr(io.StringIO()):
                slow_tests.main(["--check", "--bep", bep,
                                 "--enforce", "integration"])
            self.assertNotEqual(raised.exception.code, 0)

        # Conflicting duplicate entries in --lanes fail closed.
        with self.assertRaisesRegex(ValueError, "multiple lanes"):
            slow_tests.read_lanes(io.StringIO(
                "//a:dual_test heavy\n//a:dual_test integration\n"))

        # query_lanes fails closed when bazel query returns a target in more
        # than one lane.
        per_lane = {
            "heavy": "//a:heavy_and_int\n",
            "integration": "//a:heavy_and_int\n",
            "e2e": "",
            "perf": "",
        }

        def fake_run(cmd, **_kwargs):
            expr = cmd[-1]
            for lane, out in per_lane.items():
                if lane in expr:
                    return subprocess.CompletedProcess(
                        cmd, 0, stdout=out, stderr="")
            raise AssertionError(f"unexpected query: {expr}")

        with mock.patch.object(slow_tests.subprocess, "run",
                               side_effect=fake_run), \
                self.assertRaises(SystemExit) as raised:
            slow_tests.query_lanes()
        self.assertIn("//a:heavy_and_int", str(raised.exception))
        self.assertIn("heavy", str(raised.exception))
        self.assertIn("integration", str(raised.exception))

    # Exit code 3 from bazel query fails closed whenever stderr
    # reports any non-external (workspace) package failure or no external error.
    def test_lane_query_exit_3_fails_closed_on_workspace_errors(self):
        external_stderr = (
            "ERROR: /cache/_bazel/external/opencv+/BUILD.bazel:258:11: "
            "no such package '@@androidndk//': missing and referenced by "
            "'@@opencv+//:core'\n"
            'ERROR: Evaluation of query "tests(//...)" failed: '
            "errors were encountered while computing transitive closure\n"
        )

        def ok_run(cmd, **_kwargs):
            stdout = "//a:sim_test\n" if "heavy" in cmd[-1] else ""
            return subprocess.CompletedProcess(
                cmd, 3, stdout=stdout, stderr=external_stderr)

        with mock.patch.object(slow_tests.subprocess, "run",
                               side_effect=ok_run):
            self.assertEqual(slow_tests.query_lanes(),
                             {"//a:sim_test": "heavy"})

        for name, stderr in (
                ("workspace_syntax_error",
                 "ERROR: /repo/bench/arm/BUILD:1:1: syntax error\n"),
                ("workspace_package_error",
                 "ERROR: error loading package 'bench/arm': broken\n"),
                ("bzlmod_main_repo_load_error",
                 "ERROR: error loading package '@@//bench/arm': broken\n"),
                ("apparent_main_repo_talos",
                 "ERROR: error loading package '@talos//bench/arm': broken\n"),
                ("canonical_main_repo_talos",
                 "ERROR: Skipping '@@talos+//bench/arm': error loading package\n"),
                ("canonical_main_repo_underscored",
                 "ERROR: no such package '@@_main//bench/arm': missing\n"),
                ("multiline_continuation_workspace_ref",
                 "ERROR: /cache/_bazel/external/foo+/BUILD.bazel:1:1: "
                 "no such package '@@bar//': missing\n"
                 "  and referenced by '//bench/arm:node'\n"),
                ("external_path_dotdot_traversal",
                 "ERROR: /cache/_bazel/external/foo+/../../bench/arm/BUILD:1:1: "
                 "syntax error\n"),
                ("fatal_error_with_external_error",
                 external_stderr + "FATAL: bazel crashed during query\n"),
                ("mixed_external_and_workspace",
                 external_stderr +
                 "ERROR: Skipping '//bench/arm/...': error loading package\n"),
                ("empty_stderr", ""),
                ("unrecognized_error", "ERROR: no server\n")):
            with self.subTest(name=name):
                bad_proc = subprocess.CompletedProcess(
                    [], 3, stdout="//a:sim_test\n", stderr=stderr)
                with mock.patch.object(slow_tests.subprocess, "run",
                                       return_value=bad_proc), \
                        self.assertRaises(SystemExit) as raised, \
                        contextlib.redirect_stderr(io.StringIO()):
                    slow_tests.query_lanes()
                self.assertNotEqual(raised.exception.code, 0)

        # Explicit cwd and protected_repos are forwarded to exit_3_is_external_only.
        with tempfile.TemporaryDirectory(dir=os.environ.get("TEST_TMPDIR")) as ws:
            cwd_err = subprocess.CompletedProcess(
                [], 3, stdout="//a:sim_test\n",
                stderr=f"ERROR: {os.path.realpath(ws)}/external/fake/BUILD:1:1: bad\n")
            with mock.patch.object(slow_tests.subprocess, "run",
                                   return_value=cwd_err), \
                    self.assertRaises(SystemExit), \
                    contextlib.redirect_stderr(io.StringIO()):
                slow_tests.query_lanes(cwd=ws)
        prot_err = subprocess.CompletedProcess(
            [], 3, stdout="//a:sim_test\n",
            stderr="ERROR: error loading package '@@my_talos+//pkg': bad\n")
        with mock.patch.object(slow_tests.subprocess, "run",
                               return_value=prot_err), \
                self.assertRaises(SystemExit), \
                contextlib.redirect_stderr(io.StringIO()):
            slow_tests.query_lanes(protected_repos=("my_talos+",))

    def test_check_holds_untagged_tests_to_five_seconds_and_tagged_to_their_lane(self):
        results = [("//a:unit_test", 5.5), ("//a:ok_test", 4.9),
                   ("//a:sim_test (shard_1_of_2)", 29.0), ("//a:sim_test", 31.0),
                   ("//a:render_test", 100.0)]
        lanes = slow_tests.read_lanes(io.StringIO(
            "//a:sim_test integration\n//a:render_test heavy\n"))
        self.assertEqual(slow_tests.over_budget(results, lanes), [
            ("//a:sim_test", 31.0, "integration"),
            ("//a:unit_test", 5.5, "fast")])

    def test_check_fails_only_on_the_enforced_lanes(self):
        # CI enforces the lanes a hosted runner can hold; an overrun in
        # another lane is printed and does not fail the check.
        with tempfile.TemporaryDirectory(dir=os.environ.get("TEST_TMPDIR")) as root:
            write_tree(root, (
                ("lanes.txt", "//pkg:sim_test integration\n"),
                ("testlogs/pkg/sh_test/test.cache_status", cache_status(5900)),
                ("testlogs/pkg/sim_test/test.cache_status", cache_status(1000))))
            args = ["--check", "--lanes", os.path.join(root, "lanes.txt"),
                    "--testlogs", os.path.join(root, "testlogs")]
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(slow_tests.main(args), 1)
                self.assertEqual(slow_tests.main(
                    args + ["--enforce", "integration"]), 0)

    def test_check_times_an_action_to_the_millisecond(self):
        # A shell test that ran 5.9 s: Bazel's own test.xml says 5, under the
        # fast lane's 5 s, so whole seconds hid the overrun. The action's
        # test.cache_status holds its run time in milliseconds.
        with tempfile.TemporaryDirectory(dir=os.environ.get("TEST_TMPDIR")) as root:
            write_tree(root, (("pkg/sh_test/test.xml", SHELL_XML),
                              ("pkg/sh_test/test.cache_status", cache_status(5900))))
            results = slow_tests.from_testlogs(root)
        self.assertEqual(results, [("//pkg:sh_test", 5.9)])
        self.assertEqual(slow_tests.over_budget(results, {}),
                         [("//pkg:sh_test", 5.9, "fast")])

    def test_check_fails_when_it_finds_no_test_results(self):
        # A later bazel invocation can point bazel-testlogs at an empty tree
        # (another configuration's): "0 of 0 over budget" is not a pass.
        with tempfile.TemporaryDirectory(dir=os.environ.get("TEST_TMPDIR")) as root:
            lanes = os.path.join(root, "lanes.txt")
            write_tree(root, (("lanes.txt", ""), ("testlogs/pkg/BUILD", "")))
            with self.assertRaises(SystemExit) as raised, \
                    contextlib.redirect_stderr(io.StringIO()):
                slow_tests.main(["--check", "--lanes", lanes,
                                 "--testlogs", os.path.join(root, "testlogs")])
        self.assertNotEqual(raised.exception.code, 0)

    # Empty --enforce, unknown/malformed --lanes entries, NaN
    # durations, truncated cache_status, and root-package tests must fail
    # closed rather than silently passing overruns.
    def test_fail_closed_on_empty_enforce_bad_lanes_nan_and_root_package(self):
        with tempfile.TemporaryDirectory(dir=os.environ.get("TEST_TMPDIR")) as root:
            write_tree(root, (
                ("lanes.txt", "//pkg:slow_test intergration\n"),
                ("testlogs/pkg/slow_test/test.cache_status",
                 cache_status(25_000)),
                ("testlogs/root_test/test.cache_status",
                 cache_status(6_000)),
            ))
            testlogs = os.path.join(root, "testlogs")
            lanes_file = os.path.join(root, "lanes.txt")

            # Empty --enforce must be refused (usage error), not pass with 0
            # enforced lanes.
            for bad_enforce in ("", ",,,"):
                with self.subTest(enforce=bad_enforce), \
                        self.assertRaises(SystemExit) as raised, \
                        contextlib.redirect_stderr(io.StringIO()):
                    slow_tests.main(["--check", "--testlogs", testlogs,
                                     "--enforce", bad_enforce])
                self.assertNotEqual(raised.exception.code, 0)

            # A misspelled lane name in --lanes must fail closed rather than
            # silently becoming unenforced.
            with self.assertRaises((SystemExit, ValueError)):
                slow_tests.read_lanes(io.StringIO(
                    "//pkg:slow_test intergration\n"))
            with self.assertRaises(SystemExit) as raised, \
                    contextlib.redirect_stderr(io.StringIO()):
                slow_tests.main(["--check", "--lanes", lanes_file,
                                 "--testlogs", testlogs])
            self.assertNotEqual(raised.exception.code, 0)

            # Root-package test //:root_test under bazel-testlogs must not be
            # skipped.
            results = dict(slow_tests.from_testlogs(testlogs))
            self.assertIn("//:root_test", results)
            self.assertEqual(results["//:root_test"], 6.0)

        # Non-finite or negative durations must not pass budget checks.
        with self.assertRaises(ValueError):
            slow_tests.xml_seconds(
                '<testsuites time="NaN"><testsuite name="a"/></testsuites>')
        with self.assertRaises(ValueError):
            slow_tests.duration_seconds({"testAttemptDuration": "NaNs"})

        # A truncated length-delimited field in test.cache_status returns None.
        truncated = b"\x60" + varint(5900) + b"\x52\x7fshort"
        self.assertIsNone(slow_tests.cache_status_seconds(truncated))


if __name__ == "__main__":
    unittest.main()
