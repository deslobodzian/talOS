"""Tests for tools/sanitizer_lane.sh with a stub `bazel`, so nothing builds.

REQ-DEV-25: CI's asan and tsan jobs and `tools/prepush.sh --full` run this
script, so a lane that ran uninstrumented, ran nothing or reported a failed
run as passed would turn both gates off. Each lane must run the whole suite
under its config, from the workspace whatever the working directory, leave
the config's own --test_tag_filters (talos.bazelrc: `-no_asan`, `-no_tsan`)
in force by passing none, append the caller's flags, and exit as bazel did.
"""

import os
import shutil
import subprocess
import tempfile
import unittest

from python.runfiles import runfiles


class SanitizerLaneTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = os.path.realpath(tmp.name)
        # The script runs from the directory above its own.
        self.workspace = os.path.join(root, "workspace")
        os.makedirs(os.path.join(self.workspace, "tools"))
        shutil.copy(runfiles.Create().Rlocation("_main/tools/sanitizer_lane.sh"),
                    os.path.join(self.workspace, "tools"))
        self.log = os.path.join(root, "bazel_calls")
        bin_dir = os.path.join(root, "bin")
        os.makedirs(bin_dir)
        # Records its working directory and each argument on its own line;
        # STUB_EXIT is its exit status.
        stub = os.path.join(bin_dir, "bazel")
        with open(stub, "w", encoding="utf-8") as f:
            f.write('#!/bin/sh\n{ pwd; for a in "$@"; do echo "$a"; done; }'
                    ' > "$STUB_LOG"\nexit "${STUB_EXIT:-0}"\n')
        os.chmod(stub, 0o755)
        self.elsewhere = os.path.join(root, "elsewhere")
        os.makedirs(self.elsewhere)
        self.env = dict(os.environ, STUB_LOG=self.log,
                        PATH=bin_dir + os.pathsep + os.environ["PATH"])

    def lane(self, *args, **env):
        proc = subprocess.run(
            ["bash", os.path.join(self.workspace, "tools", "sanitizer_lane.sh"),
             *args],
            cwd=self.elsewhere, env=dict(self.env, **env),
            capture_output=True, text=True, timeout=30)
        call = None
        if os.path.exists(self.log):
            with open(self.log, encoding="utf-8") as f:
                call = f.read().splitlines()
            os.remove(self.log)
        return proc.returncode, call, proc.stdout + proc.stderr

    # REQ-DEV-25: the lane's config, the whole suite, no tag filter of its
    # own (the config's applies) and the caller's flags last, where bazel
    # lets them override; the order of the script's own flags is free.
    def test_each_lane_runs_the_suite_under_its_config(self):
        caller = ["--nocache_test_results", "--config=gcp"]
        for lane in ("asan", "tsan"):
            with self.subTest(lane=lane):
                code, call, out = self.lane(lane, *caller)
                self.assertEqual(code, 0, out)
                self.assertEqual(call[:2], [self.workspace, "test"], out)
                self.assertEqual(call[-len(caller):], caller, out)
                own = call[2:-len(caller)]
                self.assertCountEqual(
                    own, [f"--config={lane}", "--test_output=errors", "//..."],
                    out)

    # REQ-DEV-25: a failed instrumented run fails CI's job and prepush.
    def test_bazels_failure_is_the_lanes(self):
        for status in (1, 3):
            with self.subTest(status=status):
                code, call, out = self.lane("tsan", STUB_EXIT=str(status))
                self.assertEqual(code, status, out)
                self.assertIsNotNone(call, out)

    # REQ-DEV-25: a lane name CI or prepush misspells runs nothing and fails.
    def test_an_unknown_lane_is_a_usage_error(self):
        for args in ([], ["msan"], ["ASAN"], ["--config=asan"]):
            with self.subTest(args=args):
                code, call, out = self.lane(*args)
                self.assertEqual(code, 2, out)
                self.assertIn("usage:", out)
                self.assertIsNone(call, out)


if __name__ == "__main__":
    unittest.main()
