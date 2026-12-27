"""The rig's stepped simulator scores, repeats itself, and takes settings."""

import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

from python.runfiles import runfiles

RUN_TIMEOUT_S = 50
# shot_test.py's bound: one of the 8 preloads may miss.
MIN_POINTS = 7


def rlocation(variable):
    return runfiles.Create().Rlocation(os.environ[variable], source_repo="")


class SteppedSimTest(unittest.TestCase):

    def run_rig(self, *flags):
        """The finished process and the trace it wrote."""
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "trace.csv"
            done = subprocess.run(
                [rlocation("STEPPED_SIM"), "--config", rlocation("CONFIG"),
                 "--mode-schedule", "disabled:1,teleop:14",
                 "--duration-s", "15", "--trace-out", str(trace), *flags],
                capture_output=True, text=True, timeout=RUN_TIMEOUT_S,
                check=False)
            return done, trace.read_bytes() if trace.exists() else b""

    def points(self, *flags):
        done, trace = self.run_rig(*flags)
        self.assertEqual(done.returncode, 0, done.stderr)
        summary = re.search(r"blue_points=(\d+)", done.stdout)
        self.assertIsNotNone(summary, done.stdout)
        return int(summary.group(1)), trace

    # REQ-DEV-63
    def test_the_rig_scores_and_two_runs_are_identical(self):
        points, trace = self.points()
        self.assertGreaterEqual(points, MIN_POINTS)
        self.assertGreater(trace.count(b"\n"), 1)
        self.assertEqual(self.points(), (points, trace))

    # REQ-DEV-63: a motor gain lives in the hardware config the simulated
    # motor runs on. Without its feedforward the flywheel never spins up.
    def test_a_setting_reaches_the_simulated_motor(self):
        points, _ = self.points(
            "--set", "flywheel.motors.flywheel_motor.slot0.v=0.0",
            "--set", "flywheel.motors.flywheel_motor.slot0.p=0.0")
        self.assertEqual(points, 0)

    # REQ-DEV-63
    def test_a_bad_setting_is_refused(self):
        for setting, why in (
                ("flywheel.typo=1", "no such parameter"),
                ("flywheel.motors.flywheel_motor.slot0.v=true", "number"),
                ("flywheel.motors.flywheel_motor.slot0.v=nan", "finite"),
                ("flywheel", "SUBSYSTEM.KEY=VALUE")):
            with self.subTest(setting=setting):
                done, _ = self.run_rig("--set", setting)
                self.assertEqual(done.returncode, 1, done.stdout)
                self.assertIn(why, done.stderr)

    # REQ-DEV-63
    def test_bad_seed_and_speed_flags_are_refused(self):
        for flags, why in (
                (["--seed", "-1"], "whole number"),
                (["--seed", "9223372036855"], "out of range"),
                (["--speed", "0"], "--speed"),
                (["--speed", "-1"], "--speed"),
                (["--speed", "nan"], "--speed"),
                (["--speed", "1e-300"], "--speed")):
            with self.subTest(flags=flags):
                done, _ = self.run_rig(*flags)
                self.assertEqual(done.returncode, 1, done.stdout)
                self.assertIn(why, done.stderr)


if __name__ == "__main__":
    unittest.main()
