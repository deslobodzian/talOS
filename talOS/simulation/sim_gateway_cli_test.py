"""sim_gateway's command line fails closed, naming the flag it refuses.

One table of every refused flag value: no sockets, no sleeps.
"""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest

from python.runfiles import runfiles


def binary():
    return runfiles.Create().Rlocation(os.environ["SIM_GATEWAY"])


def run(args):
    return subprocess.run(
        [str(binary()), *args], capture_output=True, text=True, timeout=30)


# (arguments, the flag the refusal must name). --describe makes an accepted
# command line print its description and exit 0, so a parser that accepted a
# row would fail its exit-status check, not hang. The refusal is stderr's
# first line; the usage text, which lists every flag, may follow it and
# names nothing.
REFUSED = (
    # Missing or empty values, and an unknown flag.
    (("--describe", "--config"), "--config"),
    (("--describe", "--config", ""), "--config"),
    (("--config", ""), "--config"),
    (("--describe", "--port"), "--port"),
    (("--describe", "--remote-port"), "--remote-port"),
    (("--describe", "--session-id"), "--session-id"),
    (("--describe", "--duration-s"), "--duration-s"),
    (("--describe", "--physics", "--start-pose"), "--start-pose"),
    (("--describe", "--schedule-start-file"), "--schedule-start-file"),
    (("--describe", "--sim-scene-out"), "--sim-scene-out"),
    (("--describe", "--sim-scene-out", ""), "--sim-scene-out"),
    (("--describe", "--gamepad"), "--gamepad"),
    (("--describe", "--gamepad", ""), "--gamepad"),
    (("--describe", "--gamepad", "bogus"), "--gamepad"),
    (("--describe", "--sim-ds-port"), "--sim-ds-port"),
    (("--describe", "--sim-ds-port", ""), "--sim-ds-port"),
    (("--describe", "--sim-ds-port", "65536"), "--sim-ds-port"),
    (("--describe", "--sim-ds-port", "-1"), "--sim-ds-port"),
    (("--describe", "--sim-ds-port", "abc"), "--sim-ds-port"),
    (("--describe", "--port", "25000", "--sim-ds-port", "25000"),
     "--sim-ds-port"),
    (("--describe", "--remote-port", "25001", "--sim-ds-port", "25001"),
     "--sim-ds-port"),
    (("--describe", "--sim-ds-port-file"), "--sim-ds-port-file"),
    (("--describe", "--sim-ds-port-file", ""), "--sim-ds-port-file"),
    (("--describe", "--push-schedule"), "--push-schedule"),
    (("--describe", "--push-schedule", "1:2:300"), "--push-schedule"),
    (("--describe", "--push-schedule", "2:1:300:0:0"), "--push-schedule"),
    (("--describe", "--push-schedule", "1:2:nan:0:0"), "--push-schedule"),
    (("--describe", "--push-schedule", "1:2:3001:0:0"), "--push-schedule"),
    (("--describe", "--bogus"), "--bogus"),
    (("--describe", "--schedule-start-file", ""), "--schedule-start-file"),
    # Without a config the gateway would stamp config_id 0, which every
    # mechanism refuses.
    (("--duration-s", "1"), "--config"),
    # Ports: range, sign, whitespace, overflow, and the two ports equal.
    (("--describe", "--port", "0"), "--port"),
    (("--describe", "--port", "65536"), "--port"),
    (("--describe", "--port", " 5802"), "--port"),
    (("--describe", "--port", "+5802"), "--port"),
    (("--describe", "--port", "99999999999999999999"), "--port"),
    (("--describe", "--remote-port", "0"), "--remote-port"),
    (("--describe", "--remote-port", "65536"), "--remote-port"),
    (("--describe", "--port", "25000", "--remote-port", "25000"),
     "--remote-port"),
    # Session ids: unsigned decimal only (a leading space once wrapped " -1"
    # to UINT64_MAX).
    (("--describe", "--session-id", " -1"), "--session-id"),
    (("--describe", "--session-id", "+1"), "--session-id"),
    (("--describe", "--session-id", " 42"), "--session-id"),
    # Durations: finite, nonnegative, decimal (no hex floats, no -0).
    (("--describe", "--duration-s", "-1"), "--duration-s"),
    (("--describe", "--duration-s", "-0"), "--duration-s"),
    (("--describe", "--duration-s", "-0.0"), "--duration-s"),
    (("--describe", "--duration-s", "0x1p0"), "--duration-s"),
    (("--describe", "--duration-s", "nan"), "--duration-s"),
    (("--describe", "--duration-s", "inf"), "--duration-s"),
    (("--describe", "--duration-s", "1e400"), "--duration-s"),
    # Alliance and schedules.
    (("--describe", "--alliance", "green"), "--alliance"),
    (("--describe", "--mode-schedule", "bogus"), "--mode-schedule"),
    (("--describe", "--joystick-schedule", "bogus"), "--joystick-schedule"),
    (("--describe", "--physics", "--fault-schedule", "bogus"),
     "--fault-schedule"),
    # Physics options need --physics.
    (("--describe", "--start-pose", "2,2,0"), "--physics"),
    (("--describe", "--wheel-radius-error", "0.1"), "--physics"),
    (("--describe", "--wheel-slip-gain", "0.2"), "--physics"),
    (("--describe", "--gyro-drift-radps", "0.01"), "--physics"),
    (("--describe", "--friction-scale", "0.8"), "--physics"),
    (("--describe", "--mass-scale", "1.1"), "--physics"),
    (("--describe", "--cg-offset-m", "0.01,0.02,0.03"), "--physics"),
    (("--describe", "--wheel-radius-scale", "1.02"), "--physics"),
    (("--describe", "--battery-voltage-offset-v", "-0.5"), "--physics"),
    (("--describe", "--battery-resistance-scale", "1.2"), "--physics"),
    # Physics option values.
    (("--describe", "--physics", "--start-pose", "1,2"), "--start-pose"),
    (("--describe", "--physics", "--start-pose", "1,2,3,4"), "--start-pose"),
    (("--describe", "--physics", "--start-pose", "nan,2,0"), "--start-pose"),
    (("--describe", "--physics", "--start-pose", "1,inf,0"), "--start-pose"),
    (("--describe", "--physics", "--start-pose", "1,2,-inf"), "--start-pose"),
    (("--describe", "--physics", "--start-pose", "0x1p0,2,0"),
     "--start-pose"),
    (("--describe", "--physics", "--wheel-radius-error", "-0.5"),
     "--wheel-radius-error"),
    (("--describe", "--physics", "--wheel-radius-error", "0.5"),
     "--wheel-radius-error"),
    (("--describe", "--physics", "--wheel-radius-error", "nan"),
     "--wheel-radius-error"),
    (("--describe", "--physics", "--wheel-radius-error", "0x1p-3"),
     "--wheel-radius-error"),
    (("--describe", "--physics", "--wheel-slip-gain", "-0.01"),
     "--wheel-slip-gain"),
    (("--describe", "--physics", "--wheel-slip-gain", "inf"),
     "--wheel-slip-gain"),
    (("--describe", "--physics", "--wheel-slip-gain", "0x1p0"),
     "--wheel-slip-gain"),
    (("--describe", "--physics", "--gyro-drift-radps", "nan"),
     "--gyro-drift-radps"),
    (("--describe", "--physics", "--gyro-drift-radps", "1e400"),
     "--gyro-drift-radps"),
    (("--describe", "--physics", "--gyro-drift-radps", "0x1p0"),
     "--gyro-drift-radps"),
    (("--describe", "--physics", "--gyro-drift-radps", "not_a_number"),
     "--gyro-drift-radps"),
    # Perturbation flags fail closed on missing/invalid bounds.
    (("--describe", "--physics", "--friction-scale"), "--friction-scale"),
    (("--describe", "--physics", "--friction-scale", "0"), "--friction-scale"),
    (("--describe", "--physics", "--friction-scale", "-0.5"),
     "--friction-scale"),
    (("--describe", "--physics", "--friction-scale", "nan"),
     "--friction-scale"),
    (("--describe", "--physics", "--friction-scale", "inf"),
     "--friction-scale"),
    (("--describe", "--physics", "--friction-scale", "0x1p0"),
     "--friction-scale"),
    (("--describe", "--physics", "--mass-scale"), "--mass-scale"),
    (("--describe", "--physics", "--mass-scale", "0"), "--mass-scale"),
    (("--describe", "--physics", "--mass-scale", "-1"), "--mass-scale"),
    (("--describe", "--physics", "--mass-scale", "nan"), "--mass-scale"),
    (("--describe", "--physics", "--cg-offset-m"), "--cg-offset-m"),
    (("--describe", "--physics", "--cg-offset-m", "0.1,0.2"), "--cg-offset-m"),
    (("--describe", "--physics", "--cg-offset-m", "0.1,0.2,0.3,0.4"),
     "--cg-offset-m"),
    (("--describe", "--physics", "--cg-offset-m", "nan,0,0"), "--cg-offset-m"),
    (("--describe", "--physics", "--cg-offset-m", "0,inf,0"), "--cg-offset-m"),
    (("--describe", "--physics", "--cg-offset-m", "0,0,0x1p0"),
     "--cg-offset-m"),
    (("--describe", "--physics", "--wheel-radius-scale"),
     "--wheel-radius-scale"),
    (("--describe", "--physics", "--wheel-radius-scale", "0"),
     "--wheel-radius-scale"),
    (("--describe", "--physics", "--wheel-radius-scale", "-0.1"),
     "--wheel-radius-scale"),
    (("--describe", "--physics", "--wheel-radius-scale", "inf"),
     "--wheel-radius-scale"),
    (("--describe", "--physics", "--battery-voltage-offset-v"),
     "--battery-voltage-offset-v"),
    (("--describe", "--physics", "--battery-voltage-offset-v", "nan"),
     "--battery-voltage-offset-v"),
    (("--describe", "--physics", "--battery-voltage-offset-v", "inf"),
     "--battery-voltage-offset-v"),
    (("--describe", "--physics", "--battery-voltage-offset-v", "0x1p0"),
     "--battery-voltage-offset-v"),
    (("--describe", "--physics", "--battery-resistance-scale"),
     "--battery-resistance-scale"),
    (("--describe", "--physics", "--battery-resistance-scale", "0"),
     "--battery-resistance-scale"),
    (("--describe", "--physics", "--battery-resistance-scale", "-1"),
     "--battery-resistance-scale"),
    (("--describe", "--physics", "--battery-resistance-scale", "nan"),
     "--battery-resistance-scale"),
)


class SimGatewayCliTest(unittest.TestCase):
    # REQ-DEV-05, REQ-DEV-31, REQ-DEV-53, REQ-DEV-56
    def test_refuses_each_bad_flag_naming_it(self):
        for args, flag in REFUSED:
            with self.subTest(args=args):
                proc = run(args)
                self.assertEqual(proc.returncode, 1, proc.stderr)
                self.assertEqual(proc.stdout, "")
                refusal = proc.stderr.partition("\n")[0]
                self.assertFalse(refusal.startswith("usage:"), proc.stderr)
                self.assertIn(flag, refusal)

    # REQ-DEV-05, REQ-DEV-31, REQ-DEV-53, REQ-DEV-56: "0" and "0.0" are the
    # unbounded duration, --describe given as --config's value is a path, and
    # valid perturbation flags and --sim-scene-out are accepted.
    def test_accepts_zero_duration_and_reads_describe_as_a_value(self):
        for zero in ("0", "0.0"):
            with self.subTest(duration=zero):
                proc = run(("--describe", "--duration-s", zero))
                self.assertEqual(proc.returncode, 0, proc.stderr)
        proc = run((
            "--describe", "--physics",
            "--friction-scale", "0.85",
            "--mass-scale", "1.1",
            "--cg-offset-m", "0.01,-0.02,0.03",
            "--wheel-radius-scale", "0.98",
            "--battery-voltage-offset-v", "-0.75",
            "--battery-resistance-scale", "1.25",
            "--sim-scene-out", "/tmp/sim_scene.json",
        ))
        self.assertEqual(proc.returncode, 0, proc.stderr)
        proc = run(("--describe", "--sim-scene-out", "/tmp/sim_scene.json"))
        self.assertEqual(proc.returncode, 0, proc.stderr)
        proc = run((
            "--describe",
            "--gamepad", "none",
            "--sim-ds-port", "0",
            "--sim-ds-port-file", "/tmp/sim_ds_port",
        ))
        self.assertEqual(proc.returncode, 0, proc.stderr)
        proc = run(("--describe", "--gamepad", "auto"))
        self.assertEqual(proc.returncode, 0, proc.stderr)
        proc = run(("--describe", "--gamepad", "/dev/input/js0"))
        self.assertEqual(proc.returncode, 0, proc.stderr)
        proc = run(("--config", "--describe"))
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
        self.assertEqual(proc.stdout, "")
        self.assertIn("--describe", proc.stderr)

    # REQ-DEV-53: Analytic --physics (without --describe) fails closed on
    # unmodeled XY CG offsets or scale/Z-offset flags with no modeled target.
    def test_analytic_physics_rejects_unmodeled_perturbations_fail_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            plain_cfg = Path(tmp) / "plain.toml"
            plain_cfg.write_text(
                '[robot]\nname = "plain"\nperiod_us = 5000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.test.motors.drive]\ncan_id = 1\n',
                encoding="utf-8",
            )
            chassis_no_traction = Path(tmp) / "chassis_no_traction.toml"
            chassis_no_traction.write_text(
                '[robot]\nname = "chassis"\nperiod_us = 5000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.test.motors.drive]\ncan_id = 1\n'
                '[simulation.chassis]\nmass_kg = 50.0\ncg_height_m = 0.2\n',
                encoding="utf-8",
            )
            cases = (
                (("--physics", "--config", str(plain_cfg),
                  "--cg-offset-m", "0.01,0,0"), "--cg-offset-m"),
                (("--physics", "--config", str(plain_cfg),
                  "--cg-offset-m", "0,-0.01,0"), "--cg-offset-m"),
                # The analytic plant has no body to push.
                (("--physics", "--config", str(plain_cfg),
                  "--push-schedule", "1:2:300:0:0"), "--push-schedule"),
                (("--physics", "--config", str(plain_cfg),
                  "--mass-scale", "1.2"), "--mass-scale"),
                (("--physics", "--config", str(plain_cfg),
                  "--friction-scale", "0.8"), "--friction-scale"),
                (("--physics", "--config", str(plain_cfg),
                  "--cg-offset-m", "0,0,0.05"), "--cg-offset-m"),
                (("--physics", "--config", str(chassis_no_traction),
                  "--friction-scale", "0.8"), "--friction-scale"),
                (("--physics", "--config", str(chassis_no_traction),
                  "--cg-offset-m", "0,0,-0.5"), "--cg-offset-m"),
            )
            for args, flag in cases:
                with self.subTest(args=args):
                    proc = run(args)
                    self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
                    self.assertIn(flag, proc.stderr)


if __name__ == "__main__":
    unittest.main()
