"""sim_gateway's command line fails closed, naming the flag it refuses.

One table of every refused flag value: no sockets, no sleeps.
"""

import os
import subprocess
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
)


class SimGatewayCliTest(unittest.TestCase):
    # REQ-DEV-05, REQ-DEV-31
    def test_refuses_each_bad_flag_naming_it(self):
        for args, flag in REFUSED:
            with self.subTest(args=args):
                proc = run(args)
                self.assertEqual(proc.returncode, 1, proc.stderr)
                self.assertEqual(proc.stdout, "")
                refusal = proc.stderr.partition("\n")[0]
                self.assertFalse(refusal.startswith("usage:"), proc.stderr)
                self.assertIn(flag, refusal)

    # REQ-DEV-05, REQ-DEV-31: "0" and "0.0" are the unbounded duration, and
    # --describe given as --config's value is a path, not describe mode.
    def test_accepts_zero_duration_and_reads_describe_as_a_value(self):
        for zero in ("0", "0.0"):
            with self.subTest(duration=zero):
                proc = run(("--describe", "--duration-s", zero))
                self.assertEqual(proc.returncode, 0, proc.stderr)
        proc = run(("--config", "--describe"))
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
        self.assertEqual(proc.stdout, "")
        self.assertIn("--describe", proc.stderr)


if __name__ == "__main__":
    unittest.main()
