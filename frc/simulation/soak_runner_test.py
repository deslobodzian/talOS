"""Hermetic unit tests for frc/simulation/soak_runner.py (REQ-DEV-05)."""

from pathlib import Path
import tempfile
import unittest

from frc.simulation import soak_runner


# REQ-DEV-05
class SoakRunnerHelpersTest(unittest.TestCase):

    def test_joystick_schedule_cycles_and_ends_centered(self):
        schedule = soak_runner.joystick_schedule(
            6.0, cycle_s=3.0, center_s=0.5, lead_s=2.0
        )
        parts = schedule.split("|")
        self.assertEqual(parts[0], "0:axes=0,0,0;buttons=0;pov=-1")
        self.assertEqual(parts[1], "2.000:axes=0,0,0;buttons=0;pov=-1")
        self.assertEqual(parts[2], "2.500:axes=0,-0.6,0;buttons=5;pov=-1")
        self.assertEqual(parts[3], "5.000:axes=0,0,0;buttons=0;pov=-1")
        self.assertEqual(parts[4], "5.500:axes=0,-0.6,0;buttons=5;pov=-1")
        self.assertEqual(parts[5], "8.000:axes=0,0,0;buttons=0;pov=-1")

    def test_build_fault_order_is_seeded_and_validates_actions(self):
        faults = (("kill", "drivetrain"), ("stop", "driver"), ("kill", "arm"))
        first = soak_runner.build_fault_order(faults, cycles=7, seed=42)
        second = soak_runner.build_fault_order(faults, cycles=7, seed=42)
        self.assertEqual(first, second)
        self.assertEqual(len(first), 7)
        # First two full batches contain every declared fault once.
        self.assertEqual(sorted(first[:3]), sorted(faults))
        self.assertEqual(sorted(first[3:6]), sorted(faults))

        with self.assertRaises(ValueError):
            soak_runner.build_fault_order((), cycles=3, seed=0)
        with self.assertRaises(ValueError):
            soak_runner.build_fault_order((("term", "driver"),), cycles=1, seed=0)

    def test_compute_owner_timeouts_supports_include_and_inline_subsystems(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            subs = root / "subsystems"
            subs.mkdir()
            (subs / "drivetrain.toml").write_text(
                "[subsystem]\nperiod_us = 10000\n", encoding="utf-8"
            )
            (subs / "intake.toml").write_text(
                "[subsystem]\nperiod_us = 40000\n", encoding="utf-8"
            )
            (root / "robot.toml").write_text(
                "[robot]\nperiod_us = 20000\ncommand_timeout_us = 100000\n"
                '[[subsystems]]\nname = "drivetrain"\npath = "subsystems/drivetrain.toml"\n'
                '[[subsystems]]\nname = "intake"\npath = "subsystems/intake.toml"\n',
                encoding="utf-8",
            )
            overlay = root / "robot_sim.toml"
            overlay.write_text('include = "robot.toml"\n', encoding="utf-8")

            timeouts = soak_runner.compute_owner_timeouts(
                overlay, ("drivetrain", "intake")
            )
            # drivetrain: max(2*10, 50) = 50 ms; intake: max(2*40, 50) = 80 ms.
            self.assertAlmostEqual(timeouts["drivetrain"], 50.0)
            self.assertAlmostEqual(timeouts["intake"], 80.0)

            inline = root / "inline.toml"
            inline.write_text(
                "[robot]\nperiod_us = 20000\ncommand_timeout_us = 100000\n"
                "[subsystems.arm]\nperiod_us = 60000\n",
                encoding="utf-8",
            )
            inline_timeouts = soak_runner.compute_owner_timeouts(inline, ("arm",))
            # arm: min(max(120, 50), 100) = 100 ms.
            self.assertAlmostEqual(inline_timeouts["arm"], 100.0)


if __name__ == "__main__":
    unittest.main()
