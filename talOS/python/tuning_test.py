"""Tests for Python talos.TunableFloat disabled-only tuning (REQ-SAFE-49)."""

import unittest

import talos
from talos.testing import Sim, SimHardware
from tuning.ParamTuningCommand import ParamTuningCommand

ROBOT_TOML = """
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.shooter]
shoot_rps = 50.0

[subsystems.shooter.motors.flywheel]
can_id = 1
"""


def _fnv1a_64(subsystem: str, key: str) -> int:
    h = 0xCBF29CE484222325
    for byte in f"{subsystem}.{key}".encode("utf-8"):
        h ^= byte
        h = (h * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h


class Shooter:
    def __init__(self, node):
        self.shoot_rps = talos.TunableFloat(node, "shoot_rps", 0.0, 120.0)
        self.idle_rps = talos.TunableFloat(
            node, "idle_rps", 0.0, 50.0, default=15.0)
        self.last = 0.0

    def update(self):
        self.last = self.shoot_rps.value


class TunableFloatTest(unittest.TestCase):
    # REQ-SAFE-49, REQ-CONTRACT-13: Python TunableFloat mirrors C++
    # TunableDouble disabled-only semantics and validation.
    def test_disabled_updates_enabled_refusal_and_reset(self):
        sim = Sim.from_toml(ROBOT_TOML)
        shooter = sim.add(Shooter, "shooter")
        hw = SimHardware(sim)
        hw.enable(False)
        sim.step(0.03)

        self.assertEqual(shooter.shoot_rps.value, 50.0)
        self.assertEqual(shooter.shoot_rps.saved_value, 50.0)
        self.assertEqual(shooter.shoot_rps.min_value, 0.0)
        self.assertEqual(shooter.shoot_rps.max_value, 120.0)
        self.assertFalse(shooter.shoot_rps.modified)
        self.assertEqual(shooter.idle_rps.value, 15.0)

        key_hash = _fnv1a_64("shooter", "shoot_rps")
        sim.publish(ParamTuningCommand, "/talos/command/param",
                    request_id=1, key_id=key_hash, value_ratio=77.5,
                    reset_to_saved=False)
        sim.step(0.02)
        self.assertEqual(shooter.shoot_rps.value, 77.5)
        self.assertEqual(shooter.last, 77.5)
        self.assertTrue(shooter.shoot_rps.modified)

        # Refused while enabled.
        hw.enable(True)
        sim.step(0.02)
        sim.publish(ParamTuningCommand, "/talos/command/param",
                    request_id=2, key_id=key_hash, value_ratio=90.0,
                    reset_to_saved=False)
        sim.step(0.02)
        self.assertEqual(shooter.shoot_rps.value, 77.5)

        # Disabled reset_to_saved restores saved value.
        hw.enable(False)
        sim.step(0.02)
        sim.publish(ParamTuningCommand, "/talos/command/param",
                    request_id=3, key_id=key_hash, value_ratio=0.0,
                    reset_to_saved=True)
        sim.step(0.02)
        self.assertEqual(shooter.shoot_rps.value, 50.0)
        self.assertFalse(shooter.shoot_rps.modified)

    def test_validation_rejects_bool_and_bad_bounds(self):
        class BoolBound:
            def __init__(self, node):
                talos.TunableFloat(node, "shoot_rps", True, 100.0)

        class BadBounds:
            def __init__(self, node):
                talos.TunableFloat(node, "shoot_rps", 100.0, 10.0)

        sim = Sim.from_toml(ROBOT_TOML)
        with self.assertRaises(TypeError):
            sim.add(BoolBound, "shooter")
        sim2 = Sim.from_toml(ROBOT_TOML)
        with self.assertRaises(talos.TalosError):
            sim2.add(BadBounds, "shooter")


if __name__ == "__main__":
    unittest.main()
