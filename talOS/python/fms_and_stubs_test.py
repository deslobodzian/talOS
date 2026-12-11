"""Tests for Python DriverStation FMS getters."""

import unittest

import talos
from talos.testing import Sim, SimHardware

ROBOT_TOML = """
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.observer]
"""


class Observer:
    def __init__(self, node):
        self.ds = talos.DriverStation(node)


class DriverStationFmsTest(unittest.TestCase):
    # REQ-CONTRACT-13: Python DriverStation exposes FMS match metadata over
    # the C ABI, and SimHardware injects it cleanly.
    def test_fms_getters_round_trip_and_validate(self):
        sim = Sim.from_toml(ROBOT_TOML)
        obs = sim.add(Observer, "observer")
        hw = SimHardware(sim)
        sim.step(0.02)

        # Safe defaults before any DS packet arrives.
        ds = obs.ds
        self.assertEqual(ds.game_specific_message, "")
        self.assertEqual(ds.match_number, 0)
        self.assertEqual(ds.match_type, talos.MatchType.NONE)
        self.assertIsInstance(ds.match_type, int)
        self.assertEqual(ds.replay_number, 0)
        self.assertEqual(ds.event_name, "")
        self.assertEqual(ds.match_time_s, 0.0)

        # Inject full FMS metadata via SimHardware.
        hw.set_driver_station(
            enabled=True,
            autonomous=True,
            fms_attached=True,
            alliance=talos.Alliance.BLUE,
            station=1,
            match_time_s=14.75,
            match_type=talos.MatchType.QUALIFICATION,
            match_number=42,
            replay_number=2,
            game_specific_message="LRL",
            event_name="2026week1",
        )
        sim.step(0.02)

        self.assertTrue(ds.fms_attached)
        self.assertEqual(ds.game_specific_message, "LRL")
        self.assertEqual(ds.match_number, 42)
        self.assertEqual(ds.match_type, talos.MatchType.QUALIFICATION)
        self.assertEqual(int(ds.match_type), 2)
        self.assertEqual(ds.replay_number, 2)
        self.assertEqual(ds.event_name, "2026week1")
        self.assertAlmostEqual(ds.match_time_s, 14.75, places=5)
        self.assertAlmostEqual(ds.match_time, 14.75, places=5)

        # Oversized strings truncate cleanly to max wire length (31 bytes).
        hw.set_driver_station(
            enabled=True,
            teleop=True,
            match_type=talos.MatchType.ELIMINATION,
            game_specific_message="G" * 50,
            event_name="E" * 50,
        )
        sim.step(0.02)
        self.assertEqual(ds.match_type, talos.MatchType.ELIMINATION)
        self.assertEqual(ds.game_specific_message, "G" * 31)
        self.assertEqual(ds.event_name, "E" * 31)

        # Out-of-range match metadata fails closed via TalosError.
        with self.assertRaises(talos.TalosError):
            hw.set_driver_station(match_type=99)
        with self.assertRaises(talos.TalosError):
            hw.set_driver_station(match_number=70000)
        with self.assertRaises(talos.TalosError):
            hw.set_driver_station(replay_number=300)


if __name__ == "__main__":
    unittest.main()
