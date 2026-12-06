"""Python parity tests for talos.DynamicActions over libtalos_node."""

import unittest

from control.VelocityState import VelocityState
from control.VelocityTarget import VelocityTarget
from geometry.OdometrySample import OdometrySample
from schema_test.Level import Level
from schema_test.Mixed import Mixed
from schema_test.Mode import Mode
import talos
from talos.testing import Sim, SimHardware

ROBOT_TOML = """
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.dummy.motors.unused]
can_id = 1

[subsystems.roller]
period_us = 10000

[subsystems.mechanism]
period_us = 10000

[subsystems.planner]
period_us = 10000
"""


class RollerSubsystem:
    def __init__(self, node):
        self.target = talos.Target(node, VelocityTarget)
        self.state = node.publish(VelocityState, "state")
        self.seen = None
        self.source = ""
        self.publish_state = True
        self.velocity_rps = 0.0

    def update(self):
        self.seen = self.target.get()
        self.source = self.target.source
        if self.publish_state:
            self.state.send(
                velocity_rps=self.velocity_rps,
                requested_rps=self.velocity_rps,
                current_a=5.0,
                enabled=True,
                connected=True,
            )


class MechanismSubsystem:
    def __init__(self, node):
        self.target = talos.Target(node, Mixed)
        self.state = node.publish(Mixed, "state")
        self.seen = None
        self.publish_state = True
        self.flag = False
        self.position_m = 0.0
        self.level = Level.NONE
        self.sample_count = 0
        self.inner_mode = Mode.OFF
        self.inner_offset_m = 0.0

    def update(self):
        self.seen = self.target.get()
        if self.publish_state:
            self.state.send(
                flag=self.flag,
                position_m=self.position_m,
                level=self.level,
                sample_count=self.sample_count,
                inner_mode=self.inner_mode,
                inner_offset_m=self.inner_offset_m,
                speed_frac=0.0,
            )


class DynamicActionsPythonTest(unittest.TestCase):
    # REQ-DEV-03, REQ-CONTRACT-14, REQ-SAFE-13: talos.DynamicActions binds
    # dict and dataclass specs, shares one lane across actions on the same
    # subsystem, evaluates `until` conditions with freshness timeout, and
    # releases lanes cleanly.
    def test_end_to_end_send_until_and_release(self):
        specs = [
            # Dataclass spec with explicit DynamicCompareOp
            talos.DynamicActionSpec(
                name="spin_fast",
                subsystem="roller",
                defaults={"feedforward_v": 0.5},
                target={"velocity_rps": 60.0},
                until=talos.DynamicUntilSpec(
                    field="velocity_rps",
                    op=talos.DynamicCompareOp.AT_LEAST,
                    value=55.0,
                ),
            ),
            # Dict spec sharing the same ("roller", "auto") lane
            {
                "name": "spin_slow",
                "subsystem": "roller",
                "source": "auto",
                "defaults": {"feedforward_v": 0.25},
                "target": {"velocity_rps": 20.0},
            },
            # Dict spec targeting rich nested/enum struct with string compare op
            {
                "name": "pose_top",
                "subsystem": "mechanism",
                "defaults": {"sample_count": 0, "speed_frac": 0.0},
                "target": {
                    "flag": True,
                    "position_m": 2.5,
                    "level": "TOP",
                    "sample_count": 9,
                    "inner/mode": "HIGH",
                    "inner/offset_m": 0.75,
                    "speed_frac": 0.5,
                },
                "until": {
                    "field": "inner/mode",
                    "op": "equals",
                    "value": "HIGH",
                },
            },
        ]

        class Planner:
            def __init__(self, node):
                self.actions = talos.DynamicActions(node, specs)
                self.step_fn = None

            def update(self):
                if self.step_fn is not None:
                    self.step_fn(self.actions)

        sim = Sim.from_toml(ROBOT_TOML)
        roller = sim.add(RollerSubsystem, "roller")
        mech = sim.add(MechanismSubsystem, "mechanism")
        planner = sim.add(Planner, "planner")

        actions = planner.actions
        self.assertTrue(actions.bound)
        self.assertEqual(actions.action_count, 3)
        self.assertEqual(actions.lane_count, 2)
        self.assertEqual(actions.lane_of(0), 0)
        self.assertEqual(actions.lane_of(1), 0)
        self.assertEqual(actions.lane_of(2), 1)
        self.assertEqual(actions.find_action("spin_fast"), 0)
        self.assertEqual(actions.find_action("spin_slow"), 1)
        self.assertEqual(actions.find_action("pose_top"), 2)
        self.assertIsNone(actions.find_action("missing"))
        self.assertEqual(actions.find_lane("roller", "auto"), 0)
        self.assertEqual(actions.find_lane("mechanism"), 1)
        self.assertIsNone(actions.find_lane("roller", "teleop"))
        self.assertTrue(actions.has_until(0))
        self.assertFalse(actions.has_until(1))
        self.assertTrue(actions.has_until(2))

        hw = SimHardware(sim)
        hw.enable()
        hw.set_driver_station(enabled=True, autonomous=True)

        # Send action 0 ("spin_fast") and action 2 ("pose_top").
        planner.step_fn = lambda a: (a.send(0), a.send(2))
        sim.step(0.05)

        self.assertIsNotNone(roller.seen)
        self.assertEqual(roller.source, "auto")
        self.assertAlmostEqual(roller.seen.velocity_rps, 60.0)
        self.assertAlmostEqual(roller.seen.feedforward_v, 0.5)
        self.assertTrue(actions.until_fresh(0))
        self.assertFalse(actions.until_satisfied(0))

        self.assertIsNotNone(mech.seen)
        self.assertTrue(mech.seen.flag)
        self.assertAlmostEqual(mech.seen.position_m, 2.5)
        self.assertEqual(mech.seen.level, Level.TOP)
        self.assertEqual(mech.seen.sample_count, 9)
        self.assertEqual(mech.seen.inner_mode, Mode.HIGH)
        self.assertAlmostEqual(mech.seen.inner_offset_m, 0.75, places=5)
        self.assertTrue(actions.until_fresh(2))
        self.assertFalse(actions.until_satisfied(2))

        # Satisfy both `until` conditions.
        roller.velocity_rps = 55.0
        mech.inner_mode = Mode.HIGH
        sim.step(0.03)
        self.assertTrue(actions.until_satisfied(0))
        self.assertTrue(actions.until_satisfied(2))

        # Switch shared roller lane to action 1 ("spin_slow").
        planner.step_fn = lambda a: (a.send(1), a.send(2))
        sim.step(0.03)
        self.assertIsNotNone(roller.seen)
        self.assertAlmostEqual(roller.seen.velocity_rps, 20.0)
        self.assertAlmostEqual(roller.seen.feedforward_v, 0.25)

        # Release roller via release_action(0); mechanism stays active.
        planner.step_fn = lambda a: (a.release_action(0), a.send(2))
        sim.step(0.03)
        self.assertIsNone(roller.seen)
        self.assertIsNotNone(mech.seen)

        # Re-engage roller, then release_lane(1) clears mechanism only.
        planner.step_fn = lambda a: (a.send(0), a.release_lane(1))
        sim.step(0.03)
        self.assertIsNotNone(roller.seen)
        self.assertIsNone(mech.seen)

        # Re-engage both, then release_all() clears both.
        planner.step_fn = lambda a: (a.send(0), a.send(2))
        sim.step(0.03)
        self.assertIsNotNone(roller.seen)
        self.assertIsNotNone(mech.seen)
        planner.step_fn = lambda a: a.release_all()
        sim.step(0.03)
        self.assertIsNone(roller.seen)
        self.assertIsNone(mech.seen)

        # Stale watched topic drops until_fresh and until_satisfied to False.
        roller.publish_state = False
        sim.step(0.15)
        self.assertFalse(actions.until_fresh(0))
        self.assertFalse(actions.until_satisfied(0))

    # REQ-CONTRACT-14: empty specs leave DynamicActions unbound and safe.
    def test_empty_specs(self):
        class EmptyPlanner:
            def __init__(self, node):
                self.actions = talos.DynamicActions(node, [])

        sim = Sim.from_toml(ROBOT_TOML)
        planner = sim.add(EmptyPlanner, "planner")
        self.assertFalse(planner.actions.bound)
        self.assertEqual(planner.actions.action_count, 0)
        self.assertEqual(planner.actions.lane_count, 0)
        self.assertFalse(planner.actions.send(0))
        self.assertFalse(planner.actions.release_lane(0))
        self.assertFalse(planner.actions.release_action(0))
        planner.actions.release_all()
        self.assertFalse(planner.actions.has_until(0))
        self.assertFalse(planner.actions.until_fresh(0))
        self.assertFalse(planner.actions.until_satisfied(0))

    # REQ-CONTRACT-14, REQ-SAFE-14: Python wrapper propagates validation
    # failures cleanly (missing field, teleop-policy lane, bad until op, NaN).
    def test_validation_errors(self):
        bad_cases = [
            # Missing unassigned field
            [{
                "name": "missing_ff",
                "subsystem": "roller",
                "target": {"velocity_rps": 10.0},
            }],
            # Teleop-policy lane refused without OperatorArming (REQ-SAFE-14)
            [{
                "name": "teleop_lane",
                "subsystem": "roller",
                "source": "teleop",
                "defaults": {"feedforward_v": 0.0},
                "target": {"velocity_rps": 10.0},
            }],
            # Ordering comparator on bool refused
            [{
                "name": "bad_op",
                "subsystem": "roller",
                "defaults": {"feedforward_v": 0.0},
                "target": {"velocity_rps": 10.0},
                "until": {
                    "field": "enabled",
                    "op": talos.DynamicCompareOp.AT_LEAST,
                    "value": True,
                },
            }],
        ]
        for specs in bad_cases:
            with self.subTest(name=specs[0]["name"]):
                sim = Sim.from_toml(ROBOT_TOML)
                sim.add(RollerSubsystem, "roller")
                with self.assertRaises(talos.TalosError):
                    sim.add(lambda node, s=specs: talos.DynamicActions(node, s),
                            "planner")

        # Non-finite float refused before crossing the ABI.
        sim = Sim.from_toml(ROBOT_TOML)
        sim.add(RollerSubsystem, "roller")
        with self.assertRaises(ValueError):
            sim.add(lambda node: talos.DynamicActions(node, [{
                "name": "nan_val",
                "subsystem": "roller",
                "defaults": {"feedforward_v": 0.0},
                "target": {"velocity_rps": float("nan")},
            }]), "planner")

    # REQ-DEV-03, REQ-CONTRACT-14: DynamicActions(node, []) inside update() is
    # refused (construction-only registration).
    def test_empty_specs_refused_inside_update(self):
        class LateEmptyPlanner:
            def __init__(self, node):
                self.node = node
                self.caught = None

            def update(self):
                if self.caught is not None:
                    return
                try:
                    talos.DynamicActions(self.node, [])
                except talos.TalosError as exc:
                    self.caught = str(exc)

        sim = Sim.from_toml(ROBOT_TOML)
        planner = sim.add(LateEmptyPlanner, "planner")
        sim.step(0.02)
        self.assertIsNotNone(planner.caught)
        self.assertIn("constructor", planner.caught)

    # REQ-DEV-03, REQ-CONTRACT-14: Python DynamicActions assigns and watches
    # ulong fields with values above INT64_MAX without precision loss or
    # rejection, and refuses out-of-range uint64 values.
    def test_ulong_above_int64_max(self):
        odom_toml = ROBOT_TOML + "\n[subsystems.odometry]\nperiod_us = 10000\n"
        high_stamp = (1 << 63) + 7  # 9223372036854775815

        class OdometrySubsystem:
            def __init__(self, node):
                self.target = talos.Target(node, OdometrySample)
                self.state = node.publish(OdometrySample, "state")
                self.seen = None
                self.stamp = high_stamp - 1

            def update(self):
                self.seen = self.target.get()
                self.state.send(
                    sample_time_ns=self.stamp,
                    pose_x_m=0.0,
                    pose_y_m=0.0,
                    pose_yaw_rad=0.0,
                    velocity_vx_mps=0.0,
                    velocity_vy_mps=0.0,
                    velocity_omega_radps=0.0,
                )

        defaults = {
            "pose/x_m": 0.0,
            "pose/y_m": 0.0,
            "pose/yaw_rad": 0.0,
            "velocity/vx_mps": 0.0,
            "velocity/vy_mps": 0.0,
            "velocity/omega_radps": 0.0,
        }
        specs = [
            {
                "name": f"op_{idx}",
                "subsystem": "odometry",
                "defaults": defaults,
                "target": {"sample_time_ns": high_stamp},
                "until": {
                    "field": "sample_time_ns",
                    "op": op,
                    "value": high_stamp,
                },
            }
            for idx, op in enumerate((
                talos.DynamicCompareOp.EQUALS,
                talos.DynamicCompareOp.NOT_EQUALS,
                talos.DynamicCompareOp.AT_LEAST,
                talos.DynamicCompareOp.AT_MOST,
            ))
        ]

        class Planner:
            def __init__(self, node):
                self.actions = talos.DynamicActions(node, specs)

            def update(self):
                self.actions.send(0)

        sim = Sim.from_toml(odom_toml)
        odom = sim.add(OdometrySubsystem, "odometry")
        planner = sim.add(Planner, "planner")
        hw = SimHardware(sim)
        hw.enable()
        hw.set_driver_station(enabled=True, autonomous=True)

        sim.step(0.05)
        self.assertIsNotNone(odom.seen)
        self.assertEqual(odom.seen.sample_time_ns, high_stamp)
        self.assertTrue(planner.actions.until_fresh(0))
        self.assertFalse(planner.actions.until_satisfied(0))  # ==
        self.assertTrue(planner.actions.until_satisfied(1))   # !=
        self.assertFalse(planner.actions.until_satisfied(2))  # >=
        self.assertTrue(planner.actions.until_satisfied(3))   # <=

        odom.stamp = high_stamp
        sim.step(0.03)
        self.assertTrue(planner.actions.until_satisfied(0))   # ==
        self.assertFalse(planner.actions.until_satisfied(1))  # !=
        self.assertTrue(planner.actions.until_satisfied(2))   # >=
        self.assertTrue(planner.actions.until_satisfied(3))   # <=

        odom.stamp = high_stamp + 1
        sim.step(0.03)
        self.assertFalse(planner.actions.until_satisfied(0))  # ==
        self.assertTrue(planner.actions.until_satisfied(1))   # !=
        self.assertTrue(planner.actions.until_satisfied(2))   # >=
        self.assertFalse(planner.actions.until_satisfied(3))  # <=

        # Overflow (> UINT64_MAX) and negative values refused for ulong.
        for bad_val in (1 << 64, -1):
            with self.subTest(bad_val=bad_val):
                bad_sim = Sim.from_toml(odom_toml)
                bad_sim.add(OdometrySubsystem, "odometry")
                with self.assertRaises(talos.TalosError):
                    bad_sim.add(
                        lambda node, v=bad_val: talos.DynamicActions(node, [{
                            "name": "bad_u64",
                            "subsystem": "odometry",
                            "defaults": defaults,
                            "target": {"sample_time_ns": v},
                        }]),
                        "planner",
                    )


if __name__ == "__main__":
    unittest.main()
