"""Safety, lifetime, and C-ABI parity regression tests for talos Python bindings.

Covers:
- RULES.md 2 / REQ-SAFE-27: talos_publisher_send refuses /hw/request/<node>
- UAF prevention: failed Sim.add() and talos.run() invalidate Node._native
- Subscription.fresh & HardwareLink.fresh: timedelta, NaN, negative, inf, huge
- Sentinel-returning ABI getters propagate C errors via _abi.value()
- DriverStation set_driver_station rejects out-of-range alliance/station/pov
- TargetLane rejects non-OperatorArming; publish_bytes rejects > 0xFFFFFFFF;
  HardwareLink.enabled parity; mechanisms.py getters raise after Sim.remove()
"""

import ctypes
from datetime import timedelta
import gc
import io
import math
import os
import struct
import tempfile
import unittest
from unittest import mock

from control.PositionTarget import PositionTarget
from control.VelocityTarget import VelocityTarget
from demo.Goal import Goal
import talos
from talos import _abi, testing
from talos._messages import message_type
from talos.mechanisms import (PositionMechanism, RollerWithSensor,
                              VelocityMechanism)
from talos.testing import Sim, SimHardware, Stick

ROBOT_TOML = """
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.planner]
height_rot = 1.0

[subsystems.roller.motors.wheel]
can_id = 1
[subsystems.roller.targets]
teleop = ["teleop"]

[subsystems.arm.motors.arm]
can_id = 2
feedback = "RemoteCANcoder"
feedback_sensor = "arm_cc"
position_frame = "absolute"
[subsystems.arm.sensors.arm_cc]
type = "CANcoder"
can_id = 3
[subsystems.arm.arm]
tolerance_rot = 0.01
gravity_v = 0.5
units_per_rot = 360.0

[subsystems.shooter.motors.flywheel]
can_id = 4
max_velocity_rps = 80.0
[subsystems.shooter.flywheel]
at_speed_entry_tick_count = 3

[subsystems.intake.motors.intake_motor]
can_id = 5
[subsystems.intake.digital_inputs.beam]
dio = 0
[subsystems.intake.intake_motor]
sensor = "beam"
intake_v = 6.0
hold_v = 1.0
eject_v = -6.0
eject_us = 100000
"""


class SafetyParityTest(unittest.TestCase):
    # REQ-SAFE-27: Python/C-ABI cannot bypass the devices flush by calling
    # talos_publisher_send on the devices layer's /hw/request/<node> slot:
    # the send fails and the slot is as it was. The slot is read inside the
    # same update(), since the flush after it publishes the node's own
    # request over anything the send could have left.
    def test_publisher_send_refuses_hardware_request_slot(self):
        sim = Sim.from_toml(ROBOT_TOML)
        _hw = SimHardware(sim)  # its States let the flush send
        results = []
        # sizeof(talos::hardware::Packet) == 1436.
        packet_bytes = 1436

        def latest_request():
            buffer = ctypes.create_string_buffer(packet_bytes)
            found = _abi.lib.talos_sim_latest_raw(
                sim._handle, b"/hw/request/roller", buffer, packet_bytes)
            return found, buffer.raw

        class Forged:
            def __init__(self, node):
                self.node = node
                self.updates = 0
                # First output device registers /hw/request/roller at slot 0.
                self.wheel = talos.Motor(node, "wheel")

            def update(self):
                self.updates += 1
                # The second update, so the slot holds the first's flush.
                if self.updates != 2:
                    return
                before = latest_request()
                payload = b"\xa5" * packet_bytes
                status = _abi.lib.talos_publisher_send(
                    self.node._handle, 0, payload, len(payload))
                err = _abi.lib.talos_last_error().decode()
                results.append((status, err, before, latest_request()))

        sim.add(Forged, "roller")
        sim.step(0.03)
        self.assertEqual(len(results), 1)
        status, err, before, after = results[0]
        self.assertEqual(status, _abi.ERR)
        self.assertIn("hardware request", err)
        self.assertEqual(before[0], 1, "no flush before the attempt")
        self.assertEqual(after, before,
                         "the refused send changed /hw/request/roller")

    # REQ-SAFE-14, REQ-SAFE-09: Python/C-ABI cannot forge an active
    # TargetEnvelope by calling talos_publisher_send on a TargetLane slot
    # while OperatorArming is disarmed.
    def test_publisher_send_refuses_target_lane_slot(self):
        sim = Sim.from_toml(ROBOT_TOML)
        hw = SimHardware(sim)
        results = []
        goal_type = message_type(Goal)

        class Consumer:
            def __init__(self, node):
                self.target = talos.Target(node, Goal)
                self.received = []

            def update(self):
                t = self.target.get()
                if t is not None:
                    self.received.append(t)

        class ForgedLane:
            def __init__(self, node):
                self.node = node
                self.ds = talos.DriverStation(node)
                self.arming = talos.OperatorArming(node)
                # First publisher on this node -> slot 0.
                self.lane = talos.TargetLane(
                    node, Goal, "roller", "teleop", arming=self.arming)

            def update(self):
                gen = sim.driver_station_generation
                if gen == 0 or results:
                    return
                header = struct.pack("<QB7x", gen, 1)
                body = goal_type.encode(
                    {"height_rot": 2.0, "enabled": True, "tick_count": 7})
                payload = header + body
                status = _abi.lib.talos_publisher_send(
                    self.node._handle, 0, payload, len(payload))
                err = _abi.lib.talos_last_error().decode()
                results.append((status, err))

        consumer = sim.add(Consumer, "roller")
        sim.add(ForgedLane, "driver")
        hw.enable(True)
        hw.set_driver_station(enabled=True, teleop=True)
        sim.step(0.04)

        self.assertEqual(len(results), 1)
        self.assertEqual(results[0][0], _abi.ERR)
        self.assertIn("target lane", results[0][1])
        self.assertEqual(consumer.received, [])

    # REQ-CONTRACT-14: a failed Sim.add() invalidates the Python Node handle
    # and wrappers built before the failure so surviving references raise
    # TalosError instead of reaching freed C++ memory (UAF).
    def test_failed_sim_add_invalidates_node_and_wrappers(self):
        sim = Sim.from_toml(ROBOT_TOML)
        stashed = []

        class FailingInit:
            def __init__(self, node):
                sub = node.subscribe(Goal, "/planner/goal")
                stashed.append((node, sub))
                raise ValueError("init boom")

        with self.assertRaisesRegex(ValueError, "init boom"):
            sim.add(FailingInit, "planner")

        node, sub = stashed[0]
        self.assertIsNone(node._native)
        self.assertEqual(node._callbacks, [])
        self.assertIsNone(node._owner)
        with self.assertRaises(talos.TalosError):
            _ = node.name
        with self.assertRaises(talos.TalosError):
            _ = sub.has_value

    def test_failed_set_update_invalidates_node(self):
        sim = Sim.from_toml(ROBOT_TOML)
        stashed = []

        class BadUpdateAttr:
            def __init__(self, node):
                stashed.append(node)

            @property
            def update(self):
                raise RuntimeError("update attr boom")

        with self.assertRaisesRegex(RuntimeError, "update attr boom"):
            sim.add(BadUpdateAttr, "planner")

        node = stashed[0]
        self.assertIsNone(node._native)
        self.assertIsNone(node._owner)
        with self.assertRaises(talos.TalosError):
            _ = node.name

    # REQ-CONTRACT-14: talos.run() invalidates Node._native on normal return
    # and when a factory exception propagates, preventing post-run UAF.
    def test_run_invalidates_node_after_return_and_exception(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg = os.path.join(tmp, "robot.toml")
            with open(cfg, "w", encoding="utf-8") as handle:
                handle.write(ROBOT_TOML)

            stashed_ok = []

            class OkNode:
                def __init__(self, node):
                    stashed_ok.append(node)

                def update(self):
                    pass

            with mock.patch("sys.stdout", new_callable=io.StringIO):
                code = talos.run(
                    OkNode, "planner", "//talOS/python:probe",
                    argv=["probe", "--describe", "--config", cfg])
            self.assertEqual(code, 0)
            self.assertEqual(len(stashed_ok), 1)
            self.assertIsNone(stashed_ok[0]._native)
            self.assertEqual(stashed_ok[0]._callbacks, [])
            with self.assertRaises(talos.TalosError):
                _ = stashed_ok[0].name

            stashed_err = []

            class ErrNode:
                def __init__(self, node):
                    stashed_err.append(node)
                    raise ValueError("run init boom")

            with self.assertRaisesRegex(ValueError, "run init boom"):
                talos.run(
                    ErrNode, "planner", "//talOS/python:probe",
                    argv=["probe", "--describe", "--config", cfg])
            self.assertEqual(len(stashed_err), 1)
            self.assertIsNone(stashed_err[0]._native)
            with self.assertRaises(talos.TalosError):
                _ = stashed_err[0].name

    # REQ-CONTRACT-14: Subscription.fresh and HardwareLink.fresh accept
    # timedelta, return False for NaN and negative bounds (after handle/index
    # checks), and clamp +inf / huge bounds to INT64_MAX instead of wrapping
    # negative to command_timeout_us.
    def test_fresh_handles_timedelta_nan_inf_and_huge_bounds(self):
        sim = Sim.from_toml(ROBOT_TOML)
        hw = SimHardware(sim)

        class Watcher:
            def __init__(self, node):
                self.node = node
                self.sub = node.subscribe(Goal, "/planner/goal")
                self.link = talos.HardwareLink(node)

        w = sim.add(Watcher, "planner")
        sim.publish(Goal, "/planner/goal", height_rot=1.0, enabled=True,
                    tick_count=1)
        sim.step(0.01)
        # Age both the topic message and hardware state past command_timeout_us
        # (100 ms): lose hardware states so HardwareLink is also stale (> 100 ms).
        hw.lose_states(20)
        sim.step(0.15)

        for fresh_fn in (w.sub.fresh, w.link.fresh):
            with self.subTest(fn=fresh_fn.__qualname__):
                self.assertFalse(fresh_fn())  # past 100 ms command_timeout_us
                self.assertTrue(fresh_fn(timedelta(seconds=1.0)))
                self.assertFalse(fresh_fn(timedelta(milliseconds=50)))
                self.assertFalse(fresh_fn(timedelta(seconds=-1)))
                self.assertTrue(fresh_fn(timedelta.max))
                self.assertFalse(fresh_fn(math.nan))
                self.assertFalse(fresh_fn(-1.0))
                self.assertFalse(fresh_fn(-math.inf))
                self.assertTrue(fresh_fn(math.inf))
                self.assertTrue(fresh_fn(1e15))
                self.assertTrue(fresh_fn(1 << 100))

        # Handle check must run even for negative / NaN max_age.
        sim.remove("planner")
        for fresh_fn in (w.sub.fresh, w.link.fresh):
            with self.subTest(removed_fn=fresh_fn.__qualname__):
                with self.assertRaises(talos.TalosError):
                    fresh_fn(-1.0)
                with self.assertRaises(talos.TalosError):
                    fresh_fn(math.nan)

    # REQ-CONTRACT-14: on a message well inside command_timeout_us
    # (fresh by default), every bound C++ fresh(Duration) cannot pass (zero
    # or negative: age < bound never holds) is False in Python too, never
    # the C ABI's "negative means command_timeout_us" sentinel; positive
    # bounds of each accepted type compare against the age.
    def test_fresh_zero_and_negative_bounds_are_never_fresh(self):
        sim = Sim.from_toml(ROBOT_TOML)
        hw = SimHardware(sim)  # publishes /hw/state while referenced

        class Watcher:
            def __init__(self, node):
                self.sub = node.subscribe(Goal, "/planner/goal")
                self.link = talos.HardwareLink(node)

        w = sim.add(Watcher, "planner")
        sim.step(0.01)
        sim.publish(Goal, "/planner/goal", height_rot=1.0, enabled=True,
                    tick_count=1)
        sim.step(0.005)

        for fresh_fn, age in ((w.sub.fresh, w.sub.age),
                              (w.link.fresh, w.link.age)):
            with self.subTest(fn=fresh_fn.__qualname__):
                self.assertLess(age, 0.05)
                self.assertTrue(fresh_fn())
                self.assertTrue(fresh_fn(None))
                for never in (-1, -(10**30), 0, -1.0, 0.0, -0.0,
                              timedelta(0), timedelta(microseconds=-1)):
                    with self.subTest(max_age=never):
                        self.assertFalse(fresh_fn(never))
                # int seconds, fractional float seconds (not truncated to
                # 0), timedelta and a bound past int64 nanoseconds (clamped,
                # not wrapped negative) are compared against the age.
                for fresh_bound in (1, 0.05, timedelta(milliseconds=50),
                                    1 << 100):
                    with self.subTest(max_age=fresh_bound):
                        self.assertTrue(fresh_fn(fresh_bound))
                self.assertFalse(fresh_fn(age / 2))

    # REQ-CONTRACT-14: sentinel-returning ABI getters check talos_last_error()
    # via _abi.value() so C errors raise TalosError instead of returning
    # sentinels, while valid sentinel results (None session_dir, 0 clock/tick)
    # still succeed.
    def test_sentinel_getters_surface_c_errors(self):
        sim = Sim.from_toml(ROBOT_TOML)

        class Probe:
            def __init__(self, node):
                self.node = node
                self.sub = node.subscribe(Goal, "/planner/goal")

        probe = sim.add(Probe, "planner")
        node = probe.node
        # Valid sentinel values must not raise.
        self.assertIsNone(node.session_dir)
        self.assertEqual(node.now_ns, 0)
        self.assertEqual(node.now, 0.0)
        self.assertEqual(node.tick, 0)
        self.assertEqual(sim.now_ns, 0)
        self.assertEqual(sim.now, 0.0)
        self.assertEqual(sim.driver_station_generation, 0)

        # Pass a real NULL pointer (c_void_p(0), which is not None) to trigger
        # C's AsNode(nullptr) / AsSim(nullptr) error with sentinel returns.
        real_node = node._native
        try:
            node._native = ctypes.c_void_p(0)
            for attr in ("name", "now", "now_ns", "tick", "period",
                         "config_path", "session_dir"):
                with self.subTest(node_attr=attr):
                    with self.assertRaisesRegex(talos.TalosError,
                                                "null TalosNode"):
                        getattr(node, attr)
        finally:
            node._native = real_node

        # Subscription.age with an out-of-range index after has_value passes.
        real_index = probe.sub._index
        try:
            probe.sub._index = 999
            with mock.patch.object(talos.Subscription, "has_value",
                                   new_callable=mock.PropertyMock,
                                   return_value=True):
                with self.assertRaises(talos.TalosError):
                    _ = probe.sub.age
        finally:
            probe.sub._index = real_index

        real_sim = sim._handle
        try:
            sim._handle = ctypes.c_void_p(0)
            for attr in ("now", "now_ns", "driver_station_generation"):
                with self.subTest(sim_attr=attr):
                    with self.assertRaisesRegex(talos.TalosError,
                                                "null TalosSim"):
                        getattr(sim, attr)
        finally:
            sim._handle = real_sim

    # REQ-CONTRACT-13: set_driver_station rejects out-of-range alliance,
    # station, and POV values rather than silently casting/truncating.
    def test_set_driver_station_rejects_out_of_range_values(self):
        sim = Sim.from_toml(ROBOT_TOML)
        hw = SimHardware(sim)
        with self.assertRaisesRegex(talos.TalosError, "alliance"):
            hw.set_driver_station(alliance=99)
        with self.assertRaisesRegex(talos.TalosError, "station"):
            hw.set_driver_station(station=-1)
        with self.assertRaisesRegex(talos.TalosError, "station"):
            hw.set_driver_station(station=256)
        with self.assertRaisesRegex(talos.TalosError, "pov"):
            hw.set_driver_station(joysticks=[Stick(povs=(40000,))])
        with self.assertRaisesRegex(talos.TalosError, "pov"):
            hw.set_driver_station(joysticks=[Stick(povs=(-40000,))])

    # REQ-CONTRACT-14: TargetLane refuses non-OperatorArming objects even when
    # they belong to the same node (e.g. a Motor with a matching _index).
    def test_target_lane_rejects_non_operator_arming(self):
        sim = Sim.from_toml(ROBOT_TOML)

        class BadArming:
            def __init__(self, node):
                self.motor = talos.Motor(node, "wheel")
                self.lane = talos.TargetLane(
                    node, Goal, "roller", "teleop", arming=self.motor)

        with self.assertRaisesRegex(TypeError, "OperatorArming"):
            sim.add(BadArming, "roller")

    # REQ-SAFE-14, REQ-CONTRACT-14: Python operator producers writing a
    # teleop-policy target lane require OperatorArming, matching C++ semantics
    # across init order, raw publish, and lazy DriverStation reads in update().
    def test_operator_producer_teleop_lane_requires_operator_arming(self):
        class DsBeforeLane:
            def __init__(self, node):
                self.ds = talos.DriverStation(node)
                self.lane = talos.TargetLane(node, Goal, "roller", "teleop")

        class LaneBeforeDs:
            def __init__(self, node):
                self.lane = talos.TargetLane(node, Goal, "roller", "teleop")
                self.ds = talos.DriverStation(node)

        class RawPublish:
            def __init__(self, node):
                self.ds = talos.DriverStation(node)
                self.pub = node.publish(Goal, "/roller/target/teleop")

        for cls in (DsBeforeLane, LaneBeforeDs, RawPublish):
            with self.subTest(cls=cls.__name__):
                sim = Sim.from_toml(ROBOT_TOML)
                with self.assertRaisesRegex(
                        talos.TalosError,
                        r"/roller/target/teleop.*OperatorArming.*REQ-SAFE-14"):
                    sim.add(cls, "driver")

        # Lazy DriverStation construction in update() throws on every retry.
        class LazyDs:
            def __init__(self, node):
                self.node = node
                self.lane = talos.TargetLane(node, Goal, "roller", "teleop")
                self.refused = 0
                self.succeeded = 0

            def update(self):
                for _ in range(2):
                    try:
                        ds = talos.DriverStation(self.node)
                        _ = ds.enabled
                        self.succeeded += 1
                    except talos.TalosError as err:
                        if "OperatorArming" in str(err):
                            self.refused += 1

        sim_lazy = Sim.from_toml(ROBOT_TOML)
        lazy = sim_lazy.add(LazyDs, "driver")
        sim_lazy.step(0.02)
        self.assertEqual(lazy.succeeded, 0)
        self.assertGreaterEqual(lazy.refused, 2)

        # Allowed: auto lane with DriverStation, coordinator without
        # DriverStation, and armed teleop lane with DriverStation.
        class AutoProducer:
            def __init__(self, node):
                self.ds = talos.DriverStation(node)
                self.lane = talos.TargetLane(node, Goal, "roller", "auto")

        class Coordinator:
            def __init__(self, node):
                self.target = talos.Target(node, Goal)
                self.lane = talos.TargetLane(node, Goal, "roller", "teleop")

        class ArmedOperator:
            def __init__(self, node):
                self.ds = talos.DriverStation(node)
                self.arming = talos.OperatorArming(node)
                self.lane = talos.TargetLane(
                    node, Goal, "roller", "teleop", arming=self.arming)

        sim_ok = Sim.from_toml(ROBOT_TOML)
        sim_ok.add(AutoProducer, "autonomous")
        sim_ok.add(Coordinator, "superstructure")
        sim_ok.add(ArmedOperator, "driver")

    # REQ-SAFE-14: a lane a remap moved roller's teleop source to is judged
    # as that source's at node startup, through the same C++ check: unarmed,
    # a Python Driver Station reader writing /roller/target/driver is
    # refused; armed, it starts.
    def test_operator_producer_lane_a_remap_moved_requires_arming(self):
        toml = ROBOT_TOML + """
[subsystems.roller.remap]
"target/teleop" = "target/driver"
"""

        class UnarmedMovedLane:
            def __init__(self, node):
                self.ds = talos.DriverStation(node)
                self.lane = talos.TargetLane(node, Goal, "roller", "driver")

        class ArmedMovedLane:
            def __init__(self, node):
                self.ds = talos.DriverStation(node)
                self.arming = talos.OperatorArming(node)
                self.lane = talos.TargetLane(
                    node, Goal, "roller", "driver", arming=self.arming)

        sim = Sim.from_toml(toml)
        with self.assertRaisesRegex(
                talos.TalosError,
                r"/roller/target/driver.*OperatorArming.*REQ-SAFE-14"):
            sim.add(UnarmedMovedLane, "driver")
        Sim.from_toml(toml).add(ArmedMovedLane, "driver")

    # REQ-CONTRACT-14: Node.publish_bytes rejects uint32 overflow instead of
    # silently wrapping max_bytes or slots.
    def test_publish_bytes_rejects_uint32_overflow(self):
        sim = Sim.from_toml(ROBOT_TOML)

        class BadBytes:
            def __init__(self, node):
                node.publish_bytes("frames", (1 << 32) + 64)

        class BadSlots:
            def __init__(self, node):
                node.publish_bytes("frames", 64, slots=(1 << 32) + 16)

        with self.assertRaises(ValueError):
            sim.add(BadBytes, "planner")
        with self.assertRaises(ValueError):
            sim.add(BadSlots, "planner")

    # REQ-CONTRACT-14: _max_age_ns (Subscription.fresh, HardwareLink.fresh)
    # raises TypeError for bool, str and other non-numbers; Node.publish_bytes
    # rejects bool and floats (TypeError) and negative integers (ValueError),
    # instead of silently coercing True -> 1s / 1 byte or leaking ctypes errors.
    # fresh's negative bounds are not errors: they are never fresh
    # (test_fresh_zero_and_negative_bounds_are_never_fresh).
    def test_max_age_and_publish_bytes_reject_bool_and_invalid_types(self):
        sim = Sim.from_toml(ROBOT_TOML)
        hw = SimHardware(sim)

        class Watcher:
            def __init__(self, node):
                self.sub = node.subscribe(Goal, "/planner/goal")
                self.link = talos.HardwareLink(node)

        w = sim.add(Watcher, "planner")
        sim.publish(Goal, "/planner/goal", height_rot=1.0, enabled=True,
                    tick_count=1)
        sim.step(0.01)
        hw.lose_states(20)
        sim.step(0.15)

        for fresh_fn in (w.sub.fresh, w.link.fresh):
            for bad in (True, False, "1.0", object()):
                with self.subTest(fn=fresh_fn.__qualname__, bad=bad):
                    with self.assertRaises(TypeError):
                        fresh_fn(bad)

        bad_publish_cases = [
            (TypeError, lambda n: n.publish_bytes("frames", True)),
            (TypeError, lambda n: n.publish_bytes("frames", False)),
            (TypeError, lambda n: n.publish_bytes("frames", 64, slots=True)),
            (TypeError, lambda n: n.publish_bytes("frames", 1.5)),
            (TypeError, lambda n: n.publish_bytes("frames", 64, slots=16.0)),
            (ValueError, lambda n: n.publish_bytes("frames", -1)),
            (ValueError, lambda n: n.publish_bytes("frames", 64, slots=-1)),
        ]
        for idx, (exc_type, fn) in enumerate(bad_publish_cases):
            with self.subTest(case=idx, exc=exc_type.__name__):
                s = Sim.from_toml(ROBOT_TOML)

                class BadNode:
                    def __init__(self, node):
                        fn(node)

                with self.assertRaises(exc_type):
                    s.add(BadNode, "planner")

    # REQ-CONTRACT-14: HardwareLink.enabled matches talos.robot_enabled(node).
    def test_hardware_link_enabled_parity(self):
        sim = Sim.from_toml(ROBOT_TOML)
        hw = SimHardware(sim)

        class Reader:
            def __init__(self, node):
                self.node = node
                self.link = talos.HardwareLink(node)

        reader = sim.add(Reader, "planner")
        sim.step(0.02)
        self.assertFalse(reader.link.enabled)
        self.assertEqual(reader.link.enabled, talos.robot_enabled(reader.node))

        hw.enable(True)
        sim.step(0.02)
        self.assertTrue(reader.link.enabled)
        self.assertEqual(reader.link.enabled, talos.robot_enabled(reader.node))

        hw.enable(False)
        sim.step(0.02)
        self.assertFalse(reader.link.enabled)

    # REQ-CONTRACT-14: mechanisms.py property getters and state() validate the
    # live node handle and raise TalosError after Sim.remove().
    def test_mechanisms_getters_raise_after_remove(self):
        sim = Sim.from_toml(ROBOT_TOML)

        class ArmNode:
            def __init__(self, node):
                self.mech = PositionMechanism(node, "arm")
                self.target = talos.Target(node, PositionTarget)

        class ShooterNode:
            def __init__(self, node):
                self.mech = VelocityMechanism(node, "flywheel")
                self.target = talos.Target(node, VelocityTarget)

        class IntakeNode:
            def __init__(self, node):
                self.mech = RollerWithSensor(node, "intake_motor")

        arm = sim.add(ArmNode, "arm").mech
        shooter = sim.add(ShooterNode, "shooter").mech
        intake = sim.add(IntakeNode, "intake").mech

        sim.remove("arm")
        for prop in ("driving", "phase", "fault", "homed", "at_goal",
                     "connected", "position_rot", "position_units",
                     "velocity_rps", "goal_rot", "gravity_v",
                     "tolerance_rot"):
            with self.subTest(arm_prop=prop):
                with self.assertRaises(talos.TalosError):
                    getattr(arm, prop)
        with self.assertRaises(talos.TalosError):
            arm.state()

        sim.remove("shooter")
        for prop in ("driving", "phase", "at_speed", "connected",
                     "velocity_rps", "goal_rps", "commanded_rps"):
            with self.subTest(shooter_prop=prop):
                with self.assertRaises(talos.TalosError):
                    getattr(shooter, prop)
        with self.assertRaises(talos.TalosError):
            shooter.state()

        sim.remove("intake")
        for prop in ("driving", "phase", "has_piece", "sensor_connected",
                     "output_v"):
            with self.subTest(intake_prop=prop):
                with self.assertRaises(talos.TalosError):
                    getattr(intake, prop)

    # REQ-CONTRACT-13, REQ-CONTRACT-14, REQ-SAFE-04: Python ctypes bindings
    # reject out-of-range integer arguments instead of silently wrapping modulo
    # 2**32 or 2**64 into valid C ABI values (e.g. slot=1<<32 -> slot=0,
    # position_age_us=1<<32 -> 0 fresh, period/step wrap -> small positive).
    def test_ctypes_integer_bounds_reject_silent_wraparound(self):
        sim = Sim.from_toml(ROBOT_TOML)
        hw = SimHardware(sim)
        hw.enable(True)
        wrap_s = (1 << 64) / 1e9 + 0.01

        class SlotOverflow:
            def __init__(self, node):
                talos.allow_untargeted_outputs(node)
                self.motor = talos.Motor(node, "wheel")
                self.sm = talos.StateMachine(node, 0)
                self.slot_exc = None

            def update(self):
                if self.slot_exc is None:
                    try:
                        self.motor.set_velocity(10.0, slot=(1 << 32))
                    except (ValueError, OverflowError) as exc:
                        self.slot_exc = exc

        roller = sim.add(SlotOverflow, "roller")
        sim.step(0.02)
        self.assertIsNotNone(roller.slot_exc)
        self.assertEqual(hw.motor_request("roller", "wheel").mode,
                         talos.Mode.NEUTRAL)

        with self.assertRaises((ValueError, OverflowError)):
            roller.sm.go(1 << 63)
        with self.assertRaises((ValueError, OverflowError)):
            roller.sm.go(-(1 << 63) - 1)

        class EveryOverflow:
            def __init__(self, node):
                node.every(wrap_s, lambda: None)

        with self.assertRaises((ValueError, OverflowError)):
            sim.add(EveryOverflow, "planner")

        class StateOverflow:
            def __init__(self, node):
                talos.StateMachine(node, 1 << 63)

        with self.assertRaises((ValueError, OverflowError)):
            sim.add(StateOverflow, "planner")

        with self.assertRaises((ValueError, OverflowError)):
            sim.step(wrap_s)
        with self.assertRaises((ValueError, OverflowError)):
            sim.pause("roller", wrap_s)
        with self.assertRaises((ValueError, OverflowError)):
            hw.set_gateway_clock(offset=wrap_s, latency=0.0)
        with self.assertRaises((ValueError, OverflowError)):
            hw.set_motor("roller", "wheel", 0.0, 0.0, position_age_us=1 << 32)
        with self.assertRaises((ValueError, OverflowError)):
            hw.set_motor("roller", "wheel", 0.0, 0.0, velocity_age_us=-1)
        with self.assertRaises((ValueError, OverflowError)):
            hw.set_cancoder("arm", "arm_cc", 0.0, 0.0, position_age_us=1 << 32)
        with self.assertRaises((ValueError, OverflowError)):
            hw.lose_states(1 << 32)
        with self.assertRaises((ValueError, OverflowError)):
            hw.set_driver_station(station=1 << 32)
        with self.assertRaises((ValueError, OverflowError)):
            hw.set_driver_station(alliance=1 << 32)
        with self.assertRaises((ValueError, OverflowError)):
            hw.set_driver_station(joysticks=[Stick(povs=(1 << 32,))])
        with self.assertRaises((ValueError, OverflowError)):
            sim.publish_target(Goal, "roller", "teleop", mode_since_us=-1,
                               height_rot=1.0, enabled=True, tick_count=1)
        with self.assertRaises((ValueError, OverflowError)):
            sim.publish_target(Goal, "roller", "teleop", mode_since_us=1 << 64,
                               height_rot=1.0, enabled=True, tick_count=1)

    # REQ-CONTRACT-14: destroying a Sim (as during cyclic GC finalization)
    # destroys and invalidates attached SimHardware wrappers so subsequent calls
    # raise TalosError instead of dereferencing freed Sim memory (UAF).
    def test_sim_destroy_invalidates_attached_sim_hardware(self):
        sim = Sim.from_toml(ROBOT_TOML)
        hw = SimHardware(sim)
        sim.__del__()
        with self.assertRaises(talos.TalosError):
            hw.enable(True)
        with self.assertRaises(talos.TalosError):
            hw.set_gateway_clock(offset=1.0)
        with self.assertRaises(talos.TalosError):
            hw.motor_request("roller", "wheel")

    # REQ-CONTRACT-14: Sim.__del__ captures native destroy helpers as default
    # arguments so interpreter shutdown (Py_Finalize clearing module globals to
    # None) destroys SimHardware, destroys Sim, and unlinks the temp TOML
    # without raising TypeError or AttributeError.
    def test_sim_del_survives_cleared_module_globals(self):
        sim = Sim.from_toml(ROBOT_TOML)

        class Probe:
            def __init__(self, node):
                self.node = node

        probe = sim.add(Probe, "planner")
        config_path = probe.node.config_path
        self.assertTrue(os.path.exists(config_path))
        hw = SimHardware(sim)

        with mock.patch.object(testing, "_destroy_hardware_cell", None), \
                mock.patch.object(testing, "lib", None):
            sim.__del__()

        self.assertIsNone(sim._handle)
        self.assertIsNone(hw._cell[0])
        self.assertIsNone(probe.node._native)
        self.assertFalse(os.path.exists(config_path))
        with self.assertRaises(talos.TalosError):
            hw.enable(True)

    # REQ-RT-05: Sim.resume() rejects re-entrant Sim.remove() inside overdue
    # callbacks and settles prompt subscribers at sim.now() before returning.
    def test_sim_resume_rejects_reentrant_remove_and_settles(self):
        sim = Sim.from_toml(ROBOT_TOML)
        reenter_errors = []
        heard = []

        class Receiver:
            def __init__(self, node):
                self.node = node
                node.subscribe(
                    Goal, "/planner/goal",
                    callback=lambda g: heard.append(
                        (g.tick_count, node.now_ns)))

        class Talker:
            def __init__(self, node):
                self.node = node
                self.pub = node.publish(Goal, "/planner/goal")
                self.check_remove = False

            def update(self):
                if self.check_remove:
                    self.check_remove = False
                    try:
                        sim.remove("planner")
                    except talos.TalosError as err:
                        reenter_errors.append(str(err))
                self.pub.send(
                    height_rot=1.0, enabled=True, tick_count=self.node.tick)

        sim.add(Receiver, "roller")
        talker = sim.add(Talker, "planner")
        sim.step(0.01)
        self.assertEqual(len(heard), 1)

        sim.pause("planner", 0.1)
        sim.step(0.025)
        self.assertEqual(len(heard), 1)

        talker.check_remove = True
        sim.resume("planner")
        self.assertEqual(len(reenter_errors), 1)
        self.assertEqual(len(heard), 2)
        self.assertEqual(heard[-1][1], 35_000_000)

    # REQ-SAFE-04, REQ-CONTRACT-14: Python non-finite (NaN, +inf, -inf)
    # actuation, rezero, PWM, and mechanism goals neutralize safely matching
    # C++ / C ABI semantics.
    def test_non_finite_actuation_and_rezero_neutralize_safely(self):
        non_finite_toml = ROBOT_TOML + """
[subsystems.rig.motors.rig_wheel]
can_id = 10
foc = true
max_torque_current_a = 40.0
[subsystems.rig.sensors.rig_gyro]
type = "Pigeon2"
can_id = 11
[subsystems.rig.pwm_outputs.rig_servo]
channel = 0
"""
        sim = Sim.from_toml(non_finite_toml)
        hw = SimHardware(sim)

        class Rig:
            def __init__(self, node):
                talos.allow_untargeted_outputs(node)
                self.motor = talos.Motor(node, "rig_wheel")
                self.gyro = talos.Gyro(node, "rig_gyro")
                self.servo = talos.PwmOutput(node, "rig_servo")
                self.action = lambda: None

            def update(self):
                self.action()

        class ArmRig:
            def __init__(self, node):
                talos.allow_untargeted_outputs(node)
                self.mech = PositionMechanism(node, "arm")
                self.action = lambda: self.mech.stop()

            def update(self):
                self.action()
                self.mech.update()

        class ShooterRig:
            def __init__(self, node):
                talos.allow_untargeted_outputs(node)
                self.mech = VelocityMechanism(node, "flywheel")
                self.action = lambda: self.mech.stop()

            def update(self):
                self.action()
                self.mech.update()

        rig = sim.add(Rig, "rig")
        arm = sim.add(ArmRig, "arm")
        shooter = sim.add(ShooterRig, "shooter")
        hw.enable(True)
        hw.set_motor("rig", "rig_wheel", 1.0, 0.0)
        hw.set_gyro("rig", "rig_gyro", 0.5, 0.0)
        sim.step(0.02)

        non_finite = (math.nan, math.inf, -math.inf)
        for bad in non_finite:
            rig.motor.rezero(bad)
            rig.gyro.rezero(bad)
            self.assertFalse(rig.motor.zeroed)
            self.assertFalse(rig.gyro.zeroed)

        rig.motor.rezero(0.0)
        self.assertTrue(rig.motor.zeroed)

        for bad in non_finite:
            actions = [
                lambda b=bad: rig.motor.set_duty_cycle(b),
                lambda b=bad: rig.motor.set_voltage(b),
                lambda b=bad: rig.motor.set_velocity(b),
                lambda b=bad: rig.motor.set_velocity(10.0, ff_volts=b),
                lambda b=bad: rig.motor.set_position(b),
                lambda b=bad: rig.motor.set_position(0.5, ff_volts=b),
                lambda b=bad: rig.motor.set_motion_magic(b),
                lambda b=bad: rig.motor.set_motion_magic(0.5, ff_volts=b),
                lambda b=bad: rig.motor.set_torque_current(b),
            ]
            for fn in actions:
                prev_clamped = rig.motor.clamped_count
                rig.action = lambda f=fn, b=bad: (f(), rig.servo.set(b))
                sim.step(0.02)
                self.assertEqual(
                    hw.applied_motor("rig", "rig_wheel").mode,
                    talos.Mode.NEUTRAL)
                self.assertIsNone(hw.applied_pwm("rig", "rig_servo"))
                self.assertGreater(rig.motor.clamped_count, prev_clamped)

            for arm_fn in (
                lambda b=bad: arm.mech.set_goal(b),
                lambda b=bad: arm.mech.set_goal(0.2, feedforward_v=b),
                lambda b=bad: arm.mech.set_goal_units(b),
                lambda b=bad: arm.mech.set_goal_units(90.0, feedforward_v=b),
                lambda b=bad: arm.mech.hold(feedforward_v=b),
            ):
                arm.action = arm_fn
                shooter.action = lambda b=bad: shooter.mech.set_goal(b)
                sim.step(0.02)
                self.assertEqual(
                    hw.applied_motor("arm", "arm").mode, talos.Mode.NEUTRAL)
                self.assertEqual(
                    hw.applied_motor("shooter", "flywheel").mode,
                    talos.Mode.NEUTRAL)

            shooter.action = lambda b=bad: shooter.mech.set_goal(
                20.0, feedforward_v=b)
            sim.step(0.02)
            self.assertEqual(
                hw.applied_motor("shooter", "flywheel").mode,
                talos.Mode.NEUTRAL)
    # REQ-CONTRACT-14: an unreachable GC cycle holding Sim, a hosted node, and
    # SimHardware must destroy SimHardware before Sim even though PEP 442 clears
    # weakrefs before __del__, and any teardown call on hw after Sim destruction
    # must raise TalosError rather than UAF freed Sim.
    def test_cyclic_gc_destroys_and_invalidates_sim_hardware_before_sim(self):
        events = []
        probe_calls = []

        class CycleProbe:
            def __init__(self, node):
                self.hw = None

            def __del__(self):
                if self.hw is None:
                    return
                sim_dead = getattr(self.hw._sim, "_handle", None) is None
                try:
                    self.hw.set_gateway_clock(offset=1.0)
                except talos.TalosError:
                    probe_calls.append(("raised", sim_dead))
                else:
                    probe_calls.append(("ok", sim_dead))

        real_hw_destroy = _abi.lib.talos_sim_hardware_destroy
        real_sim_destroy = _abi.lib.talos_sim_destroy

        def tracked_hw_destroy(handle):
            events.append("hw_destroy")
            return real_hw_destroy(handle)

        def tracked_sim_destroy(handle):
            events.append("sim_destroy")
            return real_sim_destroy(handle)

        gc.collect()
        with mock.patch.object(
            _abi.lib, "talos_sim_hardware_destroy",
            side_effect=tracked_hw_destroy,
        ), mock.patch.object(
            _abi.lib, "talos_sim_destroy",
            side_effect=tracked_sim_destroy,
        ):
            sim = Sim.from_toml(ROBOT_TOML)
            probe = sim.add(CycleProbe, "planner")
            hw = SimHardware(sim)
            probe.hw = hw  # cycle: sim -> _nodes -> probe -> hw -> _sim -> sim
            del sim, probe, hw
            gc.collect()

        self.assertEqual(events, ["hw_destroy", "sim_destroy"])
        self.assertEqual(len(probe_calls), 1)
        # Never allowed to succeed once Sim's handle is gone.
        self.assertNotIn(("ok", True), probe_calls)

        # Normal SimHardware GC while Sim stays alive destroys hw immediately
        # and drops its entry from sim._hardwares.
        sim2 = Sim.from_toml(ROBOT_TOML)
        hw2 = SimHardware(sim2)
        self.assertEqual(len(sim2._hardwares), 1)
        del hw2
        self.assertEqual(len(sim2._hardwares), 0)

        sim3 = Sim.from_toml(ROBOT_TOML)
        with SimHardware(sim3) as hw3:
            self.assertEqual(len(sim3._hardwares), 1)
            hw3.enable(True)
        self.assertEqual(len(sim3._hardwares), 0)
        # close() is idempotent, and post-close operations fail cleanly.
        hw3.close()
        with self.assertRaises(talos.TalosError):
            hw3.enable(False)


if __name__ == "__main__":
    unittest.main()
