"""DriverStation, Target, TargetLane, and OperatorArming bindings through talos.testing.Sim."""

import ctypes
import struct
import unittest

import talos
from talos import _abi
from talos.testing import Sim, SimHardware, Stick
from demo.Goal import Goal
from talOS.python.talos_test_support import ROBOT_TOML


class Pilot:
    """Reads the Driver Station, counting packets."""

    def __init__(self, node):
        self.packets = 0
        self.ds = talos.DriverStation(node, on_packet=self.count)

    def count(self):
        self.packets += 1


class DriverStationTest(unittest.TestCase):
    # REQ-CONTRACT-44: an accepted out-of-range axis or POV reads in range
    # in Python.
    def test_reads_what_sim_hardware_forwards(self):
        sim = Sim.from_toml(ROBOT_TOML)
        pilot = sim.add(Pilot, "planner")
        hw = SimHardware(sim)
        sim.step(0.02)
        ds = pilot.ds
        self.assertEqual(pilot.packets, 0)  # nothing set: nothing forwarded
        self.assertFalse(ds.connected)
        self.assertFalse(ds.joystick(0).connected)

        hw.set_driver_station(
            enabled=True, teleop=True, alliance=talos.Alliance.RED,
            station=2, match_time=12.5,
            joysticks=[Stick(axes=(0.5, -0.25), buttons=(1, 3), povs=(90,),
                             name="pad")])
        sim.step(0.02)
        self.assertGreater(pilot.packets, 0)
        self.assertTrue(ds.connected)
        self.assertTrue(ds.enabled)
        self.assertTrue(ds.teleop)
        self.assertFalse(ds.autonomous or ds.test or ds.estop)
        self.assertFalse(ds.fms_attached)
        self.assertEqual(ds.alliance, talos.Alliance.RED)
        self.assertEqual(ds.station, 2)
        self.assertEqual(ds.match_time, 12.5)
        stick = ds.joystick(0)
        self.assertTrue(stick.connected)
        self.assertEqual((stick.axis_count, stick.button_count,
                          stick.pov_count), (2, 3, 1))
        self.assertEqual((stick.axis(0), stick.axis(1), stick.axis(2)),
                         (0.5, -0.25, 0.0))
        self.assertEqual([stick.button(n) for n in range(0, 5)],
                         [False, True, False, True, False])
        self.assertEqual((stick.pov(), stick.pov(1)), (90, -1))
        self.assertEqual(stick.name, "pad")
        self.assertFalse(ds.joystick(1).connected)
        with self.assertRaises(IndexError):
            ds.joystick(6)

        # An accepted out-of-range axis or POV reads in range through the C
        # ABI, both sides of each bound.
        hw.set_driver_station(
            enabled=True, teleop=True,
            joysticks=[Stick(axes=(40.0, -1.5, 1.0, -1.0, 0.5),
                             povs=(360, -2, 359, 0))])
        sim.step(0.02)
        stick = ds.joystick(0)
        self.assertEqual([stick.axis(i) for i in range(5)],
                         [1.0, -1.0, 1.0, -1.0, 0.5])
        self.assertEqual([stick.pov(i) for i in range(4)], [-1, -1, 359, 0])
        # A station byte outside 1-3 reads 0 (unknown), both bounds.
        stations = []
        for byte in (0, 1, 3, 4, 7, 255):
            hw.set_driver_station(enabled=True, teleop=True, station=byte)
            sim.step(0.02)
            stations.append(ds.station)
        self.assertEqual(stations, [0, 1, 3, 0, 0, 0])

        # A DS that is not attached reads as disabled, whatever it says.
        hw.set_driver_station(enabled=True, teleop=True, attached=False,
                              joysticks=[Stick(axes=(1.0,))])
        sim.step(0.02)
        self.assertFalse(ds.connected or ds.enabled or ds.teleop)
        self.assertFalse(ds.joystick(0).connected)
        self.assertEqual(ds.joystick(0).axis(0), 0.0)

        # Nor does a silent one stay enabled.
        hw.set_driver_station(enabled=True, teleop=True)
        sim.step(0.02)
        self.assertTrue(ds.enabled)
        hw.close()
        sim.step(0.15)  # past [robot] command_timeout_us
        self.assertFalse(ds.connected or ds.enabled)


class Aimer:
    """Records what its Target selected on each update(), and drives the
    lift motor at its height_rot (as volts) only while get() returns one."""

    def __init__(self, node):
        self.target = talos.Target(node, Goal)
        self.motor = talos.Motor(node, "lift")
        self.seen = None
        self.source = ""

    def update(self):
        self.seen = self.target.get()
        self.source = self.target.source
        if self.seen is not None:
            self.motor.set_voltage(self.seen.height_rot)


class Driver:
    """Writes the lift's teleop lane while `talking`."""

    def __init__(self, node):
        self.lane = talos.TargetLane(node, Goal, "lift", "teleop")
        self.talking = True

    def update(self):
        if self.talking:
            self.lane.send(height_rot=0.5, enabled=True, tick_count=7)
        else:
            self.lane.release()


class Operator:
    """Sends the lift's teleop lane whenever joystick 0's button 1 is held,
    ignoring evaluate(): its OperatorArming alone holds the lane released."""

    def __init__(self, node):
        self.ds = talos.DriverStation(node)
        self.arming = talos.OperatorArming(node)
        self.lane = talos.TargetLane(node, Goal, "lift", "teleop",
                                     arming=self.arming)

    def update(self):
        held = self.ds.joystick(0).button(1)
        self.arming.evaluate(neutral=not held)
        if held:
            self.lane.send(height_rot=0.5, enabled=True, tick_count=7)
        else:
            self.lane.release()


class TargetTest(unittest.TestCase):
    """Target/TargetLane through Python; selection is target_test.cc's.

    The safety cases (stale, disabled, earlier generation) are here because
    a marshalling fault on the way out of talos_target_get, such as a
    binding that decodes its buffer when the call found no target, would
    actuate on a target the C++ Target refused (docs/TESTING.md §4)."""

    def setUp(self):
        self.sim = Sim.from_toml(ROBOT_TOML)
        self.lift = self.sim.add(Aimer, "lift")
        self.hw = SimHardware(self.sim)
        self.hw.enable()
        self.mode(enabled=True, teleop=True)

    def mode(self, **flags):
        self.hw.set_driver_station(**flags)
        self.sim.step(0.02)

    def hold(self, source, height, seconds=0.03):
        for _ in range(round(seconds / 0.01)):
            self.sim.publish_target(Goal, "lift", source, height_rot=height,
                                    enabled=True, tick_count=0)
            self.sim.step(0.01)

    def seen(self):
        return None if self.lift.seen is None else self.lift.seen.height_rot

    def applied(self):
        """The lift motor's applied (mode, demand)."""
        request = self.hw.applied_motor("lift", "lift")
        return request.mode, request.demand

    def test_teleop_drives_and_never_sent_is_none(self):
        self.sim.step(0.05)
        self.assertIsNone(self.seen())
        self.assertEqual(self.lift.source, "")
        self.hold("teleop", 1.5)
        self.assertEqual(self.seen(), 1.5)
        self.assertEqual(self.lift.source, "teleop")
        self.assertEqual(self.applied(), (talos.Mode.VOLTAGE, 1.5))

    # REQ-SAFE-07
    def test_stale_lane_goes_neutral_at_publication_timeout(self):
        self.hold("teleop", 1.0)
        # hold() returns 10 ms after its final publication: 80 ms more
        # leaves the target 90 ms old, just inside the 100 ms timeout.
        self.sim.step(0.08)
        self.assertEqual(self.seen(), 1.0)
        self.assertEqual(self.applied(), (talos.Mode.VOLTAGE, 1.0))
        self.sim.step(0.01)
        self.assertIsNone(self.seen())
        self.assertEqual(self.applied()[0], talos.Mode.NEUTRAL)

    # REQ-SAFE-02, REQ-SAFE-07
    def test_robot_disabled_and_driver_station_loss_go_neutral(self):
        self.hold("teleop", 1.0)
        self.hw.enable(False)
        self.hold("teleop", 1.0)
        self.assertIsNone(self.seen())
        self.assertEqual(self.applied()[0], talos.Mode.NEUTRAL)
        self.hw.enable()
        self.hold("teleop", 1.0)
        self.assertEqual(self.seen(), 1.0)
        self.hw.stop_driver_station()
        self.hold("teleop", 1.0, 0.12)
        self.assertIsNone(self.seen())
        self.assertEqual(self.applied()[0], talos.Mode.NEUTRAL)

    # REQ-SAFE-09
    def test_earlier_generation_target_is_ignored(self):
        self.hold("teleop", 1.0)
        self.assertEqual(self.seen(), 1.0)
        teleop = self.sim.driver_station_generation
        self.mode(enabled=False, teleop=True)
        # SimHardware publishes on the tick grid after the lift (added
        # first) has run, so the lift drains the re-enabling packet on its
        # next tick together with whatever was queued meanwhile.
        self.hw.set_driver_station(enabled=True, teleop=True)
        self.sim.step(0.01)
        self.assertNotEqual(self.sim.driver_station_generation, teleop)
        # Said under the first teleop period, drained with the packet that
        # starts the second: only the generation tells them apart.
        self.sim.publish_target(Goal, "lift", "teleop", height_rot=2.0,
                                enabled=True, tick_count=0,
                                mode_since_us=teleop)
        self.sim.step(0.01)
        self.assertIsNone(self.seen())
        self.assertEqual(self.lift.source, "")
        self.assertEqual(self.applied()[0], talos.Mode.NEUTRAL)
        # The lift is enabled and in teleop: the current generation drives.
        self.hold("teleop", 2.0, 0.01)
        self.assertEqual(self.applied(), (talos.Mode.VOLTAGE, 2.0))

    # REQ-DEV-08
    def test_publish_target_stamps_newest_ds_generation_or_explicit_mode(self):
        from talos._messages import message_type

        goal_type = message_type(Goal)
        envelope_size = 16 + goal_type.size

        def read_envelope(sim, subsystem, source):
            buf = ctypes.create_string_buffer(envelope_size)
            topic = f"/{subsystem}/target/{source}".encode()
            found = _abi.ok(_abi.lib.talos_sim_latest_raw(
                sim._handle, topic, buf, envelope_size))
            self.assertEqual(found, 1)
            mode_since_us, active, padding = struct.unpack_from(
                "=QB7s", buf.raw, 0)
            self.assertEqual(padding, b"\0" * 7)
            return mode_since_us, active, goal_type.decode(buf.raw[16:])

        # Before any Driver Station packet is published, generation is 0.
        sim = Sim.from_toml(ROBOT_TOML)
        hw = SimHardware(sim)
        self.assertEqual(sim.driver_station_generation, 0)
        sim.publish_target(Goal, "lift", "teleop", height_rot=1.0,
                           enabled=True, tick_count=1)
        gen, active, msg = read_envelope(sim, "lift", "teleop")
        self.assertEqual((gen, active, msg.height_rot, msg.tick_count),
                         (0, 1, 1.0, 1))

        # First active mode (teleop): default publish_target stamps DS gen.
        hw.set_driver_station(enabled=True, teleop=True)
        sim.step(0.02)
        teleop_gen = sim.driver_station_generation
        self.assertGreater(teleop_gen, 0)
        sim.publish_target(Goal, "lift", "teleop", height_rot=2.0,
                           enabled=True, tick_count=2)
        gen, active, msg = read_envelope(sim, "lift", "teleop")
        self.assertEqual((gen, active, msg.height_rot, msg.tick_count),
                         (teleop_gen, 1, 2.0, 2))

        # Disabled DS packet names no active mode: default stamps 0.
        hw.set_driver_station(enabled=False, teleop=True)
        sim.step(0.02)
        self.assertEqual(sim.driver_station_generation, 0)
        sim.publish_target(Goal, "lift", "teleop", height_rot=2.5,
                           enabled=True, tick_count=3)
        gen, active, msg = read_envelope(sim, "lift", "teleop")
        self.assertEqual((gen, active, msg.height_rot, msg.tick_count),
                         (0, 1, 2.5, 3))

        # Mode transition to autonomous increments generation: default stamps
        # the newest generation (covering pre-built message forwarding too).
        hw.set_driver_station(enabled=True, autonomous=True)
        sim.step(0.02)
        auto_gen = sim.driver_station_generation
        self.assertGreater(auto_gen, teleop_gen)
        pre_built = goal_type.decode(goal_type.encode(
            {"height_rot": 3.0, "enabled": True, "tick_count": 4}))
        sim.publish_target(Goal, "lift", "auto", pre_built)
        gen, active, msg = read_envelope(sim, "lift", "auto")
        self.assertEqual((gen, active, msg.height_rot, msg.tick_count),
                         (auto_gen, 1, 3.0, 4))

        # Explicit mode_since_us overrides the newest DS generation: earlier
        # generation, explicit 0 (not treated as None), and a 64-bit value.
        for explicit_gen in (teleop_gen, 0, 0x123456789ABCDEF0):
            with self.subTest(mode_since_us=explicit_gen):
                sim.publish_target(Goal, "lift", "auto", height_rot=4.0,
                                   enabled=True, tick_count=5,
                                   mode_since_us=explicit_gen)
                gen, active, msg = read_envelope(sim, "lift", "auto")
                self.assertEqual((gen, active, msg.height_rot, msg.tick_count),
                                 (explicit_gen, 1, 4.0, 5))

        # release_target clears active and stamps the newest DS generation.
        sim.release_target(Goal, "lift", "auto")
        gen, active, _ = read_envelope(sim, "lift", "auto")
        self.assertEqual((gen, active), (auto_gen, 0))

    def test_lane_sends_and_releases(self):
        sim = Sim.from_toml(ROBOT_TOML)
        driver = sim.add(Driver, "planner")
        lift = sim.add(Aimer, "lift")
        hw = SimHardware(sim)
        hw.enable()
        hw.set_driver_station(enabled=True, teleop=True)
        sim.step(0.04)
        self.assertEqual(
            sim.latest_target(Goal, "lift", "teleop").tick_count, 7)
        self.assertEqual(lift.seen.height_rot, 0.5)
        driver.talking = False
        sim.step(0.02)
        self.assertIsNone(sim.latest_target(Goal, "lift", "teleop"))
        self.assertIsNone(lift.seen)

    def test_operator_arming_holds_a_button_held_through_re_enable(self):
        """The arming is the C++ one (target_test.cc covers every break);
        this is the binding, on the case it exists for."""
        sim = Sim.from_toml(ROBOT_TOML)
        sim.add(Operator, "planner")
        lift = sim.add(Aimer, "lift")
        hw = SimHardware(sim)
        hw.enable()

        def driver_station(held, enabled=True):
            hw.set_driver_station(
                enabled=enabled, teleop=True,
                joysticks=[Stick(buttons=(1,) if held else ())])
            sim.step(0.04)

        driver_station(held=True)  # held from startup: never armed
        self.assertIsNone(lift.seen)
        driver_station(held=False)
        driver_station(held=True)
        self.assertEqual(lift.seen.height_rot, 0.5)
        driver_station(held=True, enabled=False)
        driver_station(held=True)  # re-enabled with the button still held
        self.assertIsNone(sim.latest_target(Goal, "lift", "teleop"))
        self.assertIsNone(lift.seen)
        driver_station(held=False)
        driver_station(held=True)
        self.assertEqual(lift.seen.height_rot, 0.5)

    # REQ-SAFE-14: an arming handle is an index into its own node's table,
    # so a lane given another node's OperatorArming would gate on whichever
    # arming of its own node has that index; it is refused instead, as C++
    # TargetLane refuses it.
    def test_target_lane_refuses_another_nodes_operator_arming(self):
        sim = Sim.from_toml(ROBOT_TOML)
        foreign = sim.add(Operator, "planner").arming

        class Borrower:
            lend = None

            def __init__(self, node):
                self.own = talos.OperatorArming(node)  # same index as foreign
                self.lane = talos.TargetLane(node, Goal, "lift", "align",
                                             arming=self.lend or self.own)

        class Thief(Borrower):
            lend = foreign

        with self.assertRaisesRegex(talos.TalosError,
                                    "lift/target/align: the lane's "
                                    "OperatorArming belongs to another node"):
            sim.add(Thief, "follower")

        owner = sim.add(Borrower, "vision")
        self.assertFalse(owner.own.armed)  # never evaluated: holds a release
        self.assertFalse(owner.lane.send(height_rot=0.5, enabled=True,
                                         tick_count=1))

    # REQ-OPS-55
    def test_operator_arming_blocker_tracks_held_input_and_clears_on_arm(self):
        class BlockerOperator:
            def __init__(self, node):
                self.ds = talos.DriverStation(node)
                self.arming = talos.OperatorArming(node)
                self.last_blocker = talos.ArmingBlocker()
                self.last_armed = False

            def update(self):
                stick = self.ds.joystick(0)
                if stick.connected and stick.button(1):
                    blocker = talos.ArmingBlocker(
                        talos.ArmingInputKind.BUTTON, 0, 1)
                    self.arming.evaluate(False, blocker)
                elif stick.connected and abs(stick.axis(1)) > 0.1:
                    blocker = talos.ArmingBlocker(
                        talos.ArmingInputKind.AXIS, 0, 1)
                    self.arming.evaluate(False, blocker)
                else:
                    self.arming.evaluate(True, talos.ArmingBlocker())
                self.last_armed = self.arming.armed
                self.last_blocker = self.arming.blocker

        sim = Sim.from_toml(ROBOT_TOML)
        op = sim.add(BlockerOperator, "planner")
        hw = SimHardware(sim)
        hw.enable()

        hw.set_driver_station(
            enabled=True, teleop=True,
            joysticks=[Stick(axes=(0.0, 0.75))])
        sim.step(0.04)
        self.assertFalse(op.last_armed)
        self.assertEqual(
            op.last_blocker,
            talos.ArmingBlocker(talos.ArmingInputKind.AXIS, 0, 1))

        hw.set_driver_station(
            enabled=True, teleop=True,
            joysticks=[Stick(buttons=(1,))])
        sim.step(0.04)
        self.assertFalse(op.last_armed)
        self.assertEqual(
            op.last_blocker,
            talos.ArmingBlocker(talos.ArmingInputKind.BUTTON, 0, 1))

        hw.set_driver_station(enabled=True, teleop=True, joysticks=[Stick()])
        sim.step(0.04)
        self.assertTrue(op.last_armed)
        self.assertEqual(op.last_blocker, talos.ArmingBlocker())

        # Once armed, holding a button leaves blocker cleared.
        hw.set_driver_station(
            enabled=True, teleop=True, joysticks=[Stick(buttons=(1,))])
        sim.step(0.04)
        self.assertTrue(op.last_armed)
        self.assertEqual(op.last_blocker, talos.ArmingBlocker())

        # ArmingBlocker validates int8 port (-128..127) and int16 index
        # (-32768..32767) instead of silently wrapping in ctypes.
        self.assertEqual(
            talos.ArmingBlocker(talos.ArmingInputKind.AXIS, -128, -32768).port,
            -128)
        self.assertEqual(
            talos.ArmingBlocker(talos.ArmingInputKind.AXIS, 127, 32767).index,
            32767)
        for bad_port in (-129, 128, 256, True):
            with self.assertRaises(ValueError):
                talos.ArmingBlocker(talos.ArmingInputKind.AXIS, bad_port, 0)
        for bad_index in (-32769, 32768, 65536, False):
            with self.assertRaises(ValueError):
                talos.ArmingBlocker(talos.ArmingInputKind.AXIS, 0, bad_index)


if __name__ == "__main__":
    unittest.main()
