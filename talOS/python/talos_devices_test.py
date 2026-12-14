"""Motor, sensor, PWM, digital output, and HardwareLink bindings through talos.testing.Sim."""

import ctypes
from datetime import timedelta
import math
import struct
import threading
import unittest

import talos
from talos import _abi
from talos.testing import Sim, SimHardware
from demo.Goal import Goal
from talOS.python.talos_test_support import ROBOT_TOML


class Lift:
    """One motion-magic motor, always asked for 1.5 rotations."""

    def __init__(self, node):
        self.node = node
        self.lift = talos.Motor(node, "lift")
        talos.allow_untargeted_outputs(node)
        self.enabled = None

    def update(self):
        self.enabled = talos.robot_enabled(self.node)
        self.lift.set_motion_magic(1.5, ff_volts=0.25, slot=2)


class DevicesTest(unittest.TestCase):
    def test_applied_output_accessors_propagate_device_errors(self):
        sim = Sim.from_toml(ROBOT_TOML)
        hw = SimHardware(sim)
        for accessor in (hw.applied_motor, hw.applied_digital_output,
                         hw.applied_pwm):
            with self.subTest(accessor=accessor.__name__):
                with self.assertRaises(talos.TalosError):
                    accessor("lift", "missing")

    # REQ-SAFE-03, REQ-SAFE-06: PwmOutput.set(0.0) is the centre pulse and
    # stop() no pulse (None), and set()/stop() outside update() raise naming
    # the device
    def test_pwm_stop_sends_no_pulse_and_set_zero_is_the_centre(self):
        class Servo:
            def __init__(self, node):
                talos.allow_untargeted_outputs(node)
                self.servo = talos.PwmOutput(node, "servo")
                self.stop = False

            def update(self):
                if self.stop:
                    self.servo.stop()
                else:
                    self.servo.set(0.0)

        sim = Sim.from_toml(ROBOT_TOML + """
[subsystems.lift.pwm_outputs.servo]
channel = 0
""")
        servo = sim.add(Servo, "lift")
        with self.assertRaisesRegex(talos.TalosError, r"'servo'"):
            servo.servo.set(0.5)
        with self.assertRaisesRegex(talos.TalosError, r"'servo'"):
            servo.servo.stop()
        hw = SimHardware(sim)
        hw.enable()
        sim.step(0.03)
        self.assertEqual(hw.pwm("lift", "servo"), 0.0)
        self.assertEqual(hw.applied_pwm("lift", "servo"), 0.0)
        servo.stop = True
        sim.step(0.03)
        self.assertIsNone(hw.pwm("lift", "servo"))
        self.assertIsNone(hw.applied_pwm("lift", "servo"))

    def test_signal_acquisition_times_preserve_unequal_ages(self):
        class Signals:
            def __init__(self, node):
                self.motor = talos.Motor(node, "lift")
                self.encoder = talos.CANcoder(node, "cc")
                self.gyro = talos.Gyro(node, "gyro")

        toml = ROBOT_TOML + """
[subsystems.lift.sensors.cc]
type = "CANcoder"
can_id = 2
[subsystems.lift.sensors.gyro]
type = "Pigeon2"
can_id = 3
"""
        sim = Sim.from_toml(toml)
        signals = sim.add(Signals, "lift")
        node = sim.node("lift")
        hw = SimHardware(sim)
        hw.set_gateway_clock(offset=2)
        hw.set_motor("lift", "lift", 3, 2, 1000, 3000)
        hw.set_cancoder("lift", "cc", 0.2, 0.3, 2000, 4000)
        hw.set_gyro("lift", "gyro", 0.75, -0.5, 5000, 6000)
        sim.step(0.02)
        self.assertIsNone(signals.motor.position_time)
        self.assertIsNone(signals.encoder.position_time)
        # Motor and CANcoder ages come from the State: known before the clock
        # mapping.
        self.assertEqual((signals.motor.position_age,
                          signals.motor.velocity_age), (1_000_000, 3_000_000))
        self.assertEqual((signals.encoder.position_age,
                          signals.encoder.velocity_age), (2_000_000, 4_000_000))
        sim.step(0.08)
        sampled = talos.hardware_sample_time_ns(node)
        self.assertIsInstance(sampled, int)
        self.assertFalse(talos.robot_enabled(node))
        for actual, age in (
                (signals.motor.position_time, 1000),
                (signals.motor.velocity_time, 3000),
                (signals.encoder.position_time, 2000),
                (signals.encoder.velocity_time, 4000),
                (signals.gyro.yaw_time, 5000),
                (signals.gyro.yaw_rate_time, 6000)):
            self.assertEqual(actual, sampled - age * 1000)
        # An unknown age invalidates the whole sample, as at the gateway.
        hw.set_motor("lift", "lift", 3, 2, 0xffffffff, 0)
        hw.set_cancoder("lift", "cc", 0.2, 0.3, 0, 0xffffffff)
        hw.set_gyro("lift", "gyro", 0.75, -0.5, 0xffffffff, 0)
        sim.step(0.02)
        self.assertFalse(signals.motor.connected)
        self.assertIsNone(signals.motor.velocity_time)
        self.assertIsNone(signals.motor.velocity_age)
        self.assertFalse(signals.encoder.connected)
        self.assertIsNone(signals.encoder.position_time)
        self.assertIsNone(signals.encoder.position_age)
        self.assertIsNone(signals.encoder.velocity_age)
        self.assertIsNone(signals.gyro.yaw_rate_time)
        hw.set_motor("lift", "lift", 3, 2, 1000, 3000)
        hw.set_cancoder("lift", "cc", 0.2, 0.3, 2000, 4000)
        hw.set_connected("lift", "lift", False)
        hw.set_connected("lift", "cc", False)
        sim.step(0.02)
        self.assertIsNone(signals.motor.velocity_time)
        self.assertIsNone(signals.encoder.position_age)
        self.assertIsNone(signals.encoder.velocity_age)
        hw.set_connected("lift", "cc", True)
        sim.step(0.02)
        self.assertEqual((signals.encoder.position_age,
                          signals.encoder.velocity_age), (2_000_000, 4_000_000))
        hw.close()
        sim.step(0.15)
        self.assertIsNone(signals.encoder.position_time)
        self.assertIsNone(signals.encoder.position_age)
        self.assertIsNone(signals.encoder.velocity_age)
        self.assertIsNone(signals.gyro.yaw_rate_time)

    # REQ-CONTRACT-34: before any valid sample, Motor, CANcoder, Encoder and
    # Gyro read 0.0; across disconnect and stale link, each holds its last
    # valid position/yaw through any rezero offset while rates and efforts
    # read 0.0 and connected is False.
    def test_invalid_and_stale_samples_hold_position_and_zero_rates(self):
        class Mech:
            def __init__(self, node):
                self.motor = talos.Motor(node, "lift")
                self.cc = talos.CANcoder(node, "cc")
                self.gyro = talos.Gyro(node, "gyro")
                self.enc = talos.Encoder(node, "enc")

        toml = ROBOT_TOML + """
[subsystems.lift.sensors.cc]
type = "CANcoder"
can_id = 2
[subsystems.lift.sensors.gyro]
type = "Pigeon2"
can_id = 3
[subsystems.lift.encoders.enc]
type = "DutyCycleEncoder"
dio = 2
"""
        sim = Sim.from_toml(toml)
        mech = sim.add(Mech, "lift")

        # Before first valid sample: disconnected and 0.0 across all reads.
        sim.step(0.02)
        self.assertFalse(mech.motor.connected)
        self.assertEqual(mech.motor.position, 0.0)
        self.assertEqual(mech.motor.velocity, 0.0)
        self.assertEqual(mech.motor.voltage, 0.0)
        self.assertEqual(mech.motor.current, 0.0)
        self.assertEqual(mech.motor.supply_current_a, 0.0)
        self.assertFalse(mech.cc.connected)
        self.assertEqual(mech.cc.position, 0.0)
        self.assertEqual(mech.cc.velocity, 0.0)
        self.assertFalse(mech.enc.connected)
        self.assertEqual(mech.enc.position, 0.0)
        self.assertEqual(mech.enc.velocity, 0.0)
        self.assertFalse(mech.gyro.connected)
        self.assertEqual(mech.gyro.yaw, 0.0)
        self.assertEqual(mech.gyro.yaw_rate, 0.0)

        # SimHardware.set_motor leaves MotorSample::voltage at 0.0; patch the
        # latest encoded /hw/state packet so the live sample carries 11.5 V
        # before disconnect and staleness (preventing a tautological 0.0 check).
        def publish_live_motor_voltage(expected_pos, expected_vel, voltage):
            packet_size = 1436
            wire = 4  # uint32_t size prefix in hardware::Packet
            buf = ctypes.create_string_buffer(packet_size)
            self.assertEqual(
                _abi.ok(_abi.lib.talos_sim_latest_raw(
                    sim._handle, b"/hw/state", buf, packet_size)), 1)
            raw = bytearray(buf.raw)
            (wire_size,) = struct.unpack_from("<I", raw, 0)
            self.assertGreaterEqual(wire_size, 78 + 37)
            self.assertLessEqual(wire_size, packet_size - wire)
            motor_count = raw[wire + 70]
            self.assertEqual(motor_count, 1)
            self.assertEqual(raw[wire + 78 + 2], 1)  # motors[0].valid
            pos, vel = struct.unpack_from("<dd", raw, wire + 78 + 3)
            self.assertAlmostEqual(pos, expected_pos)
            self.assertAlmostEqual(vel, expected_vel)
            (sample_time_us,) = struct.unpack_from("<Q", raw, wire + 24)
            (sequence,) = struct.unpack_from("<Q", raw, wire + 48)
            struct.pack_into("<Q", raw, wire + 24, sample_time_us + 1000)
            struct.pack_into("<Q", raw, wire + 48, sequence + 1)
            struct.pack_into("<h", raw, wire + 78 + 19, round(voltage * 1000))
            hw.lose_states(1)
            _abi.ok(_abi.lib.talos_sim_publish_raw(
                sim._handle, b"/hw/state", bytes(raw), packet_size))
            sim.step(0.01)

        # Valid sample + rezero Motor and Gyro.
        hw = SimHardware(sim)
        hw.set_motor("lift", "lift", 3.0, 2.0,
                     temperature_c=40.0, supply_current_a=18.0,
                     stator_current_a=30.0)
        hw.set_cancoder("lift", "cc", 0.2, 0.3)
        hw.set_gyro("lift", "gyro", 0.25, -0.5)
        hw.set_encoder("lift", "enc", 0.4, 0.6)
        sim.step(0.02)
        mech.motor.rezero(1.0)
        mech.gyro.rezero(0.0)
        self.assertTrue(mech.motor.zeroed)
        self.assertTrue(mech.gyro.zeroed)
        publish_live_motor_voltage(3.0, 2.0, 11.5)
        self.assertAlmostEqual(mech.motor.position, 1.0)
        self.assertAlmostEqual(mech.motor.velocity, 2.0)
        self.assertAlmostEqual(mech.motor.voltage, 11.5)
        self.assertAlmostEqual(mech.motor.current, 30.0)
        self.assertAlmostEqual(mech.motor.supply_current_a, 18.0)
        self.assertAlmostEqual(mech.gyro.yaw, 0.0)
        self.assertAlmostEqual(mech.gyro.yaw_rate, -0.5)
        self.assertAlmostEqual(mech.cc.position, 0.2)
        self.assertAlmostEqual(mech.enc.position, 0.4)

        # Disconnect every device: positions hold through rezero offsets;
        # rates and efforts read 0.0.
        for dev in ("lift", "cc", "gyro", "enc"):
            hw.set_connected("lift", dev, False)
        sim.step(0.02)
        self.assertFalse(mech.motor.connected)
        self.assertFalse(mech.cc.connected)
        self.assertFalse(mech.gyro.connected)
        self.assertFalse(mech.enc.connected)
        self.assertAlmostEqual(mech.motor.position, 1.0)
        self.assertAlmostEqual(mech.gyro.yaw, 0.0)
        self.assertAlmostEqual(mech.cc.position, 0.2)
        self.assertAlmostEqual(mech.enc.position, 0.4)
        self.assertEqual(mech.motor.velocity, 0.0)
        self.assertEqual(mech.motor.voltage, 0.0)
        self.assertEqual(mech.motor.current, 0.0)
        self.assertEqual(mech.motor.supply_current_a, 0.0)
        self.assertEqual(mech.cc.velocity, 0.0)
        self.assertEqual(mech.gyro.yaw_rate, 0.0)
        self.assertEqual(mech.enc.velocity, 0.0)

        # Reconnect with new live positions, then drop the link past
        # command_timeout_us (stale link).
        hw.set_motor("lift", "lift", 5.0, 2.0,
                     temperature_c=45.0, supply_current_a=18.0,
                     stator_current_a=30.0)
        hw.set_cancoder("lift", "cc", 0.35, 0.3)
        hw.set_gyro("lift", "gyro", 0.5, -0.5)
        hw.set_encoder("lift", "enc", 0.55, 0.6)
        for dev in ("lift", "cc", "gyro", "enc"):
            hw.set_connected("lift", dev, True)
        sim.step(0.02)
        publish_live_motor_voltage(5.0, 2.0, 11.5)
        self.assertAlmostEqual(mech.motor.position, 3.0)
        self.assertAlmostEqual(mech.motor.voltage, 11.5)
        self.assertAlmostEqual(mech.gyro.yaw, 0.25)

        hw.close()
        sim.step(0.15)
        self.assertFalse(mech.motor.connected)
        self.assertFalse(mech.cc.connected)
        self.assertFalse(mech.gyro.connected)
        self.assertFalse(mech.enc.connected)
        self.assertAlmostEqual(mech.motor.position, 3.0)
        self.assertAlmostEqual(mech.gyro.yaw, 0.25)
        self.assertAlmostEqual(mech.cc.position, 0.35)
        self.assertAlmostEqual(mech.enc.position, 0.55)
        self.assertEqual(mech.motor.velocity, 0.0)
        self.assertEqual(mech.motor.voltage, 0.0)
        self.assertEqual(mech.motor.current, 0.0)
        self.assertEqual(mech.motor.supply_current_a, 0.0)
        self.assertEqual(mech.cc.velocity, 0.0)
        self.assertEqual(mech.gyro.yaw_rate, 0.0)
        self.assertEqual(mech.enc.velocity, 0.0)

    def test_limit_switches_read_only_from_a_connected_sample(self):
        sim = Sim.from_toml(ROBOT_TOML)
        lift = sim.add(Lift, "lift").lift
        hw = SimHardware(sim)
        hw.set_limit_switches("lift", "lift", forward=True)
        sim.step(0.02)
        self.assertEqual((lift.forward_limit, lift.reverse_limit),
                         (True, False))
        hw.set_limit_switches("lift", "lift", reverse=True)
        sim.step(0.02)
        self.assertEqual((lift.forward_limit, lift.reverse_limit),
                         (False, True))
        hw.close()
        sim.step(0.15)  # past [robot] command_timeout_us
        self.assertFalse(lift.connected)
        self.assertFalse(lift.reverse_limit)

    # REQ-CONTRACT-14, REQ-OPS-20: Motor.hardware_index returns the motor's slot
    # in configured motor order matching /hw/status motor_fault_mask.
    def test_motor_hardware_index_matches_configured_order(self):
        toml = """
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.alpha.motors.first]
can_id = 1

[subsystems.beta.digital_inputs.beam]
dio = 0
[subsystems.beta.motors.second]
can_id = 2
[subsystems.beta.motors.third]
can_id = 3
"""

        class Alpha:
            def __init__(self, node):
                self.first = talos.Motor(node, "first")

        class Beta:
            def __init__(self, node):
                # Open a non-motor first and motors in reverse order so
                # per-node handle indices differ from hardware motor indices.
                self.beam = talos.DigitalInput(node, "beam")
                self.third = talos.Motor(node, "third")
                self.second = talos.Motor(node, "second")

        sim = Sim.from_toml(toml)
        alpha = sim.add(Alpha, "alpha")
        beta = sim.add(Beta, "beta")
        indices = (alpha.first.hardware_index, beta.second.hardware_index,
                   beta.third.hardware_index)
        self.assertEqual(set(indices), {0, 1, 2})
        self.assertNotEqual(beta.third.hardware_index, beta.third._index)
        sim.remove("alpha")
        with self.assertRaises(talos.TalosError):
            _ = alpha.first.hardware_index

    def test_neutral_when_disabled_and_requests_when_enabled(self):
        sim = Sim.from_toml(ROBOT_TOML)
        lift = sim.add(Lift, "lift")
        hw = SimHardware(sim)
        hw.set_motor("lift", "lift", 0.75, 0.0)
        sim.step(0.03)
        self.assertFalse(lift.enabled)
        self.assertEqual(hw.motor_request("lift", "lift").mode,
                         talos.Mode.NEUTRAL)
        self.assertTrue(lift.lift.connected)
        self.assertEqual(lift.lift.position, 0.75)

        lift.lift.rezero(0.75)  # a rotor frame: motion magic needs a zero
        hw.enable()
        sim.step(0.03)
        self.assertTrue(lift.enabled)
        self.assertEqual(hw.motor_request("lift", "lift"),
                         (talos.Mode.MOTION_MAGIC, 1.5, 0.25, 2))

    # REQ-SAFE-42: talos.allow_untargeted_outputs raises TalosError once the
    # node's event loop has started (after __init__ or inside update()).
    def test_allow_untargeted_outputs_after_loop_start_raises(self):
        class LateOptOut:
            def __init__(self, node):
                self.node = node
                self.lift = talos.Motor(node, "lift")
                self.opt_out_in_update = False

            def update(self):
                if self.opt_out_in_update:
                    talos.allow_untargeted_outputs(self.node)

        sim = Sim.from_toml(ROBOT_TOML)
        late = sim.add(LateOptOut, "lift")
        with self.assertRaises(talos.TalosError):
            talos.allow_untargeted_outputs(sim.node("lift"))
        late.opt_out_in_update = True
        with self.assertRaises(talos.TalosError):
            sim.step(0.02)

    # REQ-SAFE-06: every motor setter outside update() (every(), __init__,
    # callback, off-thread) raises TalosError naming the motor
    def test_motor_command_outside_update_raises(self):
        # The flush after each update() sends neutral for every motor that
        # update() did not set, so a command from every() would pulse.
        torque_toml = ROBOT_TOML.replace(
            "can_id = 1\n",
            "can_id = 1\nfoc = true\nmax_torque_current_a = 5.0\n")
        setters = (
            ("set_duty_cycle", lambda m: m.set_duty_cycle(0.5)),
            ("set_voltage", lambda m: m.set_voltage(6.0)),
            ("set_velocity", lambda m: m.set_velocity(10.0)),
            ("set_position", lambda m: m.set_position(1.0)),
            ("set_motion_magic", lambda m: m.set_motion_magic(1.0)),
            ("set_torque_current", lambda m: m.set_torque_current(2.0)),
            ("stop", lambda m: m.stop()),
        )
        for name, call in setters:
            with self.subTest(setter=name):
                class Pulser:
                    def __init__(self, node):
                        self.lift = talos.Motor(node, "lift")
                        node.every(0.02, lambda: call(self.lift))

                    def update(self):
                        pass

                sim = Sim.from_toml(torque_toml)
                sim.add(Pulser, "lift")
                with self.assertRaisesRegex(talos.TalosError, r"'lift'"):
                    sim.step(0.05)

    # REQ-SAFE-06: Motor, DigitalOutput and PwmOutput setters called from
    # __init__, a message callback, outside update(), or off the loop thread
    # raise TalosError naming the device
    def test_output_setters_in_init_callback_and_off_thread_raise(self):
        toml = ROBOT_TOML + """
[subsystems.lift.digital_outputs.led]
dio = 1
[subsystems.lift.pwm_outputs.servo]
channel = 0
"""
        init_cases = (
            ("motor", "'lift'",
             lambda n: talos.Motor(n, "lift").set_voltage(6.0)),
            ("led", "'led'",
             lambda n: talos.DigitalOutput(n, "led").set(True)),
            ("servo_set", "'servo'",
             lambda n: talos.PwmOutput(n, "servo").set(0.5)),
            ("servo_stop", "'servo'",
             lambda n: talos.PwmOutput(n, "servo").stop()),
        )
        for label, device, call in init_cases:
            with self.subTest(context="init", case=label):
                class Eager:
                    def __init__(self, node):
                        call(node)

                sim = Sim.from_toml(toml)
                with self.assertRaisesRegex(talos.TalosError, device):
                    sim.add(Eager, "lift")

        # Message callback on the loop thread, outside update().
        class Listener:
            def __init__(self, node):
                talos.allow_untargeted_outputs(node)
                self.led = talos.DigitalOutput(node, "led")
                node.subscribe(Goal, "/test/poke",
                               callback=lambda _: self.led.set(True))

            def update(self):
                pass

        sim = Sim.from_toml(toml)
        sim.add(Listener, "lift")
        sim.publish(Goal, "/test/poke", height_rot=0.0, enabled=True,
                    tick_count=1)
        with self.assertRaisesRegex(talos.TalosError, r"'led'"):
            sim.step(0.02)

        # Direct call outside update() on DigitalOutput.
        class Light:
            def __init__(self, node):
                self.led = talos.DigitalOutput(node, "led")

            def update(self):
                pass

        sim = Sim.from_toml(toml)
        light = sim.add(Light, "lift")
        with self.assertRaisesRegex(talos.TalosError, r"'led'"):
            light.led.set(True)

        # Off-thread setters while update() is running.
        class Threaded:
            def __init__(self, node):
                talos.allow_untargeted_outputs(node)
                self.lift = talos.Motor(node, "lift")
                self.led = talos.DigitalOutput(node, "led")
                self.servo = talos.PwmOutput(node, "servo")
                self.errors = {}

            def update(self):
                def worker():
                    for key, fn in (
                        ("lift", lambda: self.lift.set_voltage(1.0)),
                        ("led", lambda: self.led.set(True)),
                        ("servo_set", lambda: self.servo.set(0.5)),
                        ("servo_stop", lambda: self.servo.stop()),
                    ):
                        try:
                            fn()
                            self.errors[key] = None
                        except talos.TalosError as err:
                            self.errors[key] = str(err)

                thread = threading.Thread(target=worker)
                thread.start()
                thread.join()

        sim = Sim.from_toml(toml)
        threaded = sim.add(Threaded, "lift")
        sim.step(0.02)
        self.assertIn("'lift'", threaded.errors["lift"])
        self.assertIn("'led'", threaded.errors["led"])
        self.assertIn("'servo'", threaded.errors["servo_set"])
        self.assertIn("'servo'", threaded.errors["servo_stop"])

    # REQ-SAFE-43: set_torque_current reaches the request as stator amperes,
    # clamped to the motor's limit and counted, and on a motor whose config
    # lacks foc it raises naming the motor and the key
    def test_torque_current_clamps_and_needs_the_config(self):
        class Torquer:
            def __init__(self, node):
                talos.allow_untargeted_outputs(node)
                self.lift = talos.Motor(node, "lift")

            def update(self):
                self.lift.set_torque_current(8.0)

        sim = Sim.from_toml(ROBOT_TOML.replace(
            "can_id = 1\n",
            "can_id = 1\nfoc = true\nmax_torque_current_a = 5.0\n"))
        torquer = sim.add(Torquer, "lift")
        hw = SimHardware(sim)
        hw.enable()
        sim.step(0.03)
        self.assertEqual(hw.motor_request("lift", "lift"),
                         (talos.Mode.TORQUE_CURRENT, 5.0, 0.0, 0))
        self.assertGreater(torquer.lift.clamped_count, 0)

        sim = Sim.from_toml(ROBOT_TOML)
        sim.add(Torquer, "lift")
        with self.assertRaisesRegex(talos.TalosError, r"'lift'.*foc = true"):
            sim.step(0.03)

    def test_hardware_link_freshness_and_age(self):
        class Watcher:
            def __init__(self, node):
                self.link = talos.HardwareLink(node)

        sim = Sim.from_toml(ROBOT_TOML)
        watcher = sim.add(Watcher, "lift")
        link = watcher.link
        self.assertFalse(link.fresh())
        self.assertFalse(link.fresh(100))
        self.assertEqual(link.age, math.inf)
        self.assertIsNone(link.sample_time)
        hw = SimHardware(sim)
        sim.step(0.03)
        self.assertFalse(talos.robot_enabled(sim.node("lift")))
        self.assertTrue(link.fresh())
        self.assertIsInstance(link.age, float)
        self.assertGreaterEqual(link.age, 0)
        self.assertLess(link.age, 0.1)
        self.assertFalse(link.fresh(0))
        self.assertFalse(link.fresh(-0.01))
        self.assertFalse(link.fresh(timedelta(seconds=-0.01)))
        self.assertFalse(link.fresh(link.age))
        self.assertTrue(link.fresh(link.age + 1e-9))
        self.assertTrue(link.fresh(timedelta(seconds=1)))
        hw.close()
        sim.step(0.15)
        self.assertFalse(link.fresh())
        # A queued final state may drain after the publisher is gone.
        self.assertGreaterEqual(link.age, 0.1)
        self.assertTrue(link.fresh(1))
        self.assertFalse(link.fresh(timedelta(milliseconds=100)))


if __name__ == "__main__":
    unittest.main()
