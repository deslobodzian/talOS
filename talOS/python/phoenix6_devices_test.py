"""Wave 2 Phoenix 6 Python devices, ABI v46, and SimHardware tests."""

import math
import unittest

import talos
import talos.devices
from talos.testing import LedRequest, Sim, SimHardware

ROBOT_TOML = """
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.arm.sensors.cc]
type = "CANcoder"
can_id = 1
offset_rot = 0.2

[subsystems.arm.motors.shoulder]
type = "TalonFX"
can_id = 2
feedback = "FusedCANcoder"
feedback_sensor = "cc"
position_frame = "absolute"
soft_limits = true
reverse_limit_rot = -0.45
forward_limit_rot = 0.45
max_voltage = 10.0
max_velocity_rps = 80.0
foc = true
max_torque_current_a = 40.0

[subsystems.arm.motors.elbow]
type = "TalonFX"
can_id = 3
max_voltage = 10.0
max_velocity_rps = 60.0
foc = true
max_torque_current_a = 30.0

[subsystems.arm.motors.wrist]
type = "TalonFXS"
motor_arrangement = "minion_jst"
can_id = 4

[subsystems.arm.sensors.imu]
type = "Pigeon2"
can_id = 10
mount_pitch_rot = 0.04
mount_roll_rot = -0.02

[subsystems.arm.sensors.range]
type = "CANrange"
can_id = 11

[subsystems.arm.leds.strip]
type = "CANdle"
can_id = 20
led_count = 16
"""


class Phoenix6PythonDevicesTest(unittest.TestCase):
    # REQ-CONTRACT-14, REQ-SAFE-43
    def test_motor_closed_loop_torque_current_and_expo_modes(self):
        class Arm:
            def __init__(self, node):
                talos.allow_untargeted_outputs(node)
                self.shoulder = talos.Motor(node, "shoulder")
                self.elbow = talos.Motor(node, "elbow")
                self.wrist = talos.Motor(node, "wrist")
                self.op = None

            def update(self):
                if self.op is not None:
                    self.op(self)

        sim = Sim.from_toml(ROBOT_TOML)
        arm = sim.add(Arm, "arm")
        hw = SimHardware(sim)
        hw.ideal_motors()
        hw.enable()
        sim.step(0.02)

        # Unzeroed elbow holds position modes neutral; velocity torque works.
        arm.op = lambda a: a.elbow.set_position_torque_current(0.2, 5.0, 1)
        sim.step(0.02)
        self.assertEqual(hw.applied_motor("arm", "elbow").mode,
                         talos.Mode.NEUTRAL)

        arm.op = lambda a: a.elbow.set_velocity_torque_current(25.0, 6.0, 1)
        sim.step(0.02)
        req = hw.applied_motor("arm", "elbow")
        self.assertEqual(req.mode, talos.Mode.VELOCITY_TORQUE_CURRENT)
        self.assertEqual(req.demand, 25.0)
        self.assertEqual(req.ff_volts, 6.0)
        self.assertEqual(req.slot, 1)

        # All 4 position/expo modes drive on absolute-frame FusedCANcoder.
        cases = (
            (lambda a: a.shoulder.set_position_torque_current(0.25, 10.0, 1),
             talos.Mode.POSITION_TORQUE_CURRENT, 0.25, 10.0, 1),
            (lambda a: a.shoulder.set_motion_magic_torque_current(
                0.3, 45.0, 2),
             talos.Mode.MOTION_MAGIC_TORQUE_CURRENT, 0.3, 40.0, 2),
            (lambda a: a.shoulder.set_motion_magic_expo(0.35, 15.0, 0),
             talos.Mode.MOTION_MAGIC_EXPO, 0.35, 10.0, 0),
            (lambda a: a.shoulder.set_motion_magic_expo_torque_current(
                0.4, -12.0, 2),
             talos.Mode.MOTION_MAGIC_EXPO_TORQUE_CURRENT, 0.4, -12.0, 2),
        )
        for fn, mode, demand, ff, slot in cases:
            arm.op = fn
            sim.step(0.02)
            req = hw.applied_motor("arm", "shoulder")
            self.assertEqual((req.mode, req.demand, req.ff_volts, req.slot),
                             (mode, demand, ff, slot))
            self.assertAlmostEqual(arm.shoulder.position, demand, places=5)

        # Non-finite input neutralizes.
        arm.op = lambda a: a.shoulder.set_motion_magic_expo(math.nan, 0.0, 0)
        sim.step(0.02)
        self.assertEqual(hw.applied_motor("arm", "shoulder").mode,
                         talos.Mode.NEUTRAL)

        # TalonFXS refuses torque-current modes, raising TalosError.
        arm.op = lambda a: a.wrist.set_velocity_torque_current(10.0)
        with self.assertRaisesRegex(talos.TalosError, r"wrist.*TalonFX"):
            sim.step(0.02)

    # REQ-CONTRACT-14, REQ-DEV-47
    def test_gyro_pitch_roll_and_canrange_round_trip(self):
        class Sensors:
            def __init__(self, node):
                self.imu = talos.Gyro(node, "imu")
                self.range = talos.CANrange(node, "range")

        sim = Sim.from_toml(ROBOT_TOML)
        s = sim.add(Sensors, "arm")
        hw = SimHardware(sim)
        self.assertFalse(s.range.valid)
        self.assertEqual(s.imu.pitch, 0.0)
        self.assertEqual(s.imu.roll, 0.0)

        sim.step(0.02)
        self.assertAlmostEqual(s.imu.pitch, 0.04, places=5)
        self.assertAlmostEqual(s.imu.roll, -0.02, places=5)

        hw.set_gyro("arm", "imu", 0.5, 1.0)
        hw.set_gyro_attitude("arm", "imu", 0.15, -0.1)
        hw.set_canrange("arm", "range", 0.42, True, 5100.0, 0.005)
        sim.step(0.02)
        self.assertAlmostEqual(s.imu.yaw, 0.5, places=5)
        self.assertAlmostEqual(s.imu.pitch, 0.15, places=5)
        self.assertAlmostEqual(s.imu.roll, -0.1, places=5)
        self.assertTrue(s.range.valid)
        self.assertAlmostEqual(s.range.distance_m, 0.42, places=6)
        self.assertTrue(s.range.detected)
        self.assertAlmostEqual(s.range.signal_strength, 5100.0, places=2)
        self.assertAlmostEqual(s.range.distance_std_dev_m, 0.005, places=5)

        hw.set_connected("arm", "imu", False)
        hw.set_connected("arm", "range", False)
        sim.step(0.02)
        self.assertFalse(s.imu.connected)
        self.assertEqual(s.imu.pitch, 0.0)
        self.assertEqual(s.imu.roll, 0.0)
        self.assertFalse(s.range.valid)
        self.assertFalse(s.range.detected)
        self.assertEqual(s.range.distance_m, 0.0)
        self.assertEqual(s.range.signal_strength, 0.0)
        self.assertEqual(s.range.distance_std_dev_m, 0.0)

    # REQ-CONTRACT-14, REQ-SAFE-03, REQ-SAFE-06
    def test_candle_commands_validation_and_fail_closed(self):
        class Lights:
            def __init__(self, node):
                talos.allow_untargeted_outputs(node)
                self.strip = talos.CANdle(node, "strip")
                self.op = None

            def update(self):
                if self.op is not None:
                    self.op(self.strip)

        sim = Sim.from_toml(ROBOT_TOML)
        lights = sim.add(Lights, "arm")
        with self.assertRaisesRegex(talos.TalosError, r"'strip'"):
            lights.strip.set_off()
        with self.assertRaisesRegex(talos.TalosError, r"'strip'"):
            lights.strip.set_solid(1, 2, 3)
        with self.assertRaisesRegex(talos.TalosError, r"'strip'"):
            lights.strip.set_animation(talos.LedMode.RAINBOW)

        hw = SimHardware(sim)
        self.assertFalse(lights.strip.valid)
        sim.step(0.02)
        self.assertTrue(lights.strip.valid)

        # Disabled -> applied_led is OFF.
        lights.op = lambda s: s.set_solid(10, 20, 30, 40, 2, 6, 200)
        sim.step(0.02)
        self.assertEqual(hw.applied_led("arm", "strip").mode, talos.LedMode.OFF)

        # Enabled -> solid reaches raw and applied.
        hw.enable()
        sim.step(0.02)
        self.assertEqual(
            hw.applied_led("arm", "strip"),
            LedRequest(talos.LedMode.SOLID, 10, 20, 30, 40, 2, 6, 0.0, 200),
        )

        # Animation mode round-trips.
        lights.op = lambda s: s.set_animation(
            talos.LedMode.LARSON, 255, 0, 64, 0, 7.5, 8, 16, 180)
        sim.step(0.02)
        anim = hw.applied_led("arm", "strip")
        self.assertEqual(anim.mode, talos.LedMode.LARSON)
        self.assertEqual((anim.r, anim.g, anim.b, anim.w), (255, 0, 64, 0))
        self.assertEqual((anim.start_index, anim.count, anim.brightness),
                         (8, 16, 180))
        self.assertAlmostEqual(anim.rate_hz, 7.5, places=5)

        # Omitted tick neutralizes applied_led while raw keeps last.
        lights.op = None
        sim.step(0.02)
        self.assertEqual(hw.applied_led("arm", "strip").mode, talos.LedMode.OFF)
        self.assertEqual(hw.led("arm", "strip").mode, talos.LedMode.LARSON)

        # Out-of-bounds strip range and NaN rate fail closed to OFF.
        lights.op = lambda s: s.set_animation(
            talos.LedMode.STROBE, rate_hz=math.nan)
        sim.step(0.02)
        self.assertEqual(hw.applied_led("arm", "strip").mode, talos.LedMode.OFF)

        # Out-of-range uint8/uint16 arguments fail closed with ValueError.
        lights.op = lambda s: s.set_solid(256, 0, 0)
        with self.assertRaises(ValueError):
            sim.step(0.02)

        # Unknown LedMode raises TalosError.
        lights.op = lambda s: s.set_animation(99)
        with self.assertRaises(talos.TalosError):
            sim.step(0.02)

    # REQ-CONTRACT-14
    def test_dynamic_actions_reexports_preserved_after_split(self):
        for name in ("DynamicActions", "DynamicActionSpec", "DynamicUntilSpec",
                     "DynamicCompareOp"):
            self.assertIs(getattr(talos, name), getattr(talos.devices, name))


if __name__ == "__main__":
    unittest.main()
