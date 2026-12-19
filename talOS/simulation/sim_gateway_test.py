"""Integration: the simulator alone, with no launcher or robot graph.

Each case runs `//talOS/simulation:sim_gateway` as a child process: its
`--describe` output and flag validation, a run without a config, the
Driver Station and State datagrams it sends over loopback UDP for a config
the case writes itself, and its `/sim/state` RTMS publication under `--physics`.
"""

import json
import math
import mmap
import os
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from _posixshmem import shm_open, shm_unlink
from python.runfiles import runfiles
from talOS.build.udp_ports import udp_ports
from talOS.memory.shm_name import shm_name

# talOS/hardware/messages.h GatewayProgram::kSimGateway.
GATEWAY_PROGRAM_SIM_GATEWAY = 3

# talOS/rtms/rtms.h shared-memory ring header layout (version 10).
RTMS_MAGIC = 0x32534D54534F4C41
RTMS_VERSION = 10
RTMS_HEADER_BYTES = 4608
RTMS_WRITER_SEQ_OFFSET = 256

# geometry::OdometrySample (talOS/msgs/geometry.fbs): u64 sample_time_ns,
# Pose2d (x_m, y_m, yaw_rad), Twist2d (vx_mps, vy_mps, omega_radps).
ODOMETRY_SAMPLE_FORMAT = "<Qdddddd"
ODOMETRY_SAMPLE_BYTES = struct.calcsize(ODOMETRY_SAMPLE_FORMAT)

# sim::ChassisPose (talOS/hardware/sim.fbs): u64 sample_time_ns,
# x_m, y_m, z_m, roll_rad, pitch_rad, yaw_rad,
# vx_mps, vy_mps, vz_mps, wx_radps, wy_radps, wz_radps.
CHASSIS_POSE_FORMAT = "<Q12d"
CHASSIS_POSE_BYTES = struct.calcsize(CHASSIS_POSE_FORMAT)

SIM_STATE_TOPIC = "/sim/state"
SIM_CHASSIS_TOPIC = "/sim/state/chassis"
REGISTRY_TOPIC = "/talos_registry.7"


def binary():
    return runfiles.Create().Rlocation(os.environ["SIM_GATEWAY"])


def _unlink_shm(topic, namespace):
    try:
        shm_unlink(shm_name(topic, namespace))
    except FileNotFoundError:
        pass


def _isolated_env(test_case, namespace):
    test_case.addCleanup(_unlink_shm, SIM_STATE_TOPIC, namespace)
    test_case.addCleanup(_unlink_shm, SIM_CHASSIS_TOPIC, namespace)
    test_case.addCleanup(_unlink_shm, REGISTRY_TOPIC, namespace)
    env = os.environ.copy()
    env["TALOS_SHM_NAMESPACE"] = namespace
    return env


# talOS/hardware/messages.cc v14 State wire layout (after 40-byte frame header).
FRAME_HEADER_BYTES = 40
STATE_COUNTS_OFFSET = FRAME_HEADER_BYTES + 70
STATE_BASE_BYTES = 78  # 70-byte fixed header + 8 u8 device counts
MOTOR_SAMPLE_BYTES = 37
MOTOR_POS_AGE_OFFSET = 23
MOTOR_VEL_AGE_OFFSET = 26
SENSOR_SAMPLE_BYTES = 29
DIGITAL_SAMPLE_BYTES = 3


def _unpack_u24(buf, offset):
    return buf[offset] | (buf[offset + 1] << 8) | (buf[offset + 2] << 16)


def _decode_state_build(packet):
    """Return (revision, program, dirty) from a State frame (type 20)."""
    return struct.unpack_from("<QBB", packet, 40 + 56)


class _RtmsRingView:
    """Read-only view of a live RTMS shared-memory segment."""

    def __init__(self, mm):
        self._mm = mm
        (self.magic, self.version, self.segment_id, self.total_bytes,
         self.slots, self.message_bytes, self.message_alignment,
         self.data_offset, self.slot_stride, self.schema_hash) = (
             struct.unpack_from("<10Q", mm, 0))
        self.schema_name = mm[80:208].split(b"\0", 1)[0].decode("ascii")

    def writer_sequence(self):
        return struct.unpack_from("<Q", self._mm, RTMS_WRITER_SEQ_OFFSET)[0]

    def read_odometry(self, seq):
        slot_index = seq & (self.slots - 1)
        offset = self.data_offset + slot_index * self.slot_stride
        return struct.unpack_from(ODOMETRY_SAMPLE_FORMAT, self._mm, offset)

    def read_chassis_pose(self, seq):
        slot_index = seq & (self.slots - 1)
        offset = self.data_offset + slot_index * self.slot_stride
        return struct.unpack_from(CHASSIS_POSE_FORMAT, self._mm, offset)

    def close(self):
        self._mm.close()


def _try_open_rtms_readonly(topic, namespace):
    """Map an existing initialized RTMS segment read-only, or return None."""
    try:
        fd = shm_open(shm_name(topic, namespace), os.O_RDONLY, 0)
    except FileNotFoundError:
        return None
    try:
        size = os.fstat(fd).st_size
        if size < RTMS_HEADER_BYTES:
            return None
        mm = mmap.mmap(fd, size, mmap.MAP_SHARED, mmap.PROT_READ)
    finally:
        os.close(fd)
    magic = struct.unpack_from("<Q", mm, 0)[0]
    if magic != RTMS_MAGIC:
        mm.close()
        return None
    view = _RtmsRingView(mm)
    if size < view.total_bytes:
        view.close()
        return None
    return view


class SimGatewayStartup(unittest.TestCase):
    # REQ-DEV-53
    def test_physics_truth_message_preserves_wire_size(self):
        proc = subprocess.run(
            [str(binary()), "--describe", "--physics"], capture_output=True,
            text=True, timeout=30)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        sources = json.loads(proc.stdout)["sources"]
        self.assertEqual(sources[0]["name"], SIM_STATE_TOPIC)
        self.assertEqual(sources[0]["message_bytes"], 56)
        self.assertEqual(sources[1]["name"], SIM_CHASSIS_TOPIC)
        self.assertEqual(sources[1]["message_bytes"], CHASSIS_POSE_BYTES)
        self.assertEqual(sources[1]["schema"], "sim.ChassisPose")

    # REQ-DEV-31
    def test_config_alone_sets_ports_and_devices(self):
        """With --config and no port flag, the gateway sends State to
        [robot] local_port and answers a clock probe sent to [robot]
        controller_port, and its State carries exactly the config's
        devices, from every subsystem and of each kind, and no other."""
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(0.1)
            gateway_port, _ = udp_ports()
            config = Path(tmp) / "robot.toml"
            config.write_text(
                '[robot]\nname = "config_ports_test"\nperiod_us = 5000\n'
                'controller_address = "127.0.0.1"\n'
                f'controller_port = {gateway_port}\n'
                f'local_port = {receiver.getsockname()[1]}\n'
                '[subsystems.arm.motors.shoulder]\ncan_id = 1\n'
                '[subsystems.arm.sensors.angle]\n'
                'type = "CANcoder"\ncan_id = 2\n'
                '[subsystems.arm.digital_inputs.home]\ndio = 0\n'
                '[subsystems.roller.motors.wheel]\ncan_id = 3\n'
                '[subsystems.roller.pwm_outputs.light]\nchannel = 0\n',
                encoding="utf-8")
            with subprocess.Popen(
                    [str(binary()), "--config", str(config),
                     "--duration-s", "0.3"],
                    env=_isolated_env(self, tmp),
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True) as proc:
                counts = None
                probe_echoed = False
                probe_time_us = 424242
                try:
                    # At most 100 receive timeouts of 0.1 s: bounds a hang.
                    for _ in range(100):
                        if probe_echoed:
                            break
                        try:
                            packet = receiver.recv(4096)
                        except socket.timeout:
                            if proc.poll() is not None:
                                break
                            continue
                        if struct.unpack_from("<H", packet, 12)[0] != 20:
                            continue
                        # The State's eight u8 counts after the 40-byte frame
                        # header: motors, sensors, digital inputs, digital
                        # outputs, analog inputs, encoders, PWM, LEDs.
                        counts = struct.unpack_from(
                            "<8B", packet, STATE_COUNTS_OFFSET)
                        # State's sixth u64 echoes the last clock probe's
                        # send time (talOS/hardware/messages.h).
                        echoed = struct.unpack_from("<Q", packet, 40 + 40)[0]
                        probe_echoed = echoed == probe_time_us
                        # A ClockProbe (type 25, empty), from the gateway's
                        # one peer address, to the config's controller_port.
                        receiver.sendto(
                            packet[:12] + struct.pack("<HHQQII", 25, 0, 1,
                                                      probe_time_us, 0, 0),
                            ("127.0.0.1", gateway_port))
                    stdout, stderr = proc.communicate(timeout=5)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()
                self.assertEqual(proc.returncode, 0, stdout + stderr)
                self.assertEqual(counts, (2, 1, 1, 0, 0, 0, 1, 0),
                                 stdout + stderr)
                self.assertTrue(probe_echoed, stdout + stderr)

    # REQ-CONTRACT-30, REQ-RT-13
    def test_scheduled_modes_and_generations(self):
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            config = Path(tmp) / "robot.toml"
            config.write_text(
                '[robot]\nname = "schedule_test"\nperiod_us = 5000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.test.motors.motor]\ncan_id = 1\n',
                encoding="utf-8")
            # Ephemeral ports: the default 5802/5803 belong to whatever
            # session or test is already running on the host.
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(0.1)
            gateway_port, _ = udp_ports()
            with subprocess.Popen(
                    [str(binary()), "--config", str(config),
                     "--port", str(gateway_port),
                     "--remote-port", str(receiver.getsockname()[1]),
                     "--mode-schedule", "disabled:0.1,auto:0.2,teleop:0.2",
                     "--joystick-schedule",
                     "0:axes=0,0,0;buttons=0;pov=-1|"
                     "0.3:axes=0,-0.5,0;buttons=5;pov=90",
                     "--duration-s", "0.6", "--alliance", "red"],
                    env=_isolated_env(self, tmp),
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True) as proc:
                phases = []
                joystick_samples = []
                boots = set()
                state_builds = set()
                previous_sample = None
                deadline = time.monotonic() + 10
                try:
                    while time.monotonic() < deadline:
                        try:
                            packet = receiver.recv(2048)
                        except socket.timeout:
                            if proc.poll() is not None:
                                break
                            continue
                        # Protocol v2: 40-byte frame header; DS payload begins
                        # with sample time, mode generation, boot id, flags,
                        # alliance.
                        frame_type = struct.unpack_from("<H", packet, 12)[0]
                        if frame_type == 20:
                            state_builds.add(_decode_state_build(packet))
                            continue
                        if frame_type != 24:
                            continue
                        sample, generation, boot, flags, alliance = (
                            struct.unpack_from("<QQQIB", packet, 40))
                        # The gateway's random boot id (odd), one per run.
                        self.assertEqual(boot & 1, 1)
                        boots.add(boot)
                        # Empty FMS strings end at byte 40. Joystick axes and
                        # POVs are variable-length, not native struct arrays.
                        connected, axes, buttons, povs, mask = struct.unpack_from(
                            "<BBBBI", packet, 40 + 40)
                        axis = struct.unpack_from("<f", packet, 40 + 52)[0]
                        pov = struct.unpack_from("<h", packet, 40 + 60)[0]
                        joystick_samples.append(
                            (connected, axes, buttons, povs, mask, axis, pov))
                        self.assertEqual(alliance, 1)
                        self.assertGreater(generation, 0)
                        self.assertLessEqual(generation, sample)
                        if not phases or phases[-1][0] != flags:
                            # A new mode goes out on the tick that observes
                            # it, not at the next 20 ms slot.
                            self.assertEqual(generation, sample)
                            phases.append((flags, generation))
                        else:
                            self.assertEqual(phases[-1][1], generation)
                            self.assertGreaterEqual(sample - previous_sample,
                                                    20000)
                        previous_sample = sample
                    stdout, stderr = proc.communicate(timeout=5)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()
                self.assertEqual(proc.returncode, 0, stdout + stderr)
                self.assertEqual(state_builds,
                                 {(0, GATEWAY_PROGRAM_SIM_GATEWAY, 0)})
                self.assertEqual([flags for flags, _ in phases], [1, 13, 21])
                self.assertEqual(len(boots), 1)
                generations = [generation for _, generation in phases]
                self.assertEqual(generations, sorted(set(generations)))
                self.assertIn((1, 3, 32, 1, 5, -0.5, 90), joystick_samples)

    # REQ-DEV-10
    def test_physics_home_switches_read_from_the_config(self):
        """[digital_inputs.*] sim_motor binds a home switch in --physics: with
        the lift motor at rest at 0 rotations, a switch closed at or below
        -0.1 reads open (true, normally open) and one closed at or below 0.1
        reads closed (false); closed_above and closed_reads apply; an input
        with no sim_motor reads false."""
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            config = Path(tmp) / "robot.toml"
            config.write_text(
                '[robot]\nname = "home_switch_test"\nperiod_us = 5000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.test.motors.lift]\ncan_id = 1\n'
                '[subsystems.test.digital_inputs]\n'
                'a_away = { dio = 0, sim_motor = "lift", '
                'sim_closed_at_rot = -0.1 }\n'
                'b_at = { dio = 1, sim_motor = "lift", '
                'sim_closed_at_rot = 0.1 }\n'
                'c_above = { dio = 2, sim_motor = "lift", '
                'sim_closed_at_rot = -0.1, sim_closed_above = true, '
                'sim_closed_reads = true }\n'
                'd_unbound = { dio = 3 }\n',
                encoding="utf-8")
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(0.1)
            gateway_port, _ = udp_ports()
            with subprocess.Popen(
                    [str(binary()), "--config", str(config), "--physics",
                     "--port", str(gateway_port),
                     "--remote-port", str(receiver.getsockname()[1]),
                     "--duration-s", "0.3"],
                    env=_isolated_env(self, tmp),
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True) as proc:
                inputs = None
                deadline = time.monotonic() + 10
                try:
                    while inputs is None and time.monotonic() < deadline:
                        try:
                            packet = receiver.recv(4096)
                        except socket.timeout:
                            if proc.poll() is not None:
                                break
                            continue
                        if struct.unpack_from("<H", packet, 12)[0] != 20:
                            continue
                        # talOS/hardware/messages.cc Encode(State): a 78-byte
                        # base after the 40-byte frame header, whose u8 counts
                        # start at 70; 37 bytes per motor; then (id, flags)
                        # per digital input (bit 0 = valid, bit 1 = value).
                        motors, sensors, digital_inputs = struct.unpack_from(
                            "<BBB", packet, STATE_COUNTS_OFFSET)
                        self.assertEqual((motors, sensors), (1, 0))
                        offset = (FRAME_HEADER_BYTES + STATE_BASE_BYTES
                                  + MOTOR_SAMPLE_BYTES * motors)
                        inputs = []
                        for i in range(digital_inputs):
                            d_id, d_flags = struct.unpack_from(
                                "<HB", packet,
                                offset + DIGITAL_SAMPLE_BYTES * i)
                            inputs.append((d_id, bool(d_flags & 1),
                                           bool(d_flags & 2)))
                    stdout, stderr = proc.communicate(timeout=5)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()
                self.assertEqual(proc.returncode, 0, stdout + stderr)
                # Logical ids follow the sorted device names (a..d, then lift).
                self.assertEqual(inputs, [(1, True, True), (2, True, False),
                                          (3, True, True), (4, True, False)])

    # REQ-DEV-05, REQ-DEV-23
    def test_physics_reads_simulation_geometry_from_config(self):
        """[simulation] wheel_radius_m and [[simulation.swerve_modules]] in an
        overlay config drive sim_gateway --physics chassis motion, overriding
        both the 0.0508 m default radius and ±0.30 m name inference."""
        wheel_radius_m = 0.08
        x_m = 0.40
        y_m = 0.25
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as peer:
            base = Path(tmp) / "robot.toml"
            base.write_text(
                '[robot]\nname = "sim_geometry_test"\nperiod_us = 5000\n'
                'command_timeout_us = 100000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.drive.motors]\n'
                'back_left_drive = { can_id = 1 }\n'
                'back_left_steer = { can_id = 2 }\n'
                'back_right_drive = { can_id = 3 }\n'
                'back_right_steer = { can_id = 4 }\n'
                'front_left_drive = { can_id = 5 }\n'
                'front_left_steer = { can_id = 6 }\n'
                'front_right_drive = { can_id = 7 }\n'
                'front_right_steer = { can_id = 8 }\n'
                '[subsystems.drive.sensors.imu]\n'
                'type = "Pigeon2"\ncan_id = 9\n',
                encoding="utf-8")
            overlay = Path(tmp) / "robot_sim.toml"
            overlay.write_text(
                'include = "robot.toml"\n'
                '[simulation]\n'
                f'wheel_radius_m = {wheel_radius_m}\n'
                '[[simulation.swerve_modules]]\n'
                'drive = "front_left_drive"\nsteer = "front_left_steer"\n'
                f'x_m = {x_m}\ny_m = {y_m}\n'
                '[[simulation.swerve_modules]]\n'
                'drive = "front_right_drive"\nsteer = "front_right_steer"\n'
                f'x_m = {x_m}\ny_m = {-y_m}\n'
                '[[simulation.swerve_modules]]\n'
                'drive = "back_left_drive"\nsteer = "back_left_steer"\n'
                f'x_m = {-x_m}\ny_m = {y_m}\n'
                '[[simulation.swerve_modules]]\n'
                'drive = "back_right_drive"\nsteer = "back_right_steer"\n'
                f'x_m = {-x_m}\ny_m = {-y_m}\n',
                encoding="utf-8")
            peer.bind(("127.0.0.1", 0))
            peer.settimeout(0.1)
            gateway_port, _ = udp_ports()
            # Sorted device names assign logical ids:
            # 1: back_left_drive, 2: back_left_steer, 3: back_right_drive,
            # 4: back_right_steer, 5: front_left_drive, 6: front_left_steer,
            # 7: front_right_drive, 8: front_right_steer, 9: imu.
            # With all steer angles at 0, driving right wheels (+y = -0.25)
            # forward and left wheels (+y = +0.25) backward produces pure CCW
            # rotation whose ratio yaw_rate_rps / drive_rps equals
            # (y_m / (x_m^2 + y_m^2)) * wheel_radius_m.
            motor_demands = [
                (1, 1, -0.15), (2, 0, 0.0),
                (3, 1, 0.15), (4, 0, 0.0),
                (5, 1, -0.15), (6, 0, 0.0),
                (7, 1, 0.15), (8, 0, 0.0),
            ]
            with subprocess.Popen(
                    [str(binary()), "--config", str(overlay), "--physics",
                     "--port", str(gateway_port),
                     "--remote-port", str(peer.getsockname()[1]),
                     "--duration-s", "0.4"],
                    env=_isolated_env(self, tmp),
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True) as proc:
                cmd_seq = 0
                observed = None
                try:
                    for _ in range(100):
                        try:
                            packet = peer.recv(4096)
                        except socket.timeout:
                            if proc.poll() is not None:
                                break
                            continue
                        if struct.unpack_from("<H", packet, 12)[0] != 20:
                            continue
                        config_id, boot_id, epoch, sample_time_us = (
                            struct.unpack_from("<QQQQ", packet, 40))
                        motors, sensors = struct.unpack_from(
                            "<BB", packet, STATE_COUNTS_OFFSET)
                        self.assertEqual((motors, sensors), (8, 1))
                        # Motor index 2 is back_right_drive (id 3, +0.15 duty).
                        m_off = (FRAME_HEADER_BYTES + STATE_BASE_BYTES
                                 + MOTOR_SAMPLE_BYTES * 2)
                        _, _, _, drive_vel_rps = struct.unpack_from(
                            "<HBdd", packet, m_off)
                        s_off = (FRAME_HEADER_BYTES + STATE_BASE_BYTES
                                 + MOTOR_SAMPLE_BYTES * motors)
                        _, _, _, pigeon_vel_rps = struct.unpack_from(
                            "<HBdf", packet, s_off)
                        if drive_vel_rps > 1.0:
                            observed = (drive_vel_rps, pigeon_vel_rps)
                        cmd_seq += 1
                        payload = bytearray(struct.pack(
                            "<QQQQHHHH", config_id, boot_id, epoch,
                            sample_time_us, len(motor_demands), 0, 0, 0))
                        for motor_id, mode, demand in motor_demands:
                            payload += struct.pack(
                                "<HBBdd", motor_id, mode, 0, demand, 0.0)
                        frame = (
                            packet[:12]
                            + struct.pack("<HHQQII", 21, 0, cmd_seq,
                                          sample_time_us, len(payload), 0)
                            + payload
                        )
                        peer.sendto(frame, ("127.0.0.1", gateway_port))
                    stdout, stderr = proc.communicate(timeout=5)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()
                self.assertEqual(proc.returncode, 0, stdout + stderr)
                self.assertIsNotNone(
                    observed, "drive motor never accelerated under commands")
                drive_vel_rps, pigeon_vel_rps = observed
                expected_ratio = (y_m / (x_m * x_m + y_m * y_m)) * wheel_radius_m
                self.assertAlmostEqual(
                    pigeon_vel_rps / drive_vel_rps, expected_ratio, places=5)

    # REQ-DEV-05, REQ-DEV-10
    def test_physics_reads_battery_chassis_and_mechanisms_from_config(self):
        """[simulation.battery], [simulation.chassis], and
        [[simulation.mechanisms]] in an overlay config drive sim_gateway
        --physics end-to-end: State.health.battery_v reflects resting and
        under-load sag, flywheel inertia limits spin-up well below legacy 50 ms
        lag, and chassis mass/traction limits yaw rate with physical wheel
        slip."""
        wheel_radius_m = 0.0508
        y_m = 0.30
        nominal_v = 12.6
        r_int_ohm = 0.03
        base_current_a = 5.0
        expected_resting_v = nominal_v - r_int_ohm * base_current_a
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as peer:
            base = Path(tmp) / "robot.toml"
            base.write_text(
                '[robot]\nname = "sim_physics_models_test"\nperiod_us = 5000\n'
                'command_timeout_us = 100000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.sim.motors]\n'
                'flywheel = { can_id = 1, stator_limit_a = 40.0, '
                'supply_limit_a = 40.0 }\n'
                'left_drive = { can_id = 2, sensor_to_mechanism_ratio = 6.0, '
                'stator_limit_a = 80.0, supply_limit_a = 60.0 }\n'
                'left_steer = { can_id = 3 }\n'
                'right_drive = { can_id = 4, sensor_to_mechanism_ratio = 6.0, '
                'stator_limit_a = 80.0, supply_limit_a = 60.0 }\n'
                'right_steer = { can_id = 5 }\n'
                '[subsystems.sim.sensors.imu]\n'
                'type = "Pigeon2"\ncan_id = 6\n',
                encoding="utf-8")
            overlay = Path(tmp) / "robot_sim.toml"
            overlay.write_text(
                'include = "robot.toml"\n'
                '[simulation]\n'
                f'wheel_radius_m = {wheel_radius_m}\n'
                '[simulation.battery]\n'
                f'nominal_voltage_v = {nominal_v}\n'
                f'internal_resistance_ohm = {r_int_ohm}\n'
                f'base_current_a = {base_current_a}\n'
                'brownout_voltage_v = 6.75\n'
                '[simulation.chassis]\n'
                'mass_kg = 60.0\n'
                'moment_of_inertia_kg_m2 = 6.0\n'
                'traction_coefficient = 0.3\n'
                '[[simulation.swerve_modules]]\n'
                'drive = "left_drive"\nsteer = "left_steer"\n'
                f'x_m = 0.0\ny_m = {y_m}\n'
                '[[simulation.swerve_modules]]\n'
                'drive = "right_drive"\nsteer = "right_steer"\n'
                f'x_m = 0.0\ny_m = {-y_m}\n'
                '[[simulation.mechanisms]]\n'
                'motor = "flywheel"\n'
                'inertia_kg_m2 = 0.05\n'
                'load = "flywheel"\n'
                'viscous_damping_nm_per_radps = 0.001\n',
                encoding="utf-8")
            peer.bind(("127.0.0.1", 0))
            peer.settimeout(0.1)
            gateway_port, _ = udp_ports()
            with subprocess.Popen(
                    [str(binary()), "--config", str(overlay), "--physics",
                     "--port", str(gateway_port),
                     "--remote-port", str(peer.getsockname()[1]),
                     "--duration-s", "0.5"],
                    env=_isolated_env(self, tmp),
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True) as proc:
                cmd_seq = 0
                resting_v = None
                min_battery_v = None
                first_cmd_sample_us = None
                final_sample = None
                try:
                    for _ in range(150):
                        try:
                            packet = peer.recv(4096)
                        except socket.timeout:
                            if proc.poll() is not None:
                                break
                            continue
                        if struct.unpack_from("<H", packet, 12)[0] != 20:
                            continue
                        (config_id, boot_id, epoch, sample_time_us,
                         last_cmd_seq) = struct.unpack_from(
                             "<QQQQQ", packet, 40)
                        motors, sensors = struct.unpack_from(
                            "<BB", packet, STATE_COUNTS_OFFSET)
                        self.assertEqual((motors, sensors), (5, 1))
                        # Motor order is alphabetical: flywheel(0),
                        # left_drive(1), left_steer(2), right_drive(3),
                        # right_steer(4).
                        motor_ids = []
                        motor_vels = []
                        for i in range(motors):
                            m_off = (FRAME_HEADER_BYTES + STATE_BASE_BYTES
                                     + MOTOR_SAMPLE_BYTES * i)
                            m_id, _, _, vel_rps = struct.unpack_from(
                                "<HBdd", packet, m_off)
                            motor_ids.append(m_id)
                            motor_vels.append(vel_rps)
                        s_off = (FRAME_HEADER_BYTES + STATE_BASE_BYTES
                                 + MOTOR_SAMPLE_BYTES * motors)
                        _, _, _, pigeon_vel_rps = struct.unpack_from(
                            "<HBdf", packet, s_off)
                        health_off = s_off + SENSOR_SAMPLE_BYTES * sensors
                        health_valid, battery_v, _ = struct.unpack_from(
                            "<?d?", packet, health_off)
                        self.assertTrue(health_valid)
                        if last_cmd_seq == 0 and resting_v is None:
                            resting_v = battery_v
                        if last_cmd_seq > 0:
                            if first_cmd_sample_us is None:
                                first_cmd_sample_us = sample_time_us
                            if min_battery_v is None or battery_v < min_battery_v:
                                min_battery_v = battery_v
                            driven_s = (sample_time_us - first_cmd_sample_us) * 1e-6
                            if driven_s >= 0.15:
                                final_sample = (
                                    driven_s, motor_vels[0], motor_vels[3],
                                    pigeon_vel_rps)
                                break
                        # Drive flywheel at +1.0 duty and rotate chassis CCW
                        # (left_drive = -1.0, right_drive = +1.0, steer = 0).
                        demands = [
                            (motor_ids[0], 1, 1.0),
                            (motor_ids[1], 1, -1.0),
                            (motor_ids[2], 0, 0.0),
                            (motor_ids[3], 1, 1.0),
                            (motor_ids[4], 0, 0.0),
                        ]
                        cmd_seq += 1
                        payload = bytearray(struct.pack(
                            "<QQQQHHHH", config_id, boot_id, epoch,
                            sample_time_us, len(demands), 0, 0, 0))
                        for motor_id, mode, demand in demands:
                            payload += struct.pack(
                                "<HBBdd", motor_id, mode, 0, demand, 0.0)
                        frame = (
                            packet[:12]
                            + struct.pack("<HHQQII", 21, 0, cmd_seq,
                                          sample_time_us, len(payload), 0)
                            + payload
                        )
                        peer.sendto(frame, ("127.0.0.1", gateway_port))
                    stdout, stderr = proc.communicate(timeout=5)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()
                self.assertEqual(proc.returncode, 0, stdout + stderr)
                self.assertIsNotNone(resting_v)
                self.assertAlmostEqual(resting_v, expected_resting_v, places=5)
                self.assertIsNotNone(min_battery_v)
                self.assertLess(
                    min_battery_v, expected_resting_v - 0.3,
                    f"expected battery sag under load below {expected_resting_v - 0.3:.2f} V, got {min_battery_v:.3f} V")
                self.assertIsNotNone(
                    final_sample, "gateway did not reach 0.15 s of driven ticks")
                driven_s, flywheel_vel_rps, drive_vel_rps, pigeon_vel_rps = final_sample
                # Flywheel spin-up is current-limited by J = 0.05 kg*m^2 and
                # 40 A stator limit (~2.47 rps/s), orders of magnitude slower
                # than legacy 50 ms first-order lag (> 40 rps/s).
                self.assertGreater(flywheel_vel_rps, 0.15)
                self.assertLess(flywheel_vel_rps / driven_s, 4.0)
                # Chassis mass/MOI/traction limits yaw rate and causes physical
                # wheel slip (pigeon yaw rate well below rigid kinematic ratio
                # drive_vel_rps * wheel_radius_m / y_m).
                self.assertGreater(drive_vel_rps, 5.0)
                self.assertGreater(pigeon_vel_rps, 0.05)
                kinematic_yaw_rps = drive_vel_rps * (wheel_radius_m / y_m)
                self.assertLess(
                    pigeon_vel_rps, 0.5 * kinematic_yaw_rps,
                    f"expected traction-limited wheel slip: pigeon={pigeon_vel_rps:.3f} rps vs kinematic={kinematic_yaw_rps:.3f} rps")
                # Theoretical traction-limited angular acceleration ceiling is
                # (2 * mu * m * g / 2 * y_m / MOI) / (2*pi) ~= 1.405 rps/s.
                self.assertLess(pigeon_vel_rps / driven_s, 1.8)

    # REQ-DEV-05, REQ-DEV-31
    def test_pause_realigns_ticks_on_node_clock_without_catchup_burst(self):
        """After a host pause (SIGSTOP/SIGCONT), sim_gateway drops missed
        deadlines and aligns the next tick to end + period_us instead of firing
        a zero-sleep UDP burst; State and Driver Station sample timestamps use
        the node clock (Poller::now())."""
        period_us = 10000
        node_clock = (
            time.CLOCK_MONOTONIC_RAW
            if sys.platform == "darwin"
            else time.CLOCK_MONOTONIC
        )
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            config = Path(tmp) / "robot.toml"
            config.write_text(
                f'[robot]\nname = "pause_test"\nperiod_us = {period_us}\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.test.motors.motor]\ncan_id = 1\n',
                encoding="utf-8")
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(0.1)
            gateway_port, _ = udp_ports()
            before_us = time.clock_gettime_ns(node_clock) // 1000
            with subprocess.Popen(
                    [str(binary()), "--config", str(config),
                     "--port", str(gateway_port),
                     "--remote-port", str(receiver.getsockname()[1]),
                     "--duration-s", "0.5"],
                    env=_isolated_env(self, tmp),
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True) as proc:
                state_samples = []
                ds_samples = []
                paused = False
                try:
                    for _ in range(200):
                        try:
                            packet = receiver.recv(4096)
                        except socket.timeout:
                            if proc.poll() is not None:
                                break
                            continue
                        frame_type = struct.unpack_from("<H", packet, 12)[0]
                        if frame_type == 20:
                            sample_us = struct.unpack_from("<Q", packet, 40 + 24)[0]
                            state_samples.append(sample_us)
                            if not paused and len(state_samples) >= 3:
                                paused = True
                                os.kill(proc.pid, signal.SIGSTOP)
                                # Drain any in-flight datagram, then wait out
                                # 150 ms of UDP silence while SIGSTOPped.
                                receiver.settimeout(0.15)
                                while True:
                                    try:
                                        in_flight = receiver.recv(4096)
                                    except socket.timeout:
                                        break
                                    ft = struct.unpack_from("<H", in_flight, 12)[0]
                                    if ft == 20:
                                        state_samples.append(
                                            struct.unpack_from("<Q", in_flight, 40 + 24)[0]
                                        )
                                    elif ft == 24:
                                        ds_samples.append(
                                            struct.unpack_from("<Q", in_flight, 40)[0]
                                        )
                                receiver.settimeout(0.1)
                                os.kill(proc.pid, signal.SIGCONT)
                        elif frame_type == 24:
                            sample_us = struct.unpack_from("<Q", packet, 40)[0]
                            ds_samples.append(sample_us)
                    stdout, stderr = proc.communicate(timeout=5)
                finally:
                    if proc.poll() is None:
                        try:
                            os.kill(proc.pid, signal.SIGCONT)
                        except ProcessLookupError:
                            pass
                        proc.kill()
                        proc.communicate()
            after_us = time.clock_gettime_ns(node_clock) // 1000
            self.assertEqual(proc.returncode, 0, stdout + stderr)
            self.assertTrue(paused, "gateway did not emit initial states")
            self.assertGreater(len(state_samples), 10)
            self.assertGreater(len(ds_samples), 2)
            # Both State and Driver Station timestamps come from Poller::now().
            for sample_us in state_samples + ds_samples:
                self.assertGreaterEqual(sample_us, before_us)
                self.assertLessEqual(sample_us, after_us)
            gaps = [b - a for a, b in zip(state_samples, state_samples[1:])]
            pause_indices = [i for i, g in enumerate(gaps) if g >= 100_000]
            self.assertTrue(
                pause_indices,
                f"expected >= 100 ms gap from SIGSTOP, got max {max(gaps)} us",
            )
            post_pause_gaps = gaps[pause_indices[0] + 1:]
            self.assertGreaterEqual(len(post_pause_gaps), 5)
            # Without realignment, ~15 missed ticks fire back-to-back (< 1 ms
            # apart) right after SIGCONT. With NextTickDeadline's end + period
            # realignment, the first post-pause tick waits a full period, and a
            # later single-tick host stall (< 1 period late) may legitimately
            # recover phase on the very next tick (e.g. 15.8 ms + 4.2 ms =
            # 20.0 ms). Assert both the realigned first gap and that no
            # multi-tick catch-up burst occurs (5-gap span and every 2-gap
            # pair stay on period).
            self.assertGreaterEqual(
                post_pause_gaps[0],
                period_us // 2,
                f"immediate catch-up after host pause: post-pause gaps = {post_pause_gaps[:15]}",
            )
            self.assertGreaterEqual(
                sum(post_pause_gaps[:5]),
                4 * period_us,
                f"catch-up burst across first 5 post-pause ticks: {post_pause_gaps[:15]}",
            )
            # Any single late tick delayed by d < period recovers on the next
            # tick (gap = period - d), so the following pair (period - d) +
            # period can be just above period (e.g. 4.8 ms + 10.0 ms = 14.8 ms)
            # without any catch-up burst. For d >= period, NextTickDeadline
            # realigns to now + period (the SIGSTOP pause case guarded by the
            # first assertion above), so two consecutive post-pause ticks still
            # span at least one full period (vs < 1 ms in a catch-up burst).
            two_tick_spans = [
                a + b for a, b in zip(post_pause_gaps, post_pause_gaps[1:])
            ]
            self.assertGreaterEqual(
                min(two_tick_spans),
                period_us,
                f"catch-up burst in post-pause pair: gaps = {post_pause_gaps[:15]}",
            )

    # REQ-DEV-10, REQ-CONTRACT-30, REQ-DEV-53
    def test_physics_sim_state_publishes_start_pose_and_modelled_errors(self):
        """`sim_gateway --physics` publishes `geometry.OdometrySample` truth on
        `/sim/state` starting at `--start-pose`, applies `--wheel-radius-error`,
        `--wheel-slip-gain`, and `--gyro-drift-radps` deterministically relative
        to UDP `State`, and stamps `GatewayProgram::kSimGateway` on every State.
        """
        wheel_radius_m = 0.0508
        start_x_m = 3.25
        start_y_m = -1.5
        start_yaw_rad = 0.5
        wheel_radius_error_frac = 0.2
        wheel_slip_gain = 0.5
        gyro_drift_radps = 0.25
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as peer:
            config = Path(tmp) / "robot.toml"
            config.write_text(
                '[robot]\nname = "sim_truth_errors_test"\nperiod_us = 5000\n'
                'command_timeout_us = 500000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.drive.motors]\n'
                'back_left_drive = { can_id = 1 }\n'
                'back_left_steer = { can_id = 2 }\n'
                'back_right_drive = { can_id = 3 }\n'
                'back_right_steer = { can_id = 4 }\n'
                'front_left_drive = { can_id = 5 }\n'
                'front_left_steer = { can_id = 6 }\n'
                'front_right_drive = { can_id = 7 }\n'
                'front_right_steer = { can_id = 8 }\n'
                '[subsystems.drive.sensors.imu]\n'
                'type = "Pigeon2"\ncan_id = 9\n'
                '[simulation]\n'
                f'wheel_radius_m = {wheel_radius_m}\n'
                '[[simulation.swerve_modules]]\n'
                'drive = "front_left_drive"\nsteer = "front_left_steer"\n'
                'x_m = 0.30\ny_m = 0.30\n'
                '[[simulation.swerve_modules]]\n'
                'drive = "front_right_drive"\nsteer = "front_right_steer"\n'
                'x_m = 0.30\ny_m = -0.30\n'
                '[[simulation.swerve_modules]]\n'
                'drive = "back_left_drive"\nsteer = "back_left_steer"\n'
                'x_m = -0.30\ny_m = 0.30\n'
                '[[simulation.swerve_modules]]\n'
                'drive = "back_right_drive"\nsteer = "back_right_steer"\n'
                'x_m = -0.30\ny_m = -0.30\n',
                encoding="utf-8")
            peer.bind(("127.0.0.1", 0))
            peer.settimeout(0.1)
            gateway_port, _ = udp_ports()
            # Sorted motor ids: 1, 3, 5, 7 are drives; 2, 4, 6, 8 are steers.
            # Equal forward duty on all four drives with zero steer drives
            # straight along start_yaw_rad with zero true angular velocity.
            motor_demands = [
                (1, 1, 0.25), (2, 0, 0.0),
                (3, 1, 0.25), (4, 0, 0.0),
                (5, 1, 0.25), (6, 0, 0.0),
                (7, 1, 0.25), (8, 0, 0.0),
            ]
            ring = None
            chassis_ring = None
            state_builds = set()
            states_by_seq = {}
            try:
                with subprocess.Popen(
                        [str(binary()), "--config", str(config), "--physics",
                         "--start-pose",
                         f"{start_x_m},{start_y_m},{start_yaw_rad}",
                         "--wheel-radius-error", str(wheel_radius_error_frac),
                         "--wheel-slip-gain", str(wheel_slip_gain),
                         "--gyro-drift-radps", str(gyro_drift_radps),
                         "--port", str(gateway_port),
                         "--remote-port", str(peer.getsockname()[1]),
                         "--duration-s", "10"],
                        env=_isolated_env(self, tmp),
                        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                        text=True) as proc:
                    cmd_seq = 0
                    first_driven_us = None
                    prev_drive_vel_rps = None
                    try:
                        for _ in range(1200):
                            try:
                                packet = peer.recv(4096)
                            except socket.timeout:
                                if proc.poll() is not None:
                                    break
                                continue
                            if struct.unpack_from("<H", packet, 12)[0] != 20:
                                continue
                            if ring is None:
                                ring = _try_open_rtms_readonly(
                                    SIM_STATE_TOPIC, tmp)
                            if chassis_ring is None:
                                chassis_ring = _try_open_rtms_readonly(
                                    SIM_CHASSIS_TOPIC, tmp)
                            state_builds.add(_decode_state_build(packet))
                            (config_id, boot_id, epoch, sample_time_us,
                             last_cmd_seq, _, state_seq) = struct.unpack_from(
                                 "<QQQQQQQ", packet, 40)
                            motors, sensors = struct.unpack_from(
                                "<BB", packet, STATE_COUNTS_OFFSET)
                            self.assertEqual((motors, sensors), (8, 1))
                            _, _, drive_pos_rot, drive_vel_rps = (
                                struct.unpack_from(
                                    "<HBdd", packet,
                                    FRAME_HEADER_BYTES + STATE_BASE_BYTES))
                            s_off = (FRAME_HEADER_BYTES + STATE_BASE_BYTES
                                     + MOTOR_SAMPLE_BYTES * motors)
                            _, s_valid, pigeon_pos_rot, pigeon_vel_rps = (
                                struct.unpack_from("<HBdf", packet, s_off))
                            self.assertEqual(s_valid, 1)
                            states_by_seq[state_seq] = (
                                sample_time_us, last_cmd_seq, drive_pos_rot,
                                drive_vel_rps, pigeon_pos_rot, pigeon_vel_rps)
                            if first_driven_us is None and drive_vel_rps > 1.0:
                                first_driven_us = sample_time_us
                            steady = (
                                ring is not None
                                and first_driven_us is not None
                                and (sample_time_us - first_driven_us) >= 350_000
                                and drive_vel_rps > 25.0
                                and prev_drive_vel_rps is not None
                                and abs(drive_vel_rps - prev_drive_vel_rps) < 0.05
                            )
                            prev_drive_vel_rps = drive_vel_rps
                            if steady:
                                proc.send_signal(signal.SIGTERM)
                                break
                            cmd_seq += 1
                            payload = bytearray(struct.pack(
                                "<QQQQHHHH", config_id, boot_id, epoch,
                                sample_time_us, len(motor_demands), 0, 0, 0))
                            for motor_id, mode, demand in motor_demands:
                                payload += struct.pack(
                                    "<HBBdd", motor_id, mode, 0, demand, 0.0)
                            frame = (
                                packet[:12]
                                + struct.pack("<HHQQII", 21, 0, cmd_seq,
                                              sample_time_us, len(payload), 0)
                                + payload
                            )
                            peer.sendto(frame, ("127.0.0.1", gateway_port))
                        stdout, stderr = proc.communicate(timeout=5)
                    finally:
                        if proc.poll() is None:
                            proc.kill()
                            proc.communicate()
                self.assertEqual(proc.returncode, 0, stdout + stderr)
                self.assertEqual(state_builds,
                                 {(0, GATEWAY_PROGRAM_SIM_GATEWAY, 0)})
                self.assertIsNotNone(
                    ring, "/sim/state RTMS segment was never published")
                self.assertEqual(ring.magic, RTMS_MAGIC)
                self.assertEqual(ring.version, RTMS_VERSION)
                self.assertEqual(ring.message_bytes, ODOMETRY_SAMPLE_BYTES)
                self.assertEqual(ring.schema_name, "geometry.OdometrySample")
                truth_count = ring.writer_sequence()
                self.assertGreaterEqual(truth_count, 20)
                self.assertLess(truth_count, ring.slots)
                truth = [ring.read_odometry(i) for i in range(truth_count)]
                # /sim/state/chassis publishes 6-DoF sim.ChassisPose in
                # lockstep with /sim/state (out-of-plane axes 0 on 2D sim).
                self.assertIsNotNone(
                    chassis_ring,
                    "/sim/state/chassis RTMS segment was never published")
                self.assertEqual(chassis_ring.message_bytes, CHASSIS_POSE_BYTES)
                self.assertEqual(chassis_ring.schema_name, "sim.ChassisPose")
                self.assertEqual(chassis_ring.writer_sequence(), truth_count)
                chassis = [
                    chassis_ring.read_chassis_pose(i)
                    for i in range(truth_count)
                ]
            finally:
                if ring is not None:
                    ring.close()
                if chassis_ring is not None:
                    chassis_ring.close()

            for odom_row, pose_row in zip(truth, chassis):
                (ot_ns, ox, oy, oyaw, ovx, ovy, oomega) = odom_row
                (pt_ns, px, py, pz, proll, ppitch, pyaw,
                 pvx, pvy, pvz, pwx, pwy, pwz) = pose_row
                self.assertEqual(pt_ns, ot_ns)
                self.assertAlmostEqual(px, ox, places=9)
                self.assertAlmostEqual(py, oy, places=9)
                self.assertAlmostEqual(pz, 0.0, places=9)
                self.assertAlmostEqual(proll, 0.0, places=9)
                self.assertAlmostEqual(ppitch, 0.0, places=9)
                self.assertAlmostEqual(pyaw, oyaw, places=9)
                self.assertAlmostEqual(pvx, ovx, places=9)
                self.assertAlmostEqual(pvy, ovy, places=9)
                self.assertAlmostEqual(pvz, 0.0, places=9)
                self.assertAlmostEqual(pwx, 0.0, places=9)
                self.assertAlmostEqual(pwy, 0.0, places=9)
                self.assertAlmostEqual(pwz, oomega, places=9)

            # Initial /sim/state sample (tick 1, before any command arrived)
            # carries the exact --start-pose with zero velocity.
            t0_ns, x0, y0, yaw0, vx0, vy0, omega0 = truth[0]
            self.assertGreater(t0_ns, 0)
            self.assertAlmostEqual(x0, start_x_m, places=9)
            self.assertAlmostEqual(y0, start_y_m, places=9)
            self.assertAlmostEqual(yaw0, start_yaw_rad, places=9)
            self.assertAlmostEqual(vx0, 0.0, places=9)
            self.assertAlmostEqual(vy0, 0.0, places=9)
            self.assertAlmostEqual(omega0, 0.0, places=9)
            for earlier, later in zip(truth, truth[1:]):
                self.assertGreater(later[0], earlier[0])

            # Gateway::Tick increments state.sequence from 0 to 1 on tick 1
            # and truth_publisher writes slot 0 on that same tick, so State
            # sequence k pairs 1:1 with truth[k - 1].
            # Truth is stamped with the instant its pose describes: the State
            # sample time of the same tick (the analytic backend has no plant
            # lag), not a clock read after the tick's work.
            paired = [seq for seq in states_by_seq if seq <= truth_count]
            self.assertTrue(paired)
            for seq in paired:
                self.assertEqual(
                    truth[seq - 1][0], states_by_seq[seq][0] * 1000,
                    f"truth stamp of tick {seq} is not its State's sample time")
            driven_seqs = sorted(
                seq for seq, row in states_by_seq.items()
                if row[3] > 1.0 and seq <= truth_count)
            self.assertTrue(
                driven_seqs, "drive motors never accelerated under commands")
            first_seq = driven_seqs[0]
            last_seq = driven_seqs[-1]
            driven_s = (
                states_by_seq[last_seq][0] - states_by_seq[first_seq][0]
            ) * 1e-6
            self.assertGreaterEqual(
                driven_s, 0.32,
                f"expected >= 0.32 s of driven ticks, got {driven_s:.3f} s")

            # During initial acceleration, --wheel-slip-gain suppresses true
            # ground speed well below surface speed.
            _, _, _, first_drive_vel, _, _ = states_by_seq[first_seq]
            _, _, _, _, first_vx, first_vy, _ = truth[first_seq - 1]
            first_surface_speed = (
                first_drive_vel * (2.0 * math.pi) * wheel_radius_m
                * (1.0 + wheel_radius_error_frac))
            self.assertLess(
                math.hypot(first_vx, first_vy), 0.5 * first_surface_speed)

            # At steady state, --wheel-radius-error scales true ground speed
            # above wheel odometry, cumulative slip leaves true travel strictly
            # below no-slip scaled odometry, motion follows start_yaw_rad
            # (catching swapped x/y or ignored start yaw), and --gyro-drift-radps
            # diverges UDP Pigeon yaw/rate while true yaw stays fixed.
            (_, _, drive_pos_end, drive_vel_end,
             pigeon_pos_end, pigeon_vel_end) = states_by_seq[last_seq]
            _, x_end, y_end, yaw_end, vx_end, vy_end, omega_end = (
                truth[last_seq - 1])
            dx = x_end - start_x_m
            dy = y_end - start_y_m
            self.assertGreater(dx, 0.5)
            self.assertGreater(dy, 0.25)
            self.assertAlmostEqual(math.atan2(dy, dx), start_yaw_rad, places=5)
            self.assertAlmostEqual(yaw_end, start_yaw_rad, places=6)
            self.assertAlmostEqual(omega_end, 0.0, places=6)

            self.assertGreater(drive_vel_end, 20.0)
            odom_speed = drive_vel_end * (2.0 * math.pi) * wheel_radius_m
            truth_speed = math.hypot(vx_end, vy_end)
            self.assertAlmostEqual(
                truth_speed / odom_speed,
                1.0 + wheel_radius_error_frac,
                delta=0.02)

            odom_dist = drive_pos_end * (2.0 * math.pi) * wheel_radius_m
            no_slip_dist = odom_dist * (1.0 + wheel_radius_error_frac)
            truth_dist = math.hypot(dx, dy)
            self.assertLess(
                truth_dist, 0.95 * no_slip_dist,
                f"expected wheel-slip deficit: truth={truth_dist:.4f} m vs "
                f"no_slip={no_slip_dist:.4f} m")

            self.assertAlmostEqual(
                pigeon_vel_end, gyro_drift_radps / (2.0 * math.pi), places=5)
            self.assertGreater(pigeon_pos_end * (2.0 * math.pi), 0.05)

    # REQ-DEV-05, REQ-CONTRACT-30
    def test_physics_fault_schedule_injects_and_recovers_faults_in_state(self):
        """`sim_gateway --physics --fault-schedule` injects scheduled
        motor_disconnect and supply_voltage faults into emitted UDP `State`
        datagrams and clears them when their intervals end."""
        fault_voltage_v = 6.2
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            config = Path(tmp) / "robot.toml"
            config.write_text(
                '[robot]\nname = "fault_schedule_test"\nperiod_us = 5000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.test.motors.lift]\ncan_id = 1\n'
                '[subsystems.test.sensors.imu]\ntype = "Pigeon2"\ncan_id = 2\n',
                encoding="utf-8")
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(0.1)
            gateway_port, _ = udp_ports()
            with subprocess.Popen(
                    [str(binary()), "--config", str(config), "--physics",
                     "--port", str(gateway_port),
                     "--remote-port", str(receiver.getsockname()[1]),
                     "--fault-schedule",
                     f"0.08:0.20:motor_disconnect:lift|"
                     f"0.12:0.26:supply_voltage:all:{fault_voltage_v}",
                     "--duration-s", "0.45"],
                    env=_isolated_env(self, tmp),
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True) as proc:
                state_builds = set()
                motor_valid_transitions = []
                supply_drop_transitions = []
                normal_voltages = []
                try:
                    for _ in range(400):
                        try:
                            packet = receiver.recv(4096)
                        except socket.timeout:
                            if proc.poll() is not None:
                                break
                            continue
                        if struct.unpack_from("<H", packet, 12)[0] != 20:
                            continue
                        state_builds.add(_decode_state_build(packet))
                        motors, sensors = struct.unpack_from(
                            "<BB", packet, STATE_COUNTS_OFFSET)
                        self.assertEqual((motors, sensors), (1, 1))
                        _, m_valid_byte, m_pos, m_vel, m_mv = (
                            struct.unpack_from(
                                "<HBddh", packet,
                                FRAME_HEADER_BYTES + STATE_BASE_BYTES))
                        m_volts = m_mv / 1000.0
                        m_valid = m_valid_byte == 1
                        if not m_valid:
                            self.assertEqual((m_pos, m_vel, m_volts),
                                             (0.0, 0.0, 0.0))
                        health_off = (FRAME_HEADER_BYTES + STATE_BASE_BYTES
                                      + MOTOR_SAMPLE_BYTES * motors
                                      + SENSOR_SAMPLE_BYTES * sensors)
                        health_valid, battery_v = struct.unpack_from(
                            "<?d", packet, health_off)
                        self.assertTrue(health_valid)
                        if (not motor_valid_transitions
                                or motor_valid_transitions[-1] != m_valid):
                            motor_valid_transitions.append(m_valid)
                        dropped = abs(battery_v - fault_voltage_v) < 1e-6
                        if not dropped:
                            normal_voltages.append(battery_v)
                        if (not supply_drop_transitions
                                or supply_drop_transitions[-1] != dropped):
                            supply_drop_transitions.append(dropped)
                    stdout, stderr = proc.communicate(timeout=5)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()
                self.assertEqual(proc.returncode, 0, stdout + stderr)
                self.assertEqual(state_builds,
                                 {(0, GATEWAY_PROGRAM_SIM_GATEWAY, 0)})
                self.assertEqual(motor_valid_transitions, [True, False, True])
                self.assertEqual(supply_drop_transitions, [False, True, False])
                self.assertTrue(normal_voltages)
                for volts in normal_voltages:
                    self.assertGreater(volts, 12.0)

    # REQ-DEV-53, REQ-DEV-55
    def test_physics_battery_perturbations_and_noise_apply_end_to_end(self):
        """`--battery-voltage-offset-v`, `--battery-resistance-scale`, and
        `[simulation.noise]` take effect in `sim_gateway --physics` UDP State.
        """
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            config = Path(tmp) / "robot.toml"
            config.write_text(
                '[robot]\nname = "battery_noise_test"\nperiod_us = 5000\n'
                'controller_address = "127.0.0.1"\n'
                '[simulation.battery]\n'
                'nominal_voltage_v = 12.6\n'
                'internal_resistance_ohm = 0.05\n'
                'base_current_a = 10.0\n'
                '[simulation.noise]\n'
                'seed = 7\n'
                'can_status_jitter_us = 4000\n'
                'gyro_rate_noise_radps = 0.05\n'
                '[subsystems.test.motors.lift]\ncan_id = 1\n'
                '[subsystems.test.sensors.imu]\ntype = "Pigeon2"\ncan_id = 2\n',
                encoding="utf-8")
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(0.1)
            gateway_port, _ = udp_ports()
            # Nominal 12.6 - 1.6 = 11.0 V, R = 0.05 * 2.0 = 0.10 ohm,
            # base = 10 A -> resting bus = 11.0 - 1.0 = 10.0 V.
            with subprocess.Popen(
                    [str(binary()), "--config", str(config), "--physics",
                     "--battery-voltage-offset-v", "-1.6",
                     "--battery-resistance-scale", "2.0",
                     "--port", str(gateway_port),
                     "--remote-port", str(receiver.getsockname()[1]),
                     "--duration-s", "0.25"],
                    env=_isolated_env(self, tmp),
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True) as proc:
                voltages = []
                motor_ages = []
                gyro_rates = []
                try:
                    for _ in range(200):
                        try:
                            packet = receiver.recv(4096)
                        except socket.timeout:
                            if proc.poll() is not None:
                                break
                            continue
                        if struct.unpack_from("<H", packet, 12)[0] != 20:
                            continue
                        motors, sensors = struct.unpack_from(
                            "<BB", packet, STATE_COUNTS_OFFSET)
                        self.assertEqual((motors, sensors), (1, 1))
                        m_off = FRAME_HEADER_BYTES + STATE_BASE_BYTES
                        pos_age_us = _unpack_u24(
                            packet, m_off + MOTOR_POS_AGE_OFFSET)
                        vel_age_us = _unpack_u24(
                            packet, m_off + MOTOR_VEL_AGE_OFFSET)
                        motor_ages.append((pos_age_us, vel_age_us))
                        s_off = m_off + MOTOR_SAMPLE_BYTES * motors
                        _, _, _, gyro_rps = struct.unpack_from(
                            "<HBdf", packet, s_off)
                        gyro_rates.append(gyro_rps)
                        health_off = s_off + SENSOR_SAMPLE_BYTES * sensors
                        health_valid, battery_v = struct.unpack_from(
                            "<?d", packet, health_off)
                        self.assertTrue(health_valid)
                        voltages.append(battery_v)
                    stdout, stderr = proc.communicate(timeout=5)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()
                self.assertEqual(proc.returncode, 0, stdout + stderr)
                self.assertGreaterEqual(len(voltages), 10)
                for volts in voltages:
                    self.assertAlmostEqual(volts, 10.0, places=5)
                self.assertTrue(any(p > 0 and p == v for p, v in motor_ages),
                                f"expected nonzero CAN age: {motor_ages[:10]}")
                self.assertTrue(any(r != 0.0 for r in gyro_rates),
                                f"expected nonzero gyro noise: {gyro_rates[:10]}")

    # REQ-DEV-05
    def test_resting_supply_voltage_ideal_and_physics_fault_recovery(self):
        """Both default ideal `SimBackend` and `PhysicsSimBackend` emit a
        healthy resting supply voltage >= 12 V with brownout false, and
        `PhysicsSimBackend` drops to the exact `supply_voltage` fault voltage
        during an active fault interval and recovers >= 12 V afterward."""
        nominal_floor_v = 12.0
        fault_voltage_v = 6.0
        state_type = 20
        health_fmt = "<?d?"

        def sample_health(config, extra_args, env, *, max_packets):
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
                receiver.bind(("127.0.0.1", 0))
                receiver.settimeout(0.1)
                gateway_port, _ = udp_ports()
                with subprocess.Popen(
                        [str(binary()), "--config", str(config),
                         "--port", str(gateway_port),
                         "--remote-port", str(receiver.getsockname()[1]),
                         *extra_args],
                        env=env,
                        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                        text=True) as proc:
                    samples = []
                    try:
                        for _ in range(max_packets):
                            try:
                                packet = receiver.recv(4096)
                            except socket.timeout:
                                if proc.poll() is not None:
                                    break
                                continue
                            if struct.unpack_from("<H", packet, 12)[0] != state_type:
                                continue
                            motors, sensors = struct.unpack_from(
                                "<BB", packet, STATE_COUNTS_OFFSET)
                            self.assertEqual((motors, sensors), (1, 0))
                            health_off = (FRAME_HEADER_BYTES + STATE_BASE_BYTES
                                          + MOTOR_SAMPLE_BYTES * motors
                                          + SENSOR_SAMPLE_BYTES * sensors)
                            samples.append(
                                struct.unpack_from(health_fmt, packet, health_off))
                        stdout, stderr = proc.communicate(timeout=5)
                    finally:
                        if proc.poll() is None:
                            proc.kill()
                            proc.communicate()
                    self.assertEqual(proc.returncode, 0, stdout + stderr)
                    return samples

        with tempfile.TemporaryDirectory() as tmp:
            config = Path(tmp) / "robot.toml"
            config.write_text(
                '[robot]\nname = "resting_supply_test"\nperiod_us = 5000\n'
                'command_timeout_us = 100000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.test.motors.drive]\ncan_id = 1\n',
                encoding="utf-8")
            env = _isolated_env(self, tmp)

            # 1. Default ideal SimBackend emits valid, non-brownout resting >= 12 V.
            ideal = sample_health(
                config, ["--duration-s", "0.25"], env, max_packets=150)
            self.assertGreaterEqual(len(ideal), 5)
            for valid, battery_v, brownout in ideal:
                self.assertTrue(valid)
                self.assertGreaterEqual(battery_v, nominal_floor_v)
                self.assertFalse(brownout)

            # 2. PhysicsSimBackend rests >= 12 V, drops to 6 V during fault,
            #    and recovers >= 12 V once the fault interval ends.
            physics = sample_health(
                config,
                ["--physics", "--fault-schedule",
                 f"0.08:0.22:supply_voltage:all:{fault_voltage_v}",
                 "--duration-s", "0.45"],
                env,
                max_packets=400)
            self.assertGreaterEqual(len(physics), 20)
            before = None
            during = None
            after = None
            for valid, battery_v, brownout in physics:
                self.assertTrue(valid)
                if before is None:
                    before = battery_v
                    self.assertGreaterEqual(before, nominal_floor_v)
                    self.assertFalse(brownout)
                elif during is None and abs(battery_v - fault_voltage_v) < 1e-6:
                    during = battery_v
                elif during is not None and battery_v >= nominal_floor_v:
                    after = battery_v
                    self.assertFalse(brownout)
            self.assertIsNotNone(before, "never observed initial resting supply")
            self.assertEqual(during, fault_voltage_v)
            self.assertIsNotNone(after, "supply never recovered after fault ended")

    # REQ-DEV-53: --mass-scale, --friction-scale, and --cg-offset-m (Z)
    # measurably alter PhysicsSimBackend flywheel inertia and chassis traction.
    def test_physics_mass_friction_and_cg_z_perturbations_apply(self):
        def measure(tmp, overlay, extra_args):
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer:
                peer.bind(("127.0.0.1", 0))
                peer.settimeout(0.1)
                gateway_port, _ = udp_ports()
                cmd = [
                    str(binary()), "--config", str(overlay), "--physics",
                    "--port", str(gateway_port),
                    "--remote-port", str(peer.getsockname()[1]),
                    "--duration-s", "0.5", *extra_args,
                ]
                with subprocess.Popen(
                        cmd, env=_isolated_env(self, tmp),
                        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                        text=True) as proc:
                    cmd_seq, first_cmd_us, result = 0, None, None
                    try:
                        for _ in range(150):
                            try:
                                packet = peer.recv(4096)
                            except socket.timeout:
                                if proc.poll() is not None:
                                    break
                                continue
                            if struct.unpack_from("<H", packet, 12)[0] != 20:
                                continue
                            cfg_id, boot_id, epoch, t_us, last_seq = (
                                struct.unpack_from("<QQQQQ", packet, 40))
                            motors, _ = struct.unpack_from(
                                "<BB", packet, STATE_COUNTS_OFFSET)
                            base_off = FRAME_HEADER_BYTES + STATE_BASE_BYTES
                            parsed = [
                                struct.unpack_from(
                                    "<HBdd", packet,
                                    base_off + MOTOR_SAMPLE_BYTES * i)
                                for i in range(motors)
                            ]
                            _, _, _, yaw_rps = struct.unpack_from(
                                "<HBdf", packet,
                                base_off + MOTOR_SAMPLE_BYTES * motors)
                            if last_seq > 0:
                                first_cmd_us = first_cmd_us or t_us
                                if (t_us - first_cmd_us) >= 150_000:
                                    result = (parsed[0][3], yaw_rps)
                                    break
                            demands = [(parsed[0][0], 1, 1.0),
                                       (parsed[1][0], 1, -1.0),
                                       (parsed[2][0], 0, 0.0),
                                       (parsed[3][0], 1, 1.0),
                                       (parsed[4][0], 0, 0.0)]
                            cmd_seq += 1
                            payload = bytearray(struct.pack(
                                "<QQQQHHHH", cfg_id, boot_id, epoch, t_us,
                                len(demands), 0, 0, 0))
                            for m_id, mode, demand in demands:
                                payload += struct.pack(
                                    "<HBBdd", m_id, mode, 0, demand, 0.0)
                            hdr = struct.pack("<HHQQII", 21, 0, cmd_seq, t_us,
                                              len(payload), 0)
                            peer.sendto(packet[:12] + hdr + payload,
                                        ("127.0.0.1", gateway_port))
                        stdout, stderr = proc.communicate(timeout=5)
                    finally:
                        if proc.poll() is None:
                            proc.kill()
                            proc.communicate()
                    self.assertEqual(proc.returncode, 0, stdout + stderr)
                    self.assertIsNotNone(result)
                    return result

        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp) / "robot.toml"
            base.write_text(
                '[robot]\nname = "perturb_test"\nperiod_us = 5000\n'
                'command_timeout_us = 100000\ncontroller_address = "127.0.0.1"\n'
                '[subsystems.sim.motors]\n'
                'flywheel = { can_id = 1, stator_limit_a = 40.0, '
                'supply_limit_a = 40.0 }\n'
                'left_drive = { can_id = 2, sensor_to_mechanism_ratio = 6.0, '
                'stator_limit_a = 80.0, supply_limit_a = 60.0 }\n'
                'left_steer = { can_id = 3 }\n'
                'right_drive = { can_id = 4, sensor_to_mechanism_ratio = 6.0, '
                'stator_limit_a = 80.0, supply_limit_a = 60.0 }\n'
                'right_steer = { can_id = 5 }\n'
                '[subsystems.sim.sensors.imu]\ntype = "Pigeon2"\ncan_id = 6\n',
                encoding="utf-8",
            )
            overlay = Path(tmp) / "robot_sim.toml"
            overlay.write_text(
                'include = "robot.toml"\n[simulation]\nwheel_radius_m = 0.0508\n'
                '[simulation.chassis]\nmass_kg = 60.0\n'
                'moment_of_inertia_kg_m2 = 6.0\ntraction_coefficient = 0.3\n'
                'cg_height_m = 0.25\n[[simulation.swerve_modules]]\n'
                'drive = "left_drive"\nsteer = "left_steer"\nx_m = 0.0\ny_m = 0.30\n'
                '[[simulation.swerve_modules]]\ndrive = "right_drive"\n'
                'steer = "right_steer"\nx_m = 0.0\ny_m = -0.30\n'
                '[[simulation.mechanisms]]\nmotor = "flywheel"\n'
                'inertia_kg_m2 = 0.05\nload = "flywheel"\n'
                'viscous_damping_nm_per_radps = 0.01\n',
                encoding="utf-8",
            )
            base_fly, base_yaw = measure(tmp, overlay, [])
            scaled_fly, scaled_yaw = measure(
                tmp, overlay,
                ["--mass-scale", "2.0", "--friction-scale", "0.5",
                 "--cg-offset-m", "0,0,0.1"])
            self.assertLess(scaled_fly, base_fly * 0.75)
            self.assertLess(scaled_yaw, base_yaw * 0.65)


if __name__ == "__main__":
    unittest.main()
