"""Integration: live Virtual-DS UDP input, chassis reset-pose, match reset, and
port-file lifecycle in sim_gateway (REQ-DEV-05, REQ-SAFE-35)."""

import math
import mmap
import os
import secrets
import socket
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path

from _posixshmem import shm_open, shm_unlink
from python.runfiles import runfiles
from talOS.build.udp_ports import udp_ports
from talOS.memory.shm_name import shm_name

SIM_STATE_TOPIC = "/sim/state"
SIM_CHASSIS_TOPIC = "/sim/state/chassis"
REGISTRY_TOPIC = "/talos_registry.7"

RTMS_MAGIC = 0x32534D54534F4C41
RTMS_HEADER_BYTES = 4608
RTMS_WRITER_SEQ_OFFSET = 256
ODOMETRY_SAMPLE_FORMAT = "<Qdddddd"

VDS_MAGIC = 0x534456534F4C4154
VDS_CTRL_RELEASE = 1 << 0
VDS_CTRL_OVERRIDE_JOYSTICKS = 1 << 2
VDS_CTRL_RESET_POSE = 1 << 3

# talOS/driver_station/driver_station.h DsFlags and Alliance values.
DS_FLAG_ATTACHED = 1 << 0
DS_FLAG_ENABLED = 1 << 2
DS_FLAG_TELEOP = 1 << 4
DS_FLAGS_TELEOP_ENABLED = DS_FLAG_ATTACHED | DS_FLAG_ENABLED | DS_FLAG_TELEOP
ALLIANCE_RED = 1
ALLIANCE_BLUE = 2
PRACTICE_MATCH_TYPE = 1
RECV_TIMEOUT_S = 0.05
MAX_RECV_POLLS = 200


def binary():
    return runfiles.Create().Rlocation(os.environ["SIM_GATEWAY"])


def _unlink_shm(topic, namespace):
    try:
        shm_unlink(shm_name(topic, namespace))
    except FileNotFoundError:
        pass


def _isolated_env(test_case):
    namespace = f"vds_gw_{secrets.token_hex(6)}"
    test_case.addCleanup(_unlink_shm, SIM_STATE_TOPIC, namespace)
    test_case.addCleanup(_unlink_shm, SIM_CHASSIS_TOPIC, namespace)
    test_case.addCleanup(_unlink_shm, REGISTRY_TOPIC, namespace)
    env = os.environ.copy()
    env["TALOS_SHM_NAMESPACE"] = namespace
    return env, namespace


def _try_open_odometry_ring(namespace):
    try:
        fd = shm_open(shm_name(SIM_STATE_TOPIC, namespace), os.O_RDONLY, 0)
    except FileNotFoundError:
        return None
    try:
        size = os.fstat(fd).st_size
        if size < RTMS_HEADER_BYTES:
            return None
        mm = mmap.mmap(fd, size, mmap.MAP_SHARED, mmap.PROT_READ)
    finally:
        os.close(fd)
    if struct.unpack_from("<Q", mm, 0)[0] != RTMS_MAGIC:
        mm.close()
        return None
    slots = struct.unpack_from("<Q", mm, 32)[0]
    data_offset = struct.unpack_from("<Q", mm, 56)[0]
    slot_stride = struct.unpack_from("<Q", mm, 64)[0]
    total_bytes = struct.unpack_from("<Q", mm, 24)[0]
    if size < total_bytes:
        mm.close()
        return None
    return mm, slots, data_offset, slot_stride


def _latest_odometry(ring):
    mm, slots, data_offset, slot_stride = ring
    seq = struct.unpack_from("<Q", mm, RTMS_WRITER_SEQ_OFFSET)[0]
    if seq == 0:
        return None
    slot = (seq - 1) & (slots - 1)
    return struct.unpack_from(ODOMETRY_SAMPLE_FORMAT, mm,
                              data_offset + slot * slot_stride)


def _encode_virtual_ds(seq, control_flags, flags, alliance, station,
                       axes=(0.0, 0.0), buttons=0, pov=-1, reset_pose=None):
    """Encodes a VirtualDsPacket matching talOS/driver_station/virtual_ds_wire.h."""
    ds_payload = (
        struct.pack("<QQQIBBBHBfBB", 0, 0, 0, flags, alliance, station, 0, 0, 0,
                    0.0, 0, 0)
        + struct.pack("<BBBBIffhB", 1, 2, 8, 1, buttons, axes[0], axes[1], pov,
                      0)
        + b"\x00" * 5
    )
    trailer = b""
    if reset_pose is not None:
        nonce, x_m, y_m, yaw_rad = reset_pose
        trailer = struct.pack("<Qddd", nonce, x_m, y_m, yaw_rad)
    return (
        struct.pack("<QHHIQ", VDS_MAGIC, 1, control_flags,
                    len(ds_payload), seq)
        + ds_payload
        + trailer
    )


def _decode_ds_frame(packet):
    """Returns (flags, alliance, station, match_type, match_number) for frame 24."""
    if len(packet) < 40 + 34 or struct.unpack_from("<H", packet, 12)[0] != 24:
        return None
    _, _, _, flags, alliance, station, match_type, match_number = (
        struct.unpack_from("<QQQIBBBH", packet, 40))
    return flags, alliance, station, match_type, match_number


class SimGatewayVirtualDsTest(unittest.TestCase):
    # REQ-DEV-05, REQ-SAFE-35
    def test_virtual_ds_port_file_receives_live_mode_and_unlinks_on_exit(self):
        """`--sim-ds-port-file` binds 127.0.0.1:0, writes the port atomically,
        applies incoming Virtual-DS mode/alliance/joystick packets to emitted
        Driver Station frames, and removes the port file cleanly on exit."""
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as receiver, socket.socket(
                    socket.AF_INET, socket.SOCK_DGRAM) as vds_sender:
            config = Path(tmp) / "robot.toml"
            config.write_text(
                '[robot]\nname = "virtual_ds_e2e_test"\nperiod_us = 5000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.test.motors.motor]\ncan_id = 1\n',
                encoding="utf-8")
            port_file = Path(tmp) / "sim_ds_port"
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(0.1)
            gateway_port, _ = udp_ports()

            # Teleop Enabled (flags=21), Red (1), station 2, joystick override.
            vds_packet = _encode_virtual_ds(
                seq=1, control_flags=VDS_CTRL_OVERRIDE_JOYSTICKS, flags=21,
                alliance=1, station=2, axes=(0.5, -0.75), buttons=9, pov=180)

            env, _ = _isolated_env(self)
            with subprocess.Popen(
                    [str(binary()), "--config", str(config),
                     "--port", str(gateway_port),
                     "--remote-port", str(receiver.getsockname()[1]),
                     "--mode-schedule", "disabled:5",
                     "--sim-ds-port-file", str(port_file),
                     "--duration-s", "0.4"],
                    env=env,
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True) as proc:
                vds_port = None
                saw_override = False
                try:
                    for _ in range(100):
                        if vds_port is None and port_file.is_file():
                            text = port_file.read_text(encoding="utf-8").strip()
                            if text.isdigit():
                                vds_port = int(text)
                                vds_sender.sendto(
                                    vds_packet, ("127.0.0.1", vds_port))
                        try:
                            packet = receiver.recv(4096)
                        except socket.timeout:
                            if proc.poll() is not None:
                                break
                            continue
                        if struct.unpack_from("<H", packet, 12)[0] != 24:
                            continue
                        _, _, _, flags, alliance, station = struct.unpack_from(
                            "<QQQIBB", packet, 40)
                        if flags == 21 and alliance == 1 and station == 2:
                            connected, axes, _, _, mask = struct.unpack_from(
                                "<BBBBI", packet, 40 + 40)
                            a0, a1 = struct.unpack_from("<ff", packet, 40 + 48)
                            if (connected == 1 and axes == 2 and mask == 9 and
                                    math.isclose(a0, 0.5, abs_tol=1e-5) and
                                    math.isclose(a1, -0.75, abs_tol=1e-5)):
                                saw_override = True
                                break
                    stdout, stderr = proc.communicate(timeout=5)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()
                self.assertEqual(proc.returncode, 0, stdout + stderr)
                self.assertIsNotNone(vds_port, "port file was never written")
                self.assertGreater(vds_port, 0)
                self.assertTrue(saw_override, stdout + stderr)
                self.assertFalse(port_file.exists(),
                                 "port file should be unlinked on exit")

    # REQ-DEV-05, REQ-SAFE-35
    def test_reset_pose_teleports_analytic_chassis_and_advances_match_only_when_disabled(
            self):
        """A reset-pose packet while enabled is discarded (and never fires on a
        later disable); while disabled it teleports /sim/state to the exact pose
        with zero velocity, increments simulated match_number (starting at 1),
        deduplicates repeated nonces, and preserves match_number across later
        Virtual-DS heartbeats."""
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as receiver, socket.socket(
                    socket.AF_INET, socket.SOCK_DGRAM) as vds_sender:
            config = Path(tmp) / "robot.toml"
            config.write_text(
                '[robot]\nname = "virtual_ds_reset_test"\nperiod_us = 5000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.test.motors.motor]\ncan_id = 1\n'
                '[simulation.start_pose]\nx_m = 2.0\ny_m = 2.0\nyaw_rad = 0.0\n',
                encoding="utf-8")
            port_file = Path(tmp) / "sim_ds_port"
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(0.05)
            gateway_port, _ = udp_ports()
            env, namespace = _isolated_env(self)

            with subprocess.Popen(
                    [str(binary()), "--config", str(config), "--physics",
                     "--port", str(gateway_port),
                     "--remote-port", str(receiver.getsockname()[1]),
                     "--mode-schedule", "teleop:0.15,disabled:5",
                     "--sim-ds-port-file", str(port_file),
                     "--duration-s", "3.0"],
                    env=env,
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True) as proc:
                ring = None
                try:
                    vds_port = None
                    sent_enabled_reset = False
                    saw_disabled_after_reject = False
                    sent_pose1 = False
                    saw_pose1 = False
                    sent_dup1 = False
                    sent_pose2 = False
                    saw_pose2 = False
                    sent_hb = False
                    saw_hb_preserved_match = False

                    for _ in range(400):
                        if vds_port is None and port_file.is_file():
                            text = port_file.read_text(encoding="utf-8").strip()
                            if text.isdigit():
                                vds_port = int(text)
                        if ring is None:
                            ring = _try_open_odometry_ring(namespace)
                        try:
                            packet = receiver.recv(4096)
                        except socket.timeout:
                            if proc.poll() is not None:
                                break
                            continue
                        ds_info = _decode_ds_frame(packet)
                        if ds_info is None or vds_port is None or ring is None:
                            continue
                        flags, alliance, _, match_type, match_num = ds_info
                        odom = _latest_odometry(ring)
                        if odom is None:
                            continue
                        _, x_m, y_m, yaw_rad, vx, vy, omega = odom

                        # Practice match starts at match_number == 1.
                        self.assertEqual(match_type, 1)

                        # 1. While teleop-enabled (flags=21), send nonce=1 reset.
                        if not sent_enabled_reset and (flags & 4) != 0:
                            self.assertEqual(match_num, 1)
                            vds_sender.sendto(
                                _encode_virtual_ds(
                                    seq=1,
                                    control_flags=VDS_CTRL_RESET_POSE,
                                    flags=0, alliance=0, station=0,
                                    reset_pose=(1, 9.0, 5.0, 1.5)),
                                ("127.0.0.1", vds_port))
                            sent_enabled_reset = True
                            continue

                        # 2. Once disabled, confirm nonce=1 was discarded (still
                        # at start pose and match_num == 1), then send nonce=2.
                        if (sent_enabled_reset and not sent_pose1
                                and (flags & 4) == 0):
                            self.assertEqual(match_num, 1)
                            self.assertAlmostEqual(x_m, 2.0, places=3)
                            self.assertAlmostEqual(y_m, 2.0, places=3)
                            saw_disabled_after_reject = True
                            vds_sender.sendto(
                                _encode_virtual_ds(
                                    seq=2,
                                    control_flags=VDS_CTRL_RESET_POSE,
                                    flags=0, alliance=0, station=0,
                                    reset_pose=(2, 6.25, 3.75, -1.2)),
                                ("127.0.0.1", vds_port))
                            sent_pose1 = True
                            continue

                        # 3. Verify pose1 teleport + match_num == 2, then send
                        # duplicate nonce=2 to prove deduplication.
                        if sent_pose1 and not saw_pose1 and match_num == 2:
                            self.assertAlmostEqual(x_m, 6.25, places=6)
                            self.assertAlmostEqual(y_m, 3.75, places=6)
                            self.assertAlmostEqual(yaw_rad, -1.2, places=6)
                            self.assertAlmostEqual(vx, 0.0, places=6)
                            self.assertAlmostEqual(vy, 0.0, places=6)
                            self.assertAlmostEqual(omega, 0.0, places=6)
                            saw_pose1 = True
                            vds_sender.sendto(
                                _encode_virtual_ds(
                                    seq=3,
                                    control_flags=VDS_CTRL_RESET_POSE,
                                    flags=0, alliance=0, station=0,
                                    reset_pose=(2, 1.0, 1.0, 0.0)),
                                ("127.0.0.1", vds_port))
                            sent_dup1 = True
                            continue

                        # 4. Duplicate nonce=2 must keep match_num == 2 and
                        # pose1 intact; send fresh nonce=3.
                        if sent_dup1 and not sent_pose2:
                            self.assertEqual(match_num, 2)
                            self.assertAlmostEqual(x_m, 6.25, places=6)
                            vds_sender.sendto(
                                _encode_virtual_ds(
                                    seq=4,
                                    control_flags=VDS_CTRL_RESET_POSE,
                                    flags=0, alliance=0, station=0,
                                    reset_pose=(3, 11.5, 2.5, 2.1)),
                                ("127.0.0.1", vds_port))
                            sent_pose2 = True
                            continue

                        # 5. Verify pose2 teleport + match_num == 3, then send a
                        # regular Red disabled Virtual-DS heartbeat and verify
                        # match_num stays 3.
                        if sent_pose2 and not saw_pose2 and match_num == 3:
                            self.assertAlmostEqual(x_m, 11.5, places=6)
                            self.assertAlmostEqual(y_m, 2.5, places=6)
                            self.assertAlmostEqual(yaw_rad, 2.1, places=6)
                            saw_pose2 = True
                            vds_sender.sendto(
                                _encode_virtual_ds(
                                    seq=5, control_flags=0,
                                    flags=1, alliance=1, station=2),
                                ("127.0.0.1", vds_port))
                            sent_hb = True
                            continue

                        if sent_hb and alliance == 1:
                            self.assertEqual(match_num, 3)
                            saw_hb_preserved_match = True
                            break

                    proc.terminate()
                    stdout, stderr = proc.communicate(timeout=5)
                finally:
                    if ring is not None:
                        ring[0].close()
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()

                self.assertEqual(proc.returncode, 0, stdout + stderr)
                self.assertTrue(saw_disabled_after_reject, stdout + stderr)
                self.assertTrue(saw_pose1, stdout + stderr)
                self.assertTrue(saw_pose2, stdout + stderr)
                self.assertTrue(saw_hb_preserved_match, stdout + stderr)

    # REQ-DEV-05, REQ-SAFE-35, REQ-CONTRACT-26
    def test_virtual_ds_without_mode_schedule_boots_disabled_and_releases_disabled(
            self):
        """With `--sim-ds-port-file` or `--sim-ds-port` and no `--mode-schedule`,
        sim_gateway boots Disabled (`kDsAttached`, NOT `kEnabled`) with the
        configured alliance before any Virtual-DS packet arrives, enables once
        Virtual-DS takes control, and fails closed back to Disabled on Release."""
        for mode in ("port_file", "port"):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as tmp, \
                    socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver, \
                    socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as vds_sender:
                config = Path(tmp) / "robot.toml"
                config.write_text(
                    '[robot]\nname = "virtual_ds_boot_disabled_test"\n'
                    'period_us = 5000\ncontroller_address = "127.0.0.1"\n'
                    '[subsystems.test.motors.motor]\ncan_id = 1\n',
                    encoding="utf-8")
                receiver.bind(("127.0.0.1", 0))
                receiver.settimeout(RECV_TIMEOUT_S)
                gateway_port, explicit_vds_port = udp_ports()
                port_file = Path(tmp) / "sim_ds_port"
                cmd = [
                    str(binary()), "--config", str(config),
                    "--port", str(gateway_port),
                    "--remote-port", str(receiver.getsockname()[1]),
                    "--alliance", "red",
                    "--duration-s", "3.0",
                ]
                if mode == "port_file":
                    cmd += ["--sim-ds-port-file", str(port_file)]
                    vds_port = None
                else:
                    cmd += ["--sim-ds-port", str(explicit_vds_port)]
                    vds_port = explicit_vds_port

                env, _ = _isolated_env(self)
                with subprocess.Popen(
                        cmd, env=env,
                        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                        text=True) as proc:
                    initial_frames = []
                    sent_enable = False
                    saw_enabled = False
                    sent_release = False
                    saw_released_disabled = False
                    try:
                        for _ in range(MAX_RECV_POLLS):
                            if vds_port is None and port_file.is_file():
                                text = port_file.read_text(
                                    encoding="utf-8").strip()
                                if text.isdigit():
                                    vds_port = int(text)
                            try:
                                packet = receiver.recv(4096)
                            except socket.timeout:
                                if proc.poll() is not None:
                                    break
                                continue
                            ds_info = _decode_ds_frame(packet)
                            if ds_info is None:
                                continue
                            flags, alliance, station, match_type, match_num = (
                                ds_info)

                            if not sent_enable:
                                initial_frames.append(ds_info)
                                self.assertEqual(flags, DS_FLAG_ATTACHED)
                                self.assertEqual(flags & DS_FLAG_ENABLED, 0)
                                self.assertEqual(alliance, ALLIANCE_RED)
                                self.assertEqual(station, 0)
                                self.assertEqual(match_type,
                                                 PRACTICE_MATCH_TYPE)
                                self.assertEqual(match_num, 1)
                                if (vds_port is not None
                                        and len(initial_frames) >= 2):
                                    vds_sender.sendto(
                                        _encode_virtual_ds(
                                            seq=1, control_flags=0,
                                            flags=DS_FLAGS_TELEOP_ENABLED,
                                            alliance=ALLIANCE_BLUE, station=2),
                                        ("127.0.0.1", vds_port))
                                    sent_enable = True
                                continue

                            if not saw_enabled:
                                if (flags == DS_FLAGS_TELEOP_ENABLED
                                        and alliance == ALLIANCE_BLUE
                                        and station == 2):
                                    saw_enabled = True
                                    vds_sender.sendto(
                                        _encode_virtual_ds(
                                            seq=2,
                                            control_flags=VDS_CTRL_RELEASE,
                                            flags=DS_FLAG_ATTACHED,
                                            alliance=ALLIANCE_BLUE, station=2),
                                        ("127.0.0.1", vds_port))
                                    sent_release = True
                                continue

                            if sent_release and flags == DS_FLAG_ATTACHED:
                                self.assertEqual(flags & DS_FLAG_ENABLED, 0)
                                self.assertEqual(alliance, ALLIANCE_RED)
                                self.assertEqual(station, 0)
                                saw_released_disabled = True
                                break

                        proc.terminate()
                        stdout, stderr = proc.communicate(timeout=5)
                    finally:
                        if proc.poll() is None:
                            proc.kill()
                            proc.communicate()

                    self.assertEqual(proc.returncode, 0, stdout + stderr)
                    self.assertGreaterEqual(len(initial_frames), 2,
                                            stdout + stderr)
                    self.assertTrue(saw_enabled, stdout + stderr)
                    self.assertTrue(saw_released_disabled, stdout + stderr)
                    if mode == "port_file":
                        self.assertFalse(port_file.exists())

    # REQ-DEV-05, REQ-SAFE-35
    def test_virtual_ds_with_explicit_mode_schedule_honors_schedule(self):
        """With `--sim-ds-port-file` and an explicit `--mode-schedule`,
        sim_gateway honors the schedule both before Virtual-DS takes control
        and after Release."""
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as receiver, socket.socket(
                    socket.AF_INET, socket.SOCK_DGRAM) as vds_sender:
            config = Path(tmp) / "robot.toml"
            config.write_text(
                '[robot]\nname = "virtual_ds_schedule_test"\nperiod_us = 5000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.test.motors.motor]\ncan_id = 1\n',
                encoding="utf-8")
            port_file = Path(tmp) / "sim_ds_port"
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(RECV_TIMEOUT_S)
            gateway_port, _ = udp_ports()
            env, _ = _isolated_env(self)

            with subprocess.Popen(
                    [str(binary()), "--config", str(config),
                     "--port", str(gateway_port),
                     "--remote-port", str(receiver.getsockname()[1]),
                     "--mode-schedule", "teleop:5",
                     "--alliance", "red",
                     "--sim-ds-port-file", str(port_file),
                     "--duration-s", "3.0"],
                    env=env,
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True) as proc:
                vds_port = None
                saw_scheduled_boot = False
                sent_disable = False
                saw_vds_disabled = False
                sent_release = False
                saw_scheduled_restore = False
                try:
                    for _ in range(MAX_RECV_POLLS):
                        if vds_port is None and port_file.is_file():
                            text = port_file.read_text(
                                encoding="utf-8").strip()
                            if text.isdigit():
                                vds_port = int(text)
                        try:
                            packet = receiver.recv(4096)
                        except socket.timeout:
                            if proc.poll() is not None:
                                break
                            continue
                        ds_info = _decode_ds_frame(packet)
                        if ds_info is None:
                            continue
                        flags, alliance, station, _, _ = ds_info

                        if not sent_disable:
                            self.assertEqual(flags, DS_FLAGS_TELEOP_ENABLED)
                            self.assertEqual(alliance, ALLIANCE_RED)
                            self.assertEqual(station, 0)
                            saw_scheduled_boot = True
                            if vds_port is not None:
                                vds_sender.sendto(
                                    _encode_virtual_ds(
                                        seq=1, control_flags=0,
                                        flags=DS_FLAG_ATTACHED,
                                        alliance=ALLIANCE_BLUE, station=1),
                                    ("127.0.0.1", vds_port))
                                sent_disable = True
                            continue

                        if not saw_vds_disabled:
                            if (flags == DS_FLAG_ATTACHED
                                    and alliance == ALLIANCE_BLUE
                                    and station == 1):
                                saw_vds_disabled = True
                                vds_sender.sendto(
                                    _encode_virtual_ds(
                                        seq=2, control_flags=VDS_CTRL_RELEASE,
                                        flags=DS_FLAG_ATTACHED,
                                        alliance=ALLIANCE_BLUE, station=1),
                                    ("127.0.0.1", vds_port))
                                sent_release = True
                            continue

                        if (sent_release
                                and flags == DS_FLAGS_TELEOP_ENABLED
                                and alliance == ALLIANCE_RED
                                and station == 0):
                            saw_scheduled_restore = True
                            break

                    proc.terminate()
                    stdout, stderr = proc.communicate(timeout=5)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()

                self.assertEqual(proc.returncode, 0, stdout + stderr)
                self.assertTrue(saw_scheduled_boot, stdout + stderr)
                self.assertTrue(saw_vds_disabled, stdout + stderr)
                self.assertTrue(saw_scheduled_restore, stdout + stderr)
                self.assertFalse(port_file.exists())

    # REQ-DEV-05, REQ-SAFE-35
    def test_headless_without_virtual_ds_or_mode_schedule_defaults_to_teleop_enabled(
            self):
        """Without `--sim-ds-port(-file)` and without `--mode-schedule`,
        headless sim_gateway keeps the `kDsAttached | kEnabled | kTeleop`
        default."""
        with tempfile.TemporaryDirectory() as tmp, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            config = Path(tmp) / "robot.toml"
            config.write_text(
                '[robot]\nname = "headless_default_test"\nperiod_us = 5000\n'
                'controller_address = "127.0.0.1"\n'
                '[subsystems.test.motors.motor]\ncan_id = 1\n',
                encoding="utf-8")
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(RECV_TIMEOUT_S)
            gateway_port, _ = udp_ports()
            env, _ = _isolated_env(self)

            with subprocess.Popen(
                    [str(binary()), "--config", str(config),
                     "--port", str(gateway_port),
                     "--remote-port", str(receiver.getsockname()[1]),
                     "--duration-s", "0.3"],
                    env=env,
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True) as proc:
                observed = []
                try:
                    for _ in range(MAX_RECV_POLLS):
                        try:
                            packet = receiver.recv(4096)
                        except socket.timeout:
                            if proc.poll() is not None:
                                break
                            continue
                        ds_info = _decode_ds_frame(packet)
                        if ds_info is not None:
                            observed.append(ds_info)
                            if len(observed) >= 3:
                                break
                    stdout, stderr = proc.communicate(timeout=5)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()

                self.assertEqual(proc.returncode, 0, stdout + stderr)
                self.assertGreaterEqual(len(observed), 3, stdout + stderr)
                for flags, alliance, station, match_type, match_num in observed:
                    self.assertEqual(flags, DS_FLAGS_TELEOP_ENABLED)
                    self.assertEqual(alliance, ALLIANCE_BLUE)
                    self.assertEqual(station, 0)
                    self.assertEqual(match_type, 0)
                    self.assertEqual(match_num, 0)


if __name__ == "__main__":
    unittest.main()
