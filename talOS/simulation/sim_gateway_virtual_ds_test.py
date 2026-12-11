"""Integration: live Virtual-DS UDP input and port-file lifecycle in sim_gateway."""

import math
import os
import secrets
import socket
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path

from _posixshmem import shm_unlink
from python.runfiles import runfiles
from talOS.build.udp_ports import udp_ports
from talOS.memory.shm_name import shm_name

SIM_STATE_TOPIC = "/sim/state"
SIM_CHASSIS_TOPIC = "/sim/state/chassis"
REGISTRY_TOPIC = "/talos_registry.6"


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
    return env


def _encode_virtual_ds(seq, control_flags, flags, alliance, station,
                       axes=(0.0, 0.0), buttons=0, pov=-1):
    """Encodes a VirtualDsPacket matching talOS/driver_station/virtual_ds_wire.h."""
    ds_payload = (
        struct.pack("<QQQIBBBHBfBB", 0, 0, 0, flags, alliance, station, 0, 0, 0,
                    0.0, 0, 0)
        + struct.pack("<BBBBIffhB", 1, 2, 8, 1, buttons, axes[0], axes[1], pov,
                      0)
        + b"\x00" * 5
    )
    return (
        struct.pack("<QHHIQ", 0x534456534F4C4154, 1, control_flags,
                    len(ds_payload), seq)
        + ds_payload
    )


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
                seq=1, control_flags=4, flags=21, alliance=1, station=2,
                axes=(0.5, -0.75), buttons=9, pov=180)

            with subprocess.Popen(
                    [str(binary()), "--config", str(config),
                     "--port", str(gateway_port),
                     "--remote-port", str(receiver.getsockname()[1]),
                     "--mode-schedule", "disabled:5",
                     "--sim-ds-port-file", str(port_file),
                     "--duration-s", "0.4"],
                    env=_isolated_env(self),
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


if __name__ == "__main__":
    unittest.main()
