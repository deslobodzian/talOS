"""A bridge refuses a port another listener already holds, and says so."""
import errno
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from bridge_client import assert_http_status, bound_port, stop

# Bounds only a hang: a refused listen ends the bridge in milliseconds.
HANG_S = 20


def held_port():
    """A listening socket on the wildcard address, with the options uSockets
    gives every listener it is not told to keep exclusive (SO_REUSEADDR and
    SO_REUSEPORT, dual-stack where the host has IPv6): another bridge, as the
    kernel sees it. Returns (socket, port)."""
    try:
        holder = socket.socket(socket.AF_INET6, socket.SOCK_STREAM)
        holder.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
        address = ("::", 0)
    except OSError:
        holder = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        address = ("0.0.0.0", 0)
    holder.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    holder.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    holder.bind(address)
    holder.listen()
    return holder, holder.getsockname()[1]


def held_loopback_port():
    """A listening socket bound explicitly to 127.0.0.1 with SO_REUSEADDR
    (no SO_REUSEPORT): the common local HTTP server shape that macOS/BSD
    allows a wildcard [::]:port bind with SO_REUSEADDR to overlap and then
    silently hijacks loopback traffic away from."""
    holder = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    holder.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    holder.bind(("127.0.0.1", 0))
    holder.listen()
    return holder, holder.getsockname()[1]


class Listen(unittest.TestCase):
    # REQ-OPS-34
    def test_a_port_another_listener_holds_is_refused(self):
        """uSockets sets SO_REUSEPORT on a listener unless told
        LIBUS_LISTEN_EXCLUSIVE_PORT, so a second bridge on the robot's port
        (a developer's ./sim.sh on the robot computer) bound beside the first
        and the kernel split /drive connections between two sessions. The
        bridge now listens exclusively: its listen fails, it exits nonzero
        and names the port, and the launcher's restart bound ends it."""
        workspace = Path(os.environ["TEST_SRCDIR"]) / os.environ.get("TEST_WORKSPACE", "_main")
        holder, port = held_port()
        with holder, tempfile.TemporaryDirectory() as webroot:
            bridge = subprocess.Popen(
                [str(workspace / "studio/bridge/studio_bridge"),
                 f"/test/telemetry/l{os.getpid()}", str(port), webroot],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            try:
                out, err = bridge.communicate(timeout=HANG_S)
            except subprocess.TimeoutExpired:
                bridge.kill()
                out, err = bridge.communicate()
                self.fail(f"bridge listened on held port {port}: {out!r}")
            self.assertNotEqual(bridge.returncode, 0, out)
            self.assertNotIn("listening", out)
            self.assertIn(f"cannot listen on port {port}", err)

    # REQ-OPS-34
    def test_a_port_held_on_loopback_is_refused(self):
        """A wildcard bridge refuses a port held on 127.0.0.1.

        On macOS/BSD, uSockets' SO_REUSEADDR lets a wildcard [::]:port bind
        succeed alongside an existing 127.0.0.1:port listener, after which the
        kernel routes loopback traffic to the other listener instead of the
        bridge. Refusing loopback-held ports enforces exclusive ownership on
        both Linux and macOS.
        """
        workspace = Path(os.environ["TEST_SRCDIR"]) / os.environ.get("TEST_WORKSPACE", "_main")
        holder, port = held_loopback_port()
        with holder, tempfile.TemporaryDirectory() as webroot:
            bridge = subprocess.Popen(
                [str(workspace / "studio/bridge/studio_bridge"),
                 f"/test/telemetry/lb{os.getpid()}", str(port), webroot],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            try:
                out, err = bridge.communicate(timeout=HANG_S)
            except subprocess.TimeoutExpired:
                bridge.kill()
                out, err = bridge.communicate()
                self.fail(f"bridge listened on loopback-held port {port}: {out!r}")
            self.assertNotEqual(bridge.returncode, 0, out)
            self.assertNotIn("listening", out)
            self.assertIn(f"cannot listen on port {port}", err)

    # REQ-OPS-34
    def test_loopback_bound_bridge_blocks_reuseaddr_hijack(self):
        """With --host 127.0.0.1 on port 0, no competing 127.0.0.1 SO_REUSEADDR
        listener can bind the same port and hijack loopback requests."""
        workspace = Path(os.environ["TEST_SRCDIR"]) / os.environ.get("TEST_WORKSPACE", "_main")
        bridge_bin = str(workspace / "studio/bridge/studio_bridge")
        topic = f"/test/telemetry/lh{os.getpid()}"
        with tempfile.TemporaryDirectory() as webroot:
            # Empty --host is rejected with exit status 2.
            bad = subprocess.run(
                [bridge_bin, topic, "0", webroot, "--host="],
                capture_output=True, text=True, timeout=HANG_S)
            self.assertEqual(bad.returncode, 2, bad.stderr)

            bridge = subprocess.Popen(
                [bridge_bin, topic, "0", webroot, "--host", "127.0.0.1"],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            try:
                port = bound_port(bridge)
                hijacker = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                try:
                    hijacker.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    with self.assertRaises(OSError) as conflict:
                        hijacker.bind(("127.0.0.1", port))
                    self.assertEqual(conflict.exception.errno, errno.EADDRINUSE,
                                     conflict.exception)
                finally:
                    hijacker.close()
                assert_http_status(
                    self, f"http://127.0.0.1:{port}/drive/layout.json", 404, port)
            finally:
                stop([bridge])
                if bridge.stderr:
                    bridge.stderr.close()
                self.assertEqual(bridge.returncode, 0)


if __name__ == "__main__":
    unittest.main()
