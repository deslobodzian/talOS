"""Installed bench bundles describe their graph and keep their config identity.

Each bundle is installed the way the robot gets it: tools/deploy.sh install
into a fresh prefix, which copies it as real files (Bazel's sandbox hands
the test a tree of links into the build tree, and install copies a link
that leaves the bundle as the file it names) and runs every member once
without a warning. Then --describe runs every node binary from there, so a
C++ node that cannot load a shared library it links, or a Python node that
cannot import its wheels or start its interpreter (as when Bazel restored the
bundle from its cache with links copied), fails here. The subjects here are
the bench robot's bundles: the deployable one, which carries Studio and which
link and stop qualification install, and the Python bench robot's, with two
Python nodes. The relocation fixture bundle (config `include`/`defaults`/
`path`/`node` overrides, native Python wheels, and staged `lib/` shared
libraries) is tested in `relocation_bundle_test`. A bundle that carries
Studio is described by the command the boot service runs (deploy.sh
enable-boot's systemd ExecStart and launchd ProgramArguments), which must run
its bridge from the install, found through the manifest's [studio] table,
beside the index page of the webroot that table names; one that does not is
asked for Studio with --start-studio-bridge and must describe without a
bridge rather than fail on its absence. Every Python node's venv runs its
runtime's one interpreter, which its bundle holds once under
python/<repository>/. The boot service stops the session through the launcher
alone. Only the deployable bundle's manifest lacks `testonly = true`, which
makes deploy.sh install refuse the others outside a Bazel test
(bundle_builder_test proves the refusal), so they are installed inside
TEST_TMPDIR. Install's refusal of a graph its launcher refuses is
install_check_test's; install's warm-up is warm_up_test's."""

import errno
import glob
import os
import plistlib
import random
import re
import select
import shutil
import signal
import socket
import subprocess
import tempfile
import tomllib
import unittest
from unittest import mock
import urllib.request
import uuid

from python.runfiles import runfiles

from bench.main_processor.bundle_test_support import (
    CLEAN_ENV,
    assert_bundle_holds_no_symlinks,
    assert_installed_bundle_describes,
    assert_single_python_interpreter,
    enable_boot,
)
from bench.main_processor.deploy_test_support import deploy_script
from talOS.build.udp_ports import udp_ports

# Below Linux/macOS OS ephemeral port ranges (32768..65535) so transient
# outbound connections or parallel tests on the host do not grab the probed
# HTTP port while deploy.sh install and node startup run (mirrors
# talOS/build/udp_ports.py).
_TCP_PORT_BASE = 20000
_TCP_PORT_SPAN = 12000


def _free_wildcard_tcp_port():
    """Pick a free TCP port below the OS ephemeral range on wildcard IPv4
    (and IPv6 when available), matching studio_bridge's exclusive wildcard
    listener (studio/bridge/main.cc)."""
    start = random.randrange(_TCP_PORT_SPAN)
    for offset in range(_TCP_PORT_SPAN):
        port = _TCP_PORT_BASE + (start + offset) % _TCP_PORT_SPAN
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s4:
                s4.bind(("0.0.0.0", port))
                if socket.has_ipv6:
                    try:
                        with socket.socket(
                                socket.AF_INET6, socket.SOCK_STREAM) as s6:
                            s6.setsockopt(
                                socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 1)
                            s6.bind(("::", port))
                    except OSError as exc:
                        if exc.errno not in (
                                errno.EAFNOSUPPORT,
                                errno.EPROTONOSUPPORT,
                                errno.EADDRNOTAVAIL):
                            continue
                return port
        except OSError:
            continue
    raise RuntimeError(
        f"no free TCP port in {_TCP_PORT_BASE}-{_TCP_PORT_BASE + _TCP_PORT_SPAN - 1}")


def _studio_bridge_logs(log_dir):
    parts = []
    for path in sorted(glob.glob(os.path.join(log_dir, "*", "studio_bridge.log"))):
        try:
            with open(path, "r", encoding="utf-8", errors="replace") as f:
                parts.append(f"--- {path} ---\n{f.read()}")
        except OSError:
            pass
    return "\n".join(parts)

BUNDLES = (
    "bench/main_processor/bench_bundle",
    "bench/main_processor/bench_py_bundle",
)


class BundleTest(unittest.TestCase):
    # REQ-OPS-34, REQ-OPS-48, REQ-OPS-53: each installed bundle's boot
    # command starts its Studio bridge, the installed tree holds no symlink
    # and its members load from it, and each manifest marks it testonly.
    def test_installed_bundles_describe_with_a_stable_identity(self):
        for name in BUNDLES:
            with self.subTest(name):
                assert_installed_bundle_describes(
                    self,
                    name,
                    expect_testonly=(
                        name != "bench/main_processor/bench_bundle"),
                )

    # REQ-OPS-48
    def test_every_python_node_runs_its_runtimes_one_interpreter(self):
        # The interpreter is most of a bundle's bytes, which a deploy copies
        # to the robot: one copy per Python node, and per name rules_python
        # gives it, made a 14-member robot bundle 749 MB. bench_py_bundle
        # runs two Python nodes, so a second copy fails here.
        for name in BUNDLES:
            with self.subTest(name):
                assert_single_python_interpreter(self, name)

    # REQ-OPS-48: every real talos_bundle tree artifact holds zero symlinks.
    def test_bundles_hold_no_symlinks(self):
        for name in BUNDLES:
            with self.subTest(name):
                assert_bundle_holds_no_symlinks(self, name)

    # REQ-OPS-34: the HTTP port probe stays below the OS ephemeral range and
    # skips ports held on non-loopback IPv4 (127.0.0.2 on Linux, fallback
    # 127.0.0.1 on macOS) or IPv6 loopback ([::1] with IPV6_V6ONLY=1).
    def test_free_wildcard_tcp_port_skips_held_and_stays_below_ephemeral(self):
        def bind_holder(family, addrs, *, v6only=False):
            for port in range(_TCP_PORT_BASE, _TCP_PORT_BASE + _TCP_PORT_SPAN):
                any_addr_available = False
                for addr in addrs:
                    sock = None
                    try:
                        sock = socket.socket(family, socket.SOCK_STREAM)
                        sock.setsockopt(
                            socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                        if v6only:
                            sock.setsockopt(
                                socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 1)
                        sock.bind((addr, port))
                        sock.listen(1)
                        return sock, port
                    except OSError as exc:
                        if sock is not None:
                            sock.close()
                        if exc.errno in (
                                errno.EAFNOSUPPORT, errno.EPROTONOSUPPORT):
                            return None, None
                        if exc.errno == errno.EADDRNOTAVAIL:
                            continue
                        any_addr_available = True
                        break
                if not any_addr_available:
                    return None, None
            return None, None

        holder4, held4 = bind_holder(
            socket.AF_INET, ("127.0.0.2", "127.0.0.1"))
        self.assertIsNotNone(holder4, "could not bind IPv4 TCP holder")
        with holder4:
            with mock.patch("random.randrange",
                            return_value=held4 - _TCP_PORT_BASE):
                chosen4 = _free_wildcard_tcp_port()
        self.assertNotEqual(chosen4, held4)
        self.assertGreaterEqual(chosen4, _TCP_PORT_BASE)
        self.assertLess(chosen4, _TCP_PORT_BASE + _TCP_PORT_SPAN)

        if socket.has_ipv6:
            holder6, held6 = bind_holder(
                socket.AF_INET6, ("::1",), v6only=True)
            if holder6 is not None:
                with holder6:
                    with mock.patch("random.randrange",
                                    return_value=held6 - _TCP_PORT_BASE):
                        chosen6 = _free_wildcard_tcp_port()
                self.assertNotEqual(chosen6, held6)
                self.assertGreaterEqual(chosen6, _TCP_PORT_BASE)
                self.assertLess(chosen6, _TCP_PORT_BASE + _TCP_PORT_SPAN)

    # REQ-OPS-34: an installed Studio bundle started via run.sh serves `/`
    # and `/drive` (200, no-cache, bundled HTML bodies) and content-hashed
    # `/assets/*` (200, public, max-age=31536000, immutable) on the config's
    # non-default `[studio] http_port`.
    def test_installed_studio_bundle_serves_studio_and_drive_over_http(self):
        src = runfiles.Create().Rlocation(
            "_main/bench/main_processor/bench_bundle")
        self.assertTrue(src and os.path.isdir(src), src)
        with tempfile.TemporaryDirectory(
                dir=os.environ["TEST_TMPDIR"],
                ignore_cleanup_errors=True) as tmp:
            copy = os.path.join(tmp, "bundle")
            shutil.copytree(src, copy)
            with open(os.path.join(copy, "bundle_manifest.toml"), "rb") as f:
                manifest = tomllib.load(f)
            http_port = _free_wildcard_tcp_port()
            remote_port, local_port = udp_ports()
            cfg_path = os.path.join(copy, manifest["config_path"])
            os.chmod(cfg_path, 0o644)
            with open(cfg_path, "a", encoding="utf-8") as f:
                f.write(f"\n[studio]\nhttp_port = {http_port}\n")

            prefix = os.path.join(tmp, "prefix")
            subprocess.run(
                ["bash", deploy_script(), "install", copy, "--prefix", prefix,
                 "--no-warm-up"],
                env=CLEAN_ENV, check=True, capture_output=True, text=True,
                timeout=120)
            installed = os.path.realpath(os.path.join(prefix, "current"))
            webroot = os.path.join(installed, manifest["studio"]["webroot"])
            with open(os.path.join(webroot, "index.html"), "rb") as f:
                index_body = f.read()
            with open(os.path.join(webroot, "drive.html"), "rb") as f:
                drive_body = f.read()
            hashed_re = re.compile(r"^.+-([A-Za-z0-9_-]{8})\.[^.]+$")
            assets_dir = os.path.join(webroot, "assets")
            hashed_assets = sorted(
                name for name in os.listdir(assets_dir)
                if hashed_re.match(name)
                and os.path.isfile(os.path.join(assets_dir, name)))
            self.assertTrue(hashed_assets, os.listdir(assets_dir))
            asset_name = hashed_assets[0]
            with open(os.path.join(assets_dir, asset_name), "rb") as f:
                asset_body = f.read()

            log_dir = os.path.join(prefix, "logs")
            env = dict(
                CLEAN_ENV,
                TALOS_LOG_DIR=log_dir,
                # Not the process id: Bazel's sandbox gives each test its
                # own process-id namespace, so two tests at once can both
                # be pid 12, while /dev/shm is the host's.
                TALOS_SHM_NAMESPACE=f"bundle_studio_{uuid.uuid4().hex}",
            )
            proc = subprocess.Popen(
                [os.path.join(installed, "run.sh"), "--sim",
                 "--remote", "127.0.0.1",
                 "--remote-port", str(remote_port),
                 "--local-port", str(local_port)],
                cwd=installed, env=env,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            output_chunks = []
            try:
                marker = f"on http://localhost:{http_port}\n".encode()
                buf = b""
                fd = proc.stdout.fileno()
                while marker not in buf and len(buf) < (1 << 20):
                    ready, _, _ = select.select([fd], [], [], 30)
                    if not ready:
                        break
                    chunk = os.read(fd, 4096)
                    if not chunk:
                        break
                    output_chunks.append(chunk)
                    buf += chunk
                if marker not in buf:
                    bridge_logs = _studio_bridge_logs(log_dir)
                    self.fail(
                        f"studio_bridge did not announce http://localhost:{http_port}:\n"
                        f"{buf.decode(errors='replace')}\n{bridge_logs}")

                for path, expected_cc, expected_body in (
                        ("/", "no-cache", index_body),
                        ("/drive", "no-cache", drive_body),
                        (f"/assets/{asset_name}",
                         "public, max-age=31536000, immutable",
                         asset_body)):
                    with self.subTest(path=path):
                        with urllib.request.urlopen(
                                f"http://127.0.0.1:{http_port}{path}",
                                timeout=5) as resp:
                            self.assertEqual(resp.status, 200)
                            self.assertEqual(
                                resp.headers.get("Cache-Control"), expected_cc)
                            self.assertEqual(resp.read(), expected_body)
            finally:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                try:
                    rest, _ = proc.communicate(timeout=30)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    rest, _ = proc.communicate()
                output_chunks.append(rest or b"")
            full_output = b"".join(output_chunks).decode(errors="replace")
            self.assertEqual(proc.returncode, 0, full_output)


def launcher_stop_timeout_s():
    """The launcher's orderly stop: SIGINT to every member, SIGKILL to any
    still alive kStopTimeout (talOS/launcher/launcher.h) later, then the
    final manifest. Printed by a binary built from that constant."""
    path = runfiles.Create().Rlocation(
        "_main/bench/main_processor/bundle_test_stop_timeout")
    return int(subprocess.run([path], check=True, capture_output=True,
                              text=True, timeout=60).stdout)


class BootServiceTest(unittest.TestCase):
    # REQ-OPS-06
    def test_systemd_stops_through_the_launcher_alone(self):
        # Under systemd's default KillMode=control-group, `systemctl stop`
        # SIGTERMs every member with the launcher: a member that does not
        # declare holds_stop (hardware_node, the simulated gateway, the
        # Studio bridge; a framework node holds it) dies of a signal the
        # launcher did not send, the session exits 255 and the unit is recorded failed.
        # Only the launcher may get the stop; systemd's
        # SIGKILL must come after the launcher's own escalation.
        with tempfile.TemporaryDirectory() as tmp:
            out = enable_boot(os.path.join(tmp, "prefix"), "Linux")
        service = out[out.index("[Service]"):out.index("[Install]")]
        unit = dict(line.split("=", 1) for line in service.splitlines()
                    if "=" in line)
        self.assertEqual(unit.get("KillMode"), "mixed", service)
        stop_s = unit.get("TimeoutStopSec", "")
        self.assertRegex(stop_s, r"^\d+s?$", service)
        self.assertGreater(int(stop_s.rstrip("s")), launcher_stop_timeout_s(),
                           service)

    # REQ-OPS-06
    def test_launchd_sets_exit_timeout_past_launcher_stop_timeout(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = enable_boot(os.path.join(tmp, "prefix"), "Darwin")
        plist = plistlib.loads(
            out[out.index("<?xml"):out.index("</plist>") + 8].encode())
        self.assertIn("ExitTimeOut", plist, plist)
        self.assertIsInstance(plist["ExitTimeOut"], int, plist)
        self.assertGreater(plist["ExitTimeOut"], launcher_stop_timeout_s(),
                           plist)


if __name__ == "__main__":
    unittest.main()
