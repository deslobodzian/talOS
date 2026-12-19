"""Installed bench bundles describe their graph and keep their config identity.

Tests `:bench_bundle` (deployable, carries Studio) and `:bench_py_bundle`
(Python nodes) through `tools/deploy.sh install`, `--describe-only`, Studio
HTTP serving, and `enable-boot` stop timeout contracts."""

import errno
import glob
import os
import random
import re
import select
import shutil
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
    parse_launchd_plist,
    refresh_bundle_config_sha256,
    run_deploy,
    stop_and_drain,
)
from talOS.build.udp_ports import udp_ports

# Below Linux/macOS OS ephemeral port ranges (32768..65535) so transient
# outbound connections or parallel tests do not grab the probed HTTP port.
_TCP_PORT_BASE = 20000
_TCP_PORT_SPAN = 12000

BUNDLES = (
    "bench/main_processor/bench_bundle",
    "bench/main_processor/bench_py_bundle",
)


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
                        with socket.socket(socket.AF_INET6, socket.SOCK_STREAM) as s6:
                            s6.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 1)
                            s6.bind(("::", port))
                    except OSError as exc:
                        if exc.errno not in (errno.EAFNOSUPPORT,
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


class BundleTest(unittest.TestCase):
    # REQ-OPS-34, REQ-OPS-48, REQ-OPS-53: each installed bundle's boot
    # command starts its Studio bridge, the installed tree holds no symlink
    # and its members load from it, and each manifest marks it testonly.
    def test_installed_bundles_describe_with_a_stable_identity(self):
        for name in BUNDLES:
            with self.subTest(name):
                assert_installed_bundle_describes(
                    self, name,
                    expect_testonly=(name != "bench/main_processor/bench_bundle"))

    # REQ-OPS-48
    def test_every_python_node_runs_its_runtimes_one_interpreter(self):
        for name in BUNDLES:
            with self.subTest(name):
                assert_single_python_interpreter(self, name)

    # REQ-OPS-48: every real talos_bundle tree artifact holds zero symlinks.
    def test_bundles_hold_no_symlinks(self):
        for name in BUNDLES:
            with self.subTest(name):
                assert_bundle_holds_no_symlinks(self, name)

    # REQ-OPS-34: the HTTP port probe stays below the OS ephemeral range and
    # skips ports held on IPv4 or IPv6 loopback.
    def test_free_wildcard_tcp_port_skips_held_and_stays_below_ephemeral(self):
        def bind_holder(family, addrs, *, v6only=False):
            for port in range(_TCP_PORT_BASE, _TCP_PORT_BASE + _TCP_PORT_SPAN):
                any_addr_available = False
                for addr in addrs:
                    sock = None
                    try:
                        sock = socket.socket(family, socket.SOCK_STREAM)
                        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                        if v6only:
                            sock.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 1)
                        sock.bind((addr, port))
                        sock.listen(1)
                        return sock, port
                    except OSError as exc:
                        if sock is not None:
                            sock.close()
                        if exc.errno in (errno.EAFNOSUPPORT, errno.EPROTONOSUPPORT):
                            return None, None
                        if exc.errno == errno.EADDRNOTAVAIL:
                            continue
                        any_addr_available = True
                        break
                if not any_addr_available:
                    return None, None
            return None, None

        for family, addrs, v6only, required in (
                (socket.AF_INET, ("127.0.0.2", "127.0.0.1"), False, True),
                (socket.AF_INET6, ("::1",), True, False)):
            if v6only and not socket.has_ipv6:
                continue
            holder, held = bind_holder(family, addrs, v6only=v6only)
            if required:
                self.assertIsNotNone(holder, "could not bind IPv4 TCP holder")
            if holder is None:
                continue
            with holder, mock.patch("random.randrange", return_value=held - _TCP_PORT_BASE):
                chosen = _free_wildcard_tcp_port()
            self.assertNotEqual(chosen, held)
            self.assertGreaterEqual(chosen, _TCP_PORT_BASE)
            self.assertLess(chosen, _TCP_PORT_BASE + _TCP_PORT_SPAN)

    # REQ-OPS-34: an installed Studio bundle started via run.sh serves `/`
    # and `/drive` (200, no-cache, bundled HTML bodies) and content-hashed
    # `/assets/*` (200, public, max-age=31536000, immutable) on `[studio] http_port`.
    def test_installed_studio_bundle_serves_studio_and_drive_over_http(self):
        src = runfiles.Create().Rlocation("_main/bench/main_processor/bench_bundle")
        self.assertTrue(src and os.path.isdir(src), src)
        with tempfile.TemporaryDirectory(
                dir=os.environ["TEST_TMPDIR"], ignore_cleanup_errors=True) as tmp:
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
            refresh_bundle_config_sha256(copy)

            prefix = os.path.join(tmp, "prefix")
            run_deploy("install", copy, "--no-warm-up", prefix=prefix,
                       env=CLEAN_ENV, check=True)
            installed = os.path.realpath(os.path.join(prefix, "current"))
            webroot = os.path.join(installed, manifest["studio"]["webroot"])
            index_body = open(os.path.join(webroot, "index.html"), "rb").read()
            drive_body = open(os.path.join(webroot, "drive.html"), "rb").read()
            hashed_re = re.compile(r"^.+-([A-Za-z0-9_-]{8})\.[^.]+$")
            assets_dir = os.path.join(webroot, "assets")
            hashed_assets = sorted(
                name for name in os.listdir(assets_dir)
                if hashed_re.match(name) and os.path.isfile(os.path.join(assets_dir, name)))
            self.assertTrue(hashed_assets, os.listdir(assets_dir))
            asset_name = hashed_assets[0]
            asset_body = open(os.path.join(assets_dir, asset_name), "rb").read()

            log_dir = os.path.join(prefix, "logs")
            env = dict(CLEAN_ENV, TALOS_LOG_DIR=log_dir,
                       TALOS_SHM_NAMESPACE=f"bundle_studio_{uuid.uuid4().hex}")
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
                    self.fail(
                        f"studio_bridge did not announce http://localhost:{http_port}:\n"
                        f"{buf.decode(errors='replace')}\n{_studio_bridge_logs(log_dir)}")

                for path, expected_cc, expected_body in (
                        ("/", "no-cache", index_body),
                        ("/drive", "no-cache", drive_body),
                        (f"/assets/{asset_name}",
                         "public, max-age=31536000, immutable", asset_body)):
                    with self.subTest(path=path):
                        with urllib.request.urlopen(
                                f"http://127.0.0.1:{http_port}{path}", timeout=5) as resp:
                            self.assertEqual(resp.status, 200)
                            self.assertEqual(resp.headers.get("Cache-Control"), expected_cc)
                            self.assertEqual(resp.read(), expected_body)
            finally:
                rest, _ = stop_and_drain(proc, timeout_s=30)
                output_chunks.append(rest or b"")
            self.assertEqual(proc.returncode, 0,
                             b"".join(output_chunks).decode(errors="replace"))


def launcher_stop_timeout_s():
    path = runfiles.Create().Rlocation("_main/bench/main_processor/bundle_test_stop_timeout")
    return int(subprocess.run([path], check=True, capture_output=True,
                              text=True, timeout=60).stdout)


class BootServiceTest(unittest.TestCase):
    # REQ-OPS-06
    def test_systemd_stops_through_the_launcher_alone(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = enable_boot(os.path.join(tmp, "prefix"), "Linux")
        service = out[out.index("[Service]"):out.index("[Install]")]
        unit = dict(line.split("=", 1) for line in service.splitlines() if "=" in line)
        self.assertEqual(unit.get("KillMode"), "mixed", service)
        stop_s = unit.get("TimeoutStopSec", "")
        self.assertRegex(stop_s, r"^\d+s?$", service)
        self.assertGreater(int(stop_s.rstrip("s")), launcher_stop_timeout_s(), service)

    # REQ-OPS-06
    def test_launchd_sets_exit_timeout_past_launcher_stop_timeout(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = enable_boot(os.path.join(tmp, "prefix"), "Darwin")
        plist = parse_launchd_plist(out)
        self.assertIn("ExitTimeOut", plist, plist)
        self.assertIsInstance(plist["ExitTimeOut"], int, plist)
        self.assertGreater(plist["ExitTimeOut"], launcher_stop_timeout_s(), plist)


if __name__ == "__main__":
    unittest.main()
