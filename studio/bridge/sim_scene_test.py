"""Tests read-only GET /sim/scene.json on studio_bridge (REQ-DEV-56, REQ-SAFE-35)."""

import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from bridge_client import bridge_binaries, http_request, running_bridge


MAX_SIM_SCENE_BYTES = 256 * 1024


class SimSceneEndpointTest(unittest.TestCase):
    # REQ-DEV-56, REQ-SAFE-35
    def test_sim_scene_serves_200_404_413_no_store_and_rejects_non_get(self):
        topic = f"/test/telemetry/sim_scene_{os.getpid()}"
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            webroot = tmp_path / "webroot"
            webroot.mkdir()
            scene_path = tmp_path / "sim_scene.json"

            # 1. Without --sim-scene: GET /sim/scene.json -> 404 + no-store.
            with running_bridge(topic, webroot) as (bare, bare_port, _):
                status, headers, _ = http_request(bare_port, "GET", "/sim/scene.json")
                self.assertEqual(status, 404)
                self.assertEqual(headers.get("cache-control"), "no-store")
                self.assertEqual(headers.get("x-content-type-options"), "nosniff")
            self.assertEqual(bare.returncode, 0)

            # 2. With --sim-scene pointing to a path not yet created: 404.
            with running_bridge(topic, webroot, "--sim-scene", scene_path) as (
                bridge, port, _
            ):
                status, headers, _ = http_request(port, "GET", "/sim/scene.json")
                self.assertEqual(status, 404)
                self.assertEqual(headers.get("cache-control"), "no-store")

                # 3. Valid JSON scene: 200 OK, application/json; charset=utf-8, no-store.
                scene_doc = {
                    "version": 1,
                    "field": {"length_m": 12.0, "width_m": 6.0, "geoms": []},
                    "robot": {
                        "frame_m": [0.6858, 0.6858, 0.12],
                        "bumper_m": [0.85, 0.85, 0.14],
                        "bumper_z_m": 0.10,
                        "wheel_radius_m": 0.0508,
                        "wheel_width_m": 0.038,
                        "modules": [
                            {"name": "fl", "pos_m": [0.273, 0.273, 0.0508]}
                        ],
                    },
                    "cameras": [],
                    "tags": [],
                }
                scene_bytes = json.dumps(scene_doc).encode("utf-8")
                scene_path.write_bytes(scene_bytes)

                status, headers, body = http_request(port, "GET", "/sim/scene.json")
                self.assertEqual(status, 200)
                self.assertEqual(
                    headers.get("content-type"),
                    "application/json; charset=utf-8",
                )
                self.assertEqual(headers.get("cache-control"), "no-store")
                self.assertEqual(headers.get("x-content-type-options"), "nosniff")
                self.assertEqual(body, scene_bytes)

                # 4. Exact 256 KiB boundary succeeds (200).
                prefix = b'{"version":1,"pad":"'
                suffix = b'"}'
                exact_pad = MAX_SIM_SCENE_BYTES - len(prefix) - len(suffix)
                exact_bytes = prefix + (b"a" * exact_pad) + suffix
                self.assertEqual(len(exact_bytes), MAX_SIM_SCENE_BYTES)
                scene_path.write_bytes(exact_bytes)

                status, headers, body = http_request(port, "GET", "/sim/scene.json")
                self.assertEqual(status, 200)
                self.assertEqual(headers.get("cache-control"), "no-store")
                self.assertEqual(body, exact_bytes)

                # 5. 256 KiB + 1 byte is rejected with 413 + no-store.
                over_bytes = prefix + (b"a" * (exact_pad + 1)) + suffix
                self.assertEqual(len(over_bytes), MAX_SIM_SCENE_BYTES + 1)
                scene_path.write_bytes(over_bytes)

                status, headers, _ = http_request(port, "GET", "/sim/scene.json")
                self.assertEqual(status, 413)
                self.assertEqual(headers.get("cache-control"), "no-store")

                # 5b. Empty 0-byte scene file is rejected with 404 (not empty 200 JSON).
                scene_path.write_bytes(b"")
                status, headers, _ = http_request(port, "GET", "/sim/scene.json")
                self.assertEqual(status, 404)
                self.assertEqual(headers.get("cache-control"), "no-store")

                # 5c. Symlinked scene file is refused with 404 via O_NOFOLLOW (REQ-SAFE-35).
                outside = scene_path.parent / "outside_secret.json"
                outside.write_bytes(scene_bytes)
                scene_path.unlink()
                scene_path.symlink_to(outside)
                status, headers, _ = http_request(port, "GET", "/sim/scene.json")
                self.assertEqual(status, 404)
                self.assertEqual(headers.get("cache-control"), "no-store")
                scene_path.unlink()

                # Restore valid scene and verify non-GET methods are refused (REQ-SAFE-35).
                scene_path.write_bytes(scene_bytes)
                for method in ("POST", "PUT", "DELETE"):
                    with socket.create_connection(("127.0.0.1", port), timeout=3) as sock:
                        sock.sendall(
                            f"{method} /sim/scene.json HTTP/1.1\r\n"
                            f"Host: 127.0.0.1:{port}\r\n"
                            f"Content-Length: 0\r\n"
                            f"Connection: close\r\n\r\n".encode("ascii")
                        )
                        reply = sock.recv(2048)
                    self.assertIn(b"405 Method Not Allowed", reply, method)
                    self.assertIn(b"Allow: GET", reply, method)
                    self.assertIn(b"Cache-Control: no-store", reply, method)
            self.assertEqual(bridge.returncode, 0)

            # 6. `--sim-scene=PATH` equals-form works identically.
            with running_bridge(topic, webroot, f"--sim-scene={scene_path}") as (
                eq_bridge, eq_port, _
            ):
                status, headers, body = http_request(eq_port, "GET", "/sim/scene.json")
                self.assertEqual(status, 200)
                self.assertEqual(headers.get("cache-control"), "no-store")
                self.assertEqual(body, scene_bytes)
            self.assertEqual(eq_bridge.returncode, 0)

    # REQ-DEV-56, REQ-SAFE-35
    def test_sim_scene_option_validation_and_describe(self):
        binary = str(bridge_binaries() / "studio_bridge")
        for bad_args in (["--sim-scene"], ["--sim-scene="]):
            proc = subprocess.run(
                [binary, *bad_args],
                capture_output=True,
                text=True,
                timeout=15,
            )
            self.assertEqual(proc.returncode, 2, bad_args)
            self.assertIn("--sim-scene", proc.stderr)

        # --describe accepts --sim-scene and stays strictly read-only.
        describe = subprocess.run(
            [binary, "--describe", "--sim-scene", "/nonexistent/sim_scene.json"],
            capture_output=True,
            text=True,
            timeout=15,
        )
        self.assertEqual(describe.returncode, 0, describe.stderr)
        doc = json.loads(describe.stdout)
        for source in doc["sources"]:
            self.assertIn(source["kind"], ("WATCHER", "FETCHER", "TIMER"))


if __name__ == "__main__":
    unittest.main()
