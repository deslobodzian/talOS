"""bridge_client's running_bridge, http_request and http_json against a real
studio_bridge: the yielded port answers, every exit path reaps the process,
and a bridge that exits before listening fails without leaking it."""
import os
from pathlib import Path
import secrets
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bridge_client
from bridge_client import http_json, http_request, running_bridge

TOPIC = "/test/bridge_client/telemetry"


class RunningBridgeTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.webroot = tmp.name
        # The bridge's shm segments stay out of any other test's way.
        self.env = dict(os.environ, TALOS_SHM_NAMESPACE=f"bc_{secrets.token_hex(6)}")

    def test_serves_on_yielded_port_and_reaps_on_exit(self):
        with running_bridge(TOPIC, self.webroot, env=self.env) as (process, port, base_url):
            self.assertEqual(base_url, f"http://127.0.0.1:{port}")
            status, headers, body = http_request(port, "GET", "/system.json")
            self.assertEqual(status, 200)
            self.assertEqual(headers["content-type"], "application/json")
            self.assertIn(b'"talos.system_graph"', body)
            self.assertEqual(http_request(port, "GET", "/no-such-page")[0], 404)
            # A refusal comes back as a status, not an exception.
            status, headers, doc = http_json(port, "POST", "/api/tuning/apply", {})
            self.assertEqual((status, headers["allow"]), (405, "GET"))
            self.assertEqual(doc, {"ok": False, "error": "disabled writes are not enabled"})
        self.assertIsNotNone(process.returncode)

    def test_reaps_when_the_block_raises(self):
        with self.assertRaises(KeyError):
            with running_bridge(TOPIC, self.webroot, env=self.env) as (process, _, _):
                raise KeyError("block failed")
        self.assertIsNotNone(process.returncode)

    def test_bridge_exiting_before_listening_fails_and_is_reaped(self):
        with mock.patch.object(bridge_client, "stop", wraps=bridge_client.stop) as stopped:
            with self.assertRaisesRegex(AssertionError, "exited before listening"):
                with running_bridge(TOPIC, self.webroot, "--no-such-option", env=self.env):
                    self.fail("a bridge refusing its options never listens")
        process = stopped.call_args.args[0][0]
        self.assertIsNotNone(process.returncode)
        self.assertNotEqual(process.returncode, 0)


if __name__ == "__main__":
    unittest.main()
