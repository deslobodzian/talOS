"""Hermetic unit tests for pretty deploy terminal UI and SystemCore health formatting (REQ-OPS-56)."""

import io
import json
import os
import tempfile
import unittest
from unittest import mock

from tools.robot_cli import deploy_ui as ui_mod


class _FakeStream(io.StringIO):
    """In-memory stream with configurable `isatty()` and `encoding`."""

    def __init__(self, *, tty: bool = False, encoding: str = "utf-8") -> None:
        super().__init__()
        self._tty = tty
        self._encoding = encoding

    @property
    def encoding(self) -> str:
        return self._encoding

    def isatty(self) -> bool:
        return self._tty


class _FakeClock:
    """Deterministic monotonic clock without wall-clock sleep."""

    def __init__(self, now: float = 0.0) -> None:
        self.now = now

    def __call__(self) -> float:
        return self.now

    def advance(self, delta: float) -> None:
        self.now += delta


class DeployUITest(unittest.TestCase):
    # REQ-OPS-56
    def test_formatters_duration_bytes_rate_and_bitrate(self) -> None:
        self.assertEqual(ui_mod.format_duration(0.0), "0.0s")
        self.assertEqual(ui_mod.format_duration(1.46), "1.5s")
        self.assertEqual(ui_mod.format_duration(74.2), "1m 14s")

        self.assertEqual(ui_mod.format_bytes(512), "512 B")
        self.assertEqual(ui_mod.format_bytes(2048), "2.0 KiB")
        self.assertEqual(ui_mod.format_bytes(35 * 1024 * 1024), "35.0 MiB")
        self.assertEqual(ui_mod.format_bytes(2 * 1024 * 1024 * 1024), "2.00 GiB")

        self.assertEqual(ui_mod.format_rate(10 * 1024 * 1024, 0.5), "20.0 MiB/s")
        self.assertEqual(ui_mod.format_rate(1024, 0.01), "")
        self.assertEqual(ui_mod.format_rate(0, 2.0), "")

        self.assertEqual(ui_mod.format_bitrate(1_000_000), "1M")
        self.assertEqual(ui_mod.format_bitrate(10_000_000), "10M")
        self.assertEqual(ui_mod.format_bitrate(500_000), "500k")
        self.assertEqual(ui_mod.format_bitrate(0), "?")

    # REQ-OPS-56
    def test_compute_dir_size_bytes_sums_regular_files_only(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            sub = os.path.join(tmp, "bin")
            os.makedirs(sub)
            with open(os.path.join(tmp, "launcher"), "wb") as fh:
                fh.write(b"x" * 1200)
            with open(os.path.join(sub, "node"), "wb") as fh:
                fh.write(b"y" * 800)
            os.symlink(os.path.join(tmp, "launcher"), os.path.join(sub, "link"))
            self.assertEqual(ui_mod.compute_dir_size_bytes(tmp), 2000)
        self.assertEqual(ui_mod.compute_dir_size_bytes("/nonexistent/path/xyz"), 0)

    # REQ-OPS-56
    def test_non_tty_and_no_color_emit_zero_ansi_or_cr_and_ascii_fallback(self) -> None:
        clock = _FakeClock(10.0)
        out = _FakeStream(tty=False, encoding="ascii")
        err = _FakeStream(tty=False, encoding="ascii")
        ui = ui_mod.DeployUI(stdout=out, stderr=err, monotonic=clock)
        self.assertFalse(ui.color)
        self.assertFalse(ui.is_tty)

        ui.plan_card("talOS SystemCore Deploy", [("Target", "systemcore@robot.local", "bold")], subtitle="Team 1234")
        with ui.step(1, 2, "Connect & preflight") as st:
            clock.advance(0.6)
            st.ok("Linux aarch64")
        with ui.step(2, 2, "Build bundle", spin=False, streaming_note="//main_processor:robot_bundle") as st:
            clock.advance(2.4)
            st.ok("12 ELFs")
        ui.summary_card("SystemCore deployed and verified", [("Studio", "http://robot.local:5804/", "accent")])

        rendered = out.getvalue()
        self.assertNotIn("\033[", rendered)
        self.assertNotIn("\r", rendered)
        self.assertIn("[ok]", rendered)
        self.assertIn("[1/2] Connect & preflight", rendered)
        self.assertIn("(0.6s)", rendered)
        self.assertIn("(3.0s)", rendered)

        out_tty_nc = _FakeStream(tty=True, encoding="utf-8")
        ui_nc = ui_mod.DeployUI(stdout=out_tty_nc, stderr=err, no_color=True, monotonic=clock)
        self.assertFalse(ui_nc.color)
        ui_nc.banner("Header")
        self.assertNotIn("\033[", out_tty_nc.getvalue())

    # REQ-OPS-56
    def test_tty_color_and_step_exception_marks_step_failed_cleanly(self) -> None:
        clock = _FakeClock(0.0)
        out = _FakeStream(tty=True, encoding="utf-8")
        err = _FakeStream(tty=True, encoding="utf-8")
        with mock.patch.dict(os.environ, {"TERM": "xterm-256color"}, clear=False):
            os.environ.pop("NO_COLOR", None)
            ui = ui_mod.DeployUI(stdout=out, stderr=err, monotonic=clock)
            self.assertTrue(ui.color)
            self.assertTrue(ui.utf8)

            with self.assertRaisesRegex(RuntimeError, "boom"):
                with ui.step(1, 3, "Verify live robot", spin=False):
                    clock.advance(1.2)
                    raise RuntimeError("boom")

            ui.error("deploy aborted", tail_lines=("line1", "line2"), hints=("run `./robot logs`",))

        rendered = out.getvalue()
        self.assertIn("\033[", rendered)
        self.assertIn("\u2717", rendered)
        self.assertIn("(1.2s)", rendered)
        err_txt = err.getvalue()
        self.assertIn("deploy aborted", err_txt)
        self.assertIn("| line1", err_txt)
        self.assertIn("run `./robot logs`", err_txt)

    # REQ-OPS-56
    def test_format_health_rows_healthy_and_warning_states(self) -> None:
        healthy_json = json.dumps({
            "can": [{
                "name": "can_s2", "fd": True, "state": "ERROR-ACTIVE",
                "bitrate": 1_000_000, "dbitrate": 10_000_000, "errors": 0,
            }],
            "phoenix": {"total": 13, "pro": 13, "fd": 13, "unlicensed": []},
            "hardware_log": {"error_count": 0, "samples": []},
        })
        parsed = ui_mod.parse_systemcore_health(healthy_json)
        rows, notices = ui_mod.format_health_rows(parsed)
        self.assertEqual(notices, [])
        self.assertEqual(rows, [
            ("CAN bus", "can_s2 (CAN FD 1M/10M, ERROR-ACTIVE, 0 err)", "ok"),
            ("Phoenix", "13/13 Pro licensed, 13/13 CAN FD", "ok"),
            ("Hardware", "0 errors in hardware_node.log", "ok"),
        ])

        degraded_json = json.dumps({
            "can": [{
                "name": "can_s2", "fd": False, "state": "ERROR-PASSIVE",
                "bitrate": 1_000_000, "dbitrate": 0, "errors": 4,
            }],
            "phoenix": {"total": 13, "pro": 12, "fd": 13, "unlicensed": ["back_left_steer"]},
            "hardware_log": {"error_count": 2, "samples": ["UsingProFeatureOnUnlicensedDevice"]},
        })
        rows_bad, notices_bad = ui_mod.format_health_rows(ui_mod.parse_systemcore_health(degraded_json))
        self.assertEqual([tone for _, _, tone in rows_bad], ["warn", "warn", "warn"])
        self.assertTrue(any("back_left_steer" in n for n in notices_bad))
        self.assertTrue(any("UsingProFeatureOnUnlicensedDevice" in n for n in notices_bad))

        self.assertIsNone(ui_mod.parse_systemcore_health(""))
        self.assertIsNone(ui_mod.parse_systemcore_health("not-json"))
        self.assertEqual(ui_mod.format_health_rows(None), ([], []))

    # REQ-OPS-56
    def test_build_deploy_summary_includes_clickable_studio_url_and_health(self) -> None:
        with mock.patch.object(ui_mod, "resolve_display_ip", return_value="10.12.34.2"):
            rows, notices = ui_mod.build_deploy_summary(
                bare_host="robot.local",
                studio_url="http://robot.local:5804/",
                studio_enabled=True,
                studio_verified=True,
                vres={
                    "bundle": "20261223_210000_1",
                    "session_id": "999",
                    "git_revision": "abcdef1234567890",
                    "config_sha256": "0123456789abcdef9999",
                },
                rev_len=12,
                sha_len=16,
                health={
                    "can": [{"name": "can_s2", "fd": True, "state": "ERROR-ACTIVE", "bitrate": 1000000, "dbitrate": 10000000, "errors": 0}],
                    "phoenix": {"total": 13, "pro": 13, "fd": 13, "unlicensed": []},
                    "hardware_log": {"error_count": 0, "samples": []},
                },
            )
        self.assertEqual(notices, [])
        row_map = {k: (v, t) for k, v, t in rows}
        self.assertEqual(row_map["Studio"], ("http://robot.local:5804/ (10.12.34.2)", "accent"))
        self.assertEqual(row_map["Bundle"], ("20261223_210000_1", "bold"))
        self.assertEqual(row_map["Revision"], ("abcdef123456", "plain"))
        self.assertEqual(row_map["Config SHA"], ("0123456789abcdef (matches)", "ok"))
        self.assertEqual(row_map["Phoenix"], ("13/13 Pro licensed, 13/13 CAN FD", "ok"))

    # REQ-OPS-56
    def test_source_summary_and_resolve_display_ip(self) -> None:
        self.assertEqual(ui_mod.format_source_summary("abc123", "main", 0), ("main @ abc123 (clean)", "ok"))
        self.assertEqual(ui_mod.format_source_summary("abc123", "main", 1), ("main @ abc123 (1 uncommitted change)", "warn"))
        self.assertEqual(ui_mod.format_source_summary("abc123", "", 3), ("abc123 (3 uncommitted changes)", "warn"))
        self.assertEqual(ui_mod.format_source_summary("", "", 0), ("nogit", "dim"))
        with mock.patch("socket.gethostbyname", side_effect=AssertionError("must not resolve IP literal")):
            self.assertEqual(ui_mod.resolve_display_ip("10.12.34.2"), "")


if __name__ == "__main__":
    unittest.main()
