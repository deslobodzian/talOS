"""Hermetic unit tests for pretty deploy terminal UI and SystemCore health formatting (REQ-OPS-56)."""

import ast
import http.client
import io
import json
import os
import subprocess
import sys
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

    @staticmethod
    def _run_probe_script(
        prefix: str, ip_stdout: str, session_id: str = ""
    ) -> dict:
        """Execute SYSTEMCORE_HEALTH_PROBE_SCRIPT hermetically with stubbed ip + HTTP."""
        out = io.StringIO()

        def fake_subproc_run(argv, **_kw):
            if argv[:2] == ["ip", "-s"]:
                return subprocess.CompletedProcess(argv, 0, ip_stdout, "")
            raise AssertionError(f"unexpected subprocess.run: {argv}")

        class _NoPhoenixConn:
            def __init__(self, *_a, **_kw):
                pass

            def request(self, *_a, **_kw):
                raise ConnectionRefusedError("stubbed")

        with mock.patch.object(subprocess, "run", side_effect=fake_subproc_run), \
             mock.patch.object(http.client, "HTTPConnection", _NoPhoenixConn), \
             mock.patch.object(sys, "argv", ["probe", prefix, session_id]), \
             mock.patch.object(sys, "stdout", out):
            exec(compile(ui_mod.SYSTEMCORE_HEALTH_PROBE_SCRIPT, "<probe>", "exec"), {})
        parsed = ui_mod.parse_systemcore_health(out.getvalue())
        assert parsed is not None
        return parsed

    @staticmethod
    def _sample_systemcore_ip_output() -> str:
        def _idle_block(idx: int, name: str) -> str:
            return (
                f"{idx}: {name}: <NOARP,UP,LOWER_UP,ECHO> mtu 16 qdisc pfifo_fast state UP mode DEFAULT qlen 10\n"
                "    link/can  promiscuity 0 minmtu 0 maxmtu 0\n"
                "    can state ERROR-PASSIVE (berr-counter tx 0 rx 0) restart-ms 100\n"
                "      bitrate 1000000 sample-point 0.750\n"
                "      re-started bus-errors arbit-lost error-warn error-pass bus-off\n"
                "      0          0          0          0          0          0\n"
                "    RX:  bytes packets errors dropped  missed   mcast\n"
                "             0       0      0       0       0       0\n"
                "    TX:  bytes packets errors dropped carrier collsns\n"
                "             0       0      0       0       0       0\n"
            )

        can_s2_block = (
            "5: can_s2: <NOARP,UP,LOWER_UP,ECHO> mtu 72 qdisc pfifo_fast state UP mode DEFAULT qlen 10\n"
            "    link/can  promiscuity 0 minmtu 0 maxmtu 0\n"
            "    can <FD,TDC-AUTO> state ERROR-ACTIVE (berr-counter tx 0 rx 0) restart-ms 100\n"
            "      bitrate 1000000 sample-point 0.750\n"
            "      dbitrate 10000000 dsample-point 0.750\n"
            "      re-started bus-errors arbit-lost error-warn error-pass bus-off\n"
            "      0          1          0          0          0          0\n"
            "    RX:  bytes packets errors dropped  missed   mcast\n"
            "        320000    5000      0       0       0       0\n"
            "    TX:  bytes packets errors dropped carrier collsns\n"
            "         64000    1000      0       0       0       0\n"
        )
        return (
            _idle_block(3, "can_s4")
            + _idle_block(4, "can_s3")
            + can_s2_block
            + _idle_block(6, "can_s1")
            + _idle_block(7, "can_s0")
        )

    # REQ-OPS-56
    def test_systemcore_health_probe_script_parses_ip_counters_and_deployed_config(self) -> None:
        ast.parse(
            ui_mod.SYSTEMCORE_HEALTH_PROBE_SCRIPT,
            filename="<systemcore_health_probe>",
            feature_version=(3, 9),
        )
        with tempfile.TemporaryDirectory() as tmp:
            bundle = os.path.join(tmp, "bundles", "b1")
            os.makedirs(os.path.join(bundle, "config", "subsystems"))
            with open(os.path.join(bundle, "bundle_manifest.toml"), "w", encoding="utf-8") as fh:
                fh.write('config_path = "config/robot_field.toml"\n')
            with open(os.path.join(bundle, "config", "robot_field.toml"), "w", encoding="utf-8") as fh:
                fh.write(
                    "[robot]\n"
                    "# bus = \"can_s0\" (commented out)\n"
                    "systemcore_can_s2_fd = true  # 10M CTRE CAN FD\n"
                )
            with open(
                os.path.join(bundle, "config", "subsystems", "drivetrain.toml"),
                "w",
                encoding="utf-8",
            ) as fh:
                fh.write(
                    "[motors.fl]\n"
                    'bus = "can_s2"\n'
                    '# bus = "can_s1"\n'
                )
            os.symlink(bundle, os.path.join(tmp, "current"))

            parsed = self._run_probe_script(tmp, self._sample_systemcore_ip_output())
            self.assertEqual(parsed["configured_buses"], ["can_s2"])
            self.assertTrue(parsed["can_s2_fd_expected"])
            by_name = {entry["name"]: entry for entry in parsed["can"]}
            self.assertEqual(set(by_name), {"can_s0", "can_s1", "can_s2", "can_s3", "can_s4"})
            self.assertEqual(by_name["can_s2"]["rx_packets"], 5000)
            self.assertEqual(by_name["can_s2"]["tx_packets"], 1000)
            self.assertEqual(by_name["can_s2"]["tx_err"], 0)
            self.assertEqual(by_name["can_s2"]["rx_err"], 0)
            self.assertEqual(by_name["can_s2"]["errors"], 1)
            self.assertEqual(by_name["can_s0"]["rx_packets"], 0)
            self.assertEqual(by_name["can_s0"]["tx_err"], 0)
            self.assertEqual(by_name["can_s0"]["rx_err"], 0)

            rows, notices = ui_mod.format_health_rows(parsed)
            self.assertEqual(notices, [])
            self.assertEqual(
                rows,
                [("CAN bus", "can_s2 (CAN FD 1M/10M, ERROR-ACTIVE, 1 err); +4 idle ports", "ok")],
            )

            # Commented-out systemcore_can_s2_fd must not set can_s2_fd_expected,
            # and bus = "rio" maps to SystemCore's default can_s2.
            with open(os.path.join(bundle, "config", "robot_field.toml"), "w", encoding="utf-8") as fh:
                fh.write("# systemcore_can_s2_fd = true in another config\n[robot]\n")
            with open(
                os.path.join(bundle, "config", "subsystems", "drivetrain.toml"),
                "w",
                encoding="utf-8",
            ) as fh:
                fh.write('[motors.fl]\nbus = "rio"\n')
            parsed_no_fd = self._run_probe_script(tmp, self._sample_systemcore_ip_output())
            self.assertEqual(parsed_no_fd["configured_buses"], ["can_s2"])
            self.assertFalse(parsed_no_fd["can_s2_fd_expected"])

        # Unreadable/missing prefix/current fails open to empty configured_buses,
        # and absent berr-counter yields None tx_err/rx_err.
        no_berr_ip = (
            "5: can_s2: <NOARP,UP,LOWER_UP,ECHO> mtu 72 state UP\n"
            "    can <FD> state ERROR-ACTIVE restart-ms 100\n"
            "      bitrate 1000000\n"
            "      dbitrate 10000000\n"
            "    RX: bytes packets errors dropped overrun mcast\n"
            "        1280 20 0 0 0 0\n"
            "    TX: bytes packets errors dropped carrier collsns\n"
            "         640 10 0 0 0 0\n"
            "6: can_s0: <NOARP,UP,LOWER_UP,ECHO> mtu 16 state UP\n"
            "    can state ERROR-WARNING (berr-counter tx 12 rx 3) restart-ms 100\n"
            "      bitrate 1000000\n"
            "    RX: bytes packets errors dropped overrun mcast\n"
            "        640 10 1 0 0 0\n"
            "    TX: bytes packets errors dropped carrier collsns\n"
            "        320 5 0 0 0 0\n"
        )
        parsed_missing = self._run_probe_script("/nonexistent/talos/prefix", no_berr_ip)
        self.assertEqual(parsed_missing["configured_buses"], [])
        self.assertFalse(parsed_missing["can_s2_fd_expected"])
        self.assertIsNone(parsed_missing["can"][0]["tx_err"])
        self.assertIsNone(parsed_missing["can"][0]["rx_err"])
        self.assertEqual(parsed_missing["can"][0]["rx_packets"], 20)
        self.assertEqual(parsed_missing["can"][0]["tx_packets"], 10)
        self.assertEqual(parsed_missing["can"][1]["tx_err"], 12)
        self.assertEqual(parsed_missing["can"][1]["rx_err"], 3)

        # Flat prefix/current/*.toml and inline tables are also discovered.
        with tempfile.TemporaryDirectory() as flat_tmp:
            cur = os.path.join(flat_tmp, "current")
            os.makedirs(cur)
            with open(os.path.join(cur, "robot.toml"), "w", encoding="utf-8") as fh:
                fh.write('fl = { can_id = 1, bus = "can_s0" }\n')
            parsed_flat = self._run_probe_script(flat_tmp, no_berr_ip)
            self.assertEqual(parsed_flat["configured_buses"], ["can_s0"])
            self.assertFalse(parsed_flat["can_s2_fd_expected"])

    # REQ-OPS-56
    def test_format_health_rows_systemcore_snapshot_and_fault_grading(self) -> None:
        def _idle(name: str) -> dict:
            return {
                "name": name,
                "fd": False,
                "state": "ERROR-PASSIVE",
                "bitrate": 1_000_000,
                "dbitrate": 0,
                "errors": 0,
                "rx_packets": 0,
                "tx_packets": 0,
                "tx_err": 0,
                "rx_err": 0,
            }

        def _can_s2(**overrides) -> dict:
            base = {
                "name": "can_s2",
                "fd": True,
                "state": "ERROR-ACTIVE",
                "bitrate": 1_000_000,
                "dbitrate": 10_000_000,
                "errors": 1,
                "rx_packets": 5000,
                "tx_packets": 1000,
                "tx_err": 0,
                "rx_err": 0,
            }
            base.update(overrides)
            return base

        # Exact SystemCore 5-port snapshot with 1 boot-switch transient err on can_s2 -> ok.
        snap = {
            "can": [_idle("can_s4"), _idle("can_s3"), _can_s2(), _idle("can_s1"), _idle("can_s0")],
            "configured_buses": ["can_s2"],
            "can_s2_fd_expected": True,
        }
        rows, notices = ui_mod.format_health_rows(snap)
        self.assertEqual(notices, [])
        self.assertEqual(
            rows,
            [("CAN bus", "can_s2 (CAN FD 1M/10M, ERROR-ACTIVE, 1 err); +4 idle ports", "ok")],
        )

        # Same snapshot when configured_buses is absent/empty still ignores idle unplugged ports.
        rows_unconf, _ = ui_mod.format_health_rows({"can": snap["can"]})
        self.assertEqual(
            rows_unconf,
            [("CAN bus", "can_s2 (CAN FD 1M/10M, ERROR-ACTIVE, 1 err); +4 idle ports", "ok")],
        )

        # CAN 2.0 on can_s2 is ok when FD is not expected and errors == 0.
        rows_can20_ok, _ = ui_mod.format_health_rows({
            "can": [_can_s2(fd=False, dbitrate=0, errors=0), _idle("can_s0")],
            "configured_buses": ["can_s2"],
            "can_s2_fd_expected": False,
        })
        self.assertEqual(
            rows_can20_ok,
            [("CAN bus", "can_s2 (CAN 2.0 1M, ERROR-ACTIVE, 0 err); +1 idle port", "ok")],
        )

        # Transient error bound: errors == CAN_FD_SWITCH_TRANSIENT_ERR_MAX is ok, +1 warns.
        rows_at_max, _ = ui_mod.format_health_rows({
            "can": [_can_s2(errors=ui_mod.CAN_FD_SWITCH_TRANSIENT_ERR_MAX)],
            "configured_buses": ["can_s2"],
            "can_s2_fd_expected": True,
        })
        self.assertEqual(rows_at_max[0][2], "ok")

        # Unconfigured bus actively receiving traffic is still displayed and graded.
        active_s0 = _idle("can_s0")
        active_s0.update({"state": "ERROR-ACTIVE", "rx_packets": 250})
        rows_extra_active, _ = ui_mod.format_health_rows({
            "can": [_can_s2(), active_s0, _idle("can_s1")],
            "configured_buses": ["can_s2"],
            "can_s2_fd_expected": True,
        })
        self.assertEqual(rows_extra_active[0][2], "ok")
        self.assertIn("can_s0 (CAN 2.0 1M, ERROR-ACTIVE, 0 err)", rows_extra_active[0][1])
        self.assertIn("+1 idle port", rows_extra_active[0][1])

        # Real failure cases MUST still warn.
        fault_cases = [
            (
                "can_s2 cumulative errors just above transient bound",
                {
                    "can": [_can_s2(errors=ui_mod.CAN_FD_SWITCH_TRANSIENT_ERR_MAX + 1)],
                    "configured_buses": ["can_s2"],
                    "can_s2_fd_expected": True,
                },
            ),
            (
                "can_s2 ERROR-PASSIVE",
                {
                    "can": [_idle("can_s4"), _can_s2(state="ERROR-PASSIVE", errors=0), _idle("can_s0")],
                    "configured_buses": ["can_s2"],
                    "can_s2_fd_expected": True,
                },
            ),
            (
                "can_s2 BUS-OFF",
                {
                    "can": [_can_s2(state="BUS-OFF", errors=0)],
                    "configured_buses": ["can_s2"],
                    "can_s2_fd_expected": True,
                },
            ),
            (
                "can_s2 live tx_err > 0",
                {
                    "can": [_can_s2(tx_err=8, rx_err=0, errors=1), _idle("can_s0")],
                    "configured_buses": ["can_s2"],
                    "can_s2_fd_expected": True,
                },
            ),
            (
                "can_s2 live rx_err > 0",
                {
                    "can": [_can_s2(tx_err=0, rx_err=3, errors=0)],
                    "configured_buses": ["can_s2"],
                    "can_s2_fd_expected": True,
                },
            ),
            (
                "can_s2 cumulative errors exceed transient bound",
                {
                    "can": [_can_s2(errors=10), _idle("can_s0")],
                    "configured_buses": ["can_s2"],
                    "can_s2_fd_expected": True,
                },
            ),
            (
                "can_s2 stuck on CAN 2.0 when FD expected",
                {
                    "can": [_can_s2(fd=False, dbitrate=0, errors=0), _idle("can_s0")],
                    "configured_buses": ["can_s2"],
                    "can_s2_fd_expected": True,
                },
            ),
            (
                "configured native port missing/down",
                {
                    "can": [_idle("can_s0"), _idle("can_s1")],
                    "configured_buses": ["can_s2"],
                    "can_s2_fd_expected": True,
                },
            ),
            (
                "CAN 2.0 bus with 1 err does not get FD switch tolerance",
                {
                    "can": [_can_s2(fd=False, dbitrate=0, errors=1)],
                    "configured_buses": ["can_s2"],
                    "can_s2_fd_expected": False,
                },
            ),
            (
                "all ports passive with no configured_buses",
                {
                    "can": [_idle("can_s0"), _idle("can_s2")],
                },
            ),
            (
                "legacy entry with errors=1 and no live berr/rx fields",
                {
                    "can": [{
                        "name": "can_s2",
                        "fd": True,
                        "state": "ERROR-ACTIVE",
                        "bitrate": 1_000_000,
                        "dbitrate": 10_000_000,
                        "errors": 1,
                    }],
                },
            ),
        ]
        for label, payload in fault_cases:
            with self.subTest(case=label):
                bad_rows, _ = ui_mod.format_health_rows(payload)
                self.assertEqual(len(bad_rows), 1)
                self.assertEqual(bad_rows[0][0], "CAN bus")
                self.assertEqual(bad_rows[0][2], "warn", bad_rows)

        # Live berr-counter > 0 surfaces in the row text for pit triage.
        berr_rows, _ = ui_mod.format_health_rows({
            "can": [_can_s2(tx_err=8, rx_err=2, errors=1)],
            "configured_buses": ["can_s2"],
            "can_s2_fd_expected": True,
        })
        self.assertIn("berr 8/2", berr_rows[0][1])


if __name__ == "__main__":
    unittest.main()
