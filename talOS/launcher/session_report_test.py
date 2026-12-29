import contextlib
import io
import json
import os
import pathlib
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest.mock
import zlib

from python.runfiles import runfiles
from talOS.launcher import session_report
from talOS.launcher.session_report_lib import (
    analysis as sr_analysis,
    metrics as sr_metrics,
    records as sr_records,
    render as sr_render,
)

# What the launcher records from the bench config's [robot]: the bounds the
# /hw/state cadence rows are judged against.
BENCH_BOUNDS = {"period_us": 5000, "command_timeout_us": 100000}


class SessionReportTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        files = runfiles.Create()
        cls._fixture = files.Rlocation("_main/talOS/launcher/session_report_fixture")
        cls._binary = files.Rlocation("_main/talOS/launcher/session_report")
        cls._probe = files.Rlocation("_main/talOS/launcher/target_lane_probe")
        cls._default_fixture_tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls._default_fixture_tmp.cleanup)
        cls._default_fixture_dir = cls._default_fixture_tmp.name
        subprocess.run([cls._fixture, cls._default_fixture_dir], check=True)

    @staticmethod
    def run_in_process(*args):
        """Runs session_report.main() in-process (still executing the real
        log_dump binary) to avoid redundant Python interpreter startups while
        preserving full CLI argument, stdout/stderr, and exit-code coverage."""
        stdout, stderr = io.StringIO(), io.StringIO()
        with unittest.mock.patch.object(sys, "argv", ["session_report", *args]), \
                contextlib.redirect_stdout(stdout), \
                contextlib.redirect_stderr(stderr):
            returncode = session_report.main()
        return subprocess.CompletedProcess(
            ["session_report", *args], returncode, stdout.getvalue(), stderr.getvalue())

    def test_recorded_session(self):
        result = self.run_in_process("--json", "--strict", self._default_fixture_dir)
        self.assertEqual(result.returncode, 2, result.stderr)
        report = json.loads(result.stdout)
        self.assertEqual(report["config_sha256"], "fixture-sha256")
        self.assertEqual(report["state_overall"],
                         {"count": 7, "min_ms": 5, "median_ms": 5, "p99_ms": 200, "max_ms": 200})
        self.assertEqual(report["state_enabled"],
                         {"count": 5, "min_ms": 5, "median_ms": 5, "p99_ms": 120, "max_ms": 120})
        self.assertEqual((report["enabled_gaps"], report["enabled_gap_bound_ms"]), (1, 100))
        self.assertEqual(report["state_p99_bound_ms"], 10)
        self.assertEqual(report["timer_lateness"]["fixture:update"]["max_ms"], 1)
        self.assertEqual(report["target_receipt_age"]["fixture:/fixture/target/test"]["median_ms"], 3)
        verdicts = {v["measurement"]: v["verdict"] for v in report["verdicts"]}
        self.assertEqual(verdicts["enabled state median"], "PASS")
        self.assertEqual(verdicts["enabled state gaps"], "FAIL")
        self.assertEqual(report["target_age_at_tick"],
                         {"fixture:/fixture/target/test":
                              {"count": 1, "min_ms": 4, "median_ms": 4, "p99_ms": 4, "max_ms": 4}})
        # The manifest's signal death reaches the node summary.
        self.assertEqual(report["nodes"][0]["exit_signal"], 9)
        self.assertEqual(verdicts["target age at tick"], "PASS")

    # REQ-RT-15, REQ-OPS-16: the /hw/state cadence is judged
    # against the recorded config, not the bench's. A robot with period_us
    # 10000 and command_timeout_us 250000 publishes a State every 10 ms with
    # one 150 ms enabled hole: p99 10 ms is under 2 x 10 ms, and 150 ms is
    # under its 250 ms timeout, so both pass where the bench's 10 ms and
    # 100 ms would fail them.
    def test_cadence_is_judged_against_the_manifests_period_and_timeout(self):
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run([self._fixture, directory, "slow-gateway"], check=True)
            report = json.loads(subprocess.run(
                [self._binary, "--json", directory], capture_output=True, text=True,
                check=True).stdout)
        self.assertEqual(report["state_enabled"],
                         {"count": 116, "min_ms": 10, "median_ms": 10, "p99_ms": 10,
                          "max_ms": 150})
        verdicts = {v["measurement"]: v for v in report["verdicts"]}
        for name in ("overall state p99", "enabled state p99", "enabled state gaps"):
            with self.subTest(verdict=name):
                self.assertEqual(verdicts[name]["verdict"], "PASS", verdicts[name])
        # 2 x period_us (20 ms), not a tenth of the timeout (25 ms) or a literal.
        self.assertEqual(report["state_p99_bound_ms"], 20)
        self.assertEqual((report["enabled_gaps"], report["enabled_gap_bound_ms"]), (0, 250))

    # REQ-OPS-16: a manifest from before the launcher recorded its config's
    # period_us and command_timeout_us has no bound to judge the cadence
    # against: the rows are NOT MEASURED, never judged against a bench
    # constant, and --strict names each.
    def test_a_manifest_without_the_bounds_does_not_judge_the_cadence(self):
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run([self._fixture, directory, "unrecorded-bounds"], check=True)
            result = self.run_in_process("--json", "--strict", directory)
        self.assertEqual(result.returncode, 2, result.stderr)
        report = json.loads(result.stdout)
        verdicts = {v["measurement"]: v for v in report["verdicts"]}
        for name, field in (("overall state p99", "period_us"),
                            ("enabled state p99", "period_us"),
                            ("enabled state gaps", "command_timeout_us")):
            with self.subTest(verdict=name):
                self.assertEqual(verdicts[name]["verdict"], "NOT MEASURED")
                self.assertIn(f"manifest records no {field}", verdicts[name]["detail"])
                self.assertIn(f"session_report: strict: {name}: NOT MEASURED",
                              result.stderr.splitlines())
        # The samples are still reported; only the judgement needs the bound.
        self.assertEqual(report["state_enabled"]["p99_ms"], 120)
        self.assertIsNone(report["state_p99_bound_ms"])
        self.assertEqual((report["enabled_gaps"], report["enabled_gap_bound_ms"]),
                         (None, None))

    # REQ-RT-20 (the bridge acts on a request when it arrives), REQ-OPS-16.
    def test_disabled_session_of_an_event_driven_bridge(self):
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run([self._fixture, directory, "disabled-bridge"], check=True)
            result = subprocess.run([self._binary, "--strict", directory],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 2, result.stderr)
            json_result = self.run_in_process("--json", directory)
            self.assertEqual(json_result.returncode, 0, json_result.stderr)
            report = json.loads(json_result.stdout)
        # The bridge has no timer: it is judged on the time from a request to
        # the first command carrying its observation; the heartbeat that
        # repeats an observation 20 ms later is not a reaction to a request.
        bridge = report["bridge_request_to_command"]
        self.assertEqual(bridge["process"], "hardware_node")
        self.assertEqual(bridge["disabled"]["count"], 5)
        self.assertAlmostEqual(bridge["disabled"]["max_ms"], 0.25)
        self.assertIsNone(bridge["enabled"])
        self.assertNotIn("hardware_node timer lateness: NOT MEASURED", result.stdout)
        # Never enabled: only the enabled-only rows stay unmeasured, each
        # still failing --strict (REQ-RT-15), and the report says why.
        self.assertEqual(sorted(line for line in result.stderr.splitlines()
                                if line.startswith("session_report: strict:")),
                         ["session_report: strict: enabled state gaps: NOT MEASURED",
                          "session_report: strict: enabled state median: NOT MEASURED",
                          "session_report: strict: enabled state p99: NOT MEASURED",
                          "session_report: strict: target age at tick: NOT MEASURED"])
        self.assertIn("robot never enabled", result.stdout)

    # REQ-OPS-16, REQ-OPS-51: a session recorded under another hardware
    # protocol (its States rejected by this build's codec; its Driver Station
    # packets would still decode) is judged on no hardware packet: every
    # verdict that needs one is NOT MEASURED, not a PASS from bytes read with
    # this build's layout, and --strict names log_dump's one line, which
    # names this build's protocol. Verdicts that read only record times (the
    # /hw/state cadence) are still measured. log_dump's own tests cover how
    # it decides (the manifest's version, then the codecs).
    def test_strict_judges_no_hardware_packet_of_another_protocol(self):
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run([self._fixture, directory, "foreign-protocol"], check=True)
            result = self.run_in_process("--json", "--strict", directory)
        self.assertEqual(result.returncode, 2, result.stderr)
        report = json.loads(result.stdout)
        verdicts = {v["measurement"]: v["verdict"] for v in report["verdicts"]}
        for name in ("enabled state median", "enabled state p99",
                     "enabled state gaps", "target age at tick"):
            with self.subTest(verdict=name):
                self.assertEqual(verdicts[name], "NOT MEASURED")
        self.assertEqual(verdicts["overall state median"], "PASS")
        named = [line for line in result.stderr.splitlines()
                 if line.startswith("session_report: strict: hardware packets not decoded")]
        self.assertEqual(len(named), 1, result.stderr)
        self.assertRegex(named[0], r"protocol \d+ ")
        self.assertIsNone(report["never_enabled"])

    # REQ-OPS-51: when the bridge's /hw/status protocol_version_id and
    # manifest.json's hardware_protocol_version disagree, session_report prints
    # one warning naming both versions and reads the session under the bridge's
    # version.
    def test_bridge_and_manifest_protocol_disagreement_warns_and_uses_bridges_version(self):
        # Verified reflection.Schema .bfbs for:
        #   namespace bridge; struct BridgeStatus { protocol_version_id:uint16; }
        bfbs = bytes([
            0x1c, 0x00, 0x00, 0x00, 0x42, 0x46, 0x42, 0x53, 0x14, 0x00, 0x1c, 0x00,
            0x04, 0x00, 0x08, 0x00, 0x0c, 0x00, 0x10, 0x00, 0x00, 0x00, 0x14, 0x00,
            0x00, 0x00, 0x18, 0x00, 0x14, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00,
            0x28, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00,
            0x08, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
            0x30, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00,
            0x94, 0xff, 0xff, 0xff, 0x3c, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x14, 0x00, 0x1c, 0x00, 0x08, 0x00, 0x0c, 0x00,
            0x07, 0x00, 0x10, 0x00, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x00,
            0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x28, 0x00, 0x00, 0x00,
            0x1c, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
            0x04, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x2f, 0x2f, 0x73, 0x2e,
            0x66, 0x62, 0x73, 0x00, 0x01, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00, 0x00,
            0x13, 0x00, 0x00, 0x00, 0x62, 0x72, 0x69, 0x64, 0x67, 0x65, 0x2e, 0x42,
            0x72, 0x69, 0x64, 0x67, 0x65, 0x53, 0x74, 0x61, 0x74, 0x75, 0x73, 0x00,
            0x08, 0x00, 0x0c, 0x00, 0x04, 0x00, 0x08, 0x00, 0x08, 0x00, 0x00, 0x00,
            0x28, 0x00, 0x00, 0x00, 0x14, 0x00, 0x00, 0x00, 0x10, 0x00, 0x10, 0x00,
            0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x0c, 0x00,
            0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x02, 0x00, 0x00, 0x00,
            0x01, 0x00, 0x00, 0x00, 0x13, 0x00, 0x00, 0x00, 0x70, 0x72, 0x6f, 0x74,
            0x6f, 0x63, 0x6f, 0x6c, 0x5f, 0x76, 0x65, 0x72, 0x73, 0x69, 0x6f, 0x6e,
            0x5f, 0x69, 0x64, 0x00,
        ])

        def write_bridge_status_log(path, session_id, version):
            schema_name = b"bridge.BridgeStatus"
            schema_block = schema_name + bfbs
            manifest_entry = struct.pack(
                "<HHIIIqq64sQII",
                1, 4, 2, 2, 0, 0, 0, b"/hw/status", 1, len(schema_name), len(bfbs))
            header_crc = zlib.crc32(manifest_entry + schema_block) & 0xFFFFFFFF
            file_header = struct.pack(
                "<8sIIQqqII64sQ",
                b"TALOSLOG", 8, 120, session_id, 1_000_000_000, 0,
                1, header_crc, b"hardware_node", len(schema_block))
            payload = struct.pack("<H", version)
            stored = payload.rstrip(b"\x00")
            rec_zero = struct.pack(
                "<IHHQqqqQIIII",
                0x54524543, 4, 1, 1, 1_000_000_000, 1_000_000_000,
                1_000_000_000, 1, 0, len(payload), 0, len(stored))
            rec_crc = zlib.crc32(stored, zlib.crc32(rec_zero)) & 0xFFFFFFFF
            rec_header = struct.pack(
                "<IHHQqqqQIIII",
                0x54524543, 4, 1, 1, 1_000_000_000, 1_000_000_000,
                1_000_000_000, 1, 0, len(payload), rec_crc, len(stored))
            with open(path, "wb") as f:
                f.write(file_header + manifest_entry + schema_block + rec_header + stored)

        with tempfile.TemporaryDirectory() as directory:
            shutil.copytree(self._default_fixture_dir, directory, dirs_exist_ok=True)
            manifest_path = os.path.join(directory, "manifest.json")
            with open(manifest_path) as f:
                manifest = json.load(f)
            build_version = manifest["hardware_protocol_version"]
            other_version = build_version - 1
            bridge_log = os.path.join(directory, "hardware_node.tlog")

            # Bridge matches build, manifest names another: warns once naming
            # both and decodes hardware packets under the bridge's version.
            manifest["hardware_protocol_version"] = other_version
            with open(manifest_path, "w") as f:
                json.dump(manifest, f)
            write_bridge_status_log(bridge_log, manifest["session_id"], build_version)
            result = self.run_in_process("--json", directory)
            self.assertEqual(result.returncode, 0, result.stderr)
            expected = (
                f"session_report: warning: the session's bridge recorded hardware protocol "
                f"{build_version} (/hw/status protocol_version_id), its launcher "
                f"{other_version} (manifest.json hardware_protocol_version): read under the bridge's"
            )
            self.assertEqual(result.stderr.splitlines().count(expected), 1, result.stderr)
            report = json.loads(result.stdout)
            self.assertIsNone(report["hardware_not_decoded"])
            self.assertEqual(report["state_enabled"]["count"], 5)

            # Bridge names another version, manifest matches build: warns once
            # naming both and refuses hardware packets under the bridge's version.
            manifest["hardware_protocol_version"] = build_version
            with open(manifest_path, "w") as f:
                json.dump(manifest, f)
            write_bridge_status_log(bridge_log, manifest["session_id"], other_version)
            result = self.run_in_process("--json", "--strict", directory)
            self.assertEqual(result.returncode, 2, result.stderr)
            expected = (
                f"session_report: warning: the session's bridge recorded hardware protocol "
                f"{other_version} (/hw/status protocol_version_id), its launcher "
                f"{build_version} (manifest.json hardware_protocol_version): read under the bridge's"
            )
            self.assertEqual(result.stderr.splitlines().count(expected), 1, result.stderr)
            report = json.loads(result.stdout)
            self.assertIsNotNone(report["hardware_not_decoded"])
            verdicts = {v["measurement"]: v["verdict"] for v in report["verdicts"]}
            self.assertEqual(verdicts["enabled state median"], "NOT MEASURED")

    # REQ-OPS-16: the default session with its enabled States at
    # 5 to 135 ms lost in a log gap. The 0 -> 140 ms interval across the hole
    # is the disk's, not the robot's: it is not measured, so the enabled rows,
    # left with no interval, are NOT MEASURED rather than a 140 ms FAIL; the
    # gap is listed in the text and JSON, and --strict names it.
    def test_a_log_gap_is_listed_not_measured_and_fails_strict(self):
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run([self._fixture, directory, "log-gap"], check=True)
            result = self.run_in_process("--json", "--strict", directory)
            text_result = self.run_in_process(directory)
            self.assertEqual(text_result.returncode, 0, text_result.stderr)
            text = text_result.stdout
        self.assertEqual(result.returncode, 2, result.stderr)
        report = json.loads(result.stdout)
        verdicts = {v["measurement"]: v["verdict"] for v in report["verdicts"]}
        for name in ("enabled state median", "enabled state p99", "enabled state gaps"):
            with self.subTest(verdict=name):
                self.assertEqual(verdicts[name], "NOT MEASURED")
        self.assertIsNone(report["state_enabled"])
        self.assertEqual(report["state_overall"]["count"], 2)
        # log_dump's times count from the first record's event time, 1 ms
        # before the fixture's 0; the gap starts at the 5 ms State's event time.
        self.assertEqual(report["log_gaps"], [{
            "process": "fixture", "start_ms": 5, "end_ms": 141, "first_lost_ms": 6,
            "last_lost_ms": 136, "first_dispatch_index": 3, "last_dispatch_index": 6,
            "records": 4, "bytes": report["log_gaps"][0]["bytes"], "dispatches": 0,
            "sends": 4, "cause": "pool_full", "splits_dispatch": False,
            "closed_at_flush": False}])
        line = "fixture: log gap from 5 to 141 ms, 4 records lost (pool_full)"
        self.assertIn("- " + line, text.splitlines())
        self.assertIn("session_report: strict: " + line, result.stderr.splitlines())

    def test_strict_names_a_damaged_log_and_its_offset(self):
        with tempfile.TemporaryDirectory() as directory:
            shutil.copytree(self._default_fixture_dir, directory, dirs_exist_ok=True)
            log = os.path.join(directory, "fixture.tlog")
            with open(log, "r+b") as file:
                data = file.read()
                # FileHeader (format.h): version at 8, header_bytes at 12,
                # manifest_count at 40, schema_bytes at 112; then 112-byte
                # manifest entries and the schema block.
                (version,) = struct.unpack_from("<I", data, 8)
                (header,) = struct.unpack_from("<I", data, 12)
                (count,) = struct.unpack_from("<I", data, 40)
                (schemas,) = struct.unpack_from("<Q", data, 112)
                offset = header + 112 * count + schemas
                if version >= 9:
                    # Skip the first v9 block (32-byte BlockHeader with
                    # compressed_bytes at +16) and corrupt the second block's
                    # body so its CRC fails while intact blocks precede and
                    # follow it.
                    (compressed,) = struct.unpack_from("<I", data, offset + 16)
                    offset += 32 + compressed
                    corrupt_at = offset + 32
                else:
                    # Damage the second record's dispatch index; its checksum no
                    # longer matches, and intact records follow it.
                    (stored,) = struct.unpack_from("<I", data, offset + 60)
                    offset += 64 + stored
                    corrupt_at = offset + 8
                file.seek(corrupt_at)
                file.write(bytes([data[corrupt_at] ^ 0xFF]))
            result = self.run_in_process("--json", "--strict", directory)
            damaged = [issue for issue in json.loads(result.stdout)["session_issues"]
                       if issue.startswith("damaged log " + log)]
            self.assertEqual(len(damaged), 1, result.stderr)
            self.assertIn(f"first at byte {offset})", damaged[0])

    # REQ-RT-15: only a lane's records count as target traffic, so
    # session_report's copy of the lane grammar must agree with
    # naming::IsTargetLane (talOS/introspection/names.h), the authority, run
    # here through target_lane_probe on the same names.
    def test_target_lanes_agree_with_names_h(self):
        agree = [
            "/lift/target/teleop", "/drivetrain/target/align_2",
            "/a/target/b", "/x1/target/y2", "/hw/target/teleop",
            "/lift/target/" + "s" * 18,  # 31 bytes, kMaxTopicBytes
            "/" + "o" * 21 + "/target/s",  # 31 bytes
            "/lift/target/" + "s" * 19, "/" + "o" * 22 + "/target/s",
            "/Lift/target/teleop", "/lift/target/Teleop",
            "/lift/target/tele__op", "/lift/target/teleop_",
            "/lift/target/_teleop", "/lift/target/2nd", "/lift/target/tele-op",
            "/lift/target/teleop/x", "/lift/target/teleop/", "/lift/target/",
            "/lift/target", "/lift/targets/teleop", "/lift/state/teleop",
            "lift/target/teleop", "//target/teleop", "/lift//target/teleop",
            "/lift/target//teleop", "", "/", "/lift/target/télé",
        ]
        # names.h refuses these for an abbreviation or a direction suffix;
        # session_report.py does not re-check those, since the launcher
        # refuses a graph that uses them.
        relaxed = ["/lift/target/cmd", "/drive/target/teleop",
                   "/lift/target/teleop_out", "/lift/target/align_tx"]
        names = agree + relaxed
        verdicts = subprocess.run([self._probe], input="\n".join(names) + "\n",
                                  capture_output=True, text=True,
                                  check=True).stdout.split()
        self.assertEqual(len(verdicts), len(names))
        authority = dict(zip(names, (v == "1" for v in verdicts)))
        self.assertEqual(sum(authority[t] for t in agree), 7)
        for topic in agree:
            self.assertEqual(sr_records.is_target_lane(topic),
                             authority[topic], repr(topic))
        for topic in relaxed:
            self.assertFalse(authority[topic], repr(topic))

    def test_missing_log_dump_is_an_input_error(self):
        with tempfile.TemporaryDirectory() as directory, \
                unittest.mock.patch.object(session_report.runfiles, "Create", return_value=None), \
                unittest.mock.patch.object(sys, "argv", ["session_report", directory]):
            with open(directory + "/manifest.json", "w") as manifest:
                manifest.write('{"nodes": []}')
            self.assertEqual(session_report.main(), 1)

    # REQ-OPS-16: hostile manifest.json inputs (non-object roots, deeply nested
    # JSON, NaN/Infinity literals, wrong field types) and non-finite decoded
    # scalars must never raise uncaught tracebacks or emit invalid NaN JSON.
    def test_adversarial_manifests_and_non_finite_scalars(self):
        hostile_cli_manifests = [
            ("list root", "[]"),
            ("null root", "null"),
            ("int root", "123"),
            ("deep nesting", '{"a":' * 1500 + "1" + "}" * 1500),
            ("nan literal", '{"nodes": [], "period_us": NaN}'),
            ("inf literal", '{"nodes": [], "period_us": Infinity}'),
            ("nodes null", '{"nodes": null}'),
            ("nodes non-dict item", '{"nodes": ["not_a_dict"]}'),
        ]
        with tempfile.TemporaryDirectory() as directory:
            session = pathlib.Path(directory)
            for index, (label, text) in enumerate(hostile_cli_manifests):
                with self.subTest(manifest=label):
                    (session / "manifest.json").write_text(text)
                    # Prove the real py_binary CLI exits 1 without a traceback
                    # on the first hostile input; run the rest in-process.
                    if index == 0:
                        result = subprocess.run([self._binary, str(session)],
                                                capture_output=True, text=True)
                    else:
                        result = self.run_in_process(str(session))
                    self.assertEqual(result.returncode, 1)
                    self.assertNotIn("Traceback", result.stderr)
                    self.assertNotIn("no .tlog files", result.stderr)
                    self.assertIn("session_report:", result.stderr)

        # Wrong-typed optional node/session fields in analyze/markdown must not
        # raise TypeError or AttributeError.
        hostile_manifest = {
            "session_id": 1,
            "end_wall_ns": 100,
            "launcher_log": 12345,
            "git_revision": 42,
            "talos_git_revision": 99,
            "nodes": [{
                "name": None,
                "binary_sha256": 12345,
                "requests_skipped": 2,
                "requests_skipped_by_subsystem": "not_a_dict",
                "runs": [{"pid": 1, "start_wall_ns": "bad", "end_wall_ns": 10}],
                "runs_dropped": "bad",
            }],
        }
        report = sr_analysis.analyze(hostile_manifest, [])
        self.assertIsNone(
            sr_records.launcher_drops(pathlib.Path("/nonexistent"), hostile_manifest))
        rendered = sr_render.markdown(report)
        self.assertIn("# Session report", rendered)
        # Valid strict JSON (no NaN/Infinity).
        json.dumps(report, allow_nan=False)

        # Non-finite float representations ("inf"/"nan" strings from
        # DecodeToJson or Python float('inf')) in decoded /hw/status must
        # never poison clock_drift_ppm or JSON serialization with NaN/Infinity.
        status_records = [
            dict(process="hardware_node", kind="SEND", topic="/hw/status",
                 now_ms=0.0, event_ms=0.0, publish_ms=0.0,
                 decoded={"clock_offset_valid": True, "clock_boot_id": 1,
                          "clock_resets_count": 0, "clock_offset_us": "inf"}),
            dict(process="hardware_node", kind="SEND", topic="/hw/status",
                 now_ms=20.0, event_ms=20.0, publish_ms=20.0,
                 decoded={"clock_offset_valid": True, "clock_boot_id": 1,
                          "clock_resets_count": 0,
                          "clock_offset_us": float("inf")}),
        ]
        self.assertIsNone(sr_metrics.clock_drift_ppm(status_records, {}))
        overflow_report = sr_analysis.analyze(
            {"end_wall_ns": 1, "nodes": []}, status_records)
        json.dumps(overflow_report, allow_nan=False)

        # Merged sorted spans keep across_gap exact across thousands of gaps.
        many_gaps = [
            {"process": "p", "start_ms": float(i * 10), "end_ms": float(i * 10 + 2),
             "first_lost_ms": float(i * 10), "last_lost_ms": float(i * 10 + 1)}
            for i in range(2000)
        ]
        spans = sr_records.lost_spans(many_gaps)
        self.assertTrue(sr_records.across_gap(spans, {"p"}, 5000.5, 5000.9))
        self.assertFalse(sr_records.across_gap(spans, {"p"}, 5002.0, 5009.0))

    # REQ-OPS-16, REQ-OPS-12: log_dump skips incomplete-header .tlog files
    # with `warning: skipping <path>: ...` and exits 0; --strict must record
    # them in session_issues and fail rather than passing silently, while
    # leaving `warning: log gap in ...` unmatched (handled via GAP records).
    def test_strict_catches_skipped_incomplete_header_logs(self):
        for label, payload in (("empty", b""), ("truncated header", b"TALO")):
            with self.subTest(case=label), tempfile.TemporaryDirectory() as directory:
                shutil.copytree(self._default_fixture_dir, directory, dirs_exist_ok=True)
                extra = os.path.join(directory, "extra.tlog")
                with open(extra, "wb") as file:
                    file.write(payload)
                result = self.run_in_process("--json", "--strict", directory)
                self.assertEqual(result.returncode, 2, result.stderr)
                report = json.loads(result.stdout)
                skipped = [issue for issue in report["session_issues"]
                           if issue.startswith(f"skipping {extra}: ")]
                self.assertEqual(len(skipped), 1, report["session_issues"])
                self.assertIn(f"session_report: strict: {skipped[0]}",
                              result.stderr.splitlines())

        structured_lines = [
            "",
            json.dumps({"process": "a", "kind": "SEND", "topic": "/x", "decoded": {"v": 1}}),
            json.dumps({"meta": {
                "log_damage": ["damaged log /s/b.tlog: 1 bad record",
                               "skipping /s/c.tlog: truncated header"],
                "hardware_not_decoded": "hardware packets not decoded: mismatch",
                "hardware_protocol_disagreements": ["warning: bridge recorded protocol 1"],
            }}),
        ]
        parsed_records, parsed_meta = sr_records.parse_structured_jsonl(structured_lines)
        self.assertEqual(len(parsed_records), 1)
        self.assertEqual(parsed_meta["log_damage"],
                         ["damaged log /s/b.tlog: 1 bad record",
                          "skipping /s/c.tlog: truncated header"])
        self.assertEqual(parsed_meta["hardware_not_decoded"],
                         "hardware packets not decoded: mismatch")
        self.assertEqual(parsed_meta["hardware_protocol_disagreements"], ["warning: bridge recorded protocol 1"])
        self.assertEqual(sr_records.envelope_header({"mode_since_us": 900, "active": False}),
                         (900, False))
        self.assertIsNone(sr_records.envelope_header({"mode_since_us": True, "active": True}))
        self.assertEqual(
            sr_records.format_decoded({"mode_since_us": 900, "active": False,
                                       "message": {"x": [1, 2]}}),
            "{mode_since_us: 900, active: false, message: {x: [1, 2]}}",
        )
        self.assertEqual(sr_records.format_decoded(None), "")

        # On an otherwise-passing synthetic session, a skipped-log entry fails
        # --strict by itself.
        def record(process, kind, topic, now, age_ms=0, **extra):
            return dict(process=process, kind=kind, topic=topic, now_ms=now,
                        event_ms=now, publish_ms=now - age_ms, decoded="", **extra)
        lane = record("lift", "MESSAGE", "/lift/target/teleop", 50)
        lane["decoded"] = {"mode_since_us": 1200, "active": True,
                           "message": {"position_rot": 0.5}}
        passing = [
            record("hardware_node", "SEND", "/hw/state/driver_station", 0, ds_enabled=True),
            lane,
            record("lift", "READ", "/lift/target/teleop", 51, 1),
            *[record("hardware_node", "SEND", "/hw/state", t) for t in range(0, 105, 5)],
        ]
        manifest = {"end_wall_ns": 1, "nodes": [], **BENCH_BOUNDS}
        self.assertEqual(
            sr_analysis.strict_failures(sr_analysis.analyze(manifest, passing)), [])
        skip_issue = "skipping /s/extra.tlog: file too short for log header"
        self.assertEqual(
            sr_analysis.strict_failures(
                sr_analysis.analyze(manifest, passing, log_damage=[skip_issue])),
            [skip_issue])

    # REQ-OPS-16, REQ-OPS-08: --strict catches any recording node's .tlog
    # listed in manifest.json that is missing beside manifest.json, while
    # accepting non-recording nodes, rotated <stem>.segment<k>.tlog files,
    # and hostile log_paths without raising tracebacks.
    def test_strict_catches_missing_manifest_logs(self):
        with tempfile.TemporaryDirectory() as directory:
            shutil.copytree(self._default_fixture_dir, directory, dirs_exist_ok=True)
            manifest_path = pathlib.Path(directory) / "manifest.json"
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            manifest["nodes"].append({
                "name": "arm",
                "log_path": "/robot/logs/42/arm.tlog",
                "log_paths": [
                    "/robot/logs/42/arm.tlog",
                    "/robot/logs/42/arm.restart1.tlog",
                ],
            })
            manifest["nodes"].append({
                "name": "studio_bridge",
                "log_path": "",
                "log_paths": [],
            })
            manifest_path.write_text(json.dumps(manifest), encoding="utf-8")

            result = self.run_in_process("--json", "--strict", directory)
            self.assertEqual(result.returncode, 2, result.stderr)
            report = json.loads(result.stdout)
            for expected in ("arm: missing log arm.tlog",
                             "arm: missing log arm.restart1.tlog"):
                self.assertIn(expected, report["session_issues"])
                self.assertIn(f"session_report: strict: {expected}",
                              result.stderr.splitlines())
            self.assertFalse(
                any(i.startswith("studio_bridge:") for i in report["session_issues"]))

            # A rotated segment file `<stem>.segment<k>.tlog` satisfies `<stem>.tlog`,
            # while an unrelated restart log remains missing.
            (pathlib.Path(directory) / "arm.segment0.tlog").write_bytes(b"")
            self.assertEqual(
                sr_records.missing_logs(directory, manifest),
                ["arm: missing log arm.restart1.tlog"],
            )

            # Hostile log_paths (non-str, embedded NUL, bare "/") raise no traceback.
            hostile = {
                "nodes": [
                    {"name": "viewer", "log_path": "", "log_paths": []},
                    {
                        "name": "hostile",
                        "log_path": 999,
                        "log_paths": [123, None, "", "bad\x00.tlog", "/"],
                    },
                ]
            }
            self.assertEqual(
                sr_records.missing_logs(directory, hostile),
                ["hostile: missing log bad\x00.tlog", "hostile: missing log /"],
            )

    # REQ-OPS-08, REQ-OPS-16: --strict refuses a manifest whose final_version is
    # false (or non-true) because the end-of-session log summary never finished,
    # while accepting final_version=true and older manifests omitting the key.
    def test_strict_refuses_non_final_manifest_and_accepts_legacy_omission(self):
        def record(process, kind, topic, now, age_ms=0, **extra):
            return dict(process=process, kind=kind, topic=topic, now_ms=now,
                        event_ms=now, publish_ms=now - age_ms, decoded="", **extra)
        lane = record("lift", "MESSAGE", "/lift/target/teleop", 50)
        lane["decoded"] = {"mode_since_us": 1200, "active": True,
                           "message": {"position_rot": 0.5}}
        passing = [
            record("hardware_node", "SEND", "/hw/state/driver_station", 0, ds_enabled=True),
            lane,
            record("lift", "READ", "/lift/target/teleop", 51, 1),
            *[record("hardware_node", "SEND", "/hw/state", t) for t in range(0, 105, 5)],
        ]
        legacy = {"end_wall_ns": 1, "nodes": [], **BENCH_BOUNDS}
        self.assertEqual(
            sr_analysis.strict_failures(sr_analysis.analyze(legacy, passing)), [])
        final_true = {**legacy, "final_version": True}
        self.assertEqual(
            sr_analysis.strict_failures(sr_analysis.analyze(final_true, passing)), [])

        final_false = {**legacy, "final_version": False}
        failures = sr_analysis.strict_failures(sr_analysis.analyze(final_false, passing))
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("final_version = false", failures[0])

        for bad in (None, 0, "true"):
            with self.subTest(final_version=bad):
                bad_failures = sr_analysis.strict_failures(
                    sr_analysis.analyze({**legacy, "final_version": bad}, passing))
                self.assertEqual(len(bad_failures), 1, bad_failures)
                self.assertIn("expected true", bad_failures[0])

        with tempfile.TemporaryDirectory() as directory:
            shutil.copytree(self._default_fixture_dir, directory, dirs_exist_ok=True)
            manifest_path = pathlib.Path(directory) / "manifest.json"
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            manifest["final_version"] = False
            manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
            result = self.run_in_process("--json", "--strict", directory)
            self.assertEqual(result.returncode, 2, result.stderr)
            report = json.loads(result.stdout)
            self.assertTrue(
                any("final_version = false" in i for i in report["session_issues"]),
                report["session_issues"],
            )

    # REQ-OPS-16, REQ-OPS-37: --strict clearly surfaces quarantined, log_capped,
    # and endpoint_mismatch for recording nodes, and --fail-on-alerts exits 2
    # on error-level alerts while ignoring warning/info alerts.
    def test_strict_manifest_flags_and_fail_on_alerts_cli(self):
        with tempfile.TemporaryDirectory() as directory:
            shutil.copytree(self._default_fixture_dir, directory, dirs_exist_ok=True)
            manifest_path = pathlib.Path(directory) / "manifest.json"
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            manifest["nodes"][0]["log_path"] = str(
                pathlib.Path(directory) / "fixture.tlog")
            manifest["nodes"][0]["quarantined"] = True
            manifest["nodes"][0]["log_capped"] = True
            manifest["nodes"][0]["endpoint_mismatch"] = True
            manifest_path.write_text(json.dumps(manifest), encoding="utf-8")

            result = self.run_in_process("--json", "--strict", directory)
            self.assertEqual(result.returncode, 2, result.stderr)
            report = json.loads(result.stdout)
            node_name = manifest["nodes"][0]["name"]
            for flag in ("quarantined", "log_capped", "endpoint_mismatch"):
                expected = f"{node_name}: {flag}"
                self.assertIn(expected, report["session_issues"])
                self.assertIn(f"session_report: strict: {expected}",
                              result.stderr.splitlines())

        # CLI --fail-on-alerts exits 2 on error-level alerts and 0 on
        # warning/info-only alerts (independent of --strict).
        with tempfile.TemporaryDirectory() as directory:
            session = pathlib.Path(directory)
            (session / "manifest.json").write_text(
                json.dumps({"end_wall_ns": 1, "nodes": [], **BENCH_BOUNDS}),
                encoding="utf-8",
            )
            warning_only_jsonl = json.dumps({
                "process": "hw", "kind": "SEND", "topic": "/hw/status",
                "now_ms": 10.0, "event_ms": 10.0, "publish_ms": 10.0,
                "decoded": {},
                "alerts": [
                    {"name": "alert_warning_hot", "level": "warning", "active": True},
                    {"name": "alert_info_ready", "level": "info", "active": True},
                ],
            }) + "\n"
            with_error_jsonl = warning_only_jsonl + json.dumps({
                "process": "hw", "kind": "SEND", "topic": "/hw/status",
                "now_ms": 20.0, "event_ms": 20.0, "publish_ms": 20.0,
                "decoded": {},
                "alerts": [
                    {"name": "alert_error_clock_unsynced", "level": "error", "active": True},
                ],
            }) + "\n"
            fake_ok = lambda text: subprocess.CompletedProcess([], 0, text, "")
            with unittest.mock.patch.object(session_report, "log_dump_path", return_value="log_dump"), \
                    unittest.mock.patch.object(session_report.subprocess, "run",
                                               return_value=fake_ok(warning_only_jsonl)):
                warn_result = self.run_in_process("--json", "--fail-on-alerts", directory)
            self.assertEqual(warn_result.returncode, 0, warn_result.stderr)

            with unittest.mock.patch.object(session_report, "log_dump_path", return_value="log_dump"), \
                    unittest.mock.patch.object(session_report.subprocess, "run",
                                               return_value=fake_ok(with_error_jsonl)):
                err_result = self.run_in_process("--json", "--fail-on-alerts", directory)
            self.assertEqual(err_result.returncode, 2, err_result.stderr)
            self.assertTrue(
                any("alert_error_clock_unsynced" in line
                    for line in err_result.stderr.splitlines()),
                err_result.stderr,
            )


if __name__ == "__main__":
    unittest.main()
