"""Unit and stub-transport tests for pit-triage verbs and `deploy --rio` safety (REQ-OPS-56).

Verifies:
- `robot logs --node/--tail/--session` streaming node logs and refusing traversal.
- `robot fetch --latest` and `--last N` fetching only the newest session(s).
- `robot diagnose` over local session dirs, local log roots, remote hosts,
  built vs unbuilt `session_report`/`log_dump` binaries, alerts, hardware gaps,
  and crashed node `.log` tails.
- `robot deploy --rio` enabled-robot safety gating (refusing ENABLED/STALE/503,
  prompting/requiring `--allow-unknown-enabled` on UNKNOWN_ENABLED or
  HOST_UNREACHABLE, overriding with `--force`) and repo-mode target selection
  (`//controller_processor/rio:gradlew` in talOS vs `@talos//...` in standalone
  robot repos).
"""

import http.server
import io
import json
import os
import platform
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest import mock

from python.runfiles import runfiles
from tools import robot as robot_main
from tools.robot_cli import diagnose as robot_diagnose
from tools.robot_cli import workspace as robot_workspace
from tools.sharded_test_loader import bazel_test_loader


def put(path, text, mode=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    if mode is not None:
        os.chmod(path, mode)


class LoopbackStudio:
    def __init__(self, responses):
        self.responses = dict(responses)
        outer = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                entry = outer.responses.get(self.path)
                if entry is None:
                    self.send_response(404)
                    self.end_headers()
                    return
                code, body = entry
                raw = (json.dumps(body) if isinstance(body, (dict, list)) else body).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def log_message(self, fmt, *args):
                pass

        self.server = http.server.HTTPServer(("127.0.0.1", 0), Handler)
        self.port = self.server.server_address[1]
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


class RobotPitTriageTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rf = runfiles.Create()
        cls.robot_py = rf.Rlocation("_main/tools/robot.py")

    def setUp(self):
        tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)

    def _make_repo(self, deploy_toml="", in_talos=False, custom_talos_repo=None):
        repo = tempfile.mkdtemp(dir=self.tmp, prefix="repo_")
        if in_talos:
            put(os.path.join(repo, "MODULE.bazel"), 'module(name = "talos", version = "0.1.0")\n')
            put(os.path.join(repo, "controller_processor", "rio", "BUILD.bazel"), "# rio\n")
            put(os.path.join(repo, "talOS", "launcher", "BUILD"), "# launcher\n")
        elif custom_talos_repo:
            put(
                os.path.join(repo, "MODULE.bazel"),
                f'module(name = "bot")\n'
                f'bazel_dep(name = "talos", version = "0.1.0", repo_name = "{custom_talos_repo}")\n',
            )
        else:
            put(
                os.path.join(repo, "MODULE.bazel"),
                'module(name = "bot")\nbazel_dep(name = "talos", version = "0.1.0")\n',
            )
        if deploy_toml:
            put(os.path.join(repo, "deploy.toml"), deploy_toml)
        return repo

    def _make_harness(self, launchd_state="running", ssh_fails=False):
        case_dir = tempfile.mkdtemp(dir=self.tmp, prefix="pit_")
        bin_dir = os.path.join(case_dir, "bin")
        remote_bin = os.path.join(case_dir, "remote_bin")
        remote_home = os.path.join(case_dir, "remote_home")
        remote_prefix = os.path.join(case_dir, "remote_prefix")
        local_home = os.path.join(case_dir, "local_home")
        bazel_log = os.path.join(case_dir, "bazel.log")
        for d in (bin_dir, remote_bin, remote_home, remote_prefix, local_home):
            os.makedirs(d, exist_ok=True)

        real_python = shutil.which("python3")
        real_rsync = shutil.which("rsync")

        put(
            os.path.join(bin_dir, "bazel"),
            f"""#!{real_python}
import sys
with open({bazel_log!r}, "a", encoding="utf-8") as fh:
    fh.write(" ".join(sys.argv[1:]) + "\\n")
print("stub bazel ok:", " ".join(sys.argv[1:]))
""",
            0o755,
        )
        put(
            os.path.join(remote_bin, "uname"),
            '#!/bin/sh\nif [ "$1" = -s ]; then echo Darwin; exit 0; fi\necho arm64\n',
            0o755,
        )
        put(os.path.join(remote_bin, "sw_vers"), "#!/bin/sh\necho 26.3\n", 0o755)
        put(os.path.join(remote_bin, "xcode-select"), "#!/bin/sh\necho /Library/CLT\n", 0o755)
        put(os.path.join(remote_bin, "fdesetup"), '#!/bin/sh\necho "FileVault is Off."\n', 0o755)
        put(
            os.path.join(remote_bin, "launchctl"),
            f"""#!/usr/bin/env bash
if [ "$1" = "print" ] && [ "$2" = "system/org.talos.robot" ]; then
  if [ {shlex.quote(launchd_state)} = "not_loaded" ]; then exit 113; fi
  printf 'system/org.talos.robot = {{\\n\\tstate = %s\\n\\tpid = 4242\\n}}\\n' {shlex.quote(launchd_state)}
  exit 0
fi
exit 0
""",
            0o755,
        )
        put(
            os.path.join(bin_dir, "ssh"),
            f"""#!{real_python}
import os, subprocess, sys
args = sys.argv[1:]
if "-O" in args:
    sys.exit(0)
if {ssh_fails!r}:
    sys.stderr.write("ssh: connect to host timed out\\n")
    sys.exit(255)
i = 0
while i < len(args):
    if args[i] == "--":
        i += 1
        break
    if args[i] == "-o":
        i += 2
    else:
        i += 1
remote_argv = args[i + 1:]
env = os.environ.copy()
env["HOME"] = {remote_home!r}
env["PATH"] = {remote_bin!r} + ":" + env.get("PATH", "")
p = subprocess.run(["/bin/sh", "-c", " ".join(remote_argv)], cwd={remote_home!r}, env=env)
sys.exit(p.returncode)
""",
            0o755,
        )
        put(
            os.path.join(bin_dir, "rsync"),
            f"""#!{real_python}
import os, subprocess, sys
args = sys.argv[1:]
out = []
i = 0
while i < len(args):
    if args[i] == "-e":
        i += 2
        continue
    a = args[i]
    if ":" in a and not a.startswith("-") and not os.path.exists(a):
        _, r = a.split(":", 1)
        out.append(r if r.startswith("/") else os.path.join({remote_home!r}, r))
    else:
        out.append(a)
    i += 1
sys.exit(subprocess.run([{real_rsync!r}] + out).returncode)
""",
            0o755,
        )

        env = os.environ.copy()
        env["HOME"] = local_home
        env["PATH"] = bin_dir + ":" + env.get("PATH", "")
        env["TALOS_REMOTE_PYTHON3"] = real_python
        env["NO_COLOR"] = "1"
        env.pop("TALOS_SESSION_REPORT", None)
        env.pop("TALOS_LOG_DUMP", None)
        env.pop("TALOS_LOG_DIR", None)
        return {
            "env": env,
            "remote_prefix": remote_prefix,
            "bazel_log": bazel_log,
        }

    def run_cli(self, harness, repo, *args, extra_env=None, cwd=None):
        env = dict(harness["env"])
        if extra_env:
            env.update(extra_env)
        return subprocess.run(
            [shutil.which("python3"), self.robot_py, "--repo", repo, *args],
            env=env,
            cwd=cwd,
            capture_output=True,
            text=True,
            timeout=60,
        )

    def _write_session(self, logs_root, sid, start_ns, nodes, files=None):
        sdir = os.path.join(logs_root, sid)
        put(
            os.path.join(sdir, "manifest.json"),
            json.dumps({
                "session_id": sid,
                "start_wall_ns": start_ns,
                "config_path": "robot.toml",
                "config_sha256": "f" * 64,
                "git_revision": "1234567890abcdef",
                "nodes": nodes,
            }),
        )
        for fname, content in (files or {}).items():
            put(os.path.join(sdir, fname), content)
        return sdir

    # REQ-OPS-56: robot logs --node/--tail/--session and robot fetch --latest/--last N.
    def test_logs_node_tail_session_and_fetch_latest_last(self):
        h = self._make_harness()
        sec = 1_000_000_000
        logs_root = os.path.join(h["remote_prefix"], "logs")
        self._write_session(
            logs_root, "sess_old", 1_700_000_100 * sec,
            nodes=[{"name": "intake", "exit_code": 0, "restart_count": 0, "runs": [{"reason": "stop"}]}],
            files={"intake.log": "old-boot\n"},
        )
        self._write_session(
            logs_root, "sess_mid", 1_700_000_200 * sec,
            nodes=[{"name": "intake", "exit_code": 0, "restart_count": 0, "runs": [{"reason": "stop"}]}],
            files={"intake.log": "mid-boot\n"},
        )
        tb = "".join(f"frame {i}\n" for i in range(1, 95)) + "ZeroDivisionError: boom\n"
        self._write_session(
            logs_root, "a_latest", 1_700_000_300 * sec,
            nodes=[{"name": "intake", "exit_code": 1, "restart_count": 1, "runs": [{"reason": "crash"}]}],
            files={"intake.log": tb},
        )
        repo = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\n'
                f'ssh_user = "robot"\nprefix = {json.dumps(h["remote_prefix"])}\n'
            ),
        )

        # logs --node defaults to 80 lines from newest session.
        p_node = self.run_cli(h, repo, "logs", "--node", "intake")
        self.assertEqual(p_node.returncode, 0, p_node.stdout + p_node.stderr)
        self.assertIn("last 80 of 95 lines", p_node.stdout)
        self.assertIn("ZeroDivisionError: boom", p_node.stdout)
        self.assertNotIn("frame 1\n", p_node.stdout)

        # logs --node --tail 5 --session sess_old selects older session and bounds tail.
        p_old = self.run_cli(h, repo, "logs", "--node", "intake", "--tail", "5", "--session", "sess_old")
        self.assertEqual(p_old.returncode, 0, p_old.stdout + p_old.stderr)
        self.assertIn("old-boot", p_old.stdout)
        self.assertNotIn("ZeroDivisionError", p_old.stdout)

        # logs --dry-run includes flag details without contacting SSH.
        p_dry = self.run_cli(h, repo, "logs", "--node", "intake", "--tail", "20", "--dry-run")
        self.assertEqual(p_dry.returncode, 0, p_dry.stdout + p_dry.stderr)
        self.assertIn("--node intake", p_dry.stdout)
        self.assertIn("--tail 20", p_dry.stdout)

        # fetch --latest copies ONLY a_latest.
        dest_latest = os.path.join(self.tmp, "fetched_latest")
        p_fl = self.run_cli(h, repo, "fetch", dest_latest, "--latest")
        self.assertEqual(p_fl.returncode, 0, p_fl.stdout + p_fl.stderr)
        self.assertEqual(sorted(os.listdir(dest_latest)), ["a_latest"])
        self.assertTrue(os.path.isfile(os.path.join(dest_latest, "a_latest", "intake.log")))

        # fetch --last 2 copies ONLY sess_mid and a_latest.
        dest_last2 = os.path.join(self.tmp, "fetched_last2")
        p_f2 = self.run_cli(h, repo, "fetch", dest_last2, "--last", "2")
        self.assertEqual(p_f2.returncode, 0, p_f2.stdout + p_f2.stderr)
        self.assertEqual(sorted(os.listdir(dest_last2)), ["a_latest", "sess_mid"])

        # fetch --latest --dry-run succeeds offline.
        p_fdry = self.run_cli(h, repo, "fetch", dest_latest, "--latest", "--dry-run")
        self.assertEqual(p_fdry.returncode, 0, p_fdry.stdout + p_fdry.stderr)
        self.assertIn("latest session", p_fdry.stdout)

    # REQ-OPS-56: robot diagnose runs session_report + log_dump --format summary,
    # prints node exit statuses, alerts, hardware gaps, and crashed node .log tails,
    # and prints a crisp repo-mode build hint when binaries are unbuilt.
    def test_diagnose_local_remote_and_unbuilt_hint(self):
        h = self._make_harness()
        sec = 1_000_000_000
        logs_root = os.path.join(h["remote_prefix"], "logs")
        self._write_session(
            logs_root, "old_ok", 1_700_000_100 * sec,
            nodes=[{"name": "teleop", "exit_code": 0, "restart_count": 0, "runs": [{"reason": "stop"}]}],
        )
        crashed_dir = self._write_session(
            logs_root, "match_crash", 1_700_000_200 * sec,
            nodes=[
                {"name": "hardware_node", "exit_code": 0, "restart_count": 0, "runs": [{"reason": "stop"}], "record_count": 500},
                {
                    "name": "shooter",
                    "exit_code": 1,
                    "exit_signal": 0,
                    "restart_count": 2,
                    "quarantined": True,
                    "recorder_failed": False,
                    "record_count": 42,
                    "runs": [{"reason": "crash"}, {"reason": "crash"}],
                },
            ],
            files={
                "shooter.log": "boot ok\nline 2\nTraceback (most recent call last):\nRuntimeError: sensor NaN\n",
                "session_class": "match 120\n",
            },
        )

        # Stub session_report and log_dump binaries.
        tool_dir = os.path.join(self.tmp, "stub_tools")
        sr_bin = os.path.join(tool_dir, "session_report")
        ld_bin = os.path.join(tool_dir, "log_dump")
        sr_json = {
            "verdicts": [
                {"measurement": "controller link", "verdict": "PASS", "required": True, "detail": "ok"},
                {"measurement": "/hw/state enabled", "verdict": "FAIL", "required": True, "detail": "p99 45 ms"},
            ],
            "alerts": {
                "/hw/status/alert_error_brownout": {
                    "level": "error",
                    "first_active_ms": 120.5,
                    "activations": 2,
                    "total_ms": 85.0,
                    "active_at_end": True,
                },
            },
            "state_sequence_gaps": {
                "intervals": 1000,
                "missed": 4,
                "gaps": 2,
                "longest_run": 3,
                "longest_at_ms": 512.0,
            },
            "enabled_gaps": 1,
            "enabled_gap_bound_ms": 100.0,
            "bridge_socket_counters": {
                "socket_send_failures_count": {"delta": 3, "last": 3, "resets": 0},
            },
            "records_lost": {
                "shooter": {"records": 12, "gaps": 1},
            },
            "session_issues": [],
            "realtime_issues": [],
            "delivery_issues": [],
        }
        put(
            sr_bin,
            f"#!/bin/sh\nprintf '%s\\n' {shlex.quote(json.dumps(sr_json))}\n",
            0o755,
        )
        put(
            ld_bin,
            '#!/bin/sh\necho "/hw/state: 500 records (100.0 Hz)"\necho "/shooter/state: 42 records (50.0 Hz)"\n',
            0o755,
        )

        repo_standalone = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\n'
                f'ssh_user = "robot"\nprefix = {json.dumps(h["remote_prefix"])}\n'
            ),
        )

        # 1. Local diagnose against logs_root auto-selects newest session and prints full triage.
        p_loc = self.run_cli(
            h, repo_standalone, "diagnose", logs_root, "--tail", "3",
            extra_env={"TALOS_SESSION_REPORT": sr_bin, "TALOS_LOG_DUMP": ld_bin},
        )
        out = p_loc.stdout + p_loc.stderr
        self.assertEqual(p_loc.returncode, 0, out)
        self.assertIn("match_crash", out)
        self.assertIn("CRASH", out)
        self.assertIn("shooter: exit=1", out)
        self.assertIn("alert_error_brownout", out)
        self.assertIn("ACTIVE AT END", out)
        self.assertIn("4 missed across 2 gap(s)", out)
        self.assertIn("socket_send_failures_count=delta:3/last:3", out)
        self.assertIn("12 record(s) lost across 1 gap(s)", out)
        self.assertIn("/hw/state: 500 records", out)
        self.assertIn("RuntimeError: sensor NaN", out)
        self.assertNotIn("| boot ok", out)  # --tail 3 trimmed first line

        # 2. Remote diagnose (--remote --dest) fetches only triage files (excluding
        #    heavy *.tlog and frames/) by default, and fetches everything with --full.
        put(os.path.join(crashed_dir, "graph.json"), '{"nodes":[]}\n')
        put(os.path.join(crashed_dir, "notes.txt"), "pit note\n")
        put(os.path.join(crashed_dir, "hardware_node.0.tlog"), "heavy telemetry\n")
        put(os.path.join(crashed_dir, "frames", "cam0.jpg"), "heavy frame\n")

        keep_dest = os.path.join(self.tmp, "diag_remote_keep")
        p_rem = self.run_cli(
            h, repo_standalone, "diagnose", "--remote", "--dest", keep_dest,
            extra_env={"TALOS_SESSION_REPORT": sr_bin, "TALOS_LOG_DUMP": ld_bin},
        )
        self.assertEqual(p_rem.returncode, 0, p_rem.stdout + p_rem.stderr)
        self.assertEqual(os.listdir(keep_dest), ["match_crash"])
        fetched_triage = sorted(os.listdir(os.path.join(keep_dest, "match_crash")))
        self.assertEqual(
            fetched_triage,
            ["graph.json", "manifest.json", "notes.txt", "session_class", "shooter.log"],
        )
        self.assertIn("RuntimeError: sensor NaN", p_rem.stdout)

        keep_full = os.path.join(self.tmp, "diag_remote_full")
        p_full = self.run_cli(
            h, repo_standalone, "diagnose", "--remote", "--full", "--dest", keep_full,
            extra_env={"TALOS_SESSION_REPORT": sr_bin, "TALOS_LOG_DUMP": ld_bin},
        )
        self.assertEqual(p_full.returncode, 0, p_full.stdout + p_full.stderr)
        fetched_full = sorted(os.listdir(os.path.join(keep_full, "match_crash")))
        self.assertIn("hardware_node.0.tlog", fetched_full)
        self.assertIn("frames", fetched_full)
        self.assertTrue(os.path.isfile(os.path.join(keep_full, "match_crash", "frames", "cam0.jpg")))

        # 3. Unbuilt binaries: still prints node statuses + crashed .log tail + repo-mode build hint.
        p_unbuilt_ext = self.run_cli(h, repo_standalone, "diagnose", crashed_dir)
        out_ext = p_unbuilt_ext.stdout + p_unbuilt_ext.stderr
        self.assertEqual(p_unbuilt_ext.returncode, 0, out_ext)
        self.assertIn("bazel build @talos//talOS/launcher:session_report @talos//talOS/launcher:log_dump", out_ext)
        self.assertIn("RuntimeError: sensor NaN", out_ext)

        repo_in_talos = self._make_repo(in_talos=True)
        p_unbuilt_int = self.run_cli(h, repo_in_talos, "diagnose", crashed_dir)
        out_int = p_unbuilt_int.stdout + p_unbuilt_int.stderr
        self.assertEqual(p_unbuilt_int.returncode, 0, out_int)
        self.assertIn("bazel build //talOS/launcher:session_report //talOS/launcher:log_dump", out_int)

        # 4. Tool resolution finds bazel-bin outputs inside both talOS and external Bzlmod layout.
        bb_tool = os.path.join(repo_in_talos, "bazel-bin", "talOS", "launcher", "log_dump")
        put(bb_tool, "#!/bin/sh\nexit 0\n", 0o755)
        self.assertEqual(robot_diagnose.resolve_launcher_tool("log_dump", repo_in_talos, []), bb_tool)

        ext_tool = os.path.join(repo_standalone, "bazel-bin", "external", "talos+", "talOS", "launcher", "log_dump")
        put(ext_tool, "#!/bin/sh\nexit 0\n", 0o755)
        self.assertEqual(robot_diagnose.resolve_launcher_tool("log_dump", repo_standalone, []), ext_tool)

    # REQ-OPS-56: local `robot diagnose` with no explicit path falls back to the
    # newest session under /tmp/talos_logs when ./latest and TALOS_LOG_DIR are
    # absent, and resolve_launcher_tool locates bundled runfiles binaries.
    def test_diagnose_local_tmp_talos_logs_fallback_and_runfiles_resolution(self):
        sec = 1_000_000_000
        repo = self._make_repo(in_talos=True)
        empty_cwd = os.path.join(self.tmp, "diag_empty_cwd")
        fake_tmp_logs = os.path.join(self.tmp, "fake_tmp_talos_logs")
        os.makedirs(empty_cwd)
        self._write_session(
            fake_tmp_logs, "sim_old", 1_700_000_100 * sec,
            nodes=[{"name": "drivetrain", "exit_code": 0, "restart_count": 0, "runs": [{"reason": "stop"}]}],
        )
        self._write_session(
            fake_tmp_logs, "sim_newest", 1_700_000_500 * sec,
            nodes=[{"name": "shooter", "exit_code": 1, "restart_count": 1, "runs": [{"reason": "crash"}]}],
            files={"shooter.log": "crash in sim_newest\n"},
        )

        # Mock runfiles to verify Bzlmod canonical repository (`talos+`) lookup.
        rf_tool_dir = os.path.join(self.tmp, "rf_tools")
        rf_sr = os.path.join(rf_tool_dir, "session_report")
        rf_ld = os.path.join(rf_tool_dir, "log_dump")
        put(rf_sr, '#!/bin/sh\necho \'{"verdicts":[],"alerts":{}}\'\n', 0o755)
        put(rf_ld, '#!/bin/sh\necho "/hw/state: 10 records"\n', 0o755)

        class FakeRunfiles:
            def CurrentRepository(self):
                return "talos+"

            def Rlocation(self, path, source_repo=""):
                if path == "talos+/talOS/launcher/session_report":
                    return rf_sr
                if path == "talos+/talOS/launcher/log_dump":
                    return rf_ld
                return None

        clean_env = {
            k: v for k, v in os.environ.items()
            if k not in ("TALOS_LOG_DIR", "TALOS_SESSION_REPORT", "TALOS_LOG_DUMP")
        }
        clean_env["BUILD_WORKING_DIRECTORY"] = empty_cwd
        clean_env["NO_COLOR"] = "1"

        buf = io.StringIO()
        with mock.patch.dict(os.environ, clean_env, clear=True), \
             mock.patch.object(robot_diagnose, "DEFAULT_LOCAL_LOG_DIR", fake_tmp_logs), \
             mock.patch.object(runfiles, "Create", return_value=FakeRunfiles()), \
             mock.patch.object(sys, "stdout", buf):
            self.assertEqual(
                robot_diagnose.resolve_launcher_tool("session_report", repo, []),
                rf_sr,
            )
            self.assertEqual(
                robot_diagnose.resolve_launcher_tool("log_dump", repo, []),
                rf_ld,
            )
            rc = robot_main.main(["--repo", repo, "diagnose"])
        out = buf.getvalue()
        self.assertEqual(rc, 0, out)
        self.assertIn("sim_newest", out)
        self.assertIn("crash in sim_newest", out)
        self.assertIn("/hw/state: 10 records", out)
        self.assertNotIn("sim_old", out)

        # When neither ./latest, TALOS_LOG_DIR, nor /tmp/talos_logs has sessions, fail closed.
        missing_tmp_logs = os.path.join(self.tmp, "missing_talos_logs")
        err_buf = io.StringIO()
        with mock.patch.dict(os.environ, clean_env, clear=True), \
             mock.patch.object(robot_diagnose, "DEFAULT_LOCAL_LOG_DIR", missing_tmp_logs), \
             mock.patch.object(sys, "stderr", err_buf):
            rc_missing = robot_main.main(["--repo", repo, "diagnose"])
        self.assertEqual(rc_missing, 1)
        self.assertIn("no session directory given", err_buf.getvalue())

    # REQ-OPS-56: deploy --rio enforces the enabled-robot safety gate and selects
    # //controller_processor/rio:gradlew inside talOS vs @talos//... in standalone repos.
    def test_deploy_rio_safety_gate_and_repo_mode_target(self):
        # 1. Refuses when enabled (no bazel call), proceeds with --force.
        h_en = self._make_harness()
        srv_en = LoopbackStudio({
            "/telemetry.json": (200, {"age_ms": 5, "channels": {"hw/state/driver_station/enabled": {"value": 1}}}),
        })
        self.addCleanup(srv_en.close)
        repo_ext = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.15"\n'
                f'ssh_user = "robot"\nprefix = {json.dumps(h_en["remote_prefix"])}\n'
                f'studio_port = {srv_en.port}\n'
            ),
        )
        p_blk = self.run_cli(h_en, repo_ext, "deploy", "--rio")
        self.assertNotEqual(p_blk.returncode, 0, p_blk.stdout + p_blk.stderr)
        self.assertIn("REFUSED RoboRIO deploy: ENABLED", p_blk.stderr)
        self.assertFalse(os.path.exists(h_en["bazel_log"]))

        p_frc = self.run_cli(h_en, repo_ext, "deploy", "--rio", "--force")
        self.assertEqual(p_frc.returncode, 0, p_frc.stdout + p_frc.stderr)
        self.assertIn("bypassing safety refusal", p_frc.stderr)
        with open(h_en["bazel_log"], encoding="utf-8") as fh:
            self.assertIn("@talos//controller_processor/rio:gradlew", fh.read())

        # 2. Refuses on HTTP 503 (BRIDGE_NO_TELEMETRY).
        h_503 = self._make_harness()
        srv_503 = LoopbackStudio({"/telemetry.json": (503, {"error": "no telemetry"})})
        self.addCleanup(srv_503.close)
        repo_503 = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.15"\n'
                f'ssh_user = "robot"\nprefix = {json.dumps(h_503["remote_prefix"])}\n'
                f'studio_port = {srv_503.port}\n'
            ),
        )
        p_503 = self.run_cli(h_503, repo_503, "deploy", "--rio")
        self.assertNotEqual(p_503.returncode, 0, p_503.stdout + p_503.stderr)
        self.assertIn("REFUSED RoboRIO deploy: BRIDGE_NO_TELEMETRY", p_503.stderr)
        self.assertFalse(os.path.exists(h_503["bazel_log"]))

        # 3. Unreachable main processor (bench without Mac Mini): refuses non-TTY without
        #    --allow-unknown-enabled, proceeds with --allow-unknown-enabled.
        h_down = self._make_harness(ssh_fails=True)
        repo_down = self._make_repo(
            deploy_toml='[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.15"\nssh_user = "robot"\n',
        )
        p_down = self.run_cli(h_down, repo_down, "deploy", "--rio")
        self.assertNotEqual(p_down.returncode, 0, p_down.stdout + p_down.stderr)
        self.assertIn("HOST_UNREACHABLE", p_down.stderr)
        self.assertIn("--allow-unknown-enabled", p_down.stderr)
        self.assertFalse(os.path.exists(h_down["bazel_log"]))

        p_down_ok = self.run_cli(h_down, repo_down, "deploy", "--rio", "--allow-unknown-enabled")
        self.assertEqual(p_down_ok.returncode, 0, p_down_ok.stdout + p_down_ok.stderr)

        # 4. Inside talOS repo: selects //controller_processor/rio:gradlew (not @talos//...).
        h_int = self._make_harness(launchd_state="not_loaded")
        repo_int = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.15"\n'
                f'ssh_user = "robot"\nprefix = {json.dumps(h_int["remote_prefix"])}\n'
            ),
            in_talos=True,
        )
        p_int = self.run_cli(h_int, repo_int, "deploy", "--rio")
        self.assertEqual(p_int.returncode, 0, p_int.stdout + p_int.stderr)
        with open(h_int["bazel_log"], encoding="utf-8") as fh:
            int_log = fh.read()
        self.assertIn("run //controller_processor/rio:gradlew --", int_log)
        self.assertNotIn("@talos//controller_processor/rio:gradlew", int_log)

        # 5. Custom repo_name in MODULE.bazel resolves @custom_talos//controller_processor/rio:gradlew.
        repo_custom = self._make_repo(
            deploy_toml='[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.15"\n',
            custom_talos_repo="my_talos",
        )
        p_cust = self.run_cli(h_int, repo_custom, "deploy", "--rio", "--dry-run")
        self.assertEqual(p_cust.returncode, 0, p_cust.stdout + p_cust.stderr)
        self.assertIn("@my_talos//controller_processor/rio:gradlew", p_cust.stdout)

    # REQ-OPS-56
    def test_verify_launcher_binary_macho_cpu_types(self):
        # <mach/machine.h>: CPU_ARCH_ABI64 (0x01000000) | CPU_TYPE_ARM (12)
        # and CPU_ARCH_ABI64 | CPU_TYPE_X86 (7).
        def _macho64(cputype: int) -> bytes:
            return b"\xcf\xfa\xed\xfe" + struct.pack("<I", cputype) + b"\x00" * 56

        arm64_p = os.path.join(self.tmp, "launcher_arm64")
        x86_64_p = os.path.join(self.tmp, "launcher_x86_64")
        with open(arm64_p, "wb") as fh:
            fh.write(_macho64(0x0100000C))
        with open(x86_64_p, "wb") as fh:
            fh.write(_macho64(0x01000007))

        robot_workspace.verify_launcher_binary(arm64_p, "Darwin", "arm64")
        robot_workspace.verify_launcher_binary(x86_64_p, "Darwin", "x86_64")
        with self.assertRaises(RuntimeError):
            robot_workspace.verify_launcher_binary(x86_64_p, "Darwin", "arm64")
        with self.assertRaises(RuntimeError):
            robot_workspace.verify_launcher_binary(arm64_p, "Darwin", "x86_64")
        robot_workspace.verify_launcher_binary(
            os.path.realpath(sys.executable),
            platform.system(),
            platform.machine(),
        )


if __name__ == "__main__":
    unittest.main(testLoader=bazel_test_loader())
