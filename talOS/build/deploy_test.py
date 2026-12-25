"""Tests tools/deploy.sh's bundle installation, selection, run, boot
configuration, rollback, pruning, and session log commands."""

import json
import os
import plistlib
import re
import subprocess
import sys
import tempfile
import unittest

from python.runfiles import runfiles
from talOS.build.bundle_builder_test_support import put


class DeployTest(unittest.TestCase):
    def deploy(self, prefix, *args, cwd=None, path=None):
        script = os.path.abspath(
            runfiles.Create().Rlocation("_main/tools/deploy.sh"))
        env = dict(os.environ)
        # Never the machine's own boot service log.
        env["TALOS_LAUNCHD_STDERR"] = os.path.join(prefix, "launchd.stderr.log")
        if path:
            env["PATH"] = path + os.pathsep + env["PATH"]
        return subprocess.run(["bash", script, *args, "--prefix", prefix],
                              cwd=cwd, capture_output=True, text=True, env=env)

    def macos(self, tmp, filevault="FileVault is Off.", autorestart="1",
              sleep="0"):
        """A PATH directory faking macOS and its power settings. `sudo`
        records its arguments and fails, so nothing privileged runs."""
        bin_dir = os.path.join(tmp, "fake_bin")
        scripts = {
            "uname": "echo Darwin",
            "fdesetup": f"echo '{filevault}'",
            "pmset": ("printf 'Currently in use:\\n"
                      f" autorestart          {autorestart}\\n"
                      f" sleep                {sleep} (sleep prevented by x)"
                      "\\n'"),
            "defaults": "exit 1",
            "sudo": f'echo "$*" >> "{tmp}/sudo.log"; exit 1',
        }
        for name, body in scripts.items():
            put(os.path.join(bin_dir, name), f"#!/bin/sh\n{body}\n")
            os.chmod(os.path.join(bin_dir, name), 0o755)
        return bin_dir

    def session(self, prefix, name, timestamp, start_ns=0, **fields):
        path = os.path.join(prefix, "logs", name)
        put(os.path.join(path, "manifest.json"), json.dumps({
            "session_id": name, "config_path": "config/robot.toml",
            "config_sha256": "abcdef", "start_wall_ns": start_ns,
            "nodes": [], **fields}))
        put(os.path.join(path, "arm.0.tlog"), "first attempt")
        put(os.path.join(path, "arm.1.tlog"), "restarted attempt")
        os.utime(os.path.join(path, "manifest.json"), ns=(timestamp, timestamp))
        return path

    def bundle(self, prefix, stamp):
        """An installed bundle, read-only as install leaves it."""
        path = os.path.join(prefix, "bundles", stamp)
        put(os.path.join(path, "bin", "node"), "")
        put(os.path.join(path, "run.sh"), "")
        for parent, dirs, files in os.walk(path):
            for name in dirs + files:
                os.chmod(os.path.join(parent, name), 0o555)
        os.chmod(path, 0o555)
        return path

    def test_logs_orders_sessions_by_start_time_and_reports_each(self):
        second = 1_000_000_000
        with tempfile.TemporaryDirectory() as tmp:
            # Names and manifest modification times both sort opposite to
            # the recorded start times; an id is not a time.
            newest = self.session(
                tmp, "a_new", 1 * second, start_ns=1_700_000_300 * second,
                git_revision="0123456789abcdef", git_dirty=True,
                nodes=[{"name": "arm", "exit_code": 0, "restart_count": 1,
                        "runs": [{"reason": "crash"}, {"reason": "stop"}]},
                       {"name": "shooter", "exit_code": 0,
                        "runs": [{"reason": "stop"}]}])
            put(os.path.join(newest, "session_class"), "match 30\n")
            oldest = self.session(tmp, "z_old", 3 * second,
                                  start_ns=1_700_000_100 * second)
            # No start time: ordered by the directory's modification time.
            middle = self.session(tmp, "m_mid", 2 * second)
            os.utime(middle, ns=(1_700_000_200 * second,) * 2)
            proc = self.deploy(tmp, "logs")
            self.assertEqual(proc.returncode, 0, proc.stderr)
            out = proc.stdout
            self.assertLess(out.index(oldest), out.index(middle))
            self.assertLess(out.index(middle), out.index(newest))
            self.assertIn(f"newest session manifest: {newest}/manifest.json",
                          out)

            def fields(prefix):
                return next(line.split() for line in out.splitlines()
                            if line.strip().startswith(prefix))

            summary = fields("session a_new")
            for field in ("0123456789ab", "dirty", "match"):
                self.assertIn(field, summary)
            self.assertRegex(" ".join(fields(newest)), r"\b1 crash, 2 stop\b")
            self.assertIn("unstamped", fields(oldest))
            self.assertIn("unclassified", fields(oldest))
            self.assertIn("last=stop", fields("arm:"))
            self.assertIn("restarts=1", fields("arm:"))
            self.assertNotIn("left no manifest", out)
            self.assertNotIn("talos", summary)

    # deploy.sh logs surfaces talos_git_revision when present in a session's
    # manifest.json and omits it otherwise.
    def test_logs_reports_talos_revision_when_present(self):
        second = 1_000_000_000
        with tempfile.TemporaryDirectory() as tmp:
            self.session(
                tmp, "dual", 1 * second, start_ns=1_700_000_100 * second,
                git_revision="1111222233334444", git_dirty=False,
                talos_git_revision="abcdef0123456789", talos_git_dirty=True)
            proc = self.deploy(tmp, "logs")
            self.assertEqual(proc.returncode, 0, proc.stderr)
            header = next(line for line in proc.stdout.splitlines()
                          if line.startswith("session dual"))
            self.assertIn("revision 111122223333 talos abcdef012345 dirty",
                          header)

    def test_logs_shows_launcher_stderr_a_failed_launch_left(self):
        second = 1_000_000_000
        with tempfile.TemporaryDirectory() as tmp:
            self.session(tmp, "one", 1, start_ns=1_700_000_000 * second)
            stderr_log = os.path.join(tmp, "launchd.stderr.log")
            put(stderr_log, "older line\nconfig error: no [robot] table\n")
            # Written before the newest session started: stale, not shown.
            os.utime(stderr_log, ns=(1_600_000_000 * second,) * 2)
            proc = self.deploy(tmp, "logs")
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn(f"launcher stderr under launchd: {stderr_log}",
                          proc.stdout)
            self.assertNotIn("config error", proc.stdout)
            # A later launch failed before it wrote any manifest.
            os.utime(stderr_log, ns=(1_700_000_100 * second,) * 2)
            proc = self.deploy(tmp, "logs")
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("  | config error: no [robot] table", proc.stdout)

    def test_enable_boot_on_macos_is_unthrottled_with_bounded_stderr(self):
        with tempfile.TemporaryDirectory() as tmp:
            prefix = os.path.join(tmp, "prefix")
            proc = self.deploy(prefix, "enable-boot", "--dry-run",
                               path=self.macos(tmp))
            self.assertEqual(proc.returncode, 0, proc.stderr)
            out = proc.stdout
            plist = plistlib.loads(out[out.index("<?xml"):
                                       out.index("</plist>") + 8].encode())
            # Unset, launchd throttles the job's CPU and I/O.
            self.assertEqual(plist["ProcessType"], "Interactive")
            # Outside the log root the service account owns: root's
            # newsyslog chowns rotated copies there by path.
            stderr_log = "/Library/Logs/talos/launchd.stderr.log"
            self.assertEqual(plist["StandardErrorPath"], stderr_log)
            self.assertEqual(plist["StandardOutPath"], "/dev/null")
            # newsyslog rotates it past 1024 KiB, keeping four copies, with
            # no "turned over" line (B) and no process to signal (N).
            self.assertRegex(
                out, rf"(?m)^{re.escape(stderr_log)} \S+ 644 4 1024 \* NB$")
            self.assertIn("+ sudo pmset -a autorestart 1 sleep 0", out)

    def test_enable_boot_refuses_filevault_before_writing_anything(self):
        with tempfile.TemporaryDirectory() as tmp:
            proc = self.deploy(os.path.join(tmp, "prefix"), "enable-boot",
                               path=self.macos(tmp, "FileVault is On."))
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn("FileVault is On.", proc.stderr)
            self.assertFalse(os.path.exists(os.path.join(tmp, "sudo.log")))

    def test_boot_check_fails_unless_each_boot_setting_holds(self):
        cases = {
            "ok": ({}, 0),
            "filevault pending": (
                {"filevault": "FileVault is Off, but will be enabled after "
                              "the next restart."}, 1),
            "no autorestart": ({"autorestart": "0"}, 1),
            "sleeps": ({"sleep": "10"}, 1),
        }
        for name, (settings, status) in cases.items():
            with self.subTest(name), tempfile.TemporaryDirectory() as tmp:
                proc = self.deploy(tmp, "boot-check",
                                   path=self.macos(tmp, **settings))
                self.assertEqual(proc.returncode, status, proc.stdout)

    def test_logs_with_an_empty_log_root_lists_no_session(self):
        # A fresh install's log root exists before its first session: the
        # status command succeeds and names no session or manifest in it.
        with tempfile.TemporaryDirectory() as tmp:
            root = os.path.join(tmp, "logs")
            os.makedirs(root)
            proc = self.deploy(tmp, "logs")
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertNotIn(root + os.sep, proc.stdout)

    def test_logs_does_not_require_an_installed_bundle(self):
        with tempfile.TemporaryDirectory() as tmp:
            proc = self.deploy(tmp, "logs")
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("no session directories", proc.stdout)

    def test_fetch_copies_complete_sessions_and_refuses_merging(self):
        with tempfile.TemporaryDirectory() as tmp:
            prefix = os.path.join(tmp, "prefix")
            sessions = [self.session(prefix, name, index + 1)
                        for index, name in enumerate(("one", "two"))]
            dest = os.path.join(tmp, "collected logs")
            proc = self.deploy(prefix, "fetch", dest)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            for session in sessions:
                copied = os.path.join(dest, os.path.basename(session))
                self.assertEqual(sorted(os.listdir(copied)),
                                 ["arm.0.tlog", "arm.1.tlog", "manifest.json"])
                for name in os.listdir(copied):
                    with open(os.path.join(session, name), "rb") as source:
                        with open(os.path.join(copied, name), "rb") as target:
                            self.assertEqual(source.read(), target.read())
            proc = self.deploy(prefix, "fetch", dest)
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn("already exists", proc.stderr)
            proc = self.deploy(prefix, "fetch", os.path.join(prefix, "logs", "copy"))
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn("outside the log root", proc.stderr)

    def test_install_with_a_relative_prefix_selects_the_copy(self):
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            build = os.path.join(tmp, "build")
            put(os.path.join(build, "run.sh"), "#!/bin/sh\n")
            os.chmod(os.path.join(build, "run.sh"), 0o755)
            proc = self.deploy("robot", "install", build, cwd=tmp)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertTrue(os.path.isfile(
                os.path.join(tmp, "robot", "current", "run.sh")))

    # REQ-OPS-53
    def test_install_refuses_a_testonly_bundle_outside_a_test(self):
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            def stub(name, manifest):
                path = os.path.join(tmp, name)
                put(os.path.join(path, "run.sh"), "#!/bin/sh\n")
                os.chmod(os.path.join(path, "run.sh"), 0o755)
                put(os.path.join(path, "bundle_manifest.toml"), manifest)
                return path

            header = 'bundle_version = 1\nconfig_path = "config/robot.toml"\n'
            fixture = stub("fixture", header + "testonly = true\n")
            robot = stub("robot", header)
            # As a person on a robot runs it: no Bazel test around it.
            robot_env = {k: v for k, v in os.environ.items()
                         if k not in ("TEST_TMPDIR", "TEST_TARGET")}
            test_dir = os.path.join(tmp, "x")
            test_env = dict(robot_env, TEST_TMPDIR=test_dir,
                            TEST_TARGET="//talOS/build:bundle_builder_test")
            stale_env = dict(robot_env, TEST_TMPDIR=test_dir)
            inside = os.path.join(test_dir, "prefix")
            for name, bundle, env, prefix, installs in (
                    ("test-only, on a robot", fixture, robot_env,
                     os.path.join(tmp, "robot_prefix"), False),
                    ("ordinary, on a robot", robot, robot_env,
                     os.path.join(tmp, "ordinary_prefix"), True),
                    # A sibling whose name extends TEST_TMPDIR's is outside.
                    ("test-only, beside the test's directory", fixture,
                     test_env, os.path.join(tmp, "xy", "prefix"), False),
                    # A stale TEST_TMPDIR alone is not a Bazel test.
                    ("test-only, TEST_TARGET unset", fixture, stale_env,
                     inside, False),
                    ("test-only, in a test", fixture, test_env, inside,
                     True)):
                with self.subTest(name):
                    proc = subprocess.run(
                        ["bash", os.path.abspath(runfiles.Create().Rlocation(
                            "_main/tools/deploy.sh")),
                         "install", bundle, "--prefix", prefix,
                         "--no-warm-up"],
                        capture_output=True, text=True, env=env)
                    if installs:
                        self.assertEqual(proc.returncode, 0, proc.stderr)
                        self.assertTrue(os.path.isfile(
                            os.path.join(prefix, "current", "run.sh")))
                        continue
                    self.assertNotEqual(proc.returncode, 0, proc.stdout)
                    self.assertIn(bundle, proc.stderr)
                    self.assertIn("testonly", proc.stderr)
                    # Refused before anything is written.
                    self.assertFalse(os.path.lexists(prefix), proc.stdout)

    def selected(self, tmp):
        """A prefix whose `current` selects a stub bundle whose run.sh
        records its pid, TALOS_LOG_DIR and arguments, one a line, in the
        returned file."""
        prefix = os.path.join(tmp, "prefix")
        record = os.path.join(tmp, "ran")
        bundle = os.path.join(prefix, "bundles", "20260101_000000_1")
        put(os.path.join(bundle, "run.sh"),
            "#!/bin/sh\n{ echo \"$$\"; echo \"$TALOS_LOG_DIR\"; "
            "for a in \"$@\"; do echo \"$a\"; done; } > " + record + "\n")
        os.chmod(os.path.join(bundle, "run.sh"), 0o755)
        os.symlink(bundle, os.path.join(prefix, "current"))
        return prefix, record

    def host(self, tmp, system, running=None):
        """A PATH directory faking `uname` as `system` ("Linux" or
        "Darwin") and a boot service (systemd's talos.service, launchd's
        org.talos.robot) running the program `running`, or none."""
        bin_dir = os.path.join(tmp, "fake_host")
        if running:
            systemctl = (
                'case "$*" in *ActiveState*) echo active ;; '
                f'*ExecStart*) echo "{{ path={running} ; argv[]={running} ; '
                'ignore_errors=no }" ;; esac')
            launchctl = (f'printf "system/org.talos.robot = {{\\n\\tstate = '
                         f'running\\n\\tprogram = {running}\\n}}\\n"')
        else:
            systemctl = 'case "$*" in *ActiveState*) echo inactive ;; esac'
            launchctl = "exit 113"
        for name, body in (("uname", f"echo {system}"),
                           ("systemctl", systemctl),
                           ("launchctl", launchctl)):
            put(os.path.join(bin_dir, name), f"#!/bin/sh\n{body}\n")
            os.chmod(os.path.join(bin_dir, name), 0o755)
        return bin_dir

    # REQ-OPS-54
    def test_run_dry_run_takes_the_boot_units_limits_on_linux_only(self):
        for system in ("Linux", "Darwin"):
            with self.subTest(system), tempfile.TemporaryDirectory() as tmp:
                prefix, record = self.selected(tmp)
                # Another prefix's boot service does not refuse this one.
                path = self.host(tmp, system, "/elsewhere/current/run.sh")
                proc = self.deploy(prefix, "run", "--dry-run", "--remote",
                                   "10.0.0.9", path=path)
                self.assertEqual(proc.returncode, 0, proc.stderr)
                lines = [line for line in proc.stdout.splitlines()
                         if line.startswith("+ ")]
                launch = (f"+ exec env TALOS_LOG_DIR={prefix}/logs "
                          f"{prefix}/current/run.sh --remote 10.0.0.9")
                limits = ["+ ulimit -r 50", "+ ulimit -l unlimited"]
                self.assertEqual(
                    lines, (limits if system == "Linux" else []) + [launch],
                    proc.stdout)
                self.assertFalse(os.path.exists(record))

    # REQ-OPS-54
    def test_run_becomes_the_launcher_with_its_arguments(self):
        # The macOS form, which takes no limit, so it runs on any host.
        with tempfile.TemporaryDirectory() as tmp:
            prefix, record = self.selected(tmp)
            env = dict(os.environ, PATH=self.host(tmp, "Darwin") + os.pathsep
                       + os.environ["PATH"])
            # After `--`, even deploy.sh's own flags go to run.sh.
            proc = subprocess.run(
                ["bash", os.path.abspath(runfiles.Create().Rlocation(
                    "_main/tools/deploy.sh")), "run", "--prefix", prefix,
                 "--remote", "10.0.0.9", "--", "--dry-run"],
                capture_output=True, text=True, env=env)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            with open(record, encoding="utf-8") as f:
                pid, log_dir, *args = f.read().splitlines()
            # run.sh, and the launcher it execs, run in deploy.sh's process,
            # whose pid it printed.
            self.assertRegex(proc.stdout, rf"\bpid {pid}\b")
            self.assertEqual(log_dir, os.path.join(prefix, "logs"))
            self.assertIn(log_dir, proc.stdout)
            self.assertEqual(args, ["--remote", "10.0.0.9", "--dry-run"])

    # REQ-OPS-54
    def test_run_refuses_while_the_boot_service_runs_the_same_bundle(self):
        for system in ("Linux", "Darwin"):
            with self.subTest(system), tempfile.TemporaryDirectory() as tmp:
                prefix, record = self.selected(tmp)
                path = self.host(tmp, system,
                                 os.path.join(prefix, "current", "run.sh"))
                proc = self.deploy(prefix, "run", path=path)
                self.assertNotEqual(proc.returncode, 0, proc.stdout)
                self.assertIn(os.path.join(prefix, "current", "run.sh"),
                              proc.stderr)
                self.assertFalse(os.path.exists(record), proc.stdout)

    # REQ-OPS-54
    @unittest.skipUnless(sys.platform.startswith("linux"),
                         "RLIMIT_RTPRIO is Linux's")
    def test_run_on_linux_starts_nothing_without_the_limit_grant(self):
        import resource

        script = os.path.abspath(runfiles.Create().Rlocation(
            "_main/tools/deploy.sh"))

        def assert_limit_refusal(proc, record):
            self.assertNotEqual(proc.returncode, 0, proc.stdout)
            lines = proc.stderr.splitlines()
            self.assertEqual(len(lines), 1, proc.stderr)
            self.assertIn("limits.d/talos.conf", lines[0])
            self.assertIn("rtprio", lines[0])
            self.assertIn("memlock", lines[0])
            self.assertFalse(os.path.exists(record), proc.stdout)

        # Kernel RLIMIT_RTPRIO refusal.
        def lowered_rtprio():
            resource.setrlimit(resource.RLIMIT_RTPRIO, (0, 0))

        with tempfile.TemporaryDirectory() as tmp:
            prefix, record = self.selected(tmp)
            env = dict(os.environ, PATH=self.host(tmp, "Linux") + os.pathsep
                       + os.environ["PATH"])
            proc = subprocess.run(
                ["bash", script, "run", "--prefix", prefix],
                capture_output=True, text=True, env=env,
                preexec_fn=lowered_rtprio)
            assert_limit_refusal(proc, record)

        # Independent RLIMIT_MEMLOCK failure (rtprio granted, memlock denied),
        # independent RLIMIT_RTPRIO failure (rtprio denied, memlock granted),
        # and both-granted control — exercised via BASH_ENV ulimit shim so
        # memlock is tested independently even on hosts where hard rtprio is 0.
        for label, rt_ok, ml_ok in (
                ("memlock_only_fails", True, False),
                ("rtprio_only_fails", False, True),
                ("both_succeed", True, True)):
            with self.subTest(label), tempfile.TemporaryDirectory() as tmp:
                prefix, record = self.selected(tmp)
                shim = os.path.join(tmp, "ulimit_shim.sh")
                put(shim, (
                    "ulimit() {\n"
                    f"  case \"$*\" in\n"
                    f"    '-r 50') return {0 if rt_ok else 1} ;;\n"
                    f"    '-l unlimited') return {0 if ml_ok else 1} ;;\n"
                    f"    '-H -r') echo {50 if rt_ok else 0} ;;\n"
                    f"    '-H -l') echo {'unlimited' if ml_ok else 8192} ;;\n"
                    f"    *) builtin ulimit \"$@\" ;;\n"
                    f"  esac\n"
                    "}\n"
                ))
                env = dict(os.environ,
                           PATH=self.host(tmp, "Linux") + os.pathsep
                           + os.environ["PATH"],
                           BASH_ENV=shim)
                proc = subprocess.run(
                    ["bash", script, "run", "--prefix", prefix],
                    capture_output=True, text=True, env=env)
                if rt_ok and ml_ok:
                    self.assertEqual(proc.returncode, 0, proc.stderr)
                    self.assertTrue(os.path.exists(record), proc.stdout)
                else:
                    assert_limit_refusal(proc, record)

    # REQ-OPS-54: an unwritable `<prefix>/logs` root is refused naming
    # `--output-dir` without starting the launcher, while `--output-dir DIR`
    # overrides the root, succeeds, and prints the override root.
    def test_run_refuses_unwritable_log_root_unless_output_dir_given(self):
        script = os.path.abspath(runfiles.Create().Rlocation(
            "_main/tools/deploy.sh"))
        with tempfile.TemporaryDirectory() as tmp:
            prefix, record = self.selected(tmp)
            logs = os.path.join(prefix, "logs")
            os.makedirs(logs)
            env = dict(os.environ, PATH=self.host(tmp, "Darwin") + os.pathsep
                       + os.environ["PATH"])

            # Writable `<prefix>/logs` succeeds and prints that root.
            proc = subprocess.run(
                ["bash", script, "run", "--prefix", prefix],
                capture_output=True, text=True, env=env)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn(logs, proc.stdout)
            self.assertTrue(os.path.exists(record))
            os.remove(record)

            # Read-only (0555) `<prefix>/logs` is refused naming --output-dir.
            if os.geteuid() != 0:
                os.chmod(logs, 0o555)
                try:
                    proc = subprocess.run(
                        ["bash", script, "run", "--prefix", prefix],
                        capture_output=True, text=True, env=env)
                    self.assertNotEqual(proc.returncode, 0, proc.stdout)
                    self.assertIn(logs, proc.stderr)
                    self.assertIn("--output-dir", proc.stderr)
                    self.assertFalse(os.path.exists(record), proc.stdout)

                    # Passing `--output-dir <writable>` overrides the root,
                    # succeeds, prints pid and `--output-dir`, and forwards it.
                    writable = os.path.join(tmp, "writable_logs")
                    os.makedirs(writable)
                    dry = subprocess.run(
                        ["bash", script, "run", "--dry-run", "--prefix", prefix,
                         "--output-dir", writable],
                        capture_output=True, text=True, env=env)
                    self.assertEqual(dry.returncode, 0, dry.stderr)
                    self.assertIn(writable, dry.stdout)
                    self.assertFalse(os.path.exists(record), dry.stdout)

                    proc = subprocess.run(
                        ["bash", script, "run", "--prefix", prefix,
                         "--output-dir", writable],
                        capture_output=True, text=True, env=env)
                    self.assertEqual(proc.returncode, 0, proc.stderr)
                    with open(record, encoding="utf-8") as f:
                        pid, _, *args = f.read().splitlines()
                    self.assertRegex(proc.stdout, rf"\bpid {pid}\b")
                    self.assertIn("--output-dir", proc.stdout)
                    self.assertEqual(args, ["--output-dir", writable])
                finally:
                    os.chmod(logs, 0o755)

    def test_rollback_refuses_a_previous_bundle_that_is_gone(self):
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            current = self.bundle(tmp, "20260102_000000_1")
            os.symlink(current, os.path.join(tmp, "current"))
            os.symlink(os.path.join(tmp, "bundles", "20260101_000000_1"),
                       os.path.join(tmp, "previous"))
            proc = self.deploy(tmp, "rollback")
            self.assertNotEqual(proc.returncode, 0)
            self.assertEqual(os.readlink(os.path.join(tmp, "current")), current)

    def test_prune_keeps_the_newest_and_the_selected_bundles(self):
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            stamps = [f"2026010{day}_000000_1" for day in range(1, 7)]
            for stamp in stamps:
                self.bundle(tmp, stamp)
            # Both selections older than the newest two, linked relatively:
            # a selection is kept however its target is spelled.
            os.symlink(os.path.join("bundles", stamps[0]),
                       os.path.join(tmp, "current"))
            os.symlink(os.path.join("bundles", stamps[2]),
                       os.path.join(tmp, "previous"))
            proc = self.deploy(tmp, "prune", "--keep", "2")
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertEqual(sorted(os.listdir(os.path.join(tmp, "bundles"))),
                             [stamps[0], stamps[2], stamps[4], stamps[5]])


if __name__ == "__main__":
    unittest.main()
