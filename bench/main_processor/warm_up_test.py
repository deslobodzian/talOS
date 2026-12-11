"""tools/deploy.sh's warm-up runs each member of an installed bundle once,
in turn, before install's graph check and before anything is selected."""

import os
import re
import select
import shutil
import signal
import subprocess
import sys
import tempfile
import unittest

from python.runfiles import runfiles

from bench.main_processor.bundle_test_support import (
    SHORT_DEPLOY_TIMEOUT_S,
    assert_empty_install,
    assert_process_dead,
    deploy_script,
    run_deploy,
    write_executable,
    write_file,
)

STUB = """#!/usr/bin/env bash
me="$(cd "$(dirname "$0")" && pwd -P)/$(basename "$0")"
current="$(readlink "$STUB_PREFIX/current" || echo -)"
printf 'start %s %s %s %s\\n' "$me" "$$" "$current" "$*" >> "$STUB_LOG"
case "$(basename "$0")" in
  fails) printf 'end %s\\n' "$me" >> "$STUB_LOG"; exit 3 ;;
  dies) kill -KILL $$ ;;
  hangs)
    [ -z "${STUB_PREWARM:-}" ] || exit 0
    bash -c '
      printf "child %s %s\n" "$1" "$$" >> "$STUB_LOG"
      [ -z "${STUB_FIFO:-}" ] || echo up > "$STUB_FIFO"
      exec tail -f /dev/null
    ' _ "$me" &
    wait "$!" ;;
  run.sh)
    if [ -n "${STUB_CHECK_FIFO:-}" ]; then
      echo up > "$STUB_CHECK_FIFO"
      exec tail -f /dev/null
    fi
    printf 'end %s\\n' "$me" >> "$STUB_LOG"
    exit "${STUB_CHECK_EXIT:-0}" ;;
esac
printf 'end %s\\n' "$me" >> "$STUB_LOG"
"""

NATIVE_MARK = "bin/alpha.runfiles/site/mark.cpython-311-darwin.so"
NATIVE_DYLIB = "bin/alpha.runfiles/site/mark_two.dylib"


def stub_bundle(root, nodes):
    """A bundle laid out as talos_bundle writes one, every executable a stub."""
    write_file(os.path.join(root, "config", "robot.toml"), "[robot]\n")
    for rel in [f"bin/{n}" for n in nodes] + ["studio/studio_bridge", "launcher", "run.sh"]:
        write_executable(os.path.join(root, rel), STUB)
    lines = ['bundle_version = 1', 'config_path = "config/robot.toml"',
             'config_sha256 = "0"', '', '[studio]',
             'bridge = "studio/studio_bridge"', 'bridge_sha256 = "0"',
             'targets = ["//studio/bridge:studio_bridge"]',
             'webroot = "studio/webroot"']
    for n in nodes:
        lines += ['', '[[nodes]]', f'name = "{n}"',
                  f'targets = ["//x:{n}"]', f'binary = "bin/{n}"',
                  'binary_sha256 = "0"', 'language = "cpp"']
    write_file(os.path.join(root, "bundle_manifest.toml"), "\n".join(lines) + "\n")


def native_bundle(src):
    stub_bundle(src, ("alpha",))
    site = os.path.dirname(os.path.join(src, NATIVE_MARK))
    os.makedirs(site)
    mark_src = runfiles.Create().Rlocation(
        "_main/bench/main_processor/bundle_test_native_mark.so")
    shutil.copy(mark_src, os.path.join(src, NATIVE_MARK))
    shutil.copy(mark_src, os.path.join(src, NATIVE_DYLIB))
    with open(os.path.join(site, "broken.so"), "wb") as f:
        f.write(b"not a Mach-O file")
    return NATIVE_MARK, NATIVE_DYLIB


class WarmUpTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(tmp.cleanup)
        self.tmp = tmp.name
        self.prefix = os.path.join(self.tmp, "prefix")
        self.log = os.path.join(self.tmp, "stub.log")
        self.env = dict(os.environ, STUB_LOG=self.log, STUB_PREFIX=self.prefix)
        self.env.pop("TALOS_DEPLOY_WARM_UP_TIMEOUT_S", None)

    def deploy(self, *args, check_ok=True, env=None):
        proc = run_deploy(*args, prefix=self.prefix,
                          env=self.env if env is None else env,
                          timeout=SHORT_DEPLOY_TIMEOUT_S)
        if check_ok:
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        return proc

    def install(self, name, nodes, *args):
        src = os.path.join(self.tmp, name)
        stub_bundle(src, nodes)
        return self.deploy("install", src, *args)

    def records(self, check=False):
        if not os.path.exists(self.log):
            return []
        with open(self.log, encoding="utf-8") as f:
            return [r for r in (line.split(" ", 4)
                                for line in f.read().splitlines())
                    if (os.path.basename(r[1]) == "run.sh") == check]

    def assert_checked_after_warm_up(self, bundle):
        log = self.records(check=True)
        self.assertEqual([r[0] for r in log], ["start", "end"], log)
        self.assertEqual(log[0][1], os.path.join(bundle, "run.sh"), log)
        self.assertEqual(log[0][3], "-", log)
        self.assertTrue(log[0][4].startswith("--describe-only --output-dir "), log)
        last = open(self.log, encoding="utf-8").read().splitlines()[-1]
        self.assertEqual(last, f"end {os.path.join(bundle, 'run.sh')}")

    def assert_warmed_in_turn(self, bundle, nodes, selected, proc):
        records = self.records()
        out = proc.stdout + proc.stderr
        describe = "--describe --config config/robot.toml"
        started = sorted((r[1], r[4] if len(r) > 4 else "")
                         for r in records if r[0] == "start")
        want = sorted(
            [(os.path.join(bundle, "bin", n), describe) for n in nodes]
            + [(os.path.join(bundle, "studio", "studio_bridge"), describe),
               (os.path.join(bundle, "launcher"), "--help")])
        self.assertEqual(started, want, out)
        hung_pids = []
        child_pids = [int(r[2]) for r in records if r[0] == "child"]
        for i, r in enumerate(records):
            if r[0] != "start":
                continue
            self.assertEqual(r[3], selected, records)
            if os.path.basename(r[1]) == "hangs":
                hung_pids.append(int(r[2]))
                self.assertNotEqual(records[i + 1:i + 2], [["end", r[1]]])
                continue
            self.assertEqual(records[i + 1][:2], ["end", r[1]], records)
        self.assertEqual(len(hung_pids), "hangs" in nodes, records)
        self.assertEqual(len(child_pids), "hangs" in nodes, records)
        for pid in hung_pids:
            assert_process_dead(self, pid, "hung member alive")
        for pid in child_pids:
            self.assertNotIn(pid, hung_pids, records)
            assert_process_dead(self, pid, "hung member's child alive")
        for name in ("fails", "hangs"):
            self.assertEqual(name in proc.stderr, name in nodes, out)

    # REQ-OPS-47
    def test_install_runs_each_member_once_in_turn_before_selecting(self):
        nodes = ("alpha", "fails", "omega")
        proc = self.install("bundle", nodes)
        bundle = os.path.realpath(os.path.join(self.prefix, "current"))
        self.assert_warmed_in_turn(bundle, nodes, "-", proc)
        self.assert_checked_after_warm_up(bundle)

    # REQ-OPS-47
    def test_no_warm_up_runs_nothing(self):
        self.install("bundle", ("alpha",), "--no-warm-up")
        self.assertEqual(self.records(), [])
        self.assert_checked_after_warm_up(
            os.path.realpath(os.path.join(self.prefix, "current")))

    # REQ-OPS-47
    def test_rollback_no_warm_up_runs_nothing(self):
        self.install("old", ("alpha",), "--no-warm-up")
        old = os.readlink(os.path.join(self.prefix, "current"))
        self.install("new", ("alpha",), "--no-warm-up")
        os.remove(self.log)
        self.deploy("rollback", "--no-warm-up")
        self.assertEqual(os.readlink(os.path.join(self.prefix, "current")), old)
        self.assertEqual(self.records(), [])
        self.assertEqual([r[0] for r in self.records(check=True)], ["start", "end"])

    # REQ-OPS-47
    def test_rollback_warms_the_previous_bundle_before_selecting_it(self):
        nodes = ("alpha", "fails")
        self.install("old", nodes, "--no-warm-up")
        old = os.readlink(os.path.join(self.prefix, "current"))
        self.install("new", nodes, "--no-warm-up")
        new = os.readlink(os.path.join(self.prefix, "current"))
        proc = self.deploy("rollback")
        self.assertEqual(os.readlink(os.path.join(self.prefix, "current")), old)
        self.assert_warmed_in_turn(os.path.realpath(old), nodes, new, proc)

    # REQ-OPS-47: summary counts only members that finished.
    def test_summary_counts_only_members_that_finished(self):
        proc = self.install("bundle", ("alpha", "dies", "fails"))
        summary = [line for line in proc.stdout.splitlines()
                   if line.startswith("deploy: warmed ")]
        self.assertEqual(len(summary), 1, proc.stdout + proc.stderr)
        counted, _, missed = summary[0].partition("; not warmed: ")
        self.assertIn(" 3 of 5 members ", counted, summary)
        self.assertEqual(re.findall(r"(\w+) \(", missed), ["dies", "fails"], summary)

    # REQ-OPS-47
    @unittest.skipUnless(sys.platform == "darwin",
                         "only macOS charges a native library's first load")
    def test_install_loads_each_native_library_once_before_selecting(self):
        src = os.path.join(self.tmp, "bundle")
        so_rel, dylib_rel = native_bundle(src)
        proc = self.deploy("install", src)
        bundle = os.path.realpath(os.path.join(self.prefix, "current"))
        marks = [(os.path.realpath(r[1]), r[2])
                 for r in self.records() if r[0] == "native"]
        self.assertEqual(marks, [(os.path.join(bundle, so_rel), "-"),
                                 (os.path.join(bundle, dylib_rel), "-")],
                         proc.stdout + proc.stderr)
        self.assertIn(" and 3 native libraries in ", proc.stdout)

    # REQ-OPS-47
    @unittest.skipUnless(sys.platform == "darwin",
                         "only macOS charges a native library's first load")
    def test_summary_counts_only_native_libraries_loaded(self):
        src = os.path.join(self.tmp, "bundle")
        native_bundle(src)
        self.env["STUB_NATIVE_KILL"] = "1"
        proc = self.deploy("install", src)
        summary = [line for line in proc.stdout.splitlines()
                   if line.startswith("deploy: warmed ")]
        self.assertEqual(len(summary), 1, proc.stdout + proc.stderr)
        counted, _, missed = summary[0].partition("; not warmed: ")
        self.assertIn(" 3 members and 1 of 3 native libraries ", counted, summary)
        self.assertTrue(missed.startswith("native libraries ("), summary)

    # REQ-OPS-47
    def test_a_hung_member_is_killed_at_its_bound(self):
        nodes = ("alpha", "hangs", "omega")
        self.install("old", nodes, "--no-warm-up")
        old = os.path.realpath(os.path.join(self.prefix, "current"))
        prewarm = dict(self.env, STUB_PREWARM="1",
                       STUB_LOG=os.path.join(self.tmp, "prewarm.log"))
        for rel in [f"bin/{n}" for n in nodes] + ["studio/studio_bridge", "launcher"]:
            subprocess.run([os.path.join(old, rel)], env=prewarm, check=True,
                           timeout=SHORT_DEPLOY_TIMEOUT_S)
        self.install("new", nodes, "--no-warm-up")
        new = os.readlink(os.path.join(self.prefix, "current"))
        self.env["TALOS_DEPLOY_WARM_UP_TIMEOUT_S"] = "3"
        proc = self.deploy("rollback")
        self.assert_warmed_in_turn(old, nodes, new, proc)

    def stop_install(self, nodes, fifo_var, number, *args):
        src = os.path.join(self.tmp, "bundle")
        stub_bundle(src, nodes)
        fifo = os.path.join(self.tmp, "running")
        os.mkfifo(fifo)
        reader = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)
        self.addCleanup(os.close, reader)
        deploy = subprocess.Popen(
            ["bash", deploy_script(), "install", src, "--prefix", self.prefix, *args],
            env=dict(self.env, **{fifo_var: fifo}), stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, text=True)
        self.addCleanup(deploy.kill)

        _text = lambda v: v.decode(errors="replace") if isinstance(v, bytes) else (v or "")

        def _kill_and_drain():
            deploy.kill()
            try:
                return deploy.communicate(timeout=5)
            except subprocess.TimeoutExpired as drain_exc:
                return _text(drain_exc.output), _text(drain_exc.stderr)

        ready, _, _ = select.select([reader], [], [], 25)
        if not ready:
            polled = deploy.poll()
            out, err = _kill_and_drain()
            self.fail(f"the stub never started within 25 s ({fifo_var}, "
                      f"poll={polled!r}); records={self.records()!r}\n{out}{err}")
        deploy.send_signal(number)
        try:
            out, err = deploy.communicate(timeout=20)
        except subprocess.TimeoutExpired as exc:
            polled = deploy.poll()
            tail_out, tail_err = _kill_and_drain()
            bundles_dir = os.path.join(self.prefix, "bundles")
            bundles = os.listdir(bundles_dir) if os.path.isdir(bundles_dir) else None
            self.fail(
                f"deploy did not exit within 20 s after signal {number} "
                f"(poll={polled!r}); bundles={bundles!r}; records={self.records()!r}\n"
                f"{_text(exc.output)}{tail_out}{_text(exc.stderr)}{tail_err}")
        assert_empty_install(self, self.prefix, out + err)
        self.assertEqual(deploy.returncode, 128 + number, out + err)

    def test_a_stopped_warm_up_kills_its_member_and_removes_the_copy(self):
        self.stop_install(("alpha", "hangs", "omega"), "STUB_FIFO", signal.SIGTERM)
        records = self.records()
        started = [os.path.basename(r[1]) for r in records if r[0] == "start"]
        self.assertEqual(started, ["studio_bridge", "alpha", "hangs"], records)
        hangs_start = [int(r[2]) for r in records
                       if r[0] == "start" and os.path.basename(r[1]) == "hangs"]
        hangs_child = [int(r[2]) for r in records
                       if r[0] == "child" and os.path.basename(r[1]) == "hangs"]
        self.assertEqual(len(hangs_start), 1, records)
        self.assertEqual(len(hangs_child), 1, records)
        self.assertNotEqual(hangs_start[0], hangs_child[0], records)
        assert_process_dead(self, hangs_start[0], "hung member alive")
        assert_process_dead(self, hangs_child[0], "hung member's child alive")

    def test_a_stopped_graph_check_stops_it_and_removes_the_copy(self):
        self.stop_install(("alpha",), "STUB_CHECK_FIFO", signal.SIGINT, "--no-warm-up")
        log = self.records(check=True)
        self.assertEqual([r[0] for r in log], ["start"], log)
        with self.assertRaises(ProcessLookupError, msg="graph check alive"):
            os.kill(int(log[0][2]), 0)

    # REQ-OPS-50: rollback selects `previous` only after its own launcher accepts it.
    def test_rollback_refuses_a_bundle_the_launcher_refuses(self):
        self.install("old", ("alpha",), "--no-warm-up")
        old = os.readlink(os.path.join(self.prefix, "current"))
        self.install("new", ("alpha",), "--no-warm-up")
        new = os.readlink(os.path.join(self.prefix, "current"))
        proc = self.deploy("rollback", "--no-warm-up", check_ok=False,
                           env=dict(self.env, STUB_CHECK_EXIT="4"))
        out = proc.stdout + proc.stderr
        self.assertNotEqual(proc.returncode, 0, out)
        self.assertIn("failed (exit 4)", out)
        self.assertEqual(os.readlink(os.path.join(self.prefix, "current")), new, out)
        self.assertEqual(os.readlink(os.path.join(self.prefix, "previous")), old, out)
        log = self.records(check=True)
        self.assertEqual(log[-2][:2],
                         ["start", os.path.join(os.path.realpath(old), "run.sh")], log)


if __name__ == "__main__":
    unittest.main()
