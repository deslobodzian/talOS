"""sim.sh's stop on the real clock: the grace it gives the launcher after
SIGTERM, that a second stop signal during its cleanup still leaves it
waiting for the launcher, and how promptly it leaves when the WPILib
simulation exits early.

Each runs sim.sh in sim_sh_test_support's scratch workspace, on stub
processes that take real time (the integration lane, docs/TESTING.md §9).
"""

import os
import shlex
import signal
import subprocess
import sys
import time
import unittest

from tools.sim_sh_test_support import CONFIG, SimShTestCase, put


# The shell sim.sh's stop is tested under. macOS's own bash is 3.2, which is
# what `#!/usr/bin/env bash` finds on a Mac with no other bash installed and
# what Bazel's strict action environment runs; it handles a trapped signal
# differently from bash 5 (the case below), so that case names it rather
# than taking whichever bash is first on PATH.
STOP_BASH = "/bin/bash" if sys.platform == "darwin" else "bash"


def signal_at_output(proc, marker, signum):
    """Sends `signum` to `proc` the moment `marker` appears on its stdout.

    Returns (the output read so far, whether the marker appeared before
    stdout ended). It spins on a non-blocking read rather than sleeping in
    one, so the signal follows the write of `marker` by microseconds: it
    arrives while the script is between that write and its next command.
    """
    fd = proc.stdout.fileno()
    os.set_blocking(fd, False)
    seen = b""
    try:
        while marker not in seen:
            try:
                chunk = os.read(fd, 4096)
            except BlockingIOError:
                continue
            if not chunk:
                return seen.decode(errors="replace"), False
            seen += chunk
        # Not Popen.send_signal: it polls the child first, a system call
        # the script would run on through.
        os.kill(proc.pid, signum)
    finally:
        os.set_blocking(fd, True)
    return seen.decode(errors="replace"), True


class SimShStopTest(SimShTestCase):
    # REQ-DEV-05, REQ-OPS-03, REQ-OPS-06, REQ-OPS-08
    def test_sigterm_allows_launcher_its_full_stop_time(self):
        # The launcher's orderly stop gives hardware_node kBridgeStopTimeout
        # (0.5 s) and then the other members kStopTimeout (2 s) before it
        # kills them and writes manifest.json (talOS/launcher/launcher.h), so
        # sim.sh must wait at least 2.5 s after its SIGTERM before SIGKILL.
        # The stub stops in that bound less one 0.1 s sim.sh poll: a grace
        # shorter than the launcher's bound kills it first, while sim.sh's
        # 5 s grace leaves it 2.6 s.
        #
        # The SIGTERM is sent the moment sim.sh prints its last line, so it
        # arrives just before sim.sh starts waiting on the launcher. bash 3.2
        # runs the trap of a signal that arrives there only when that wait
        # returns: a sim.sh that blocks in one `wait` on the launcher never
        # signals it, and exits when the launcher does (the stub's 30 s).
        stop_s = 0.5 + 2.0 - 0.1
        self._setup_fast_stubs()
        clean_marker = os.path.join(self.tmp, "launcher_clean_shutdown")
        put(os.path.join(self.root, "bazel-bin", "talOS", "launcher",
                         "launcher"),
            "#!/bin/sh\n"
            'out_dir=""\n'
            'session_id=""\n'
            'while [ $# -gt 0 ]; do\n'
            '  case "$1" in\n'
            '    --output-dir) out_dir="$2"; shift ;;\n'
            '    --session-id) session_id="$2"; shift ;;\n'
            '  esac\n'
            '  shift\n'
            'done\n'
            'mkdir -p "$out_dir/$session_id"\n'
            'printf "{}\\n" > "$out_dir/$session_id/graph.json"\n'
            'sp=""\n'
            f'trap \'[ -n "$sp" ] && kill "$sp" 2>/dev/null; '
            f'sleep {stop_s}; echo clean > {shlex.quote(clean_marker)}; '
            "exit 0' TERM\n"
            'sleep 30 &\n'
            'sp=$!\n'
            'wait "$sp"\n',
            0o755)
        log_root = os.path.join(self.tmp, "sim_logs_graceful")
        env = dict(self.env, PWD=self.root, TALOS_SIM_LOG_DIR=log_root)
        proc = subprocess.Popen(
            [STOP_BASH, self.sim, "--config", CONFIG, "--sim-gateway",
             "--no-studio"],
            cwd=self.root, env=env, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True)
        try:
            seen, running = signal_at_output(
                proc, b"running. Ctrl-C stops everything.", signal.SIGTERM)
            if not running:
                self.fail(f"sim.sh exited before running: {seen}")
            rest, _ = proc.communicate(timeout=10)
            out = seen + (rest or "")
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.communicate()
            self.fail("sim.sh did not exit after SIGTERM")
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
        self.assertEqual(proc.returncode, 143, out)
        self.assertTrue(
            os.path.exists(clean_marker),
            f"launcher was SIGKILLed before completing a {stop_s} s "
            f"shutdown:\n{out}",
        )

    def _assert_second_signal_waits_for_launcher(self, first, second,
                                                 expected_rc):
        """`first` to sim.sh, then `second(pid)` once its cleanup has begun;
        sim.sh must still stop and wait for its launcher."""
        self._setup_fast_stubs()
        pid_file = os.path.join(self.tmp, "launcher_pid")
        release = os.path.join(self.tmp, "launcher_release")
        exited = os.path.join(self.tmp, "launcher_exited")
        # A launcher whose orderly stop lasts until the test releases it: it
        # is still ending when the second signal arrives. SIGINT reaches it
        # ignored (an asynchronous command of a non-interactive shell), so
        # only sim.sh's TERM stops it.
        put(os.path.join(self.root, "bazel-bin", "talOS", "launcher",
                         "launcher"),
            "#!/bin/sh\n"
            'out_dir=""\n'
            'session_id=""\n'
            'while [ $# -gt 0 ]; do\n'
            '  case "$1" in\n'
            '    --output-dir) out_dir="$2"; shift ;;\n'
            '    --session-id) session_id="$2"; shift ;;\n'
            '  esac\n'
            '  shift\n'
            'done\n'
            f'echo $$ > {shlex.quote(pid_file)}\n'
            'mkdir -p "$out_dir/$session_id"\n'
            'printf "{}\\n" > "$out_dir/$session_id/graph.json"\n'
            'sp=""\n'
            f'trap \'[ -n "$sp" ] && kill "$sp" 2>/dev/null; '
            f'while [ ! -f {shlex.quote(release)} ]; do sleep 0.01; done; '
            f'echo done > {shlex.quote(exited)}; exit 0\' TERM\n'
            'sleep 30 &\n'
            'sp=$!\n'
            'wait "$sp"\n',
            0o755)
        log_root = os.path.join(self.tmp, f"sim_logs_twice_{first.name}")
        env = dict(self.env, PWD=self.root, TALOS_SIM_LOG_DIR=log_root)
        # Its own process group, as GNU timeout (without --foreground) puts
        # it in: the group signal below reaches sim.sh and its launcher.
        proc = subprocess.Popen(
            [STOP_BASH, self.sim, "--config", CONFIG, "--sim-gateway",
             "--no-studio"],
            cwd=self.root, env=env, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, start_new_session=True)
        self.addCleanup(put, release, "")
        seen = []
        try:
            for line in proc.stdout:
                seen.append(line)
                if "running. Ctrl-C stops everything." in line:
                    break
            else:
                self.fail(f"sim.sh exited before running: {''.join(seen)}")
            proc.send_signal(first)
            for line in proc.stdout:
                seen.append(line)
                if "sim.sh: shutting down" in line:
                    break
            else:
                self.fail(f"sim.sh printed no cleanup line: {''.join(seen)}")
            # sim.sh is in its cleanup and its launcher is still ending.
            second(proc.pid)
            put(release, "")
            rest, _ = proc.communicate(timeout=10)
            out = "".join(seen) + (rest or "")
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.communicate()
            self.fail("sim.sh did not exit after its launcher did")
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
        self.assertEqual(proc.returncode, expected_rc, out)
        self.assertIn("sim.sh: session logs in", out)
        self.assertTrue(os.path.exists(exited), out)
        with open(pid_file, encoding="utf-8") as f:
            launcher = int(f.read())
        # Reaped by sim.sh before it returned, not left running or orphaned.
        with self.assertRaises(ProcessLookupError):
            os.kill(launcher, 0)

    # REQ-DEV-05: GNU timeout -s INT (without --foreground) signals sim.sh,
    # then its whole process group; the second SIGINT lands in cleanup.
    def test_group_sigint_during_cleanup_still_waits_for_launcher(self):
        self._assert_second_signal_waits_for_launcher(
            signal.SIGINT, lambda pid: os.killpg(pid, signal.SIGINT), 130)

    # REQ-DEV-05: a second SIGTERM (or Ctrl-C) while sim.sh is stopping.
    def test_second_sigterm_during_cleanup_still_waits_for_launcher(self):
        self._assert_second_signal_waits_for_launcher(
            signal.SIGTERM, lambda pid: os.kill(pid, signal.SIGTERM), 143)

    # REQ-DEV-05, REQ-DEV-06
    def test_wpilib_early_exit_without_failure_marker_exits_promptly(self):
        self._setup_fast_stubs(effective={"robot": {}, "studio": {}})
        put(os.path.join(self.root, "bazel-bin", "talOS", "launcher",
                         "launcher"),
            '#!/bin/sh\n[ "$1" = "--check-session-lock" ] && exit 0\nexit 0\n',
            0o755)
        # Prompt is counted from gradlew's exit, which the stub marks: sim.sh
        # must leave within 5 s of it instead of waiting out the 120 s it
        # gives the simulation to start. What sim.sh does before it starts
        # gradlew is not this case's: on macOS the first run of each script
        # a test has just written is scanned, one scan at a time across the
        # host, so with other tests' stubs queued those runs alone took
        # more than 5 s.
        exited = os.path.join(self.tmp, "gradlew_exited")
        put(os.path.join(self.root, "controller_processor", "rio", "gradlew"),
            '#!/bin/sh\necho "JAVA_HOME is not set" >&2\n'
            f'touch {shlex.quote(exited)}\nexit 1\n',
            0o755)
        log_root = os.path.join(self.tmp, "sim_logs_rio_early")
        env = dict(self.env, PWD=self.root, TALOS_SIM_LOG_DIR=log_root)
        proc = subprocess.run(
            ["bash", self.sim, "--config", CONFIG, "--headless", "--no-studio"],
            cwd=self.root, env=env, capture_output=True, text=True,
            timeout=45)  # bounds a hang only
        left = time.time()
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
        self.assertLess(left - os.path.getmtime(exited), 5,
                        proc.stdout + proc.stderr)
        self.assertIn("JAVA_HOME is not set", proc.stderr)
        self.assertIn("exited before starting", proc.stderr)


if __name__ == "__main__":
    unittest.main()
