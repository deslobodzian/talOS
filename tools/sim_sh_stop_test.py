"""sim.sh's stop on the real clock: the grace it gives the launcher after
SIGTERM, that a second stop signal during its teardown still leaves it
waiting for the launcher, that a stop reaching a child it has just forked
still stops it, that stops during the build, graph wait, Studio wait and
before the main loop end it promptly, how promptly it leaves when the WPILib
simulation exits early, and that SIGTERM to this test kills the sim.sh groups
it started.

Each runs sim.sh in sim_sh_test_support's scratch workspace, on stub
processes that take real time (the integration lane, docs/TESTING.md §9).
"""

import atexit
import contextlib
import faulthandler
import os
import select
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import time
import unittest

from tools.sim_sh_test_support import CONFIG, SimShTestCase, put

# Every sim.sh process group started by _start and not yet torn down by
# kill_group. Each runs in its own session (start_new_session=True), so a
# SIGTERM from Bazel's test timeout does not reach them unless this process
# kills their process groups before dying.
_ACTIVE_PROCS = set()


def _kill_active_groups():
    for proc in list(_ACTIVE_PROCS):
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except OSError:
            pass
        _ACTIVE_PROCS.discard(proc)


def _on_sigterm(signum, frame):
    _kill_active_groups()
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    os.kill(os.getpid(), signal.SIGTERM)


# Register _on_sigterm before faulthandler so a Bazel timeout prints the stack
# trace first (faulthandler chains to the prior handler), then kills every
# sim.sh group we started, then exits with SIGTERM.
signal.signal(signal.SIGTERM, _on_sigterm)
faulthandler.register(signal.SIGTERM, chain=True)
atexit.register(_kill_active_groups)


# The shell sim.sh's stop is tested under. macOS's own bash is 3.2, which is
# what `#!/usr/bin/env bash` finds on a Mac with no other bash installed and
# what Bazel's strict action environment runs; it handles a trapped signal
# differently from bash 5 (the case below), so that case names it rather
# than taking whichever bash is first on PATH.
STOP_BASH = "/bin/bash" if sys.platform == "darwin" else "bash"


class _Deadline(Exception):
    pass


def _raise_deadline(signum, frame):
    raise _Deadline()


def _proc_text(pid, name):
    """/proc/<pid>/<name> on one line, or "" where there is none (not
    Linux, the process gone, or the file not readable)."""
    try:
        with open(f"/proc/{pid}/{name}", encoding="utf-8",
                  errors="replace") as f:
            return " ".join(f.read().split())
    except OSError:
        return ""


def group_listing(pgid):
    """The live processes of process group `pgid`, one `ps` row each, with
    where each is blocked on Linux (its wchan and its system call)."""
    try:
        ps = subprocess.run(
            ["ps", "-A", "-o", "pid,ppid,pgid,stat,args"],
            capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired) as e:
        return f"(ps failed: {e})"
    rows = ps.stdout.splitlines()
    alive = []
    for r in rows[1:]:
        fields = r.split()
        if len(fields) > 2 and fields[2] == str(pgid):
            where = [f"{name}={text}" for name in ("wchan", "syscall")
                     if (text := _proc_text(fields[0], name))]
            alive.append(r + ("  [" + " ".join(where) + "]" if where else ""))
    return "\n".join(rows[:1] + alive)


_SIGTERM_BIT = 1 << (signal.SIGTERM - 1)


def _status_mask(pid, key):
    """The signal mask `key` (SigBlk, SigPnd, ShdPnd) of /proc/<pid>/status,
    or None once the process is gone."""
    try:
        with open(f"/proc/{pid}/status", encoding="utf-8") as f:
            for line in f:
                if line.startswith(key + ":"):
                    return int(line.split()[1], 16)
    except OSError:
        pass
    return None


def _state(pid):
    """The one-letter state of /proc/<pid>/stat, or None once it is gone."""
    stat = _proc_text(pid, "stat")
    return stat.rsplit(")", 1)[1].split()[0] if stat else None


def _children(pid):
    """The pids of `pid`'s children, oldest first."""
    return [int(c) for c in _proc_text(f"{pid}/task/{pid}", "children").split()]


def kill_group(proc):
    """SIGKILLs `proc`'s process group (it leads its own session) and reaps
    `proc`."""
    try:
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    _ACTIVE_PROCS.discard(proc)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        pass
    for pipe in (proc.stdout, proc.stderr):
        if pipe is not None:
            pipe.close()


@contextlib.contextmanager
def _deadline(seconds):
    """Raises _Deadline in the body once `seconds` pass: an interval timer,
    not a polled clock."""
    previous = signal.signal(signal.SIGALRM, _raise_deadline)
    signal.setitimer(signal.ITIMER_REAL, seconds)
    try:
        yield
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous)


class SimShStopTest(SimShTestCase):
    def _start(self, args, env, stderr=subprocess.STDOUT, cpu=None):
        """sim.sh in its own session, as GNU timeout (without --foreground)
        puts it in its own process group: a group signal reaches sim.sh and
        what it started, and a hung case kills them all. Restores SIGINT to
        SIG_DFL (Bazel's test wrapper starts tests asynchronously with SIGINT
        ignored, which would otherwise leak to foreground children like
        `bazel build`). With `cpu`, sim.sh and what it starts run only on
        that CPU."""
        def preexec():
            signal.signal(signal.SIGINT, signal.SIG_DFL)
            if cpu is not None:
                os.sched_setaffinity(0, {cpu})
        proc = subprocess.Popen(
            args, cwd=self.root, env=env, stdout=subprocess.PIPE,
            stderr=stderr, text=True, start_new_session=True,
            preexec_fn=preexec)
        _ACTIVE_PROCS.add(proc)
        self.addCleanup(kill_group, proc)
        return proc

    def _read_until(self, proc, marker, deadline_s, signum=None, before="",
                    group=False):
        """Reads `proc`'s stdout until `marker` appears and returns what it
        read; fails, with the output (after `before`, what was read earlier)
        and what was still running, if stdout ends first or `deadline_s`
        passes.

        With `signum`, sends it to `proc` (or its process group when `group`
        is true, matching Ctrl-C) the moment `marker` appears: the read wakes
        as soon as the marker is written, so the signal follows it by
        microseconds and arrives while the script is between that write and
        its next command. The deadline is an interval timer, not a polled
        clock.
        """
        fd = proc.stdout.fileno()
        seen = b""
        why = f"{deadline_s} s passed"
        previous = signal.signal(signal.SIGALRM, _raise_deadline)
        signal.setitimer(signal.ITIMER_REAL, deadline_s)
        try:
            while marker not in seen:
                select.select([fd], [], [], None)
                chunk = os.read(fd, 4096)
                if not chunk:
                    why = "sim.sh's output ended"
                    break
                seen += chunk
            if marker in seen and signum is not None:
                # Before the timer is cleared, so nothing lies between the
                # read and the signal. Not Popen.send_signal: it polls the
                # child first, a system call the script would run on through.
                if group:
                    os.killpg(proc.pid, signum)
                else:
                    os.kill(proc.pid, signum)
                signum = None
        except _Deadline:
            pass
        finally:
            signal.setitimer(signal.ITIMER_REAL, 0)
            signal.signal(signal.SIGALRM, previous)
        if marker in seen and signum is not None:
            # The deadline fell between the read and the signal above.
            if group:
                os.killpg(proc.pid, signum)
            else:
                os.kill(proc.pid, signum)
        text = seen.decode(errors="replace")
        if marker not in seen:
            self.fail(f"{why} before {marker.decode()!r}:\n{before}{text}\n"
                      f"still running:\n{group_listing(proc.pid)}")
        return text

    def _finish(self, proc, timeout_s, why, seen=""):
        """The rest of `proc`'s output once it exits within `timeout_s`;
        otherwise fails with `why`, the output and what was still running,
        after killing the group."""
        try:
            return proc.communicate(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            listing = group_listing(proc.pid)
            kill_group(proc)
            try:
                out, err = proc.communicate(timeout=5)
            except subprocess.TimeoutExpired as e:
                out, err = e.output, e.stderr
            if isinstance(out, bytes):
                out = out.decode(errors="replace")
            if isinstance(err, bytes):
                err = err.decode(errors="replace")
            self.fail(f"{why}:\n{seen}{out or ''}{err or ''}\n"
                      f"still running:\n{listing}")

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
        proc = self._start(
            [STOP_BASH, self.sim, "--config", CONFIG, "--sim-gateway",
             "--no-studio"], env)
        seen = self._read_until(
            proc, b"running. Ctrl-C stops everything.", 10, signal.SIGTERM)
        rest, _ = self._finish(proc, 10, "sim.sh did not exit after SIGTERM",
                               seen)
        out = seen + (rest or "")
        self.assertEqual(proc.returncode, 143, out)
        self.assertTrue(
            os.path.exists(clean_marker),
            f"launcher was SIGKILLed before completing a {stop_s} s "
            f"shutdown:\n{out}",
        )

    def _assert_second_signal_waits_for_launcher(self, first, second,
                                                 expected_rc):
        """`first` to sim.sh, then `second(pid)` once its teardown has begun;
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
        # Its own process group (_start): the group signal below reaches
        # sim.sh and its launcher.
        proc = self._start(
            [STOP_BASH, self.sim, "--config", CONFIG, "--sim-gateway",
             "--no-studio"], env)
        self.addCleanup(put, release, "")
        seen = self._read_until(
            proc, b"running. Ctrl-C stops everything.", 10, first)
        seen += self._read_until(proc, b"sim.sh: shutting down", 10,
                                 before=seen)
        # sim.sh is in its teardown and its launcher is still ending.
        second(proc.pid)
        put(release, "")
        rest, _ = self._finish(
            proc, 10, "sim.sh did not exit after its launcher did", seen)
        out = seen + (rest or "")
        self.assertEqual(proc.returncode, expected_rc, out)
        self.assertIn("sim.sh: session logs in", out)
        self.assertTrue(os.path.exists(exited), out)
        with open(pid_file, encoding="utf-8") as f:
            launcher = int(f.read())
        # Reaped by sim.sh before it returned, not left running or orphaned.
        with self.assertRaises(ProcessLookupError):
            os.kill(launcher, 0)

    # REQ-DEV-05: GNU timeout -s INT (without --foreground) signals sim.sh,
    # then its whole process group; the second SIGINT lands in teardown.
    def test_group_sigint_during_cleanup_still_waits_for_launcher(self):
        self._assert_second_signal_waits_for_launcher(
            signal.SIGINT, lambda pid: os.killpg(pid, signal.SIGINT), 130)

    # REQ-DEV-05: a second SIGTERM (or Ctrl-C) while sim.sh is stopping.
    def test_second_sigterm_during_cleanup_still_waits_for_launcher(self):
        self._assert_second_signal_waits_for_launcher(
            signal.SIGTERM, lambda pid: os.kill(pid, signal.SIGTERM), 143)

    # REQ-DEV-05
    @unittest.skipUnless(
        sys.platform.startswith("linux"),
        "holds a child mid-fork by its /proc signal masks, which only Linux "
        "has")
    def test_stop_reaching_a_child_still_forking_stops_sim_sh(self):
        # Scenario: sim.sh's main loop has forked `sleep 0.5 &` and the copy
        # has not yet reset the signal handlers it copied from sim.sh when a
        # stop (SIGINT here) reaches sim.sh, whose teardown then sends the
        # copy SIGTERM. On bash 5.2 to 5.3.11, a copy whose TERM handler
        # was recorded after the EXIT trap ran that trap, a second teardown
        # (bash's deferred job wait defeated its BASHPID guard), and on bash
        # 5.3.0 to 5.3.9 then spun in a bare `wait`, leaving sim.sh blocked
        # in `wait` on it with INT and TERM ignored. The copy must instead
        # die of the SIGTERM, and sim.sh exit 130 after one teardown with
        # its launcher ended. Against the sim.sh whose EXIT trap was set
        # first, this case passes on bash 5.3.12 and later and failed on
        # GitHub's bash 5.3.9 (CI run 47105078830: "wait_for: No record of
        # process N", sim.sh in do_wait, its copy running).
        #
        # The copy is held stopped while it still blocks SIGTERM (inside
        # bash's make_child, before restore_sigmask) until that SIGTERM is
        # pending in it, so the signal lands in the window every run. sim.sh
        # runs on one CPU and this test polls from another, which is what
        # lets the poll stop a copy that early: a host with one CPU, or
        # without /proc's children lists, cannot set the case up, and skips
        # it. A fork first seen after its exec is not counted; one held past
        # the window is let go and the next tried. The setup is bounded by a
        # 15 s deadline and at most 20 held-and-rejected forks, which keeps
        # even a case that fails to set up inside the target's 60 s beside
        # the others, while a copy was held within two forks in each of 20
        # parallel runs on an 8-CPU host. A capable host that cannot set it
        # up in that bound fails the case. The forks only set up the
        # precondition; once a copy is held, its stop is asserted once.
        cpus = sorted(os.sched_getaffinity(0))
        if len(cpus) < 2:
            self.skipTest(f"needs two CPUs to poll sim.sh's forks from "
                          f"another; this test may run on {len(cpus)}")
        me = os.getpid()
        try:
            with open(f"/proc/{me}/task/{me}/children", encoding="utf-8"):
                pass
        except OSError as e:
            self.skipTest(f"finds sim.sh's forks in /proc/<pid>/task/<pid>/"
                          f"children, which this host does not offer: {e}")
        forks = 20
        self.addCleanup(os.sched_setaffinity, 0, set(cpus))
        os.sched_setaffinity(0, {cpus[0]})
        self._setup_fast_stubs()
        pid_file = os.path.join(self.tmp, "launcher_pid")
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
            'trap \'[ -n "$sp" ] && kill "$sp" 2>/dev/null; exit 0\' TERM\n'
            'sleep 30 &\n'
            'sp=$!\n'
            'wait "$sp"\n',
            0o755)
        log_root = os.path.join(self.tmp, "sim_logs_forking")
        env = dict(self.env, PWD=self.root, TALOS_SIM_LOG_DIR=log_root)
        proc = self._start(
            [STOP_BASH, self.sim, "--config", CONFIG, "--sim-gateway",
             "--no-studio"], env, cpu=cpus[-1])
        seen = self._read_until(
            proc, b"running. Ctrl-C stops everything.", 10)
        known = set(_children(proc.pid))
        held = None
        tried = 0
        try:
            with _deadline(15):
                while held is None and tried < forks:
                    for child in _children(proc.pid):
                        if child in known:
                            continue
                        known.add(child)
                        if _proc_text(child, "comm") != "bash":
                            continue
                        tried += 1
                        os.kill(child, signal.SIGSTOP)
                        while _state(child) not in ("T", None):
                            os.sched_yield()
                        blocked = _status_mask(child, "SigBlk")
                        if blocked is not None and blocked & _SIGTERM_BIT:
                            held = child
                            break
                        os.kill(child, signal.SIGCONT)
                    if proc.poll() is not None:
                        break
        except _Deadline:
            pass
        if held is None:
            self.fail(f"no fork of sim.sh's main loop was held with SIGTERM "
                      f"still blocked: {tried} held and let go, of at most {forks}:\n{seen}\n"
                      f"still running:\n{group_listing(proc.pid)}")
        try:
            with _deadline(10):
                # sim.sh waits on the held copy; then the stop.
                while _state(proc.pid) != "S":
                    os.sched_yield()
                os.kill(proc.pid, signal.SIGINT)
                while not (((_status_mask(held, "SigPnd") or 0)
                            | (_status_mask(held, "ShdPnd") or 0))
                           & _SIGTERM_BIT):
                    os.sched_yield()
        except _Deadline:
            self.fail(f"sim.sh never sent its held child {held} SIGTERM:\n"
                      f"{seen}\nstill running:\n{group_listing(proc.pid)}")
        finally:
            os.kill(held, signal.SIGCONT)
        rest, _ = self._finish(
            proc, 10, "sim.sh did not exit after SIGINT", seen)
        out = seen + (rest or "")
        self.assertEqual(proc.returncode, 130, out)
        self.assertEqual(out.count("sim.sh: shutting down"), 1, out)
        self.assertIn("sim.sh: session logs in", out)
        self.assertNotIn("wait_for:", out)
        with open(pid_file, encoding="utf-8") as f:
            launcher = int(f.read())
        with self.assertRaises(ProcessLookupError):
            os.kill(launcher, 0)

    # REQ-DEV-05
    def test_stop_during_graph_wait_exits_promptly(self):
        # A stop while sim.sh waits for its launcher's graph.json must end
        # sim.sh at its next 0.5 s wait, not after the 30 s it gives the
        # launcher to write it. The stub launcher never writes it; the
        # SIGINT goes once the launcher has started (its pid file), so it
        # lands in that wait rather than before the launcher starts. 10 s
        # bounds a hang only, a third of the 30 s the wait would take.
        bin_dir = self._setup_fast_stubs()
        ps_called = os.path.join(self.tmp, "ps_called")
        if sys.platform.startswith("linux"):
            real_ps = shutil.which("ps")
            self.assertIsNotNone(real_ps)
            # On Linux, is_alive must read /proc/<pid>/stat in-process rather
            # than spawning $(ps ...), which lets Bash 5.2 WCE discard a
            # single-PID SIGINT when ps exits 0 without seeing the signal.
            put(os.path.join(bin_dir, "ps"),
                "#!/bin/sh\n"
                f': > {shlex.quote(ps_called)}\n'
                f'exec {shlex.quote(real_ps)} "$@"\n',
                0o755)
        pid_file = os.path.join(self.tmp, "launcher_pid")
        put(os.path.join(self.root, "bazel-bin", "talOS", "launcher",
                         "launcher"),
            "#!/bin/sh\n"
            f'echo $$ > {shlex.quote(pid_file)}.tmp\n'
            f'mv {shlex.quote(pid_file)}.tmp {shlex.quote(pid_file)}\n'
            "exec sleep 30\n",
            0o755)
        log_root = os.path.join(self.tmp, "sim_logs_graph_wait")
        env = dict(self.env, PWD=self.root, TALOS_SIM_LOG_DIR=log_root)
        proc = self._start(
            [STOP_BASH, self.sim, "--config", CONFIG, "--sim-gateway",
             "--no-studio"], env)
        seen = self._read_until(proc, b"starting node graph", 10)
        try:
            with _deadline(10):
                while not os.path.exists(pid_file):
                    os.sched_yield()
        except _Deadline:
            self.fail(f"the stub launcher never started:\n{seen}\n"
                      f"still running:\n{group_listing(proc.pid)}")
        if sys.platform.startswith("linux"):
            # No synchronous child runs in the Linux graph wait, so even a
            # single-PID SIGINT must always be delivered to sim.sh's trap.
            os.kill(proc.pid, signal.SIGINT)
        else:
            # macOS has no /proc so is_alive falls back to ps; use Ctrl-C
            # group SIGINT so ps sees the signal too (the async stub launcher
            # ignores SIGINT).
            os.killpg(proc.pid, signal.SIGINT)
        rest, _ = self._finish(
            proc, 10, "sim.sh did not exit after SIGINT in its graph wait",
            seen)
        out = seen + (rest or "")
        self.assertEqual(proc.returncode, 130, out)
        self.assertEqual(out.count("sim.sh: shutting down"), 1, out)
        self.assertIn("sim.sh: session logs in", out)
        if sys.platform.startswith("linux"):
            self.assertFalse(
                os.path.exists(ps_called),
                "sim.sh invoked ps on Linux instead of reading /proc/<pid>/stat",
            )
        with open(pid_file, encoding="utf-8") as f:
            launcher = int(f.read())
        with self.assertRaises(ProcessLookupError):
            os.kill(launcher, 0)

    # REQ-DEV-05
    def test_stop_during_bazel_build_exits_promptly(self):
        # A stop (group SIGINT, as Ctrl-C sends) while `bazel build` is
        # running must end sim.sh promptly via the post-build stop point with
        # exit 130 and one teardown, without reporting a build failure or
        # starting the launcher.
        bin_dir = self._setup_fast_stubs()
        bazel_pid_file = os.path.join(self.tmp, "bazel_build_pid")
        launcher_started = os.path.join(self.tmp, "launcher_started")
        put(os.path.join(bin_dir, "bazel"),
            "#!/bin/sh\n"
            '[ "$1" = run ] && exit 0\n'
            'if [ "$1" = build ]; then\n'
            '  sp=""\n'
            '  trap \'[ -n "$sp" ] && kill "$sp" 2>/dev/null; exit 130\' INT\n'
            '  sleep 30 &\n'
            '  sp=$!\n'
            f'  echo $$ > {shlex.quote(bazel_pid_file)}.tmp\n'
            f'  mv {shlex.quote(bazel_pid_file)}.tmp '
            f'{shlex.quote(bazel_pid_file)}\n'
            '  wait "$sp"\n'
            "  exit 0\n"
            "fi\n"
            'echo "bazel stub: $*" >&2; exit 97\n',
            0o755)
        put(os.path.join(self.root, "bazel-bin", "talOS", "launcher",
                         "launcher"),
            f'#!/bin/sh\necho started > {shlex.quote(launcher_started)}\n'
            "exit 0\n",
            0o755)
        log_root = os.path.join(self.tmp, "sim_logs_build_stop")
        env = dict(self.env, PWD=self.root, TALOS_SIM_LOG_DIR=log_root)
        proc = self._start(
            [STOP_BASH, self.sim, "--config", CONFIG, "--sim-gateway",
             "--no-studio"], env)
        seen = self._read_until(proc, b"building", 10)
        try:
            with _deadline(10):
                while not os.path.exists(bazel_pid_file):
                    if proc.poll() is not None:
                        rest = proc.stdout.read()
                        self.fail(
                            f"sim.sh exited {proc.returncode} before bazel "
                            f"build started:\n{seen}{rest}")
                    os.sched_yield()
        except _Deadline:
            self.fail(f"the stub bazel build never started:\n{seen}\n"
                      f"still running:\n{group_listing(proc.pid)}")
        with open(bazel_pid_file, encoding="utf-8") as f:
            bazel_pid = int(f.read().strip())
        os.killpg(proc.pid, signal.SIGINT)
        rest, _ = self._finish(
            proc, 10, "sim.sh did not exit after SIGINT during bazel build",
            seen)
        out = seen + (rest or "")
        self.assertEqual(proc.returncode, 130, out)
        self.assertEqual(out.count("sim.sh: shutting down"), 1, out)
        self.assertIn("sim.sh: session logs in", out)
        self.assertNotIn("build failed", out)
        self.assertNotIn("starting node graph", out)
        self.assertFalse(os.path.exists(launcher_started), out)
        with self.assertRaises(ProcessLookupError):
            os.kill(bazel_pid, 0)

    # REQ-DEV-05
    def test_stop_during_studio_wait_exits_promptly(self):
        # A stop while sim.sh polls Studio's HTTP port must end sim.sh
        # promptly with exit 130 and one teardown instead of waiting out the
        # 60 s Studio loop. Deleting both stop points in the Studio loop turns
        # this case red at the 10 s hang bound.
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.bind(("127.0.0.1", 0))
        unused_port = sock.getsockname()[1]
        sock.close()

        self._setup_fast_stubs()
        pid_file = os.path.join(self.tmp, "studio_wait_launcher_pid")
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
            'trap \'[ -n "$sp" ] && kill "$sp" 2>/dev/null; exit 0\' TERM\n'
            'sleep 30 &\n'
            'sp=$!\n'
            'wait "$sp"\n',
            0o755)
        log_root = os.path.join(self.tmp, "sim_logs_studio_wait_stop")
        env = dict(self.env, PWD=self.root, TALOS_SIM_LOG_DIR=log_root)
        proc = self._start(
            [STOP_BASH, self.sim, "--config", CONFIG, "--sim-gateway",
             "--no-open", "--http-port", str(unused_port)], env)
        # Use group SIGINT (as Ctrl-C sends) so any synchronous subshell in the
        # Studio wait loop (`(echo > /dev/tcp/...)`, or `ps` on macOS) receives
        # SIGINT too instead of triggering Bash WCE; the async stub launcher
        # ignores SIGINT.
        seen = self._read_until(
            proc, b"declared graph:", 10, signal.SIGINT, group=True)
        rest, _ = self._finish(
            proc, 10, "sim.sh did not exit after SIGINT in its Studio wait",
            seen)
        out = seen + (rest or "")
        self.assertEqual(proc.returncode, 130, out)
        self.assertEqual(out.count("sim.sh: shutting down"), 1, out)
        self.assertIn("sim.sh: session logs in", out)
        self.assertNotIn("Studio bridge not reachable", out)
        self.assertNotIn("running. Ctrl-C stops everything.", out)
        with open(pid_file, encoding="utf-8") as f:
            launcher = int(f.read())
        with self.assertRaises(ProcessLookupError):
            os.kill(launcher, 0)

    # REQ-DEV-05
    def test_stop_before_main_loop_exits_without_blocking_on_launcher(self):
        # Deliver SIGTERM while sim.sh is inside its foreground browser-open
        # command right before the main loop so $STOP is already set when
        # `while [ -z "$STOP" ]` is first tested. The loop skips its body and
        # lands directly on the post-loop `[ -z "$STOP" ] || exit`; deleting
        # that stop point sends sim.sh into `wait "$LAUNCHER_PID"` for 30 s
        # every time.
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.bind(("127.0.0.1", 0))
        sock.listen(4)
        self.addCleanup(sock.close)
        port = sock.getsockname()[1]

        bin_dir = self._setup_fast_stubs()
        opened = os.path.join(self.tmp, "browser_opened")
        release = os.path.join(self.tmp, "browser_release")
        self.addCleanup(put, release, "")
        opener_script = (
            "#!/bin/sh\n"
            f': > {shlex.quote(opened)}.tmp\n'
            f'mv {shlex.quote(opened)}.tmp {shlex.quote(opened)}\n'
            f'while [ ! -f {shlex.quote(release)} ]; do sleep 0.01; done\n'
            "exit 0\n"
        )
        for name in ("xdg-open", "open"):
            put(os.path.join(bin_dir, name), opener_script, 0o755)

        pid_file = os.path.join(self.tmp, "pre_loop_launcher_pid")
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
            'trap \'[ -n "$sp" ] && kill "$sp" 2>/dev/null; exit 0\' TERM\n'
            'sleep 30 &\n'
            'sp=$!\n'
            'wait "$sp"\n',
            0o755)
        log_root = os.path.join(self.tmp, "sim_logs_pre_loop_stop")
        env = dict(self.env, PWD=self.root, TALOS_SIM_LOG_DIR=log_root)
        proc = self._start(
            [STOP_BASH, self.sim, "--config", CONFIG, "--sim-gateway",
             "--http-port", str(port)], env)
        seen = self._read_until(
            proc, f"Studio on http://localhost:{port}".encode(), 10)
        try:
            with _deadline(10):
                while not os.path.exists(opened):
                    if proc.poll() is not None:
                        rest = proc.stdout.read()
                        self.fail(
                            f"sim.sh exited {proc.returncode} before browser "
                            f"open:\n{seen}{rest}")
                    os.sched_yield()
        except _Deadline:
            self.fail(f"stub browser opener never ran:\n{seen}\n"
                      f"still running:\n{group_listing(proc.pid)}")
        os.kill(proc.pid, signal.SIGTERM)
        put(release, "")
        rest, _ = self._finish(
            proc, 10,
            "sim.sh blocked on launcher instead of exiting after main loop",
            seen)
        out = seen + (rest or "")
        self.assertEqual(proc.returncode, 143, out)
        self.assertEqual(out.count("sim.sh: shutting down"), 1, out)
        self.assertIn("sim.sh: session logs in", out)
        with open(pid_file, encoding="utf-8") as f:
            launcher = int(f.read())
        with self.assertRaises(ProcessLookupError):
            os.kill(launcher, 0)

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
        proc = self._start(
            ["bash", self.sim, "--config", CONFIG, "--headless", "--no-studio"],
            env, stderr=subprocess.PIPE)
        # 20 s bounds a hang only: 4x the 5 s promptness/macOS-scan window and
        # 1/6 of sim.sh's 120 s WPILib wait, leaving the target under Bazel's
        # 60 s small-test limit even if this case and one signal case (10-15 s)
        # both hang in the same run.
        stdout, stderr = self._finish(proc, 20, "sim.sh did not exit")
        left = time.time()
        self.assertEqual(proc.returncode, 1, stdout + stderr)
        self.assertLess(left - os.path.getmtime(exited), 5, stdout + stderr)
        self.assertIn("JAVA_HOME is not set", stderr)
        self.assertIn("exited before starting", stderr)

    # REQ-DEV-05: when Bazel times out this target with SIGTERM, the test
    # process must kill every sim.sh process group it started rather than
    # leaving session-leader groups and their stubs running.
    def test_sigterm_to_test_process_kills_started_sim_sh_groups(self):
        self._setup_fast_stubs()
        launcher_pid_files = [
            os.path.join(self.tmp, f"sigterm_launcher_pid_{i}") for i in range(2)
        ]
        put(os.path.join(self.root, "bazel-bin", "talOS", "launcher",
                         "launcher"),
            "#!/bin/sh\n"
            'echo $$ > "$TEST_LAUNCHER_PID_FILE.tmp"\n'
            'mv "$TEST_LAUNCHER_PID_FILE.tmp" "$TEST_LAUNCHER_PID_FILE"\n'
            "exec sleep 30\n",
            0o755)
        log_roots = [
            os.path.join(self.tmp, f"sim_logs_runner_sigterm_{i}")
            for i in range(2)
        ]
        group_pid_file = os.path.join(self.tmp, "sim_group_pids")
        child_code = (
            "import os, sys\n"
            "from tools import sim_sh_stop_test as mod\n"
            "root, sim, cfg, grp_f, log0, pid0, log1, pid1 = sys.argv[1:9]\n"
            "class Dummy(mod.SimShStopTest):\n"
            "    def runTest(self): pass\n"
            "d = Dummy()\n"
            "d.root = root\n"
            "procs = []\n"
            "for log_root, pid_f in ((log0, pid0), (log1, pid1)):\n"
            "    env = dict(os.environ, PWD=root, TALOS_SIM_LOG_DIR=log_root,\n"
            "               TEST_LAUNCHER_PID_FILE=pid_f)\n"
            "    env.pop('PYTHONPATH', None)\n"
            "    procs.append(d._start([mod.STOP_BASH, sim, '--config', cfg,\n"
            "                           '--sim-gateway', '--no-studio'], env))\n"
            "with open(grp_f, 'w', encoding='utf-8') as f:\n"
            "    f.write('\\n'.join(str(p.pid) for p in procs) + '\\n')\n"
            "while not (os.path.exists(pid0) and os.path.exists(pid1)):\n"
            "    for p in procs:\n"
            "        if p.poll() is not None:\n"
            "            sys.stderr.write(f'sim.sh exited {p.returncode}:\\n' + p.stdout.read())\n"
            "            sys.exit(2)\n"
            "    os.sched_yield()\n"
            "print('READY', flush=True)\n"
            "procs[0].communicate(timeout=30)\n"
        )
        runner_env = dict(self.env, PYTHONPATH=os.pathsep.join(sys.path))
        runner = subprocess.Popen(
            [sys.executable, "-c", child_code, self.root, self.sim, CONFIG,
             group_pid_file, log_roots[0], launcher_pid_files[0],
             log_roots[1], launcher_pid_files[1]],
            cwd=self.root, env=runner_env, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True)

        def cleanup_leaked_groups():
            if os.path.exists(group_pid_file):
                try:
                    with open(group_pid_file, encoding="utf-8") as f:
                        lines = f.read().splitlines()
                except OSError:
                    lines = []
                for line in lines:
                    if not line.strip():
                        continue
                    try:
                        os.killpg(int(line.strip()), signal.SIGKILL)
                    except (OSError, ValueError):
                        pass
            if runner.poll() is None:
                runner.kill()
                runner.wait()
            for pipe in (runner.stdout, runner.stderr):
                if pipe is not None:
                    pipe.close()

        self.addCleanup(cleanup_leaked_groups)
        seen = self._read_until(runner, b"READY", 10)
        with open(group_pid_file, encoding="utf-8") as f:
            sim_pgids = [int(line.strip()) for line in f if line.strip()]
        launcher_pids = []
        for path in launcher_pid_files:
            with open(path, encoding="utf-8") as f:
                launcher_pids.append(int(f.read().strip()))

        os.kill(runner.pid, signal.SIGTERM)
        out, _ = runner.communicate(timeout=5)
        combined = seen + (out or "")
        self.assertEqual(runner.returncode, -signal.SIGTERM, combined)
        # faulthandler must still dump the stack trace once before exit.
        self.assertEqual(combined.count("Current thread"), 1, combined)
        # Every sim.sh session leader and its stub launcher must die promptly.
        try:
            with _deadline(3):
                for pid in sim_pgids + launcher_pids:
                    while True:
                        try:
                            os.kill(pid, 0)
                        except ProcessLookupError:
                            break
                        os.sched_yield()
        except _Deadline:
            listings = "\n".join(group_listing(pgid) for pgid in sim_pgids)
            self.fail(
                f"sim.sh groups {sim_pgids} / launchers {launcher_pids} "
                f"survived SIGTERM to sim_sh_stop_test:\n"
                f"{listings}\nrunner output:\n{combined}"
            )


if __name__ == "__main__":
    unittest.main()
