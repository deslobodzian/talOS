"""Restart latency of a supervised node, per stage, from its event logs.

Starts the launcher on a config with --sim, SIGKILLs one node --kills times,
spaced past --restart-window-ms so each is a first restart, and reads each
restarted run's .tlog: kill -> event-loop origin -> run() -> first tick ->
first /hw/request/<node> send. Kills are stamped on the node clock
(CLOCK_MONOTONIC; CLOCK_MONOTONIC_RAW on macOS) and the wall clock, and
SIGKILL → origin is split at the killed run's manifest end_wall_ns (the
launcher's reap) and the new process's start time (its fork): SIGKILL →
reaped, reaped → fork, fork → origin, with fork → the new run's start_wall_ns
(spawn returned) beside them (run_boundaries and restart_substages say which
instant each stamp is and how the clocks are mapped). Then it SIGKILLs each Python
node --python-kills times and times its spawn (the process start time) to the
restarted run's event-loop origin, which the node sets right before it claims
its registry row. The config's nodes must already be built (bazel build).
See talOS/launcher/README.md#restart-latency.
"""

from _posixshmem import shm_unlink  # what multiprocessing.shared_memory uses
import argparse
import ctypes
import json
import os
from pathlib import Path
import platform
import resource
import shutil
import signal
import statistics
import struct
import subprocess
import sys
import tempfile
import time
import uuid

from python.runfiles import runfiles
from talOS.build.udp_ports import udp_ports
from talOS.launcher.tlog_read import SEND, TIMER, node_clock_ns, read_tlog
from talOS.memory.shm_name import shm_name

STAGES = [("kill_to_origin", "SIGKILL → event-loop origin"),
          ("origin_to_run", "origin → `run()`"),
          ("run_to_first_tick", "`run()` → first tick"),
          ("first_tick_to_request", "first tick → first `/hw/request/{node}`"),
          ("total", "**total**")]

# One writer's rewrite-and-sync loop for --disk-load: event logs on the same
# disk sync with a plain fsync (LogWriter), so this does too.
_DISK_LOAD = r"""
import os, sys
path, size = sys.argv[1], int(sys.argv[2])
block = os.urandom(1 << 20)
while True:
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    for _ in range(size >> 20):
        os.write(fd, block)
    os.fsync(fd)
    os.close(fd)
"""


def restart_stages(log, kill_ns, node):
    """Milliseconds per stage from a kill stamp to the run's first request."""
    ticks = [i for i, s in log["sources"].items()
             if s["kind"] == TIMER and s["name"] == node and s["armed"]]
    if len(ticks) != 1:
        raise ValueError(f"{node}: no armed tick timer named {node}")
    tick = log["sources"][ticks[0]]
    requests = {i for i, s in log["sources"].items() if s["name"] == f"/hw/request/{node}"}
    origin = log["origin_ns"]
    # run() shifts the schedule built before it by its own start: the first
    # tick's deadline is run() plus the manifest's origin-relative offset
    # (talOS/events/realtime_event_loop.h run_until).
    first_tick = next(((event, now) for kind, source, event, now in log["records"]
                       if kind == TIMER and source == ticks[0]), None)
    first_send = next((now for kind, source, _, now in log["records"]
                       if kind == SEND and source in requests), None)
    if first_tick is None:
        raise ValueError(f"{node}: no tick recorded")
    if first_send is None:
        raise ValueError(f"{node}: no /hw/request/{node} send recorded")
    deadline, first_tick = first_tick
    run = deadline - tick["offset_ns"]
    def ms(start, end):
        return (end - start) / 1e6
    return {"kill_to_origin": ms(kill_ns, origin), "origin_to_run": ms(origin, run),
            "run_to_first_tick": ms(run, first_tick),
            "first_tick_to_request": ms(first_tick, first_send),
            "total": ms(kill_ns, first_send)}


# SIGKILL → origin split at the launcher's reap and the new process's fork.
# The first three sum to SIGKILL → origin; the last overlaps the third.
SUBSTAGES = [("kill_to_reaped", "SIGKILL → reaped"),
             ("reaped_to_fork", "reaped → fork"),
             ("fork_to_origin", "fork → event-loop origin"),
             ("fork_to_spawned", "fork → spawn returned (overlaps the row above)")]
# Largest rate at which NTP slews the wall clock against the node clock.
_SLEW_PER_NS = 500e-6
_PAIR_FLOOR_NS = 50_000


def clock_pair():
    """(node clock ns, wall clock ns, half the uncertainty of the pairing ns)."""
    before = time.time_ns()
    node = node_clock_ns()
    after = time.time_ns()
    return node, (before + after) // 2, (after - before) // 2


def _manifest_int(run, index, key):
    if not isinstance(run, dict) or key not in run:
        raise ValueError(f"manifest runs[{index}] has no {key}")
    value = run[key]
    if not isinstance(value, int) or isinstance(value, bool):
        raise ValueError(f"manifest runs[{index}].{key} is not an integer: {value!r}")
    return value


def run_boundaries(node, old_pid, new_pid):
    """The killed run's end_wall_ns and its successor's start_wall_ns.

    `node` is the member's manifest entry read once its restart was seen.
    end_wall_ns is stamped by EndRun (talOS/launcher/session.cc:299-307),
    called from the supervision pass after waitpid, FinishProcessGroup and
    the run's final delivery counts (launcher.cc:2194-2226): "reaped" below.
    start_wall_ns is stamped by BeginRun (session.cc:289-297, launcher.cc:1871)
    once SpawnNode has returned, which SpawnProcess does only on EOF of its
    error pipe: the node has exec'd and its group guardian has closed its
    inherited descriptors (spawn.cc:309-310, :353-359), then ChildOutput::Add
    (child_output.cc:918-922): "spawn returned" below, not the exec alone.
    Refuses runs that are absent, unfinished, out of order or overlapping.
    """
    runs = node.get("runs") if isinstance(node, dict) else None
    if not isinstance(runs, list):
        raise ValueError("manifest node entry has no runs list")
    killed = [i for i, run in enumerate(runs) if _manifest_int(run, i, "pid") == old_pid]
    if len(killed) != 1:
        raise ValueError(f"manifest runs[] holds {len(killed)} runs of killed pid {old_pid}")
    i = killed[0]
    if i + 1 >= len(runs) or _manifest_int(runs[i + 1], i + 1, "pid") != new_pid:
        raise ValueError(f"manifest runs[] out of order: run of pid {new_pid} "
                         f"does not follow the killed run of pid {old_pid}")
    started = _manifest_int(runs[i], i, "start_wall_ns")
    reaped = _manifest_int(runs[i], i, "end_wall_ns")
    spawned = _manifest_int(runs[i + 1], i + 1, "start_wall_ns")
    if reaped == 0:
        raise ValueError(f"manifest runs[{i}] (pid {old_pid}) has not ended (end_wall_ns 0)")
    if reaped < started:
        raise ValueError(f"manifest runs[{i}] (pid {old_pid}) ends before it starts")
    if spawned < reaped:
        raise ValueError(f"manifest runs[] overlap: pid {new_pid} started "
                         f"{(reaped - spawned) / 1e6:.3f} ms before pid {old_pid} was reaped")
    return reaped, spawned


def restart_substages(kill, reaped_wall, spawned_wall, fork, origin_ns):
    """Milliseconds of SIGKILL → origin per sub-stage, and the clock check.

    kill: clock_pair() at the kill ("node_ns", "wall_ns", "pair_ns") and again
    once the restart was seen ("after_node_ns", "after_wall_ns",
    "after_pair_ns"). reaped_wall and spawned_wall: run_boundaries (wall
    clock). fork: process_start (ns, "wall" or "node", resolution ns).
    origin_ns: the restarted run's event-loop origin (node clock).

    SIGKILL → reaped and the spans to and from the launcher's stamps are
    wall-clock differences. The fork is read in one domain (macOS: wall,
    Linux: node) and carried into the other with the wall − node offset of
    the second pair, while SIGKILL → origin uses the first pair, so the sum's
    residual is the offset's drift between the pairs (an NTP slew or step)
    plus the pairing uncertainty. Within the tolerance (both pairs'
    uncertainty, 500 ppm of the time between them, 50 µs) the stage that
    crosses domains is reported; past it that stage is None and the domains
    are reported apart. Raises ValueError when the instants are out of order
    by more than the fork's resolution and the tolerance.
    """
    tolerance = (kill["pair_ns"] + kill["after_pair_ns"] + _PAIR_FLOOR_NS +
                 _SLEW_PER_NS * abs(kill["after_node_ns"] - kill["node_ns"]))
    offset = kill["after_wall_ns"] - kill["after_node_ns"]
    fork_ns, domain, resolution = fork
    fork_wall = fork_ns if domain == "wall" else fork_ns + offset
    fork_node = fork_ns - offset if domain == "wall" else fork_ns
    stages = {"kill_to_reaped": reaped_wall - kill["wall_ns"],
              "reaped_to_fork": fork_wall - reaped_wall,
              "fork_to_origin": origin_ns - fork_node,
              "fork_to_spawned": spawned_wall - fork_wall}
    residual = (stages["kill_to_reaped"] + stages["reaped_to_fork"] +
                stages["fork_to_origin"] - (origin_ns - kill["node_ns"]))
    mapped = abs(residual) <= tolerance
    crossing = (("reaped_to_fork", "fork_to_spawned") if domain == "node"
                else ("fork_to_origin",))
    for key, value in stages.items():
        slack = tolerance + (0 if key == "kill_to_reaped" else resolution)
        if (mapped or key not in crossing) and value < -slack:
            raise ValueError(f"{key} is {value / 1e6:.3f} ms: instants out of order")
    result = {key: (value / 1e6 if mapped or key not in crossing else None)
              for key, value in stages.items()}
    result["residual"] = residual / 1e6
    result["tolerance"] = tolerance / 1e6
    result["resolution"] = resolution / 1e6
    return result


def kill_stages(log, kill, node, name):
    """restart_stages and restart_substages of one kill of `name`.

    log: the restarted run's read_tlog; kill: Session.kill's record; node: the
    member's manifest entry read when the restart was seen.
    """
    stages = restart_stages(log, kill["node_ns"], name)
    reaped, spawned = run_boundaries(node, kill["old_pid"], kill["new_pid"])
    if kill["fork"] is None:
        raise ValueError(f"pid {kill['new_pid']} exited before its start time was read")
    stages.update(restart_substages(kill, reaped, spawned, kill["fork"], log["origin_ns"]))
    return stages


def process_start(pid):
    """A live process's fork time as (ns, clock, resolution ns), or None.

    macOS: sysctl KERN_PROC_PID p_starttime, wall clock in microseconds, as
    talOS/rtms reads it ("wall"). Linux: /proc/<pid>/stat start, in clock
    ticks since boot, less the time suspended: the node clock ("node").
    Returns None once the process is gone.
    """
    if sys.platform == "darwin":
        libc = ctypes.CDLL(None, use_errno=True)
        libc.sysctl.argtypes = [ctypes.POINTER(ctypes.c_int), ctypes.c_uint, ctypes.c_void_p,
                                ctypes.POINTER(ctypes.c_size_t), ctypes.c_void_p,
                                ctypes.c_size_t]
        mib = (ctypes.c_int * 4)(1, 14, 1, pid)  # CTL_KERN, KERN_PROC, KERN_PROC_PID
        info = ctypes.create_string_buffer(1024)  # struct kinfo_proc is 648 bytes
        size = ctypes.c_size_t(len(info))
        if libc.sysctl(mib, 4, info, ctypes.byref(size), None, 0) != 0 or size.value == 0:
            return None
        seconds, microseconds = struct.unpack_from("=qi", info.raw, 0)  # kp_proc.p_starttime
        return seconds * 1_000_000_000 + microseconds * 1000, "wall", 1000
    try:
        with open(f"/proc/{pid}/stat") as stream:
            fields = stream.read().rsplit(")", 1)[1].split()
    except OSError:
        return None
    hz = os.sysconf("SC_CLK_TCK")
    boot = time.clock_gettime_ns(time.CLOCK_BOOTTIME) - time.clock_gettime_ns(time.CLOCK_MONOTONIC)
    return int(fields[19]) * 1_000_000_000 // hz - boot, "node", 1_000_000_000 // hz  # field 22


def process_start_ns(pid):
    """A live process's fork time on the node clock, and its resolution (ns)."""
    start = process_start(pid)
    if start is None:
        return None
    ns, domain, resolution = start
    if domain == "wall":
        ns -= time.time_ns() - node_clock_ns()
    return ns, resolution


def nofile_limit(launcher_pid):
    """(RLIMIT_NOFILE soft limit, whose) for the launcher.

    Linux reads the launcher's own from /proc/<pid>/limits. macOS exposes no
    other process's limits, and neither the manifest nor the registry records
    it: this tool's own is reported, which the launcher inherits through
    subprocess.Popen and never changes (talOS/launcher calls no setrlimit).
    """
    try:
        with open(f"/proc/{launcher_pid}/limits") as stream:
            for line in stream:
                if line.startswith("Max open files"):
                    return line.split()[3], "the launcher's"
    except OSError:
        pass
    soft = resource.getrlimit(resource.RLIMIT_NOFILE)[0]
    return ("unlimited" if soft == resource.RLIM_INFINITY else str(soft),
            "this tool's, which the launcher inherits")


def is_python(binary):
    """A py_binary's entry point is a Python script."""
    try:
        with open(binary, "rb") as stream:
            first = stream.readline(256)
    except OSError:
        return False
    return first.startswith(b"#!") and b"python" in first


def evict_cache(binary):
    """Drops a node's files from the page cache; False when it could not.

    Linux evicts every file in the binary's runfiles (interpreter, packages,
    native libraries). macOS has no per-file eviction: `purge` drops the whole
    cache and needs root, so it runs only with cached sudo credentials.
    Either way, pages another live process maps (a second Python node's
    interpreter and shared packages) stay cached.
    """
    if sys.platform == "darwin":
        return subprocess.run(["sudo", "-n", "/usr/sbin/purge"],
                              capture_output=True).returncode == 0
    done = set()
    for directory, _, names in os.walk(os.path.realpath(binary) + ".runfiles",
                                       followlinks=True):
        for name in names:
            path = os.path.realpath(os.path.join(directory, name))
            if path in done or not os.path.isfile(path):
                continue
            done.add(path)
            try:
                fd = os.open(path, os.O_RDONLY)
            except OSError:
                continue
            try:
                os.posix_fadvise(fd, 0, 0, os.POSIX_FADV_DONTNEED)
            finally:
                os.close(fd)
    return True


REGISTRY = "/talos_registry.6"  # talOS/introspection/registry.h kRegistryPath
SESSION_LOCK = "/talos_session"  # talOS/launcher/session_lock.h kSessionLockName


def lock_file(topic, namespace):
    """talos::introspect::LockFilePath (talOS/introspection/lock_file.h) under TALOS_SHM_NAMESPACE."""
    directory = "/dev/shm" if sys.platform.startswith("linux") and os.path.isdir("/dev/shm") else "/tmp"
    return Path(directory) / ("talos-" + shm_name(topic, namespace)[1:] + ".lock")


def remove_segments(session, namespace):
    """Unlinks the session's topics, registry and lock files left in its namespace."""
    topics = {REGISTRY}
    if session is not None and (session / "graph.json").is_file():
        try:
            stack = [json.loads((session / "graph.json").read_text(errors="replace"))]
        except (OSError, ValueError, RecursionError):
            stack = []
        while stack:
            value = stack.pop()
            if isinstance(value, dict):
                for key, item in value.items():
                    if key == "name" and isinstance(item, str) and item.startswith("/"):
                        topics.add(item)
                    stack.append(item)
            elif isinstance(value, list):
                stack.extend(value)
    for topic in topics:
        try:
            shm_unlink(shm_name(topic, namespace))
        except OSError:
            pass
    for name in (REGISTRY, SESSION_LOCK):
        lock_file(name, namespace).unlink(missing_ok=True)


def launcher_path():
    files = runfiles.Create()
    binary = files.Rlocation("_main/talOS/launcher/launcher") if files else None
    if not binary or not Path(binary).is_file():
        raise FileNotFoundError(
            "launcher runfile not found; run with bazel run //talOS/launcher:restart_latency")
    return binary


def summary(values):
    return f"{statistics.median(values):.1f} ({min(values):.1f}–{max(values):.1f})"


class Session:
    """A launcher session and its manifest, polled while nodes come and go."""

    def __init__(self, args, workspace, tmp):
        self.output = tmp / "sessions"
        self.namespace = f"restart-latency-{uuid.uuid4().hex}"
        self.directory = None
        remote_port, local_port = udp_ports()
        command = [launcher_path(), "--config", str(args.config), "--sim",
                   "--remote", "127.0.0.1", "--remote-port", str(remote_port),
                   "--local-port", str(local_port), "--output-dir", str(self.output),
                   "--restart-window-ms", str(args.restart_window_ms)]
        if args.start_sim_gateway:
            command.append("--start-sim-gateway")
        for arg in args.sim_gateway_arg:
            command.extend(["--sim-gateway-arg", arg])
        # The nodes resolve their own runfiles; this binary's must not leak in.
        env = {key: value for key, value in os.environ.items()
               if not key.startswith(("RUNFILES_", "PYTHON")) and key != "JAVA_RUNFILES"}
        env["TALOS_SHM_NAMESPACE"] = self.namespace
        self.log = (tmp / "launcher.log").open("w")
        self.process = subprocess.Popen(command, cwd=workspace, env=env, stdout=self.log,
                                        stderr=subprocess.STDOUT, start_new_session=True)

    def nodes(self):
        if self.process.poll() is not None:
            raise RuntimeError(f"launcher exited with {self.process.returncode}")
        if self.directory is None:
            found = list(self.output.glob("*/manifest.json"))
            if not found:
                return {}
            self.directory = found[0].parent
        try:
            manifest = json.loads((self.directory / "manifest.json").read_text(errors="replace"))
        except (OSError, ValueError, RecursionError):
            return {}  # replaced by rename, so only absent before the first write
        if not isinstance(manifest, dict) or not isinstance(manifest.get("nodes"), list):
            return {}
        return {node["name"]: node for node in manifest["nodes"]
                if isinstance(node, dict) and isinstance(node.get("name"), str)}

    def wait(self, predicate, timeout_s, what):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            nodes = self.nodes()
            if predicate(nodes):
                return nodes
            time.sleep(0.002)
        raise RuntimeError(f"timed out after {timeout_s} s waiting for {what}")

    def kill(self, name, while_down=None):
        """SIGKILLs a node's current run; returns its record.

        The record: the kill's clock_pair ("node_ns", "wall_ns", "pair_ns")
        and another once the restart was seen ("after_..."), "old_pid",
        "new_pid", "restart" (the new run's number), "fork" (process_start of
        the new pid, read at once) and "node" (the member's manifest entry
        then, whose runs[] holds at most 32 runs: session.h kMaxRecordedRuns).
        while_down runs after the run has exited and before its restart: the
        launcher is stopped (SIGSTOP) until it returns.
        """
        node = self.nodes()[name]
        pid, count = node["pid"], node["restart_count"]
        if not isinstance(pid, int) or isinstance(pid, bool) or pid <= 0:
            raise RuntimeError(f"{name}: refusing to signal non-positive pid {pid!r}")
        if while_down is not None:
            os.kill(self.process.pid, signal.SIGSTOP)
        try:
            stamp = clock_pair()
            os.kill(pid, signal.SIGKILL)
            if while_down is not None:
                time.sleep(0.2)  # the kernel tears down the run's mappings
                while_down()
        finally:
            if while_down is not None:
                os.kill(self.process.pid, signal.SIGCONT)
        nodes = self.wait(lambda n: n[name]["restart_count"] > count and
                          n[name]["pid"] > 0 and n[name]["pid"] != pid, 10,
                          f"{name} to restart")
        new_pid = nodes[name]["pid"]
        fork = process_start(new_pid)
        after = clock_pair()
        return {"node_ns": stamp[0], "wall_ns": stamp[1], "pair_ns": stamp[2],
                "after_node_ns": after[0], "after_wall_ns": after[1],
                "after_pair_ns": after[2], "old_pid": pid, "new_pid": new_pid,
                "restart": nodes[name]["restart_count"], "fork": fork, "node": nodes[name]}

    def stop(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
            try:
                self.process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
        self.log.close()
        remove_segments(self.directory, self.namespace)

    def tlog(self, name, restart):
        return self.directory / (f"{name}.tlog" if restart == 0 else
                                 f"{name}.restart{restart}.tlog")


def measure(args, workspace, tmp):
    """Runs the session; returns (kills, python spawns, failures, RLIMIT_NOFILE)."""
    session = Session(args, workspace, tmp)
    kills, spawns, failures, loads = [], [], [], []
    nofile = None
    python = {}
    spacing_s = (args.restart_window_ms + 500) / 1000
    try:
        seen = set()
        def started(nodes):
            for name, node in nodes.items():
                if node["pid"] > 0 and name not in seen:
                    seen.add(name)
                    binary = workspace / node["binary_path"]
                    if is_python(binary):
                        python[name] = binary
                        start = process_start_ns(node["pid"])
                        if start is not None:
                            spawns.append({"node": name, "restart": 0,
                                           "cache": "warm (after --describe)",
                                           "spawn_ns": start[0], "resolution_ns": start[1]})
            return bool(nodes) and len(seen) == len(nodes)
        nodes = session.wait(started, 120, "every node to start")
        if args.node not in nodes:
            raise RuntimeError(f"{args.node} is not in the config's roster")
        time.sleep(args.settle_s)
        for index in range(args.disk_load):
            loads.append(subprocess.Popen(
                [sys.executable, "-c", _DISK_LOAD, str(tmp / f"load{index}"), str(256 << 20)],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        if loads:
            time.sleep(1)
        nofile = nofile_limit(session.process.pid)
        for _ in range(args.kills):
            kill = session.kill(args.node)
            kills.append(kill)
            time.sleep(max(0.0, spacing_s - (node_clock_ns() - kill["node_ns"]) / 1e9))
        for load in loads:
            load.kill()
            load.wait()
        loads = []
        for name, binary in sorted(python.items()):
            if name == args.node:
                continue
            for _ in range(args.python_kills):
                evicted = []
                evict = (lambda: evicted.append(evict_cache(binary))) if args.evict_cache else None
                kill = session.kill(name, evict)
                restart = kill["restart"]
                cache = ("warm" if not evicted else "evicted" if evicted[0]
                         else "warm (eviction failed)")
                start = process_start_ns(kill["new_pid"])
                if start is None:
                    failures.append(f"{name} restart {restart}: exited before its start was read")
                else:
                    spawns.append({"node": name, "restart": restart, "cache": cache,
                                   "spawn_ns": start[0], "resolution_ns": start[1]})
                time.sleep(max(0.0, spacing_s - (node_clock_ns() - kill["node_ns"]) / 1e9))
    finally:
        for load in loads:
            load.kill()
            load.wait()
        session.stop()
    stages = []
    for kill in kills:
        try:
            stages.append(kill_stages(read_tlog(session.tlog(args.node, kill["restart"])),
                                      kill, kill["node"], args.node))
        except (OSError, ValueError) as error:
            failures.append(f"{args.node} restart {kill['restart']}: {error}")
    for spawn in spawns:
        try:
            origin = read_tlog(session.tlog(spawn["node"], spawn["restart"]))["origin_ns"]
            spawn["ms"] = (origin - spawn["spawn_ns"]) / 1e6
        except (OSError, ValueError) as error:
            failures.append(f"{spawn['node']} run {spawn['restart']}: {error}")
    return stages, [s for s in spawns if "ms" in s], failures, nofile


def percentile_99(values):
    if len(values) == 1:
        return values[0]
    return statistics.quantiles(values, n=100, method="inclusive")[98]


def substage_report(stages):
    """The SIGKILL → origin split: per-stage table, per kill and clock check."""
    print("\n## SIGKILL → origin, split at the launcher's reap and the new fork")
    print("Reaped: the run's manifest end_wall_ns (after waitpid and the run's "
          "bookkeeping). Fork: the new process's start time, resolution "
          f"{max(s['resolution'] for s in stages):g} ms. Spawn returned: the new "
          "run's start_wall_ns (exec done and the group guardian's descriptors "
          "closed).")
    print("\n| Sub-stage | ms, median (range) | p99 | max |\n|---|---|---|---|")
    for key, label in SUBSTAGES:
        values = [s[key] for s in stages if s[key] is not None]
        if values:
            print(f"| {label} | {summary(values)} | {percentile_99(values):.1f} | "
                  f"{max(values):.1f} |")
        else:
            print(f"| {label} | n/a | n/a | n/a |")
    totals = [s["total"] for s in stages]
    print(f"\nTotal p99 {percentile_99(totals):.1f} ms, max {max(totals):.1f} ms; "
          f"kills over 100 ms: {sum(t > 100 for t in totals)}; "
          f"over 300 ms: {sum(t > 300 for t in totals)}")
    print("\n| Kill | SIGKILL → reaped | reaped → fork | fork → origin | "
          "fork → spawn returned | total |\n|---|---|---|---|---|---|")
    for index, s in enumerate(stages, 1):
        cells = " | ".join("n/a" if s[key] is None else f"{s[key]:.1f}"
                           for key, _ in SUBSTAGES)
        print(f"| {index} | {cells} | {s['total']:.1f} |")
    worst = max(stages, key=lambda s: abs(s["residual"]))
    unmapped = sum(any(s[key] is None for key, _ in SUBSTAGES) for s in stages)
    print(f"\nSum of the first three − SIGKILL → origin: max |residual| "
          f"{abs(worst['residual']):.3f} ms (tolerance {worst['tolerance']:.3f} ms: "
          "the wall clock's drift against the node clock between the kill and "
          "the restart's observation)")
    if unmapped:
        print(f"{unmapped} kill(s) past the tolerance: the stage crossing clocks "
              "is n/a; the wall and node stages are reported apart")


def report(args, tmp, stages, spawns, failures, nofile=None):
    clock = "CLOCK_MONOTONIC_RAW" if sys.platform == "darwin" else "CLOCK_MONOTONIC"
    load = f"{args.disk_load} writers rewriting and syncing 256 MiB files" if args.disk_load else "idle"
    print(f"# Restart latency: {args.node}, {len(stages)}/{args.kills} SIGKILLs measured")
    print(f"Config: {args.config}; --restart-window-ms {args.restart_window_ms}; disk: {load}")
    print(f"Session and disk load in {tmp} (TMPDIR selects the disk)")
    print(f"Host: {platform.system()} {platform.release()} {platform.machine()}, "
          f"{os.cpu_count()} CPUs; kill stamps on {clock} and the wall clock")
    if nofile is not None:
        print(f"RLIMIT_NOFILE soft limit: {nofile[0]} ({nofile[1]})")
    if stages:
        print("\n| Stage | ms, median (range) |\n|---|---|")
        for key, label in STAGES:
            print(f"| {label.format(node=args.node)} | {summary([s[key] for s in stages])} |")
        print("\nPer kill, total ms: " + ", ".join(f"{s['total']:.1f}" for s in stages))
        substage_report(stages)
    if spawns:
        resolution = max(s["resolution_ns"] for s in spawns) / 1e6
        print("\n## Python node spawn → event-loop origin (registry row claimed next)")
        print(f"Spawn is the process start time, resolution {resolution:g} ms.")
        if any(s["cache"] == "evicted" for s in spawns):
            print("'evicted': dropped from the page cache between the kill and the "
                  "restart, except pages other live processes map.")
        print("\n| Node | Run | Page cache | ms |\n|---|---|---|---|")
        for s in spawns:
            run = "first launch" if s["restart"] == 0 else f"restart {s['restart']}"
            print(f"| {s['node']} | {run} | {s['cache']} | {s['ms']:.1f} |")
    for failure in failures:
        print(f"restart_latency: {failure}", file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="Gateway arguments take '=' (--sim-gateway-arg=--physics); "
               "the launcher passes the simulator the session's ports.")
    parser.add_argument("--config", type=Path, required=True,
                        help="robot config, absolute or workspace-relative")
    parser.add_argument("--node", required=True,
                        help="critical node to SIGKILL; it must send /hw/request/<node> "
                             "(bench's robot_physics_sim.toml: swerve_module)")
    parser.add_argument("--kills", type=int, default=10)
    parser.add_argument("--restart-window-ms", type=int, default=1500,
                        help="launcher restart window; kills are spaced 500 ms past it")
    parser.add_argument("--settle-s", type=float, default=3.0,
                        help="seconds after every node started before the first kill")
    parser.add_argument("--python-kills", type=int, default=3,
                        help="SIGKILLs of each Python node for its spawn time")
    parser.add_argument("--evict-cache", action="store_true",
                        help="evict each Python node's files from the page cache "
                             "between its kill and its restart (macOS: `purge`, "
                             "needs cached sudo credentials)")
    parser.add_argument("--disk-load", type=int, default=0, metavar="N",
                        help="N processes rewrite and fsync 256 MiB files beside "
                             "the session (in TMPDIR) during the kills")
    parser.add_argument("--start-sim-gateway", action="store_true")
    parser.add_argument("--sim-gateway-arg", action="append", default=[])
    parser.add_argument("--keep", action="store_true", help="keep the session directory")
    args = parser.parse_args()
    workspace = Path(os.environ.get("BUILD_WORKSPACE_DIRECTORY", os.getcwd()))
    args.config = workspace / args.config
    tmp = Path(tempfile.mkdtemp(prefix="talos-restart-latency-"))
    try:
        stages, spawns, failures, nofile = measure(args, workspace, tmp)
    except (OSError, RuntimeError, ValueError) as error:
        print(f"restart_latency: {error}; launcher log and session kept in {tmp}",
              file=sys.stderr)
        return 1
    report(args, tmp, stages, spawns, failures, nofile)
    if failures or args.keep:
        print(f"Session kept in {tmp}", file=sys.stderr)
    else:
        shutil.rmtree(tmp)
    return 1 if failures or len(stages) != args.kills else 0


if __name__ == "__main__":
    sys.exit(main())
