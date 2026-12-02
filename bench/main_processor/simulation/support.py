"""Helpers for the bench's full-graph simulation tests (soak_test)."""

from array import array
import ctypes
import os
from pathlib import Path
import re
import sys
import threading
import time
import tomllib
from typing import NamedTuple

from talOS.build.udp_ports import udp_ports
from talOS.launcher.tlog_read import (
    ENTRY as _TLOG_ENTRY,
    iter_tlog_records,
    node_clock_ns,
    read_tlog_header,
)


def workspace():
    return Path(os.environ["TEST_SRCDIR"]) / os.environ.get(
        "TEST_WORKSPACE", "_main")


NEUTRAL = ("neutral", 0, 0.0, 0.0)


def hardware(row):
    """log_dump's decoded hardware packet (talOS/launcher/hardware_record.h)."""
    decoded = row.get("hardware")
    if decoded is None or "error" in decoded:
        raise ValueError(f"undecoded hardware packet: {decoded}")
    return decoded


def motor_requests(row):
    """Each requested motor's (mode, slot, demand, feedforward_v), by id."""
    return {m["id"]: (m["mode"], m["slot"], m["demand"], m["feedforward_v"])
            for m in hardware(row)["motors"]}


def ds_snapshot(row):
    """The Driver Station packet's flags (bit 2: enabled) and joystick 0's
    axis 1; a packet without the scripted joystick is an error."""
    data = hardware(row)
    stick = next((j for j in data["joysticks"] if j["port"] == 0), None)
    if stick is None:
        raise ValueError("scripted joystick disconnected")
    return data["flags"], stick["axes"][1]


# A GAP record's kind (talOS/events/log/format.h EventKind::GAP): its event
# time is the earliest a dropped record named, its now when capture resumed.
_TLOG_GAP = 10


def _tlog_records(logs):
    """(kind, event_ns, now_ns) of every record in `logs` (a session
    directory, every *.tlog in it, or log files). Walk version 7 and 8 record
    headers only (events/log/format.h); payload decoding remains log_dump's
    job. Files with an incomplete header and truncated tail records (as a
    SIGKILLed node leaves) are skipped, matching log_dump."""
    if isinstance(logs, Path) and logs.is_dir():
        logs = logs.glob("*.tlog")
    for path in logs:
        with path.open("rb") as stream:
            try:
                header_bytes, _, count, _, schema_bytes = read_tlog_header(
                    stream, path)
            except ValueError:
                continue
            stream.seek(header_bytes + _TLOG_ENTRY.size * count + schema_bytes)
            for kind, _, event, now in iter_tlog_records(
                    stream, path, allow_truncated=True):
                yield kind, event, now


def log_baseline_ns(logs):
    """Find log_dump's exact origin without assuming a Python/C++ clock epoch.

    `logs` is a session directory (every *.tlog in it) or the log files
    log_dump is given; None when they hold no record. A GAP record (version
    8) counts like any record, as in log_dump's origin: its event time is
    the earliest a dropped record named. On macOS Node time is
    MONOTONIC_RAW, not steady_clock.
    """
    baseline = None
    for _, event, _ in _tlog_records(logs):
        baseline = event if baseline is None else min(baseline, event)
    return baseline


def graph_silences(session, baseline_ns, min_ms):
    """[(start_ms, end_ms)] from `baseline_ns`: every span longer than
    `min_ms` in which no member's event log (each *.tlog of `session`, every
    run and segment) holds a record.

    A record marks the instant its process sampled its clock (its now; a
    TIMER's event time is a deadline, which a frozen process passes without
    running). A GAP record's span, from the earliest dropped record to the
    resumption, counts as activity: records were made there and lost, so it
    is never silence.
    """
    stamps = array("q")
    lost = []
    for kind, event, now in _tlog_records(session):
        stamps.append(now)
        if kind == _TLOG_GAP:
            lost.append((event, now))
    ordered = sorted(stamps)
    floor = min_ms * 1e6
    silent = [(a, b) for a, b in zip(ordered, ordered[1:]) if b - a > floor]
    silent = subtract_spans(silent, lost)
    return [((a - baseline_ns) / 1e6, (b - baseline_ns) / 1e6)
            for a, b in silent if b - a > floor]


def run_logs(session, node):
    """[(k, [files])]: each run of a manifest node with the event logs that
    run wrote, first run (k = 0) first. Restart k writes
    `<name>.restart<k>.tlog` (the manifest's `log_paths`), and a log over its
    byte share keeps older segments beside it as `<stem>.segment<j>.tlog`
    (talOS/launcher/README.md)."""
    runs = []
    for logged in node["log_paths"]:
        path = session / Path(logged).name
        match = re.fullmatch(rf"{re.escape(node['name'])}(?:\.restart(\d+))?\.tlog",
                             path.name)
        if match is None:
            raise ValueError(f"unexpected run log name: {path}")
        segments = sorted(session.glob(f"{path.name[:-len('.tlog')]}.segment*.tlog"))
        runs.append((int(match.group(1) or 0), [path, *segments]))
    return sorted(runs, key=lambda run: run[0])


def launcher_env(**extra):
    """The launcher environment for a full-graph sim test.

    On macOS the loop threads request realtime scheduling (the production
    policy): at timeshare priority a saturated runner delayed 5 ms loops by
    10-50 ms and broke the request-gap bounds. Linux passes without it, and
    SCHED_FIFO there has no per-thread fail-safe.
    """
    env = dict(os.environ, **extra)
    if sys.platform == "darwin":
        env["TALOS_REALTIME"] = "1"
    return env


def assert_realtime(test, launcher_output):
    """Fail a macOS run whose nodes silently fell back to timeshare."""
    if sys.platform != "darwin":
        return
    test.assertNotIn("talos: realtime scheduling incomplete", launcher_output)


def merge_spans(spans):
    """`spans` ((start, end) pairs) sorted, with overlapping or touching
    spans joined; empty spans dropped."""
    merged = []
    for start, end in sorted(s for s in spans if s[1] > s[0]):
        if merged and start <= merged[-1][1]:
            merged[-1] = (merged[-1][0], max(merged[-1][1], end))
        else:
            merged.append((start, end))
    return merged


def intersect_spans(a, b):
    """The spans covered by both `a` and `b`, merged."""
    a, b = merge_spans(a), merge_spans(b)
    both = []
    i = j = 0
    while i < len(a) and j < len(b):
        start, end = max(a[i][0], b[j][0]), min(a[i][1], b[j][1])
        if start < end:
            both.append((start, end))
        if a[i][1] < b[j][1]:
            i += 1
        else:
            j += 1
    return both


def subtract_spans(spans, cut):
    """`spans` less every span of `cut`, merged."""
    out = []
    cut = merge_spans(cut)
    for start, end in merge_spans(spans):
        for x, y in cut:
            if y <= start or x >= end:
                continue
            if x > start:
                out.append((start, x))
            start = max(start, y)
        if start < end:
            out.append((start, end))
    return out


def overlap(start, end, spans):
    """How much of [start, end] the merged `spans` cover."""
    return sum(max(0.0, min(end, y) - max(start, x)) for x, y in spans)


def _time_constraint_self(period_ns):
    """Put the calling thread in macOS's time-constraint band with a control
    loop's parameters for `period_ns` (talOS/process/process.cc PolicyFor
    and SetThreadPolicy: computation half the period, clamped to [50 us,
    50 ms], constraint the period, preemptible), through libSystem with
    ctypes: the harness links no product code. Returns (granted, how): the
    policy is read back, so a refusal, a silent default or a policy other
    than the one asked for is not granted."""
    libc = ctypes.CDLL("/usr/lib/libSystem.B.dylib")

    class Timebase(ctypes.Structure):
        _fields_ = [("numer", ctypes.c_uint32), ("denom", ctypes.c_uint32)]

    class TimeConstraint(ctypes.Structure):  # thread_time_constraint_policy
        _fields_ = [("period", ctypes.c_uint32),
                    ("computation", ctypes.c_uint32),
                    ("constraint", ctypes.c_uint32),
                    ("preemptible", ctypes.c_int)]

    time_constraint_policy = 2  # THREAD_TIME_CONSTRAINT_POLICY
    count = ctypes.sizeof(TimeConstraint) // 4  # ..._POLICY_COUNT
    timebase = Timebase()
    if libc.mach_timebase_info(ctypes.byref(timebase)) != 0 or not timebase.numer:
        return False, "refused (no mach timebase)"

    def to_abs(ns):
        return min(ns * timebase.denom // timebase.numer, 0xFFFFFFFF)

    computation = min(max(period_ns // 2, 50_000), 50_000_000)
    policy = TimeConstraint(to_abs(period_ns), to_abs(computation),
                            to_abs(max(period_ns, computation)), 1)
    libc.pthread_self.restype = ctypes.c_void_p
    libc.pthread_mach_thread_np.argtypes = [ctypes.c_void_p]
    libc.pthread_mach_thread_np.restype = ctypes.c_uint32
    libc.thread_policy_set.argtypes = [ctypes.c_uint32, ctypes.c_int,
                                       ctypes.c_void_p, ctypes.c_uint32]
    libc.thread_policy_get.argtypes = [
        ctypes.c_uint32, ctypes.c_int, ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_uint32), ctypes.POINTER(ctypes.c_int)]
    port = libc.pthread_mach_thread_np(libc.pthread_self())
    result = libc.thread_policy_set(port, time_constraint_policy,
                                    ctypes.byref(policy), count)
    if result != 0:
        return False, f"refused (thread_policy_set: kern_return {result})"
    got = TimeConstraint()
    got_count = ctypes.c_uint32(count)
    # In and out: FALSE asks for the thread's own policy (TRUE asks for the
    # default and stays TRUE); the kernel sets it TRUE if the thread has no
    # policy of its own (process.cc HasTimeConstraint reads it the same way).
    get_default = ctypes.c_int(0)
    result = libc.thread_policy_get(port, time_constraint_policy,
                                    ctypes.byref(got), ctypes.byref(got_count),
                                    ctypes.byref(get_default))
    if result != 0 or get_default.value:
        return False, (f"refused (thread_policy_get: kern_return {result}, "
                       f"default {get_default.value})")
    asked = (policy.period, policy.computation, policy.constraint)
    read = (got.period, got.computation, got.constraint)
    if read != asked:
        return False, (f"refused (read back period, computation, constraint "
                       f"{read} for {asked} asked, in mach time units)")
    return True, (f"time-constraint (period {period_ns / 1e6:g} ms, "
                  f"computation {computation / 1e6:g} ms)")


def _default_class(_period_ns):
    return True, "default class"


class HostProbe:
    """A harness thread that measures whether the host let it run.

    It sleeps `period_s` in a loop, stamps each wake with the node clock
    (the clock the event logs carry), and records each span in which a wake
    came more than `stall_ms` late: from when the wake was due to when it
    ran. On macOS it first puts itself in the time-constraint band with a
    control loop's parameters (the band the graph's loops run in, so a
    timeshare stall that realtime nodes ride through is not taken for a
    host freeze); on Linux it runs at the default class, as nodes do under
    --sim there.

    It is qualified only if it got its scheduling class and took at least
    half the wakes its run should have; an unqualified probe excuses
    nothing (HostFreezes). `clock_ns`, `pause_s` and `scheduling` replace
    the clock, the sleep and the class request (for its own test).
    """

    def __init__(self, period_s=0.001, stall_ms=10.0, clock_ns=node_clock_ns,
                 pause_s=time.sleep, scheduling=None):
        self.period_ns = round(period_s * 1e9)
        self.stall_ms = stall_ms
        self._clock_ns = clock_ns
        self._pause_s = pause_s
        if scheduling is None:
            scheduling = (_time_constraint_self if sys.platform == "darwin"
                          else _default_class)
        self._scheduling = scheduling
        self.stopping = threading.Event()  # set by stop(), after its clock read
        self._ready = threading.Event()
        self._thread = None
        self._started_ns = self._stopped_ns = None
        self.granted = False
        self.scheduling = "not started"
        self.wakes = 0
        self.stalls = []  # (due_ns, ran_ns)

    def start(self):
        """Starts the thread; returns once it has asked for its class."""
        self._started_ns = self._clock_ns()
        self._thread = threading.Thread(target=self._run, name="host_probe",
                                        daemon=True)
        self._thread.start()
        self._ready.wait(timeout=10)  # bounds a hang only

    def _run(self):
        try:
            self.granted, self.scheduling = self._scheduling(self.period_ns)
        except Exception as error:  # noqa: BLE001 (any failure: unqualified)
            self.granted, self.scheduling = False, f"refused ({error})"
        finally:
            self._ready.set()
        stall_ns = self.stall_ms * 1e6
        previous = self._clock_ns()
        while True:
            self._pause_s(self.period_ns / 1e9)
            if self.stopping.is_set():
                break
            now = self._clock_ns()
            due = previous + self.period_ns
            if now - due > stall_ns:
                self.stalls.append((due, now))
            self.wakes += 1
            previous = now

    def stop(self):
        """Stops the thread; returns its stall spans [(due_ns, ran_ns)]."""
        if self._thread is not None and self._stopped_ns is None:
            self._stopped_ns = self._clock_ns()
            self.stopping.set()
            self._thread.join(timeout=10)  # bounds a hang only
        return list(self.stalls)

    @property
    def expected_wakes(self):
        if self._started_ns is None or self._stopped_ns is None:
            return 0
        return (self._stopped_ns - self._started_ns) // self.period_ns

    @property
    def qualified(self):
        """Granted its class and took at least half its run's wakes."""
        return (self.granted and self.wakes > 0 and
                2 * self.wakes >= self.expected_wakes)

    def summary(self):
        longest = max(((b - a) / 1e6 for a, b in self.stalls), default=0.0)
        verdict = ("qualified" if self.qualified
                   else "NOT qualified, so it excuses nothing")
        return (f"host probe: {self.scheduling}; {self.wakes} wakes of "
                f"{self.expected_wakes} expected at {self.period_ns / 1e6:g} ms; "
                f"{len(self.stalls)} stalls over {self.stall_ms:g} ms, longest "
                f"{longest:.1f} ms; {verdict}")


class Gap(NamedTuple):
    """A span over its limit, and how much of it the host explains."""
    what: str
    start_ms: float
    end_ms: float
    limit_ms: float
    residual_ms: float  # the span less the frozen time inside it
    host_explained: bool
    probe: list  # probe stalls overlapping the span
    silences: list  # graph silences overlapping the span

    def describe(self):
        def spans(items):
            return ", ".join(f"[{a:.1f}, {b:.1f}]" for a, b in items) or "none"
        return (f"{self.what}: {self.end_ms - self.start_ms:.1f} ms "
                f"[{self.start_ms:.1f}, {self.end_ms:.1f}] over its "
                f"{self.limit_ms:.1f} ms limit, {self.residual_ms:.1f} ms of it "
                f"outside frozen time; probe stalls {spans(self.probe)}; "
                f"graph silences {spans(self.silences)}")


class HostFreezes:
    """Attributes a span over its limit to the host only where both the
    probe and the graph stopped.

    Frozen time is the intersection of the probe's stalls and the graph's
    silences: the harness's own probe thread and every member of the graph
    stopped together. Neither alone is enough: the probe can be held by the
    harness itself (its interpreter lock), and a graph-wide silence alone
    could be a product defect blocking every process through something they
    share, which is what the soak exists to catch. A span over its limit is
    host-explained only if it is within the limit once the frozen time
    inside it is taken out; with an unqualified probe no time is frozen, and
    every such span is a product failure (fail closed). Spans are
    (start_ms, end_ms) on one time base.

    Host-explained means only that the probe and the whole graph stopped
    together. A product defect that exhausts the host itself (a leak driving
    it into paging, realtime loops overrunning a small VM where the probe
    shares their band, a restart storm saturating every core) stalls both and
    is host-explained too, so the soak still fails on every host-explained
    span; telling the two apart would need a third witness per frozen span
    (the graph's CPU time did not advance, free memory was not low).
    """

    def __init__(self, probe_stalls, silences, qualified):
        self.qualified = qualified
        self.probe_stalls = merge_spans(probe_stalls)
        self.silences = merge_spans(silences)
        self.frozen = (intersect_spans(self.probe_stalls, self.silences)
                       if qualified else [])
        self.product = []  # Gaps the host does not explain
        self.excused = []  # host-explained Gaps

    def judge(self, what, start_ms, end_ms, limit_ms):
        """None if [start_ms, end_ms] is within `limit_ms`; otherwise its Gap,
        recorded as a product failure or as host-explained."""
        if end_ms - start_ms <= limit_ms:
            return None

        def touching(spans):
            return [(a, b) for a, b in spans if a < end_ms and b > start_ms]

        residual = end_ms - start_ms - overlap(start_ms, end_ms, self.frozen)
        gap = Gap(what, start_ms, end_ms, limit_ms, residual,
                  self.qualified and residual <= limit_ms,
                  touching(self.probe_stalls), touching(self.silences))
        (self.excused if gap.host_explained else self.product).append(gap)
        return gap

    def product_failure(self, gaps):
        """The failure message for `gaps`, judged as the product's."""
        why = ("" if self.qualified else
               "the host probe is not qualified, so no time counts as frozen; ")
        return (f"{len(gaps)} span(s) over their limit ({why}judged as the "
                "product's):\n  " + "\n  ".join(g.describe() for g in gaps))

    def host_failure(self):
        """None, or the [HOST_UNQUALIFIED] message naming every excused Gap."""
        if not self.excused:
            return None
        return ("[HOST_UNQUALIFIED] host unqualified: every other check passed, "
                f"but {len(self.excused)} span(s) went over their limit only "
                "while the whole graph and the harness's probe stopped "
                "together (a host freeze, or a defect exhausting the host: "
                "not told apart), each within its limit once that frozen time "
                "is taken out:\n  " + "\n  ".join(g.describe()
                                                  for g in self.excused))


def load_config(config):
    """(robot table, {subsystem name: its file}) of a config with one include.

    A config's [robot] keys override its include's, and its [[subsystems]]
    entries replace the included entry of the same name (talOS/configuration).
    """
    document = tomllib.loads(config.read_text())
    robot = {}
    files = {}
    layers = [(config, document)]
    if "include" in document:
        included = config.parent / document["include"]
        layers.insert(0, (included, tomllib.loads(included.read_text())))
    for path, layer in layers:
        robot.update(layer.get("robot", {}))
        for entry in layer.get("subsystems", []):
            if "path" in entry:
                files[entry["name"]] = path.parent / entry["path"]
    return robot, files


def device_layout(config):
    """Mirror the config's documented sorted logical-ID and motor-bit order.

    Supports single-level `include` and `[[subsystems]]` path overrides via
    `load_config()` (sufficient for `robot_soak.toml`; does not resolve
    subsystem `defaults` chains or inline `[subsystems.<name>]` tables).
    """
    _, subsystem_files = load_config(config)
    devices = []
    for sub_name, sub_path in subsystem_files.items():
        document = tomllib.loads(sub_path.read_text())
        for kind in ("motors", "sensors", "digital_inputs", "digital_outputs",
                     "analog_inputs", "encoders", "pwm_outputs"):
            devices.extend((sub_name, name, kind)
                           for name in document.get(kind, {}))
    return [(i, *device) for i, device in enumerate(sorted(devices), 1)]
