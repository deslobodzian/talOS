"""Test-only harness support for telling a host's stall from the product's.

A long simulation test (the bench soak, talOS/process/host_qualification.h) judges span
bounds such as an owner's request gaps on a host that can stop some or all of
its processes. This module reads what such a test needs from its session's
event logs (each member's late timers and silences, the whole graph's
silences), runs the harness threads that watch the host (HostProbe, which
measures whether the host let a thread run, and ProcessSampler, which records
each member's CPU time and page-ins), and holds the rule that attributes a
span over its limit to the host (HostFreezes). No node, launcher or robot
code uses it (talOS/launcher/README.md, "Host stalls in a long test").
"""

from array import array
import bisect
import ctypes
import os
from pathlib import Path
import re
import sys
import threading
import time
from typing import NamedTuple

from talOS.launcher.tlog_read import (
    ENTRY,
    TIMER,
    iter_tlog_records,
    node_clock_ns,
    read_tlog_header,
)

# A GAP record's kind (talOS/events/context.h EventKind::GAP): its event
# time is the earliest a dropped record named, its now when capture resumed.
_GAP = 10

# A member's event log: <name>[.restart<k>][.segment<j>].tlog
# (talOS/launcher/README.md).
_RUN_LOG = re.compile(r"([a-z][a-z0-9_]*)(?:\.restart(\d+))?(?:\.segment\d+)?\.tlog")


class TlogFile(NamedTuple):
    """One event log's record headers, read once."""
    path: Path
    member: str  # the node's name from the file name, or None
    run: int  # its restart number (0: the first run)
    timer_periods_ns: frozenset  # its periodic timers' periods
    kinds: array  # each record's kind
    events: array  # each record's event time (a TIMER's deadline), ns
    nows: array  # each record's now (when its process read its clock), ns


def load_logs(logs):
    """[TlogFile] of `logs`: a session directory (every *.tlog in it) or
    log files. Walks version 7 and 8 record headers only (events/log/
    format.h); payload decoding remains log_dump's job. A file whose header
    is incomplete is skipped and a truncated or damaged tail ends a file (as
    a SIGKILLed node leaves them), as log_dump does."""
    if isinstance(logs, Path) and logs.is_dir():
        logs = sorted(logs.glob("*.tlog"))
    loaded = []
    for path in logs:
        with path.open("rb") as stream:
            try:
                header_bytes, _, count, _, schema_bytes = read_tlog_header(
                    stream, path)
            except ValueError:
                continue
            manifest = stream.read(ENTRY.size * count)
            periods = set()
            for index in range(len(manifest) // ENTRY.size):
                _, kind, _, _, _, period, *_ = ENTRY.unpack_from(
                    manifest, index * ENTRY.size)
                if kind == TIMER and period > 0:
                    periods.add(period)
            stream.seek(header_bytes + ENTRY.size * count + schema_bytes)
            kinds, events, nows = array("H"), array("q"), array("q")
            for kind, _, event, now in iter_tlog_records(
                    stream, path, allow_truncated=True):
                kinds.append(kind)
                events.append(event)
                nows.append(now)
        match = _RUN_LOG.fullmatch(path.name)
        loaded.append(TlogFile(
            path, match and match.group(1),
            int(match.group(2) or 0) if match else 0,
            frozenset(periods), kinds, events, nows))
    return loaded


def origin_ns(files):
    """log_dump's origin of `files` (TlogFile): the earliest record's event
    time, None when they hold no record. A GAP record (version 8) counts
    like any record: its event time is the earliest a dropped record named.
    On macOS the node clock is MONOTONIC_RAW, not steady_clock."""
    return min((min(f.events) for f in files if f.events), default=None)


def _lost(file):
    """The spans `file`'s GAP records name: records made there and lost."""
    return [(event, now) for kind, event, now in
            zip(file.kinds, file.events, file.nows) if kind == _GAP]


def graph_silences(files, baseline_ns, min_ms):
    """[(start_ms, end_ms)] from `baseline_ns`: every span longer than
    `min_ms` in which none of `files` (every member's event logs, every run
    and segment) holds a record.

    A record marks the instant its process sampled its clock (its now; a
    TIMER's event time is a deadline, which a frozen process passes without
    running). A GAP record's span, from the earliest dropped record to the
    resumption, counts as activity: records were made there and lost, so it
    is never silence.
    """
    stamps = array("q")
    lost = []
    for file in files:
        stamps.extend(file.nows)
        lost += _lost(file)
    ordered = sorted(stamps)
    floor = min_ms * 1e6
    silent = [(a, b) for a, b in zip(ordered, ordered[1:]) if b - a > floor]
    silent = subtract_spans(silent, lost)
    return [((a - baseline_ns) / 1e6, (b - baseline_ns) / 1e6)
            for a, b in silent if b - a > floor]


class Stall(NamedTuple):
    """A span in which one member of the graph did not run when it should
    have, in ms from the session's log origin."""
    member: str  # its log stem: the node's name
    kind: str  # "timer": a timer dispatched late; "silent": no record
    start_ms: float  # the timer's deadline, or when the member was next due
    end_ms: float  # when the timer started, or the member's next record

    def describe(self):
        what = "timer late" if self.kind == "timer" else "silent"
        return (f"{self.member} {what} [{self.start_ms:.1f}, {self.end_ms:.1f}] "
                f"{self.end_ms - self.start_ms:.1f} ms")


def stalls(files, baseline_ns, min_ms):
    """Every Stall of at least `min_ms` in `files` (TlogFile), by start: each
    timer that started at least `min_ms` after its deadline (a TIMER
    record's event time is the deadline, its now the start), as the span
    from deadline to start; and each span longer than `min_ms` within one
    run of a member (its restart's logs and their segments together) in
    which it recorded nothing although it was due to. A member is due one
    shortest timer period after its last record, and at once if it has no
    timer (as the bridge, which runs on what it receives), so a 20 ms node
    between its ticks is not silent, while any silence of a timerless member
    longer than `min_ms` is. A GAP record's span (records made and lost) is
    never silence, and neither is the time between two runs (a kill, then a
    restart). Files whose name is no member's run log are skipped."""
    runs = {}
    for file in files:
        if file.member is not None:
            runs.setdefault((file.member, file.run), []).append(file)
    floor_ns = min_ms * 1e6
    found = []

    def add(member, kind, start_ns, end_ns):
        found.append(Stall(member, kind, (start_ns - baseline_ns) / 1e6,
                           (end_ns - baseline_ns) / 1e6))

    for (member, _), run in runs.items():
        due_ns = min((p for f in run for p in f.timer_periods_ns), default=0)
        lost = merge_spans(span for f in run for span in _lost(f))
        nows = sorted(now for f in run for now in f.nows)
        for file in run:
            for kind, event, now in zip(file.kinds, file.events, file.nows):
                if kind == TIMER and now - event >= floor_ns:
                    add(member, "timer", event, now)
        quiet = [(a + due_ns, b) for a, b in zip(nows, nows[1:])
                 if b - a - due_ns > floor_ns]
        for start, end in subtract_spans(quiet, lost):
            if end - start > floor_ns:
                add(member, "silent", start, end)
    return sorted(found, key=lambda s: (s.start_ms, s.member))


def overlapping(spans, start_ms, end_ms):
    """The items of `spans` (each with start_ms and end_ms, or a pair)
    that overlap [start_ms, end_ms]."""
    def bounds(item):
        return (item.start_ms, item.end_ms) if hasattr(item, "start_ms") else item
    return [s for s in spans
            if bounds(s)[0] < end_ms and bounds(s)[1] > start_ms]


def gateway_ticks(states, period_ms):
    """[(received_ms, late_ms)] from the bridge's States [(received_ms,
    sample_time_us, sequence)] in order: how late each State was sampled
    after the one before it, on the gateway's clock, beyond `period_ms` for
    each sequence step between them (the sim gateway samples one State per
    tick, so this is its tick's lateness however late the bridge read it)."""
    ticks = []
    for (_, sample0, seq0), (received, sample, seq) in zip(states, states[1:]):
        if seq <= seq0:
            continue  # a repeat, or a new gateway boot
        ticks.append((received, (sample - sample0) / 1e3 - period_ms * (seq - seq0)))
    return ticks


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
    (the graph's CPU time did not advance, free memory was not low). Nor
    does it separate a freeze from a product overrun concurrent with one: an
    owner whose own handler runs long through the frozen time records
    nothing until it returns, as a frozen owner does, because the event log
    records when a handler starts and not when it returns.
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
                "together (a host freeze, a defect exhausting the host, or an "
                "overrun concurrent with a freeze: not told apart), each "
                "within its limit once that frozen time is taken out:\n  "
                + "\n  ".join(g.describe() for g in self.excused))


def parse_proc_stat(stat, schedstat):
    """(cpu_ns, pageins, run_delay_ns) of a process: the major faults
    (majflt) of its /proc/<pid>/stat line, and from its schedstat line the
    time it ran on a CPU and its run delay (time runnable but not running),
    both in nanoseconds (stat's utime and stime count 10 ms clock ticks, too
    coarse for a 50 ms gap)."""
    # The command sits in parentheses and may hold spaces or ')', so the
    # fields are counted from after its last ')': field 3 (state) is first.
    majflt = int(stat[stat.rindex(b")") + 2:].split()[9])
    ran, delay = schedstat.split()[:2]
    return int(ran), majflt, int(delay)


class _LinuxProcessReader:
    """Reads parse_proc_stat's values of a pid, keeping its two /proc files
    open: a pread from offset 0 regenerates them, at a fraction of an open's
    cost."""

    def __init__(self, proc="/proc"):
        self._proc = proc
        self._open = {}  # pid: (stat fd, schedstat fd)

    def __call__(self, pid):
        fds = self._open.get(pid)
        if fds is None:
            stat = os.open(f"{self._proc}/{pid}/stat", os.O_RDONLY)
            try:
                fds = (stat, os.open(f"{self._proc}/{pid}/schedstat", os.O_RDONLY))
            except OSError:
                os.close(stat)
                raise
            self._open[pid] = fds
        try:
            return parse_proc_stat(os.pread(fds[0], 4096, 0),
                                   os.pread(fds[1], 256, 0))
        except (OSError, ValueError, IndexError):
            self.forget(pid)
            raise

    def forget(self, pid):
        for fd in self._open.pop(pid, ()):
            os.close(fd)

    def close(self):
        for pid in list(self._open):
            self.forget(pid)


class _RusageInfoV0(ctypes.Structure):  # <sys/resource.h> rusage_info_v0
    _fields_ = [("ri_uuid", ctypes.c_uint8 * 16),
                ("ri_user_time", ctypes.c_uint64),
                ("ri_system_time", ctypes.c_uint64),
                ("ri_pkg_idle_wkups", ctypes.c_uint64),
                ("ri_interrupt_wkups", ctypes.c_uint64),
                ("ri_pageins", ctypes.c_uint64),
                ("ri_wired_size", ctypes.c_uint64),
                ("ri_resident_size", ctypes.c_uint64),
                ("ri_phys_footprint", ctypes.c_uint64),
                ("ri_proc_start_abstime", ctypes.c_uint64),
                ("ri_proc_exit_abstime", ctypes.c_uint64)]


def _darwin_process_reader():
    """A reader of (cpu_ns, pageins, None) of a pid through libproc's
    proc_pid_rusage (RUSAGE_INFO_V0; a process of the same user needs no
    privilege). Its times are in mach absolute time units, converted with
    the host's timebase. macOS reports no run delay."""
    libc = ctypes.CDLL("/usr/lib/libSystem.B.dylib", use_errno=True)

    class Timebase(ctypes.Structure):
        _fields_ = [("numer", ctypes.c_uint32), ("denom", ctypes.c_uint32)]

    timebase = Timebase()
    if libc.mach_timebase_info(ctypes.byref(timebase)) != 0 or not timebase.denom:
        raise OSError("no mach timebase")
    libc.proc_pid_rusage.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_void_p]

    def read(pid):
        info = _RusageInfoV0()
        if libc.proc_pid_rusage(pid, 0, ctypes.byref(info)) != 0:
            raise ProcessLookupError(pid, os.strerror(ctypes.get_errno()))
        cpu = info.ri_user_time + info.ri_system_time
        return cpu * timebase.numer // timebase.denom, info.ri_pageins, None

    return read


class ProcessSampler:
    """A harness thread that records, every `period_s`, each graph member's
    cumulative CPU time, page-ins and (Linux) run delay, as CSV lines
    `t_ns,member,pid,cpu_ns,pageins,run_delay_ns` (node clock; run delay
    empty on macOS) into `path`. `members` returns {name: pid}; it is called
    again every `refresh_s` and when a pid cannot be read (a restart).

    It only records, for a person reading a failure: whether a member's CPU
    time advanced across a gap, and whether the host was paging, tell a
    stopped host from a busy one. No check reads it."""

    def __init__(self, path, members, period_s, refresh_s=1.0,
                 clock_ns=node_clock_ns):
        self.path = Path(path)
        self.period_s = period_s
        self._members = members
        self._refresh_ns = refresh_s * 1e9
        self._clock_ns = clock_ns
        self._stop = threading.Event()
        self._thread = None
        self.error = None  # why the reader is unavailable, if it is
        self.busy_ns = 0  # time spent sampling, for its cost
        self.samples = 0
        self.first_ns = self.last_ns = None  # the first and last sample's time

    def start(self):
        try:
            self._read = (_darwin_process_reader() if sys.platform == "darwin"
                          else _LinuxProcessReader())
        except (OSError, AttributeError) as error:
            self.error = str(error)
            return
        self._thread = threading.Thread(target=self._run, name="process_sampler",
                                        daemon=True)
        self._thread.start()

    def _run(self):
        pids, refreshed = {}, None
        try:
            with self.path.open("w") as out:
                out.write("t_ns,member,pid,cpu_ns,pageins,run_delay_ns\n")
                while not self._stop.wait(self.period_s):
                    began = self._clock_ns()
                    if self.first_ns is None:
                        self.first_ns = began
                    self.last_ns = began
                    if refreshed is None or began - refreshed > self._refresh_ns:
                        pids, refreshed = self._read_members(), began
                    for name, pid in pids.items():
                        try:
                            cpu, pageins, delay = self._read(pid)
                        except (OSError, ValueError, IndexError):
                            refreshed = None  # gone or restarting: look again
                            continue
                        out.write(f"{began},{name},{pid},{cpu},{pageins},"
                                  f"{'' if delay is None else delay}\n")
                    self.samples += 1
                    self.busy_ns += self._clock_ns() - began
        except OSError as error:
            self.error = f"stopped ({error})"
        finally:
            getattr(self._read, "close", lambda: None)()

    def _read_members(self):
        try:
            return {n: p for n, p in self._members().items() if p > 0}
        except (OSError, ValueError, KeyError):
            return {}

    def stop(self):
        if self._thread is not None:
            self._stop.set()
            self._thread.join(timeout=10)  # bounds a hang only
            self._thread = None

    def summary(self):
        if self.error is not None:
            return f"process sampler: not run ({self.error})"
        # The interval is measured: a timed wait oversleeps on a host that
        # coalesces timers (about 30 ms for 20 ms asked on macOS).
        elapsed_ns = (self.last_ns - self.first_ns) if self.samples > 1 else 0
        interval_ms = elapsed_ns / (self.samples - 1) / 1e6 if elapsed_ns else 0.0
        cost = self.busy_ns / elapsed_ns if elapsed_ns else 0.0
        return (f"process sampler: {self.samples} samples, {interval_ms:.1f} ms "
                f"apart on average ({self.period_s * 1e3:g} ms asked), into "
                f"{self.path.name}, {cost:.2%} of one core")


def read_process_samples(path, baseline_ns):
    """{member: [(t_ms, pid, cpu_ns, pageins, run_delay_ns or None)]} from a
    ProcessSampler's file, in ms from `baseline_ns`."""
    samples = {}
    with Path(path).open() as lines:
        next(lines, None)
        for line in lines:
            t, member, pid, cpu, pageins, delay = line.rstrip("\n").split(",")
            samples.setdefault(member, []).append(
                ((int(t) - baseline_ns) / 1e6, int(pid), int(cpu), int(pageins),
                 int(delay) if delay else None))
    return samples


def process_deltas(samples, start_ms, end_ms):
    """[(member, from_ms, to_ms, cpu_ms, pageins, run_delay_ms or None)]:
    for each member, the change between its last sample at or before
    `start_ms` and its first at or after `end_ms`, both of one pid."""
    deltas = []
    for member, rows in sorted(samples.items()):
        times = [r[0] for r in rows]
        i = bisect.bisect_right(times, start_ms) - 1
        j = bisect.bisect_left(times, end_ms)
        if i < 0 or j >= len(rows) or rows[i][1] != rows[j][1]:
            continue
        a, b = rows[i], rows[j]
        delay = None if a[4] is None or b[4] is None else (b[4] - a[4]) / 1e6
        deltas.append((member, a[0], b[0], (b[2] - a[2]) / 1e6, b[3] - a[3], delay))
    return deltas
