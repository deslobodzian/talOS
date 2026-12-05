"""Test-only harness support for telling a host's stall from the product's.

A long simulation test (the bench soak, docs/TESTING.md §6.7) judges span
bounds such as an owner's request gaps on a host that can stop some or all of
its processes. This module reads what such a test prints beside a span over
its limit from its session's event logs (each member's late timers and
silences), and runs ProcessSampler, a harness thread that records each
member's CPU time and page-ins. No node, launcher or robot code uses it
(talOS/launcher/README.md, "Host stalls in a long test").
"""

from array import array
import bisect
import ctypes
import os
from pathlib import Path
import re
import sys
import threading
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
