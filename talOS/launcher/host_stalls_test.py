"""Tests of what a long simulation test reads to tell a host's stall from
the product's (host_stalls; docs/TESTING.md §6.7).

The bench soak judges the bridge's owner timeout across kills and stalls
(REQ-SAFE-31's composition evidence) on hosts that can stop some or all of
the graph, and prints who stalled across each gap over its limit. The event
logs are written here, as small .tlog files in a temporary directory: no
thread, process or clock.
"""

from pathlib import Path
import tempfile
import unittest

from talOS.launcher import host_stalls
from talOS.launcher import tlog_read

# EventKind GAP (talOS/events/context.h), pinned here rather than read from
# host_stalls, so a wrong kind there is a wrong silence here.
GAP_KIND = 10
GAP_SOURCE_ID = 0xFFFF  # talOS/events/log/format.h
GAP_RECORD_BYTES = 64  # format.h GapRecord
BASE_NS = 7_000_000_000  # a node clock origin far from 0
TIMER_SOURCE_ID = 1


def tlog(process, records, timer_period_ms=None):
    """A version-8 .tlog (format.h through tlog_read's structs, no schema)
    holding `records`, (kind, event_ms, now_ms) from BASE_NS, with one
    manifest entry, a timer of `timer_period_ms`, when one is given."""
    entries = b""
    if timer_period_ms is not None:
        entries = tlog_read.ENTRY.pack(
            TIMER_SOURCE_ID, tlog_read.TIMER, 0, 0, 1,
            round(timer_period_ms * 1_000_000), 0,
            process.encode().ljust(64, b"\0"), 0, 0, 0)
    out = bytearray(tlog_read.FILE.pack(
        b"TALOSLOG", tlog_read.VERSIONS[-1], tlog_read.FILE.size, 0, BASE_NS,
        0, 1 if entries else 0, 0, process.encode().ljust(64, b"\0"), 0))
    out += entries
    for index, (kind, event_ms, now_ms) in enumerate(records):
        payload = bytes(GAP_RECORD_BYTES if kind == GAP_KIND else 0)
        out += tlog_read.RECORD.pack(
            tlog_read.RECORD_MAGIC, kind,
            GAP_SOURCE_ID if kind == GAP_KIND else TIMER_SOURCE_ID, index,
            round(BASE_NS + event_ms * 1_000_000),
            round(BASE_NS + now_ms * 1_000_000),
            0, 0, 0, len(payload), 0, len(payload))
        out += payload
    return bytes(out)


def ticks(first_ms, last_ms, every_ms):
    """On-time TIMER records."""
    return [(tlog_read.TIMER, t, t) for t in range(first_ms, last_ms + 1, every_ms)]


def load(logs):
    """host_stalls.load_logs of {file name: (records, timer period or
    None)}, written into a temporary session directory."""
    with tempfile.TemporaryDirectory() as work:
        session = Path(work)
        for name, (records, period) in logs.items():
            (session / name).write_bytes(tlog(name.split(".")[0], records, period))
        return host_stalls.load_logs(session)


class StallsTest(unittest.TestCase):
    """host_stalls.stalls on one session: what counts as a member not
    running when it should have."""

    # REQ-SAFE-31: a late timer is its member's stall from deadline to
    # start (at the threshold included); a span with no record counts only
    # past when the member was due, so a 20 ms node between ticks, a lost
    # (GAP) span and the time between two runs are no stall.
    def test_stalls_are_late_timers_and_silences_past_due(self):
        logs = load({
            # 5 ms owner: its tick due at 105 starts at 140 (35 ms late),
            # the one due at 210 at 220 (exactly 10), the one due at 230 at
            # 239.9 (under 10).
            "owner.tlog": (ticks(0, 100, 5) + [(tlog_read.TIMER, 105, 140)]
                           + ticks(145, 205, 5) + [(tlog_read.TIMER, 210, 220)]
                           + ticks(225, 225, 5) + [(tlog_read.TIMER, 230, 239.9)]
                           + ticks(245, 300, 5), 5),
            # killed at 300, restarted at 400: no silence between runs.
            "owner.restart1.tlog": (ticks(400, 450, 5), 5),
            # 20 ms node on time throughout.
            "slow.tlog": (ticks(0, 400, 20), 20),
            # 10 ms node that lost its records 100-160 (a GAP record).
            "lossy.tlog": (ticks(0, 100, 10) + [(GAP_KIND, 102, 160)]
                           + ticks(160, 200, 10), 10),
            # no timer (the bridge): silent 50-90, due at once.
            "bridge.tlog": ([(tlog_read.SEND, t, t)
                             for t in [*range(0, 51, 5), *range(90, 200, 5)]],
                            None),
        })
        found = host_stalls.stalls(logs, BASE_NS, 10.0)
        self.assertEqual([tuple(s) for s in found], [
            ("bridge", "silent", 50.0, 90.0),
            ("owner", "timer", 105.0, 140.0),
            ("owner", "silent", 105.0, 140.0),
            ("owner", "timer", 210.0, 220.0),
        ])


class ProcStatTest(unittest.TestCase):
    # The process sampler's Linux reader: major faults counted from after
    # the command's last ')', since a command may hold spaces and
    # parentheses; CPU time and run delay from schedstat.
    def test_fields_counted_after_the_command(self):
        stat = (b"4242 (py thon) (x)) S 1 4242 4242 0 -1 4194560 120 0 "
                b"7 0 250 50 0 0 20 0 3 0 100 0 0\n")
        schedstat = b"123456 789000 42\n"
        self.assertEqual(host_stalls.parse_proc_stat(stat, schedstat),
                         (123456, 7, 789000))


if __name__ == "__main__":
    unittest.main()
