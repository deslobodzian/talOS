"""Tests of what a long simulation test reads to tell a host's stall from
the product's (host_stalls; talOS/process/host_qualification.h).

The bench soak judges the bridge's owner timeout across kills and stalls
(REQ-SAFE-31's composition evidence) on hosts that can stop some or all of
the graph. These tests try to get a product failure past its host
attribution (HostFreezes): a span over its limit is host-explained only
where the harness's probe and every graph member stopped together, and even
then the soak fails as [HOST_UNQUALIFIED]. The event logs are written here,
as small .tlog files in a temporary directory: no thread, process or clock.
"""

from pathlib import Path
import tempfile
import unittest

from talOS.launcher import host_stalls
from talOS.launcher import tlog_read

LIMIT_MS = 50.0  # the bench owners' owner timeout (soak_test.py)


def freezes(probe, silences, qualified=True):
    return host_stalls.HostFreezes(probe, silences, qualified)


class HostFreezesTest(unittest.TestCase):
    # REQ-SAFE-31: a gap the host froze through is reported
    # distinctly, as [HOST_UNQUALIFIED], never as a pass.
    def test_gap_covered_by_frozen_time_is_host_explained(self):
        host = freezes([(100.0, 162.0)], [(101.0, 161.0)])
        gap = host.judge("swerve_module request gap", 100.0, 165.0, LIMIT_MS)
        self.assertTrue(gap.host_explained, gap)
        self.assertAlmostEqual(gap.residual_ms, 5.0)
        self.assertEqual(host.product, [])
        message = host.host_failure()
        self.assertTrue(message.startswith("[HOST_UNQUALIFIED]"), message)
        self.assertIn("[101.0, 161.0]", message)

    # REQ-SAFE-31: the probe alone (the harness held, the
    # graph running) excuses nothing.
    def test_probe_stall_without_graph_silence_is_product(self):
        host = freezes([(100.0, 165.0)], [])
        gap = host.judge("motor request gap", 100.0, 165.0, LIMIT_MS)
        self.assertFalse(gap.host_explained, gap)
        self.assertEqual(host.product, [gap])
        self.assertIsNone(host.host_failure())

    # REQ-SAFE-31: a graph-wide silence the probe ran through
    # (something the members share blocked them) excuses nothing.
    def test_graph_silence_without_probe_stall_is_product(self):
        host = freezes([], [(100.0, 165.0)])
        gap = host.judge("motor request gap", 100.0, 165.0, LIMIT_MS)
        self.assertFalse(gap.host_explained, gap)
        self.assertEqual(host.product, [gap])

    # REQ-SAFE-31: only the frozen part is taken out; what remains is
    # still judged against the limit.
    def test_partial_freeze_leaving_residual_over_limit_is_product(self):
        host = freezes([(120.0, 135.0)], [(118.0, 136.0)])
        gap = host.judge("python_motor request gap", 100.0, 170.0, LIMIT_MS)
        self.assertAlmostEqual(gap.residual_ms, 55.0)
        self.assertFalse(gap.host_explained, gap)

    # REQ-SAFE-31: an unqualified probe (refused its class,
    # or starved) leaves no time frozen: fail closed.
    def test_unqualified_probe_excuses_nothing(self):
        host = freezes([(100.0, 165.0)], [(100.0, 165.0)], qualified=False)
        gap = host.judge("swerve_module request gap", 100.0, 165.0, LIMIT_MS)
        self.assertFalse(gap.host_explained, gap)
        self.assertIn("not qualified", host.product_failure(host.product))
        self.assertIsNone(host.host_failure())

    # REQ-SAFE-31: two freezes inside one gap both count.
    def test_two_disjoint_freezes_in_one_gap_both_count(self):
        probe = [(110.0, 140.0), (150.0, 180.0)]
        host = freezes(probe, [(105.0, 145.0), (148.0, 185.0)])
        gap = host.judge("swerve_module request gap", 100.0, 200.0, LIMIT_MS)
        self.assertAlmostEqual(gap.residual_ms, 40.0)
        self.assertTrue(gap.host_explained, gap)

    # REQ-SAFE-31: a freeze reaching just into the gap's edge counts only
    # for the part inside the gap.
    def test_freeze_at_gap_edge_counts_only_inside_the_gap(self):
        host = freezes([(40.0, 105.0)], [(40.0, 105.0)])
        gap = host.judge("motor request gap", 100.0, 160.0, LIMIT_MS)
        self.assertAlmostEqual(gap.residual_ms, 55.0)
        self.assertFalse(gap.host_explained, gap)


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


class GraphSilencesTest(unittest.TestCase):
    """graph_silences on two members' logs. `a` runs 0-100 ms, loses its
    records from 102 ms until capture resumes at 160 ms (one GAP record),
    runs to 200 ms, then nothing until 300-400 ms; `b` runs only 200-250 ms.
    The one span nobody recorded is 250-300 ms."""

    # REQ-SAFE-31: graph silence is what the soak may excuse
    # (with a probe stall); it must be a span no member recorded, never one
    # a member was active in or lost its records in.
    def test_silence_is_only_a_span_no_member_recorded(self):
        a = (ticks(0, 100, 2) + [(GAP_KIND, 102, 160)] + ticks(162, 200, 2)
             + ticks(300, 400, 2))
        b = ticks(200, 250, 2)
        logs = load({"a.tlog": (a, None), "b.tlog": (b, None)})
        silences = host_stalls.graph_silences(logs, BASE_NS, 10.0)
        # Not 100-160 (a GAP's span: records were made and lost), not
        # 200-250 (b alone recorded), and 250-300 (nobody did).
        self.assertEqual(silences, [(250.0, 300.0)])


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


class OverrunThroughFreezeTest(unittest.TestCase):
    # REQ-SAFE-31, known behaviour, not a goal: an owner whose own update()
    # hung through a host freeze is host-explained, though its gap is the
    # product's. The scheduler re-arms the next tick before it dispatches
    # one, and the event log records when a handler starts, not when it
    # returns, so the hung owner's logs read exactly as a frozen owner's:
    # its next tick due at 105 starts at 165, and nobody records anything
    # meanwhile. The soak still fails such a run, as [HOST_UNQUALIFIED].
    def test_owner_hung_through_a_freeze_is_host_explained_known_limit(self):
        logs = load({
            # update() at 100 hangs until 165 (a product overrun).
            "owner.tlog": (ticks(0, 100, 5) + [(tlog_read.TIMER, 105, 165)]
                           + ticks(170, 300, 5), 5),
            # the host froze every other member, and the probe, 101-161.
            "peer.tlog": (ticks(0, 100, 5) + ticks(165, 300, 5), 5),
        })
        silences = host_stalls.graph_silences(logs, BASE_NS, 10.0)
        self.assertEqual(silences, [(100.0, 165.0)])
        host = freezes([(101.0, 161.0)], silences)
        gap = host.judge("owner request gap", 100.0, 165.0, LIMIT_MS)
        self.assertTrue(gap.host_explained, gap)
        self.assertTrue(host.host_failure().startswith("[HOST_UNQUALIFIED]"))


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
