"""Tests of the soak's host attribution (support.HostFreezes, HostProbe,
graph_silences).

The soak judges REQ-SAFE-15's owner timeout and REQ-SAFE-31's restart
evidence on a host that can freeze the whole graph (docs/TESTING.md §6.7).
These tests try to get a product failure past that attribution: a span over
its limit is host-explained only where the harness's probe and every graph
member stopped together, and even then the soak fails as [HOST_UNQUALIFIED].
The probe runs on a clock the test owns, its thread held on a real
semaphore, so no wall-clock time decides a result.
"""

from pathlib import Path
import sys
import tempfile
import threading
import unittest

from talOS.launcher import tlog_read

import support

LIMIT_MS = 50.0  # the bench owners' owner timeout (soak_test.py)


def freezes(probe, silences, qualified=True):
    return support.HostFreezes(probe, silences, qualified)


class HostFreezesTest(unittest.TestCase):
    # REQ-SAFE-15, REQ-SAFE-31: a gap the host froze through is reported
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

    # REQ-SAFE-15, REQ-SAFE-31: the probe alone (the harness held, the
    # graph running) excuses nothing.
    def test_probe_stall_without_graph_silence_is_product(self):
        host = freezes([(100.0, 165.0)], [])
        gap = host.judge("motor request gap", 100.0, 165.0, LIMIT_MS)
        self.assertFalse(gap.host_explained, gap)
        self.assertEqual(host.product, [gap])
        self.assertIsNone(host.host_failure())

    # REQ-SAFE-15, REQ-SAFE-31: a graph-wide silence the probe ran through
    # (something the members share blocked them) excuses nothing.
    def test_graph_silence_without_probe_stall_is_product(self):
        host = freezes([], [(100.0, 165.0)])
        gap = host.judge("motor request gap", 100.0, 165.0, LIMIT_MS)
        self.assertFalse(gap.host_explained, gap)
        self.assertEqual(host.product, [gap])

    # REQ-SAFE-15: only the frozen part is taken out; what remains is
    # still judged against the limit.
    def test_partial_freeze_leaving_residual_over_limit_is_product(self):
        host = freezes([(120.0, 135.0)], [(118.0, 136.0)])
        gap = host.judge("python_motor request gap", 100.0, 170.0, LIMIT_MS)
        self.assertAlmostEqual(gap.residual_ms, 55.0)
        self.assertFalse(gap.host_explained, gap)

    # REQ-SAFE-15, REQ-SAFE-31: an unqualified probe (refused its class,
    # or starved) leaves no time frozen: fail closed.
    def test_unqualified_probe_excuses_nothing(self):
        host = freezes([(100.0, 165.0)], [(100.0, 165.0)], qualified=False)
        gap = host.judge("swerve_module request gap", 100.0, 165.0, LIMIT_MS)
        self.assertFalse(gap.host_explained, gap)
        self.assertIn("not qualified", host.product_failure(host.product))
        self.assertIsNone(host.host_failure())

    # REQ-SAFE-15: two freezes inside one gap both count.
    def test_two_disjoint_freezes_in_one_gap_both_count(self):
        probe = [(110.0, 140.0), (150.0, 180.0)]
        host = freezes(probe, [(105.0, 145.0), (148.0, 185.0)])
        gap = host.judge("swerve_module request gap", 100.0, 200.0, LIMIT_MS)
        self.assertAlmostEqual(gap.residual_ms, 40.0)
        self.assertTrue(gap.host_explained, gap)

    # REQ-SAFE-15: a freeze reaching just into the gap's edge counts only
    # for the part inside the gap.
    def test_freeze_at_gap_edge_counts_only_inside_the_gap(self):
        host = freezes([(40.0, 105.0)], [(40.0, 105.0)])
        gap = host.judge("motor request gap", 100.0, 160.0, LIMIT_MS)
        self.assertAlmostEqual(gap.residual_ms, 55.0)
        self.assertFalse(gap.host_explained, gap)


# EventKind GAP (talOS/events/context.h), pinned here rather than read from
# support, so a wrong kind there is a wrong silence here.
GAP_KIND = 10
GAP_SOURCE_ID = 0xFFFF  # talOS/events/log/format.h
GAP_RECORD_BYTES = 64  # format.h GapRecord
BASE_NS = 7_000_000_000  # a node clock origin far from 0


def tlog(process, records):
    """A version-8 .tlog (format.h through tlog_read's structs: no manifest,
    no schema) holding `records`, (kind, event_ms, now_ms) from BASE_NS."""
    out = bytearray(tlog_read.FILE.pack(
        b"TALOSLOG", tlog_read.VERSIONS[-1], tlog_read.FILE.size, 0, BASE_NS,
        0, 0, 0, process.encode().ljust(64, b"\0"), 0))
    for index, (kind, event_ms, now_ms) in enumerate(records):
        payload = bytes(GAP_RECORD_BYTES if kind == GAP_KIND else 0)
        out += tlog_read.RECORD.pack(
            tlog_read.RECORD_MAGIC, kind,
            GAP_SOURCE_ID if kind == GAP_KIND else 1, index,
            BASE_NS + event_ms * 1_000_000, BASE_NS + now_ms * 1_000_000,
            0, 0, 0, len(payload), 0, len(payload))
        out += payload
    return bytes(out)


def timers(first_ms, last_ms, every_ms=2):
    return [(tlog_read.TIMER, t, t)
            for t in range(first_ms, last_ms + 1, every_ms)]


class GraphSilencesTest(unittest.TestCase):
    """graph_silences on two members' logs. `a` runs 0-100 ms, loses its
    records from 102 ms until capture resumes at 160 ms (one GAP record),
    runs to 200 ms, then nothing until 300-400 ms; `b` runs only 200-250 ms.
    The one span nobody recorded is 250-300 ms."""

    # REQ-SAFE-15, REQ-SAFE-31: graph silence is what the soak may excuse
    # (with a probe stall); it must be a span no member recorded, never one
    # a member was active in or lost its records in.
    def test_silence_is_only_a_span_no_member_recorded(self):
        a = (timers(0, 100) + [(GAP_KIND, 102, 160)] + timers(162, 200)
             + timers(300, 400))
        b = timers(200, 250)
        with tempfile.TemporaryDirectory() as work:
            session = Path(work)
            (session / "a.tlog").write_bytes(tlog("a", a))
            (session / "b.tlog").write_bytes(tlog("b", b))
            silences = support.graph_silences(session, BASE_NS, 10.0)
        # Not 100-160 (a GAP's span: records were made and lost), not
        # 200-250 (b alone recorded), and 250-300 (nobody did).
        self.assertEqual(silences, [(250.0, 300.0)])


class FakeHost:
    """The probe's clock and sleep: each sleep blocks on a real semaphore
    until the test grants a tick, then advances the clock one period."""

    def __init__(self, period_ns):
        self.period_ns = period_ns
        self.now_ns = 0
        self._ticks = threading.Semaphore(0)
        self._woke = threading.Semaphore(0)

    def clock_ns(self):
        return self.now_ns

    def pause(self, _seconds):
        self._ticks.acquire()
        if self._woke is not None:
            self.now_ns += self.period_ns
            self._woke.release()

    def tick(self, count):
        """Lets the probe take `count` wakes; returns once it has."""
        for _ in range(count):
            self._ticks.release()
            # The timeout only bounds a hang.
            assert self._woke.acquire(timeout=10), "probe did not wake"

    def stop(self, probe):
        """Stops `probe` with no wake after its stop reads the clock: the
        probe's last sleep is released only once `stopping` is set."""
        stopper = threading.Thread(target=probe.stop)
        stopper.start()
        assert probe.stopping.wait(timeout=10), "probe never stopping"
        self._woke = None
        self._ticks.release()
        stopper.join(timeout=10)
        return list(probe.stalls)


def granted(_period_ns):
    return True, "test class"


class HostProbeTest(unittest.TestCase):
    PERIOD_NS = 1_000_000
    STALL_MS = 10.0

    def probe(self, host, scheduling=granted):
        probe = support.HostProbe(period_s=self.PERIOD_NS / 1e9,
                                  stall_ms=self.STALL_MS,
                                  clock_ns=host.clock_ns, pause_s=host.pause,
                                  scheduling=scheduling)
        probe.start()
        return probe

    # REQ-SAFE-15, REQ-SAFE-31: a probe thread held past the threshold
    # reports one stall spanning the hold, from when its wake was due.
    def test_held_probe_reports_the_hold(self):
        host = FakeHost(self.PERIOD_NS)
        probe = self.probe(host)
        host.tick(5)
        hold_ns = 30_000_000  # three times the 10 ms threshold
        host.now_ns += hold_ns  # the probe is blocked in its sleep meanwhile
        host.tick(5)
        stalls = host.stop(probe)
        self.assertEqual(len(stalls), 1, stalls)
        due, ran = stalls[0]
        self.assertEqual(ran - due, hold_ns)

    # REQ-SAFE-15: wakes on time, and a hold within the threshold, are no
    # stall.
    def test_probe_on_time_reports_no_stall(self):
        host = FakeHost(self.PERIOD_NS)
        probe = self.probe(host)
        host.tick(20)
        host.now_ns += round(self.STALL_MS * 1e6)  # exactly the threshold
        host.tick(20)
        self.assertEqual(host.stop(probe), [])
        self.assertTrue(probe.qualified, probe.summary())

    # REQ-SAFE-15, REQ-SAFE-31: a probe refused its scheduling class, or one
    # that took fewer than half its run's wakes, is not qualified.
    def test_refused_or_starved_probe_is_not_qualified(self):
        host = FakeHost(self.PERIOD_NS)
        refused = self.probe(host, lambda _: (False, "refused (test)"))
        host.tick(10)
        host.stop(refused)
        self.assertFalse(refused.qualified, refused.summary())

        host = FakeHost(self.PERIOD_NS)
        starved = self.probe(host)
        host.tick(10)
        # 10 wakes in a run of 21 periods: fewer than half.
        host.now_ns += 11 * self.PERIOD_NS
        host.stop(starved)
        self.assertFalse(starved.qualified, starved.summary())


class TimeConstraintTest(unittest.TestCase):
    # REQ-SAFE-15, REQ-SAFE-31: on macOS the probe's own class request is
    # granted, read back as the policy it asked for, so the soak's probe can
    # qualify on the platform it was written for.
    @unittest.skipUnless(sys.platform == "darwin",
                         "the time-constraint band is macOS's (Linux probes "
                         "at the default class)")
    def test_time_constraint_is_granted_as_asked(self):
        result = []
        # Its own thread: the policy stays with the thread that asked.
        thread = threading.Thread(
            target=lambda: result.append(
                support._time_constraint_self(1_000_000)))
        thread.start()
        thread.join(timeout=10)  # bounds a hang only
        self.assertEqual(result, [
            (True, "time-constraint (period 1 ms, computation 0.5 ms)")])


if __name__ == "__main__":
    unittest.main()
