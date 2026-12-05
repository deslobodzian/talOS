"""Tests of host_stalls.HostProbe, the harness thread a long simulation test
watches its host with (docs/TESTING.md §6.7).

The probe runs on a clock the test owns, its thread held on a real
semaphore, so no host timing decides a result; it is a real thread, so this
is the integration lane (docs/TESTING.md §2).
"""

import sys
import threading
import unittest

from talOS.launcher import host_stalls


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
        probe = host_stalls.HostProbe(period_s=self.PERIOD_NS / 1e9,
                                      stall_ms=self.STALL_MS,
                                      clock_ns=host.clock_ns, pause_s=host.pause,
                                      scheduling=scheduling)
        probe.start()
        return probe

    # REQ-SAFE-31: a probe thread held past the threshold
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

    # REQ-SAFE-31: wakes on time, and a hold within the threshold, are no
    # stall.
    def test_probe_on_time_reports_no_stall(self):
        host = FakeHost(self.PERIOD_NS)
        probe = self.probe(host)
        host.tick(20)
        host.now_ns += round(self.STALL_MS * 1e6)  # exactly the threshold
        host.tick(20)
        self.assertEqual(host.stop(probe), [])
        self.assertTrue(probe.qualified, probe.summary())

    # REQ-SAFE-31: a probe refused its scheduling class, or one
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
    # REQ-SAFE-31: on macOS the probe's own class request is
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
                host_stalls._time_constraint_self(1_000_000)))
        thread.start()
        thread.join(timeout=10)  # bounds a hang only
        self.assertEqual(result, [
            (True, "time-constraint (period 1 ms, computation 0.5 ms)")])


if __name__ == "__main__":
    unittest.main()
