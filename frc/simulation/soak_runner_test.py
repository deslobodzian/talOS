"""Hermetic unit tests for soak_runner.py and soak_diagnostics.py.

Covers schedule/timeout helpers, host-freeze attribution (`[HOST_UNQUALIFIED]`),
per-gap stall breakdown formatting, `evaluate_owner_gaps`, and deterministic
semaphore-stepped `HostProbe` / `ProcessSampler` lifecycles with zero real-clock
reads or blind sleeps (REQ-DEV-05, REQ-SAFE-31).
"""

from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest import mock

from frc.simulation import soak_diagnostics, soak_runner
from talOS.launcher import tlog_read

_BASE_NS = 7_000_000_000
_NS_PER_MS = 1_000_000
_NS_PER_S = 1_000_000_000
_PROBE_PERIOD_NS = 1_000_000
_SAMPLE_PERIOD_NS = 20_000_000
_STALL_MS = 10.0
_OWNER_LIMIT_MS = 50.0
_GAP_KIND = 10
_GAP_SOURCE_ID = 0xFFFF
_GAP_RECORD_BYTES = 64
_TIMER_SOURCE_ID = 1
_HANG_BOUND_S = 10.0
_NAME_FIELD_BYTES = 64


def _make_tlog(
    process: str,
    records: list[tuple[int, float, float]],
    timer_period_ms: float | None = None,
) -> bytes:
    """Build a synthetic v8 `.tlog` with `(kind, event_ms, now_ms)` records."""
    entries = b""
    if timer_period_ms is not None:
        entries = tlog_read.ENTRY.pack(
            _TIMER_SOURCE_ID,
            tlog_read.TIMER,
            0,
            0,
            1,
            round(timer_period_ms * _NS_PER_MS),
            0,
            process.encode("utf-8").ljust(_NAME_FIELD_BYTES, b"\0"),
            0,
            0,
            0,
        )
    out = bytearray(
        tlog_read.FILE.pack(
            b"TALOSLOG",
            tlog_read.VERSIONS[-1],
            tlog_read.FILE.size,
            0,
            _BASE_NS,
            0,
            1 if entries else 0,
            0,
            process.encode("utf-8").ljust(_NAME_FIELD_BYTES, b"\0"),
            0,
        )
    )
    out += entries
    for index, (kind, event_ms, now_ms) in enumerate(records):
        payload = bytes(_GAP_RECORD_BYTES if kind == _GAP_KIND else 0)
        out += tlog_read.RECORD.pack(
            tlog_read.RECORD_MAGIC,
            kind,
            _GAP_SOURCE_ID if kind == _GAP_KIND else _TIMER_SOURCE_ID,
            index,
            round(_BASE_NS + event_ms * _NS_PER_MS),
            round(_BASE_NS + now_ms * _NS_PER_MS),
            0,
            0,
            0,
            len(payload),
            0,
            len(payload),
        )
        out += payload
    return bytes(out)


def _ticks(
    first_ms: int, last_ms: int, step_ms: int
) -> list[tuple[int, float, float]]:
    """Build on-time TIMER records from `first_ms` to `last_ms` inclusive."""
    return [
        (tlog_read.TIMER, float(t), float(t))
        for t in range(first_ms, last_ms + 1, step_ms)
    ]


class _FakeProbeHost:
    """Deterministic semaphore-stepped clock and sleep for `HostProbe`."""

    def __init__(self, period_ns: int) -> None:
        self.period_ns = period_ns
        self.now_ns = _BASE_NS
        self._ticks = threading.Semaphore(0)
        self._woke = threading.Semaphore(0)
        self._stopping = False

    def clock_ns(self) -> int:
        return self.now_ns

    def pause(self, _seconds: float) -> None:
        self._ticks.acquire()
        if not self._stopping:
            self.now_ns += self.period_ns
            self._woke.release()

    def tick(self, count: int) -> None:
        for _ in range(count):
            self._ticks.release()
            if not self._woke.acquire(timeout=_HANG_BOUND_S):
                raise RuntimeError("HostProbe did not wake")

    def stop(self, probe: soak_diagnostics.HostProbe) -> list[tuple[int, int]]:
        stopper = threading.Thread(target=probe.stop)
        stopper.start()
        if not probe.stopping.wait(timeout=_HANG_BOUND_S):
            raise RuntimeError("HostProbe did not enter stopping state")
        self._stopping = True
        self._ticks.release()
        stopper.join(timeout=_HANG_BOUND_S)
        return list(probe.stalls)


class _FakeSamplerGate:
    """Deterministic semaphore-stepped wait gate for `ProcessSampler`."""

    def __init__(self, period_ns: int) -> None:
        self.period_ns = period_ns
        self.now_ns = _BASE_NS
        self._step = threading.Semaphore(0)
        self._done = threading.Semaphore(0)
        self._stop = False
        self._at_wait = False

    def clock_ns(self) -> int:
        return self.now_ns

    def wait(self, _timeout_s: float) -> bool:
        if self._at_wait:
            self._done.release()
        self._at_wait = True
        self._step.acquire()
        if self._stop:
            return True
        self.now_ns += self.period_ns
        return False

    def take_sample(self) -> None:
        self._step.release()
        if not self._done.acquire(timeout=_HANG_BOUND_S):
            raise RuntimeError("ProcessSampler did not finish sample")

    def set(self) -> None:
        self._stop = True
        self._step.release()

    def stop(self, sampler: soak_diagnostics.ProcessSampler) -> None:
        sampler.stop()


# REQ-DEV-05
class SoakRunnerHelpersTest(unittest.TestCase):

    def test_joystick_schedule_cycles_and_ends_centered(self):
        schedule = soak_runner.joystick_schedule(
            6.0, cycle_s=3.0, center_s=0.5, lead_s=2.0
        )
        parts = schedule.split("|")
        self.assertEqual(parts[0], "0:axes=0,0,0;buttons=0;pov=-1")
        self.assertEqual(parts[1], "2.000:axes=0,0,0;buttons=0;pov=-1")
        self.assertEqual(parts[2], "2.500:axes=0,-0.6,0;buttons=5;pov=-1")
        self.assertEqual(parts[3], "5.000:axes=0,0,0;buttons=0;pov=-1")
        self.assertEqual(parts[4], "5.500:axes=0,-0.6,0;buttons=5;pov=-1")
        self.assertEqual(parts[5], "8.000:axes=0,0,0;buttons=0;pov=-1")

    def test_build_fault_order_is_seeded_and_validates_actions(self):
        faults = (("kill", "drivetrain"), ("stop", "driver"), ("kill", "arm"))
        first = soak_runner.build_fault_order(faults, cycles=7, seed=42)
        second = soak_runner.build_fault_order(faults, cycles=7, seed=42)
        self.assertEqual(first, second)
        self.assertEqual(len(first), 7)
        self.assertEqual(sorted(first[:3]), sorted(faults))
        self.assertEqual(sorted(first[3:6]), sorted(faults))

        with self.assertRaises(ValueError):
            soak_runner.build_fault_order((), cycles=3, seed=0)
        with self.assertRaises(ValueError):
            soak_runner.build_fault_order((("term", "driver"),), cycles=1, seed=0)

    def test_compute_owner_timeouts_and_gateway_period(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            subs = root / "subsystems"
            subs.mkdir()
            (subs / "drivetrain.toml").write_text(
                "[subsystem]\nperiod_us = 10000\n", encoding="utf-8"
            )
            (subs / "intake.toml").write_text(
                "[subsystem]\nperiod_us = 40000\n", encoding="utf-8"
            )
            (root / "robot.toml").write_text(
                "[robot]\nperiod_us = 20000\ncommand_timeout_us = 100000\n"
                '[[subsystems]]\nname = "drivetrain"\npath = "subsystems/drivetrain.toml"\n'
                '[[subsystems]]\nname = "intake"\npath = "subsystems/intake.toml"\n',
                encoding="utf-8",
            )
            overlay = root / "robot_sim.toml"
            overlay.write_text('include = "robot.toml"\n', encoding="utf-8")

            timeouts = soak_runner.compute_owner_timeouts(
                overlay, ("drivetrain", "intake")
            )
            self.assertAlmostEqual(timeouts["drivetrain"], 50.0)
            self.assertAlmostEqual(timeouts["intake"], 80.0)
            self.assertAlmostEqual(
                soak_runner.read_gateway_period_ms(overlay), 20.0
            )

            override = root / "robot_override.toml"
            override.write_text(
                'include = "robot.toml"\n[robot]\nperiod_us = 5000\n',
                encoding="utf-8",
            )
            self.assertAlmostEqual(
                soak_runner.read_gateway_period_ms(override), 5.0
            )

            inline = root / "inline.toml"
            inline.write_text(
                "[robot]\nperiod_us = 20000\ncommand_timeout_us = 100000\n"
                "[subsystems.arm]\nperiod_us = 60000\n",
                encoding="utf-8",
            )
            inline_timeouts = soak_runner.compute_owner_timeouts(inline, ("arm",))
            self.assertAlmostEqual(inline_timeouts["arm"], 100.0)


# REQ-SAFE-31
class HostFreezesAttributionTest(unittest.TestCase):

    def test_whole_graph_freeze_reports_host_unqualified(self):
        host = soak_diagnostics.HostFreezes(
            [(100.0, 162.0)], [(101.0, 161.0)], qualified=True
        )
        gap = host.judge("drivetrain request gap", 100.0, 165.0, _OWNER_LIMIT_MS)
        self.assertIsNotNone(gap)
        self.assertTrue(gap.host_explained, gap)
        self.assertAlmostEqual(gap.residual_ms, 5.0)
        self.assertEqual(host.product, [])
        message = host.host_failure()
        self.assertIsNotNone(message)
        self.assertTrue(
            message.startswith(soak_diagnostics.HOST_UNQUALIFIED_PREFIX),
            message,
        )
        self.assertIn("[101.0, 161.0]", message)

    def test_probe_or_silence_alone_is_product_failure(self):
        probe_only = soak_diagnostics.HostFreezes(
            [(100.0, 165.0)], [], qualified=True
        )
        gap_a = probe_only.judge("arm request gap", 100.0, 165.0, _OWNER_LIMIT_MS)
        self.assertIsNotNone(gap_a)
        self.assertFalse(gap_a.host_explained)
        self.assertEqual(probe_only.product, [gap_a])
        self.assertIsNone(probe_only.host_failure())

        silence_only = soak_diagnostics.HostFreezes(
            [], [(100.0, 165.0)], qualified=True
        )
        gap_b = silence_only.judge("arm request gap", 100.0, 165.0, _OWNER_LIMIT_MS)
        self.assertIsNotNone(gap_b)
        self.assertFalse(gap_b.host_explained)
        self.assertEqual(silence_only.product, [gap_b])
        self.assertIsNone(silence_only.host_failure())

    def test_partial_freeze_and_unqualified_probe_fail_closed(self):
        partial = soak_diagnostics.HostFreezes(
            [(120.0, 135.0)], [(118.0, 136.0)], qualified=True
        )
        gap = partial.judge("intake request gap", 100.0, 170.0, _OWNER_LIMIT_MS)
        self.assertIsNotNone(gap)
        self.assertAlmostEqual(gap.residual_ms, 55.0)
        self.assertFalse(gap.host_explained)

        unqualified = soak_diagnostics.HostFreezes(
            [(100.0, 165.0)], [(100.0, 165.0)], qualified=False
        )
        unqual_gap = unqualified.judge(
            "drivetrain request gap", 100.0, 165.0, _OWNER_LIMIT_MS
        )
        self.assertIsNotNone(unqual_gap)
        self.assertFalse(unqual_gap.host_explained)
        self.assertIn(
            "not qualified", unqualified.product_failure(unqualified.product)
        )
        self.assertIsNone(unqualified.host_failure())

    def test_tlog_silences_stalls_and_freeze_summary(self):
        with tempfile.TemporaryDirectory() as tmp:
            session = Path(tmp)
            # Member a has a GAP record 102-160 (counts as activity, not silence)
            # and a real silence 250-300; member b covers 200-250.
            a_records = (
                _ticks(0, 100, 5)
                + [(_GAP_KIND, 102.0, 160.0)]
                + _ticks(165, 200, 5)
                + _ticks(300, 350, 5)
            )
            b_records = _ticks(200, 250, 5) + [(tlog_read.TIMER, 255.0, 300.0)]
            (session / "owner_a.tlog").write_bytes(
                _make_tlog("owner_a", a_records, timer_period_ms=5.0)
            )
            (session / "owner_b.tlog").write_bytes(
                _make_tlog("owner_b", b_records, timer_period_ms=5.0)
            )
            # Truncated header file (as from SIGKILL) is skipped cleanly.
            (session / "truncated.tlog").write_bytes(b"TALOS")

            logs = soak_diagnostics.load_logs(session)
            self.assertEqual(len(logs), 2)
            baseline = soak_diagnostics.origin_ns(logs)
            self.assertEqual(baseline, _BASE_NS)

            probe = soak_diagnostics.HostProbe(stall_ms=_STALL_MS)
            probe.granted = True
            probe.wakes = 100
            probe._started_ns = _BASE_NS
            probe._stopped_ns = _BASE_NS + 100 * _PROBE_PERIOD_NS
            probe.stalls = [
                (_BASE_NS + 252 * _NS_PER_MS, _BASE_NS + 298 * _NS_PER_MS)
            ]

            host, silences = soak_diagnostics.build_host_freezes(
                logs, baseline, probe, stall_ms=_STALL_MS
            )
            self.assertEqual(silences, [(250.0, 300.0)])
            self.assertEqual(host.frozen, [(252.0, 298.0)])
            summary = soak_diagnostics.format_freeze_summary(
                host, silences, stall_ms=_STALL_MS
            )
            self.assertEqual(
                summary,
                "graph silences over 10 ms: 1; "
                "frozen (probe stall and graph silence): 1, longest 46.0 ms",
            )


# REQ-DEV-05, REQ-SAFE-31
class StallBreakdownFormattingTest(unittest.TestCase):

    def test_format_stall_report_includes_all_diagnostic_sections(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session = root / "session"
            session.mkdir()
            (session / "drivetrain.tlog").write_bytes(
                _make_tlog(
                    "drivetrain",
                    _ticks(0, 100, 5)
                    + [(tlog_read.TIMER, 105.0, 145.0)]
                    + _ticks(150, 200, 5),
                    timer_period_ms=5.0,
                )
            )
            samples_path = root / soak_diagnostics.PROCESS_SAMPLES_FILENAME
            samples_path.write_text(
                "t_ns,member,pid,cpu_ns,pageins,run_delay_ns\n"
                f"{_BASE_NS + 95 * _NS_PER_MS},drivetrain,101,10000000,1,2000000\n"
                f"{_BASE_NS + 150 * _NS_PER_MS},drivetrain,101,12500000,3,7500000\n"
                f"{_BASE_NS + 95 * _NS_PER_MS},hardware_node,102,5000000,0,\n"
                f"{_BASE_NS + 150 * _NS_PER_MS},hardware_node,102,6000000,0,\n"
                # PID changed across gap -> omitted from deltas.
                f"{_BASE_NS + 95 * _NS_PER_MS},teleop,103,1000000,0,0\n"
                f"{_BASE_NS + 150 * _NS_PER_MS},teleop,104,2000000,0,0\n",
                encoding="utf-8",
            )
            logs = soak_diagnostics.load_logs(session)
            raw_hw_rows = [
                {
                    "kind": "SEND",
                    "now_ms": 100.0,
                    "hardware": {"sample_time_us": 100_000, "sequence": 1},
                },
                {
                    "kind": "SEND",
                    "now_ms": 145.0,
                    "hardware": {"sample_time_us": 145_000, "sequence": 2},
                },
                {
                    "kind": "MESSAGE",
                    "now_ms": 150.0,
                    "hardware": {"sample_time_us": 150_000, "sequence": 3},
                },
            ]
            states = soak_diagnostics.extract_gateway_states(raw_hw_rows)
            self.assertEqual(len(states), 2)

            reports = soak_diagnostics.format_stall_report(
                logs,
                _BASE_NS,
                gateway_period_ms=5.0,
                over=[
                    ("drivetrain", 100.0, 145.0, False),
                    ("intake", 100.0, 145.0, True),
                ],
                events_ms=[("stop", "teleop", 110.0, 130.0)],
                samples_path=samples_path,
                states=states,
                stall_ms=_STALL_MS,
            )
            self.assertEqual(len(reports), 2)
            first, second = reports
            self.assertIn("drivetrain request gap [100.0, 145.0] 45.0 ms:", first)
            self.assertNotIn("(across a fault on it)", first)
            self.assertIn("intake request gap [100.0, 145.0] 45.0 ms (across a fault on it):", second)
            self.assertIn("  stall: drivetrain timer late [105.0, 145.0] 40.0 ms", first)
            self.assertIn("  fault: stop teleop [110.0, 130.0]", first)
            self.assertIn(
                "  sim_gateway: 1 ticks received, latest 40.0 ms late "
                "(State received at 145.0); late over 1 ms: 40.0 at 145.0",
                first,
            )
            self.assertIn(
                "  process: drivetrain [95.0, 150.0] cpu 2.50 ms, "
                "page-ins 2, run delay 5.50 ms",
                first,
            )
            self.assertIn(
                "  process: hardware_node [95.0, 150.0] cpu 1.00 ms, page-ins 0",
                first,
            )
            self.assertNotIn("run delay", [ln for ln in first.splitlines() if "hardware_node" in ln][0])
            self.assertNotIn("process: teleop", first)

    def test_format_stall_report_rejects_non_finite_gateway_period(self):
        with self.assertRaises(ValueError):
            soak_diagnostics.format_stall_report(
                [], _BASE_NS, float("nan"), [], [], None, []
            )
        with self.assertRaises(ValueError):
            soak_diagnostics.format_stall_report(
                [], _BASE_NS, 0.0, [], [], None, []
            )

    def test_parse_proc_stat_handles_spaces_and_parentheses_in_comm(self):
        stat = (
            b"4242 (py thon) (x)) S 1 4242 4242 0 -1 4194560 120 0 "
            b"7 0 250 50 0 0 20 0 3 0 100 0 0\n"
        )
        schedstat = b"123456 789000 42\n"
        self.assertEqual(
            soak_diagnostics.parse_proc_stat(stat, schedstat),
            (123456, 7, 789000),
        )


# REQ-DEV-05, REQ-SAFE-31
class EvaluateOwnerGapsTest(unittest.TestCase):

    def test_host_explained_gap_calls_callback_and_fails_host_unqualified(self):
        host = soak_diagnostics.HostFreezes(
            [(100.0, 160.0)], [(100.0, 160.0)], qualified=True
        )
        requests = {
            "drivetrain": [(0.0,), (50.0,), (100.0,), (165.0,), (180.0,)]
        }
        observed_over: list[list[tuple[str, float, float, bool]]] = []
        with self.assertRaises(AssertionError) as ctx:
            soak_runner.evaluate_owner_gaps(
                self,
                ("drivetrain",),
                requests,
                events_ms=[],
                owner_timeout={"drivetrain": _OWNER_LIMIT_MS},
                host=host,
                min_owner_requests=3,
                on_over_gaps=observed_over.append,
            )
        self.assertEqual(
            observed_over, [[("drivetrain", 100.0, 165.0, False)]]
        )
        self.assertTrue(
            str(ctx.exception).startswith(
                soak_diagnostics.HOST_UNQUALIFIED_PREFIX
            ),
            str(ctx.exception),
        )

    def test_product_failures_list_every_owner_together(self):
        host = soak_diagnostics.HostFreezes([], [], qualified=True)
        requests = {
            "drivetrain": [(0.0,), (10.0,), (80.0,), (90.0,)],
            "intake": [(0.0,), (20.0,), (95.0,), (105.0,)],
        }
        seen: list[list[tuple[str, float, float, bool]]] = []
        with self.assertRaises(AssertionError) as ctx:
            soak_runner.evaluate_owner_gaps(
                self,
                ("drivetrain", "intake"),
                requests,
                events_ms=[],
                owner_timeout={"drivetrain": _OWNER_LIMIT_MS, "intake": _OWNER_LIMIT_MS},
                host=host,
                min_owner_requests=2,
                on_over_gaps=seen.append,
            )
        self.assertEqual(len(seen[0]), 2)
        msg = str(ctx.exception)
        self.assertIn("drivetrain request gap", msg)
        self.assertIn("intake request gap", msg)
        self.assertNotIn(soak_diagnostics.HOST_UNQUALIFIED_PREFIX, msg)

    def test_excused_own_fault_passes_when_resume_within_limit(self):
        host = soak_diagnostics.HostFreezes([], [], qualified=True)
        requests = {
            "drivetrain": [(0.0,), (20.0,), (40.0,), (400.0,), (420.0,)]
        }
        events_ms = [("stop", "drivetrain", 45.0, 345.0)]
        soak_runner.evaluate_owner_gaps(
            self,
            ("drivetrain",),
            requests,
            events_ms=events_ms,
            owner_timeout={"drivetrain": _OWNER_LIMIT_MS},
            host=host,
            min_owner_requests=3,
            restart_limit_ms=100.0,
        )
        # Slow resume outside restart_limit_ms fails as a product error.
        with self.assertRaises(AssertionError) as ctx:
            soak_runner.evaluate_owner_gaps(
                self,
                ("drivetrain",),
                requests,
                events_ms=events_ms,
                owner_timeout={"drivetrain": _OWNER_LIMIT_MS},
                host=soak_diagnostics.HostFreezes([], [], qualified=True),
                min_owner_requests=3,
                restart_limit_ms=30.0,
            )
        self.assertIn("drivetrain resume after stop", str(ctx.exception))


# REQ-SAFE-31
class HostProbeLifecycleTest(unittest.TestCase):

    def test_host_probe_detects_stall_qualifies_and_stops_idempotently(self):
        host = _FakeProbeHost(_PROBE_PERIOD_NS)
        probe = soak_diagnostics.HostProbe(
            period_s=_PROBE_PERIOD_NS / _NS_PER_S,
            stall_ms=_STALL_MS,
            clock_ns=host.clock_ns,
            pause_s=host.pause,
            scheduling=lambda _period: (True, "test class"),
        )
        probe.start()
        host.tick(5)
        hold_ns = 30 * _NS_PER_MS
        host.now_ns += hold_ns
        host.tick(5)
        stalls = host.stop(probe)
        # Second stop() is a clean idempotent no-op.
        self.assertEqual(probe.stop(), stalls)
        self.assertEqual(len(stalls), 1)
        due, ran = stalls[0]
        self.assertEqual(ran - due, hold_ns)
        self.assertFalse(probe.qualified)  # 10 wakes across 40 ms elapsed (< half)

        # Qualified run: 20 wakes across 20 ms elapsed with no hold.
        clean_host = _FakeProbeHost(_PROBE_PERIOD_NS)
        clean_probe = soak_diagnostics.HostProbe(
            period_s=_PROBE_PERIOD_NS / _NS_PER_S,
            stall_ms=_STALL_MS,
            clock_ns=clean_host.clock_ns,
            pause_s=clean_host.pause,
            scheduling=lambda _period: (True, "test class"),
        )
        clean_probe.start()
        clean_host.tick(20)
        self.assertEqual(clean_host.stop(clean_probe), [])
        self.assertTrue(clean_probe.qualified, clean_probe.summary())
        self.assertIn("20 wakes of 20 expected", clean_probe.summary())
        self.assertIn("; qualified", clean_probe.summary())

    def test_refused_scheduling_class_is_not_qualified(self):
        host = _FakeProbeHost(_PROBE_PERIOD_NS)
        probe = soak_diagnostics.HostProbe(
            period_s=_PROBE_PERIOD_NS / _NS_PER_S,
            stall_ms=_STALL_MS,
            clock_ns=host.clock_ns,
            pause_s=host.pause,
            scheduling=lambda _period: (False, "refused (test)"),
        )
        probe.start()
        host.tick(10)
        host.stop(probe)
        self.assertFalse(probe.qualified)
        self.assertIn("NOT qualified", probe.summary())


# REQ-DEV-05, REQ-SAFE-31
class ProcessSamplerLifecycleTest(unittest.TestCase):

    def test_sampler_writes_csv_refreshes_on_pid_error_and_closes(self):
        with tempfile.TemporaryDirectory() as tmp:
            csv_path = Path(tmp) / soak_diagnostics.PROCESS_SAMPLES_FILENAME
            gate = _FakeSamplerGate(_SAMPLE_PERIOD_NS)
            member_calls = 0
            closed = False

            def members() -> dict[str, int]:
                nonlocal member_calls
                member_calls += 1
                # After PID 201 exits on sample 2, refresh returns restarted PID 202.
                if member_calls == 1:
                    return {"drivetrain": 101, "teleop": 201}
                return {"drivetrain": 101, "teleop": 202}

            sample_index = 0

            class FakeReader:
                def __call__(self, pid: int) -> tuple[int, int, int | None]:
                    if pid == 101:
                        return (
                            sample_index * 2_000_000,
                            sample_index,
                            sample_index * 500_000,
                        )
                    if pid == 201 and sample_index >= 2:
                        raise ProcessLookupError(pid)
                    return (sample_index * 1_000_000, 0, None)

                def close(self) -> None:
                    nonlocal closed
                    closed = True

            reader_attr = (
                "_darwin_process_reader"
                if sys.platform == "darwin"
                else "_LinuxProcessReader"
            )
            sampler = soak_diagnostics.ProcessSampler(
                csv_path,
                members,
                period_s=_SAMPLE_PERIOD_NS / _NS_PER_S,
                refresh_s=10.0,
                clock_ns=gate.clock_ns,
            )
            sampler._stop = gate
            with mock.patch.object(
                soak_diagnostics.host_stalls,
                reader_attr,
                return_value=FakeReader(),
            ):
                sampler.start()
                for idx in (1, 2, 3):
                    sample_index = idx
                    gate.take_sample()
                gate.stop(sampler)
            # Second stop() is idempotent.
            sampler.stop()

            self.assertTrue(closed, "reader.close() was not called on stop")
            self.assertIsNone(sampler.error)
            self.assertEqual(sampler.samples, 3)
            self.assertGreaterEqual(member_calls, 2)
            self.assertIn("3 samples", sampler.summary())
            self.assertIn(soak_diagnostics.PROCESS_SAMPLES_FILENAME, sampler.summary())

            parsed = soak_diagnostics.read_process_samples(csv_path, _BASE_NS)
            self.assertEqual(len(parsed["drivetrain"]), 3)
            self.assertEqual([r[1] for r in parsed["teleop"]], [201, 202])
            deltas = soak_diagnostics.process_deltas(parsed, 20.0, 60.0)
            self.assertEqual(len(deltas), 1)
            member, t0, t1, cpu_ms, pageins, delay_ms = deltas[0]
            self.assertEqual(member, "drivetrain")
            self.assertAlmostEqual(t0, 20.0)
            self.assertAlmostEqual(t1, 60.0)
            self.assertAlmostEqual(cpu_ms, 4.0)
            self.assertEqual(pageins, 2)
            self.assertAlmostEqual(delay_ms, 1.0)

    def test_sampler_handles_unavailable_reader_gracefully(self):
        with tempfile.TemporaryDirectory() as tmp:
            csv_path = Path(tmp) / soak_diagnostics.PROCESS_SAMPLES_FILENAME

            reader_attr = (
                "_darwin_process_reader"
                if sys.platform == "darwin"
                else "_LinuxProcessReader"
            )
            sampler = soak_diagnostics.ProcessSampler(
                csv_path,
                lambda: {},
                period_s=_SAMPLE_PERIOD_NS / _NS_PER_S,
            )
            with mock.patch.object(
                soak_diagnostics.host_stalls,
                reader_attr,
                side_effect=OSError("reader unavailable"),
            ):
                sampler.start()
            sampler.stop()
            self.assertEqual(sampler.error, "reader unavailable")
            self.assertEqual(
                sampler.summary(), "process sampler: not run (reader unavailable)"
            )


if __name__ == "__main__":
    unittest.main()
