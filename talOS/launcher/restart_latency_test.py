import io
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest
from unittest import mock

from python.runfiles import runfiles
from talOS.launcher import restart_latency
from talOS.launcher import tlog_read


WALL_OFFSET_NS = 1_764_000_000_000_000_000  # the wall clock's lead on the node clock


def fixture_log():
    """The fixture's restarted-run log: origin at 1 s, first request 11.6 ms later."""
    fixture = runfiles.Create().Rlocation("_main/talOS/launcher/restart_latency_fixture")
    with tempfile.TemporaryDirectory() as directory:
        path = f"{directory}/drivetrain.restart1.tlog"
        subprocess.run([fixture, path], check=True)
        return restart_latency.read_tlog(path)


def synthetic_restart(origin_ns, ms, fork_domain):
    """A kill record and its member's manifest entry, sub-stages `ms` long."""
    def ns(key):
        return round(ms[key] * 1_000_000)
    kill_node = origin_ns - ns("kill_to_reaped") - ns("reaped_to_fork") - ns("fork_to_origin")
    kill_wall = kill_node + WALL_OFFSET_NS
    reaped = kill_wall + ns("kill_to_reaped")
    fork_wall = reaped + ns("reaped_to_fork")
    fork = ((fork_wall, "wall", 1000) if fork_domain == "wall"
            else (fork_wall - WALL_OFFSET_NS, "node", 10_000_000))
    kill = {"node_ns": kill_node, "wall_ns": kill_wall, "pair_ns": 1000,
            "after_node_ns": origin_ns + 30_000_000,
            "after_wall_ns": origin_ns + 30_000_000 + WALL_OFFSET_NS, "after_pair_ns": 1000,
            "old_pid": 4100, "new_pid": 4200, "restart": 1, "fork": fork}
    first = kill_wall - 2_000_000_000
    node = {"name": "drivetrain", "pid": 4200, "restart_count": 1, "runs": [
        {"pid": 4100, "start_wall_ns": first, "end_wall_ns": reaped, "exit_code": -1,
         "exit_signal": 9, "reason": "crashed", "stopped_by_session": False},
        {"pid": 4200, "start_wall_ns": fork_wall + ns("fork_to_spawned"), "end_wall_ns": 0,
         "exit_code": -1, "exit_signal": 0, "reason": "", "stopped_by_session": False}]}
    return kill, node


class RestartStagesTest(unittest.TestCase):
    def test_stages_of_a_recorded_restart(self):
        # The fixture's real LogWriter output: run() is the tick deadline
        # less one period, and the request counts from the first tick even
        # when that tick sends nothing.
        fixture = runfiles.Create().Rlocation("_main/talOS/launcher/restart_latency_fixture")
        with tempfile.TemporaryDirectory() as directory:
            path = f"{directory}/drivetrain.restart1.tlog"
            subprocess.run([fixture, path], check=True)
            log = restart_latency.read_tlog(path)
        stages = restart_latency.restart_stages(log, 996_000_000, "drivetrain")
        expected = {"kill_to_origin": 4.0, "origin_to_run": 1.5, "run_to_first_tick": 5.1,
                    "first_tick_to_request": 5.0, "total": 15.6}
        self.assertEqual(stages.keys(), expected.keys())
        for key, value in expected.items():
            self.assertAlmostEqual(stages[key], value, places=6, msg=key)
        with self.assertRaisesRegex(ValueError, "no /hw/request/intake send"):
            log["sources"][0]["name"] = "intake"
            restart_latency.restart_stages(log, 0, "intake")

    # REQ-SAFE-29: a slow restart is placed in the sub-stage that was slow
    # (teardown to reap, reap to fork, fork to origin, fork to the launcher's
    # spawn return), with the fork read on either clock (macOS: wall, Linux:
    # node), from a manifest and the fixture's restarted-run log.
    def test_substages_attribute_a_slow_restart_to_its_stage(self):
        log = fixture_log()
        keys = ["kill_to_reaped", "reaped_to_fork", "fork_to_origin", "fork_to_spawned"]
        for domain in ("wall", "node"):
            for slow in keys:
                with self.subTest(domain=domain, slow=slow):
                    ms = {key: 300.0 if key == slow else 2.0 + keys.index(key) for key in keys}
                    kill, node = synthetic_restart(log["origin_ns"], ms, domain)
                    stages = restart_latency.kill_stages(log, kill, node, "drivetrain")
                    for key in keys:
                        self.assertAlmostEqual(stages[key], ms[key], places=6, msg=key)
                    origin = sum(ms[key] for key in keys[:3])
                    self.assertAlmostEqual(stages["kill_to_origin"], origin, places=6)
                    self.assertAlmostEqual(stages["total"], origin + 11.6, places=6)
                    self.assertAlmostEqual(stages["residual"], 0.0, places=6)

    # REQ-SAFE-29: a wall-clock step between the kill and the restart's
    # observation is never subtracted across clocks: the crossing stage is
    # withheld, the stages within one clock are kept, and the residual shows
    # the step.
    def test_substages_withhold_the_stage_crossing_a_clock_step(self):
        log = fixture_log()
        ms = {"kill_to_reaped": 3.0, "reaped_to_fork": 4.0, "fork_to_origin": 5.0,
              "fork_to_spawned": 6.0}
        for domain, withheld, kept in (
                ("wall", {"fork_to_origin"},
                 {"kill_to_reaped", "reaped_to_fork", "fork_to_spawned"}),
                ("node", {"reaped_to_fork", "fork_to_spawned"},
                 {"kill_to_reaped", "fork_to_origin"})):
            with self.subTest(domain=domain):
                kill, node = synthetic_restart(log["origin_ns"], ms, domain)
                kill["after_wall_ns"] += 5_000_000  # NTP stepped the wall clock 5 ms
                stages = restart_latency.kill_stages(log, kill, node, "drivetrain")
                for key in withheld:
                    self.assertIsNone(stages[key], key)
                for key in kept:
                    self.assertAlmostEqual(stages[key], ms[key], places=6, msg=key)
                self.assertAlmostEqual(stages["residual"], 5.0, places=6)

    # REQ-SAFE-29: a manifest without a field the split needs, or whose runs
    # are out of order, unfinished or overlapping, is refused naming why,
    # never turned into a number.
    def test_substages_refuse_missing_fields_and_disordered_runs(self):
        log = fixture_log()
        ms = {"kill_to_reaped": 3.0, "reaped_to_fork": 4.0, "fork_to_origin": 5.0,
              "fork_to_spawned": 6.0}
        def refused(change, pattern):
            kill, node = synthetic_restart(log["origin_ns"], ms, "wall")
            change(kill, node["runs"], node)
            with self.assertRaisesRegex(ValueError, pattern):
                restart_latency.kill_stages(log, kill, node, "drivetrain")
        refused(lambda k, runs, node: node.pop("runs"), "no runs list")
        refused(lambda k, runs, node: runs[0].pop("end_wall_ns"),
                r"runs\[0\] has no end_wall_ns")
        refused(lambda k, runs, node: runs[1].pop("start_wall_ns"),
                r"runs\[1\] has no start_wall_ns")
        refused(lambda k, runs, node: runs[0].update(end_wall_ns=None), "not an integer")
        refused(lambda k, runs, node: runs.reverse(), "out of order")
        refused(lambda k, runs, node: runs[0].update(end_wall_ns=0), "has not ended")
        refused(lambda k, runs, node: runs[1].update(
            start_wall_ns=runs[0]["end_wall_ns"] - 1_000_000), "overlap")
        # A reap stamped before the kill belongs to another run.
        refused(lambda k, runs, node: runs[0].update(
            end_wall_ns=k["wall_ns"] - 1_000_000), "kill_to_reaped .* out of order")
        refused(lambda k, runs, node: k.update(fork=None), "exited before its start")

    # REQ-OPS-12, REQ-OPS-15: tlog_read must reject hostile headers (schema_bytes
    # >= 2**63 causing OverflowError, header_bytes < FILE.size, truncated record
    # payloads) with ValueError rather than OverflowError or yielding partial data.
    def test_tlog_read_rejects_hostile_headers_and_truncated_payloads(self):
        with tempfile.TemporaryDirectory() as directory:
            # schema_bytes = 2**63 previously raised OverflowError in seek().
            huge_schema = Path(directory) / "huge_schema.tlog"
            huge_schema.write_bytes(tlog_read.FILE.pack(
                b"TALOSLOG", 8, tlog_read.FILE.size, 1, 0, 0, 0, 0,
                b"node\0".ljust(64, b"\0"), 1 << 63))
            with self.assertRaises(ValueError):
                tlog_read.read_tlog(huge_schema)

            # header_bytes smaller than FILE.size previously sought backwards.
            bad_header_len = Path(directory) / "bad_header_len.tlog"
            bad_header_len.write_bytes(tlog_read.FILE.pack(
                b"TALOSLOG", 8, 8, 1, 0, 0, 0, 0,
                b"node\0".ljust(64, b"\0"), 0))
            with self.assertRaises(ValueError):
                tlog_read.read_tlog(bad_header_len)

            # Truncated payload: must not be yielded, and allow_truncated=False
            # must raise ValueError instead of silently seeking past EOF.
            rec = tlog_read.RECORD.pack(
                tlog_read.RECORD_MAGIC, tlog_read.TIMER, 1, 1, 100, 100, 100,
                1, 0, 64, 0, 64)
            truncated_payload = rec + b"\x00" * 10
            self.assertEqual(
                list(tlog_read.iter_tlog_records(
                    io.BytesIO(truncated_payload), "trunc.tlog",
                    allow_truncated=True)),
                [])
            with self.assertRaises(ValueError):
                list(tlog_read.iter_tlog_records(
                    io.BytesIO(truncated_payload), "trunc.tlog",
                    allow_truncated=False))

    # REQ-SAFE-30: Session.kill must never pass pid <= 0 (e.g. manifest default
    # -1) to os.kill, and remove_segments must survive corrupt/deep graph.json.
    def test_session_kill_refuses_nonpositive_pid_and_cleanup_survives_bad_graph(self):
        session = object.__new__(restart_latency.Session)
        for bad_pid in (-1, 0, None):
            with self.subTest(pid=bad_pid):
                session.nodes = lambda p=bad_pid: {"alpha": {"pid": p, "restart_count": 0}}
                with mock.patch.object(restart_latency.os, "kill") as fake_kill:
                    with self.assertRaises(RuntimeError):
                        session.kill("alpha")
                    fake_kill.assert_not_called()

        with tempfile.TemporaryDirectory() as directory:
            d = Path(directory)
            (d / "graph.json").write_text("{corrupt")
            restart_latency.remove_segments(d, "ns-test-corrupt")
            (d / "graph.json").write_text("[" * 1500 + "]" * 1500)
            restart_latency.remove_segments(d, "ns-test-deep")


if __name__ == "__main__":
    unittest.main()
