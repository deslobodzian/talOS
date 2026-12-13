"""Generic recorded FRC match rehearsal with mid-match node death and restart.

Runs a full simulated robot graph via `frc.simulation.sim_harness.SimSession`
with `--schedule-start-file`, `--mode-schedule`, and `--joystick-schedule`,
waits for every node and `sim_gateway` to create logs before writing the shared
atomic `schedule_start` timestamp, kills a configured actuator-owning node
mid-teleop while its target producer is briefly paused (`SIGSTOP`/`SIGCONT`),
and verifies:

1. Host sleep stayed bounded and launcher exited cleanly with realtime grants.
2. ONLY the killed node restarted while all peer nodes remained alive without
   quarantine or recorder failure.
3. Driver Station phase transitions and stream continuity honored the shared
   schedule start.
4. Every actuator owner met its loop-rate budget and stayed strictly neutral
   whenever its latest Driver Station view was disabled.
5. Autonomous and pre-kill teleop actuation occurred as scheduled.
6. The restarted node resumed cleanly during the pause (within any configured
   deadline), rejected stale pre-crash targets while paused, and emitted
   non-neutral post-restart outputs ONLY after receiving a fresh active target
   published after the crash.
7. Trailing disabled commands settled strictly to neutral, with restart
   timeline diagnostics printed on any failure (REQ-DEV-05, REQ-SAFE-31).
"""

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import signal
import sys
import tempfile
import time
import tomllib
from typing import Any

from frc.simulation import sim_harness

DEFAULT_MODE_SCHEDULE = "disabled:1,auto:4,disabled:1,teleop:5,disabled:2"
DEFAULT_EXPECTED_PHASE_FLAGS = (1, 13, 1, 21, 1)
DEFAULT_JOYSTICK_SCHEDULE = (
    "0:axes=0,0,0;buttons=0;pov=-1|"
    "6.5:axes=0,-0.6,0;buttons=5;pov=-1|"
    "10:axes=0,0,0;buttons=0;pov=-1|"
    "10.4:axes=0,-0.6,0;buttons=0;pov=-1"
)

DEFAULT_SESSION_DURATION_S = 120.0
DEFAULT_STARTUP_TIMEOUT_S = 40.0
DEFAULT_SCHEDULE_LEAD_S = 1.0
DEFAULT_KILL_AT_S = 8.0
DEFAULT_PAUSE_S = 0.3
DEFAULT_MATCH_END_S = 13.0
DEFAULT_STOP_TIMEOUT_S = 15.0
DEFAULT_LOG_DUMP_TIMEOUT_S = 15.0
DEFAULT_MAX_HOST_SLEEP_MS = 100.0
DEFAULT_MAX_DS_GAP_MS = 1000.0
DEFAULT_AUTO_PHASE_START_S = 1.0
DEFAULT_MAX_AUTO_LAG_MS = 1000.0
DEFAULT_PRE_KILL_DRIVE_WINDOW_MS = 150.0
DEFAULT_MECHANISM_SETTLE_MS = 800.0
DEFAULT_MIN_RESTARTED_REQUESTS = 5
DEFAULT_TRAILING_DISABLED_SETTLE_MS = 100.0
DEFAULT_RATE_MARGIN_MS = 1000.0
DEFAULT_MIN_ACTUATION_DEMAND = 0.1
DEFAULT_DS_ENABLED_FLAG_MASK = 4

_NS_PER_S = 1_000_000_000
_NS_PER_MS = 1_000_000.0
_US_PER_MS = 1000.0
_MS_PER_S = 1000.0
_MIN_DS_SAMPLES = 2
_RESTARTED_LOG_COUNT = 2
_TELEOP_PHASE_INDEX = 3
_TRAILING_DISABLED_PHASE_INDEX = 4


@dataclass(frozen=True)
class MatchRehearsalConfig:
    """Year-agnostic configuration for a recorded match rehearsal."""

    config_rel: str
    base_config_rel: str | None = None
    killed_node: str = "drivetrain"
    paused_producer: str = "driver"
    target_topic: str = "/drivetrain/target/teleop"
    target_topic_glob: str | None = None
    actuator_owners: tuple[str, ...] = ("drivetrain",)
    ds_observer_node: str | None = None
    dump_nodes: tuple[str, ...] = ()
    drive_motor_suffix: str = "_drive"
    verify_mechanism_owners: tuple[str, ...] = ()
    verify_auto_actuation: bool = True
    mode_schedule: str = DEFAULT_MODE_SCHEDULE
    expected_phase_flags: tuple[int, ...] = DEFAULT_EXPECTED_PHASE_FLAGS
    joystick_schedule: str = DEFAULT_JOYSTICK_SCHEDULE
    extra_gateway_args: tuple[str, ...] = ("--physics",)
    extra_launcher_args: tuple[str, ...] = ()
    session_duration_s: float = DEFAULT_SESSION_DURATION_S
    startup_timeout_s: float = DEFAULT_STARTUP_TIMEOUT_S
    schedule_lead_s: float = DEFAULT_SCHEDULE_LEAD_S
    kill_at_s: float = DEFAULT_KILL_AT_S
    pause_s: float = DEFAULT_PAUSE_S
    match_end_s: float = DEFAULT_MATCH_END_S
    stop_timeout_s: float = DEFAULT_STOP_TIMEOUT_S
    log_dump_timeout_s: float = DEFAULT_LOG_DUMP_TIMEOUT_S
    max_host_sleep_ms: float = DEFAULT_MAX_HOST_SLEEP_MS
    max_ds_gap_ms: float = DEFAULT_MAX_DS_GAP_MS
    auto_phase_start_s: float = DEFAULT_AUTO_PHASE_START_S
    max_auto_lag_ms: float = DEFAULT_MAX_AUTO_LAG_MS
    pre_kill_drive_window_ms: float = DEFAULT_PRE_KILL_DRIVE_WINDOW_MS
    mechanism_settle_ms: float = DEFAULT_MECHANISM_SETTLE_MS
    min_restarted_requests: int = DEFAULT_MIN_RESTARTED_REQUESTS
    restart_deadline_ms: float | None = None
    trailing_disabled_settle_ms: float = DEFAULT_TRAILING_DISABLED_SETTLE_MS
    rate_margin_ms: float = DEFAULT_RATE_MARGIN_MS
    min_actuation_demand: float = DEFAULT_MIN_ACTUATION_DEMAND
    ds_enabled_flag_mask: int = DEFAULT_DS_ENABLED_FLAG_MASK
    namespace_prefix: str = "rehearsal"
    tmp_prefix: str = "talos-match-rehearsal-"
    save_jsonl_name: str = "match.jsonl"


@dataclass(frozen=True)
class MatchRehearsalResult:
    """Summary metrics from a passing match rehearsal."""

    manifest: dict[str, Any]
    phases: tuple[tuple[float, int], ...]
    start_ms: float
    kill_ms: float
    first_resume_ms: float
    restarted_first_request_ms: float
    max_ds_gap_ms: float


def _node_clock_ns() -> int:
    return time.clock_gettime_ns(sim_harness.NODE_CLOCK)


def _require_positive_finite(name: str, value: float) -> None:
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"{name} must be finite and positive, got {value!r}")


def _require_non_negative_finite(name: str, value: float) -> None:
    if not math.isfinite(value) or value < 0.0:
        raise ValueError(
            f"{name} must be finite and non-negative, got {value!r}"
        )


def validate_config(config: MatchRehearsalConfig) -> None:
    """Validate `MatchRehearsalConfig` fail-closed before launching processes."""
    if not config.config_rel:
        raise ValueError("config_rel must not be empty")
    if not config.killed_node:
        raise ValueError("killed_node must not be empty")
    if not config.paused_producer:
        raise ValueError("paused_producer must not be empty")
    if not config.target_topic:
        raise ValueError("target_topic must not be empty")
    if not config.actuator_owners:
        raise ValueError("actuator_owners must not be empty")
    if config.killed_node not in config.actuator_owners:
        raise ValueError(
            f"killed_node {config.killed_node!r} must be listed in "
            f"actuator_owners {config.actuator_owners!r}"
        )
    if not config.mode_schedule:
        raise ValueError("mode_schedule must not be empty")
    if not config.joystick_schedule:
        raise ValueError("joystick_schedule must not be empty")
    if len(config.expected_phase_flags) < 2:
        raise ValueError("expected_phase_flags must have at least two entries")
    for field_name in (
        "session_duration_s",
        "startup_timeout_s",
        "schedule_lead_s",
        "kill_at_s",
        "pause_s",
        "match_end_s",
        "stop_timeout_s",
        "log_dump_timeout_s",
        "max_host_sleep_ms",
        "max_ds_gap_ms",
        "auto_phase_start_s",
        "max_auto_lag_ms",
        "pre_kill_drive_window_ms",
        "trailing_disabled_settle_ms",
        "min_actuation_demand",
    ):
        _require_positive_finite(field_name, getattr(config, field_name))
    _require_non_negative_finite(
        "mechanism_settle_ms", config.mechanism_settle_ms
    )
    _require_non_negative_finite("rate_margin_ms", config.rate_margin_ms)
    if config.restart_deadline_ms is not None:
        _require_positive_finite(
            "restart_deadline_ms", config.restart_deadline_ms
        )
    if config.min_restarted_requests < 0:
        raise ValueError("min_restarted_requests must be non-negative")
    if config.kill_at_s + config.pause_s >= config.match_end_s:
        raise ValueError(
            f"kill_at_s ({config.kill_at_s}) + pause_s ({config.pause_s}) "
            f"must be strictly less than match_end_s ({config.match_end_s})"
        )


def load_robot_config(
    config_path: Path | str,
    *,
    base_config_path: Path | str | None = None,
) -> tuple[Path, dict[str, Any]]:
    """Load effective robot TOML (resolving single-level `include`)."""
    cfg_path = Path(config_path)
    overlay = tomllib.loads(cfg_path.read_text(encoding="utf-8"))
    if base_config_path is not None:
        robot_path = Path(base_config_path)
    else:
        include = overlay.get("include")
        robot_path = (
            (cfg_path.parent / include)
            if isinstance(include, str)
            else cfg_path
        )
    if robot_path == cfg_path:
        return robot_path, overlay
    robot = tomllib.loads(robot_path.read_text(encoding="utf-8"))
    if isinstance(overlay.get("robot"), dict):
        merged_robot = dict(robot["robot"])
        merged_robot.update(overlay["robot"])
        robot = dict(robot, robot=merged_robot)
    return robot_path, robot


def resolve_owner_period_us(
    robot_path: Path, robot: Mapping[str, Any], owner: str
) -> int:
    """Return an actuator owner's configured loop period in microseconds."""
    default_period_us = int(robot["robot"]["period_us"])
    subsystems = robot["subsystems"]
    if isinstance(subsystems, Mapping):
        doc = subsystems[owner]
    else:
        entry = next(
            (item for item in subsystems if item["name"] == owner), None
        )
        if entry is None:
            raise KeyError(f"subsystem {owner!r} not found in {robot_path}")
        doc = tomllib.loads(
            (robot_path.parent / entry["path"]).read_text(encoding="utf-8")
        )
    section = doc.get("subsystem", doc)
    return int(section.get("period_us", default_period_us))


def all_nodes_started(manifest: Mapping[str, Any]) -> bool:
    """Return True once `sim_gateway` has a PID and every node log exists."""
    nodes = {node["name"]: node for node in manifest.get("nodes", [])}
    return nodes.get("sim_gateway", {}).get("pid", 0) > 0 and all(
        Path(node["log_paths"][-1]).exists()
        for node in nodes.values()
        if node.get("log_paths")
    )


def write_schedule_start(start_file: Path, start_ns: int) -> None:
    """Atomically write the shared node-clock schedule start timestamp."""
    pending = start_file.with_suffix(".tmp")
    pending.write_text(str(start_ns), encoding="utf-8")
    pending.replace(start_file)


def print_restart_timeline(
    manifest_path: Path | str,
    kill_ns: int | None,
    *,
    node_name: str = "drivetrain",
    request_topic: str | None = None,
    out: Any = None,
) -> str:
    """Print and return kill->origin->run->first-request restart diagnostics."""
    stream = sys.stdout if out is None else out
    topic = request_topic or f"/hw/request/{node_name}"
    try:
        nodes = {
            node["name"]: node
            for node in json.loads(
                Path(manifest_path).read_text(encoding="utf-8")
            )["nodes"]
        }
        origin, first, send = sim_harness.restart_timeline(
            nodes[node_name]["log_paths"][-1], topic
        )

        def fmt_ms(start: int | None, end: int | None) -> str:
            if start is None or end is None:
                return "n/a"
            return f"{(end - start) / _NS_PER_MS:.1f} ms"

        line = (
            f"{node_name} restart: kill->loop origin {fmt_ms(kill_ns, origin)}, "
            f"origin->run() {fmt_ms(origin, first)}, "
            f"run()->first request {fmt_ms(first, send)}"
        )
    except Exception as error:  # diagnostics must not mask the failure
        line = f"{node_name} restart timeline unavailable: {error!r}"
    print(line, file=stream, flush=True)
    return line


def verify_manifest(
    test: Any,
    manifest: Mapping[str, Any],
    *,
    killed_node: str,
    killed_pid: int,
) -> dict[str, dict[str, Any]]:
    """Verify clean shutdown and that ONLY `killed_node` restarted."""
    test.assertGreater(manifest["end_wall_ns"], manifest["start_wall_ns"])
    final_nodes = {node["name"]: node for node in manifest["nodes"]}
    test.assertIn(killed_node, final_nodes)
    for name, node in final_nodes.items():
        test.assertEqual(node["exit_code"], 0, name)
        test.assertFalse(node["recorder_failed"], name)
        test.assertFalse(node["quarantined"], name)
        test.assertEqual(
            node["restart_count"],
            int(name == killed_node),
            name,
        )
    test.assertNotEqual(final_nodes[killed_node]["pid"], killed_pid)
    test.assertEqual(
        len(final_nodes[killed_node]["log_paths"]), _RESTARTED_LOG_COUNT
    )
    return final_nodes


def verify_driver_station_phases(
    test: Any,
    ds_rows: Sequence[Mapping[str, Any]],
    *,
    start_ms: float,
    config: MatchRehearsalConfig,
    out: Any = None,
) -> tuple[list[tuple[float, int]], float]:
    """Verify DS continuity, phase sequence, and `--schedule-start-file` lag."""
    stream = sys.stdout if out is None else out
    ds_times = [row["now_ms"] for row in ds_rows]
    test.assertGreater(len(ds_times), _MIN_DS_SAMPLES)
    gap_ms, gap_at_ms = max(
        (b - a, a) for a, b in zip(ds_times, ds_times[1:])
    )
    print(
        f"largest Driver Station receipt gap: {gap_ms:.1f} ms at "
        f"{gap_at_ms:.1f} ms",
        file=stream,
        flush=True,
    )
    test.assertLess(gap_ms, config.max_ds_gap_ms, "Driver Station stream outage")
    first_transition_ms = start_ms + config.auto_phase_start_s * _MS_PER_S
    test.assertLess(
        ds_times[0],
        first_transition_ms,
        f"first Driver Station receipt {ds_times[0] - start_ms:.0f} ms "
        f"after the schedule start",
    )
    phases: list[tuple[float, int]] = []
    for row in ds_rows:
        flags, _ = sim_harness.ds_snapshot(row)
        if not phases or phases[-1][1] != flags:
            phases.append((row["now_ms"], flags))
    test.assertEqual(
        [flags for _, flags in phases], list(config.expected_phase_flags)
    )
    auto_lag_ms = phases[1][0] - first_transition_ms
    test.assertTrue(
        0.0 <= auto_lag_ms < config.max_auto_lag_ms,
        f"autonomous began {auto_lag_ms:.0f} ms after the gateway's "
        f"scheduled time; it did not honor --schedule-start-file",
    )
    return phases, gap_ms


def verify_owner_rates_and_disabled_neutrality(
    test: Any,
    rows: Sequence[Mapping[str, Any]],
    *,
    owners: Sequence[str],
    owner_periods_us: Mapping[str, int],
    killed_node: str,
    commands: Sequence[Mapping[str, Any]],
    ds_start_ms: float,
    config: MatchRehearsalConfig,
) -> None:
    """Verify every actuator owner's publish rate and disabled neutrality."""
    test.assertTrue(commands, "no /hw/command records captured")
    for name in owners:
        outgoing = [
            row
            for row in rows
            if row["process"] == name
            and row["topic"] == f"/hw/request/{name}"
            and row["kind"] == "SEND"
        ]
        sent = [row["now_ms"] for row in outgoing]
        test.assertGreater(len(sent), 1, name)
        covered_ms = commands[-1]["now_ms"] - ds_start_ms
        if name == killed_node:
            covered_ms -= max(b - a for a, b in zip(sent, sent[1:]))
        period_us = owner_periods_us[name]
        test.assertGreater(
            len(sent),
            (covered_ms - config.rate_margin_ms) * _US_PER_MS / period_us,
            name,
        )
        owner_ds = sorted(
            (
                row
                for row in rows
                if row["process"] == name
                and row["topic"] == "/hw/state/driver_station"
                and row["kind"] == "MESSAGE"
            ),
            key=lambda row: row["now_ms"],
        )
        ds_idx = 0
        latest_enabled = False
        for req in sorted(outgoing, key=lambda row: row["now_ms"]):
            while (
                ds_idx < len(owner_ds)
                and owner_ds[ds_idx]["now_ms"] <= req["now_ms"]
            ):
                flags, _ = sim_harness.ds_snapshot(owner_ds[ds_idx])
                latest_enabled = bool(flags & config.ds_enabled_flag_mask)
                ds_idx += 1
            if not latest_enabled:
                for motor_id, motor in sim_harness.motor_requests(req).items():
                    test.assertEqual(
                        motor,
                        sim_harness.NEUTRAL,
                        f"{name} motor {motor_id} non-neutral while disabled "
                        f"at {req['now_ms']:.1f} ms: {motor}",
                    )


def verify_restarted_node_isolation(
    test: Any,
    restarted_rows: Sequence[Mapping[str, Any]],
    *,
    killed_node: str,
    target_topic: str,
    motor_ids: list[int],
    kill_ms: float,
    first_resume_ms: float,
    timeout_ms: float,
    config: MatchRehearsalConfig,
) -> float:
    """Verify restarted node stays neutral during pause and rejects stale targets."""
    request_topic = f"/hw/request/{killed_node}"
    restarted_requests = [
        row
        for row in restarted_rows
        if row["topic"] == request_topic and row["kind"] == "SEND"
    ]
    restarted_during_pause = [
        row for row in restarted_requests if row["now_ms"] < first_resume_ms
    ]
    test.assertGreater(
        len(restarted_during_pause),
        config.min_restarted_requests,
        "consumer did not restart during pause",
    )
    first_request_ms = restarted_during_pause[0]["now_ms"]
    if config.restart_deadline_ms is not None:
        test.assertLessEqual(
            first_request_ms - kill_ms,
            config.restart_deadline_ms,
            f"{killed_node} restarted in {first_request_ms - kill_ms:.1f} ms "
            f"(limit {config.restart_deadline_ms:.1f} ms)",
        )
    sim_harness.assert_neutral(
        test,
        restarted_requests,
        first_request_ms,
        first_resume_ms,
        motor_ids,
    )
    restarted_targets = [
        row
        for row in restarted_rows
        if row["topic"] == target_topic and row["kind"] == "MESSAGE"
    ]
    for row in restarted_requests:
        if not any(
            motor[0] != "neutral"
            for motor in sim_harness.motor_requests(row).values()
        ):
            continue
        fresh = [
            target
            for target in restarted_targets
            if target["now_ms"] <= row["now_ms"]
            and 0.0 <= row["now_ms"] - target["publish_ms"] < timeout_ms
            and target["publish_ms"] > kill_ms
            and sim_harness.decode_struct(target["decoded"])["active"]
        ]
        test.assertTrue(
            fresh,
            f"output without fresh post-crash target: {row}",
        )
    return first_request_ms


def _select_ds_observer(config: MatchRehearsalConfig) -> tuple[str, str]:
    if config.ds_observer_node is not None:
        kind = "SEND" if config.ds_observer_node == "hardware_node" else "MESSAGE"
        return config.ds_observer_node, kind
    peer = next(
        (owner for owner in config.actuator_owners if owner != config.killed_node),
        None,
    )
    if peer is not None:
        return peer, "MESSAGE"
    return "hardware_node", "SEND"


def _resolve_motor_ids(
    robot_path: Path, config: MatchRehearsalConfig
) -> tuple[list[int], list[int]]:
    layout = sim_harness.device_layout(robot_path)
    motor_ids = [
        device_id
        for device_id, sub, _name, kind in layout
        if sub == config.killed_node and kind == "motors"
    ]
    drive_ids = [
        device_id
        for device_id, sub, name, kind in layout
        if sub == config.killed_node
        and kind == "motors"
        and (
            not config.drive_motor_suffix
            or name.endswith(config.drive_motor_suffix)
        )
    ]
    if not drive_ids:
        drive_ids = list(motor_ids)
    return motor_ids, drive_ids


def run_match_rehearsal(
    test: Any,
    config: MatchRehearsalConfig,
    *,
    workspace_root: Path | None = None,
    session_factory: Callable[..., Any] = sim_harness.SimSession,
    node_clock_ns: Callable[[], int] = _node_clock_ns,
    monotonic_ns: Callable[[], int] = time.monotonic_ns,
    sleep: Callable[[float], None] = time.sleep,
    send_signal: Callable[[int, int], None] = os.kill,
    assert_realtime_fn: Callable[..., None] = sim_harness.assert_realtime,
    log_baseline_fn: Callable[[Path], int] = sim_harness.log_baseline_ns,
    out: Any = None,
) -> MatchRehearsalResult:
    """Run a full recorded match rehearsal and verify all restart/safety invariants."""
    validate_config(config)
    stream = sys.stdout if out is None else out
    root = (
        Path(workspace_root)
        if workspace_root is not None
        else sim_harness.workspace()
    )
    config_path = root / config.config_rel
    base_path = (
        (root / config.base_config_rel)
        if config.base_config_rel is not None
        else None
    )
    robot_path, robot = load_robot_config(
        config_path, base_config_path=base_path
    )
    timeout_ms = robot["robot"]["command_timeout_us"] / _US_PER_MS
    owner_periods_us = {
        owner: resolve_owner_period_us(robot_path, robot, owner)
        for owner in config.actuator_owners
    }
    motor_ids, drive_ids = _resolve_motor_ids(robot_path, config)
    test.assertTrue(
        motor_ids,
        f"no motors configured for killed_node {config.killed_node!r}",
    )

    ds_observer_node, ds_observer_kind = _select_ds_observer(config)
    target_glob = config.target_topic_glob or f"/{config.killed_node}/target/*"
    dump_node_list = list(
        dict.fromkeys(
            (
                "hardware_node",
                *config.actuator_owners,
                config.killed_node,
                ds_observer_node,
                *config.dump_nodes,
            )
        )
    )

    with tempfile.TemporaryDirectory(
        prefix="talos-rehearsal-start-"
    ) as start_dir:
        start_file = Path(start_dir) / "schedule_start"
        clock_skew_ns = node_clock_ns() - monotonic_ns()
        gateway_args = (
            *config.extra_gateway_args,
            "--schedule-start-file",
            str(start_file),
            "--mode-schedule",
            config.mode_schedule,
            "--joystick-schedule",
            config.joystick_schedule,
        )
        paused_pid: int | None = None
        kill_ns: int | None = None
        manifest_path: Path | None = None
        success = False

        with session_factory(
            config_path,
            duration_s=config.session_duration_s,
            gateway_args=gateway_args,
            launcher_args=config.extra_launcher_args,
            namespace_prefix=config.namespace_prefix,
            tmp_prefix=config.tmp_prefix,
        ) as session:
            try:
                manifest_path, manifest = session.wait_for_manifest(
                    timeout_s=config.startup_timeout_s,
                    predicate=lambda _path, m: all_nodes_started(m),
                )
                nodes = {node["name"]: node for node in manifest["nodes"]}
                start_ns = node_clock_ns() + round(
                    config.schedule_lead_s * _NS_PER_S
                )
                write_schedule_start(start_file, start_ns)

                def wait_until(seconds: float) -> None:
                    remaining_s = (
                        start_ns + seconds * _NS_PER_S - node_clock_ns()
                    ) / _NS_PER_S
                    if remaining_s > 0.0:
                        sleep(remaining_s)
                    test.assertIsNone(
                        session.proc.poll(), "launcher exited during match"
                    )

                wait_until(config.kill_at_s)
                producer_pid = nodes[config.paused_producer]["pid"]
                test.assertGreater(producer_pid, 0, config.paused_producer)
                paused_pid = producer_pid
                send_signal(paused_pid, signal.SIGSTOP)

                kill_ns = node_clock_ns()
                killed_pid = nodes[config.killed_node]["pid"]
                test.assertGreater(killed_pid, 0, config.killed_node)
                send_signal(killed_pid, signal.SIGKILL)

                sleep(config.pause_s)
                first_resume_ns = node_clock_ns()
                send_signal(paused_pid, signal.SIGCONT)
                paused_pid = None

                wait_until(config.match_end_s)
                rc = session.stop(timeout_s=config.stop_timeout_s)
                slept_ms = (
                    node_clock_ns() - monotonic_ns() - clock_skew_ns
                ) / _NS_PER_MS
                test.assertLess(
                    slept_ms,
                    config.max_host_sleep_ms,
                    f"host slept {slept_ms:.0f} ms during the match; rerun",
                )
                diagnostics = session.diagnostics
                test.assertEqual(rc, 0, diagnostics)
                manifest = session.read_manifest()
                assert_realtime_fn(test, diagnostics, manifest)
                final_nodes = verify_manifest(
                    test,
                    manifest,
                    killed_node=config.killed_node,
                    killed_pid=killed_pid,
                )

                save_path = (
                    session.tmp_dir / config.save_jsonl_name
                    if session.tmp_dir is not None and config.save_jsonl_name
                    else None
                )
                rows = session.dump_jsonl(
                    nodes=",".join(dump_node_list),
                    topics=(
                        "/hw/command",
                        "/hw/request/*",
                        "/hw/state/driver_station",
                        target_glob,
                    ),
                    timeout_s=config.log_dump_timeout_s,
                    save_to=save_path,
                )
                baseline = log_baseline_fn(session.session_dir)
                start_ms, kill_ms, first_resume_ms = (
                    (stamp - baseline) / _NS_PER_MS
                    for stamp in (start_ns, kill_ns, first_resume_ns)
                )

                killed_requests = [
                    row
                    for row in rows
                    if row["process"] == config.killed_node
                    and row["topic"] == f"/hw/request/{config.killed_node}"
                    and row["kind"] == "SEND"
                ]
                ds_rows = [
                    row
                    for row in rows
                    if row["process"] == ds_observer_node
                    and row["topic"] == "/hw/state/driver_station"
                    and row["kind"] == ds_observer_kind
                ]
                phases, max_ds_gap_ms = verify_driver_station_phases(
                    test, ds_rows, start_ms=start_ms, config=config, out=stream
                )
                commands = [
                    row
                    for row in rows
                    if row["process"] == "hardware_node"
                    and row["topic"] == "/hw/command"
                    and row["kind"] == "SEND"
                ]
                verify_owner_rates_and_disabled_neutrality(
                    test,
                    rows,
                    owners=config.actuator_owners,
                    owner_periods_us=owner_periods_us,
                    killed_node=config.killed_node,
                    commands=commands,
                    ds_start_ms=ds_rows[0]["now_ms"],
                    config=config,
                )

                if config.verify_auto_actuation:
                    auto_start, auto_end = phases[1][0], phases[2][0]
                    test.assertTrue(
                        any(
                            auto_start < row["now_ms"] < auto_end
                            and any(
                                motor[0] != "neutral"
                                and abs(motor[2]) > config.min_actuation_demand
                                for motor in sim_harness.motor_requests(
                                    row
                                ).values()
                            )
                            for row in killed_requests
                        ),
                        "autonomous routine never drove",
                    )

                for mech_owner in config.verify_mechanism_owners:
                    mech_rows = [
                        row
                        for row in rows
                        if row["process"] == mech_owner
                        and row["topic"] == f"/hw/request/{mech_owner}"
                        and row["kind"] == "SEND"
                    ]
                    teleop_start = phases[_TELEOP_PHASE_INDEX][0]
                    test.assertTrue(
                        any(
                            teleop_start + config.mechanism_settle_ms
                            < row["now_ms"]
                            < kill_ms
                            and any(
                                motor[0] != "neutral"
                                and abs(motor[2]) > config.min_actuation_demand
                                for motor in sim_harness.motor_requests(
                                    row
                                ).values()
                            )
                            for row in mech_rows
                        ),
                        f"teleop mechanism buttons never actuated {mech_owner}",
                    )

                sim_harness.assert_driving(
                    test,
                    commands,
                    kill_ms - config.pre_kill_drive_window_ms,
                    kill_ms,
                    drive_ids,
                )

                restarted_log = Path(
                    final_nodes[config.killed_node]["log_paths"][-1]
                )
                restarted_origin = log_baseline_fn(restarted_log)
                restarted_shift_ms = (restarted_origin - baseline) / _NS_PER_MS
                restarted_rows = session.dump_jsonl(
                    nodes=config.killed_node,
                    topics=(
                        f"/hw/request/{config.killed_node}",
                        config.target_topic,
                    ),
                    log_paths=(restarted_log,),
                    timeout_s=config.log_dump_timeout_s,
                )
                for row in restarted_rows:
                    row["now_ms"] += restarted_shift_ms
                    if "publish_ms" in row:
                        row["publish_ms"] += restarted_shift_ms

                restarted_first_ms = verify_restarted_node_isolation(
                    test,
                    restarted_rows,
                    killed_node=config.killed_node,
                    target_topic=config.target_topic,
                    motor_ids=motor_ids,
                    kill_ms=kill_ms,
                    first_resume_ms=first_resume_ms,
                    timeout_ms=timeout_ms,
                    config=config,
                )

                if len(phases) > _TRAILING_DISABLED_PHASE_INDEX:
                    trailing_start = (
                        phases[_TRAILING_DISABLED_PHASE_INDEX][0]
                        + config.trailing_disabled_settle_ms
                    )
                    sim_harness.assert_neutral(
                        test,
                        commands,
                        trailing_start,
                        commands[-1]["now_ms"],
                        motor_ids,
                    )

                session.mark_success()
                success = True
                return MatchRehearsalResult(
                    manifest=manifest,
                    phases=tuple(phases),
                    start_ms=start_ms,
                    kill_ms=kill_ms,
                    first_resume_ms=first_resume_ms,
                    restarted_first_request_ms=restarted_first_ms,
                    max_ds_gap_ms=max_ds_gap_ms,
                )
            finally:
                if paused_pid is not None:
                    try:
                        send_signal(paused_pid, signal.SIGCONT)
                    except ProcessLookupError:
                        pass
                if not success:
                    if manifest_path is not None:
                        print_restart_timeline(
                            manifest_path,
                            kill_ns,
                            node_name=config.killed_node,
                            out=stream,
                        )
                    print(session.read_launcher_log(), file=stream, flush=True)
