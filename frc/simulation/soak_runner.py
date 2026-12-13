"""Generic fault-injection soak harness for full simulated robot graphs.

Runs the full robot graph (optionally including Studio bridge) under scripted
teleop driving while injecting seeded `SIGKILL` (restarted by the launcher) and
sub-stall `SIGSTOP`/`SIGCONT` faults. Verifies across the recorded session that
every actuator owner's `/hw/request/<owner>` gaps stay within its bridge owner
timeout outside its own injected faults, killed owners resume within
`restart_limit_ms`, the launcher exits 0, no node is quarantined, and every
node's `restart_count` equals its injected kill count. Uses shared host-stall
diagnostics (`soak_diagnostics`) to run `HostProbe` and `ProcessSampler`, print
per-gap stall breakdowns, retain `process_samples.csv` on failure, and report
whole-graph host freezes distinctly as `[HOST_UNQUALIFIED]`. REQ-DEV-05,
REQ-SAFE-31.
"""

import bisect
from collections.abc import Callable, Iterator, Mapping, Sequence
from dataclasses import dataclass
import json
import os
from pathlib import Path
import random
import shutil
import signal
import subprocess
import tempfile
import time
import tomllib
from typing import Any
import uuid

from frc.simulation import sim_harness, soak_diagnostics
from talOS.build.udp_ports import udp_ports

DEFAULT_CYCLE_S = 3.0
DEFAULT_CENTER_S = 0.5
DEFAULT_FAULT_AT_S = 1.8
DEFAULT_STALL_S = 0.3
DEFAULT_LEAD_S = 2.0  # disabled before and after teleop
DEFAULT_RESTART_LIMIT_MS = 5000.0
DEFAULT_MAX_SOAK_S = 600.0
DEFAULT_SOAK_S = 180.0
DEFAULT_STARTUP_TIMEOUT_S = 30.0
DEFAULT_STOP_TIMEOUT_S = 30.0
DEFAULT_MIN_OWNER_REQUESTS = 100
DEFAULT_DRIVE_AXES = "0,-0.6,0"
DEFAULT_DRIVE_BUTTONS = 5
DEFAULT_STALL_MS = soak_diagnostics.DEFAULT_STALL_MS
DEFAULT_PROBE_PERIOD_S = soak_diagnostics.DEFAULT_PROBE_PERIOD_S
DEFAULT_SAMPLE_PERIOD_S = soak_diagnostics.DEFAULT_SAMPLE_PERIOD_S

_NS_PER_S = 1_000_000_000
_NS_PER_MS = 1_000_000
_US_PER_MS = 1000.0
_BACKSTOP_DURATION_MARGIN_S = 60.0
_POLL_INTERVAL_S = 0.01
_KILL_REAP_TIMEOUT_S = 10.0
_DIAGNOSTICS_TAIL_CHARS = 20_000
_BRIDGE_LOG_TAIL_CHARS = 4_000
_P99_QUANTILE = 0.99


@dataclass(frozen=True)
class SoakConfig:
    """Robot-specific fault schedule and actuator-owner declaration."""

    config_rel: str
    faults: tuple[tuple[str, str], ...]
    owners: tuple[str, ...]
    base_config_rel: str | None = None
    cycle_s: float = DEFAULT_CYCLE_S
    center_s: float = DEFAULT_CENTER_S
    fault_at_s: float = DEFAULT_FAULT_AT_S
    stall_s: float = DEFAULT_STALL_S
    lead_s: float = DEFAULT_LEAD_S
    restart_limit_ms: float = DEFAULT_RESTART_LIMIT_MS
    max_soak_s: float = DEFAULT_MAX_SOAK_S
    default_soak_s: float = DEFAULT_SOAK_S
    startup_timeout_s: float = DEFAULT_STARTUP_TIMEOUT_S
    stop_timeout_s: float = DEFAULT_STOP_TIMEOUT_S
    min_owner_requests: int = DEFAULT_MIN_OWNER_REQUESTS
    drive_axes: str = DEFAULT_DRIVE_AXES
    drive_buttons: int = DEFAULT_DRIVE_BUTTONS
    start_studio_bridge: bool = True
    extra_gateway_args: tuple[str, ...] = ("--physics",)
    extra_launcher_args: tuple[str, ...] = ()
    stall_ms: float = DEFAULT_STALL_MS
    probe_period_s: float = DEFAULT_PROBE_PERIOD_S
    sample_period_s: float = DEFAULT_SAMPLE_PERIOD_S


def _node_clock_ns() -> int:
    return time.clock_gettime_ns(sim_harness.NODE_CLOCK)


def _sigterm_to_exit(signum: int, _frame: Any) -> None:
    """Turn SIGTERM into SystemExit so finally: cleanup always runs."""
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise SystemExit(128 + signum)


def joystick_schedule(
    teleop_s: float,
    *,
    cycle_s: float = DEFAULT_CYCLE_S,
    center_s: float = DEFAULT_CENTER_S,
    lead_s: float = DEFAULT_LEAD_S,
    drive_axes: str = DEFAULT_DRIVE_AXES,
    drive_buttons: int = DEFAULT_DRIVE_BUTTONS,
) -> str:
    """Build a repeating center-then-drive joystick schedule over `teleop_s`."""
    entries: list[str] = []
    cycle = 0
    while cycle * cycle_s < teleop_s:
        start = lead_s + cycle * cycle_s
        entries.append(f"{start:.3f}:axes=0,0,0;buttons=0;pov=-1")
        entries.append(
            f"{start + center_s:.3f}:axes={drive_axes};"
            f"buttons={drive_buttons};pov=-1"
        )
        cycle += 1
    entries.append(f"{lead_s + teleop_s:.3f}:axes=0,0,0;buttons=0;pov=-1")
    return "0:axes=0,0,0;buttons=0;pov=-1|" + "|".join(entries)


def build_fault_order(
    faults: Sequence[tuple[str, str]], cycles: int, seed: int
) -> list[tuple[str, str]]:
    """Expand and shuffle `faults` across `cycles` deterministically by `seed`."""
    if not faults:
        raise ValueError("faults must not be empty")
    for action, _node in faults:
        if action not in ("kill", "stop"):
            raise ValueError(f"unsupported soak fault action: {action!r}")
    rng = random.Random(seed)
    order: list[tuple[str, str]] = []
    while len(order) < cycles:
        batch = list(faults)
        rng.shuffle(batch)
        order.extend(batch)
    return order[:cycles]


def _load_robot_toml(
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


def read_gateway_period_ms(
    config_path: Path | str,
    *,
    base_config_path: Path | str | None = None,
) -> float:
    """Return the robot's base loop / sim-gateway period (ms) from TOML."""
    _, robot = _load_robot_toml(config_path, base_config_path=base_config_path)
    return robot["robot"]["period_us"] / _US_PER_MS


def compute_owner_timeouts(
    config_path: Path | str,
    owners: Sequence[str],
    *,
    base_config_path: Path | str | None = None,
) -> dict[str, float]:
    """Compute each actuator owner's bridge timeout (ms) from robot TOML."""
    robot_path, robot = _load_robot_toml(
        config_path, base_config_path=base_config_path
    )
    timeout_ms = robot["robot"]["command_timeout_us"] / _US_PER_MS
    default_period_us = robot["robot"]["period_us"]
    subsystems = robot["subsystems"]
    if isinstance(subsystems, dict):
        sub_docs: dict[str, dict[str, Any]] = subsystems
    else:
        sub_docs = {
            entry["name"]: tomllib.loads(
                (robot_path.parent / entry["path"]).read_text(encoding="utf-8")
            )
            for entry in subsystems
        }

    owner_timeout: dict[str, float] = {}
    for name in owners:
        doc = sub_docs[name]
        section = doc.get("subsystem", doc)
        period_ms = section.get("period_us", default_period_us) / _US_PER_MS
        owner_timeout[name] = min(
            max(2.0 * period_ms, timeout_ms / 2.0), timeout_ms
        )
    return owner_timeout


def _read_nodes(manifest_path: Path) -> dict[str, dict[str, Any]]:
    return {
        node["name"]: node
        for node in json.loads(manifest_path.read_text(encoding="utf-8"))[
            "nodes"
        ]
    }


def _dump_jsonl(
    test: Any,
    session: Path,
    nodes: str,
    topics: str,
    *,
    since: float | None = None,
    until: float | None = None,
) -> Iterator[dict[str, Any]]:
    args = [
        str(sim_harness.talos_binary("LOG_DUMP")),
        "--format",
        "jsonl",
        "--node",
        nodes,
        "--topic",
        topics,
    ]
    if since is not None:
        args += ["--since-ms", f"{since:.3f}", "--until-ms", f"{until:.3f}"]
    with subprocess.Popen(
        args + [str(session)], stdout=subprocess.PIPE, text=True
    ) as proc:
        assert proc.stdout is not None
        for line in proc.stdout:
            yield json.loads(line)
    test.assertEqual(proc.returncode, 0, "log_dump failed")


def evaluate_owner_gaps(
    test: Any,
    owners: Sequence[str],
    requests: Mapping[str, Sequence[tuple[Any, ...]]],
    events_ms: Sequence[tuple[str, str, float, float]],
    owner_timeout: Mapping[str, float],
    host: soak_diagnostics.HostFreezes,
    *,
    min_owner_requests: int = DEFAULT_MIN_OWNER_REQUESTS,
    restart_limit_ms: float = DEFAULT_RESTART_LIMIT_MS,
    on_over_gaps: Callable[[list[tuple[str, float, float, bool]]], None] | None = None,
) -> None:
    """Evaluate every owner's request gaps and post-fault resumes through `host`.

    Collects over-limit gaps across all owners before judging so every owner's
    gap appears together in failure output and stall diagnostics; invokes
    `on_over_gaps(over)` before failing; fails distinctly with
    `[HOST_UNQUALIFIED]` after all checks pass when any span was excused only
    by a whole-graph host freeze.
    """
    over: list[tuple[str, float, float, bool]] = []
    for name in owners:
        rows_list = requests[name]
        test.assertGreater(len(rows_list), min_owner_requests, name)
        times = [r[0] for r in rows_list]
        own = [(s, e) for _, n, s, e in events_ms if n == name]
        over.extend(
            (name, a, b, any(s <= b and e >= a for s, e in own))
            for a, b in zip(times, times[1:])
            if b - a > owner_timeout[name]
        )
        gaps = sorted(b - a for a, b in zip(times, times[1:]))
        if gaps:
            print(
                f"{name}: {len(rows_list)} requests, gap p99 "
                f"{gaps[int(_P99_QUANTILE * len(gaps))]:.1f} ms, "
                f"max {gaps[-1]:.1f} ms",
                flush=True,
            )
    if over and on_over_gaps is not None:
        on_over_gaps(over)
    for name, a, b, excused in over:
        if not excused:
            host.judge(f"{name} request gap", a, b, owner_timeout[name])
    if host.product:
        test.fail(host.product_failure(host.product))
    for name in owners:
        times = [r[0] for r in requests[name]]
        for action, n, _s, e in events_ms:
            if n == name:
                index = bisect.bisect_right(times, e)
                test.assertLess(index, len(times), f"{name} never resumed")
                gap = host.judge(
                    f"{name} resume after {action}",
                    e,
                    times[index],
                    restart_limit_ms,
                )
                if gap and not gap.host_explained:
                    test.fail(host.product_failure([gap]))
    host_failure = host.host_failure()
    if host_failure:
        test.fail(host_failure)


def run_soak(
    test: Any,
    config: SoakConfig,
    *,
    teleop_s: float | None = None,
    seed: int | None = None,
) -> None:
    """Execute a full fault-injection soak session and verify all invariants."""
    effective_teleop_s = (
        float(os.environ.get("TALOS_SOAK_SECONDS", str(config.default_soak_s)))
        if teleop_s is None
        else float(teleop_s)
    )
    test.assertTrue(
        config.cycle_s <= effective_teleop_s <= config.max_soak_s,
        f"TALOS_SOAK_SECONDS must be in [{config.cycle_s:.0f}, {config.max_soak_s:.0f}]",
    )
    effective_seed = (
        int(os.environ.get("TALOS_SOAK_SEED", "0")) if seed is None else int(seed)
    )
    root = sim_harness.workspace()
    config_path = root / config.config_rel
    base_path = (
        (root / config.base_config_rel)
        if config.base_config_rel is not None
        else None
    )
    owner_timeout = compute_owner_timeouts(
        config_path, config.owners, base_config_path=base_path
    )
    gateway_period_ms = read_gateway_period_ms(
        config_path, base_config_path=base_path
    )
    cycles = int(effective_teleop_s // config.cycle_s)
    order = build_fault_order(config.faults, cycles, effective_seed)

    gw_port, bridge_port = udp_ports()
    tmp = Path(
        tempfile.mkdtemp(
            prefix="talos-soak-",
            dir=os.environ.get("TEST_UNDECLARED_OUTPUTS_DIR"),
        )
    )
    output = tmp / "sessions"
    samples_path = tmp / soak_diagnostics.PROCESS_SAMPLES_FILENAME
    env = sim_harness.launcher_env(
        TALOS_SHM_NAMESPACE=f"soak-{uuid.uuid4().hex}"
    )
    print(
        f"soak: {effective_teleop_s:.0f} s teleop, seed {effective_seed}, "
        f"TALOS_SHM_NAMESPACE={env['TALOS_SHM_NAMESPACE']}",
        flush=True,
    )
    launcher: subprocess.Popen[str] | None = None
    sampler: soak_diagnostics.ProcessSampler | None = None
    stopped: int | None = None
    success = False
    probe = soak_diagnostics.HostProbe(
        period_s=config.probe_period_s, stall_ms=config.stall_ms
    )
    previous_sigterm = signal.signal(signal.SIGTERM, _sigterm_to_exit)
    try:
        sim_harness.link_bazel_bin(tmp)
        duration_s = 2.0 * config.lead_s + effective_teleop_s
        args = [
            str(sim_harness.talos_binary("LAUNCHER")),
            "--config",
            str(config_path),
            "--sim",
            "--start-sim-gateway",
        ]
        if config.start_studio_bridge:
            args.extend(["--start-studio-bridge", "--studio-http-port", "0"])
        args.extend(
            [
                "--remote",
                "127.0.0.1",
                "--remote-port",
                str(gw_port),
                "--local-port",
                str(bridge_port),
                "--output-dir",
                str(output),
                # Backstop only: harness stops the session itself once
                # schedule_start_ns + duration_s elapses.
                "--duration-s",
                f"{duration_s + _BACKSTOP_DURATION_MARGIN_S:.0f}",
                *config.extra_launcher_args,
            ]
        )
        gateway_args = [
            *config.extra_gateway_args,
            "--mode-schedule",
            f"disabled:{config.lead_s:.0f},teleop:{effective_teleop_s:.0f},"
            f"disabled:{config.lead_s:.0f}",
            "--joystick-schedule",
            joystick_schedule(
                effective_teleop_s,
                cycle_s=config.cycle_s,
                center_s=config.center_s,
                lead_s=config.lead_s,
                drive_axes=config.drive_axes,
                drive_buttons=config.drive_buttons,
            ),
        ]
        for arg in gateway_args:
            args.extend(["--sim-gateway-arg", arg])

        events: list[tuple[str, str, int, int]] = []
        kills: dict[str, int] = {}
        with (tmp / "launcher.txt").open("w+", encoding="utf-8") as log:
            probe.start()
            launcher = subprocess.Popen(
                args,
                cwd=tmp,
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                text=True,
            )
            deadline = time.monotonic() + config.startup_timeout_s
            manifest_path: Path | None = None
            schedule_start_ns: int | None = None
            while time.monotonic() < deadline:
                manifests = list(output.glob("*/manifest.json"))
                if manifests:
                    manifest_path = manifests[0]
                    start_path = manifest_path.parent / "sim_schedule_start"
                    if (
                        _read_nodes(manifest_path)
                        .get("sim_gateway", {})
                        .get("pid", 0)
                        > 0
                        and start_path.is_file()
                    ):
                        schedule_start_ns = int(
                            start_path.read_text(encoding="utf-8").strip()
                        )
                        break
                test.assertIsNone(
                    launcher.poll(), "launcher exited during startup"
                )
                time.sleep(_POLL_INTERVAL_S)
            else:
                test.fail("gateway schedule never started")

            assert manifest_path is not None and schedule_start_ns is not None
            sampler = soak_diagnostics.ProcessSampler(
                samples_path,
                lambda: {
                    n: node["pid"]
                    for n, node in _read_nodes(manifest_path).items()
                },
                config.sample_period_s,
            )
            sampler.start()

            for cycle, (action, name) in enumerate(order):
                at_ns = schedule_start_ns + round(
                    (config.lead_s + cycle * config.cycle_s + config.fault_at_s)
                    * _NS_PER_S
                )
                while (rem := (at_ns - _node_clock_ns()) / _NS_PER_S) > 0:
                    time.sleep(rem)
                test.assertIsNone(
                    launcher.poll(), "launcher exited during soak"
                )
                pid = _read_nodes(manifest_path).get(name, {}).get("pid", 0)
                test.assertGreater(pid, 0, f"{name} not running at cycle {cycle}")

                def send(sig: int) -> None:
                    try:
                        os.kill(pid, sig)
                    except ProcessLookupError:
                        test.fail(
                            f"{name} (pid {pid}) gone at cycle {cycle} "
                            f"({action}, {signal.Signals(sig).name})"
                        )

                if action == "kill":
                    start_ns = _node_clock_ns()
                    send(signal.SIGKILL)
                    end_ns = _node_clock_ns()
                    kills[name] = kills.get(name, 0) + 1
                else:
                    start_ns = _node_clock_ns()
                    stopped = pid
                    send(signal.SIGSTOP)
                    time.sleep(config.stall_s)
                    end_ns = _node_clock_ns()
                    send(signal.SIGCONT)
                    stopped = None
                events.append((action, name, start_ns, end_ns))
                print(f"cycle {cycle}: {action} {name}", flush=True)

            end_at_ns = schedule_start_ns + round(duration_s * _NS_PER_S)
            while (rem := (end_at_ns - _node_clock_ns()) / _NS_PER_S) > 0:
                time.sleep(rem)
            test.assertIsNone(
                launcher.poll(),
                "launcher exited before trailing disabled phase ended",
            )
            launcher.send_signal(signal.SIGINT)
            launcher.wait(timeout=config.stop_timeout_s)
            sampler.stop()
            print(sampler.summary(), flush=True)
            probe.stop()
            print(probe.summary(), flush=True)
            log.seek(0)
            diagnostics = log.read()

        test.assertEqual(
            launcher.returncode, 0, diagnostics[-_DIAGNOSTICS_TAIL_CHARS:]
        )
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        sim_harness.assert_realtime(test, diagnostics, manifest)

        session = manifest_path.parent
        final = {node["name"]: node for node in manifest["nodes"]}
        for name, node in final.items():
            test.assertEqual(node["exit_code"], 0, name)
            test.assertFalse(node["quarantined"], name)
            test.assertEqual(node["restart_count"], kills.get(name, 0), name)

        logs = soak_diagnostics.load_logs(session)
        baseline = soak_diagnostics.origin_ns(logs)
        test.assertIsNotNone(baseline, "no recorded events")
        assert baseline is not None
        events_ms = [
            (
                action,
                node,
                (start - baseline) / _NS_PER_MS,
                (end - baseline) / _NS_PER_MS,
            )
            for action, node, start, end in events
        ]
        host, silences = soak_diagnostics.build_host_freezes(
            logs, baseline, probe, stall_ms=config.stall_ms
        )
        print(
            soak_diagnostics.format_freeze_summary(
                host, silences, stall_ms=config.stall_ms
            ),
            flush=True,
        )

        requests: dict[str, list[tuple[float, dict[int, Any], float]]] = {
            name: [] for name in config.owners
        }
        for row in _dump_jsonl(
            test, session, ",".join(config.owners), "/hw/request/*"
        ):
            name, topic = row["process"], row["topic"]
            if topic == f"/hw/request/{name}" and row["kind"] == "SEND":
                requests[name].append(
                    (row["now_ms"], sim_harness.motor_requests(row), row["event_ms"])
                )
        for rows_list in requests.values():
            rows_list.sort(key=lambda r: r[0])

        def dump_and_print_stalls(
            over: list[tuple[str, float, float, bool]],
        ) -> None:
            states = soak_diagnostics.extract_gateway_states(
                _dump_jsonl(test, session, "hardware_node", "/hw/state")
            )
            soak_diagnostics.print_stalls(
                logs,
                baseline,
                gateway_period_ms,
                over,
                events_ms,
                samples_path,
                states,
                stall_ms=config.stall_ms,
            )

        evaluate_owner_gaps(
            test,
            config.owners,
            requests,
            events_ms,
            owner_timeout,
            host,
            min_owner_requests=config.min_owner_requests,
            restart_limit_ms=config.restart_limit_ms,
            on_over_gaps=dump_and_print_stalls,
        )
        success = True
    finally:
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            probe.stop()
            if sampler is not None:
                sampler.stop()
            if stopped is not None:
                try:
                    os.kill(stopped, signal.SIGCONT)
                except ProcessLookupError:
                    pass
            if launcher is not None:
                if launcher.poll() is None and not success:
                    try:
                        os.killpg(launcher.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                launcher.wait(timeout=_KILL_REAP_TIMEOUT_S)
            shutil.rmtree(tmp / "bazel-bin", ignore_errors=True)
            sim_harness.remove_autonomous_progress(env["TALOS_SHM_NAMESPACE"])
            if success:
                shutil.rmtree(tmp)
            else:
                print(f"Soak artifacts retained: {tmp}", flush=True)
                launcher_log = tmp / "launcher.txt"
                if launcher_log.exists():
                    print(
                        launcher_log.read_text(encoding="utf-8", errors="replace")[
                            -_DIAGNOSTICS_TAIL_CHARS:
                        ],
                        flush=True,
                    )
                for bridge_log in output.glob("*/studio_bridge.log"):
                    print(
                        f"{bridge_log}:\n"
                        + bridge_log.read_text(
                            encoding="utf-8", errors="replace"
                        )[-_BRIDGE_LOG_TAIL_CHARS:],
                        flush=True,
                    )
        finally:
            signal.signal(signal.SIGTERM, previous_sigterm)
