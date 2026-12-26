"""Generic pose-estimator accuracy engine, gate, and CLI runner.

Runs a physical robot simulation session against analytic odometry error
injection, replays recorded sessions through every configured estimator
backend (and odometry-only), scores fused/replayed poses and per-camera
covariance consistency against `/sim/state`, and renders Markdown reports.
Re-exports all pure scoring types and helpers from `accuracy_scoring`.
REQ-DEV-05.
"""

import argparse
from collections.abc import Callable, Mapping, Sequence
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import tomllib
from typing import Any
import uuid

from python.runfiles import runfiles

from frc.simulation.accuracy_scoring import (
    BACKENDS,
    DEFAULT_MAX_FRAME_PERIOD_US,
    DRIVETRAIN_TOPIC,
    ESTIMATE_TOPIC,
    RUNS,
    TIMING_RUNS,
    TRUTH_TOPIC,
    CameraMetrics,
    CameraTiming,
    Metrics,
    camera_health_issues,
    camera_markdown,
    camera_timing,
    interpolate_truth,
    markdown,
    percentile95,
    pose,
    rows,
    score,
    score_cameras,
    summary_markdown,
    timing_markdown,
    wrap,
)
from frc.simulation.sim_harness import (
    link_bazel_bin,
    remove_autonomous_progress,
    talos_binary,
    workspace,
)
from talOS.build.udp_ports import udp_ports

__all__ = [
    "AccuracyConfig",
    "BACKENDS",
    "CameraMetrics",
    "CameraTiming",
    "DEFAULT_DURATION_S",
    "DEFAULT_GYRO_DRIFT_RADPS",
    "DEFAULT_MAX_FRAME_PERIOD_US",
    "DEFAULT_RMS_POS_LIMIT_M",
    "DEFAULT_RMS_YAW_LIMIT_DEG",
    "DEFAULT_TEST_DURATION_S",
    "DEFAULT_TEST_LAG_DURATION_S",
    "DEFAULT_TIMESTAMP_LAG_US",
    "DEFAULT_WHEEL_RADIUS_ERROR",
    "DEFAULT_WHEEL_SLIP_GAIN",
    "DRIVETRAIN_TOPIC",
    "ESTIMATE_TOPIC",
    "Metrics",
    "RUNS",
    "TIMING_RUNS",
    "TRUTH_TOPIC",
    "assert_accuracy_gate",
    "camera_health_issues",
    "camera_markdown",
    "camera_timing",
    "configured_backend",
    "interpolate_truth",
    "main",
    "markdown",
    "overlay_config",
    "percentile95",
    "pose",
    "replay_config",
    "rows",
    "run_scenario",
    "scenario_config",
    "score",
    "score_cameras",
    "summary_markdown",
    "timing_markdown",
    "wrap",
]

DEFAULT_TIMESTAMP_LAG_US = 40_000
DEFAULT_DURATION_S = 12
DEFAULT_TEST_DURATION_S = 8
DEFAULT_TEST_LAG_DURATION_S = 4
DEFAULT_RMS_POS_LIMIT_M = 0.15
DEFAULT_RMS_YAW_LIMIT_DEG = 3.0
DEFAULT_WHEEL_RADIUS_ERROR = -0.02
DEFAULT_WHEEL_SLIP_GAIN = 0.05
DEFAULT_GYRO_DRIFT_RADPS = 0.002

_LAUNCHER_OVERHEAD_TIMEOUT_S = 90
_REPLAY_TIMEOUT_S = 90
_LOG_DUMP_TIMEOUT_S = 60
_DIAGNOSTIC_TAIL_LINES = 80
_NODE_LOG_TAIL_LINES = 40


@dataclass(frozen=True)
class AccuracyConfig:
    """Robot-specific parameters for pose-estimator accuracy evaluation."""

    config_rel: str
    cameras: tuple[str, ...]
    mount_error_preset: Mapping[str, Mapping[str, float]]
    timestamp_lag_us: int = DEFAULT_TIMESTAMP_LAG_US
    default_duration_s: int = DEFAULT_DURATION_S
    test_duration_s: int = DEFAULT_TEST_DURATION_S
    test_lag_duration_s: int = DEFAULT_TEST_LAG_DURATION_S
    rms_pos_limit_m: float = DEFAULT_RMS_POS_LIMIT_M
    rms_yaw_limit_deg: float = DEFAULT_RMS_YAW_LIMIT_DEG
    estimate_topic: str = ESTIMATE_TOPIC
    truth_topic: str = TRUTH_TOPIC
    drivetrain_topic: str = DRIVETRAIN_TOPIC
    backends: tuple[str, ...] = BACKENDS
    wheel_radius_error: float = DEFAULT_WHEEL_RADIUS_ERROR
    wheel_slip_gain: float = DEFAULT_WHEEL_SLIP_GAIN
    gyro_drift_radps: float = DEFAULT_GYRO_DRIFT_RADPS
    max_frame_period_us: int = DEFAULT_MAX_FRAME_PERIOD_US
    launcher_env_var: str = "LAUNCHER"
    log_dump_env_var: str = "LOG_DUMP"
    vision_node: str | None = None


def _run_launcher(
    binary: Path,
    args: list[str],
    cwd: Path,
    env: dict[str, str],
    diagnostic: Path,
    timeout_s: float,
) -> None:
    with diagnostic.open("w+", encoding="utf-8") as log:
        with subprocess.Popen(
            [str(binary)] + args,
            cwd=cwd,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        ) as proc:
            try:
                proc.wait(timeout=timeout_s)
            finally:
                if proc.poll() is None:
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    proc.wait()
            log.seek(0)
            if proc.returncode:
                raise RuntimeError(
                    f"launcher failed ({proc.returncode}):\n{log.read()}"
                )


def _tail(path: Path, lines: int) -> str:
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError as error:
        return f"<unreadable: {error}>"
    return "\n".join(text.splitlines()[-lines:])


def _log_damage(
    dumper: Path, node: Mapping[str, Any], env: dict[str, str]
) -> str:
    logs = [path for path in node.get("log_paths", []) if Path(path).exists()]
    if not logs:
        return "<no log files>"
    try:
        proc = subprocess.run(
            [str(dumper), "--format", "jsonl", *logs],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
            text=True,
            timeout=_LOG_DUMP_TIMEOUT_S,
        )
    except (OSError, subprocess.SubprocessError) as error:
        return f"<log_dump failed: {error}>"
    return (
        proc.stderr.strip() or f"<log_dump exit {proc.returncode}, no warnings>"
    )


def _session_directory(
    root: Path, diagnostic: Path, dumper: Path, env: dict[str, str]
) -> Path:
    manifests = list(root.glob("*/manifest.json"))
    if len(manifests) != 1:
        raise RuntimeError(
            f"expected one session under {root}, got {len(manifests)}\n"
            f"launcher output tail:\n{_tail(diagnostic, _DIAGNOSTIC_TAIL_LINES)}"
        )
    session = manifests[0].parent
    manifest = json.loads(manifests[0].read_text(encoding="utf-8"))
    output = Path(manifest.get("output_dir", session))
    for node in manifest["nodes"]:
        if (
            node["exit_code"] != 0
            or node["recorder_failed"]
            or node["restart_count"]
        ):
            raise RuntimeError(
                f"unclean session node: {node}\n"
                f"{node['name']} output tail:\n"
                f"{_tail(output / (node['name'] + '.log'), _NODE_LOG_TAIL_LINES)}\n"
                f"{node['name']} log damage:\n{_log_damage(dumper, node, env)}\n"
                f"launcher output tail:\n{_tail(diagnostic, _DIAGNOSTIC_TAIL_LINES)}"
            )
    return session


def _dump_records(
    binary: Path,
    cameras: Sequence[Path],
    camera_names: Sequence[str],
    drivetrain: Path,
    estimator: Path,
    env: dict[str, str],
    *,
    truth_topic: str = TRUTH_TOPIC,
    drivetrain_topic: str = DRIVETRAIN_TOPIC,
    estimate_topic: str = ESTIMATE_TOPIC,
    vision_node: str | None = None,
) -> list[dict[str, Any]]:
    topics = [truth_topic, drivetrain_topic, estimate_topic]
    if vision_node:
        topics.extend(f"/{vision_node}/state/{name}" for name in camera_names)
        topics.append(f"/{vision_node}/status")
    else:
        topics.extend(f"/{name}/state" for name in camera_names)
        topics.extend(f"/{name}/status" for name in camera_names)
    proc = subprocess.run(
        [
            str(binary),
            "--format",
            "jsonl",
            "--topic",
            ",".join(topics),
            *(str(camera) for camera in cameras),
            str(drivetrain),
            str(estimator),
        ],
        env=env,
        capture_output=True,
        text=True,
        timeout=_LOG_DUMP_TIMEOUT_S,
        check=True,
    )
    return [json.loads(line) for line in proc.stdout.splitlines()]


def overlay_config(
    physics_config: Path, subsystem_overrides: Mapping[str, Mapping[str, Any]]
) -> str:
    """Flatten a physics include for the analytic accuracy scenario."""
    overrides = tomllib.loads(physics_config.read_text(encoding="utf-8"))
    base = physics_config.parent / overrides.pop("include")
    robot_tbl = overrides.get("robot")
    if isinstance(robot_tbl, dict):
        robot_tbl.pop("sim_gateway", None)
    studio_tbl = overrides.get("studio")
    if isinstance(studio_tbl, dict):
        studio_tbl.pop("field_glb", None)
        studio_tbl.pop("robot_glb", None)
        if not studio_tbl:
            overrides.pop("studio", None)
    sim_tbl = overrides.get("simulation")
    if isinstance(sim_tbl, dict):
        sim_tbl.pop("mujoco", None)
        if not sim_tbl:
            overrides.pop("simulation", None)
    subs_tbl = overrides.get("subsystems")
    if isinstance(subs_tbl, dict):
        for sub in list(subs_tbl.keys()):
            sub_val = subs_tbl[sub]
            if isinstance(sub_val, dict):
                sub_val.pop("digital_inputs", None)
                if not sub_val:
                    subs_tbl.pop(sub, None)
    def merge_nested(dst: dict[str, Any], src: Mapping[str, Any]) -> None:
        for key, value in src.items():
            if isinstance(value, dict) and isinstance(dst.get(key), dict):
                merge_nested(dst[key], value)
            elif isinstance(value, dict):
                dst[key] = {}
                merge_nested(dst[key], value)
            else:
                dst[key] = value

    for name, values in subsystem_overrides.items():
        target = overrides.setdefault("subsystems", {}).setdefault(name, {})
        merge_nested(target, values)

    def tables(
        values: Mapping[str, Any], path: tuple[str, ...] = ()
    ) -> list[str]:
        lines: list[str] = []
        if path:
            lines.append("[" + ".".join(json.dumps(key) for key in path) + "]")
        for key, value in values.items():
            if not isinstance(value, dict):
                lines.append(f"{json.dumps(key)} = {json.dumps(value)}")
        for key, value in values.items():
            if isinstance(value, dict):
                lines.extend(tables(value, path + (key,)))
        return lines

    return (
        f"include = {json.dumps(str(base))}\n\n"
        + "\n".join(tables(overrides))
        + "\n"
    )


def configured_backend(physics_config: Path) -> str:
    """Return the pose_estimator backend configured for live sessions."""
    overrides = tomllib.loads(physics_config.read_text(encoding="utf-8"))
    backend = (
        overrides.get("subsystems", {})
        .get("pose_estimator", {})
        .get("backend")
    )
    if backend is not None:
        return backend
    base = physics_config.parent / overrides["include"]
    for entry in tomllib.loads(base.read_text(encoding="utf-8")).get(
        "subsystems", []
    ):
        if entry.get("name") == "pose_estimator":
            subsystem = base.parent / entry["path"]
            return tomllib.loads(subsystem.read_text(encoding="utf-8"))[
                "subsystem"
            ]["backend"]
    raise ValueError(f"no pose_estimator subsystem in {base}")


def replay_config(
    physics_config: Path,
    backend: str,
    cameras: Sequence[str],
    *,
    vision_node: str | None = None,
) -> str:
    """Odometry-only replay config remapping camera topics to unrecorded ones."""
    remap = (
        {
            f"/{vision_node}/state/{camera}": f"/{vision_node}/state/{camera}/none"
            for camera in cameras
        }
        if vision_node
        else {f"/{camera}/state": f"/{camera}/state/none" for camera in cameras}
    )
    return overlay_config(
        physics_config,
        {
            "pose_estimator": {
                "backend": backend,
                "remap": remap,
            }
        },
    )


def scenario_config(
    physics_config: Path,
    mount_error_preset: Mapping[str, Mapping[str, float]],
    min_yaw_std_rad: float | None = None,
    timestamp_lag_us: int = 0,
    latency_offset_us: int = 0,
    backend: str | None = None,
    *,
    vision_node: str | None = None,
) -> str:
    """Live camera overlays; `backend` also selects the estimator for replays."""
    overrides: dict[str, dict[str, Any]]
    if vision_node:
        vision_override: dict[str, Any] = {
            "cameras": {
                name: dict(
                    error,
                    sim_timestamp_lag_us=timestamp_lag_us,
                    latency_offset_us=latency_offset_us,
                )
                for name, error in mount_error_preset.items()
            }
        }
        if min_yaw_std_rad is not None:
            vision_override["min_yaw_std_rad"] = min_yaw_std_rad
        overrides = {vision_node: vision_override}
    else:
        overrides = {
            name: {
                "camera": dict(
                    error,
                    sim_timestamp_lag_us=timestamp_lag_us,
                    latency_offset_us=latency_offset_us,
                )
            }
            for name, error in mount_error_preset.items()
        }
        if min_yaw_std_rad is not None:
            for values in overrides.values():
                values["min_yaw_std_rad"] = min_yaw_std_rad
    if backend is not None:
        overrides["pose_estimator"] = {"backend": backend}
    return overlay_config(physics_config, overrides)


def _resolve_tool(
    files: Any, env_var: str, fallback_rlocations: Sequence[str]
) -> Path:
    if env_var and env_var in os.environ:
        return talos_binary(env_var)
    for rlocation in fallback_rlocations:
        resolved = files.Rlocation(rlocation)
        if resolved:
            return Path(resolved)
    raise FileNotFoundError(
        f"cannot resolve binary via {env_var} or {fallback_rlocations}"
    )


def run_scenario(
    config: AccuracyConfig,
    duration_s: float,
    output_dir: Path | str,
    *,
    min_yaw_std_rad: float | None = None,
    lag_duration_s: float | None = None,
    backends: Sequence[str] | None = None,
    fallback_root: Path | None = None,
) -> tuple[dict[str, Any], Path]:
    """Score each backend's input replays of three live sessions plus live baseline."""
    started = time.monotonic()
    selected_backends = config.backends if backends is None else tuple(backends)
    effective_lag_s = duration_s if lag_duration_s is None else lag_duration_s
    if not math.isfinite(effective_lag_s) or effective_lag_s <= 0:
        raise ValueError("lag duration must be finite and positive")
    if not math.isfinite(duration_s) or duration_s <= 0:
        raise ValueError("duration must be finite and positive")
    if min_yaw_std_rad is not None and (
        not math.isfinite(min_yaw_std_rad) or min_yaw_std_rad < 0
    ):
        raise ValueError("yaw std floor must be finite and nonnegative")
    if not selected_backends or any(
        backend not in BACKENDS for backend in selected_backends
    ):
        raise ValueError(f"backends must be a nonempty subset of {BACKENDS}")

    files = runfiles.Create()
    if files is None:
        raise RuntimeError("Bazel runfiles unavailable")
    root = workspace(fallback_root=fallback_root)
    physics_config = root / config.config_rel
    if not physics_config.is_file():
        found = files.Rlocation(f"{root.name}/{config.config_rel}")
        if not found:
            raise FileNotFoundError(
                f"cannot locate {config.config_rel} under {root}"
            )
        physics_config = Path(found)
        rel_depth = len(Path(config.config_rel).parts)
        root = physics_config.parents[rel_depth - 1]

    launcher = _resolve_tool(
        files,
        config.launcher_env_var,
        ("talos/talOS/launcher/launcher", "_main/talOS/launcher/launcher"),
    )
    dumper = _resolve_tool(
        files,
        config.log_dump_env_var,
        ("talos/talOS/launcher/log_dump", "_main/talOS/launcher/log_dump"),
    )
    out_path = Path(output_dir).absolute()
    out_path.mkdir(parents=True, exist_ok=True)
    destination = Path(tempfile.mkdtemp(prefix="accuracy-", dir=out_path))
    env = dict(
        os.environ,
        **files.EnvVars(),
        TALOS_SHM_NAMESPACE=f"accuracy-{uuid.uuid4().hex}",
    )
    env.pop("BUILD_WORKSPACE_DIRECTORY", None)
    live_backend = configured_backend(physics_config)
    results: dict[str, Any] = {"metrics": {}, "timing": {}}
    replays: list[tuple[str, str, Path, str]] = []

    with tempfile.TemporaryDirectory(prefix="accuracy-launcher-") as temporary:
        cwd = Path(temporary)
        link_bazel_bin(cwd, root=root)
        for name, lag_us, offset_us, seconds in (
            ("fused", 0, 0, duration_s),
            ("fused-lag-uncorrected", config.timestamp_lag_us, 0, effective_lag_s),
            (
                "fused-lag-corrected",
                config.timestamp_lag_us,
                config.timestamp_lag_us,
                effective_lag_s,
            ),
        ):
            live_config = destination / f"{name}.toml"
            live_config.write_text(
                scenario_config(
                    physics_config,
                    config.mount_error_preset,
                    min_yaw_std_rad,
                    lag_us,
                    offset_us,
                    vision_node=config.vision_node,
                ),
                encoding="utf-8",
            )
            env["TALOS_SHM_NAMESPACE"] = f"accuracy-{uuid.uuid4().hex}"
            gateway_port, bridge_port = udp_ports()
            gateway_args = [
                "--physics",
                "--wheel-radius-error",
                str(config.wheel_radius_error),
                "--wheel-slip-gain",
                str(config.wheel_slip_gain),
                "--gyro-drift-radps",
                str(config.gyro_drift_radps),
                "--mode-schedule",
                f"disabled:1,auto:{seconds}",
            ]
            args = [
                "--config",
                str(live_config),
                "--sim",
                "--start-sim-gateway",
                "--remote",
                "127.0.0.1",
                "--remote-port",
                str(gateway_port),
                "--local-port",
                str(bridge_port),
                "--output-dir",
                str(destination / name),
                "--duration-s",
                str(seconds + 1),
            ]
            for arg in gateway_args:
                args.extend(["--sim-gateway-arg", arg])
            try:
                _run_launcher(
                    launcher,
                    args,
                    cwd,
                    env,
                    destination / f"{name}.txt",
                    seconds + _LAUNCHER_OVERHEAD_TIMEOUT_S,
                )
            finally:
                remove_autonomous_progress(env["TALOS_SHM_NAMESPACE"])
            session = _session_directory(
                destination / name, destination / f"{name}.txt", dumper, env
            )
            camera_logs = (
                [session / f"{config.vision_node}.tlog"]
                if config.vision_node
                else [session / f"{camera}.tlog" for camera in config.cameras]
            )
            records = _dump_records(
                dumper,
                camera_logs,
                config.cameras,
                session / "drivetrain.tlog",
                session / "pose_estimator.tlog",
                env,
                truth_topic=config.truth_topic,
                drivetrain_topic=config.drivetrain_topic,
                estimate_topic=config.estimate_topic,
                vision_node=config.vision_node,
            )
            live_name = "fused-live" if name == "fused" else name
            results["timing"][live_name] = camera_timing(
                records, config.cameras, vision_node=config.vision_node
            )
            replays.extend(
                (
                    name,
                    backend,
                    session,
                    scenario_config(
                        physics_config,
                        config.mount_error_preset,
                        min_yaw_std_rad,
                        lag_us,
                        offset_us,
                        backend,
                        vision_node=config.vision_node,
                    ),
                )
                for backend in selected_backends
            )
            if name == "fused":
                results["metrics"][("fused-live", live_backend)] = score(
                    records,
                    truth_topic=config.truth_topic,
                    drivetrain_topic=config.drivetrain_topic,
                    estimate_topic=config.estimate_topic,
                )
                results["cameras"] = score_cameras(
                    records,
                    config.cameras,
                    truth_topic=config.truth_topic,
                    drivetrain_topic=config.drivetrain_topic,
                    vision_node=config.vision_node,
                )
                replays.extend(
                    (
                        "odometry-only",
                        backend,
                        session,
                        replay_config(
                            physics_config,
                            backend,
                            config.cameras,
                            vision_node=config.vision_node,
                        ),
                    )
                    for backend in selected_backends
                )

        def replay(
            run: str, backend: str, session: Path, text: str
        ) -> tuple[tuple[str, str], Metrics]:
            label = f"{run}-{backend}-replay"
            replay_config_path = destination / f"{label}.toml"
            replay_config_path.write_text(text, encoding="utf-8")
            replay_env = dict(
                env, TALOS_SHM_NAMESPACE=f"accuracy-{uuid.uuid4().hex}"
            )
            _run_launcher(
                launcher,
                [
                    "--config",
                    str(replay_config_path),
                    "--replay-inputs",
                    str(session),
                    "--only",
                    "pose_estimator",
                    "--session-id",
                    session.name,
                    "--output-dir",
                    str(destination / label),
                ],
                cwd,
                replay_env,
                destination / f"{label}.txt",
                _REPLAY_TIMEOUT_S,
            )
            replay_camera_logs = (
                [session / f"{config.vision_node}.tlog"]
                if config.vision_node
                else [session / f"{camera}.tlog" for camera in config.cameras]
            )
            replayed = _dump_records(
                dumper,
                replay_camera_logs,
                config.cameras,
                session / "drivetrain.tlog",
                destination / label / session.name / "pose_estimator.tlog",
                replay_env,
                truth_topic=config.truth_topic,
                drivetrain_topic=config.drivetrain_topic,
                estimate_topic=config.estimate_topic,
                vision_node=config.vision_node,
            )
            return (
                (run, backend),
                score(
                    replayed,
                    truth_topic=config.truth_topic,
                    drivetrain_topic=config.drivetrain_topic,
                    estimate_topic=config.estimate_topic,
                ),
            )

        with ThreadPoolExecutor(max_workers=os.cpu_count() or 1) as pool:
            for key, metrics in pool.map(lambda args: replay(*args), replays):
                results["metrics"][key] = metrics

    results["runtime_s"] = time.monotonic() - started
    report = markdown(
        results,
        config.cameras,
        backends=selected_backends,
        max_frame_period_us=config.max_frame_period_us,
    )
    (destination / "report.md").write_text(report + "\n", encoding="utf-8")
    return results, destination


def assert_accuracy_gate(
    test: Any,
    config: AccuracyConfig,
    *,
    run_scenario_fn: Callable[..., tuple[dict[str, Any], Path | None]] | None = None,
    duration_s: float | None = None,
    lag_duration_s: float | None = None,
) -> None:
    """Run paired virtual-clock accuracy gate assertions for `config`."""
    runner = run_scenario if run_scenario_fn is None else run_scenario_fn
    effective_duration_s = (
        config.test_duration_s if duration_s is None else duration_s
    )
    effective_lag_s = (
        config.test_lag_duration_s if lag_duration_s is None else lag_duration_s
    )
    directory = Path(
        tempfile.mkdtemp(
            prefix="accuracy-test-",
            dir=os.environ.get("TEST_UNDECLARED_OUTPUTS_DIR"),
        )
    )
    success = False
    try:
        results, _ = runner(
            config,
            effective_duration_s,
            directory,
            lag_duration_s=effective_lag_s,
        )
        table = markdown(
            results,
            config.cameras,
            backends=config.backends,
            max_frame_period_us=config.max_frame_period_us,
        )
        print("\n" + table, flush=True)
        metrics = results["metrics"]
        issues = camera_health_issues(
            results["timing"]["fused-live"],
            config.cameras,
            max_frame_period_us=config.max_frame_period_us,
        )
        if os.environ.get("TALOS_ACCURACY_REQUIRE_CAMERA_HEALTH") == "1":
            test.assertFalse(issues, table)
        if len(config.backends) >= 2:
            test.assertNotEqual(
                metrics[("fused", config.backends[0])],
                metrics[("fused", config.backends[1])],
                table,
            )
        subtest_failed = False
        for backend in config.backends:
            fused = metrics[("fused", backend)]
            odometry = metrics[("odometry-only", backend)]
            with test.subTest(backend=backend):
                try:
                    test.assertEqual(fused.samples, odometry.samples, table)
                    improvement = odometry.position_rms_m - fused.position_rms_m
                    print(
                        f"{backend} paired fusion position RMS improvement: "
                        f"{improvement:.4f} m; "
                        + (
                            "REQUIRED (camera throughput sufficient)"
                            if not issues
                            else "NOT EVALUATED (INSUFFICIENT camera throughput)"
                        ),
                        flush=True,
                    )
                    live = metrics.get(("fused-live", backend))
                    for result in (fused,) if live is None else (fused, live):
                        test.assertLess(
                            result.position_rms_m, config.rms_pos_limit_m, table
                        )
                        test.assertLess(
                            result.heading_rms_deg, config.rms_yaw_limit_deg, table
                        )
                        test.assertGreater(result.accepted, 0, table)
                    uncorrected = metrics[("fused-lag-uncorrected", backend)]
                    corrected = metrics[("fused-lag-corrected", backend)]
                    test.assertGreater(uncorrected.accepted, 0, table)
                    test.assertGreater(corrected.accepted, 0, table)
                    ratio = (
                        f"{uncorrected.position_rms_m / corrected.position_rms_m:.2f}x"
                        if corrected.position_rms_m > 0
                        else "inf"
                    )
                    print(
                        f"{backend} latency correction position RMS improvement: "
                        f"{uncorrected.position_rms_m - corrected.position_rms_m:.4f} m "
                        f"({ratio})",
                        flush=True,
                    )
                except BaseException:
                    subtest_failed = True
                    raise
            with test.subTest(backend=backend, check="paired_fusion_improvement"):
                try:
                    if issues:
                        test.skipTest(
                            "Fusion improvement NOT EVALUATED "
                            "(INSUFFICIENT camera throughput): "
                            + "; ".join(issues)
                        )
                    test.assertLess(
                        fused.position_rms_m, odometry.position_rms_m, table
                    )
                except test.failureException:
                    subtest_failed = True
                    raise
                except Exception as exc:
                    if type(exc).__name__ == "SkipTest":
                        raise
                    subtest_failed = True
                    raise
        success = not subtest_failed
    finally:
        if success:
            shutil.rmtree(directory)
        else:
            print(f"Accuracy test artifacts retained: {directory}", flush=True)


def main(config: AccuracyConfig, argv: Sequence[str] | None = None) -> int:
    """CLI entry point for reporting fused/odometry accuracy across repeats."""
    parser = argparse.ArgumentParser(
        description="Report fused/odometry accuracy and per-camera covariance consistency."
    )
    parser.add_argument(
        "--duration-s",
        type=int,
        default=config.default_duration_s,
        help=(
            "autonomous seconds after one disabled second "
            f"(default: {config.default_duration_s})"
        ),
    )
    parser.add_argument(
        "--repeat",
        type=int,
        default=3,
        help="independent scenarios to summarize (default: 3)",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="retain sessions and report under this directory",
    )
    parser.add_argument(
        "--keep",
        action="store_true",
        help="retain logs in a temporary directory without --output-dir",
    )
    parser.add_argument(
        "--min-yaw-std-rad",
        type=float,
        help="override camera yaw std floor for calibration sweeps (radians)",
    )
    args = parser.parse_args(argv)
    if args.duration_s <= 0:
        parser.error("--duration-s must be positive")
    if args.repeat <= 0:
        parser.error("--repeat must be positive")
    if args.output_dir is not None:
        directory: Any = nullcontext(args.output_dir)
    elif args.keep:
        directory = nullcontext(Path(tempfile.mkdtemp(prefix="talos-accuracy-")))
    else:
        directory = tempfile.TemporaryDirectory(prefix="talos-accuracy-")
    try:
        with directory as output:
            results: list[dict[str, Any]] = []
            root = Path(output)
            root.mkdir(parents=True, exist_ok=True)
            print(
                f"Injected timestamp lag: {config.timestamp_lag_us / 1000:g} ms; "
                "corrected run subtracts the same offset.\n"
            )
            if args.min_yaw_std_rad is not None:
                print(f"Yaw std floor override: {args.min_yaw_std_rad:g} rad\n")
            for number in range(args.repeat):
                result, destination = run_scenario(
                    config,
                    args.duration_s,
                    root,
                    min_yaw_std_rad=args.min_yaw_std_rad,
                )
                results.append(result)
                print(f"\nScenario {number + 1}/{args.repeat}\n")
                print(
                    markdown(
                        result,
                        config.cameras,
                        backends=config.backends,
                        max_frame_period_us=config.max_frame_period_us,
                    ),
                    flush=True,
                )
                if args.keep or args.output_dir is not None:
                    print(f"\nSession logs and report: {destination}")
            summary = summary_markdown(results, config.backends)
            print("\nIndependent-session summary\n\n" + summary, flush=True)
            (root / "summary.md").write_text(summary + "\n", encoding="utf-8")
            if args.keep or args.output_dir is not None:
                print(f"\nSummary: {root / 'summary.md'}")
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        print(f"accuracy_scenario: {error}", file=sys.stderr)
        return 1
    return 0
