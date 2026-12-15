"""Pure scoring and Markdown reporting for pose-estimator accuracy runs.

Decodes recorded truth, drivetrain, estimator, and camera logs; evaluates
position/heading RMS and per-camera normalized error & timing health; and
formats single-run and multi-scenario Markdown tables. REQ-DEV-05.
"""

from bisect import bisect_left, bisect_right
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import math
from typing import Any

from frc.simulation.sim_harness import decode_struct

ESTIMATE_TOPIC = "/pose_estimator/state"
TRUTH_TOPIC = "/sim/state"
DRIVETRAIN_TOPIC = "/drivetrain/state"
DEFAULT_MAX_FRAME_PERIOD_US = 25_000

_MODE_STALE_MS = 100.0
_PERCENTILE_95 = 0.95
_FLOOR_BISECT_ITERS = 60
_MIN_CAPTURED_NUM = 2
_MIN_CAPTURED_DEN = 3
_MIN_PROCESSED_NUM = 19
_MIN_PROCESSED_DEN = 20

# Report row order; each row is scored once per backend that produced it.
RUNS = (
    "odometry-only",
    "fused",
    "fused-live",
    "fused-lag-uncorrected",
    "fused-lag-corrected",
)
# Every pose_estimator `backend`; each replays the same recorded sessions.
BACKENDS = ("kalman", "factor_graph")
TIMING_RUNS = ("fused-live", "fused-lag-uncorrected", "fused-lag-corrected")


@dataclass(frozen=True)
class CameraMetrics:
    samples: int
    normalized_rms: tuple[float, float, float]
    normalized_abs_p95: tuple[float, float, float]
    yaw_rms_deg: float
    consistent_yaw_floor_rad: float | None


@dataclass(frozen=True)
class CameraTiming:
    frame_period_us: int
    dropped: int
    captured: int
    processed: int


@dataclass(frozen=True)
class Metrics:
    samples: int
    position_rms_m: float
    position_max_m: float
    heading_rms_deg: float
    heading_max_deg: float
    final_position_m: float
    final_heading_deg: float
    accepted: int
    rejected: int


def wrap(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def pose(message: Mapping[str, Any]) -> tuple[float, float, float]:
    p = message["pose"]
    return p["x_m"], p["y_m"], p["yaw_rad"]


def interpolate_truth(
    times: Sequence[int],
    poses: Sequence[tuple[float, float, float]],
    timestamp: int,
) -> tuple[float, float, float] | None:
    """Linear x/y and shortest-arc yaw interpolation; never extrapolate."""
    i = bisect_left(times, timestamp)
    if i < len(times) and times[i] == timestamp:
        return poses[i]
    if i == 0 or i == len(times):
        return None
    fraction = (timestamp - times[i - 1]) / (times[i] - times[i - 1])
    a, b = poses[i - 1], poses[i]
    return (
        a[0] + fraction * (b[0] - a[0]),
        a[1] + fraction * (b[1] - a[1]),
        wrap(a[2] + fraction * wrap(b[2] - a[2])),
    )


def score(
    records: Sequence[Mapping[str, Any]],
    *,
    truth_topic: str = TRUTH_TOPIC,
    drivetrain_topic: str = DRIVETRAIN_TOPIC,
    estimate_topic: str = ESTIMATE_TOPIC,
) -> Metrics:
    """Score valid samples while the drivetrain is freshly enabled."""
    truth: dict[int, tuple[float, float, float]] = {}
    modes: dict[float, bool] = {}
    estimates: dict[int, tuple[float, dict[str, Any]]] = {}
    for row in records:
        topic = row["topic"]
        if topic == truth_topic and row["kind"] == "MESSAGE":
            message = decode_struct(row["decoded"])
            truth[int(message["sample_time_ns"])] = pose(message)
        elif topic == drivetrain_topic and row["kind"] == "SEND":
            modes[row["event_ms"]] = decode_struct(row["decoded"])["enabled"]
        elif topic == estimate_topic and row["kind"] == "SEND":
            message = decode_struct(row["decoded"])
            estimates[int(message["sample_time_ns"])] = (
                row["event_ms"],
                message,
            )
    if not truth or not modes or not estimates:
        raise ValueError("missing truth, drivetrain, or estimator records")
    truth_times = sorted(truth)
    truth_poses = [truth[t] for t in truth_times]
    mode_times = sorted(modes)
    positions: list[float] = []
    headings: list[float] = []
    accepted = 0
    rejected = 0
    for timestamp, (event_ms, message) in sorted(estimates.items()):
        mode_i = bisect_right(mode_times, event_ms) - 1
        if mode_i < 0 or event_ms - mode_times[mode_i] >= _MODE_STALE_MS:
            continue
        if not modes[mode_times[mode_i]] or not message["valid"]:
            continue
        actual = interpolate_truth(truth_times, truth_poses, timestamp)
        if actual is None:
            continue
        estimate = pose(message)
        values = estimate + actual
        if not all(math.isfinite(v) for v in values):
            raise ValueError("non-finite pose in valid estimator/truth sample")
        positions.append(
            math.hypot(estimate[0] - actual[0], estimate[1] - actual[1])
        )
        headings.append(abs(math.degrees(wrap(estimate[2] - actual[2]))))
        accepted = int(message["observation_accepted_count"])
        rejected = int(message["observation_rejected_count"])
    if not positions:
        raise ValueError("no valid, truth-bracketed estimates during autonomous")
    return Metrics(
        len(positions),
        math.sqrt(sum(e * e for e in positions) / len(positions)),
        max(positions),
        math.sqrt(sum(e * e for e in headings) / len(headings)),
        max(headings),
        positions[-1],
        headings[-1],
        accepted,
        rejected,
    )


def percentile95(values: Sequence[float]) -> float:
    """Linearly interpolated 95th percentile of absolute normalized errors."""
    ordered = sorted(abs(value) for value in values)
    index = _PERCENTILE_95 * (len(ordered) - 1)
    lower = math.floor(index)
    upper = math.ceil(index)
    return ordered[lower] + (index - lower) * (ordered[upper] - ordered[lower])


def score_cameras(
    records: Sequence[Mapping[str, Any]],
    cameras: Sequence[str],
    *,
    truth_topic: str = TRUTH_TOPIC,
    drivetrain_topic: str = DRIVETRAIN_TOPIC,
    vision_node: str | None = None,
) -> dict[str, CameraMetrics]:
    """Score each valid camera sample once, against sample-time physical truth."""
    truth: dict[int, tuple[float, float, float]] = {}
    modes: dict[float, bool] = {}
    observations: dict[str, dict[int, tuple[float, dict[str, Any]]]] = {
        name: {} for name in cameras
    }
    camera_topics = (
        {f"/{vision_node}/state/{name}": name for name in cameras}
        if vision_node
        else {f"/{name}/state": name for name in cameras}
    )
    for row in records:
        topic = row["topic"]
        if topic == truth_topic and row["kind"] == "MESSAGE":
            message = decode_struct(row["decoded"])
            truth[int(message["sample_time_ns"])] = pose(message)
        elif topic == drivetrain_topic and row["kind"] == "SEND":
            modes[row["event_ms"]] = decode_struct(row["decoded"])["enabled"]
        elif topic in camera_topics and row["kind"] == "SEND":
            message = decode_struct(row["decoded"])
            observations[camera_topics[topic]][
                int(message["sample_time_ns"])
            ] = (row["event_ms"], message)
    if not truth or not modes:
        raise ValueError("missing truth or drivetrain records for camera scoring")
    truth_times = sorted(truth)
    truth_poses = [truth[t] for t in truth_times]
    mode_times = sorted(modes)
    results: dict[str, CameraMetrics] = {}
    for name, samples in observations.items():
        normalized: list[list[float]] = [[], [], []]
        yaw_errors: list[float] = []
        yaw_stds: list[float] = []
        for timestamp, (event_ms, message) in sorted(samples.items()):
            mode_i = bisect_right(mode_times, event_ms) - 1
            if (
                mode_i < 0
                or event_ms - mode_times[mode_i] >= _MODE_STALE_MS
                or not modes[mode_times[mode_i]]
                or not message["valid"]
            ):
                continue
            actual = interpolate_truth(truth_times, truth_poses, timestamp)
            if actual is None:
                continue
            observed = pose(message)
            stds = (
                message["x_std_m"],
                message["y_std_m"],
                message["yaw_std_rad"],
            )
            if not all(math.isfinite(v) for v in observed + actual + stds) or any(
                std <= 0 for std in stds
            ):
                raise ValueError(f"invalid pose/std dev in valid {name} sample")
            errors = (
                observed[0] - actual[0],
                observed[1] - actual[1],
                wrap(observed[2] - actual[2]),
            )
            for axis in range(3):
                normalized[axis].append(errors[axis] / stds[axis])
            yaw_errors.append(errors[2])
            yaw_stds.append(stds[2])
        if not yaw_errors:
            continue
        count = len(yaw_errors)
        rms = (
            math.sqrt(sum(e * e for e in normalized[0]) / count),
            math.sqrt(sum(e * e for e in normalized[1]) / count),
            math.sqrt(sum(e * e for e in normalized[2]) / count),
        )
        yaw_rms = math.sqrt(sum(e * e for e in yaw_errors) / count)
        floor: float | None = None
        if rms[2] > 1.0:
            low, high = 0.0, max(abs(e) for e in yaw_errors)
            for _ in range(_FLOOR_BISECT_ITERS):
                middle = (low + high) / 2.0
                mean_square = (
                    sum(
                        (error / max(std, middle)) ** 2
                        for error, std in zip(yaw_errors, yaw_stds)
                    )
                    / count
                )
                if mean_square > 1.0:
                    low = middle
                else:
                    high = middle
            floor = high
        results[name] = CameraMetrics(
            count,
            rms,
            (
                percentile95(normalized[0]),
                percentile95(normalized[1]),
                percentile95(normalized[2]),
            ),
            math.degrees(yaw_rms),
            floor,
        )
    return results


def camera_markdown(
    results: Mapping[str, CameraMetrics], cameras: Sequence[str]
) -> str:
    lines = [
        "| Camera | Samples | x normalized RMS | x abs p95 | y normalized RMS | y abs p95 | yaw normalized RMS | yaw abs p95 | Raw yaw RMS (deg) | Consistent yaw floor (rad) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name in cameras:
        if name not in results:
            lines.append(
                f"| {name} | 0 | n/a | n/a | n/a | n/a | n/a | n/a | n/a | n/a |"
            )
            continue
        metric = results[name]
        axes = " | ".join(
            f"{metric.normalized_rms[i]:.3f} | {metric.normalized_abs_p95[i]:.3f}"
            for i in range(3)
        )
        floor = (
            "n/a"
            if metric.consistent_yaw_floor_rad is None
            else f"{metric.consistent_yaw_floor_rad:.4f}"
        )
        lines.append(
            f"| {name} | {metric.samples} | {axes} | "
            f"{metric.yaw_rms_deg:.3f} | {floor} |"
        )
    return "\n".join(lines)


def camera_timing(
    records: Sequence[Mapping[str, Any]],
    cameras: Sequence[str],
    *,
    vision_node: str | None = None,
) -> dict[str, CameraTiming]:
    """Final per-camera cadence/loss counters, including disabled startup."""
    if vision_node:
        status_topic = f"/{vision_node}/status"
        latest_shared: tuple[float, dict[str, Any]] | None = None
        for record in records:
            if record["topic"] != status_topic or record["kind"] != "SEND":
                continue
            if latest_shared is None or record["event_ms"] >= latest_shared[0]:
                latest_shared = (
                    record["event_ms"],
                    decode_struct(record["decoded"]),
                )
        if latest_shared is None:
            raise ValueError("missing camera status records")
        message = latest_shared[1]
        timing = CameraTiming(
            int(message["frame_period_us"]),
            int(message["frames_dropped_count"]),
            int(message["frames_captured_count"]),
            int(message["frames_processed_count"]),
        )
        return {name: timing for name in cameras}

    topics = {f"/{name}/status": name for name in cameras}
    latest: dict[str, tuple[float, dict[str, Any]]] = {}
    for record in records:
        name = topics.get(record["topic"])
        if name is None or record["kind"] != "SEND":
            continue
        if name not in latest or record["event_ms"] >= latest[name][0]:
            latest[name] = (record["event_ms"], decode_struct(record["decoded"]))
    if len(latest) != len(cameras):
        raise ValueError("missing camera status records")
    return {
        name: CameraTiming(
            int(message["frame_period_us"]),
            int(message["frames_dropped_count"]),
            int(message["frames_captured_count"]),
            int(message["frames_processed_count"]),
        )
        for name, (_, message) in latest.items()
    }


def camera_health_issues(
    timings: Mapping[str, CameraTiming],
    cameras: Sequence[str],
    *,
    max_frame_period_us: int = DEFAULT_MAX_FRAME_PERIOD_US,
) -> list[str]:
    """Require >=2/3 scheduled captures, period <= max_frame_period_us, >=95% processed."""
    issues: list[str] = []
    for camera in cameras:
        timing = timings[camera]
        scheduled = timing.processed + timing.dropped
        if (
            not scheduled
            or timing.captured * _MIN_CAPTURED_DEN < scheduled * _MIN_CAPTURED_NUM
            or not 0 < timing.frame_period_us <= max_frame_period_us
            or not timing.captured
            or timing.processed * _MIN_PROCESSED_DEN
            < timing.captured * _MIN_PROCESSED_NUM
        ):
            issues.append(
                f"{camera}: period={timing.frame_period_us} us, "
                f"captured={timing.captured}/{scheduled} deadlines, "
                f"processed={timing.processed}/{timing.captured}"
            )
    return issues


def timing_markdown(
    results: Mapping[str, Mapping[str, CameraTiming]], cameras: Sequence[str]
) -> str:
    lines = [
        "| Run | Camera | frame_period_us | Dropped | Captured | Processed |",
        "|---|---|---:|---:|---:|---:|",
    ]
    for name in TIMING_RUNS:
        for camera in cameras:
            timing = results[name][camera]
            lines.append(
                f"| {name} | {camera} | {timing.frame_period_us} | "
                f"{timing.dropped} | {timing.captured} | {timing.processed} |"
            )
    return "\n".join(lines)


def rows(
    results: Mapping[str, Any], backends: Sequence[str] = BACKENDS
) -> list[tuple[str, str]]:
    """`(run, backend)` rows in `RUNS` order, with a run's backends adjacent."""
    return [
        (run, backend)
        for run in RUNS
        for backend in backends
        if (run, backend) in results["metrics"]
    ]


def markdown(
    results: Mapping[str, Any],
    cameras: Sequence[str],
    *,
    backends: Sequence[str] = BACKENDS,
    max_frame_period_us: int = DEFAULT_MAX_FRAME_PERIOD_US,
) -> str:
    lines = [
        "| Run | Backend | Samples | Position RMS (m) | Position max (m) | Heading RMS (deg) | Heading max (deg) | Final position (m) | Final heading (deg) | Accepted | Rejected |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for run, backend in rows(results, backends):
        m = results["metrics"][(run, backend)]
        lines.append(
            f"| {run} | {backend} | {m.samples} | {m.position_rms_m:.4f} | "
            f"{m.position_max_m:.4f} | {m.heading_rms_deg:.3f} | "
            f"{m.heading_max_deg:.3f} | {m.final_position_m:.4f} | "
            f"{m.final_heading_deg:.3f} | {m.accepted} | {m.rejected} |"
        )
    if "cameras" in results:
        lines.extend(["", camera_markdown(results["cameras"], cameras)])
    if "timing" in results:
        lines.extend(["", timing_markdown(results["timing"], cameras)])
        issues = camera_health_issues(
            results["timing"]["fused-live"],
            cameras,
            max_frame_period_us=max_frame_period_us,
        )
        health = (
            "Fusion improvement NOT EVALUATED: INSUFFICIENT camera "
            "throughput: " + "; ".join(issues)
            if issues
            else "Camera throughput sufficient; fusion improvement required."
        )
        lines.extend(["", health])
    if "runtime_s" in results:
        lines.extend(["", f"Total runtime: {results['runtime_s']:.1f} s"])
    return "\n".join(lines)


def summary_markdown(
    scenarios: Sequence[Mapping[str, Any]], backends: Sequence[str] = BACKENDS
) -> str:
    """Summarize independent sessions; never average away an individual report."""
    if not scenarios:
        raise ValueError("at least one scenario is required for a summary")
    lines = [
        "| Run | Backend | Position RMS mean (m) | min (m) | max (m) | Heading RMS mean (deg) | min (deg) | max (deg) |",
        "|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    for row in rows(scenarios[0], backends):
        cells = list(row)
        for getter, precision in (
            (lambda m: m.position_rms_m, 4),
            (lambda m: m.heading_rms_deg, 3),
        ):
            values = [getter(result["metrics"][row]) for result in scenarios]
            cells.extend(
                f"{value:.{precision}f}"
                for value in (
                    sum(values) / len(values),
                    min(values),
                    max(values),
                )
            )
        lines.append("| " + " | ".join(cells) + " |")
    elapsed = sum(result.get("runtime_s", 0.0) for result in scenarios)
    lines.extend(
        ["", f"Scenarios: {len(scenarios)}; total runtime: {elapsed:.1f} s"]
    )
    return "\n".join(lines)
