"""Shared host-stall, freeze-attribution, and process-sampling diagnostics.

Provides a single public diagnostic facade over `talOS.launcher.host_stalls`
(talOS/process/host_qualification.h, REQ-DEV-05, REQ-SAFE-31) shared by both
`frc/simulation/soak_runner.py` (for any robot repository's `SoakConfig`) and
`bench/main_processor/simulation/soak_test.py`:

- Re-exports `HostProbe`, `ProcessSampler`, `HostFreezes`, `Gap`, `Stall`,
  `TlogFile`, `load_logs`, `origin_ns`, `graph_silences`, `stalls`,
  `overlapping`, `gateway_ticks`, `parse_proc_stat`, `read_process_samples`,
  and `process_deltas` from `talOS.launcher.host_stalls` (which holds the
  platform-specific macOS `libSystem` / Linux `/proc` bindings).
- Centralizes shared soak diagnostic thresholds (`DEFAULT_STALL_MS`,
  `DEFAULT_PROBE_PERIOD_S`, `DEFAULT_SAMPLE_PERIOD_S`,
  `PROCESS_SAMPLES_FILENAME`, `HOST_UNQUALIFIED_PREFIX`).
- Provides `build_host_freezes`, `format_freeze_summary`,
  `extract_gateway_states`, `format_stall_report`, and `print_stalls` so every
  soak harness emits the exact same `[HOST_UNQUALIFIED]` attribution and
  per-gap stall breakdown.
"""

from collections.abc import Iterable, Sequence
import math
from pathlib import Path
from typing import Any

from talOS.launcher import host_stalls
from talOS.launcher.host_stalls import (  # noqa: F401
    Gap,
    HostFreezes,
    HostProbe,
    ProcessSampler,
    Stall,
    TlogFile,
    gateway_ticks,
    graph_silences,
    intersect_spans,
    load_logs,
    merge_spans,
    origin_ns,
    overlap,
    overlapping,
    parse_proc_stat,
    process_deltas,
    read_process_samples,
    stalls,
    subtract_spans,
)

# Shared threshold (ms) for late timers, member silences, graph-wide silences,
# and HostProbe wake lateness (talOS/process/host_qualification.h). On bare-metal macOS node
# timer lateness stays <= 0.38 ms (telemetry <= 1.24 ms), so 10 ms separates
# real stalls from ordinary scheduling jitter while erring toward failing the
# product on shorter hiccups.
DEFAULT_STALL_MS = 10.0
# 1 ms control-loop period for HostProbe (time-constraint parameters on macOS).
DEFAULT_PROBE_PERIOD_S = 0.001
# 20 ms sampling period places at least two process samples inside a 50 ms
# bridge owner timeout window.
DEFAULT_SAMPLE_PERIOD_S = 0.02
# Retained failure artifact filename for ProcessSampler CSV records.
PROCESS_SAMPLES_FILENAME = "process_samples.csv"
# Distinct failure prefix for spans excused only by whole-graph host freezes.
HOST_UNQUALIFIED_PREFIX = "[HOST_UNQUALIFIED]"
# Sim-gateway tick lateness (ms) reported individually in stall breakdowns.
GATEWAY_LATE_REPORT_MS = 1.0

_NS_PER_MS = 1_000_000
# Trailing sim_gateway state window (in gateway periods) after a request gap.
_GATEWAY_TAIL_PERIODS = 2


def build_host_freezes(
    logs: Iterable[TlogFile],
    baseline_ns: int,
    probe: HostProbe,
    *,
    stall_ms: float = DEFAULT_STALL_MS,
) -> tuple[HostFreezes, list[tuple[float, float]]]:
    """Build `(HostFreezes, silences)` from loaded logs and a stopped probe."""
    silences = host_stalls.graph_silences(logs, baseline_ns, stall_ms)
    probe_stalls_ms = [
        ((a - baseline_ns) / _NS_PER_MS, (b - baseline_ns) / _NS_PER_MS)
        for a, b in probe.stalls
    ]
    return (
        host_stalls.HostFreezes(probe_stalls_ms, silences, probe.qualified),
        silences,
    )


def format_freeze_summary(
    host: HostFreezes,
    silences: Sequence[tuple[float, float]],
    *,
    stall_ms: float = DEFAULT_STALL_MS,
) -> str:
    """Format the one-line whole-graph silence and frozen-span summary."""
    longest = max((b - a for a, b in host.frozen), default=0.0)
    return (
        f"graph silences over {stall_ms:g} ms: {len(silences)}; "
        f"frozen (probe stall and graph silence): {len(host.frozen)}, "
        f"longest {longest:.1f} ms"
    )


def extract_gateway_states(
    rows: Iterable[dict[str, Any]],
) -> list[tuple[float, int, int]]:
    """Extract `(now_ms, sample_time_us, sequence)` from `hardware_node`
    `/hw/state` JSONL rows."""
    return [
        (
            row["now_ms"],
            row["hardware"]["sample_time_us"],
            row["hardware"]["sequence"],
        )
        for row in rows
        if row.get("kind") == "SEND"
        and "sample_time_us" in row.get("hardware", {})
    ]


def format_stall_report(
    logs: Iterable[TlogFile],
    baseline_ns: int,
    gateway_period_ms: float,
    over: Sequence[tuple[str, float, float, bool]],
    events_ms: Sequence[tuple[str, str, float, float]],
    samples_path: Path | str | None,
    states: Sequence[tuple[float, int, int]],
    *,
    stall_ms: float = DEFAULT_STALL_MS,
) -> list[str]:
    """Format one diagnostic block per `(owner, start_ms, end_ms, excused)` gap.

    Includes overlapping member late timers/silences, injected faults,
    sim-gateway tick lateness, and per-member process resource deltas.
    """
    if not math.isfinite(gateway_period_ms) or gateway_period_ms <= 0.0:
        raise ValueError(
            f"gateway_period_ms must be finite and > 0: {gateway_period_ms}"
        )
    all_stalls = host_stalls.stalls(logs, baseline_ns, stall_ms)
    ticks = host_stalls.gateway_ticks(states, gateway_period_ms)
    samples = (
        host_stalls.read_process_samples(samples_path, baseline_ns)
        if samples_path is not None and Path(samples_path).is_file()
        else {}
    )
    reports: list[str] = []
    for name, a, b, excused in over:
        lines = [
            f"{name} request gap [{a:.1f}, {b:.1f}] {b - a:.1f} ms"
            f"{' (across a fault on it)' if excused else ''}:"
        ]
        lines += [
            f"  stall: {s.describe()}"
            for s in host_stalls.overlapping(all_stalls, a, b)
        ]
        lines += [
            f"  fault: {action} {node} [{s:.1f}, {e:.1f}]"
            for action, node, s, e in events_ms
            if s < b and e > a
        ]
        late = [
            (t, ms)
            for t, ms in ticks
            if a <= t <= b + _GATEWAY_TAIL_PERIODS * gateway_period_ms
        ]
        if late:
            worst = max(late, key=lambda tick: tick[1])
            late_list = (
                ", ".join(
                    f"{ms:.1f} at {t:.1f}"
                    for t, ms in late
                    if ms > GATEWAY_LATE_REPORT_MS
                )
                or "none"
            )
            lines.append(
                f"  sim_gateway: {len(late)} ticks received, latest "
                f"{worst[1]:.1f} ms late (State received at {worst[0]:.1f}); "
                f"late over {GATEWAY_LATE_REPORT_MS:g} ms: {late_list}"
            )
        for member, t0, t1, cpu, pageins, delay in host_stalls.process_deltas(
            samples, a, b
        ):
            lines.append(
                f"  process: {member} [{t0:.1f}, {t1:.1f}] cpu {cpu:.2f} ms, "
                f"page-ins {pageins}"
                + ("" if delay is None else f", run delay {delay:.2f} ms")
            )
        reports.append("\n".join(lines))
    return reports


def print_stalls(
    logs: Iterable[TlogFile],
    baseline_ns: int,
    gateway_period_ms: float,
    over: Sequence[tuple[str, float, float, bool]],
    events_ms: Sequence[tuple[str, str, float, float]],
    samples_path: Path | str | None,
    states: Sequence[tuple[float, int, int]],
    *,
    stall_ms: float = DEFAULT_STALL_MS,
) -> None:
    """Print formatted stall breakdowns for every gap in `over`."""
    for block in format_stall_report(
        logs,
        baseline_ns,
        gateway_period_ms,
        over,
        events_ms,
        samples_path,
        states,
        stall_ms=stall_ms,
    ):
        print(block, flush=True)
