"""Shared simulation harness helpers for talOS robot tests and accuracy runs.

Centralizes workspace/runfile resolution, `bazel-bin` staging, launcher
environment and macOS realtime checks, `log_dump` JSONL decoding (hardware
packets and reflection-decoded FlatBuffers structs), v7/v8 `.tlog` timestamp
headers, POSIX shared-memory cleanup (including autonomous progress records),
and dense actuation-window assertions.

Wall-clock reads and sleeps stay in calling `*_test.py` files so
`lint_test_time.py` audits every test's real-clock usage directly.
"""

from _posixshmem import shm_unlink
from collections.abc import Iterable
import json
import math
import os
from pathlib import Path
import re
import struct
import sys
import time
import tomllib
from typing import Any

from python.runfiles import runfiles
from talOS.memory.shm_name import shm_name

NEUTRAL = ("neutral", 0, 0.0, 0.0)

# Nodes stamp dispatch logs with CLOCK_MONOTONIC_RAW on macOS (which counts
# host sleep) and CLOCK_MONOTONIC on Linux (talOS/events/poller.h).
NODE_CLOCK = (
    time.CLOCK_MONOTONIC_RAW if sys.platform == "darwin" else time.CLOCK_MONOTONIC
)

# Shared-memory segments `@talos//talOS/simulation:sim_gateway --physics`
# creates when launched standalone without the launcher.
PHYSICS_GATEWAY_SHM_TOPICS = (
    "/sim/state",
    "/sim/state/chassis",
    "/talos_registry.6",
)

DEFAULT_MAX_GAP_MS = 30
MIN_WINDOW_SAMPLES = 3
MIN_DRIVE_VELOCITY_RPS = 0.1

# Matches frc::autonomous::kProgressObject (frc/autonomous/progress.h).
AUTONOMOUS_PROGRESS_OBJECT = "/autonomous/progress"

# talOS/events/log/format.h v7/v8 dispatch-log framing constants and
# talOS/events/context.h EventKind::SEND.
_TLOG_MAGIC = b"TALOSLOG"
_TLOG_VERSIONS = (7, 8)
_TLOG_HEADER_BYTES = 120
_TLOG_MANIFEST_ENTRY_BYTES = 112
_TLOG_RECORD_HEADER_BYTES = 64
_TLOG_ORIGIN_OFFSET_BYTES = 24
_TLOG_MANIFEST_COUNT_OFFSET_BYTES = 40
_TLOG_SCHEMA_BYTES_OFFSET_BYTES = 112
_TLOG_MANIFEST_NAME_START_BYTES = 32
_TLOG_MANIFEST_NAME_END_BYTES = 96
_TLOG_MANIFEST_NAME_SLICE = slice(
    _TLOG_MANIFEST_NAME_START_BYTES, _TLOG_MANIFEST_NAME_END_BYTES
)
_TLOG_REC_KIND_OFFSET_BYTES = 4
_TLOG_REC_EVENT_TIME_OFFSET_BYTES = 16
_TLOG_REC_NOW_OFFSET_BYTES = 24
_TLOG_REC_STORED_OFFSET_BYTES = 60
_TLOG_EVENT_KIND_SEND = 4

# Hardware device sections in robot.toml (talOS/configuration/parse_hardware.cc).
_DEVICE_KINDS = (
    "motors",
    "sensors",
    "digital_inputs",
    "digital_outputs",
    "analog_inputs",
    "encoders",
    "pwm_outputs",
)
_ACTUATION_LOOP_TIERS = ("control", "bridge")
_BARE_KEY_RE = re.compile(r"\b([A-Za-z_]\w*)\s*:")


def workspace(fallback_root: Path | None = None) -> Path:
    """Resolve the repository root inside Bazel runfiles or a checkout."""
    test_srcdir = os.environ.get("TEST_SRCDIR")
    test_workspace = os.environ.get("TEST_WORKSPACE")
    if test_srcdir and test_workspace:
        return Path(test_srcdir) / test_workspace
    if fallback_root is not None:
        return Path(fallback_root)
    return Path(os.environ.get("BUILD_WORKSPACE_DIRECTORY") or Path.cwd())


def talos_binary(variable: str) -> Path:
    """Resolve a Bazel runfile binary passed via env (`$(rlocationpath ...)`)."""
    rlocation = os.environ[variable]
    resolver = runfiles.Create()
    if resolver is None:
        raise RuntimeError(f"Bazel runfiles unavailable for {variable}")
    resolved = resolver.Rlocation(rlocation)
    if not resolved:
        raise RuntimeError(f"{variable} runfile not found: {rlocation}")
    return Path(resolved)


def link_bazel_bin(directory: Path, root: Path | None = None) -> None:
    """Stage `directory/bazel-bin` for launcher node resolution from runfiles."""
    source_root = workspace() if root is None else Path(root)
    bazel_bin = Path(directory) / "bazel-bin"
    bazel_bin.mkdir()
    for entry in source_root.iterdir():
        (bazel_bin / entry.name).symlink_to(entry)
    (bazel_bin / "external").symlink_to(
        source_root.parent, target_is_directory=True
    )


def launcher_env(**extra: str) -> dict[str, str]:
    """Launcher environment for a full-graph sim test (realtime on macOS)."""
    env = dict(os.environ, **extra)
    if sys.platform == "darwin":
        env["TALOS_REALTIME"] = "1"
    return env


def assert_realtime(
    test: Any, launcher_output: str, manifest: dict[str, Any] | None = None
) -> None:
    """Fail a macOS run whose bridge or control loops fell back to timeshare."""
    if sys.platform != "darwin":
        return
    test.assertNotIn("talos: realtime scheduling incomplete", launcher_output)
    if manifest is None:
        return
    actuation = {
        node["name"]: node.get("realtime")
        for node in manifest["nodes"]
        if node.get("loop_tier") in _ACTUATION_LOOP_TIERS
    }
    test.assertIn("hardware_node", actuation, launcher_output)
    test.assertEqual(
        {name: grant for name, grant in actuation.items() if grant != "full"},
        {},
        launcher_output,
    )


def device_layout(config: Path | str) -> list[tuple[int, str, str, str]]:
    """Mirror robot.toml's documented sorted logical-ID and device order."""
    config_path = Path(config)
    robot = tomllib.loads(config_path.read_text(encoding="utf-8"))
    subsystems = robot["subsystems"]
    devices: list[tuple[str, str, str]] = []
    if isinstance(subsystems, dict):
        entries = list(subsystems.items())
    else:
        entries = [
            (
                subsystem["name"],
                tomllib.loads(
                    (config_path.parent / subsystem["path"]).read_text(
                        encoding="utf-8"
                    )
                ),
            )
            for subsystem in subsystems
        ]
    for subsystem_name, document in entries:
        for kind in _DEVICE_KINDS:
            devices.extend(
                (subsystem_name, name, kind) for name in document.get(kind, {})
            )
    return [(i, *device) for i, device in enumerate(sorted(devices), 1)]


def decode_struct(text: str) -> Any:
    """Parse log_dump's reflection-decoded struct text (bare keys, JSON values).

    Supports numeric/bool/nested/array structs (no unquoted enums or strings);
    json retains exact uint64 integers.
    """
    return json.loads(_BARE_KEY_RE.sub(r'"\1":', text))


def hardware(row: dict[str, Any]) -> dict[str, Any]:
    """Return log_dump's decoded hardware packet (talOS/launcher/hardware_record.h)."""
    decoded = row.get("hardware")
    if not isinstance(decoded, dict) or "error" in decoded:
        raise ValueError(f"undecoded hardware packet: {decoded}")
    return decoded


def motor_requests(
    row: dict[str, Any],
) -> dict[int, tuple[str, int, float, float]]:
    """Return each requested motor's `(mode, slot, demand, feedforward_v)`, by id."""
    return {
        m["id"]: (m["mode"], m["slot"], m["demand"], m["feedforward_v"])
        for m in hardware(row)["motors"]
    }


def joystick(
    row: dict[str, Any], port: int = 0
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Return `(hardware_packet, joystick)` for `port`, failing if disconnected."""
    data = hardware(row)
    stick = next((j for j in data["joysticks"] if j["port"] == port), None)
    if stick is None:
        raise ValueError("scripted joystick disconnected")
    return data, stick


def ds_snapshot(row: dict[str, Any]) -> tuple[int, float]:
    """Return `(flags, axis_1)` from a Driver Station JSONL row."""
    data, stick = joystick(row)
    return data["flags"], stick["axes"][1]


def ds_buttons(row: dict[str, Any]) -> int:
    """Return the port-0 button bitmask from a Driver Station JSONL row."""
    return joystick(row)[1]["buttons"]


def _read_tlog_header(stream: Any, path: Path) -> tuple[int, int, int, int]:
    header = stream.read(_TLOG_HEADER_BYTES)
    if len(header) != _TLOG_HEADER_BYTES:
        raise ValueError(f"truncated log file header: {path}")
    magic, version, header_bytes = struct.unpack_from("<8sII", header)
    if (
        magic != _TLOG_MAGIC
        or version not in _TLOG_VERSIONS
        or header_bytes < _TLOG_HEADER_BYTES
    ):
        raise ValueError(f"unsupported log format: {path}")
    (origin_ns,) = struct.unpack_from("<q", header, _TLOG_ORIGIN_OFFSET_BYTES)
    (manifests,) = struct.unpack_from(
        "<I", header, _TLOG_MANIFEST_COUNT_OFFSET_BYTES
    )
    (schema_bytes,) = struct.unpack_from(
        "<Q", header, _TLOG_SCHEMA_BYTES_OFFSET_BYTES
    )
    return header_bytes, origin_ns, manifests, schema_bytes


def log_baseline_ns(session: Path | str | Iterable[Path | str]) -> int:
    """Find log_dump's exact origin by walking v7/v8 `.tlog` record headers."""
    if isinstance(session, (str, os.PathLike)):
        session_path = Path(session)
        paths: Iterable[Path | str] = (
            sorted(session_path.glob("*.tlog"))
            if session_path.is_dir()
            else [session_path]
        )
    else:
        paths = session
    baseline: int | None = None
    for raw_path in paths:
        path = Path(raw_path)
        with path.open("rb") as stream:
            header_bytes, _, manifests, schema_bytes = _read_tlog_header(
                stream, path
            )
            stream.seek(
                header_bytes
                + _TLOG_MANIFEST_ENTRY_BYTES * manifests
                + schema_bytes
            )
            while record := stream.read(_TLOG_RECORD_HEADER_BYTES):
                if len(record) != _TLOG_RECORD_HEADER_BYTES:
                    raise ValueError(f"truncated log header: {path}")
                (timestamp,) = struct.unpack_from(
                    "<q", record, _TLOG_REC_EVENT_TIME_OFFSET_BYTES
                )
                baseline = (
                    timestamp if baseline is None else min(baseline, timestamp)
                )
                (stored,) = struct.unpack_from(
                    "<I", record, _TLOG_REC_STORED_OFFSET_BYTES
                )
                stream.seek(stored, 1)
    if baseline is None:
        raise ValueError("no recorded events")
    return baseline


def restart_timeline(
    path: Path | str, topic: str
) -> tuple[int, int | None, int | None]:
    """Return `(loop_origin_ns, first_record_ns, first_send_ns)` for a `.tlog`."""
    tlog = Path(path)
    with tlog.open("rb") as stream:
        header_bytes, origin, manifests, schema_bytes = _read_tlog_header(
            stream, tlog
        )
        stream.seek(header_bytes)
        ids: set[int] = set()
        for _ in range(manifests):
            entry = stream.read(_TLOG_MANIFEST_ENTRY_BYTES)
            if len(entry) != _TLOG_MANIFEST_ENTRY_BYTES:
                raise ValueError(f"truncated log manifest: {tlog}")
            name = (
                entry[_TLOG_MANIFEST_NAME_SLICE]
                .split(b"\0", 1)[0]
                .decode(errors="replace")
            )
            if name == topic:
                ids.add(struct.unpack_from("<H", entry, 0)[0])
        stream.seek(
            header_bytes + _TLOG_MANIFEST_ENTRY_BYTES * manifests + schema_bytes
        )
        first: int | None = None
        send: int | None = None
        while (
            record := stream.read(_TLOG_RECORD_HEADER_BYTES)
        ) and len(record) == _TLOG_RECORD_HEADER_BYTES:
            kind, source = struct.unpack_from(
                "<HH", record, _TLOG_REC_KIND_OFFSET_BYTES
            )
            (now,) = struct.unpack_from("<q", record, _TLOG_REC_NOW_OFFSET_BYTES)
            first = now if first is None else first
            if kind == _TLOG_EVENT_KIND_SEND and source in ids:
                send = now
                break
            (stored,) = struct.unpack_from(
                "<I", record, _TLOG_REC_STORED_OFFSET_BYTES
            )
            stream.seek(stored, 1)
    return origin, first, send


def assert_window(
    test: Any,
    rows: list[dict[str, Any]],
    start_ms: float,
    end_ms: float,
    max_gap_ms: float = DEFAULT_MAX_GAP_MS,
) -> list[dict[str, Any]]:
    """Return rows in `[start_ms, end_ms)`, requiring dense recorded output."""
    samples = [row for row in rows if start_ms <= row["now_ms"] < end_ms]
    test.assertGreaterEqual(
        len(samples),
        MIN_WINDOW_SAMPLES,
        f"missing samples in [{start_ms}, {end_ms})",
    )
    # A quiet/missing recorder cannot masquerade as safe outputs.
    times = [start_ms] + [row["now_ms"] for row in samples] + [end_ms]
    test.assertLessEqual(
        max(b - a for a, b in zip(times, times[1:])),
        max_gap_ms,
        f"output gap in [{start_ms}, {end_ms})",
    )
    return samples


def assert_driving(
    test: Any,
    rows: list[dict[str, Any]],
    start_ms: float,
    end_ms: float,
    drive_ids: list[int],
) -> None:
    """Require every drive motor to request nonzero velocity across the window."""
    test.assertTrue(drive_ids, "drive_ids must not be empty")
    samples = assert_window(test, rows, start_ms, end_ms)
    test.assertTrue(
        all(
            all(
                motor_id in requests
                and requests[motor_id][0] == "velocity"
                and math.isfinite(requests[motor_id][2])
                and abs(requests[motor_id][2]) > MIN_DRIVE_VELOCITY_RPS
                for motor_id in drive_ids
            )
            for row in samples
            for requests in (motor_requests(row),)
        ),
        "missing nonzero velocity requests",
    )


def assert_neutral(
    test: Any,
    rows: list[dict[str, Any]],
    start_ms: float,
    end_ms: float,
    motor_ids: list[int],
) -> None:
    """Require every listed motor to be strictly NEUTRAL across the window."""
    test.assertTrue(motor_ids, "motor_ids must not be empty")
    for row in assert_window(test, rows, start_ms, end_ms):
        requests = motor_requests(row)
        for motor in motor_ids:
            test.assertIn(
                motor, requests, f"motor {motor} missing at {row['now_ms']} ms"
            )
            test.assertEqual(
                requests[motor],
                NEUTRAL,
                f"motor {motor} active at {row['now_ms']} ms",
            )


def unlink_shm(topic: str, namespace: str) -> None:
    """Unlink a namespaced POSIX shared-memory segment if present."""
    try:
        shm_unlink(shm_name(topic, namespace))
    except FileNotFoundError:
        pass


def remove_autonomous_progress(namespace: str) -> None:
    """Unlink the autonomous progress SHM object in `namespace`, if present.

    The progress record persists across launcher restarts until host reboot
    (frc/autonomous/progress.h); harnesses running under an isolated
    TALOS_SHM_NAMESPACE own that namespace and unlink the record on exit.
    """
    unlink_shm(AUTONOMOUS_PROGRESS_OBJECT, namespace)


def isolated_shm_env(
    test: Any,
    namespace: str,
    topics: tuple[str, ...] = PHYSICS_GATEWAY_SHM_TOPICS,
) -> dict[str, str]:
    """Isolate SHM segments and registry locks in `namespace` and unlink on exit."""
    for topic in topics:
        test.addCleanup(unlink_shm, topic, namespace)
    env = os.environ.copy()
    # Unset TALOS_SHM_NAMESPACE and set TEST_TMPDIR so both ShmObjectName and
    # LockDirectory() (talOS/memory/lock_file.h) isolate into `namespace`.
    env.pop("TALOS_SHM_NAMESPACE", None)
    env["TEST_TMPDIR"] = namespace
    return env
