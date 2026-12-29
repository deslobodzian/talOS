"""Shared simulation harness helpers for talOS robot tests and accuracy runs.

Centralizes workspace/runfile resolution, `bazel-bin` staging, launcher
environment and macOS realtime checks, `log_dump` JSONL decoding (hardware
packets and reflection-decoded FlatBuffers structs), v7/v8 `.tlog` timestamp
headers, POSIX shared-memory cleanup (including autonomous progress records),
and dense actuation-window assertions.

Wall-clock reads and sleeps stay in calling `*_test.py` files so
`lint_test_time.py` audits every test's real-clock usage directly.
"""

from collections.abc import Callable, Iterable, Iterator, Sequence
import ctypes
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import tomllib
from typing import Any
import uuid

if sys.platform != "win32":
    from _posixshmem import shm_unlink
else:
    shm_unlink = None  # type: ignore[assignment]

from python.runfiles import runfiles
from talOS.build.udp_ports import udp_ports
from talOS.launcher import tlog_read
from talOS.memory.shm_name import shm_name

NEUTRAL = ("neutral", 0, 0.0, 0.0)

# Nodes stamp dispatch logs with CLOCK_MONOTONIC_RAW on macOS (which counts
# host sleep), CLOCK_MONOTONIC on Linux, and QPC (None here) on Windows
# (talOS/events/os/poller.h).
NODE_CLOCK = (
    None
    if sys.platform == "win32"
    else (
        time.CLOCK_MONOTONIC_RAW
        if sys.platform == "darwin"
        else time.CLOCK_MONOTONIC
    )
)

# Shared-memory segments `@talos//talOS/simulation:sim_gateway --physics`
# creates when launched standalone without the launcher.
PHYSICS_GATEWAY_SHM_TOPICS = (
    "/sim/state",
    "/sim/state/chassis",
    "/talos_registry.7",
)

DEFAULT_MAX_GAP_MS = 30
MIN_WINDOW_SAMPLES = 3
MIN_DRIVE_VELOCITY_RPS = 0.1

# Matches frc::autonomous::kProgressObject (frc/autonomous/progress.h).
AUTONOMOUS_PROGRESS_OBJECT = "/autonomous/progress"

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
        (bazel_bin / entry.name).symlink_to(
            entry, target_is_directory=entry.is_dir()
        )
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
            header_bytes, _, manifests, _, schema_bytes = (
                tlog_read.read_tlog_header(stream, path)
            )
            stream.seek(
                header_bytes + tlog_read.ENTRY.size * manifests + schema_bytes
            )
            for _, _, event_ns, _ in tlog_read.iter_tlog_records(
                stream, path, allow_truncated=False
            ):
                baseline = (
                    event_ns if baseline is None else min(baseline, event_ns)
                )
    if baseline is None:
        raise ValueError("no recorded events")
    return baseline


def restart_timeline(
    path: Path | str, topic: str
) -> tuple[int, int | None, int | None]:
    """Return `(loop_origin_ns, first_record_ns, first_send_ns)` for a `.tlog`."""
    tlog = tlog_read.read_tlog(Path(path))
    ids = {
        source_id
        for source_id, source in tlog["sources"].items()
        if source["name"] == topic
    }
    first: int | None = None
    send: int | None = None
    for kind, source_id, _, now_ns in tlog["records"]:
        if first is None:
            first = now_ns
        if kind == tlog_read.SEND and source_id in ids:
            send = now_ns
            break
    return tlog["origin_ns"], first, send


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
    """Unlink a namespaced shared-memory segment if present."""
    if sys.platform == "win32":
        if topic == AUTONOMOUS_PROGRESS_OBJECT:
            mapped = shm_name(topic, namespace).lstrip("/")
            base = Path(tempfile.gettempdir())
            try:
                (base / f"talos-progress-{mapped}.shm").unlink()
            except FileNotFoundError:
                pass
        return
    assert shm_unlink is not None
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


_DEFAULT_MANIFEST_TIMEOUT_S = 30.0
_DEFAULT_POLL_INTERVAL_S = 0.01
_DEFAULT_WAIT_TIMEOUT_S = 30.0
_DEFAULT_KILL_REAP_TIMEOUT_S = 10.0
_DEFAULT_LOG_DUMP_TIMEOUT_S = 60.0


class SimSession:
    """Context manager for a launched full-graph simulation session.

    Handles `bazel-bin` staging, isolated `TALOS_SHM_NAMESPACE`, UDP port
    selection, `launcher` spawn in its own process group, `manifest.json`
    polling, `log_dump` JSONL decoding, artifact preservation on failure,
    autonomous progress SHM cleanup, and guaranteed `SIGKILL` process-group
    cleanup on exit.
    """

    def __init__(
        self,
        config: Path | str,
        *,
        duration_s: float,
        gateway_args: Sequence[str] = (),
        launcher_args: Sequence[str] = (),
        launcher_binary: Path | str | None = None,
        log_dump_binary: Path | str | None = None,
        namespace_prefix: str = "sim",
        tmp_prefix: str = "talos-sim-",
        output_root: Path | str | None = None,
        workspace_root: Path | None = None,
        stage_bazel_bin: bool = True,
        extra_env: dict[str, str] | None = None,
        ports: tuple[int, int] | None = None,
        keep_artifacts: bool = False,
        clock: Callable[[], float] | None = None,
        sleep: Callable[[float], None] | None = None,
    ) -> None:
        self.config = Path(config)
        self.duration_s = duration_s
        self.gateway_args = tuple(gateway_args)
        self.launcher_args = tuple(launcher_args)
        self._launcher_binary = (
            Path(launcher_binary) if launcher_binary is not None else None
        )
        self._log_dump_binary = (
            Path(log_dump_binary) if log_dump_binary is not None else None
        )
        self.shm_namespace = f"{namespace_prefix}-{uuid.uuid4().hex}"
        self._tmp_prefix = tmp_prefix
        self._output_root = (
            Path(output_root)
            if output_root is not None
            else (
                Path(os.environ["TEST_UNDECLARED_OUTPUTS_DIR"])
                if os.environ.get("TEST_UNDECLARED_OUTPUTS_DIR")
                else None
            )
        )
        self._workspace_root = workspace_root
        self._stage_bazel_bin = stage_bazel_bin
        self._extra_env = dict(extra_env or {})
        self._ports = ports
        self.keep_artifacts = keep_artifacts
        self._clock = time.monotonic if clock is None else clock
        self._sleep = time.sleep if sleep is None else sleep

        self.tmp_dir: Path | None = None
        self.output_dir: Path | None = None
        self.launcher_log_path: Path | None = None
        self.env: dict[str, str] = {}
        self.gateway_port = 0
        self.bridge_port = 0
        self.proc: subprocess.Popen[str] | None = None
        self.manifest_path: Path | None = None
        self.session_dir: Path | None = None
        self.diagnostics = ""
        self._log_handle: Any = None
        self._success = False

    def __enter__(self) -> "SimSession":
        launcher_bin = (
            self._launcher_binary
            if self._launcher_binary is not None
            else talos_binary("LAUNCHER")
        )
        self.gateway_port, self.bridge_port = (
            udp_ports() if self._ports is None else self._ports
        )
        self.tmp_dir = Path(
            tempfile.mkdtemp(
                prefix=self._tmp_prefix,
                dir=str(self._output_root) if self._output_root is not None else None,
            )
        )
        self.output_dir = self.tmp_dir / "sessions"
        self.launcher_log_path = self.tmp_dir / "launcher.txt"
        self.env = launcher_env(
            TALOS_SHM_NAMESPACE=self.shm_namespace, **self._extra_env
        )
        try:
            if self._stage_bazel_bin:
                link_bazel_bin(self.tmp_dir, root=self._workspace_root)
            cmd = [
                str(launcher_bin),
                "--config",
                str(self.config),
                "--sim",
                "--start-sim-gateway",
                "--remote",
                "127.0.0.1",
                "--remote-port",
                str(self.gateway_port),
                "--local-port",
                str(self.bridge_port),
                "--output-dir",
                str(self.output_dir),
                "--duration-s",
                f"{self.duration_s:g}",
                *self.launcher_args,
            ]
            for arg in self.gateway_args:
                cmd.extend(["--sim-gateway-arg", arg])
            self._log_handle = self.launcher_log_path.open(
                "w+", encoding="utf-8"
            )
            popen_kwargs: dict[str, Any] = {
                "cwd": self.tmp_dir,
                "env": self.env,
                "stdout": self._log_handle,
                "stderr": subprocess.STDOUT,
                "text": True,
            }
            if sys.platform == "win32":
                popen_kwargs["creationflags"] = (
                    subprocess.CREATE_NEW_PROCESS_GROUP
                )
            else:
                popen_kwargs["start_new_session"] = True
            self.proc = subprocess.Popen(cmd, **popen_kwargs)
        except BaseException:
            self._cleanup()
            raise
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        if exc_type is not None:
            self._success = False
        self._cleanup()

    def mark_success(self) -> None:
        """Mark the session successful so temporary artifacts are removed."""
        self._success = True

    def read_launcher_log(self) -> str:
        """Read current launcher stdout/stderr text without closing the handle."""
        if self._log_handle is not None and not self._log_handle.closed:
            self._log_handle.flush()
            self._log_handle.seek(0)
            self.diagnostics = self._log_handle.read()
            return self.diagnostics
        if self.launcher_log_path is not None and self.launcher_log_path.exists():
            self.diagnostics = self.launcher_log_path.read_text(
                encoding="utf-8", errors="replace"
            )
        return self.diagnostics

    def read_manifest(self) -> dict[str, Any]:
        """Parse and return the session's `manifest.json`."""
        if self.manifest_path is None:
            self._locate_manifest()
        assert self.manifest_path is not None
        return json.loads(self.manifest_path.read_text(encoding="utf-8"))

    def read_nodes(self) -> dict[str, dict[str, Any]]:
        """Return `{name: node_dict}` from the current `manifest.json`."""
        return {node["name"]: node for node in self.read_manifest()["nodes"]}

    def _locate_manifest(self) -> Path | None:
        if self.output_dir is None:
            return None
        manifests = sorted(self.output_dir.glob("*/manifest.json"))
        if not manifests:
            return None
        self.manifest_path = manifests[0]
        self.session_dir = self.manifest_path.parent
        return self.manifest_path

    def wait_for_manifest(
        self,
        timeout_s: float = _DEFAULT_MANIFEST_TIMEOUT_S,
        *,
        predicate: Callable[[Path, dict[str, Any]], bool] | None = None,
        poll_interval_s: float = _DEFAULT_POLL_INTERVAL_S,
    ) -> tuple[Path, dict[str, Any]]:
        """Poll for `manifest.json` until `predicate(path, manifest)` holds.

        Default predicate waits until `sim_gateway` has a positive PID.
        Raises `RuntimeError` if `launcher` exits early or `timeout_s` elapses.
        """
        if self.proc is None or self.output_dir is None:
            raise RuntimeError("SimSession has not been entered")
        check = predicate or (
            lambda _path, manifest: any(
                node["name"] == "sim_gateway" and node.get("pid", 0) > 0
                for node in manifest.get("nodes", [])
            )
        )
        deadline = self._clock() + timeout_s
        while self._clock() < deadline:
            manifest_path = self._locate_manifest()
            if manifest_path is not None:
                manifest = json.loads(
                    manifest_path.read_text(encoding="utf-8")
                )
                if check(manifest_path, manifest):
                    return manifest_path, manifest
            if self.proc.poll() is not None:
                raise RuntimeError(
                    f"launcher exited during startup ({self.proc.returncode}):\n"
                    f"{self.read_launcher_log()}"
                )
            self._sleep(poll_interval_s)
        raise RuntimeError(
            f"timed out after {timeout_s:g} s waiting for session manifest:\n"
            f"{self.read_launcher_log()}"
        )

    def wait(self, timeout_s: float = _DEFAULT_WAIT_TIMEOUT_S) -> int:
        """Wait for `launcher` to exit, populate `diagnostics`, return code."""
        if self.proc is None:
            raise RuntimeError("SimSession has not been entered")
        rc = self.proc.wait(timeout=timeout_s)
        self.read_launcher_log()
        self._locate_manifest()
        return rc

    def stop(
        self,
        timeout_s: float = _DEFAULT_WAIT_TIMEOUT_S,
        sig: int = signal.SIGINT,
    ) -> int:
        """Signal `launcher` (default `SIGINT`) if running, then wait."""
        if self.proc is None:
            raise RuntimeError("SimSession has not been entered")
        if self.proc.poll() is None:
            if sys.platform == "win32":
                kernel32 = ctypes.windll.kernel32  # type: ignore[attr-defined]
                event_modify_state = 0x0002
                handle = kernel32.OpenEventW(
                    event_modify_state,
                    False,
                    f"Local\\talos_stop_{self.proc.pid}",
                )
                if handle:
                    kernel32.SetEvent(handle)
                    kernel32.CloseHandle(handle)
                else:
                    self.proc.terminate()
            else:
                self.proc.send_signal(sig)
        return self.wait(timeout_s=timeout_s)

    def _dump_args(
        self,
        *,
        nodes: str | Sequence[str] | None,
        topics: str | Sequence[str] | None,
        since_ms: float | None,
        until_ms: float | None,
        log_paths: Sequence[Path | str] | None,
    ) -> list[str]:
        dumper = (
            self._log_dump_binary
            if self._log_dump_binary is not None
            else talos_binary("LOG_DUMP")
        )
        args = [str(dumper), "--format", "jsonl"]
        if nodes is not None:
            node_arg = nodes if isinstance(nodes, str) else ",".join(nodes)
            args.extend(["--node", node_arg])
        if topics is not None:
            topic_arg = topics if isinstance(topics, str) else ",".join(topics)
            args.extend(["--topic", topic_arg])
        if since_ms is not None:
            args.extend(["--since-ms", f"{since_ms:.3f}"])
        if until_ms is not None:
            args.extend(["--until-ms", f"{until_ms:.3f}"])
        if log_paths is not None:
            args.extend(str(path) for path in log_paths)
        else:
            if self.session_dir is None:
                self._locate_manifest()
            if self.session_dir is None:
                raise RuntimeError("no session directory available for log_dump")
            args.append(str(self.session_dir))
        return args

    def dump_jsonl(
        self,
        *,
        nodes: str | Sequence[str] | None = None,
        topics: str | Sequence[str] | None = None,
        since_ms: float | None = None,
        until_ms: float | None = None,
        log_paths: Sequence[Path | str] | None = None,
        timeout_s: float = _DEFAULT_LOG_DUMP_TIMEOUT_S,
        save_to: Path | str | None = None,
    ) -> list[dict[str, Any]]:
        """Run `log_dump --format jsonl` and return decoded JSON rows."""
        args = self._dump_args(
            nodes=nodes,
            topics=topics,
            since_ms=since_ms,
            until_ms=until_ms,
            log_paths=log_paths,
        )
        proc = subprocess.run(
            args,
            env=self.env,
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=True,
        )
        if save_to is not None:
            Path(save_to).write_text(proc.stdout, encoding="utf-8")
        return [json.loads(line) for line in proc.stdout.splitlines()]

    def iter_dump_jsonl(
        self,
        *,
        nodes: str | Sequence[str] | None = None,
        topics: str | Sequence[str] | None = None,
        since_ms: float | None = None,
        until_ms: float | None = None,
        log_paths: Sequence[Path | str] | None = None,
    ) -> Iterator[dict[str, Any]]:
        """Stream `log_dump --format jsonl` rows for large sessions."""
        args = self._dump_args(
            nodes=nodes,
            topics=topics,
            since_ms=since_ms,
            until_ms=until_ms,
            log_paths=log_paths,
        )
        with subprocess.Popen(
            args,
            env=self.env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        ) as proc:
            assert proc.stdout is not None
            for line in proc.stdout:
                yield json.loads(line)
            stderr = proc.stderr.read() if proc.stderr is not None else ""
        if proc.returncode != 0:
            raise RuntimeError(f"log_dump failed ({proc.returncode}): {stderr}")

    def _cleanup(self) -> None:
        if self.proc is not None:
            if self.proc.poll() is None:
                if sys.platform == "win32":
                    self.proc.kill()
                else:
                    try:
                        os.killpg(self.proc.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
            try:
                self.proc.wait(timeout=_DEFAULT_KILL_REAP_TIMEOUT_S)
            except subprocess.TimeoutExpired:
                pass
        if self._log_handle is not None and not self._log_handle.closed:
            try:
                self.read_launcher_log()
            except OSError:
                pass
            self._log_handle.close()
        remove_autonomous_progress(self.shm_namespace)
        if self.tmp_dir is not None and self.tmp_dir.exists():
            shutil.rmtree(self.tmp_dir / "bazel-bin", ignore_errors=True)
            if self._success and not self.keep_artifacts:
                shutil.rmtree(self.tmp_dir, ignore_errors=True)
            elif not self._success:
                print(
                    f"SimSession artifacts retained: {self.tmp_dir}",
                    file=sys.stderr,
                    flush=True,
                )
