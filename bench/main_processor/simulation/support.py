"""Helpers for the bench's full-graph simulation tests (`cpp_full_graph_sim_test`,
`soak_test`, and `soak_sigterm_test`).

Re-exports shared simulation helpers from `frc.simulation.sim_harness` and adds
bench-specific config-include resolution, truncated-log baseline lookup, and
per-restart run-log discovery.
"""

import json
from pathlib import Path
import re
import subprocess
import tomllib

from frc.simulation import soak_diagnostics
from frc.simulation.sim_harness import (  # noqa: F401
    NEUTRAL,
    NODE_CLOCK,
    assert_realtime,
    ds_snapshot,
    hardware,
    launcher_env,
    motor_requests,
    talos_binary,
    workspace,
)
from talOS.build.udp_ports import udp_ports  # noqa: F401
from talOS.launcher.tlog_read import node_clock_ns  # noqa: F401

_DEVICE_KINDS = (
    "motors",
    "sensors",
    "digital_inputs",
    "digital_outputs",
    "analog_inputs",
    "encoders",
    "pwm_outputs",
)
LOG_DUMP_TIMEOUT_S = 15


def log_baseline_ns(logs):
    """Find log_dump's exact origin while tolerating SIGKILL-truncated `.tlog`
    files; returns None when no intact record exists."""
    return soak_diagnostics.origin_ns(soak_diagnostics.load_logs(logs))


def dump_jsonl(log_dump, session, topic, node=None, timeout_s=LOG_DUMP_TIMEOUT_S):
    args = [str(log_dump), "--format", "jsonl"]
    if node:
        args += ["--node", node]
    args += ["--topic", topic, str(session)]
    proc = subprocess.run(
        args, capture_output=True, text=True, timeout=timeout_s, check=True)
    return [json.loads(line) for line in proc.stdout.splitlines()
            if line.startswith("{")]


def run_logs(session, node):
    """[(k, [files])]: each run of a manifest node with its event logs,
    first run (k = 0) first."""
    runs = []
    for logged in node["log_paths"]:
        path = session / Path(logged).name
        match = re.fullmatch(
            rf"{re.escape(node['name'])}(?:\.restart(\d+))?\.tlog", path.name)
        if match is None:
            raise ValueError(f"unexpected run log name: {path}")
        segments = sorted(
            session.glob(f"{path.name[:-len('.tlog')]}.segment*.tlog"))
        runs.append((int(match.group(1) or 0), [path, *segments]))
    return sorted(runs, key=lambda run: run[0])


def load_config(config):
    """(robot table, {subsystem name: its file}) of a config with one include."""
    document = tomllib.loads(config.read_text())
    robot, files = {}, {}
    layers = [(config, document)]
    if "include" in document:
        included = config.parent / document["include"]
        layers.insert(0, (included, tomllib.loads(included.read_text())))
    for path, layer in layers:
        robot.update(layer.get("robot", {}))
        for entry in layer.get("subsystems", []):
            if "path" in entry:
                files[entry["name"]] = path.parent / entry["path"]
    return robot, files


def device_layout(config):
    """Mirror the config's sorted logical-ID and motor-bit order, supporting
    single-level `include` and `[[subsystems]]` path overrides."""
    _, subsystem_files = load_config(config)
    devices = []
    for sub_name, sub_path in subsystem_files.items():
        document = tomllib.loads(sub_path.read_text())
        for kind in _DEVICE_KINDS:
            devices.extend((sub_name, name, kind)
                           for name in document.get(kind, {}))
    return [(i, *device) for i, device in enumerate(sorted(devices), 1)]
