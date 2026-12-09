"""Offline bench measurements from the descriptor-aware log_dump reader.

Implementation is split into cohesive, acyclic modules under
`talOS/launcher/session_report_lib/`:
- `records.py`: manifest loading, decoded text parsing, streams, completeness,
  and log gap span utilities.
- `metrics.py`: single-clock latency joins, clock drift, alerts, controller
  link, and hardware state/socket counters.
- `analysis.py`: full session analysis (`analyze`) and `--strict` failure checks.
- `render.py`: Markdown report rendering.

All public and test-inspected symbols are re-exported here so Bazel `py_binary`,
`from talOS.launcher import session_report`, `stop_paths.py`, and
`importlib.util.spec_from_file_location` (`sim_check.py`) remain 100% compatible.
"""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

from python.runfiles import runfiles

if __package__:
    from .session_report_lib import (
        analysis as _analysis,
        metrics as _metrics,
        records as _records,
        render as _render,
    )
else:
    try:
        from talOS.launcher.session_report_lib import (
            analysis as _analysis,
            metrics as _metrics,
            records as _records,
            render as _render,
        )
    except ModuleNotFoundError as _err:
        if _err.name not in ("talOS", "talOS.launcher",
                             "talOS.launcher.session_report_lib"):
            raise
        for _candidate in (
            os.path.dirname(os.path.abspath(__file__)),
            os.path.dirname(os.path.realpath(__file__)),
        ):
            if os.path.isdir(os.path.join(_candidate, "session_report_lib")):
                if _candidate not in sys.path:
                    sys.path.insert(0, _candidate)
                break
        from session_report_lib import (
            analysis as _analysis,
            metrics as _metrics,
            records as _records,
            render as _render,
        )

# Records, manifest, parsing, completeness, and gap utilities.
ACTUATION_TIERS = _records.ACTUATION_TIERS
DAMAGED_LOG = _records.DAMAGED_LOG
DELIVERY_COUNTERS = _records.DELIVERY_COUNTERS
ENVELOPE_HEADER = _records.ENVELOPE_HEADER
HARDWARE_NOT_DECODED = _records.HARDWARE_NOT_DECODED
HARDWARE_PROTOCOL_DISAGREES = _records.HARDWARE_PROTOCOL_DISAGREES
LAUNCHER_DROPS = _records.LAUNCHER_DROPS
MAX_TOPIC_BYTES = _records.MAX_TOPIC_BYTES
STRICT_DELIVERY = _records.STRICT_DELIVERY
TARGET_AGE_LIMIT_MS = _records.TARGET_AGE_LIMIT_MS
_FIELD_KEY = _records._FIELD_KEY
_MAX_DECODED_DEPTH = _records._MAX_DECODED_DEPTH
_SCALAR_VALUE = _records._SCALAR_VALUE
_SEGMENT = _records._SEGMENT
_TARGET_LANE = _records._TARGET_LANE
_parse_decoded_struct = _records._parse_decoded_struct
_parse_decoded_value = _records._parse_decoded_value
_parse_scalar_token = _records._parse_scalar_token
_reject_non_finite_json = _records._reject_non_finite_json
across_gap = _records.across_gap
delivery_count = _records.delivery_count
delivery_issues = _records.delivery_issues
delivery_summary = _records.delivery_summary
gap_issue = _records.gap_issue
is_target_lane = _records.is_target_lane
launcher_drops = _records.launcher_drops
load_manifest = _records.load_manifest
log_gaps = _records.log_gaps
lost_spans = _records.lost_spans
missing_logs = _records.missing_logs
realtime_issue = _records.realtime_issue
realtime_summary = _records.realtime_summary
recorded_bound = _records.recorded_bound
scalars = _records.scalars
stats = _records.stats
status_scalars = _records.status_scalars
stream = _records.stream

# Single-clock latency joins, alerts, controller link, and hardware counters.
BRIDGE_SOCKET_COUNTERS = _metrics.BRIDGE_SOCKET_COUNTERS
UNKNOWN_AGE_US = _metrics.UNKNOWN_AGE_US
alert_summary = _metrics.alert_summary
bridge_socket_counters = _metrics.bridge_socket_counters
clock_drift_ppm = _metrics.clock_drift_ppm
controller_link = _metrics.controller_link
dispatches = _metrics.dispatches
driver_station_to_command = _metrics.driver_station_to_command
driver_station_to_lane = _metrics.driver_station_to_lane
feedback_age = _metrics.feedback_age
observations = _metrics.observations
request_to_command = _metrics.request_to_command
state_sequence_gaps = _metrics.state_sequence_gaps
state_to_request = _metrics.state_to_request

# Full report synthesis and strict verdict evaluation.
analyze = _analysis.analyze
strict_failures = _analysis.strict_failures

# Markdown rendering.
LATENCY_ROWS = _render.LATENCY_ROWS
latency_lines = _render.latency_lines
markdown = _render.markdown
stats_row = _render.stats_row


def log_dump_path():
    """log_dump from this tool's runfiles, in whichever repository holds
    talOS: the main one (`_main`) or a dependency (its canonical name)."""
    files = runfiles.Create()
    repository = (files.CurrentRepository() or "_main") if files else ""
    binary = files.Rlocation(f"{repository}/talOS/launcher/log_dump") if files else None
    if not binary or not Path(binary).is_file():
        raise FileNotFoundError(
            "log_dump runfile not found; run with `bazel run //talOS/launcher:session_report` "
            "in talOS, or `bazel run @talos//talOS/launcher:session_report` in a "
            "repository that depends on it")
    return binary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--strict", action="store_true",
                        help="exit 2 unless every required verdict passes and the session is complete")
    args = parser.parse_args()
    try:
        manifest = load_manifest(args.session / "manifest.json")
        result = subprocess.run([log_dump_path(), "--format", "jsonl", str(args.session)],
                                capture_output=True, text=True, errors="replace", check=True)
        not_decoded = HARDWARE_NOT_DECODED.search(result.stderr)
        for disagreement in HARDWARE_PROTOCOL_DISAGREES.findall(result.stderr):
            print(f"session_report: {disagreement}", file=sys.stderr)
        records = [json.loads(line, parse_constant=_reject_non_finite_json)
                   for line in result.stdout.splitlines()]
        report = analyze(manifest, records,
                         DAMAGED_LOG.findall(result.stderr),
                         launcher_drops(args.session, manifest),
                         not_decoded[1] if not_decoded else None,
                         missing_logs(args.session, manifest))
        print(json.dumps(report, indent=2, allow_nan=False) if args.json else markdown(report))
        if not args.strict:
            return 0
        failures = strict_failures(report)
        for failure in failures:
            print(f"session_report: strict: {failure}", file=sys.stderr)
        return 2 if failures else 0
    except (OSError, ValueError, KeyError, TypeError, RecursionError,
            subprocess.CalledProcessError) as error:
        print(f"session_report: {error}", file=sys.stderr)
        if isinstance(error, subprocess.CalledProcessError):
            print(error.stderr, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
