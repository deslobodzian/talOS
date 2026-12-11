"""Offline bench measurements from the descriptor-aware log_dump reader.

Implementation is split into cohesive, acyclic modules under
`talOS/launcher/session_report_lib/`:
- `records.py`: manifest loading, decoded text parsing, streams, completeness,
  and log gap span utilities.
- `metrics.py`: single-clock latency joins, clock drift, alerts, controller
  link, and hardware state/socket counters.
- `analysis.py`: full session analysis (`analyze`) and `--strict` failure checks.
- `render.py`: Markdown report rendering.
"""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

from python.runfiles import runfiles

if not __package__:
    for _base in (os.path.abspath(__file__), os.path.realpath(__file__)):
        _root = os.path.dirname(os.path.dirname(os.path.dirname(_base)))
        if os.path.isdir(os.path.join(_root, "talOS", "launcher", "session_report_lib")):
            if _root not in sys.path:
                sys.path.insert(0, _root)
            break

from talOS.launcher.session_report_lib.analysis import analyze, strict_failures
from talOS.launcher.session_report_lib.metrics import controller_link
from talOS.launcher.session_report_lib.records import (
    DAMAGED_LOG,
    HARDWARE_NOT_DECODED,
    HARDWARE_PROTOCOL_DISAGREES,
    TARGET_AGE_LIMIT_MS,
    _reject_non_finite_json,
    launcher_drops,
    load_manifest,
    missing_logs,
    stream,
)
from talOS.launcher.session_report_lib.render import markdown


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
