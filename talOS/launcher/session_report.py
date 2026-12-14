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

from talOS.launcher.session_report_lib.analysis import (
    alert_failures,
    analyze,
    strict_failures,
)
from talOS.launcher.session_report_lib.metrics import controller_link
from talOS.launcher.session_report_lib.records import (
    TARGET_AGE_LIMIT_MS,
    launcher_drops,
    load_manifest,
    missing_logs,
    parse_structured_jsonl,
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
    parser.add_argument("--fail-on-alerts", action="store_true",
                        help="exit 2 when any error-level alert was active during the session")
    args = parser.parse_args()
    try:
        manifest = load_manifest(args.session / "manifest.json")
        result = subprocess.run(
            [log_dump_path(), "--format", "structured-jsonl", str(args.session)],
            capture_output=True, text=True, errors="replace", check=True)
        records, meta = parse_structured_jsonl(result.stdout.splitlines())
        for disagreement in meta.get("hardware_protocol_disagreements", ()):
            print(f"session_report: {disagreement}", file=sys.stderr)
        report = analyze(manifest, records,
                         meta.get("log_damage", ()),
                         launcher_drops(args.session, manifest),
                         meta.get("hardware_not_decoded"),
                         missing_logs(args.session, manifest))
        print(json.dumps(report, indent=2, allow_nan=False) if args.json else markdown(report))
        failures = []
        if args.strict:
            for failure in strict_failures(report):
                print(f"session_report: strict: {failure}", file=sys.stderr)
                failures.append(failure)
        if args.fail_on_alerts:
            for failure in alert_failures(report):
                print(f"session_report: alert: {failure}", file=sys.stderr)
                failures.append(failure)
        return 2 if failures else 0
    except (OSError, ValueError, KeyError, TypeError, RecursionError,
            subprocess.CalledProcessError) as error:
        print(f"session_report: {error}", file=sys.stderr)
        if isinstance(error, subprocess.CalledProcessError):
            print(error.stderr, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
