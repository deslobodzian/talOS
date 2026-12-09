"""Cohesive modules backing talOS/launcher/session_report.py.

Acyclic module DAG:
- records: manifest validation, decoded text parsing, streams, log gaps,
  delivery/realtime summaries, launcher output drops, missing logs, and bounds.
- metrics: single-clock latency joins, clock drift, alerts, controller link,
  and hardware state/socket counters.
- analysis: full session report synthesis and --strict failure checks.
- render: Markdown report formatting.
"""
