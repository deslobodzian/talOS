"""Markdown rendering for analyzed session reports."""


def stats_row(name, s, unit="ms"):
    """One table row of stats(); NOT MEASURED for a row with no sample."""
    if s is None or not s["count"]:
        return f"| {name} | NOT MEASURED | — | — | — | — |"
    return (f"| {name} | {s['count']} | {s[f'min_{unit}']:.6g} | {s[f'median_{unit}']:.6g} "
            f"| {s[f'p99_{unit}']:.6g} | {s[f'max_{unit}']:.6g} |")


# The REQ-RT-25 rows, each named as the report states it and keyed as in
# intervals_across_gaps.
LATENCY_ROWS = (("state_to_request_ms", "state to request", "state_to_request"),
                ("driver_station_to_lane_ms", "driver station to lane",
                 "driver_station_to_lane"))


def latency_lines(report):
    """The Latency section: REQ-RT-25's rows, informational (no verdict)."""
    lines = ["", "## Latency (REQ-RT-25)",
             "Informational, not judged by --strict. Each value is the difference of two "
             "readings of one clock.", "| Measurement | Count | Min | Median | p99 | Max |",
             "|---|---:|---:|---:|---:|---:|"]
    devices = report["feedback_age_us"]
    # A sentinel (unknown) age is named in the row, never in its figures.
    lines += [stats_row(f"feedback age {name} (µs"
                        + (f"; {s['sentinel']} unknown ages)" if s["sentinel"] else ")"), s, "us")
              for name, s in devices.items()]
    if not devices:
        lines.append(stats_row("feedback age (µs)", None))
    for key, name, _ in LATENCY_ROWS:
        rows = report[key]
        lines += [stats_row(f"{name} {node}", s) for node, s in rows.items()]
        if not rows:
            lines.append(stats_row(name, None))
    lines.append(stats_row("driver station to command, enabled",
                           report["driver_station_to_command_ms"]))
    drift = report["clock_drift_ppm"]
    lines.append("Clock drift: " + ("NOT MEASURED (fewer than two valid clock offsets "
                                    "of one estimator)" if drift is None else
                                    f"{drift:.6g} ppm (slope of clock_offset_us)"))
    across = report.get("intervals_across_gaps", {})
    for _, name, key in LATENCY_ROWS + (("", "driver station to command",
                                         "driver_station_to_command"),):
        if across.get(key):
            lines.append(f"{name[0].upper()}{name[1:]}: {across[key]} samples across a "
                         "log gap not measured.")
    for node, count in report["driver_station_to_lane_unanswered"].items():
        prefix = f"Driver station to lane {node}: packets not answered before the next packet: "
        if count["enabled"] is None:
            lines.append(f"{prefix}{count['total']}; split by enabled NOT MEASURED "
                         "(packets not decoded).")
        elif count["total"]:
            lines.append(f"{prefix}{count['enabled']} while enabled, {count['other']} "
                         "while disabled.")
    return lines


def markdown(report):
    lines = ["# Session report", f"Session: {report['session_id']}",
             f"Config SHA-256: {report['config_sha256']}",
             f"Source revision: {report['git_revision']}"]
    if report.get("talos_git_revision"):
        lines.append(f"talOS revision: {report['talos_git_revision']}")
    lines += ["", "## Nodes",
              "| Node | Restarts | Exit code | Exit signal | quarantined | recorder_failed | log_capped "
              "| Loop tier | Realtime | Delivery loss |",
              "|---|---:|---:|---:|---|---|---|---|---|---|"]
    for n in report["nodes"]:
        lines.append("| " + " | ".join(str(n[k]) for k in n) + " |")
    lines += ["", "## Runs", "| Node | Binary SHA-256 | Run | PID | Seconds | Exit code | Exit signal | Reason |",
              "|---|---|---:|---:|---:|---:|---:|---|"]
    for name, node in report["runs"].items():
        for index, run in enumerate(node["runs"]):
            ended = run.get("end_wall_ns")
            started = run.get("start_wall_ns")
            if (isinstance(ended, (int, float)) and not isinstance(ended, bool) and ended
                    and isinstance(started, (int, float)) and not isinstance(started, bool)):
                seconds = f"{(ended - started) / 1e9:.3f}"
            else:
                seconds = "running"
            # A run after the dropped ones is numbered as it was spawned.
            number = index if index == 0 else index + node["runs_dropped"]
            lines.append(f"| {name} | {node['binary_sha256'][:12] or '—'} | {number} | "
                         f"{run.get('pid')} | {seconds} | {run.get('exit_code')} | "
                         f"{run.get('exit_signal')} | {run.get('reason')} |")
        if node["runs_dropped"]:
            lines.append(f"| {name} | | | | | | | {node['runs_dropped']} runs after the first dropped |")
    lines += ["", "## Session completeness"] + (
        ["- " + s for s in report["session_issues"]] or ["- complete"])
    judged = ("- no bridge or control loop that reported an outcome ran without its full grant"
              if not report["realtime_exempt"] else
              "- no other bridge or control loop that reported an outcome ran without its full grant")
    lines += ["", "## Realtime scheduling"] + (
        ["- " + s for s in report["realtime_issues"]] or [judged])
    if report["realtime_exempt"]:
        lines.append("- not judged (--sim, realtime never requested): "
                     + ", ".join(str(x) for x in report["realtime_exempt"]))
    lines += ["", "## Delivery loss"] + [f"- {n['name']}: {n['delivery']}"
                                         for n in report["nodes"]]
    drops = report["output_drops"]
    lines += ["", "## Launcher output"] + (
        ["- NOT RECORDED (the manifest names no launcher log)"] if drops is None else
        ["- " + s for s in drops] or ["- talos.log notes no dropped output"])
    lines += ["", "## Timing (ms)", f"State stream: {report['state_stream'] or 'NOT MEASURED'}",
              "| Measurement | Count | Min | Median | p99 | Max |",
              "|---|---:|---:|---:|---:|---:|"]
    entries = {"/hw/state overall": report["state_overall"],
               "/hw/state enabled": report["state_enabled"],
               **{"receipt " + k: v for k, v in report["target_receipt_age"].items()},
               **{"target at tick " + k: v for k, v in report["target_age_at_tick"].items()},
               **{"timer " + k: v for k, v in report["timer_lateness"].items()}}
    bridge = report["bridge_request_to_command"]
    if bridge["process"]:
        for split in ("enabled", "disabled"):
            entries[f"bridge request to command {bridge['process']} {split}"] = bridge[split]
    lines += [stats_row(name, s) for name, s in entries.items()]
    seq = report["state_sequence_gaps"]
    if seq is None:
        lines.append("State sequence gaps: NOT MEASURED (no decoded /hw/state sequence pairs).")
    elif seq["missed"]:
        lines.append(
            f"State sequence gaps: {seq['missed']} missed states across {seq['gaps']} gaps "
            f"(longest consecutive gap: {seq['longest_run']} states at "
            f"{seq['longest_at_ms']:.6g} ms).")
    else:
        lines.append(f"State sequence gaps: 0 missed states across {seq['intervals']} intervals.")
    if not report["target_receipt_age"]:
        lines.append("Target receipt age: NOT MEASURED (no target MESSAGE dispatches).")
    if not report["target_age_at_tick"]:
        lines.append("Target age at tick: NOT MEASURED (no Target selected a lane).")
    for n in report["nodes"]:
        if any(k.startswith(f"{n['name']}:") for k in report["timer_lateness"]):
            continue
        if n["name"] == bridge["process"]:
            # The bridge sleeps until a datagram, a request or a duty is due.
            lines.append(f"{n['name']}: no timer (event-driven bridge); "
                         "see bridge request to command.")
        else:
            lines.append(f"{n['name']} timer lateness: NOT MEASURED (no TIMER dispatches).")
    if not bridge["process"]:
        lines.append("Bridge request to command: NOT MEASURED (no /hw/command SEND records).")
    sampled = {key.split(":", 1)[0] for rows in ("target_receipt_age", "target_age_at_tick",
                                                 "timer_lateness") for key in report[rows]}
    for name, lost in report.get("records_lost", {}).items():
        if name in sampled:
            lines.append(f"{name} lost {lost['records']} records in {lost['gaps']} log gaps: "
                         "its target receipt, target at tick and timer rows lack the samples "
                         "those held.")
    across = report.get("intervals_across_gaps", {}).get("bridge_request_to_command")
    if across:
        lines.append(f"Bridge request to command: {across} samples across a log gap "
                     "not measured.")
    lines += latency_lines(report)
    lines += ["", "## /hw/status", f"Stream: {report['status_stream'] or 'NOT MEASURED'}"]
    if report["bridge_socket_counters"] is not None:
        lines.append(
            "Bridge UDP/State loss counters: "
            + ", ".join(
                f"{field}=delta:{values['delta']}/last:{values['last']}"
                + (f" (resets={values['resets']})" if values["resets"] else "")
                for field, values in report["bridge_socket_counters"].items()
            )
        )
    for field, values in report["status"].items():
        lines.append(f"- {field}: " + ", ".join(f"{k}={v}" for k, v in values.items()))
    lines += ["", "## Alerts",
              "Informational, not judged by --strict. Publication times in ms; first "
              "activation from the start of the log."]
    if report["alerts"]:
        lines += ["| Alert | Level | First active | Activations | Longest | Total | Active at end |",
                  "|---|---|---:|---:|---:|---:|---|"]

        def timed(value):
            # None: every active span met a log gap (alert_summary).
            return "NOT MEASURED" if value is None else f"{value:.6g}"

        lines += [f"| {name} | {a['level']} | {a['first_active_ms']:.6g} | {a['activations']} | "
                  f"{timed(a['longest_ms'])} | {timed(a['total_ms'])} | "
                  f"{'yes' if a['active_at_end'] else 'no'} |"
                  for name, a in report["alerts"].items()]
    else:
        lines.append("- no alert was active")
    lines += ["", "## Verdicts"]
    lines += [f"- **{v['verdict']}** {v['measurement']}" +
              ("" if v["required"] else " (informational, not required)") + f": {v['detail']}"
              for v in report["verdicts"]]
    if report["never_enabled"]:
        lines.append("- Enabled state and target age at tick are NOT MEASURED: "
                     f"{report['never_enabled']}; --strict still fails them, so "
                     "acceptance needs an enabled session.")
    lines += ["", "## Measurement limits"] + ["- " + s for s in report["limitations"]]
    return "\n".join(lines)
