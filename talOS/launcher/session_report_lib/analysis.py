"""Full session report synthesis and --strict acceptance failure checks."""

import bisect
import math

from .metrics import (
    alert_summary,
    bridge_socket_counters,
    clock_drift_ppm,
    controller_link,
    driver_station_to_command,
    driver_station_to_lane,
    feedback_age,
    request_to_command,
    state_sequence_gaps,
    state_to_request,
)
from .records import (
    ACTUATION_TIERS,
    TARGET_AGE_LIMIT_MS,
    across_gap,
    delivery_issues,
    delivery_summary,
    envelope_header,
    gap_issue,
    is_target_lane,
    log_gaps,
    lost_spans,
    realtime_issue,
    realtime_summary,
    recorded_bound,
    stats,
    status_scalars,
    stream,
)


def analyze(manifest, records, log_damage=(), output_drops=None,
            hardware_not_decoded=None, missing_logs=()):
    if not isinstance(manifest, dict):
        raise ValueError("manifest must be a JSON object")
    manifest_nodes = manifest.get("nodes")
    if not isinstance(manifest_nodes, list) or not all(isinstance(n, dict) for n in manifest_nodes):
        raise ValueError("manifest 'nodes' must be a list of objects")
    # hardware_not_decoded: log_dump's line for a session recorded under
    # another hardware protocol. Its Driver Station packets were not decoded,
    # so nothing that needs the enabled bit is measured; /hw/state cadence
    # uses only record times and still is.
    gap_list = log_gaps(records)
    spans = lost_spans(gap_list)
    source, states = stream(records, "/hw/state")
    _, ds = stream(records, "/hw/state/driver_station")
    # Each stream is one process's records, so a gap of that process's log is
    # the only one that can hide a record of it.
    state_logs = {r["process"] for r in states[:1]}
    ds_logs = {r["process"] for r in ds[:1]}
    # Every packet's publication, whether or not it decodes.
    ds_packets = ds
    ds = [r for r in ds if "ds_enabled" in r]
    ds_times = [r["now_ms"] for r in ds]
    overall, enabled = [], []
    # Intervals not measured because a log gap meets them: of the /hw/state
    # log (in neither row), or of the Driver Station log while the bit is
    # held (neither enabled nor disabled).
    across_state, across_ds = 0, 0

    def held_since(index):
        return ds_times[index] if index >= 0 else -math.inf

    def enabled_at(time):
        # The logged DS enabled bit, held until its next observation; unknown
        # (not enabled) when a DS record could be missing since it.
        index = bisect.bisect_right(ds_times, time) - 1
        return (index >= 0 and ds[index]["ds_enabled"]
                and not across_gap(spans, ds_logs, held_since(index), time))

    state_times = [r["now_ms"] for r in states]

    def ready(state):
        # The bridge's GatewayReady (talOS/hardware/gate.h) of a decoded
        # State, or None when it did not decode.
        hardware = state.get("hardware")
        if not isinstance(hardware, dict) or "enabled" not in hardware:
            return None
        return (hardware.get("configured") is True and hardware["enabled"] is True
                and hardware.get("hardware_fault") is False)

    def held_ready(low, high):
        # Whether the State the bridge held was ready from low through high,
        # or None: no State yet at low, a State record could be missing in
        # between, or readiness changed or is unknown.
        index = bisect.bisect_right(state_times, low) - 1
        if index < 0 or across_gap(spans, state_logs, state_times[index], high):
            return None
        held = {ready(r) for r in states[index:bisect.bisect_right(state_times, high)]}
        return held.pop() if len(held) == 1 and None not in held else None

    for previous, current in zip(states, states[1:]):
        start, end = previous["now_ms"], current["now_ms"]
        if across_gap(spans, state_logs, start, end):
            across_state += 1
            continue
        gap = end - start
        overall.append(gap)
        # Count a gap if any part overlaps a logged enabled interval, including
        # transitions inside the gap. Before the first DS observation is unknown.
        index = bisect.bisect_right(ds_times, start) - 1
        if across_gap(spans, ds_logs, held_since(index), end):
            across_ds += 1
            continue
        active = index >= 0 and ds[index]["ds_enabled"]
        transitions = ds[max(index + 1, 0):bisect.bisect_left(ds_times, end)]
        if active or any(r["ds_enabled"] for r in transitions):
            enabled.append(gap)

    targets, timers, status, tick_ages = {}, {}, {}, {}
    enabled_lane_processes = set()
    for r in records:
        if r["kind"] == "MESSAGE" and is_target_lane(r["topic"]):
            targets.setdefault(r["process"] + ":" + r["topic"], []).append(
                r["now_ms"] - r["publish_ms"])
            # Only an active envelope stamped with a mode generation is one a
            # Target could select: declarative teleop releases its lane every
            # tick while the sticks are neutral.
            header = envelope_header(r.get("decoded"))
            if header and header[0] != 0 and header[1] and enabled_at(r["now_ms"]):
                enabled_lane_processes.add(r["process"])
        # Target::get records a READ for the lane it selects inside update():
        # now is when the selection was judged, publish the producer's time.
        if r["kind"] == "READ" and is_target_lane(r["topic"]):
            tick_ages.setdefault(r["process"] + ":" + r["topic"], []).append(
                r["now_ms"] - r["publish_ms"])
        if r["kind"] == "TIMER":
            timers.setdefault(r["process"] + ":" + r["topic"], []).append(
                r["now_ms"] - r["event_ms"])

    def processes(rows):
        return {key.split(":", 1)[0] for key in rows}

    def lost_samples(names):
        # No one-record sample spans a gap, but a gap of its process's log
        # dropped samples: say so where the row is read.
        return "".join(f"; {name} lost {lost['records']} records in {lost['gaps']} log gaps"
                       for name, lost in records_lost.items() if name in names)

    # Per process, the records its log's gaps dropped and how many gaps.
    records_lost = {}
    for gap in sorted(gap_list, key=lambda g: g["process"]):
        lost = records_lost.setdefault(gap["process"], {"records": 0, "gaps": 0})
        lost["records"] += gap["records"]
        lost["gaps"] += 1

    status_source, status_records = stream(records, "/hw/status")
    for r in status_records:
        for field, value in status_scalars(r["decoded"]).items():
            status.setdefault(field, []).append(value)
    status_summary = {}
    for field, values in status.items():
        item = {"samples": len(values), "first": values[0], "last": values[-1],
                "min": min(values), "max": max(values)}
        if field.endswith("_count") and field not in (
                "subsystem_count", "clock_window_count", "can_bus_count"):
            # Negative differences indicate a producer restart/reset, not a
            # negative rejection count. Retain each epoch's observed increments.
            item["delta"] = sum(max(0, b - a) for a, b in zip(values, values[1:]))
            item["resets"] = sum(b < a for a, b in zip(values, values[1:]))
        if field == "clock_offset_valid":
            item["fraction"] = sum(values) / len(values)
        status_summary[field] = item

    verdicts = []

    def verdict(name, measured, passes, detail, required=True, needs_hardware=False):
        # --strict requires every required verdict to PASS. Informational rows
        # have no recorded input or no acceptance threshold and never pass.
        if needs_hardware and hardware_not_decoded:
            measured, detail = False, f"{detail}; {hardware_not_decoded}"
        verdicts.append({"measurement": name, "verdict": "NOT MEASURED" if not measured else
                         "PASS" if passes else "FAIL", "required": required, "detail": detail})

    link_measured, link_passes, first_state_ms, link_detail = controller_link(
        states, source, status_records, status_source)
    verdict("controller link", link_measured, link_passes, link_detail)
    # Named in a row's detail only when a gap left an interval unmeasured.
    across = {"overall": "" if not across_state else
              f"; {across_state} intervals across a /hw/state log gap not measured",
              "enabled": "" if not across_state + across_ds else
              f"; {across_state + across_ds} intervals across a /hw/state or "
              "Driver Station log gap not measured"}
    # The bounds come from the config the session ran (the launcher records
    # its [robot] period_us and command_timeout_us); a manifest from before
    # it did has none, and the rows they judge are not measured.
    period_us = recorded_bound(manifest, "period_us")
    timeout_us = recorded_bound(manifest, "command_timeout_us")
    p99_bound_ms = None if period_us is None else 2 * period_us / 1000
    p99_rule = ("p99 < 2 x period_us; NOT MEASURED: the manifest records no period_us"
                if p99_bound_ms is None else
                f"p99 < {p99_bound_ms:g} ms (2 x period_us {period_us}); nearest rank")
    for name, values in (("overall", overall), ("enabled", enabled)):
        s = stats(values)
        verdict(name + " state median", s is not None,
                s is not None and 4 <= s["median_ms"] <= 6,
                "about 5 ms interpreted as 4–6 ms (analysis tolerance, not an additional "
                "bring-up requirement)" + across[name],
                needs_hardware=name == "enabled")
        verdict(name + " state p99", s is not None and p99_bound_ms is not None,
                s is not None and p99_bound_ms is not None and s["p99_ms"] < p99_bound_ms,
                p99_rule + across[name], needs_hardware=name == "enabled")
    gap_bound_ms = None if timeout_us is None else timeout_us / 1000
    gaps = None if gap_bound_ms is None else sum(v >= gap_bound_ms for v in enabled)
    if gap_bound_ms is None:
        gap_rule = ("gaps >= command_timeout_us; NOT MEASURED: the manifest records no "
                    "command_timeout_us")
    else:
        gap_rule = f"gaps >= {gap_bound_ms:g} ms (the manifest's command_timeout_us {timeout_us})"
        # No count for a row that is not measured: 0 would read as a result.
        if enabled and not hardware_not_decoded:
            gap_rule = f"{gaps} {gap_rule}"
    verdict("enabled state gaps", bool(enabled) and gaps is not None, gaps == 0,
            gap_rule + across["enabled"], needs_hardware=True)
    worst = max(((max(v), k) for k, v in tick_ages.items()), default=None)
    unselected = sorted(enabled_lane_processes - {k.split(":", 1)[0] for k in tick_ages})
    bound = (f"selected target age at the tick <= {TARGET_AGE_LIMIT_MS} ms per process:lane "
             "(\"about 25 ms at most\" interpreted as a 25 ms maximum; analysis "
             "interpretation), from Target::get READ records; an age at or past "
             "command_timeout_us is invisible (Target never selects such a lane), so a "
             "producer stall shows as ages rising toward the timeout")
    if unselected:
        detail = (f"{bound}; FAIL: {', '.join(unselected)} dispatched active target lanes "
                  "while enabled but Target never selected one (e.g. a mode generation mismatch)")
    elif worst is not None:
        detail = f"{bound}; worst {worst[1]} = {worst[0]:.6g} ms"
    elif not targets:
        detail = f"{bound}; no target-lane MESSAGE records"
    else:
        detail = f"{bound}; no active target lane dispatched while enabled"
    # Without the enabled bit a lane Target never selected cannot be found,
    # so the worst selected age alone would pass a session that has one.
    verdict("target age at tick", worst is not None or bool(unselected),
            worst is not None and not unselected and worst[0] <= TARGET_AGE_LIMIT_MS,
            detail + lost_samples(processes(targets) | processes(tick_ages)),
            needs_hardware=True)
    verdict("timer lateness", False, False,
            "Measured where TIMER dispatches exist; no acceptance threshold is specified."
            + lost_samples(processes(timers)), required=False)

    bridge, bridge_samples, across_bridge = request_to_command(records, spans)
    # Split as the bridge decides its send (CommandDueUs): while its State
    # is not ready, a changed observation waits for the heartbeat. A sample
    # whose readiness is unknown or changes between its ends is in neither.
    bridge_split = {"enabled": [], "disabled": []}
    for requested, commanded in bridge_samples:
        bit = held_ready(requested, commanded)
        if bit is not None:
            bridge_split["enabled" if bit else "disabled"].append(commanded - requested)
    # REQ-RT-25's rows; informational, no verdict (REQ-RT-26 is judged at
    # the bench).
    to_request, across_to_request = state_to_request(states, records, spans)
    to_lane, unanswered, across_to_lane = driver_station_to_lane(ds_packets, records, spans)
    to_command, across_to_command = driver_station_to_command(ds, records, spans,
                                                              enabled_at, bridge)
    seq_gaps, across_seq = state_sequence_gaps(states, spans)
    # The enabled-only rows above stay required (REQ-RT-15); in a session
    # that never enabled they cannot be measured, which is no tool fault.
    never_enabled = None
    if not hardware_not_decoded and not enabled and not any(r["ds_enabled"] for r in ds):
        never_enabled = ("robot never enabled (no Driver Station packet with enabled set)"
                         if ds else "no Driver Station packet recorded")
    issues = [] if manifest.get("end_wall_ns") else [
        "session unfinished (end_wall_ns = 0: no normal shutdown)"]
    # A manifest written before final_version existed omits the key and is
    # accepted (matching session_retention.cc); one carrying final_version !=
    # True stopped before the end-of-session log summary finished (REQ-OPS-08).
    if "final_version" in manifest and manifest["final_version"] is not True:
        issues.append(
            "session summary incomplete (final_version = false: end-of-session log summary did not finish)"
            if manifest["final_version"] is False else
            f"session summary incomplete (final_version = {manifest['final_version']!r}: expected true)"
        )
    # Only recording nodes (non-empty log_path) are acceptance evidence. Host
    # processes without an event log (studio_bridge, sim_gateway) are not.
    issues += [f"{n.get('name')}: {flag}" for n in manifest_nodes if n.get("log_path")
               for flag in ("quarantined", "recorder_failed", "log_capped", "log_gap",
                            "endpoint_mismatch")
               if n.get(flag)]
    # A record the reader skipped is missing from every measurement above.
    issues += list(log_damage)
    # A manifest-listed event log missing on disk is absent from every
    # measurement above.
    issues += list(missing_logs)
    # Records a writer dropped: only the intervals they could fall in went
    # unmeasured, but the session is not whole evidence.
    issues += [gap_issue(gap) for gap in gap_list]
    if hardware_not_decoded:
        issues.append(hardware_not_decoded)
    simulation = bool(manifest.get("simulation"))
    realtime_issues = [issue for issue in (realtime_issue(n, simulation)
                                           for n in manifest_nodes) if issue]
    delivery = [issue for n in manifest_nodes for issue in delivery_issues(n)]
    # Bridge and control loops --sim excuses: they never asked for realtime.
    realtime_exempt = [n.get("name") for n in manifest_nodes if simulation
                       and n.get("loop_tier") in ACTUATION_TIERS
                       and n.get("realtime") == "not_requested"]
    talos_rev = manifest.get("talos_git_revision")
    talos_rev = talos_rev if isinstance(talos_rev, str) else ""
    talos_revision = (
        talos_rev + (" (dirty)" if manifest.get("talos_git_dirty") else "")
        if talos_rev else ""
    )
    config_sha = manifest.get("config_sha256")
    config_sha = config_sha if isinstance(config_sha, str) and config_sha else "NOT RECORDED (non-bundle launch)"
    git_rev = manifest.get("git_revision")
    git_rev = git_rev if isinstance(git_rev, str) and git_rev else "NOT RECORDED (unstamped or non-bundle)"
    return {"session_id": manifest.get("session_id"),
            "config_sha256": config_sha,
            # A --config=release bundle's source revision; older manifests lack it.
            "git_revision": git_rev + (" (dirty)" if manifest.get("git_dirty") else ""),
            # Present only when a separate robot repo was stamped against a
            # talOS git checkout.
            **({"talos_git_revision": talos_revision} if talos_revision else {}),
            # exit_signal is 0 unless a signal killed the node; older manifests lack it.
            "nodes": [{**{k: n.get(k) for k in ("name", "restart_count", "exit_code")},
                       "exit_signal": n.get("exit_signal", 0),
                       **{k: n.get(k) for k in ("quarantined", "recorder_failed", "log_capped")},
                       # Older manifests lack both (NOT RECORDED).
                       "loop_tier": n.get("loop_tier") or "—",
                       "realtime": realtime_summary(n),
                       "delivery": delivery_summary(n)}
                      for n in manifest_nodes],
            # Every run and why it ended (launcher README "Session manifest");
            # absent in manifests written before the launcher recorded runs.
            "runs": {
                n.get("name"): {
                    "binary_sha256": n.get("binary_sha256") if isinstance(n.get("binary_sha256"), str) else "",
                    "runs": [r for r in n.get("runs", []) if isinstance(r, dict)]
                            if isinstance(n.get("runs"), list) else [],
                    "runs_dropped": n.get("runs_dropped")
                                    if isinstance(n.get("runs_dropped"), int)
                                    and not isinstance(n.get("runs_dropped"), bool)
                                    else 0,
                }
                for n in manifest_nodes
            },
            "session_issues": issues,
            "realtime_issues": realtime_issues,
            "realtime_exempt": realtime_exempt,
            "delivery_issues": delivery,
            # launcher_drops(); informational: output logs are not
            # acceptance evidence, the event logs are.
            "output_drops": output_drops,
            # controller_link(); null unless the bridge accepted a State.
            "first_state_ms": first_state_ms,
            "state_stream": source, "state_overall": stats(overall),
            "state_enabled": stats(enabled),
            # Enabled /hw/state intervals at or past the manifest's
            # command_timeout_us, and that bound; both null when the
            # manifest records none.
            "enabled_gaps": gaps, "enabled_gap_bound_ms": gap_bound_ms,
            # The p99 rows' bound, 2 x the manifest's period_us; null when
            # the manifest records none.
            "state_p99_bound_ms": p99_bound_ms,
            "state_sequence_gaps": seq_gaps,
            "target_receipt_age": {k: stats(v) for k, v in sorted(targets.items())},
            "target_age_at_tick": {k: stats(v) for k, v in sorted(tick_ages.items())},
            "timer_lateness": {k: stats(v) for k, v in sorted(timers.items())},
            "bridge_request_to_command": {"process": bridge,
                                          **{k: stats(v) for k, v in bridge_split.items()}},
            "feedback_age_us": feedback_age(states),
            "state_to_request_ms": {k: stats(v) for k, v in sorted(to_request.items())},
            "driver_station_to_lane_ms": {k: stats(v) for k, v in sorted(to_lane.items())},
            # Per producer, the packets it did not answer before the next,
            # by the packet's enabled bit.
            "driver_station_to_lane_unanswered": unanswered,
            "driver_station_to_command_ms": stats(to_command),
            "clock_drift_ppm": clock_drift_ppm(status_records, spans),
            "never_enabled": never_enabled,
            # log_dump's line, or null: the session's hardware packets were
            # recorded under another protocol and not decoded.
            "hardware_not_decoded": hardware_not_decoded,
            "status_stream": status_source, "status": status_summary,
            "bridge_socket_counters": bridge_socket_counters(status_summary),
            # alert_summary(); informational, as the operator-visibility
            # design has it: --strict does not judge alerts.
            "alerts": alert_summary(records, spans), "verdicts": verdicts,
            "limitations": ["State timing is bridge IPC publication or one consumer dispatch stream, not raw UDP arrival; never pooled duplicate readers.",
                            "Enabled uses the logged DS enabled bit, held until its next observation; DS silence is not proof of continued physical enablement.",
                            "Bridge request to command runs from the requesting tick's start to the command's publication on /hw/command (after the bridge's UDP send succeeds), not its delivery across the network to the RoboRIO; with several owners the merged observation can be another owner's older request, overstating it.",
                            "Alert times are publication times of their status topic: an alert is timed from the first record showing it active to the first showing it clear (or that topic's last record), so a topic published every P ms resolves them to P, and a publisher that stops (a crash) holds its last state until its next record.",
                            "Counter deltas exclude unknown increments before the first sample and during resets; clock mapping is not absolute synchronization.",
                            "Capped, truncated or unfinished sessions cannot establish whole-session acceptance; retain raw logs."],
            # Only in a session with a log gap, so a session without one
            # reports exactly as before: every gap (log_dump's `gap` member
            # and its process), each process's records lost and gaps, and
            # the intervals each row left unmeasured.
            **({"log_gaps": gap_list, "records_lost": records_lost,
                "intervals_across_gaps": {"state_overall": across_state,
                                          "state_enabled": across_state + across_ds,
                                          "state_sequence": across_seq,
                                          "bridge_request_to_command": across_bridge,
                                          "state_to_request": across_to_request,
                                          "driver_station_to_lane": across_to_lane,
                                          "driver_station_to_command": across_to_command}}
               if gap_list else {})}


def alert_failures(report):
    """Error-level alert activations that fail `--fail-on-alerts`."""
    failures = []
    alerts = report.get("alerts")
    if not isinstance(alerts, dict):
        return failures
    for name, alert in alerts.items():
        if not isinstance(alert, dict) or alert.get("level") != "error":
            continue
        activations = alert.get("activations", 0)
        first_ms = alert.get("first_active_ms")
        first = (f", first at {first_ms:.6g} ms"
                 if isinstance(first_ms, (int, float)) and not isinstance(first_ms, bool)
                 and math.isfinite(first_ms) else "")
        at_end = ", active at end" if alert.get("active_at_end") else ""
        failures.append(f"error alert {name}: {activations} activations{first}{at_end}")
    return failures


def strict_failures(report, fail_on_alerts=False):
    """Reasons a --strict run rejects the session; empty means acceptance."""
    failures = [f"{v['measurement']}: {v['verdict']}" for v in report["verdicts"]
                if v["required"] and v["verdict"] != "PASS"] + report["session_issues"] \
        + report["realtime_issues"] + report["delivery_issues"]
    if fail_on_alerts:
        failures += alert_failures(report)
    return failures
