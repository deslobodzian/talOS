"""Single-clock latency joins, controller link, clock drift, alerts, and counters."""

import bisect
import math
import statistics

from .records import across_gap, is_target_lane, scalars, stats, stream


def request_to_command(records, spans=None):
    """The event-driven bridge's reaction to requests (REQ-RT-20), as
    (process, samples, unmeasured), each sample (request ms, command ms):
    for each observation (boot_id,
    observed_time_us) a merged /hw/command carries, its first command's time
    minus the first /hw/request/<node> carrying it. A command repeating an
    observation (the heartbeat) is no reaction, and one no request carried by
    then (a timeout's neutral command adopting the State, even if a request
    observing that State follows it) is skipped. A sample spans from the
    request before that first one in its node's request stream, or the
    stream's start (where an earlier request carrying the observation could
    be missing), to the
    command; it is unmeasured, and counted, when that span meets a log gap
    (lost_spans) of the bridge or of any node whose requests were searched."""
    requests, commands, process = [], [], None
    for r in records:
        hardware = r.get("hardware")
        if r["kind"] != "SEND" or not isinstance(hardware, dict) \
                or "observed_time_us" not in hardware:
            continue
        key = (hardware.get("boot_id"), hardware["observed_time_us"])
        if r["topic"].startswith("/hw/request/"):
            requests.append((r["now_ms"], (r["process"], r["topic"]), key))
        elif r["topic"] == "/hw/command":
            commands.append((r["now_ms"], key))
            process = r["process"]
    # Each observation's first request, and the request before it in its
    # stream (the log's start before its first: a gap at its head could hold
    # one).
    first_request, last = {}, {}
    for now, request_stream, key in sorted(requests, key=lambda q: q[0]):
        if key not in first_request:
            first_request[key] = (now, last.get(request_stream, -math.inf))
        last[request_stream] = now
    logs = {process} | {request_stream[0] for _, request_stream, _ in requests}
    samples, seen, unmeasured = [], set(), 0
    for now, key in sorted(commands, key=lambda c: c[0]):
        if key not in seen and first_request.get(key, (math.inf,))[0] <= now:
            requested, since = first_request[key]
            if across_gap(spans or {}, logs, since, now):
                unmeasured += 1
            else:
                samples.append((requested, now))
        seen.add(key)
    return process, samples, unmeasured


# REQ-RT-25: each latency row is the difference of two readings of one
# clock. Every time subtracted below is a main-processor time (a record's
# now or publish); a RoboRIO time (sample_time_us, observed_time_us) is
# only matched or ordered against another of the same boot, never
# subtracted from a main-processor one, whose mapping to it is uncertain by
# milliseconds (docs/DATA_FLOW.md).


def observations(records, prefix):
    """The SEND records on topics starting with `prefix` that carry an
    observation, as (now_ms, record, (boot_id, observed_time_us)), by time."""
    found = []
    for r in records:
        hardware = r.get("hardware")
        if (r["kind"] == "SEND" and r["topic"].startswith(prefix)
                and isinstance(hardware, dict) and "observed_time_us" in hardware):
            found.append((r["now_ms"], r, (hardware.get("boot_id"),
                                           hardware["observed_time_us"])))
    return sorted(found, key=lambda f: f[0])


# The age the RoboRIO reports for a signal whose timestamp Phoenix could not
# give (PhoenixBackend.cpp Age(): UINT32_MAX, while the sample is valid).
UNKNOWN_AGE_US = 2**32 - 1


def feedback_age(states):
    """Per motor and CAN sensor ("motor <id>", "sensor <id>"), the age of
    its motion feedback in each State of the selected /hw/state stream: the
    older of its position_age_us and velocity_age_us. The RoboRIO measured
    each (the signal's age at its read), so each is already a difference of
    its one clock; a sample the State marks invalid is skipped. An age of
    UNKNOWN_AGE_US (Phoenix's timestamp was unknown) is no age: the sample
    is left out of the statistics and counted in `sentinel`. A device with
    only such samples reads count 0, NOT MEASURED."""
    ages, sentinels = {}, {}
    for r in states:
        hardware = r.get("hardware")
        if not isinstance(hardware, dict):
            continue
        for kind, member in (("motor", "motors"), ("sensor", "sensors")):
            for sample in hardware.get(member, ()):
                if not sample.get("valid"):
                    continue
                device = (kind, sample["id"])
                values = ages.setdefault(device, [])
                age = (sample["position_age_us"], sample["velocity_age_us"])
                if UNKNOWN_AGE_US in age:
                    sentinels[device] = sentinels.get(device, 0) + 1
                else:
                    values.append(max(age))
    return {f"{kind} {device}": {**(stats(values, "us") or {"count": 0}),
                                 "sentinel": sentinels.get((kind, device), 0)}
            for (kind, device), values in sorted(ages.items())}


def state_to_request(states, records, spans):
    """Per actuator owner (the process sending /hw/request/<node>), the
    tick time of its first request carrying each State's observation less
    that State's /hw/state publication: request_to_command's join, keyed
    (boot_id, sample_time_us) to (boot_id, observed_time_us). It ends at the
    tick's start, where request to command begins, so the two rows add up
    along the path. A State the stream lacks gives no sample; one whose span
    meets a log gap of the owner's log, which could hide an earlier request
    carrying it, is unmeasured and counted. Returns ({node: [ms]}, count)."""
    published = {}
    for r in states:
        hardware = r.get("hardware")
        if isinstance(hardware, dict) and "sample_time_us" in hardware:
            published.setdefault((hardware.get("boot_id"), hardware["sample_time_us"]),
                                 r["publish_ms"])
    first = {}
    for now, r, key in observations(records, "/hw/request/"):
        first.setdefault((r["process"], key), now)
    delays, unmeasured = {}, 0
    for (node, key), now in first.items():
        since = published.get(key)
        if since is None:
            continue
        # A node whose every sample met a gap is listed, as not measured.
        samples = delays.setdefault(node, [])
        if across_gap(spans, {node}, since, now):
            unmeasured += 1
        else:
            samples.append(now - since)
    return delays, unmeasured


def driver_station_to_lane(packets, records, spans):
    """Per producer (a process publishing a target lane), each Driver
    Station packet's /hw/state/driver_station publication to that
    producer's next lane publication at or after it, a release included,
    taken only when that publication comes before the stream's next packet
    (the last packet's window is open): the row is the reaction of a
    producer that is publishing. A packet the producer did not answer in
    its window gives no sample and is counted unanswered per producer,
    apart by the packet's own enabled bit (ds_enabled, as the enabled rows
    read it): "enabled" (a stall, or by design an operator producer not yet
    armed or in a mode it does not serve) and "other" (disabled), with
    their "total"; if any unanswered packet has no enabled bit (not
    decoded), the split is not measured and both are null, as every row
    that needs the bit is in such a session. So a producer silent while
    disabled (teleop releases its lanes once and then publishes nothing) is
    no sample spanning the silence, and one that stalls while enabled shows
    in its own count. It ends where target age at the tick begins. A
    sample, or an unanswered window, that meets a log gap of the producer's
    log (which could hide a send) or of the packet stream's (which could
    hide the next packet) is unmeasured and counted.
    Returns ({node: [ms]}, {node: {"total", "enabled", "other"}}, unmeasured)."""
    sends = {}
    for r in records:
        if r["kind"] == "SEND" and is_target_lane(r["topic"]):
            sends.setdefault(r["process"], []).append(r["publish_ms"])
    packets = sorted(packets, key=lambda p: p["publish_ms"])
    windows = [(p["publish_ms"], later["publish_ms"], p.get("ds_enabled"))
               for p, later in zip(packets, packets[1:])]
    if packets:
        windows.append((packets[-1]["publish_ms"], math.inf,
                        packets[-1].get("ds_enabled")))
    stream_logs = {p["process"] for p in packets[:1]}
    delays, unanswered, unmeasured = {}, {}, 0
    for node, times in sorted(sends.items()):
        times.sort()
        samples = delays.setdefault(node, [])
        counts = {True: 0, False: 0, None: 0}
        logs = {node} | stream_logs
        for since, until, enabled in windows:
            index = bisect.bisect_left(times, since)
            answer = times[index] if index < len(times) else math.inf
            if across_gap(spans, logs, since, min(answer, until)):
                unmeasured += 1
            elif answer < until:
                samples.append(answer - since)
            else:
                counts[None if enabled is None else bool(enabled)] += 1
        # A packet without its enabled bit (not decoded) leaves the split
        # not measured: null, as every row that needs the bit is.
        split = counts[None] == 0
        unanswered[node] = {"total": sum(counts.values()),
                            "enabled": counts[True] if split else None,
                            "other": counts[False] if split else None}
    return delays, unanswered, unmeasured


def dispatches(records):
    """Each record's dispatch as (process, run, dispatch_index), keyed by
    the record's position in `records`. A restarted node logs under the same
    process name with its dispatch index counting from 0 again
    (EventLoopBase::begin_run), so a process's records start a new run
    after its EXIT record or where, in time order, the index decreases."""
    runs, found = {}, {}
    order = sorted((r["process"], r["now_ms"], r["dispatch_index"], position, r["kind"])
                   for position, r in enumerate(records)
                   if r.get("dispatch_index") is not None and r["kind"] != "GAP")
    for process, _, index, position, kind in order:
        run, last, exited = runs.get(process, (0, -1, False))
        if exited or index < last:
            run += 1
        runs[process] = (run, index, kind == "EXIT")
        found[position] = (process, run, index)
    return found


def driver_station_to_command(packets, records, spans, enabled_at, bridge):
    """For each teleop Driver Station packet that shows the robot enabled,
    its /hw/state/driver_station publication to the first /hw/command built
    from it: the earliest tick in which a Target selected a lane published
    at or after this packet and before the next one (its READ record) and
    its node sent a request (the same dispatch of the same run), then the
    bridge's first command at or after that tick that merged it: of the
    same boot, with an observation no older than the request's (a merged
    command carries its oldest owner's, so with two owners it waits for the
    other's next request). Observations are only compared. The robot must
    still be enabled at the command (enabled_at). A sample whose span meets
    a log gap of the bridge's log, or of a node that selected a lane or sent
    a request, is unmeasured and counted. Returns ([ms], count)."""
    keys = dispatches(records)
    requests = {}
    for position, r in enumerate(records):
        hardware = r.get("hardware")
        if (r["kind"] == "SEND" and r["topic"].startswith("/hw/request/")
                and isinstance(hardware, dict) and "observed_time_us" in hardware
                and position in keys):
            requests[keys[position]] = (r["now_ms"], (hardware.get("boot_id"),
                                                      hardware["observed_time_us"]))
    selections = [(position, r) for position, r in enumerate(records)
                  if r["kind"] == "READ" and is_target_lane(r["topic"])]
    packets = sorted(packets, key=lambda p: p["publish_ms"])
    published = [p["publish_ms"] for p in packets]
    # Each packet's earliest selection: a tick whose lane was published in
    # its window [this packet, the next packet). One pass over the ticks.
    first_tick = {}
    for now, lane, request in sorted((r["now_ms"], r["publish_ms"], requests[keys[position]])
                                     for position, r in selections
                                     if keys.get(position) in requests):
        packet = bisect.bisect_right(published, lane) - 1
        if packet >= 0 and packet not in first_tick:
            first_tick[packet] = request
    commands = [(now, key) for now, _, key in observations(records, "/hw/command")]
    command_times = [now for now, _ in commands]
    logs = {bridge} | {r["process"] for _, r in selections} | {key[0] for key in requests}
    delays, unmeasured = [], 0
    for packet, (requested, (boot, observed)) in sorted(first_tick.items()):
        if not packets[packet].get("ds_enabled") \
                or (packets[packet].get("hardware") or {}).get("mode") != "teleop":
            continue
        since = published[packet]
        command = None
        # Walk from the request; the walk ends at the first command that
        # merged it, of another boot, or once the robot is disabled.
        for index in range(bisect.bisect_left(command_times, requested), len(commands)):
            now, (command_boot, command_observed) = commands[index]
            if command_boot != boot or not enabled_at(now):
                break
            if command_observed >= observed:
                command = now
                break
        if command is None:
            continue
        if across_gap(spans, logs, since, command):
            unmeasured += 1
        else:
            delays.append(command - since)
    return delays, unmeasured


def clock_drift_ppm(status_records, spans):
    """How fast the bridge's clock_offset_us (its mapping of gateway time to
    node time) changes per main-processor second, in ppm: the least-squares
    slope of the valid offsets against their /hw/status publication times,
    fitted within each run of one estimator (one clock_boot_id and
    clock_resets_count, and no log gap of the status stream's log between
    two samples) and pooled across runs. It is the two oscillators' relative
    drift; no latency is computed across the clocks. None without two valid
    samples at different times in one run."""
    status_processes = {r["process"] for r in status_records[:1]}
    lost = sorted(span for process in status_processes
                  for span in spans.get(process, ()))
    lost_ends = [end for _, end in lost]
    runs = {}
    for r in status_records:
        fields = scalars(r["decoded"])
        time = r["publish_ms"]
        offset = fields.get("clock_offset_us")
        if (fields.get("clock_offset_valid") is not True
                or not isinstance(offset, (int, float)) or isinstance(offset, bool)
                or not math.isfinite(offset)
                or not isinstance(time, (int, float)) or isinstance(time, bool)
                or not math.isfinite(time)
                or across_gap(spans, status_processes, time, time)):
            continue
        run = (fields.get("clock_boot_id"), fields.get("clock_resets_count"),
               bisect.bisect_left(lost_ends, time))
        runs.setdefault(run, []).append((time, offset))
    covariance = variance = 0.0
    for samples in runs.values():
        mean_time = statistics.fmean(time for time, _ in samples)
        mean_offset = statistics.fmean(offset for _, offset in samples)
        covariance += sum((time - mean_time) * (offset - mean_offset)
                          for time, offset in samples)
        variance += sum((time - mean_time) ** 2 for time, _ in samples)
    # µs of offset per ms of time, × 1000: µs per s, which is ppm.
    if not variance or not math.isfinite(variance) or not math.isfinite(covariance):
        return None
    ppm = covariance / variance * 1000
    return ppm if math.isfinite(ppm) else None


def alert_summary(records, spans=None):
    """Each alert that was ever active, as `<topic>/<field path>`: its level,
    the stream it was read from, its first activation, activation count, and
    longest and total active time, from the `alerts` log_dump puts on a status
    topic's records (log_dump names the fields; nothing here parses a name).
    Times are publication times (publish_ms), so a reader's receipt delay
    does not stretch an interval: an alert is active from the first record
    showing it true to the first showing it false, or, still active at the
    end, to its topic's last record. An active span that meets a log gap of
    its stream's log (lost_spans) is counted as an activation but timed in
    neither longest nor total (None when no span is left), and
    `spans_across_gap` counts it."""
    summary = {}
    for topic in sorted({r["topic"] for r in records if r.get("alerts")}):
        source, rows = stream(records, topic)
        rows = sorted((r for r in rows if r.get("alerts")), key=lambda r: r["publish_ms"])
        since, intervals, levels = {}, {}, {}
        for r in rows:
            for alert in r["alerts"]:
                name = alert["name"]
                levels[name] = alert["level"]
                intervals.setdefault(name, [])
                if alert["active"] and name not in since:
                    since[name] = r["publish_ms"]
                elif not alert["active"] and name in since:
                    intervals[name].append((since.pop(name), r["publish_ms"]))
        for name, start in since.items():
            intervals[name].append((start, rows[-1]["publish_ms"]))
        for name, active in intervals.items():
            if not active:
                continue
            durations = [end - start for start, end in active
                         if not across_gap(spans or {}, {rows[0]["process"]}, start, end)]
            summary[f"{topic}/{name}"] = {
                "level": levels[name], "stream": source,
                "first_active_ms": active[0][0], "activations": len(active),
                "longest_ms": max(durations, default=None),
                "total_ms": sum(durations) if durations else None,
                "active_at_end": name in since}
            if len(durations) < len(active):
                summary[f"{topic}/{name}"]["spans_across_gap"] = len(active) - len(durations)
    return dict(sorted(summary.items()))


def controller_link(states, state_source, status_records, status_source):
    """Whether the bridge accepted a State from the controller: (measured,
    passes, first accepted State in ms from the start of the log or None,
    detail). The bridge publishes /hw/state only for a State it accepted, so
    its first record is the first acceptance; without one, /hw/status says
    whether any was accepted (state_age_us is 0 and alert_error_link_lost true
    until the first), and the first record after one, less its state_age_us,
    dates it. Under the launcher the bridge's exit status cannot say
    this: the launcher ends a bounded session by stopping it, and a stop
    exits 0 whether or not a State arrived."""
    if states:
        first = states[0]["publish_ms"]
        return True, True, first, (
            f"first accepted State at {first:.6g} ms from the start of the log "
            f"({state_source} /hw/state); the wait before it includes the controller's boot")

    def after_a_state(record):
        fields = scalars(record["decoded"])
        return fields.get("state_age_us", 0) > 0 or fields.get("alert_error_link_lost") is False
    accepted = [r for r in status_records if after_a_state(r)]
    if accepted:
        # A status record follows its State by up to one status period; its
        # state_age_us dates the State itself.
        age_us = scalars(accepted[0]["decoded"]).get("state_age_us", 0)
        first = max(0, accepted[0]["publish_ms"] - age_us / 1000)
        return True, True, first, (
            f"first accepted State at {first:.6g} ms from the start of the log "
            f"(first /hw/status after it less its state_age_us, {status_source}; "
            "no /hw/state record)")
    if status_records:
        span = status_records[-1]["publish_ms"] - status_records[0]["publish_ms"]
        return True, False, None, (
            "the bridge never received a State from the controller: no /hw/state record, "
            f"and {len(status_records)} /hw/status records ({status_source}) over "
            f"{span:.6g} ms report none accepted")
    return False, False, None, "no /hw/state or /hw/status record"


# BridgeStatus UDP socket and incoming State loss counters (REQ-OPS-20,
# TODO.md RT-28), surfaced directly in the report alongside /hw/status.
BRIDGE_SOCKET_COUNTERS = (
    "socket_send_failures_count",
    "socket_reopens_count",
    "state_sequence_gaps_count",
    "state_decode_failures_count",
    "socket_send_would_block_count",
)


def bridge_socket_counters(status_summary):
    """Per-counter summary for the BridgeStatus UDP socket / State loss
    counters present in status_summary, or None when none were recorded."""
    found = {key: status_summary[key]
             for key in BRIDGE_SOCKET_COUNTERS if key in status_summary}
    return found or None


def state_sequence_gaps(states, spans):
    """Count missed /hw/state sequences within each gateway boot from decoded
    State records (hardware.boot_id and hardware.sequence, TODO.md RT-28).
    Consecutive pairs across a boot change are not counted; pairs meeting a
    log gap of the state stream's log are skipped and counted in `unmeasured`.
    Returns (summary_or_None, unmeasured)."""
    state_logs = {r["process"] for r in states[:1]}
    sequenced = [r for r in states
                 if isinstance(r.get("hardware"), dict) and "sequence" in r["hardware"]]
    intervals = missed = gap_count = longest_run = unmeasured = 0
    longest_at_ms = None
    for previous, current in zip(sequenced, sequenced[1:]):
        prev_hw, curr_hw = previous["hardware"], current["hardware"]
        if prev_hw.get("boot_id") != curr_hw.get("boot_id"):
            continue
        if across_gap(spans, state_logs, previous["now_ms"], current["now_ms"]):
            unmeasured += 1
            continue
        prev_seq, curr_seq = prev_hw["sequence"], curr_hw["sequence"]
        if curr_seq <= prev_seq:
            continue
        intervals += 1
        skipped = curr_seq - prev_seq - 1
        if skipped > 0:
            missed += skipped
            gap_count += 1
            if skipped > longest_run:
                longest_run = skipped
                longest_at_ms = previous["publish_ms"]
    if intervals == 0:
        return None, unmeasured
    return {"intervals": intervals, "missed": missed, "gaps": gap_count,
            "longest_run": longest_run, "longest_at_ms": longest_at_ms}, unmeasured
