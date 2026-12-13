"""Manifest loading, decoded struct parsing, streams, completeness, and gaps."""

import bisect
import json
import math
from pathlib import Path
import re
import statistics


def _reject_non_finite_json(token):
    raise ValueError(f"non-finite JSON constant: {token}")


def load_manifest(path):
    """Reads and validates a session manifest.json object."""
    try:
        manifest = json.loads(Path(path).read_text(encoding="utf-8"),
                              parse_constant=_reject_non_finite_json)
    except RecursionError as error:
        raise ValueError(f"{path}: manifest JSON nested too deeply") from error
    except UnicodeDecodeError as error:
        raise ValueError(f"{path}: manifest JSON is not valid UTF-8") from error
    if not isinstance(manifest, dict):
        raise ValueError(f"{path}: manifest root must be a JSON object")
    nodes = manifest.get("nodes")
    if not isinstance(nodes, list) or not all(isinstance(n, dict) for n in nodes):
        raise ValueError(f"{path}: manifest 'nodes' must be a list of objects")
    return manifest


def stats(values, unit="ms"):
    """Count, min, median, nearest-rank p99 and max, each named with its unit;
    None for no values (a row with no sample is not measured, not 0)."""
    values = sorted(
        v for v in values
        if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
    )
    if not values:
        return None
    return {"count": len(values), f"min_{unit}": values[0],
            f"median_{unit}": statistics.median(values),
            f"p99_{unit}": values[math.ceil(.99 * len(values)) - 1],
            f"max_{unit}": values[-1]}


def _is_finite_scalar(value):
    return isinstance(value, bool) or (
        isinstance(value, (int, float)) and math.isfinite(value)
    )


def parse_structured_jsonl(lines):
    """Parses `log_dump --format structured-jsonl` lines into `(records, meta)`.

    The trailing `{"meta": {...}}` summary record carries `log_damage`,
    `hardware_not_decoded`, and `hardware_protocol_disagreements`.
    """
    records = []
    meta = {}
    for line in lines:
        if not line:
            continue
        item = json.loads(line, parse_constant=_reject_non_finite_json)
        if isinstance(item, dict) and len(item) == 1 and "meta" in item:
            raw_meta = item["meta"]
            if isinstance(raw_meta, dict):
                meta = raw_meta
            continue
        records.append(item)
    return records, meta


def envelope_header(decoded):
    """Returns `(mode_since_us, active)` from a decoded TargetEnvelope dict, or None."""
    if not isinstance(decoded, dict):
        return None
    mode_since_us = decoded.get("mode_since_us")
    active = decoded.get("active")
    if (isinstance(mode_since_us, int) and not isinstance(mode_since_us, bool)
            and mode_since_us >= 0 and isinstance(active, bool)):
        return (mode_since_us, active)
    return None


def format_decoded(value):
    """Formats a structured `decoded` JSON value in concise human-readable text."""
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, dict):
        inner = ", ".join(f"{k}: {format_decoded(v)}" for k, v in value.items())
        return "{" + inner + "}"
    if isinstance(value, list):
        return "[" + ", ".join(format_decoded(v) for v in value) + "]"
    if value is None:
        return ""
    return str(value)


def scalars(decoded):
    """Top-level finite scalar fields from a structured `decoded` dict.

    Only depth-1 scalar fields are returned; nested structs, arrays, strings
    (including `"nan"`/`"inf"`/`"-inf"`), and non-dict inputs are ignored.
    """
    if not isinstance(decoded, dict):
        return {}
    return {
        key: value
        for key, value in decoded.items()
        if _is_finite_scalar(value)
    }


def status_scalars(decoded):
    """Top-level BridgeStatus scalars plus active `can_buses[0..can_bus_count-1]`
    slot scalars keyed as `can_buses[i].<field>`, so unused zeroed slots
    never overwrite active CAN buses (REQ-OPS-16, REQ-OPS-20)."""
    if not isinstance(decoded, dict):
        return {}
    found = {
        key: value
        for key, value in decoded.items()
        if _is_finite_scalar(value)
    }
    buses = decoded.get("can_buses")
    if isinstance(buses, list):
        count = found.get("can_bus_count")
        if "can_bus_count" not in decoded:
            limit = len(buses)
        elif isinstance(count, int) and not isinstance(count, bool) and count >= 0:
            limit = min(count, len(buses))
        else:
            limit = 0
        for index in range(limit):
            slot = buses[index]
            if not isinstance(slot, dict):
                continue
            for key, value in slot.items():
                if _is_finite_scalar(value):
                    found[f"can_buses[{index}].{key}"] = value
    return found


def stream(records, topic):
    groups = {}
    for record in records:
        if record["topic"] == topic and record["kind"] in ("SEND", "MESSAGE"):
            groups.setdefault((record["process"], record["kind"]), []).append(record)
    # Never merge copies of the same frame from several readers. Prefer the
    # publisher (bridge IPC publication, not raw UDP arrival), else one reader.
    if not groups:
        return None, []
    key = max(groups, key=lambda k: (k[1] == "SEND", len(groups[k]), k[0]))
    return "/".join(key), sorted(groups[key], key=lambda r: r["now_ms"])


# A target lane, /<subsystem>/target/<source>, by the segment rules of
# talOS/NAMING.md (naming::IsTargetLane is the authority): each segment starts
# with a lowercase letter and has no doubled or trailing underscore, and the
# whole name fits kMaxTopicBytes, which also bounds both segments below
# kMaxSegmentBytes. Abbreviations and direction suffixes are not re-checked:
# the launcher refuses a graph that uses them.
_SEGMENT = r"[a-z](?:_?[a-z0-9])*"
_TARGET_LANE = re.compile(rf"/{_SEGMENT}/target/{_SEGMENT}")
MAX_TOPIC_BYTES = 31


def is_target_lane(topic):
    return (len(topic) <= MAX_TOPIC_BYTES
            and _TARGET_LANE.fullmatch(topic) is not None)


TARGET_AGE_LIMIT_MS = 25


# The loops on the actuation path (talOS/process LoopTier): a gap in one is a
# gap in a hardware request (ARCHITECTURE.md "The tick").
ACTUATION_TIERS = ("control", "bridge")


def realtime_summary(node):
    """A node's realtime outcome as the launcher recorded it from its registry
    row: the grant, then any refused steps; NOT RECORDED in a manifest that
    predates it, NOT REPORTED for a node that never reported one."""
    if "realtime" not in node:
        return "NOT RECORDED"
    grant = node["realtime"] or "NOT REPORTED"
    refused = node.get("realtime_refused", "")
    return f"{grant} ({refused})" if refused else grant


def realtime_issue(node, simulation):
    """Why a node's loop ran without its realtime grant, or None. Only the
    actuation path counts, and under --sim only a node that asked
    (TALOS_REALTIME=1) and was refused part of it."""
    tier, grant = node.get("loop_tier", ""), node.get("realtime", "")
    if tier not in ACTUATION_TIERS or grant in ("", "full"):
        return None
    if simulation and grant == "not_requested":
        return None
    return (f"{node.get('name')}: {tier} loop ran without its realtime grant: "
            + realtime_summary(node))


# What each node's registry row says it lost (talOS/introspection README
# "Wake loss"), as the launcher records it per node, summed over its runs:
# each should stay 0. NOT RECORDED in a manifest that predates the counts,
# and for a member whose row the launcher never saw (Studio's bridge).
DELIVERY_COUNTERS = ("wake_failures", "stalled_arms", "wake_fallbacks", "requests_skipped")
# --strict rejects every one of them (REQ-OPS-43). A wake notification a
# writer could not send left its reader asleep until its backstop, and a
# request the bridge's latest-value read passed over is one its subsystem
# never merged. A stalled arm and a wake fallback lost nothing, but the
# loop drained that watcher (a stalled arm) or every input (a fallback) on
# its timers, backstop or poll tick instead of on publication: the latency
# of every prompt handler (REQ-RT-19), and for a fallback the no-polling
# guarantee (REQ-RT-02, REQ-RT-21), did not hold for it.
STRICT_DELIVERY = DELIVERY_COUNTERS


def delivery_summary(node):
    """A node's nonzero delivery counters, "none", or NOT RECORDED."""
    if not any(key in node for key in DELIVERY_COUNTERS):
        return "NOT RECORDED"
    return ", ".join(delivery_count(node, key) for key in DELIVERY_COUNTERS
                     if node.get(key)) or "none"


def delivery_count(node, key):
    """`key=value`; the bridge's skipped requests also per subsystem."""
    split = node.get("requests_skipped_by_subsystem") if key == "requests_skipped" else None
    detail = (f" ({', '.join(f'{k}={v}' for k, v in split.items())})"
              if isinstance(split, dict) and split else "")
    return f"{key}={node[key]}{detail}"


def delivery_issues(node):
    """Why --strict rejects a node's runs, one line per nonzero count."""
    return [f"{node.get('name')}: {delivery_count(node, key)}"
            for key in STRICT_DELIVERY if node.get(key)]


# The launcher's own notes in talos.log (talOS/launcher child_output.cc) of
# output it could not keep, each with its byte count and the output it was
# lost from: a member's <name>.log, talos.log itself, or the launcher's
# stdout or stderr.
LAUNCHER_DROPS = (
    (re.compile(r"^\[launcher\] (\S+): (\d+) bytes of output dropped \(marked in (.+)\)$",
                re.MULTILINE),
     lambda m: f"{m[2]} bytes dropped from {Path(m[3]).name}"),
    (re.compile(r"^\[launcher\] (\d+) bytes of output dropped here: (.+)$", re.MULTILINE),
     lambda m: f"{m[1]} bytes dropped from talos.log ({m[2]})"),
    # ", at most": part of the count was inside a write that may yet finish.
    (re.compile(r"^\[launcher\] (\d+) bytes for the launcher's (\w+) were not "
                r"written(, at most)?", re.MULTILINE),
     lambda m: f"{'up to ' if m[3] else ''}{m[1]} bytes dropped from the "
               f"launcher's {m[2]}"),
    (re.compile(r"^\[launcher\] output log reached (\d+) bytes; later output is dropped$",
                re.MULTILINE),
     lambda m: f"talos.log reached its {m[1]}-byte cap; later lines dropped"),
)


def launcher_drops(session, manifest):
    """One line per output the launcher's talos.log says lost bytes, in the
    order noted; None when the manifest names no launcher log (written before
    it did). The file is read beside the manifest, wherever the session was
    copied."""
    if not isinstance(manifest, dict):
        return None
    name = manifest.get("launcher_log")
    if not isinstance(name, str) or not name or "\x00" in name:
        return None
    path = Path(session) / Path(name).name
    try:
        text = path.read_text(errors="replace")
    except OSError as error:
        return [f"{path.name} unreadable ({error.strerror})"]
    found = [(m.start(), describe(m)) for pattern, describe in LAUNCHER_DROPS
             for m in pattern.finditer(text)]
    return [line for _, line in sorted(found)]


def missing_logs(session, manifest):
    """One issue per event log listed on a node in `manifest` that is absent
    beside `manifest.json` (neither `<name>` nor any rotated
    `<stem>.segment<k>.tlog`, talOS/events/log/format.h)."""
    if not isinstance(manifest, dict):
        return []
    nodes = manifest.get("nodes")
    if not isinstance(nodes, list):
        return []
    session_dir = Path(session)
    file_names = set()
    try:
        for entry in session_dir.iterdir():
            try:
                if entry.is_file():
                    file_names.add(entry.name)
            except OSError:
                continue
    except OSError:
        pass
    issues = []
    for node in nodes:
        if not isinstance(node, dict):
            continue
        node_name = node.get("name")
        raw_paths = node.get("log_paths")
        candidates = []
        if isinstance(raw_paths, list):
            candidates.extend(raw_paths)
        log_path = node.get("log_path")
        if log_path is not None:
            candidates.append(log_path)
        seen_raw = set()
        seen_names = set()
        for raw in candidates:
            if not isinstance(raw, str) or not raw or raw in seen_raw:
                continue
            seen_raw.add(raw)
            if "\x00" in raw:
                issues.append(f"{node_name}: missing log {raw}")
                continue
            name = Path(raw).name
            if not name:
                issues.append(f"{node_name}: missing log {raw}")
                continue
            if name in seen_names:
                continue
            seen_names.add(name)
            if name in file_names:
                continue
            stem = name[:-5] if name.endswith(".tlog") else name
            segment_re = re.compile(re.escape(stem) + r"\.segment\d+\.tlog")
            if any(segment_re.fullmatch(entry) for entry in file_names):
                continue
            issues.append(f"{node_name}: missing log {name}")
    return issues


def log_gaps(records):
    """Every GAP record log_dump exported (a stretch of records its log's
    writer dropped, talOS/events/log/format.h), as its `gap` member with the
    process whose log holds it."""
    return [{"process": r["process"], **r["gap"]} for r in records if r["kind"] == "GAP"]


def gap_issue(gap):
    """A gap as a session issue: its process, span, loss and cause."""
    return (f"{gap['process']}: log gap from {gap['start_ms']:.6g} to {gap['end_ms']:.6g} ms, "
            f"{gap['records']} records lost ({gap['cause']}"
            + (", closed at the stop)" if gap["closed_at_flush"] else ")"))


def lost_spans(gaps):
    """Per process, each of its log's gaps as the span holding every time a
    record it dropped named (its now, event and publish times):
    [min(start_ms, first_lost_ms), last_lost_ms], or [start_ms, end_ms] for a
    GAP without its detail. The record capture resumed with, at end_ms, was
    kept, so a detailed span stops at the last record lost. Overlapping
    intervals are sorted and merged per process so across_gap is O(log G)."""
    raw = {}
    for gap in gaps:
        first, last = gap.get("first_lost_ms"), gap.get("last_lost_ms")
        low = gap["start_ms"] if first is None else min(gap["start_ms"], first)
        high = gap["end_ms"] if last is None else last
        if math.isnan(low) or math.isnan(high):
            continue
        if low > high:
            low, high = high, low
        raw.setdefault(gap["process"], []).append((low, high))
    merged = {}
    for process, intervals in raw.items():
        intervals.sort()
        out = []
        for start, end in intervals:
            if out and start <= out[-1][1]:
                if end > out[-1][1]:
                    out[-1] = (out[-1][0], end)
            else:
                out.append((start, end))
        merged[process] = out
    return merged


def across_gap(spans, processes, low, high):
    """Whether [low, high] meets a lost span of any of these processes' logs:
    a record of theirs could be missing inside it, so an interval it bounds
    is not measured."""
    if math.isnan(low) or math.isnan(high):
        return False
    for process in processes:
        intervals = spans.get(process)
        if not intervals:
            continue
        index = bisect.bisect_right(intervals, (high, math.inf)) - 1
        if index >= 0 and low <= intervals[index][1]:
            return True
    return False


def recorded_bound(manifest, key):
    """The manifest's positive uint32 `key` (a [robot] value the launcher
    records), or None when it records none."""
    value = manifest.get(key)
    if (isinstance(value, int) and not isinstance(value, bool)
            and 0 < value <= 0xFFFFFFFF):
        return value
    return None
