// Per-run health and contract monitoring for Launcher: registry row reads,
// hardware bridge protocol check, realtime/recording flag notes, live
// endpoint parity against --describe, and liveness/stall kills.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "bridge/topics.h"
#include "talOS/events/context.h"
#include "talOS/introspection/registry.h"
#include "talOS/launcher/console_line.h"
#include "talOS/launcher/hardware_record.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_internal.h"
#include "talOS/protocol/types.h"
#include "talOS/rtms/rtms.h"

namespace talos::launcher {
namespace {

constexpr int kMaxStatusDrainAttempts = 4;

// The topic ends a registry row published, or nullopt while it has
// published none and its loop has not yet started: a row is visible from its
// claim, and a writer that never sets kFlagConstructing (the hardware bridge,
// the simulation gateway) publishes its sources just after, before setting
// its realtime outcome or first dispatch. Once kFlagConstructing is clear and
// either RealtimeOf(flags) or dispatch_count > 0 is observed, source_count == 0
// is an empty published endpoint list so CheckEndpoints catches a node that
// declared endpoints in --describe but published none at runtime
// (REQ-CONTRACT-11). Sources are written once per claim, before the count
// (NodeRegistration::publish), so the acquire below sees them whole.
// `complete` is false when the row could not hold them all.
std::optional<std::vector<naming::SourceShape>> PublishedEndpoints(
    const introspect::NodeRecord& record, uint32_t flags, bool& complete) {
  // Load dispatch_count before source_count so an acquire sees sources already
  // published before a writer's first dispatch.
  const uint64_t dispatch =
      record.dispatch_count.load(std::memory_order_acquire);
  const uint32_t count = record.source_count.load(std::memory_order_acquire);
  if (count == 0) {
    const bool loop_started =
        (flags & introspect::kFlagConstructing) == 0 &&
        (introspect::RealtimeOf(flags).has_value() || dispatch > 0);
    if (!loop_started) return std::nullopt;
    complete =
        record.declared_source_count.load(std::memory_order_relaxed) == 0;
    return std::vector<naming::SourceShape>{};
  }
  const auto held = std::min<uint32_t>(
      count, static_cast<uint32_t>(introspect::kMaxSourcesPerNode));
  complete =
      record.declared_source_count.load(std::memory_order_relaxed) <= held;
  std::vector<naming::SourceShape> out;
  out.reserve(held);
  for (uint32_t s = 0; s < held; ++s) {
    const introspect::SourceRecord& source = record.sources[s];
    naming::SourceShape& shape = out.emplace_back();
    shape.kind = static_cast<event::SourceKind>(source.kind);
    shape.name = introspect::read_name(source.name, introspect::kMaxNameBytes);
    shape.message_bytes = source.message_bytes;
    shape.alignment = source.alignment;
    shape.flags = source.flags;
  }
  return out;
}

// What a row says its run lost (introspect::DeliveryLossOf), with the
// bridge's skipped requests split per subsystem, read from its request
// sources only when DeliveryLossOf found any.
DeliveryCounts DeliveryCountsOf(const introspect::NodeRecord& record) {
  const introspect::DeliveryLoss loss = introspect::DeliveryLossOf(record);
  DeliveryCounts counts{.wake_failures = loss.wake_failures,
                        .stalled_arms = loss.stalled_arms,
                        .wake_fallbacks = loss.wake_fallbacks,
                        .requests_skipped = {}};
  if (loss.requests_skipped == 0) return counts;
  const auto held =
      std::min<uint32_t>(record.source_count.load(std::memory_order_acquire),
                         static_cast<uint32_t>(introspect::kMaxSourcesPerNode));
  for (uint32_t s = 0; s < held; ++s) {
    const introspect::SourceRecord& source = record.sources[s];
    std::string name =
        introspect::read_name(source.name, introspect::kMaxNameBytes);
    const uint64_t dropped = source.dropped.load(std::memory_order_relaxed);
    if (dropped == 0 || !introspect::IsRequestRead(
                            static_cast<event::SourceKind>(source.kind), name))
      continue;
    // `/hw/request/<subsystem>`, as the bridge reads it.
    const std::string_view prefix{introspect::naming::kRequestTopicPrefix};
    if (name.starts_with(prefix)) name.erase(0, prefix.size());
    counts.requests_skipped.emplace_back(std::move(name), dropped);
  }
  return counts;
}

// Which signal of a found row stopped moving, for the stall kill's line:
// the heartbeat of a constructing run, or the dispatch count of a running
// one, with whether its reporting thread's heartbeat still moved or was
// unchanged too.
std::string StallReport(const internal::NodeLaunch& launch, bool constructing,
                        SupervisionTime now) {
  const auto ms = [now](SupervisionTime since) {
    return std::to_string(
        std::chrono::duration_cast<std::chrono::milliseconds>(now - since)
            .count());
  };
  const RunLiveness& run = launch.liveness;
  if (constructing) {
    return " stalled: construction heartbeat unchanged for " +
           ms(run.heartbeat_changed_at()) + " ms";
  }
  return " stalled: dispatch count unchanged for " +
         ms(run.progress_changed_at()) + " ms (heartbeat " +
         (now - run.heartbeat_changed_at() < launch.limits.heartbeat_timeout
              ? "still moving)"
              : "unchanged too, for " + ms(run.heartbeat_changed_at()) +
                    " ms)");
}

}  // namespace

namespace internal {

BridgeStatusObserver::BridgeStatusObserver(RTMSQueue q, std::size_t id,
                                           ProtocolVersionField field,
                                           std::size_t bytes)
    : queue{std::move(q)},
      reader_id{id},
      version_field{field},
      scratch(bytes) {}

BridgeStatusObserver::~BridgeStatusObserver() {
  queue.release_reader(reader_id);
}

void BridgeStatusObserver::Drain() {
  MessageInfo info{};
  for (int attempt = 0; attempt < kMaxStatusDrainAttempts; ++attempt) {
    const ReadResult result = queue.read_next(reader_id, scratch, info);
    if (result != ReadResult::TORN) return;
  }
}

BridgeStatusObserver::Sample BridgeStatusObserver::ReadLatest() {
  MessageInfo info{};
  const ReadResult result = queue.read_next(reader_id, scratch, info);
  if (result != ReadResult::OK) return {};
  return {true, ReadProtocolVersion(version_field, scratch)};
}

std::unique_ptr<BridgeStatusObserver> BridgeStatusObserver::Open(
    const std::vector<NodeDescription>& described) {
  for (const auto& node : described) {
    if (node.roster_name != kHardwareNodeName || !node.answered) continue;
    for (const auto& source : node.declared.sources) {
      if (source.kind != event::SourceKind::SENDER ||
          source.name != ::bridge::topics::kStatus) {
        continue;
      }
      const auto field = ResolveProtocolVersionField(source.bfbs, source.schema,
                                                     source.message_bytes);
      if (!field) return nullptr;
      try {
        RTMSQueue queue{source.name,
                        source.message_bytes,
                        source.alignment,
                        schema::Identity{source.schema, source.schema_hash, {}},
                        source.slots,
                        RTMSOptions{.read_mode = ReadMode::LATEST,
                                    .publisher = false,
                                    .session_owner = false}};
        const auto reader_id = queue.register_reader();
        if (!reader_id) return nullptr;
        return std::make_unique<BridgeStatusObserver>(
            std::move(queue), *reader_id, *field, source.message_bytes);
      } catch (const std::exception& e) {
        ConsoleLine(std::cerr)
            << "[launcher] cannot observe " << source.name
            << " for hardware protocol check: " << e.what() << "\n";
        return nullptr;
      }
    }
  }
  return nullptr;
}

// What a reaped run's row says it lost as the run ended, and its `flags`
// (the event log flags among them, set into `flags`). A run that exits
// takes a last sample and then releases its row, which keeps that sample
// until the next claim (NodeRegistration::release); a killed run leaves its
// row as its last sample left it. The supervision pass reads rows only
// while the session runs (WatchRun), so this read, once per reaped run, is
// what carries the counts a run gained while the session stopped into the
// session manifest (REQ-OPS-43). A row is the run's only while it carries the
// run's pid and session and a heartbeat at or after `spawned_ns`, the run's
// spawn on the host monotonic clock: a claim stores a heartbeat, so a row the
// run claimed has one, and a row an earlier run of a reused pid left behind
// does not, even when the run itself claimed none. Of those, the newest
// heartbeat wins; a row claimed again during the read is passed over. A
// released row another process claims before the reap is no longer the
// run's, and the run's counts are then what the supervision pass last read;
// a claim takes a just-released row only when every other row is held or
// was released after it (NodeRegistration::claim; a restart storm).
// Loads from the mapped segment only: no lock, no disk.
std::optional<DeliveryCounts> FinalDeliveryCounts(
    const introspect::RegistryMapping& registry, pid_t pid, uint64_t session_id,
    int64_t spawned_ns, uint32_t& flags) {
  const auto claiming = static_cast<uint64_t>(introspect::SlotState::CLAIMING);
  std::optional<DeliveryCounts> counts;
  int64_t newest = 0;
  for (const auto& record : registry.header()->nodes) {
    const auto generation = record.generation.load(std::memory_order_acquire);
    if (record.state.load(std::memory_order_acquire) == claiming ||
        record.pid != static_cast<uint64_t>(pid) ||
        record.session_id != session_id)
      continue;
    const auto beat =
        record.heartbeat_monotonic_ns.load(std::memory_order_relaxed);
    if (beat < spawned_ns || (counts && beat <= newest)) continue;
    DeliveryCounts read = DeliveryCountsOf(record);
    const uint32_t read_flags = record.flags.load(std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_acquire);
    if (record.generation.load(std::memory_order_relaxed) != generation ||
        record.state.load(std::memory_order_relaxed) == claiming)
      continue;
    counts = std::move(read);
    flags = read_flags;
    newest = beat;
  }
  return counts;
}

}  // namespace internal

// Checks the bridge's live `/hw/status` `protocol_version_id` once per
// bridge run, warning once to stderr + talos.log when it differs from
// `protocol::kProtocolVersion`.
void Launcher::CheckBridgeProtocol(
    const NodeProcessInfo& proc, internal::NodeLaunch& launch,
    internal::BridgeStatusObserver* status_observer) const {
  if (status_observer == nullptr || proc.name != kHardwareNodeName ||
      launch.protocol_checked) {
    return;
  }
  const internal::BridgeStatusObserver::Sample sample =
      status_observer->ReadLatest();
  if (!sample.received) return;
  launch.protocol_checked = true;
  if (sample.version && *sample.version != protocol::kProtocolVersion) {
    ConsoleLine(std::cerr)
        << "[launcher] warning: " << proc.name << " (pid " << proc.pid
        << ") reports hardware protocol " << *sample.version << " on "
        << ::bridge::topics::kStatus
        << ", but this launcher was built for hardware protocol "
        << protocol::kProtocolVersion
        << "; hardware packets in this session may not match this build\n";
  }
}

// A run's registry row reports its loop's realtime outcome once the node
// asked for it, or decided not to (introspect::RealtimeOf; introspection
// README "Realtime scheduling"). Warned about once per run
// (RealtimeWarning); the member keeps the worst outcome any run reported,
// in the live manifest and so in the final one, which session_report
// --strict judges. Returns whether `proc` changed.
bool Launcher::NoteRealtime(NodeProcessInfo& proc, internal::NodeLaunch& launch,
                            uint32_t flags) const {
  const std::optional<process::RealtimeOutcome> outcome =
      introspect::RealtimeOf(flags);
  if (!outcome) return false;
  if (launch.realtime_seen) {
    const auto added = static_cast<std::uint8_t>(
        outcome->refused & ~launch.realtime_seen->refused);
    if (added == 0) return false;
    launch.realtime_seen->refused |= added;
  } else {
    launch.realtime_seen = *outcome;
  }
  const std::string warning = RealtimeWarning(
      proc.name, proc.pid, *launch.realtime_seen, options_.simulation);
  if (!warning.empty()) ConsoleLine(std::cerr) << warning;
  return proc.RecordRealtime(*launch.realtime_seen);
}

// A run's registry row says its event log failed
// (introspect::kFlagRecorderFailed): the rest of that run is not recorded;
// or has a gap (kFlagLogGap): its writer dropped records and records on,
// which also makes the member recorder_failed (NodeProcessInfo::
// RecordLogGap); or reached its byte share (kFlagLogCapped): it either
// stopped there too or deletes its oldest records as it records on, which
// the line says (CappedLogStopped, which reads the log's directory, so the
// session file thread writes that line). Reported once per member and kind
// (a gap once per run's log), and recorded as the member's recorder_failed,
// log_gap or log_capped while the node still runs -- in the live manifest
// Studio reads, and so in the final one, where a run killed during a gap
// leaves no GAP record to find. Called by each supervision pass that reads
// the run's row of `proc`, roster member `member`, and once more when the
// run is reaped, from the row it left. Returns whether `proc` changed.
bool Launcher::NoteRecording(std::size_t member, NodeProcessInfo& proc,
                             internal::NodeLaunch& launch, uint32_t flags) {
  const std::string& log =
      proc.log_paths.empty() ? proc.log_path : proc.log_paths.back();
  // Once per run's log: each run that dropped records is named.
  const bool gap =
      (flags & introspect::kFlagLogGap) != 0 && proc.RecordLogGap(log);
  if (gap) internal::PrintLogGap(proc.name, log);
  // Once per run: record this run's log in recorder_failed_logs independently
  // of the per-member stderr-once flags in recording_reported.
  bool changed = gap;
  if ((flags & introspect::kFlagRecorderFailed) != 0 &&
      !launch.run_recorder_failed) {
    launch.run_recorder_failed = true;
    if (proc.RecordRecorderFailure(log)) changed = true;
  }
  const uint32_t fresh =
      flags & ~launch.recording_reported &
      (introspect::kFlagRecorderFailed | introspect::kFlagLogCapped);
  if (fresh == 0) return changed;
  launch.recording_reported |= fresh;
  if ((fresh & introspect::kFlagRecorderFailed) != 0) {
    proc.failed = true;
    ConsoleLine(std::cerr) << "[launcher] " << proc.name << " event log " << log
                           << " failed; the rest of this run is not recorded\n";
  }
  if ((fresh & introspect::kFlagLogCapped) != 0) {
    proc.log_capped = true;
    // Which of the two the line says is in the log's directory.
    PostSessionFile(SessionFileJob::kCappedLine, member,
                    [line = "[launcher] " + proc.name + " event log " + log +
                            " reached its byte budget; ",
                     log] {
                      SessionFileResult result;
                      result.warning =
                          line +
                          (CappedLogStopped(log)
                               ? "the rest of this run is not recorded\n"
                               : "it keeps recording, deleting its oldest "
                                 "records\n");
                      return result;
                    });
  }
  return true;
}

// Compares a run's published endpoints with its member's probe. The graph
// lint checked only what the probe declared (Node::describing() must not
// change a node's endpoints), so a run that differs runs a graph nobody
// checked: a second writer, a reader of a topic nobody writes. Always
// reported on stderr and as the member's endpoint_mismatch. Without
// --allow-graph-errors it is then refused as the critical/non-critical
// split already treats a failure (README "Live endpoints"): a non-critical
// member is killed and not restarted, and the session runs on; a critical
// member's first run stops the session, as the lint refuses to start one;
// a critical member's restart, in a session that may be driving, is only
// reported, since the launcher cannot tell whether the robot is enabled.
// Returns whether `proc` changed.
bool Launcher::CheckEndpoints(NodeProcessInfo& proc,
                              internal::NodeLaunch& launch,
                              const std::vector<naming::SourceShape>& live,
                              bool complete) {
  const std::string mismatch =
      EndpointMismatch(launch.declared, live, complete);
  if (mismatch.empty()) return false;
  proc.endpoint_mismatch = true;
  ConsoleLine line{std::cerr};
  line << "[launcher] error: " << proc.name << " (pid " << proc.pid
       << "): live endpoints differ from its --describe probe, the "
          "graph the lint checked: "
       << mismatch << "; ";
  if (options_.allow_graph_errors) {
    line << "running anyway (--allow-graph-errors)\n";
  } else if (!launch.restart.critical()) {
    launch.endpoints_stopped = true;
    launch.heartbeat_killed = true;
    launch.kill_reason = kRunEndpointMismatch;
    SignalProcessGroup(proc.pid, SIGKILL);
    line << "non-critical: killing it, without restarts this "
            "session\n";
  } else if (proc.restart_count == 0) {
    endpoints_refused_ = true;
    launch.kill_reason = kRunEndpointMismatch;
    line << "stopping the session. A node must declare the same "
            "endpoints whether or not Node::describing(); in "
            "simulation, --sim --allow-graph-errors runs anyway.\n";
  } else {
    line << "a critical member's restart: the session keeps running\n";
  }
  return true;
}

// One supervision pass over a running member: finds its run's row in
// `registry` (null while unattached), records its progress, realtime (and, for
// non-observers, recording, delivery-loss, and live-endpoint) state, captures
// Studio bridge's `listening <port>` when applicable, and kills a run whose
// construction deadline passed or whose progress stopped past the startup
// grace. Returns whether `proc` changed.
bool Launcher::WatchRun(std::size_t member, NodeProcessInfo& proc,
                        internal::NodeLaunch& launch,
                        const introspect::RegistryMapping* registry,
                        internal::BridgeStatusObserver* status_observer) {
  CheckBridgeProtocol(proc, launch, status_observer);
  bool changed = false;
  uint32_t recording = 0;
  bool row_loop_started = false;
  std::optional<std::vector<naming::SourceShape>> live;
  bool live_complete = true;
  std::optional<DeliveryCounts> delivery;
  struct RowReads {
    std::optional<std::vector<naming::SourceShape>> published;
    std::optional<DeliveryCounts> loss;
  };
  const auto read_row = [&]() -> RowObservation {
    // FinalDeliveryCounts reads a reaped run's row by the same rule.
    auto row = internal::ReadRunRow(
        registry, proc.pid, options_.session_id, launch.spawned_monotonic_ns,
        [&](const introspect::NodeRecord& record, uint32_t flags) {
          RowReads reads;
          if (!launch.traits.observer) {
            // Once per run, from the pass that first sees its row active
            // with its endpoints published (CheckEndpoints).
            if (launch.compare_endpoints && !launch.endpoints_checked &&
                (flags & introspect::kFlagConstructing) == 0) {
              reads.published =
                  PublishedEndpoints(record, flags, live_complete);
            }
            reads.loss = DeliveryCountsOf(record);
          }
          return reads;
        });
    if (!row) return {};
    live = std::move(row->extra.published);
    delivery = std::move(row->extra.loss);
    recording = row->flags;
    row_loop_started = (row->flags & introspect::kFlagConstructing) == 0 &&
                       (introspect::RealtimeOf(row->flags).has_value() ||
                        row->observation.dispatch > 0);
    return row->observation;
  };
  // The clock is read around the row read, not taken from the pass's
  // start: the launcher's own stall earlier in the pass must not count
  // against this run (RunLiveness).
  const LivenessCheck check = launch.liveness.Watch(options_.supervision_clock,
                                                    read_row, launch.limits);
  if (row_loop_started) launch.loop_started = true;
  if (launch.traits.studio_bridge && output_) {
    if (ObserveStudioListeningPort(
            *output_, NodeOutputPath(options_.output_dir, proc.name), proc,
            launch.args, launch.studio_http_port, launch.studio_port_observed,
            launch.settled, launch.studio_port_announced)) {
      changed = true;
    }
  }
  if (launch.traits.observer) {
    // Observers record realtime outcome silently without warning or event-log
    // / delivery-loss / endpoint checks.
    if (const auto outcome = introspect::RealtimeOf(recording)) {
      if (proc.RecordRealtime(*outcome)) changed = true;
    }
  } else {
    if (NoteRecording(member, proc, launch, recording)) changed = true;
    if (NoteRealtime(proc, launch, recording)) changed = true;
    // Kept every pass, posted only when a count first leaves 0: a later
    // increase rides the next version the launcher posts anyway (at the
    // latest the one the run's end posts), so a healthy session's counts add
    // no manifest version.
    if (delivery && proc.RecordDeliveryLoss(*delivery)) changed = true;
    if (live) {
      launch.endpoints_checked = true;
      if (CheckEndpoints(proc, launch, *live, live_complete)) changed = true;
    }
  }
  if (!check.kill.empty()) {
    const bool constructing = (recording & introspect::kFlagConstructing) != 0;
    ConsoleLine(std::cerr) << "[launcher] " << proc.name
                           << (check.kill == kRunConstructionDeadline
                                   ? " construction deadline exceeded"
                               : check.kill == kRunHeartbeatMissing
                                   ? " heartbeat missing"
                                   : StallReport(launch, constructing,
                                                 check.judged_at))
                           << "; killing pid " << proc.pid << "\n";
    SignalProcessGroup(proc.pid, SIGKILL);
    launch.heartbeat_killed = true;
    launch.kill_reason = check.kill;
  }
  return changed;
}

}  // namespace talos::launcher
