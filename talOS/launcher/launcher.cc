#include "talOS/launcher/launcher.h"

#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

#include "bridge/topics.h"
#include "talOS/events/context.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/os/poller.h"
#include "talOS/introspection/hardware_lint.h"
#include "talOS/introspection/lock_file.h"
#include "talOS/introspection/registry.h"
#include "talOS/launcher/console_line.h"
#include "talOS/launcher/hardware_record.h"
#include "talOS/launcher/log_budget.h"
#include "talOS/launcher/session_lock.h"
#include "talOS/launcher/sleep_guard.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/process/process.h"
#include "talOS/protocol/types.h"
#include "talOS/rtms/rtms.h"
#include "toml.hpp"

namespace talos::launcher {

struct Launcher::BridgeStatusObserver {
  struct Sample {
    bool received{false};
    std::optional<std::uint16_t> version;
  };

  RTMSQueue queue;
  std::size_t reader_id{0};
  ProtocolVersionField version_field;
  std::vector<std::byte> scratch;

  BridgeStatusObserver(RTMSQueue q, std::size_t id, ProtocolVersionField field,
                       std::size_t bytes)
      : queue{std::move(q)},
        reader_id{id},
        version_field{field},
        scratch(bytes) {}
  ~BridgeStatusObserver() { queue.release_reader(reader_id); }
  BridgeStatusObserver(const BridgeStatusObserver&) = delete;
  BridgeStatusObserver& operator=(const BridgeStatusObserver&) = delete;

  void Drain() {
    MessageInfo info{};
    for (int attempt = 0; attempt < 4; ++attempt) {
      const ReadResult result = queue.read_next(reader_id, scratch, info);
      if (result != ReadResult::TORN) return;
    }
  }

  Sample ReadLatest() {
    MessageInfo info{};
    const ReadResult result = queue.read_next(reader_id, scratch, info);
    if (result != ReadResult::OK) return {};
    return {true, ReadProtocolVersion(version_field, scratch)};
  }

  static std::unique_ptr<BridgeStatusObserver> Open(
      const std::vector<NodeDescription>& described) {
    for (const auto& node : described) {
      if (node.roster_name != kHardwareNodeName || !node.answered) continue;
      for (const auto& source : node.declared.sources) {
        if (source.kind != event::SourceKind::SENDER ||
            source.name != ::bridge::topics::kStatus) {
          continue;
        }
        const auto field = ResolveProtocolVersionField(
            source.bfbs, source.schema, source.message_bytes);
        if (!field) return nullptr;
        try {
          RTMSQueue queue{
              source.name,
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
};

namespace {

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

// Phase one's report, warnings included.
void PrintDeclaredGraph(const std::vector<NodeDescription>& described,
                        const std::vector<naming::Diagnostic>& diagnostics,
                        std::size_t declared_topics,
                        const std::string& graph_path) {
  std::size_t answered = 0;
  for (const auto& node : described) answered += node.answered ? 1 : 0;

  ConsoleLine(std::cout)
      << "\n================ Declared Graph ==================\n";
  ConsoleLine(std::cout) << "Nodes described: " << answered << "/"
                         << described.size() << ", topics: " << declared_topics
                         << "\n";
  for (const auto& node : described) {
    ConsoleLine line{std::cout};
    line << "  " << (node.answered ? "\u2022" : "?") << " " << node.roster_name;
    if (node.answered) {
      line << " (" << node.declared.sources.size() << " sources)\n";
    } else {
      line << (node.missing ? " (not built)\n" : " (not described)\n");
    }
  }
  for (const auto& diagnostic : diagnostics) {
    auto& out =
        diagnostic.severity == naming::Severity::ERROR ? std::cerr : std::cout;
    ConsoleLine(out) << "  " << diagnostic.ToString() << "\n";
  }
  ConsoleLine(std::cout) << "Graph written to: " << graph_path << "\n";
  ConsoleLine(std::cout)
      << "==================================================\n";
}

void PrintManifest(const SessionManifest& manifest) {
  std::size_t described = 0;
  std::string roster;
  for (const auto& n : manifest.nodes) {
    if (!n.described) continue;
    ++described;
    if (!roster.empty()) roster += ", ";
    roster += n.name;
  }

  ConsoleLine(std::cout)
      << "\n================ Session Manifest ================\n";
  ConsoleLine(std::cout) << "Session ID: " << manifest.session_id << "\n";
  ConsoleLine(std::cout) << "Output Dir: " << manifest.output_dir << "\n";
  ConsoleLine(std::cout) << "Declared: " << described << "/"
                         << manifest.nodes.size()
                         << " nodes answered --describe, "
                         << manifest.declared_topics << " topics\n";
  ConsoleLine(std::cout) << "Declared nodes: "
                         << (roster.empty() ? "none" : roster) << "\n";
  ConsoleLine(std::cout) << "Nodes (" << manifest.nodes.size() << "):\n";
  for (const auto& n : manifest.nodes) {
    ConsoleLine(std::cout) << "  \u2022 " << n.name << " (pid=" << n.pid
                           << ", exit=" << n.exit_code
                           << (n.exit_signal != 0
                                   ? " (signal " + SignalText(n.exit_signal) +
                                         ")"
                                   : std::string{})
                           << ", records=" << n.record_count
                           << ", restarts=" << n.restart_count
                           << ", failed=" << (n.failed ? "yes" : "no")
                           << ", log=" << n.log_path << ")\n";
  }
  ConsoleLine(std::cout) << "Manifest written to: " << manifest.output_dir
                         << "/manifest.json\n";
  ConsoleLine(std::cout)
      << "==================================================\n";
}

// Each logging member's share of the session's log budget, in proportion to
// the bytes its log is expected to store per second, and at least what
// rotates (log_budget.h), and the window of record time every member's log
// keeps; its restarts draw on what its earlier runs left (Launcher::Restart).
LogSplit LogBudgets(const std::vector<NodeProcessInfo>& procs,
                    const std::vector<NodeDescription>& described,
                    const config::RobotConfig& robot_config,
                    uint64_t session_log_budget) {
  const TopicLoads loads = DeclaredTopicLoads(described, robot_config);
  std::vector<bool> logs(procs.size());
  std::vector<double> rates(procs.size(), -1);
  std::vector<uint64_t> floors(procs.size(), 0);
  for (std::size_t i = 0; i < procs.size(); ++i) {
    logs[i] = !procs[i].log_path.empty();
    if (!described[i].answered) continue;
    rates[i] = ExpectedLogRate(described[i].declared,
                               MemberPeriodUs(robot_config, procs[i].name),
                               procs[i].name == kHardwareNodeName, loads);
    floors[i] = SmallestRotatingShare(described[i].declared);
  }
  return SplitLogBudget(session_log_budget, logs, rates, floors);
}

// The one line each gapped run's log gets (NodeProcessInfo::RecordLogGap).
// It says no more than that records were lost: a stall that lasts until the
// stop leaves nothing recorded after the gap, and a run killed during one
// leaves no GAP record.
void PrintLogGap(const std::string& member, const std::string& log) {
  ConsoleLine(std::cerr) << "[launcher] " << member << " event log " << log
                         << " lost records (a gap)\n";
}

// What a launch that started the roster in a shared-memory namespace
// (TALOS_SHM_NAMESPACE, Bazel's TEST_TMPDIR) leaves of its own besides its
// topic segments, removed when RunSession returns: the registry segment and
// its writer lock file, once no row of the registry is held by a running
// process of another session, and the session lock file. A namespace is
// rarely used twice, so each would otherwise stay until reboot: the segment
// in shared memory, the lock files in introspect::LockDirectory() (but for
// Bazel's TEST_TMPDIR, removed with the test). Not done outside a
// namespace: there the ordinary names are one set per host, which a node or
// tool run without a launcher may share. Skipped while an exception unwinds,
// when members may still run.
class NamespaceNames {
 public:
  NamespaceNames(const std::shared_ptr<const SessionLock>& session_lock,
                 uint64_t session_id)
      : session_lock_{session_lock}, session_id_{session_id} {}
  NamespaceNames(const NamespaceNames&) = delete;
  NamespaceNames& operator=(const NamespaceNames&) = delete;

  // The registry is removed only once the launch has prepared it.
  void RegistryPrepared() { registry_prepared_ = true; }

  ~NamespaceNames() {
    if (std::uncaught_exceptions() > 0 || !session_lock_) return;
    const std::string registry = ShmObjectName(introspect::kRegistryPath);
    if (!registry.starts_with("/~")) return;
    if (registry_prepared_)
      static_cast<void>(introspect::RemoveRegistryUnlessHeld(session_id_));
    // Still held, so no other launch's: removed before the lock is released
    // (SessionLock's destructor, after this one). Not when the path names
    // another file (Refresh false): that may be another launch's.
    if (session_lock_->Refresh()) ::unlink(session_lock_->path().c_str());
  }

 private:
  const std::shared_ptr<const SessionLock>& session_lock_;
  uint64_t session_id_;
  bool registry_prepared_{false};
};

// Feeds the service watchdog from the thread doing the session's end, after
// supervision: the log summary reads every record of every run's log and can
// outlast WATCHDOG_USEC. Beat() is called between bounded units of that work
// (each log file, every kRecordsPerBeat records, each of the manifest's two
// writes), never from a timer, so a summary that hangs inside one unit still
// starves the watchdog, as a hung supervision pass does (REQ-OPS-07).
class SessionEndWatchdog {
 public:
  static constexpr std::size_t kRecordsPerBeat = 4096;

  explicit SessionEndWatchdog(const SupervisionClock& clock)
      : clock_{clock}, interval_{notifier_.watchdog_interval()} {}

  // Sends WATCHDOG=1 when half of WATCHDOG_USEC has passed since the last.
  void Beat() {
    if (!interval_) return;
    const SupervisionTime now = clock_();
    if (now < next_) return;
    Send(now);
  }

  // Sends WATCHDOG=1 now, whenever the last went out: after a unit of work
  // that may have used most of an interval (the file thread's drain), so the
  // next unit starts with a whole WATCHDOG_USEC.
  void BeatNow() {
    if (interval_) Send(clock_());
  }

 private:
  const SupervisionClock& clock_;
  ServiceNotifier notifier_;
  std::optional<std::chrono::microseconds> interval_;
  SupervisionTime next_{SupervisionTime::min()};

  void Send(SupervisionTime now) {
    if (!interval_) return;
    notifier_.Send("WATCHDOG=1");
    next_ = ServiceNotifier::NextDeadline(now, *interval_);
  }
};

// Marks each member whose run's log a byte cap shortened (`<log>.capped`,
// CappedMarkerPath) though no live row showed it. One stat per log: done
// before the end time is made durable, so the version written before the
// log summary already names every capped log.
void MarkCappedLogs(std::vector<NodeProcessInfo>& procs) {
  for (auto& proc : procs) {
    for (const auto& path : proc.log_paths) {
      std::error_code ec;
      if (std::filesystem::exists(event::log::CappedMarkerPath(path), ec))
        proc.log_capped = true;
    }
  }
}

// Totals every run's event log into `procs` once the session has ended --
// record counts, gapped and damaged logs -- and returns the session's
// exit status before the endpoint refusal: 0, or the last nonzero exit code of
// a member whose exit counts (`exit_not_counted`, one per member, false: not
// the Studio bridge, and its last run did not end by the stop signal the
// launcher sent it, NodeRun::stopped_by_session). Of a member whose restart's
// trim may still be deleting its earlier runs' files (`trim_left`), only the
// last run's log is read: a file deleted under the summary would read as
// damage.
int SummarizeLogs(std::vector<NodeProcessInfo>& procs,
                  const std::vector<bool>& exit_not_counted,
                  const std::vector<bool>& trim_left,
                  SessionEndWatchdog& watchdog) {
  std::size_t walked = 0;
  // Only counts: the summary is VisitLog's, as SummarizeLog's is.
  const event::log::LogVisitor visitor{
      .manifest = {}, .record = [&](const event::log::LogReader::Record&) {
        if (++walked % SessionEndWatchdog::kRecordsPerBeat == 0)
          watchdog.Beat();
        return true;
      }};
  int exit_status = 0;
  for (std::size_t i = 0; i < procs.size(); ++i) {
    auto& proc = procs[i];
    // Every run's log: a restarted node's records are the sum of its runs.
    for (const auto& path : proc.log_paths) {
      if (trim_left[i] && path != proc.log_paths.back()) continue;
      bool gapped = false;
      // The segments a capped log kept, then the newest (LogSegmentFiles).
      for (const auto& file : event::log::LogSegmentFiles(path)) {
        watchdog.Beat();
        // Streamed: shutdown memory does not grow with the logs' size.
        try {
          const auto summary = event::log::VisitLog(file, visitor);
          proc.record_count += summary.record_count;
          if (!summary.damage.clean()) proc.RecordRecorderFailure(path);
          if (summary.gaps > 0) gapped = true;
        } catch (const event::log::IncompleteLogHeader& e) {
          // Cut while it was being created: no records to count.
          ConsoleLine(std::cerr)
              << "[launcher] skipping " << file << ": " << e.what() << "\n";
        } catch (...) {
          proc.RecordRecorderFailure(path);
        }
      }
      // A gap the live row did not show (a reporter that never sampled it)
      // is named here, once per run's log.
      if (gapped && proc.RecordLogGap(path)) PrintLogGap(proc.name, path);
    }
    if (proc.exit_code != 0 && !exit_not_counted[i])
      exit_status = proc.exit_code;
  }
  return exit_status;
}

struct LockRefreshState {
  bool lock_lost_reported{false};
  bool directory_lock_retaken_reported{false};
  bool directory_lock_lost_reported{false};
};

// What one refresh of the session's locks found: each transition, once
// (LockRefreshState), and the lines that say so, for whoever records it.
struct LockRefresh {
  bool session_lock_lost{false};
  bool directory_lock_retaken{false};
  bool directory_lock_lost{false};
  std::string lines;
};

// Refreshes the held session lock and session directory lock (either may be
// null). The supervision loop runs it on the session file thread, and
// records what it returns in the manifest; RefuseLaunch runs it on its own.
LockRefresh RefreshSessionLocks(const SessionLock* session_lock,
                                SessionDirectoryLock* session_directory,
                                const FlockFunction& lock_session_directory,
                                LockRefreshState& state) {
  LockRefresh found;
  if (session_lock != nullptr && !session_lock->Refresh() &&
      !state.lock_lost_reported) {
    state.lock_lost_reported = true;
    found.session_lock_lost = true;
    found.lines += "[launcher] the session lock " + session_lock->path() +
                   " was removed; a second launcher in this namespace "
                   "would no longer be refused\n";
  }
  using Refreshed = SessionDirectoryLock::Refreshed;
  // An unheld session.lock is retried only here, at supervision/refusal start
  // and then hourly: between two tries a retention whose probe locks again may
  // remove this session, and on a network log root this flock can block the
  // session file thread (RefuseLaunch's loop and its watchdog ping, there)
  // without end (README "Session segments and logs").
  const Refreshed directory =
      session_directory != nullptr
          ? session_directory->Refresh(lock_session_directory)
          : Refreshed::kHeld;
  if (session_directory != nullptr && directory == Refreshed::kTaken) {
    // Once: a lock taken stays held.
    found.lines += "[launcher] locked " + session_directory->path() +
                   ", which could not be locked when the session started; "
                   "retention passes over this session from now on\n";
  } else if (session_directory != nullptr && directory == Refreshed::kRetaken &&
             !state.directory_lock_retaken_reported) {
    state.directory_lock_retaken_reported = true;
    found.directory_lock_retaken = true;
    found.lines += "[launcher] " + session_directory->path() +
                   " was removed while this session held it; locked it "
                   "again on a new file, so retention passes over this "
                   "session again\n";
  } else if (session_directory != nullptr && directory == Refreshed::kLost &&
             !state.directory_lock_lost_reported) {
    state.directory_lock_lost_reported = true;
    found.directory_lock_lost = true;
    found.lines += "[launcher] " + session_directory->path() +
                   " was removed and cannot be locked again (retention "
                   "holds it, or the session directory was moved away); "
                   "retention may remove this running session\n";
  }
  return found;
}

}  // namespace

std::string RegistryCapacityError(const introspect::RegistryReader& reader,
                                  std::size_t registering) {
  const auto held = reader.held_rows();
  if (held.size() + registering <= introspect::kMaxNodes) return {};
  std::string holders;
  for (const auto& row : held) {
    if (!holders.empty()) holders += ", ";
    holders += (row.name.empty() ? std::string{"?"} : row.name) + " (pid " +
               std::to_string(row.pid) + ")";
  }
  return "the node registry has " + std::to_string(held.size()) + " of " +
         std::to_string(introspect::kMaxNodes) +
         " rows held by live processes (" + holders + "), and this roster's " +
         std::to_string(registering) +
         " nodes need a row each; a node without one would be killed as "
         "unregistered. Stop those processes first";
}

bool ResolveMaxRestarts(const config::RobotConfig& robot_config,
                        const LauncherOptions& options, int& out,
                        std::string& error) {
  if (options.max_restarts) {
    if (*options.max_restarts < 0) {
      error = "--max-restarts must be >= 0";
      return false;
    }
    out = *options.max_restarts;
    return true;
  }
  const auto node = robot_config.toml_data["robot"]["max_restarts"];
  if (!node) {
    out = kDefaultMaxRestarts;
    return true;
  }
  const auto* value = node.as_integer();
  if (value == nullptr || value->get() < 1 ||
      value->get() > std::numeric_limits<int>::max()) {
    error =
        "[robot] max_restarts must be an integer >= 1 (only --max-restarts 0 "
        "disables restarts)";
    return false;
  }
  out = static_cast<int>(value->get());
  return true;
}

std::string_view RunEndReason(std::string_view kill_reason, bool stopping,
                              int status) {
  const bool clean = WIFEXITED(status) && WEXITSTATUS(status) == 0;
  const int signal = WIFSIGNALED(status) ? WTERMSIG(status) : 0;
  if (kill_reason.empty() && !stopping) return clean ? kRunExit : kRunCrash;
  if (!kill_reason.empty() && kill_reason != kRunStop &&
      kill_reason != kRunStopTimeout)
    return kill_reason;
  if (kill_reason == kRunStopTimeout && signal == SIGKILL)
    return kRunStopTimeout;
  return clean || signal == SIGINT || signal == SIGTERM ? kRunStop : kRunCrash;
}

bool EndedByOwnStopSignal(std::string_view kill_reason, int status) {
  return (kill_reason == kRunStop || kill_reason == kRunStopTimeout) &&
         WIFSIGNALED(status) && WTERMSIG(status) == kStopSignal;
}

bool CappedLogStopped(const std::string& log_path) {
  // The kept segments and, unless it is mid-rotation, `log_path` itself.
  return event::log::LogSegmentFiles(log_path).size() < 2;
}

Launcher::Launcher(LauncherOptions options) : options_{std::move(options)} {
  if (options_.session_id == 0) options_.session_id = GenerateSessionId();
  const std::filesystem::path root =
      options_.output_dir.empty() ? "/tmp/talos_logs" : options_.output_dir;
  log_root_ = root.string();
  options_.output_dir = (root / std::to_string(options_.session_id)).string();
}

int Launcher::RefuseLaunch(std::string_view reason,
                           const config::RobotConfig* robot_config,
                           StopSignals& stop_signals) {
  // Without owning `session_lock_`, another session may already be live
  // (possibly with --no-studio or a custom HTTP port) or already serving a
  // real refusal: never overwrite <log_root>/last_refusal.json or bind the
  // Studio HTTP port unless this launcher holds the session lock.
  if (options_.describe_only || !options_.replay_inputs.empty() ||
      session_lock_ == nullptr) {
    return 1;
  }

  const std::string refusal_path =
      (std::filesystem::path{log_root_} / kLastRefusalFile).string();
  std::string json = "{\n  \"refused\": true,\n  \"reason\": ";
  json += Quoted(reason);
  json += ",\n  \"config_path\": ";
  json += Quoted(options_.config_path);
  json += ",\n  \"wall_ns\": ";
  json += std::to_string(WallClockNanos());
  json += "\n}\n";

  std::error_code dir_error;
  std::filesystem::create_directories(log_root_, dir_error);
  std::string write_error;
  const bool refusal_written =
      !dir_error &&
      WriteFileAtomically(refusal_path, json, options_.sync_file, write_error);
  if (!refusal_written) {
    ConsoleLine(std::cerr) << "[launcher] cannot write " << refusal_path << " ("
                           << (dir_error ? dir_error.message() : write_error)
                           << ")\n";
  }

  if (!options_.serve_refusal || !options_.start_studio_bridge ||
      BundleWithoutStudio(options_)) {
    return 1;
  }

  const std::string target = robot_config != nullptr
                                 ? robot_config->studio.bridge
                                 : std::string{"//studio/bridge:studio_bridge"};
  const NodeSpec spec =
      MakeNodeSpec(kStudioBridgeName, target, options_, /*studio_bridge=*/true);
  if (spec.binary_path.empty() ||
      ::access(spec.binary_path.c_str(), X_OK) != 0) {
    ConsoleLine(std::cerr)
        << "[launcher] cannot serve refusal: studio_bridge not executable at '"
        << (spec.binary_path.empty() ? target : spec.binary_path) << "'\n";
    return 1;
  }

  const decltype(config::RobotConfig::studio) defaults{};
  const uint16_t http_port = options_.studio_http_port.value_or(
      robot_config != nullptr ? robot_config->studio.http_port
                              : defaults.http_port);
  const std::string webroot =
      robot_config != nullptr ? EffectiveStudioWebroot(*robot_config, options_)
                              : (options_.bundle_has_studio &&
                                         !options_.bundle_studio_webroot.empty()
                                     ? options_.bundle_studio_webroot
                                     : defaults.webroot);
  const std::string topic =
      robot_config != nullptr ? robot_config->studio.topic : defaults.topic;

  std::vector<std::string> args{spec.binary_path,          topic,
                                std::to_string(http_port), webroot,
                                "--refusal-file",          refusal_path};
  if (!refusal_written) {
    args.emplace_back("--refusal-reason");
    args.emplace_back(reason);
  }

  stop_signals.Install();
  if (process::stop_requested.load()) return 1;

  std::optional<ChildOutput> refusal_output;
  try {
    refusal_output.emplace();
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr)
        << "[launcher] cannot start refusal studio_bridge output drain ("
        << e.what() << ")\n";
    return 1;
  }

  SupervisionWakeup wakeup;
  int stdout_fd = -1;
  std::string spawn_error;
  const pid_t pid = SpawnProcess(std::move(args), spawn_error,
                                 SpawnOutput::kStdoutPipe, &stdout_fd);
  if (pid < 0) {
    ConsoleLine(std::cerr) << "[launcher] cannot spawn refusal studio_bridge ("
                           << spawn_error << ")\n";
    return 1;
  }
  if (stdout_fd >= 0) {
    refusal_output->Add(stdout_fd, "/dev/null", kStudioBridgeName, pid,
                        /*echo=*/false, "listening ");
  }

  ServiceNotifier notifier;
  const auto watchdog = notifier.watchdog_interval();
  const auto start_time = options_.supervision_clock();
  SupervisionTime next_watchdog = SupervisionTime::max();
  SupervisionTime next_lock_refresh = SupervisionTime::min();
  const bool refreshes_locks =
      session_lock_ != nullptr || session_directory_ != nullptr;
  LockRefreshState lock_refresh_state;
  const auto deadline_after = [](SupervisionTime start, int duration_s) {
    if (duration_s <= 0) return SupervisionTime::max();
    const auto offset = std::chrono::duration_cast<SupervisionTime::duration>(
        std::chrono::seconds{static_cast<int64_t>(duration_s)});
    if (start > SupervisionTime::max() - offset) return SupervisionTime::max();
    return start + offset;
  };
  const SupervisionTime deadline =
      deadline_after(start_time, options_.duration_s);

  bool stop_sent = false;
  bool ready_sent = false;
  SupervisionTime shutdown_deadline = SupervisionTime::max();
  bool port_announced = false;

  const auto check_port = [&] {
    if (port_announced) return;
    const auto matched = refusal_output->MatchedLine("/dev/null", pid);
    if (!matched) return;
    constexpr std::string_view kPrefix = "listening ";
    if (!matched->starts_with(kPrefix)) return;
    const std::string_view value =
        std::string_view{*matched}.substr(kPrefix.size());
    int bound = 0;
    const auto* end = value.data() + value.size();
    const auto [ptr, ec] = std::from_chars(value.data(), end, bound);
    if (!value.empty() && ec == std::errc{} && ptr == end && bound >= 1 &&
        bound <= 65535) {
      port_announced = true;
      ConsoleLine(std::cout) << "[launcher] Launch refused; serving refusal on "
                                "http://localhost:"
                             << bound << "/drive\n";
    }
  };

  for (;;) {
    check_port();
    int status = 0;
    pid_t reaped = 0;
    do {
      reaped = ::waitpid(pid, &status, WNOHANG);
    } while (reaped < 0 && errno == EINTR);
    if (reaped == pid) {
      FinishProcessGroup(pid);
      refusal_output->Stop();
      check_port();
      if (!stop_sent) {
        ConsoleLine(std::cerr) << "[launcher] refusal studio_bridge exited ("
                               << ExitReason(status) << ")\n";
      }
      break;
    }
    if (reaped < 0) {
      ConsoleLine(std::cerr)
          << "[launcher] waitpid on refusal studio_bridge (pid " << pid
          << ") failed (" << std::strerror(errno) << ")\n";
      FinishProcessGroup(pid);
      refusal_output->Stop();
      break;
    }
    const SupervisionTime now = options_.supervision_clock();
    if (refreshes_locks && now >= next_lock_refresh) {
      next_lock_refresh = now + kLockFileRefresh;
      const LockRefresh refresh = RefreshSessionLocks(
          session_lock_.get(), session_directory_.get(),
          options_.lock_session_directory, lock_refresh_state);
      if (!refresh.lines.empty()) ConsoleLine(std::cerr) << refresh.lines;
    }
    // Notify systemd READY=1 only once the bridge is alive and has announced
    // its listening port, so an immediate EADDRINUSE exit never falsely
    // reports READY=1 before returning 1.
    if (port_announced && !ready_sent) {
      notifier.Send("READY=1");
      ready_sent = true;
      if (watchdog) {
        next_watchdog = ServiceNotifier::NextDeadline(now, *watchdog);
      }
    }
    if (ready_sent && watchdog && now >= next_watchdog) {
      notifier.Send("WATCHDOG=1");
      next_watchdog = ServiceNotifier::NextDeadline(now, *watchdog);
    }
    if (!stop_sent && (process::stop_requested.load() || now >= deadline)) {
      stop_sent = true;
      shutdown_deadline = now + kStopTimeout;
      SignalProcessGroup(pid, kStopSignal);
    }
    if (stop_sent && now >= shutdown_deadline) {
      SignalProcessGroup(pid, SIGKILL);
    }
    auto wake = SupervisionTime::max();
    const auto due = [&wake](SupervisionTime at) { wake = std::min(wake, at); };
    if (ready_sent && watchdog) due(next_watchdog);
    if (refreshes_locks) due(next_lock_refresh);
    if (stop_sent) {
      if (now < shutdown_deadline) due(shutdown_deadline);
    } else {
      due(deadline);
    }
    wakeup.Wait(wake == SupervisionTime::max()
                    ? std::chrono::nanoseconds::max()
                    : wake - options_.supervision_clock());
  }
  return 1;
}

int Launcher::Run() {
  // Declared first, so destroyed last: when RunSession returns, a roster
  // launch's stop handlers give way to the dispositions the launcher's
  // caller set only after it has returned, which is after Supervise has
  // reaped every member's run and killed its group (or no member was
  // spawned, and DescribeGraph reaped every probe), and after RunSession's
  // locals have unlinked the session's topic segments and released the
  // session lock (but for a lock refresh the session's end left in its call
  // on the session file thread, which holds it until that call returns);
  // and after the output drains have stopped and the session
  // directory's lock is released, below. Until then a stop is the
  // launcher's orderly one: none is lost, and none takes a default action
  // (ending the launcher) while a member, a probe or a segment of the
  // session exists. Afterwards there is nothing left for it to stop. An
  // exception that escapes RunSession once members are spawned puts the
  // dispositions back while those members still run: main.cc then returns
  // 1, and each member's guardian kills its group as the launcher exits.
  StopSignals stop_signals;
  // A session must not end because whoever reads the launcher's stdout or
  // stderr went away (a `tee` or a log pipe closing): its writes then fail
  // with EPIPE, which LauncherOutput survives (REQ-OPS-33). Children start
  // with the default again (SpawnProcess). Unlike the stop signals it is
  // never put back: LauncherOutput::Stop may leave a writer thread blocked
  // in a write to a stdout or stderr nobody reads (it detaches it after its
  // grace), and that write failing with EPIPE after Run returns must not
  // end the process.
  std::signal(SIGPIPE, SIG_IGN);
  // From here no launcher thread writes to descriptors 1 and 2 itself.
  try {
    launcher_output_.emplace();
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr) << "launcher: " << e.what()
                           << "; nothing was started\n";
    return 1;
  }
  const int status = RunSession(stop_signals);
  // Every member has been reaped, so its pipe has ended; then the
  // launcher's own lines get the descriptors' linger.
  if (output_) output_->Stop();
  output_.reset();
  launcher_output_.reset();
  session_directory_.reset();
  return status;
}

int Launcher::RunSession(StopSignals& stop_signals) {
  session_lock_ = nullptr;
  if (options_.check_session_lock) {
    std::string error;
    const auto lock = options_.acquire_session_lock(error, nullptr);
    if (!lock) {
      ConsoleLine(std::cerr) << "launcher: " << error << "\n";
      return 1;
    }
    return 0;
  }
  if (options_.describe_timeout_ms <= 0) {
    constexpr std::string_view kMessage = "--describe-timeout-ms must be > 0";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  if (options_.duration_s < 0) {
    constexpr std::string_view kMessage = "--duration-s must be >= 0";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  // The flag overrides every graph refusal, the safety ones included
  // (REQ-SAFE-27/28) and the live-endpoint refusal, so it never reaches a
  // real controller: --sim requires the loopback remote (below). Refused
  // before the config is read, so nothing is probed, written or spawned.
  if (options_.allow_graph_errors && !options_.simulation) {
    constexpr std::string_view kMessage =
        "--allow-graph-errors is accepted only with --sim; nothing was "
        "described or started";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  // Alone it would start the roster, which whoever passed it meant to check.
  if (options_.describe_as_launch && !options_.describe_only) {
    constexpr std::string_view kMessage =
        "--describe-as-launch requires --describe-only; nothing was described "
        "or started";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  if (!options_.sim_gateway_args.empty() && !options_.start_sim_gateway) {
    constexpr std::string_view kMessage =
        "--sim-gateway-arg requires --start-sim-gateway";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  if (options_.allow_capped_replay && options_.replay_inputs.empty()) {
    constexpr std::string_view kMessage =
        "--allow-capped-replay requires --replay-inputs SESSION_DIR";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  // The launcher gives the simulator the bridge's ports (SimulatorArgs); a
  // port written by hand as well could only disagree with the bridge's.
  for (const std::string& arg : options_.sim_gateway_args) {
    if (IsSimulatorPortArg(arg)) {
      const std::string message =
          "--sim-gateway-arg " + arg +
          " is refused: the launcher passes the simulator --port "
          "and --remote-port from [robot] controller_port and "
          "local_port, or from its --remote-port and --local-port; "
          "set those instead";
      ConsoleLine(std::cerr) << "launcher: " << message << "\n";
      return RefuseLaunch(message, nullptr, stop_signals);
    }
  }
  std::string bundle_error;
  if (!LoadBundle(options_, bundle_error)) {
    ConsoleLine(std::cerr) << "launcher: " << bundle_error << "\n";
    return RefuseLaunch(bundle_error, nullptr, stop_signals);
  }
  if (options_.config_path.empty()) {
    constexpr std::string_view kMessage =
        "--config PATH or --bundle PATH is required";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  // Recorded absolute (manifest.json, graph.json, every member's --config):
  // a relative path names nothing once the launcher's working directory is
  // forgotten.
  const bool config_was_relative =
      std::filesystem::path{options_.config_path}.is_relative();
  {
    std::error_code cwd_error;
    const auto absolute =
        std::filesystem::absolute(options_.config_path, cwd_error);
    if (!cwd_error) options_.config_path = absolute.lexically_normal().string();
  }
  if (options_.replay_inputs.empty() != options_.only.empty()) {
    ConsoleLine(std::cerr)
        << "launcher: --replay-inputs SESSION_DIR and --only NODE go "
           "together\n";
    return 1;
  }
  // A run that starts the roster owns the namespace's topics and registry
  // for its lifetime. --describe-only probes, and --replay-inputs runs one
  // node on recorded topics, without shared memory (RunOnRecordedInputs).
  const bool starts_roster =
      !options_.describe_only && options_.replay_inputs.empty();
  // Before the first thing such a launch creates that outlives it (the
  // session lock, its session directory, the probes, the topic segments,
  // the manifest): from here a stop request is an orderly stop at whatever
  // step it finds the launch (stopped_before_start below).
  if (starts_roster) stop_signals.Install();
  // The launch stops before its roster starts: only what a launch that
  // recorded nothing holds exists yet (README "Session segments and logs"),
  // and the stop's exit status is 0, as for any requested stop.
  const auto stopped_before_start =
      [&] {
        if (!starts_roster || !process::stop_requested.load()) return false;
        ConsoleLine(std::cout)
            << "[launcher] stop requested before the session started; "
               "nothing was started\n";
        return true;
      };
  session_lock_ = nullptr;
  // Shared with a lock refresh the session file thread may still be in.
  std::shared_ptr<const SessionLock> session_lock;
  // Destroyed before the lock, after the topic segments (declared later).
  NamespaceNames namespace_names{session_lock, options_.session_id};
  // The launcher's own reference goes with RunSession's locals, so the lock
  // is released when they are (Run's stop dispositions come back after).
  struct DropSessionLock {
    std::shared_ptr<const SessionLock>& held;
    explicit DropSessionLock(std::shared_ptr<const SessionLock>& lock)
        : held{lock} {}
    DropSessionLock(const DropSessionLock&) = delete;
    DropSessionLock& operator=(const DropSessionLock&) = delete;
    ~DropSessionLock() { held = nullptr; }
  } drop_session_lock{session_lock_};
  // The lock file is absent and the log root's full filesystem has no room
  // to create it (SessionLock::Acquire, LockSharesLogFilesystem): retention,
  // which may free that room, runs without the lock (Pruning::kUnlocked),
  // and the lock is taken after it.
  bool lock_needs_room = false;
  std::string lock_error;
  // False when the launch is refused: the lock is neither held nor waiting
  // for room retention can free.
  const auto take_lock = [&] {
    bool no_room = false;
    if (auto taken = options_.acquire_session_lock(lock_error, &no_room)) {
      session_lock = std::make_shared<const SessionLock>(std::move(*taken));
    } else {
      session_lock = nullptr;
    }
    session_lock_ = session_lock;
    lock_needs_room = !session_lock && no_room && LockSharesLogFilesystem();
    return session_lock != nullptr || lock_needs_room;
  };
  if (starts_roster) {
    if (!take_lock()) {
      ConsoleLine(std::cerr) << "launcher: " << lock_error << "\n";
      return RefuseLaunch(lock_error, nullptr, stop_signals);
    }
    if (lock_needs_room) {
      ConsoleLine(std::cerr)
          << "[launcher] " << lock_error
          << "; retention runs first, then the lock is taken\n";
    }
  }
  // Nothing is written to the log root until retention has run: on a full
  // log disk it is what makes room for the new session's directory.

  config::RobotConfig robot_config;
  try {
    robot_config = config::ParseRobotConfig(options_.config_path);
  } catch (const std::exception& e) {
    const std::string message =
        "failed to load config from " + options_.config_path + ": " + e.what();
    ConsoleLine(std::cerr) << "launcher: " << message << "\n";
    if (config_was_relative) {
      std::error_code cwd_ec;
      const auto cwd = std::filesystem::current_path(cwd_ec);
      if (!cwd_ec) {
        ConsoleLine(std::cerr)
            << "launcher: working directory is " << cwd
            << "; run from the repository root or pass an absolute "
               "--config path\n";
      }
    }
    return RefuseLaunch(message, nullptr, stop_signals);
  }
  // A simulation config (its gains, bindings and travel) never drives real
  // hardware. --describe-only and --replay-inputs touch none, but
  // --describe-as-launch asks --describe-only for the launch's verdict.
  // Of the launch's other refusals before its probes, this is the only one
  // that needs no lock, shared memory, socket or process: the session lock
  // (held by the session a check runs beside) and the registry's
  // preparation and capacity stay the launch's alone.
  if (robot_config.simulation_only && !options_.simulation &&
      (starts_roster || options_.describe_as_launch)) {
    const std::string message =
        options_.config_path + " sets [robot] simulation_only = true; " +
        (options_.describe_as_launch
             ? "a launch of it without --sim is refused, so it cannot be "
               "installed as the robot's; nothing was started"
             : "run it with --sim (or --describe-only); nothing was started");
    ConsoleLine(std::cerr) << "launcher: " << message << "\n";
    return RefuseLaunch(message, &robot_config, stop_signals);
  }
  std::string effective_remote;
  try {
    effective_remote = EffectiveRemoteAddress(robot_config, options_);
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr) << "launcher: " << e.what() << "\n";
    return RefuseLaunch(e.what(), &robot_config, stop_signals);
  }
  if (options_.simulation && effective_remote != "127.0.0.1") {
    const std::string message =
        "--sim requires remote 127.0.0.1; effective remote " + effective_remote;
    ConsoleLine(std::cerr) << "launcher: " << message << "\n";
    return RefuseLaunch(message, &robot_config, stop_signals);
  }
  std::string effective_local_address;
  try {
    effective_local_address = EffectiveLocalAddress(robot_config, options_);
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr) << "launcher: " << e.what() << "\n";
    return RefuseLaunch(e.what(), &robot_config, stop_signals);
  }
  if (options_.simulation && !effective_local_address.empty() &&
      effective_local_address != "127.0.0.1") {
    const std::string message =
        "--sim requires local_address unset or 127.0.0.1; effective local "
        "address " +
        effective_local_address;
    ConsoleLine(std::cerr) << "launcher: " << message << "\n";
    return RefuseLaunch(message, &robot_config, stop_signals);
  }
  std::string restart_error;
  int max_restarts = kDefaultMaxRestarts;
  if (!ResolveMaxRestarts(robot_config, options_, max_restarts,
                          restart_error)) {
    ConsoleLine(std::cerr) << "launcher: " << restart_error << "\n";
    return RefuseLaunch(restart_error, &robot_config, stop_signals);
  }
  if (options_.restart_window_ms <= 0 || options_.heartbeat_periods <= 0 ||
      options_.heartbeat_startup_grace_ms < 0) {
    constexpr std::string_view kMessage =
        "restart window and heartbeat periods must be positive; startup grace "
        "must be nonnegative";
    std::cerr << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, &robot_config, stop_signals);
  }
  restart_limits_ = {max_restarts,
                     std::chrono::milliseconds{options_.restart_window_ms}};

  auto node_specs = DiscoverNodes(robot_config, options_);
  // Kept in the session manifest (REQ-OPS-30).
  std::string studio_bridge_left_out;
  if (options_.start_studio_bridge && BundleWithoutStudio(options_)) {
    studio_bridge_left_out =
        "this bundle carries no Studio (its talos_bundle sets no "
        "studio_bridge and studio_webroot)";
    ConsoleLine(std::cerr) << "[launcher] " << studio_bridge_left_out
                           << "; session runs without Studio\n";
  }
  if (node_specs.empty()) {
    constexpr std::string_view kMessage = "no nodes declared in config";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, &robot_config, stop_signals);
  }
  // A member's name is its file names (<name>.log, <name>.tlog) and its
  // registry row. A subsystem keyed by the name of a member the launcher
  // adds (the hardware bridge always, the sim gateway and the Studio bridge
  // when this roster has them) is refused, naming the key, whether or not
  // the table has a `node`: with one, either member would take the other's
  // files and the launcher's own would be taken for the robot's node, or the
  // reverse; without one, its keys and devices would be judged against the
  // launcher's member, which reads no subsystem table of its own.
  if (const toml::table* subsystems =
          robot_config.toml_data["subsystems"].as_table()) {
    for (const NodeSpec& spec : node_specs) {
      const bool added = spec.studio_bridge || spec.sim_gateway ||
                         spec.name == kHardwareNodeName;
      if (!added || !subsystems->contains(spec.name)) continue;
      const std::string message =
          "[subsystems." + spec.name + "] has the name of the launcher's own " +
          (spec.studio_bridge
               ? "Studio bridge, which --start-studio-bridge adds"
               : "roster member of that name") +
          "; rename the subsystem";
      ConsoleLine(std::cerr) << "launcher: " << message << "\n";
      return RefuseLaunch(message, &robot_config, stop_signals);
    }
  }
  // A member's name is its file names (<name>.log, <name>.tlog). One that
  // breaks the node-name rule is a graph error the lint reports, but
  // --allow-graph-errors overrides the lint, and such a name can take a file
  // that is not its own: `talos` writes the launcher's talos.log, and so does
  // `Talos` on a case-insensitive file system (macOS's default APFS). This
  // refusal is unconditional.
  for (const NodeSpec& spec : node_specs) {
    const auto problem = naming::CheckNodeName(spec.name);
    if (!problem) continue;
    const std::string message =
        "roster member '" + spec.name + "': " + *problem +
        "; refused even with --allow-graph-errors, since the name is its "
        "output and event log file names (the launcher's own is " +
        std::string{kLauncherOutputFile} + ")";
    ConsoleLine(std::cerr) << "launcher: " << message << "\n";
    return RefuseLaunch(message, &robot_config, stop_signals);
  }
  // Checked again right before retention lists the log root: another
  // launch may have taken the lock meanwhile.
  if (lock_needs_room && !take_lock()) {
    ConsoleLine(std::cerr) << "launcher: " << lock_error << "\n";
    return RefuseLaunch(lock_error, &robot_config, stop_signals);
  }
  const Pruning pruning = session_lock      ? Pruning::kLocked
                          : lock_needs_room ? Pruning::kUnlocked
                                            : Pruning::kNone;
  std::string retention_record;
  const uint64_t session_log_budget = ApplyRetention(
      robot_config, node_specs.size(), pruning, retention_record);
  if (lock_needs_room && (!take_lock() || !session_lock)) {
    ConsoleLine(std::cerr) << "launcher: " << lock_error << "\n";
    ReportUnwrittenRetention(retention_record);
    return RefuseLaunch(lock_error, &robot_config, stop_signals);
  }
  if (!CreateSessionDirectory(robot_config, node_specs.size(),
                              pruning != Pruning::kNone, retention_record)) {
    return RefuseLaunch(
        "cannot create or lock session directory " + options_.output_dir,
        &robot_config, stop_signals);
  }
  launcher_output_->Record(options_.output_dir + "/" +
                           std::string{kLauncherOutputFile});
  if (!options_.replay_inputs.empty()) {
    return RunOnRecordedInputs(node_specs);
  }
  // Before any probe, so an unusable registry refuses the launch at once
  // rather than after the roster is described.
  if (starts_roster) {
    namespace_names.RegistryPrepared();
    try {
      introspect::PrepareRegistry();
    } catch (const std::exception& e) {
      ConsoleLine(std::cerr) << "launcher: " << e.what() << "\n";
      return RefuseLaunch(e.what(), &robot_config, stop_signals);
    }
  }

  // Phase one: describe and lint before anything starts.
  std::vector<NodeDescription> described;
  std::vector<naming::Diagnostic> diagnostics;
  try {
    diagnostics = DescribeGraph(
        node_specs, options_, described, TargetSourcesOf(robot_config),
        TargetModeSourcesOf(robot_config), robot_config.require_target_coverage,
        TargetLanesOf(robot_config), starts_roster ? process::StopFd() : -1);
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr) << "launcher: " << e.what() << "\n";
    return RefuseLaunch(e.what(), &robot_config, stop_signals);
  }
  // A stop kills the probes it finds running (ProbeDescribe), so their
  // descriptions are not the roster's: nothing is linted or recorded.
  if (stopped_before_start()) return 0;
  for (auto& finding : LintParameterUnits(robot_config)) {
    diagnostics.push_back(std::move(finding));
  }
  for (auto& finding :
       LintParameterKeys(robot_config, described, options_.config_path)) {
    diagnostics.push_back(std::move(finding));
  }
  for (auto& finding : LintRemapEntries(robot_config, described)) {
    diagnostics.push_back(std::move(finding));
  }
  for (auto& finding : LintPythonActuatorPeriods(robot_config, described)) {
    diagnostics.push_back(std::move(finding));
  }
  for (auto& finding : LintTelemetryConfig(robot_config, described)) {
    diagnostics.push_back(std::move(finding));
  }
  for (auto& finding : naming::CheckHardwareConfig(robot_config.hardware)) {
    diagnostics.push_back(std::move(finding));
  }
  if (effective_local_address.empty() && !options_.simulation &&
      effective_remote != "127.0.0.1") {
    diagnostics.push_back(
        {naming::Severity::WARNING, std::string{kHardwareNodeName},
         "[robot] local_address is unset; hardware_node binds 0.0.0.0 and may "
         "pick another interface on route changes (set [robot] local_address "
         "or --local-address)"});
  }
  const std::size_t declared_topics = CountDeclaredTopics(described);

  const std::string graph_path = options_.output_dir + "/graph.json";
  std::string graph_error;
  if (!WriteFileAtomically(
          graph_path,
          GraphToJson(options_.session_id, options_.config_path, described,
                      diagnostics, options_.bundle_config_sha256,
                      CanBusNamesOf(robot_config)),
          options_.sync_file, graph_error)) {
    const std::string message = "cannot write " + graph_path + " (" +
                                graph_error + "); nothing was started";
    ConsoleLine(std::cerr) << "launcher: " << message << "\n";
    return RefuseLaunch(message, &robot_config, stop_signals);
  }
  PrintDeclaredGraph(described, diagnostics, declared_topics, graph_path);
  // Its warning is in the graph above; an observer's absence stops nothing.
  if (auto reason = DropUnansweredStudioBridge(node_specs, described)) {
    studio_bridge_left_out = std::move(*reason);
  }

  // Checked after dropping an unanswered Studio bridge so an absent observer
  // never causes an off-by-one capacity refusal.
  if (starts_roster) {
    try {
      // Every remaining member registers a row, including the sim gateway and
      // Studio's bridge when present.
      const std::string full = RegistryCapacityError(
          introspect::RegistryReader{}, node_specs.size());
      if (!full.empty()) {
        ConsoleLine(std::cerr) << "launcher: " << full << "\n";
        return RefuseLaunch(full, &robot_config, stop_signals);
      }
    } catch (const std::exception& e) {
      ConsoleLine(std::cerr) << "launcher: " << e.what() << "\n";
      return RefuseLaunch(e.what(), &robot_config, stop_signals);
    }
  }

  if (naming::HasError(diagnostics) && !options_.allow_graph_errors) {
    ConsoleLine(std::cerr)
        << "launcher: the declared graph has errors; refusing to "
           "start. Fix the errors above, or, in simulation, pass "
           "--allow-graph-errors with --sim to launch anyway.\n";
    std::string details;
    int error_count = 0;
    for (const auto& diagnostic : diagnostics) {
      if (diagnostic.severity != naming::Severity::ERROR) continue;
      if (error_count < 5) {
        if (!details.empty()) details += "; ";
        details += diagnostic.ToString();
      }
      ++error_count;
    }
    if (details.empty()) {
      details = "the declared graph has errors";
    } else if (error_count > 5) {
      details += " (+" + std::to_string(error_count - 5) + " more)";
    }
    return RefuseLaunch(details, &robot_config, stop_signals);
  }
  if (options_.describe_only) {
    ConsoleLine(std::cout) << "[launcher] describe-only: nothing was started\n";
    return 0;
  }
  if (stopped_before_start()) return 0;

  // Phase two. The session's topics exist before any node does, and until
  // the session ends.
  std::vector<RTMSQueue> segments;
  try {
    segments = CreateSessionSegments(described);
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr) << "launcher: " << e.what() << "\n";
    return RefuseLaunch(e.what(), &robot_config, stop_signals);
  }
  ConsoleLine(std::cout) << "[launcher] Created " << segments.size()
                         << " session-owned topic segments\n";
  // Declared after `segments` so the observer reader detaches before the
  // session unlinks `/hw/status`.
  std::unique_ptr<BridgeStatusObserver> status_observer =
      BridgeStatusObserver::Open(described);
  if (options_.session_segments_created) options_.session_segments_created();

  SessionManifest manifest;
  manifest.session_id = options_.session_id;
  manifest.config_path = options_.config_path;
  manifest.config_sha256 = options_.bundle_config_sha256;
  manifest.git_revision = options_.bundle_git_revision;
  manifest.git_dirty = options_.bundle_git_dirty;
  manifest.talos_git_revision = options_.bundle_talos_git_revision;
  manifest.talos_git_dirty = options_.bundle_talos_git_dirty;
  manifest.output_dir = options_.output_dir;
  // Recorded since the session directory's creation (above).
  manifest.launcher_log =
      options_.output_dir + "/" + std::string{kLauncherOutputFile};
  manifest.simulation = options_.simulation;
  // What session_report judges the /hw/state cadence and gaps against.
  manifest.period_us = robot_config.hardware.period_us;
  manifest.command_timeout_us = robot_config.hardware.command_timeout_us;
  // Studio draws the field's outline from it (REQ-DEV-51).
  if (robot_config.field) {
    manifest.field =
        SessionManifest::Field{.length_m = robot_config.field->length_m,
                               .width_m = robot_config.field->width_m};
  }
  manifest.declared_topics = declared_topics;
  manifest.studio_bridge_left_out = studio_bridge_left_out;
  manifest.start_wall_ns = WallClockNanos();
  session_manifest_ = manifest;
  PersistManifest({});

  // Every member's stdout and stderr, drained into its <name>.log.
  try {
    output_.emplace(&*launcher_output_);
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr) << "launcher: " << e.what()
                           << "; nothing was started\n";
    return 1;
  }

  std::vector<NodeProcessInfo> procs;
  procs.reserve(node_specs.size());
  std::optional<StudioBridge> studio;
  std::optional<std::size_t> sim_gateway_index;
  for (std::size_t i = 0; i < node_specs.size(); ++i) {
    const auto& spec = node_specs[i];
    NodeProcessInfo& proc = procs.emplace_back();
    proc.name = spec.name;
    proc.target = spec.target;
    proc.critical = !spec.studio_bridge && spec.critical;
    proc.studio_bridge = spec.studio_bridge;
    proc.binary_path = spec.binary_path;
    proc.binary_sha256 = FileSha256(spec.binary_path);
    // The launcher's gateway is started without --log, so it writes no
    // event log.
    if (!spec.sim_gateway) {
      proc.log_path = NodeLogPath(options_.output_dir, spec.name, 0);
    } else if (!HasSimulatorScheduleStartArg(options_.sim_gateway_args)) {
      sim_gateway_index = i;
    }
    proc.described = described[i].answered;
    if (spec.studio_bridge) {
      studio.emplace(i, spec, proc, robot_config, options_, restart_limits_,
                     described, graph_path, *output_);
    }
    if (!proc.log_path.empty()) proc.log_paths.push_back(proc.log_path);
  }
  const LogSplit log_split =
      LogBudgets(procs, described, robot_config, session_log_budget);
  ConsoleLine(std::cout) << "[launcher] Event-log window "
                         << (log_split.window.count() > 0
                                 ? std::to_string(log_split.window.count()) +
                                       " us"
                                 : std::string{"none (segments end on bytes)"})
                         << "\n";
  // Synced before any node starts; from here on every version is synced,
  // off this thread (PersistManifest).
  PersistManifest(procs, /*durable=*/true);
  manifest_writer_->Start();
  struct StopManifestWriter {
    explicit StopManifestWriter(std::unique_ptr<ManifestWriter>& writer_ref)
        : writer{writer_ref} {}
    ~StopManifestWriter() {
      if (writer) writer->Stop();
    }
    StopManifestWriter(const StopManifestWriter&) = delete;
    StopManifestWriter& operator=(const StopManifestWriter&) = delete;
    std::unique_ptr<ManifestWriter>& writer;
  } stop_manifest_writer{manifest_writer_};

  // Hold a macOS IOKit PreventSystemSleep assertion for the running session's
  // lifetime (no-op on Linux) as defense-in-depth independent of `pmset sleep
  // 0` against idle or DarkWake maintenance sleep (TODO.md DEPLOY-1).
  std::string sleep_guard_error;
  const SleepGuard sleep_guard = SleepGuard::Acquire(
      "talOS session " + std::to_string(options_.session_id),
      &sleep_guard_error);
  if (!sleep_guard_error.empty()) {
    ConsoleLine(std::cerr)
        << "[launcher] warning: could not acquire macOS PreventSystemSleep "
           "assertion ("
        << sleep_guard_error << "); continuing without sleep guard\n";
  }

  // The deadline starts with the session, so a bridge that never comes up
  // cannot push the session's end out.
  const auto deadline = [&] {
    if (options_.duration_s <= 0) return SupervisionTime::max();
    const auto start = options_.supervision_clock();
    const auto offset = std::chrono::duration_cast<SupervisionTime::duration>(
        std::chrono::seconds{static_cast<int64_t>(options_.duration_s)});
    if (start > SupervisionTime::max() - offset) return SupervisionTime::max();
    return start + offset;
  }();

  const uint16_t remote_port = EffectiveRemotePort(robot_config, options_);
  const uint16_t local_port = EffectiveLocalPort(robot_config, options_);
  ConsoleLine(std::cout) << "[launcher] Starting session "
                         << options_.session_id << " with " << procs.size()
                         << " nodes...\n";
  if (effective_local_address.empty()) {
    ConsoleLine(std::cout) << "[launcher] Controller " << effective_remote
                           << ":" << remote_port << " (local port "
                           << local_port << ")\n";
  } else {
    ConsoleLine(std::cout) << "[launcher] Controller " << effective_remote
                           << ":" << remote_port << " (local "
                           << effective_local_address << ":" << local_port
                           << ")\n";
  }

  // From the segments on, a stop ends the session through supervision and
  // the final manifest, as any stop does: a member it finds not yet started
  // is never started, and has no run.
  std::vector<NodeLaunch> launches(procs.size());
  // Supervision's file work (TrimRunLogs, a capped log's line, the schedule
  // start file, the lock refresh) runs on this thread, never on its own.
  // Started before any member: a host that refuses a thread (EAGAIN) then
  // refuses the launch with nothing running, rather than ending RunSession
  // by an exception with every member up, which no two-phase stop would end.
  session_files_ = std::make_unique<SessionFileWorker>(
      procs.size(), options_.session_file_job,
      [] { SupervisionWakeup::Wake(); });
  bool file_thread_refused = false;
  try {
    options_.start_session_file_thread(*session_files_);
  } catch (const std::system_error& e) {
    file_thread_refused = true;
    ConsoleLine(std::cerr) << "[launcher] cannot start the session file "
                              "thread ("
                           << e.what() << "); nothing was started\n";
  }
  const auto stop_skips_start = [&] {
    if (!process::stop_requested.load()) return false;
    manifest.stopped_before_start = true;
    session_manifest_.stopped_before_start = true;
    return true;
  };
  for (std::size_t i = 0; i < procs.size() && !file_thread_refused; ++i) {
    if (studio && i == studio->index()) continue;
    if (stop_skips_start()) break;
    auto& proc = procs[i];
    PrepareLaunch(node_specs[i], described[i], proc, robot_config,
                  log_split.shares[i], log_split.window, launches[i]);

    std::string spawn_error;
    launches[i].spawned_monotonic_ns = introspect::monotonic_now_ns();
    const pid_t pid = SpawnNode(proc, launches[i], spawn_error);
    if (pid < 0) {
      SpawnFailed(proc, launches[i], options_.supervision_clock(), spawn_error);
      continue;
    }
    proc.pid = pid;
    proc.BeginRun(pid);
    PersistManifest(procs);
    ConsoleLine(std::cout) << "[launcher] Started " << proc.name << " (pid "
                           << pid << ", target " << proc.target << ")\n";
    if (options_.member_spawned) options_.member_spawned(proc.name);
  }
  if (studio && !file_thread_refused && !stop_skips_start())
    studio->Start(procs[studio->index()], options_.supervision_clock);
  PersistManifest(procs);

  // Nothing runs when the file thread was refused: nothing to supervise.
  if (!file_thread_refused) {
    Supervise(manifest, procs, launches, studio, sim_gateway_index,
              status_observer.get(), deadline);
  }
  // Supervision returns once every run is reaped, after the two-phase stop
  // (bridge, then the rest): nothing below delays an actuator's stop.
  manifest.end_wall_ns = WallClockNanos();
  session_manifest_.end_wall_ns = manifest.end_wall_ns;
  // Supervision's beats end with it; the session's end beats on until its
  // final manifest is durable.
  SessionEndWatchdog watchdog{options_.supervision_clock};
  watchdog.Beat();
  // The file jobs supervision posted finish before the capped logs are
  // looked at, for kSessionFileDrain at most: a disk that stopped answering
  // leaves a job in its call, and the thread with it, rather than holding
  // the end. Its results are dropped then.
  if (!session_files_->Stop([&watchdog] { watchdog.Beat(); })) {
    ConsoleLine(std::cerr)
        << "[launcher] warning: " << session_files_->left()
        << " session file job(s) (a restart's log trim, a capped log's "
           "line, the schedule start file or the lock refresh) did not "
           "finish within "
        << kSessionFileDrain.count()
        << " ms of the session's end; not waiting for them\n";
  }
  // The drain may have taken its whole bound since the last beat.
  watchdog.BeatNow();
  ApplySessionFiles(manifest, procs);
  // A trim left in its call may still delete the member's earlier runs'
  // files, and make their markers after MarkCappedLogs looked: the member is
  // capped, and the summary reads only its last run.
  std::vector<bool> trim_left(procs.size(), false);
  if (const auto in_call = session_files_->left_in_call();
      in_call && in_call->kind == SessionFileJob::kRestartTrim &&
      in_call->member < procs.size()) {
    NodeProcessInfo& proc = procs[in_call->member];
    trim_left[in_call->member] = true;
    proc.log_capped = true;
    ConsoleLine(std::cerr)
        << "[launcher] " << proc.name
        << ": a restart's log trim was still running when the session ended; "
           "its log is recorded as capped and its earlier runs' records are "
           "not counted\n";
  }
  session_files_.reset();
  // The end is durable before the log summary, which reads every run's log
  // and can take long: a power loss during it keeps a manifest that records
  // the end, every capped log, and record_count 0 (the summary's totals are
  // the final version, below).
  MarkCappedLogs(procs);
  PersistManifest(procs, /*durable=*/true);
  watchdog.Beat();
  // Every run has been reaped and its group killed, so the pipes end.
  output_->Stop();
  watchdog.Beat();
  for (const auto& proc : procs) {
    const std::string path = NodeOutputPath(options_.output_dir, proc.name);
    if (const uint64_t dropped = output_->Dropped(path); dropped != 0)
      ConsoleLine(std::cerr)
          << "[launcher] " << proc.name << ": " << dropped
          << " bytes of output dropped (marked in " << path << ")\n";
  }

  // Whose last exit leaves the status alone: a run the stop's own signal
  // ended (its manifest run's stopped_by_session, so the two never
  // disagree), the Studio bridge however it ended (an observer, REQ-OPS-30:
  // killed while still settling, crashed, left, or stopped), which the
  // manifest records all the same, and a member the stop left unstarted (no
  // run).
  std::vector<bool> exit_not_counted;
  exit_not_counted.reserve(procs.size());
  for (std::size_t i = 0; i < procs.size(); ++i) {
    const auto& runs = procs[i].runs;
    exit_not_counted.push_back(runs.empty() || runs.back().stopped_by_session ||
                               (studio && i == studio->index()));
  }
  int exit_status = SummarizeLogs(procs, exit_not_counted, trim_left, watchdog);
  if (endpoints_refused_ || file_thread_refused) exit_status = 1;
  manifest.nodes = std::move(procs);
  // Retention without the session lock removes a session only from here on.
  manifest.final_version = true;

  session_manifest_ = manifest;
  watchdog.Beat();
  PersistManifest(manifest.nodes, /*durable=*/true);
  watchdog.Beat();
  PrintManifest(manifest);
  return exit_status;
}

void Launcher::PrepareLaunch(const NodeSpec& spec,
                             const NodeDescription& described,
                             const NodeProcessInfo& proc,
                             const config::RobotConfig& robot_config,
                             uint64_t log_budget,
                             std::chrono::microseconds log_window,
                             NodeLaunch& launch) const {
  launch.restart = RestartSchedule{spec.critical};
  launch.compare_endpoints = described.answered;
  launch.declared = described.declared.sources;
  launch.holds_stop = described.answered && described.declared.holds_stop;
  auto period_us =
      robot_config.toml_data["subsystems"][proc.name]["period_us"]
          .value_or<int64_t>(
              robot_config.toml_data["robot"]["period_us"].value_or<int64_t>(
                  5000));
  launch.limits = {
      HeartbeatTimeout(period_us, options_.heartbeat_periods),
      std::chrono::milliseconds{options_.heartbeat_startup_grace_ms},
      options_.construction_timeout};
  auto& args = launch.args;
  args.push_back(spec.binary_path);
  if (spec.sim_gateway) {
    // The gateway stamps the config's config_id; unconfigured it stamps
    // 0, which every mechanism rejects.
    args.insert(args.end(), {"--config", options_.config_path, "--session-id",
                             std::to_string(options_.session_id)});
    if (!HasSimulatorScheduleStartArg(options_.sim_gateway_args)) {
      args.insert(args.end(), {"--schedule-start-file",
                               options_.output_dir + "/" +
                                   std::string{kSimScheduleStartFile}});
    }
    if (!options_.output_dir.empty() &&
        !HasSimulatorSimSceneOutArg(options_.sim_gateway_args)) {
      args.insert(args.end(),
                  {"--sim-scene-out",
                   options_.output_dir + "/" + std::string{kSimSceneFile}});
    }
  } else {
    args.insert(args.end(),
                {"--session-id", std::to_string(options_.session_id), "--log"});
    launch.log_arg = args.size();
    launch.log_budget = log_budget;
    args.insert(args.end(),
                {proc.log_path, "--log-max-bytes", std::to_string(log_budget)});
    // The same window for every run, a restart's included (Restart rewrites
    // only the path and the cap); absent, the log ends segments on bytes.
    if (log_window.count() > 0) {
      args.insert(args.end(),
                  {"--log-window-us", std::to_string(log_window.count())});
    }
    args.insert(args.end(), {"--config", options_.config_path});
    if (options_.simulation) args.push_back("--sim");
    // Started with the graph it was described with (DescribeGraph).
    if (described.answered && described.declared.reads_graph) {
      args.insert(args.end(), {"--graph", DeclaredGraphPath(options_)});
    }
    // REQ-SAFE-42: when the probe declared a hardware_request endpoint without
    // untargeted_outputs, pass --targeted-outputs so neither the first run nor
    // any restart (which reuses launch.args) can hide AllowUntargetedOutputs
    // behind !Node::describing(). Only real talos::Run / talos.run actuator
    // nodes declare kSourceFlagHardwareRequest; hardware_node, sim_gateway,
    // studio_bridge and non-actuator nodes never do.
    if (described.answered && !options_.allow_graph_errors) {
      const bool targeted_actuator = std::any_of(
          described.declared.sources.begin(), described.declared.sources.end(),
          [](const naming::SourceShape& source) {
            return naming::IsSender(source.kind) &&
                   (source.flags & naming::kSourceFlagHardwareRequest) != 0 &&
                   (source.flags & naming::kSourceFlagUntargetedOutputs) == 0;
          });
      if (targeted_actuator) args.push_back("--targeted-outputs");
    }
  }
  // The hardware bridge's controller addresses are among them
  // (ControllerArgs), as they were in its probe.
  args.insert(args.end(), spec.extra_args.begin(), spec.extra_args.end());
  // No --duration-s: the session's deadline is the launcher's alone
  // (Supervise), so nothing but its stop ends a member that runs well. A
  // member's own duration would count from its own start on its own clock
  // (on macOS one that counts host sleep), and could run out first: a bridge
  // that heard no State then exits 1, a crash. A member whose launcher dies
  // is killed by its guardian (spawn.h).
}

void Launcher::PersistManifest(const std::vector<NodeProcessInfo>& procs,
                               bool durable) {
  session_manifest_.nodes = procs;
  if (!manifest_writer_) {
    manifest_writer_ = std::make_unique<ManifestWriter>(
        options_.output_dir + "/manifest.json", options_.sync_file);
  }
  std::string json = session_manifest_.ToJson();
  if (manifest_writer_->running() && !durable) {
    manifest_writer_->Post(std::move(json));
    return;
  }
  // A durable version is the last word on every version posted before it.
  manifest_writer_->Stop();
  manifest_writer_->Write(json, durable);
}

int Launcher::RunOnRecordedInputs(const std::vector<NodeSpec>& specs) {
  std::error_code ec;
  if (!std::filesystem::is_directory(options_.replay_inputs, ec)) {
    ConsoleLine(std::cerr) << "launcher: --replay-inputs "
                           << options_.replay_inputs
                           << " is not a session directory\n";
    return 1;
  }
  // The new log must not land among the logs being read.
  std::error_code canon_ec;
  const auto replay_canon =
      std::filesystem::canonical(options_.replay_inputs, canon_ec);
  if (canon_ec) {
    ConsoleLine(std::cerr) << "launcher: cannot resolve --replay-inputs "
                           << options_.replay_inputs << ": "
                           << canon_ec.message() << "\n";
    return 1;
  }
  const auto output_canon =
      std::filesystem::weakly_canonical(options_.output_dir, canon_ec);
  if (canon_ec) {
    ConsoleLine(std::cerr) << "launcher: cannot resolve --output-dir "
                           << options_.output_dir << ": " << canon_ec.message()
                           << "\n";
    return 1;
  }
  const auto relative = output_canon.lexically_relative(replay_canon);
  if (!relative.empty() && *relative.begin() != "..") {
    ConsoleLine(std::cerr)
        << "launcher: --output-dir must not be the replayed session's "
           "directory\n";
    return 1;
  }
  const auto spec =
      std::find_if(specs.begin(), specs.end(),
                   [&](const NodeSpec& s) { return s.name == options_.only; });
  if (spec == specs.end()) {
    ConsoleLine(std::cerr) << "launcher: --only " << options_.only
                           << " names no roster member of "
                           << options_.config_path << "\n";
    return 1;
  }
  if (spec->name == kHardwareNodeName || spec->sim_gateway ||
      spec->studio_bridge) {
    ConsoleLine(std::cerr) << "launcher: " << spec->name
                           << " is not a talos node and has no input replay\n";
    return 1;
  }

  // A replay of another hardware protocol's session would hand the node's
  // devices layer States in another layout, decoded with this build's (one
  // that kept every length decodes, wrongly), and could not match the
  // recording it is compared with. The version is the one the session's
  // bridge recorded, else its manifest's. A session that records none is
  // replayed: its States that this build's codec rejects are no State to
  // the node (hardware_record.h, "Which logs a build can read").
  const RecordedProtocol recorded =
      RecordedProtocolVersion({options_.replay_inputs});
  if (const std::string line = recorded.Disagreement(); !line.empty()) {
    ConsoleLine(std::cerr) << "launcher: --replay-inputs "
                           << options_.replay_inputs << ": " << line << "\n";
  }
  if (recorded.refused()) {
    ConsoleLine(std::cerr) << "launcher: --replay-inputs "
                           << options_.replay_inputs << " was "
                           << recorded.Refusal() << ": not replayed\n";
    return 1;
  }

  const std::string log_path = NodeLogPath(options_.output_dir, spec->name, 0);
  // The node runs as it ran in the session: --sim changes what it accepts
  // (the devices layer treats the config as commissioned, which is part of
  // the config id every recorded State carries). The session's manifest
  // says; without one, this launch's --sim does.
  const bool simulation =
      SessionSimulation(options_.replay_inputs).value_or(options_.simulation);
  ConsoleLine(std::cout) << "[launcher] Replaying session "
                         << options_.replay_inputs << " into " << spec->name
                         << " (" << spec->target << ")"
                         << (simulation ? " under --sim" : "") << "; log "
                         << log_path << "\n";
  std::vector<std::string> args{spec->binary_path,
                                "--replay-inputs",
                                options_.replay_inputs,
                                "--session-id",
                                std::to_string(options_.session_id),
                                "--log",
                                log_path,
                                "--config",
                                options_.config_path};
  if (simulation) args.push_back("--sim");
  if (options_.allow_capped_replay) args.push_back("--allow-capped-replay");
  std::string error;
  const pid_t pid = SpawnProcess(std::move(args), error);
  if (pid < 0) {
    ConsoleLine(std::cerr) << "[launcher] cannot spawn " << spec->name << " ("
                           << error << ")\n";
    return 1;
  }
  int status = 0;
  while (::waitpid(pid, &status, 0) < 0) {
    if (errno != EINTR) return 1;
  }
  FinishProcessGroup(pid);
  const bool clean = WIFEXITED(status) && WEXITSTATUS(status) == 0;
  ConsoleLine(std::cout) << "[launcher] " << spec->name << " finished ("
                         << ExitReason(status) << ")\n";
  return clean ? 0 : (WIFEXITED(status) ? WEXITSTATUS(status) : 1);
}

std::string Launcher::StallReport(const NodeLaunch& launch, bool constructing,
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

void Launcher::StopSignals::Install() {
  if (installed_) return;
  for (std::size_t i = 0; i < kSignals.size(); ++i)
    ::sigaction(kSignals[i], nullptr, &saved_[i]);
  installed_ = true;
  InstallSignals();
}

Launcher::StopSignals::~StopSignals() {
  if (!installed_) return;
  for (std::size_t i = 0; i < kSignals.size(); ++i)
    ::sigaction(kSignals[i], &saved_[i], nullptr);
}

void Launcher::InstallSignals() {
  // The stop pipe exists before a stop can arrive, and a stop an earlier
  // session of this process took is cleared, its byte read out.
  process::StopFd();
  process::stop_requested.store(false);
  process::ConsumeStopWake();
  struct sigaction stop {};
  // The flag and the stop pipe first (process::RequestStop): the wake
  // written next makes the sleeping supervision loop run a pass, which reads
  // the flag (SupervisionWakeup); a probe waits on the pipe (ProbeDescribe).
  stop.sa_handler = [](int received) {
    process::RequestStop(received);
    SupervisionWakeup::Wake();
  };
  sigemptyset(&stop.sa_mask);
  stop.sa_flags = SA_RESTART;
  ::sigaction(SIGINT, &stop, nullptr);
  ::sigaction(SIGTERM, &stop, nullptr);
  // A hangup is a stop too, unless the launcher started with it ignored
  // (`nohup`): Run changes no disposition but SIGPIPE's before this.
  struct sigaction hangup {};
  if (::sigaction(SIGHUP, nullptr, &hangup) == 0 &&
      hangup.sa_handler != SIG_IGN)
    ::sigaction(SIGHUP, &stop, nullptr);
}

pid_t Launcher::SpawnNode(const NodeProcessInfo& proc, const NodeLaunch& launch,
                          std::string& error) {
  const auto injected = options_.spawn_failures.find(proc.name);
  if (injected != options_.spawn_failures.end() && injected->second > 0) {
    --injected->second;
    error = std::string{"fork: "} + std::strerror(EAGAIN);
    return -1;
  }
  // Run starts the drain before the first spawn; without one there is
  // nowhere to send the member's output.
  if (!output_) {
    error = "no output drain";
    return -1;
  }
  return SpawnDrained(launch.args, error, *output_,
                      NodeOutputPath(options_.output_dir, proc.name), proc.name,
                      /*echo=*/true, launch.holds_stop);
}

std::chrono::milliseconds Launcher::ScheduleRestart(NodeProcessInfo& proc,
                                                    NodeLaunch& launch,
                                                    SupervisionTime now) {
  const auto delay = launch.restart.Schedule(now, restart_limits_);
  ShowRestart(proc, launch.restart);
  return delay;
}

void Launcher::NodeLaunch::NewRun(SupervisionTime spawned) {
  liveness.Begin(spawned);
  kill_reason = {};
  heartbeat_killed = false;
  endpoints_checked = false;
  realtime_seen.reset();
  loop_started = false;
  protocol_checked = false;
  run_recorder_failed = false;
}

void Launcher::SpawnFailed(NodeProcessInfo& proc, NodeLaunch& launch,
                           SupervisionTime now, const std::string& error) {
  proc.failed = true;
  proc.pid = -1;
  proc.exited = true;
  proc.exit_code = -1;
  proc.exit_signal = 0;
  proc.RecordSpawnFailure();
  ConsoleLine line{std::cerr};
  line << "[launcher] cannot spawn " << proc.name << " (" << error << "); ";
  // Never `stopping` here: Supervise cancels a pending restart once the
  // session stops.
  if (!ShouldRestartNode(/*clean_exit=*/false, launch.restart.critical(),
                         restart_limits_.max_restarts, /*stopping=*/false)) {
    line << "restarts are disabled\n";
    return;
  }
  const auto delay = ScheduleRestart(proc, launch, now);
  line << (proc.quarantined ? "quarantined; retry" : "retry") << " in "
       << delay.count() << " ms\n";
}

bool TrimRunLogs(const std::vector<std::string>& run_logs, uint64_t share,
                 uint64_t cap) {
  struct File {
    std::string path;
    std::string run;  // The run's log path, for its cap marker.
    uint64_t bytes;
  };
  std::vector<File> files;
  uint64_t used = 0;
  for (const auto& run : run_logs) {
    for (auto& file : event::log::LogSegmentFiles(run)) {
      std::error_code error;
      const auto bytes = std::filesystem::file_size(file, error);
      if (error) continue;
      used += bytes;
      files.push_back({std::move(file), run, bytes});
    }
  }
  const uint64_t room = share > cap ? share - cap : 0;
  bool capped = false;
  const std::string* marked_run = nullptr;
  // The last file is the newest of the run that just ended: kept.
  for (std::size_t i = 0; i + 1 < files.size() && used > room; ++i) {
    if (marked_run == nullptr || *marked_run != files[i].run) {
      // Before the deletion, so a crash after it leaves the run marked. A
      // marker the disk has no room for (ENOSPC, EDQUOT) does not keep the
      // file: the run is reported capped (`log_capped`) all the same.
      const std::ofstream marker{event::log::CappedMarkerPath(files[i].run)};
      marked_run = &files[i].run;
    }
    std::error_code error;
    if (!std::filesystem::remove(files[i].path, error) || error) continue;
    used -= files[i].bytes;
    capped = true;
  }
  return capped;
}

void Launcher::PostSessionFile(SessionFileJob kind, std::size_t member,
                               SessionFileWorker::Job job) {
  if (session_files_) session_files_->Post(kind, member, std::move(job));
}

bool Launcher::ApplySessionFiles(SessionManifest& manifest,
                                 std::vector<NodeProcessInfo>& procs) {
  if (!session_files_) return false;
  bool changed = false;
  for (const SessionFileResult& result : session_files_->Take()) {
    if (!result.notice.empty()) ConsoleLine(std::cout) << result.notice;
    if (!result.warning.empty()) ConsoleLine(std::cerr) << result.warning;
    if (result.log_capped && result.member < procs.size() &&
        !procs[result.member].log_capped) {
      procs[result.member].log_capped = true;
      changed = true;
    }
    if (result.session_lock_lost) {
      manifest.session_lock_lost = true;
      session_manifest_.session_lock_lost = true;
      changed = true;
    }
    if (result.directory_lock_retaken) {
      manifest.directory_lock_retaken = true;
      session_manifest_.directory_lock_retaken = true;
      changed = true;
    }
    if (result.directory_lock_lost) {
      manifest.directory_lock_lost = true;
      session_manifest_.directory_lock_lost = true;
      changed = true;
    }
  }
  return changed;
}

void Launcher::Restart(std::size_t member, NodeProcessInfo& proc,
                       NodeLaunch& launch, SupervisionTime now,
                       BridgeStatusObserver* status_observer) {
  if (launch.restart.quarantined())
    ConsoleLine(std::cout) << "[launcher] " << proc.name
                           << " retrying after quarantine\n";
  // The attempt counts against the rolling budget whether or not it spawns.
  launch.restart.Started(now);
  ShowRestart(proc, launch.restart);
  // Only a previously spawned run increments the restart number.
  const bool had_spawned =
      proc.pid > 0 || proc.restart_count > 0 ||
      std::any_of(proc.runs.begin(), proc.runs.end(),
                  [](const NodeRun& run) { return run.pid > 0; });
  const int restart = had_spawned ? proc.restart_count + 1 : 0;
  if (launch.log_arg != 0) {
    launch.args[launch.log_arg] =
        NodeLogPath(options_.output_dir, proc.name, restart);
    // A first run, whose first spawn failed, keeps PrepareLaunch's cap, the
    // whole share. A restart's earlier runs' room is made on the session file
    // thread; a later restart's trim, of every earlier run, replaces one not
    // yet begun.
    if (restart > 0) {
      const uint64_t cap = RestartLogCap(launch.log_budget);
      launch.args[launch.log_arg + 2] = std::to_string(cap);
      PostSessionFile(SessionFileJob::kRestartTrim, member,
                      [runs = proc.log_paths, share = launch.log_budget, cap] {
                        SessionFileResult result;
                        result.log_capped = TrimRunLogs(runs, share, cap);
                        return result;
                      });
    }
  }
  if (proc.name == kHardwareNodeName && status_observer != nullptr) {
    // Discard any unread status written by the prior bridge run before the new
    // run starts so the next read observes only the new run's status.
    status_observer->Drain();
  }
  std::string error;
  launch.spawned_monotonic_ns = introspect::monotonic_now_ns();
  const pid_t pid = SpawnNode(proc, launch, error);
  if (pid < 0) {
    SpawnFailed(proc, launch, now, error);
    return;
  }
  if (launch.log_arg != 0 && restart > 0)
    proc.log_paths.push_back(launch.args[launch.log_arg]);
  proc.restart_count = restart;
  proc.pid = pid;
  proc.exited = false;
  proc.exit_code = -1;
  proc.exit_signal = 0;
  proc.BeginRun(pid);
  launch.NewRun(options_.supervision_clock());
  // In the first start's form, so every run's pid is in the launcher's
  // output, not only in the manifest. A first run whose first spawn failed
  // starts here too, as a start.
  ConsoleLine line{std::cout};
  line << "[launcher] " << (restart > 0 ? "Restarted " : "Started ")
       << proc.name << " (pid " << pid << ", target " << proc.target;
  if (restart > 0) line << ", restart " << restart;
  line << ")\n";
}

void Launcher::CheckBridgeProtocol(
    const NodeProcessInfo& proc, NodeLaunch& launch,
    BridgeStatusObserver* status_observer) const {
  if (status_observer == nullptr || proc.name != kHardwareNodeName ||
      launch.protocol_checked) {
    return;
  }
  const BridgeStatusObserver::Sample sample = status_observer->ReadLatest();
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

bool Launcher::NoteRealtime(NodeProcessInfo& proc, NodeLaunch& launch,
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

bool Launcher::NoteRecording(std::size_t member, NodeProcessInfo& proc,
                             NodeLaunch& launch, uint32_t flags) {
  const std::string& log =
      proc.log_paths.empty() ? proc.log_path : proc.log_paths.back();
  // Once per run's log: each run that dropped records is named.
  const bool gap =
      (flags & introspect::kFlagLogGap) != 0 && proc.RecordLogGap(log);
  if (gap) PrintLogGap(proc.name, log);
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

bool Launcher::CheckEndpoints(NodeProcessInfo& proc, NodeLaunch& launch,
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

bool Launcher::RosterContinues(const std::vector<NodeProcessInfo>& procs,
                               const std::vector<NodeLaunch>& launches,
                               const std::optional<StudioBridge>& studio,
                               std::size_t self) {
  for (std::size_t j = 0; j < procs.size(); ++j) {
    if (j == self || (studio && j == studio->index())) continue;
    if (procs[j].pid > 0 && !procs[j].exited) return true;
    if (launches[j].restart.last_exit_clean()) continue;
    if (launches[j].restart.pending()) return true;
  }
  return false;
}

bool Launcher::WatchRun(std::size_t member, NodeProcessInfo& proc,
                        NodeLaunch& launch,
                        const introspect::RegistryMapping* registry,
                        BridgeStatusObserver* status_observer) {
  CheckBridgeProtocol(proc, launch, status_observer);
  bool changed = false;
  uint32_t recording = 0;
  bool row_loop_started = false;
  std::optional<std::vector<naming::SourceShape>> live;
  bool live_complete = true;
  std::optional<DeliveryCounts> delivery;
  struct RowReads {
    std::optional<std::vector<naming::SourceShape>> published;
    DeliveryCounts loss;
  };
  const auto read_row = [&]() -> RowObservation {
    // FinalDeliveryCounts reads a reaped run's row by the same rule.
    auto row = ReadRunRow(
        registry, proc.pid, options_.session_id, launch.spawned_monotonic_ns,
        [&](const introspect::NodeRecord& record, uint32_t flags) {
          RowReads reads;
          // Once per run, from the pass that first sees its row active
          // with its endpoints published (CheckEndpoints).
          if (launch.compare_endpoints && !launch.endpoints_checked &&
              (flags & introspect::kFlagConstructing) == 0) {
            reads.published = PublishedEndpoints(record, flags, live_complete);
          }
          reads.loss = DeliveryCountsOf(record);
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

SupervisionTime NextSupervisionWake(const SupervisionWakeInputs& inputs) {
  SupervisionTime wake = SupervisionTime::max();
  const auto due = [&wake](SupervisionTime at) { wake = std::min(wake, at); };
  // The pass's WATCHDOG=1 went out at about `now`.
  if (inputs.watchdog) {
    due(ServiceNotifier::NextDeadline(inputs.now, *inputs.watchdog));
  }
  if (inputs.next_lock_refresh) due(*inputs.next_lock_refresh);
  if (inputs.stop_phase == SupervisionStopPhase::kBridge) {
    if (!inputs.bridge_killed && inputs.now < inputs.bridge_stop_deadline) {
      due(std::min(inputs.bridge_stop_deadline,
                   inputs.now + kBridgeQuiescePoll));
    }
  } else if (inputs.stop_phase == SupervisionStopPhase::kAllSignaled) {
    // Once passed, its SIGKILLs are sent; the exits they cause wake it.
    if (inputs.now < inputs.shutdown_deadline) due(inputs.shutdown_deadline);
  } else {
    due(inputs.session_deadline);
    if (inputs.sim_schedule_polling) due(inputs.now + kSimScheduleStartPoll);
    if (inputs.bridge_protocol_polling) due(inputs.now + kBridgeProtocolPoll);
    for (const SupervisionTime next_look : inputs.member_next_looks) {
      due(next_look);
    }
  }
  for (const SupervisionTime due_at : inputs.pending_restarts) {
    due(due_at);
  }
  if (inputs.studio_next_check) due(*inputs.studio_next_check);
  return wake;
}

void Launcher::Supervise(SessionManifest& manifest,
                         std::vector<NodeProcessInfo>& procs,
                         std::vector<NodeLaunch>& launches,
                         std::optional<StudioBridge>& studio,
                         std::optional<std::size_t> sim_gateway_index,
                         BridgeStatusObserver* status_observer,
                         std::chrono::steady_clock::time_point deadline) {
  using StopPhase = SupervisionStopPhase;
  StopPhase stop_phase = StopPhase::kNone;
  bool bridge_killed = false;
  bool sim_schedule_done = !sim_gateway_index.has_value();
  auto bridge_stop_deadline = std::chrono::steady_clock::time_point::max();
  auto shutdown_deadline = std::chrono::steady_clock::time_point::max();
  std::optional<introspect::RegistryMapping> registry;
  std::vector<SupervisionTime> member_next_looks;
  std::vector<SupervisionTime> pending_restarts;
  member_next_looks.reserve(procs.size());
  pending_restarts.reserve(procs.size());
  // Every first run's liveness counts from here, not its spawn.
  const auto started = options_.supervision_clock();
  for (auto& launch : launches) launch.NewRun(started);
  if (studio) studio->BeginSupervision(started);
  ServiceNotifier notifier;
  const auto watchdog = notifier.watchdog_interval();
  // A pass starts as soon as a child exits or a stop signal arrives.
  const SupervisionWakeup wakeup;
  notifier.Send("READY=1");
  auto next_lock_refresh = std::chrono::steady_clock::time_point::min();
  const bool refreshes_locks =
      session_lock_ != nullptr || session_directory_ != nullptr;
  // Only the session file thread's refreshes touch it, one at a time.
  const auto lock_refresh_state = std::make_shared<LockRefreshState>();
  for (;;) {
    notifier.Send("WATCHDOG=1");
    const auto now = options_.supervision_clock();
    const bool past_deadline = now >= deadline;
    const bool stopping = process::stop_requested.load() ||
                          stop_phase != StopPhase::kNone || past_deadline;
    // A stop signal can land after `stopping` was sampled: systemctl stop
    // signals the launcher and then every node, so a node killed by it can
    // be reaped in this pass. Restart decisions read the flag again, so
    // once shutdown starts nothing is restarted.
    const auto stop_arrived = [&] {
      return stopping || process::stop_requested.load() || endpoints_refused_;
    };
    // A pass posts at most one manifest version, after its restarts (see
    // the post below).
    bool manifest_changed = ApplySessionFiles(manifest, procs);
    if (refreshes_locks && now >= next_lock_refresh) {
      next_lock_refresh = now + kLockFileRefresh;
      // Its flock can wait without end on a network log root: the session
      // file thread waits for it, with what it shares, not this loop.
      PostSessionFile(
          SessionFileJob::kLockRefresh, 0,
          [session_lock = session_lock_, session_directory = session_directory_,
           lock = options_.lock_session_directory, state = lock_refresh_state] {
            const LockRefresh refresh = RefreshSessionLocks(
                session_lock.get(), session_directory.get(), lock, *state);
            SessionFileResult result;
            result.session_lock_lost = refresh.session_lock_lost;
            result.directory_lock_retaken = refresh.directory_lock_retaken;
            result.directory_lock_lost = refresh.directory_lock_lost;
            result.warning = refresh.lines;
            return result;
          });
    }
    // Read-only, the attach takes no lock (RegistryMapping): no node can
    // stall this loop, and with it the service watchdog.
    if (!registry) {
      try {
        registry.emplace(introspect::kRegistryPath, true);
      } catch (const std::runtime_error&) {
        // Run prepared it before any node started (PrepareRegistry); this
        // read-only attach never creates it. Left empty, the next pass
        // retries the attach.
        registry.reset();
      }
    }
    for (std::size_t i = 0; i < procs.size(); ++i) {
      auto& proc = procs[i];
      auto& launch = launches[i];
      if (proc.pid <= 0 || proc.exited) continue;
      // Every member is supervised by its registry row; Studio's bridge runs
      // its own observer liveness and bounded restart policy (StudioBridge).
      if (studio && i == studio->index()) {
        if (studio->Watch(proc, registry ? &*registry : nullptr,
                          options_.supervision_clock, stopping))
          manifest_changed = true;
      } else if (!stopping && !launch.heartbeat_killed) {
        if (WatchRun(i, proc, launch, registry ? &*registry : nullptr,
                     status_observer))
          manifest_changed = true;
      }
      int status = 0;
      if (::waitpid(proc.pid, &status, WNOHANG) != proc.pid) continue;
      FinishProcessGroup(proc.pid);
      CheckBridgeProtocol(proc, launch, status_observer);
      // The run's counts as it ended, before EndRun closes the run. Studio's
      // bridge reports no delivery-loss counts.
      if (registry && !(studio && i == studio->index())) {
        uint32_t flags = 0;
        if (const auto loss =
                FinalDeliveryCounts(*registry, proc.pid, options_.session_id,
                                    launch.spawned_monotonic_ns, flags)) {
          proc.RecordDeliveryLoss(*loss);
          // A run that ended before a supervision pass saw its row's event
          // log flags (one killed during a gap) or late realtime refusal is
          // marked from them here.
          NoteRecording(i, proc, launch, flags);
          NoteRealtime(proc, launch, flags);
        }
      }
      proc.exited = true;
      proc.exit_code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
      proc.exit_signal = WIFSIGNALED(status) ? WTERMSIG(status) : 0;
      manifest_changed = true;
      const bool clean = WIFEXITED(status) && WEXITSTATUS(status) == 0;
      // Read only from the launcher's own record of what it sent, never
      // from the stop flag: a stop signal from elsewhere that ended the run
      // first is not the session's (EndedByOwnStopSignal). Recorded in the
      // run, which the exit status reads too (exit_not_counted).
      const std::string_view kill_reason =
          (studio && i == studio->index() && !studio->kill_reason().empty())
              ? studio->kill_reason()
              : launch.kill_reason;
      proc.EndRun(RunEndReason(kill_reason, stop_arrived(), status),
                  EndedByOwnStopSignal(kill_reason, status));
      // An observer's restarts are its own, on a non-critical schedule that
      // touches no other member (StudioBridge).
      if (studio && i == studio->index()) {
        studio->Exited(proc, status, now, stop_arrived());
        continue;
      }
      launch.restart.RunEnded(clean);
      if (!launch.endpoints_stopped &&
          ShouldRestartNode(clean, launch.restart.critical(),
                            restart_limits_.max_restarts, stop_arrived())) {
        const auto delay = ScheduleRestart(proc, launch, now);
        ConsoleLine(std::cout)
            << "[launcher] " << proc.name << " exited (" << ExitReason(status)
            << "); " << (proc.quarantined ? "quarantined; retry" : "restart")
            << " " << proc.restart_count + 1 << " in " << delay.count()
            << " ms\n";
        continue;
      }
      ConsoleLine(std::cout)
          << "[launcher] Process " << proc.name << " (pid " << proc.pid
          << ") exited (" << ExitReason(status) << ")\n";
    }
    for (std::size_t i = 0; i < procs.size(); ++i) {
      auto& launch = launches[i];
      if (!launch.restart.pending()) continue;
      // A stopping session ends with the crash as the node's last word.
      if (stop_arrived()) {
        launch.restart.Cancel();
        ShowRestart(procs[i], launch.restart);
        manifest_changed = true;
      } else if (launch.restart.Due(now)) {
        if (launch.restart.last_exit_clean() &&
            !RosterContinues(procs, launches, studio, i)) {
          launch.restart.Cancel();
          ShowRestart(procs[i], launch.restart);
          ConsoleLine(std::cout)
              << "[launcher] " << procs[i].name
              << " finished with the rest of the roster; not "
                 "restarted\n";
        } else {
          Restart(i, procs[i], launch, now, status_observer);
        }
        manifest_changed = true;
      }
    }
    bool sim_schedule_polling = false;
    if (!sim_schedule_done && sim_gateway_index && !stop_arrived()) {
      const auto& gw_proc = procs[*sim_gateway_index];
      const auto& gw_launch = launches[*sim_gateway_index];
      const bool gw_running = gw_proc.pid > 0 && !gw_proc.exited;
      if (!gw_running && !gw_launch.restart.pending()) {
        // sim_gateway exited or failed to spawn with no pending restart: stop
        // waiting and stop the 20 ms schedule-start poll for the rest of the
        // session.
        sim_schedule_done = true;
      } else if (gw_running) {
        bool roster_ready = gw_launch.loop_started;
        bool waiting_for_running_loop = !gw_launch.loop_started;
        for (std::size_t i = 0; i < procs.size(); ++i) {
          if (studio && i == studio->index()) continue;
          if (i == *sim_gateway_index) continue;
          const auto& proc = procs[i];
          const auto& launch = launches[i];
          if (proc.pid > 0 && !proc.exited) {
            if (!launch.loop_started) {
              roster_ready = false;
              waiting_for_running_loop = true;
            }
          } else if (launch.restart.pending() &&
                     !launch.restart.quarantined()) {
            // Exited or unspawned: wait only while a non-quarantined restart is
            // pending, so a finished, unrestartable or quarantined member
            // cannot hold the simulator's schedules forever.
            roster_ready = false;
          }
        }
        if (roster_ready) {
          // Stamped and written by the session file thread: stamped when
          // the job runs, so its time in the queue does not make the
          // simulator's schedule late (it skips what is already past).
          PostSessionFile(
              SessionFileJob::kScheduleStart, 0,
              [path = options_.output_dir + "/" +
                      std::string{kSimScheduleStartFile}] {
                const std::string stamp =
                    std::to_string(event::Poller::now().nanos()) + "\n";
                SessionFileResult result;
                std::string write_error;
                if (WriteFileAtomically(path, stamp, SyncFunction{},
                                        write_error)) {
                  result.notice = "[launcher] Started sim_gateway schedule (" +
                                  path + ")\n";
                } else {
                  result.warning = "[launcher] cannot write " + path + " (" +
                                   write_error +
                                   "); sim_gateway schedule not started\n";
                }
                return result;
              });
          sim_schedule_done = true;
        } else {
          sim_schedule_polling = waiting_for_running_loop;
        }
      }
    }
    if (studio) {
      const auto& bridge = procs[studio->index()];
      // Every run it begins, spawned or not, dropped from the history or not.
      const auto runs = [&bridge] {
        return bridge.runs.size() + bridge.runs_dropped;
      };
      const uint64_t began = runs();
      const int64_t retry_at = bridge.retry_at_monotonic_ns;
      const bool failed = bridge.failed;
      studio->Supervise(procs[studio->index()], now, options_.supervision_clock,
                        stop_arrived());
      if (began != runs() || retry_at != bridge.retry_at_monotonic_ns ||
          failed != bridge.failed)
        manifest_changed = true;
    }
    // Posted after the pass's restarts and the bridge's: the manifest
    // writer's create in the session directory can stall a restart's fork
    // for tens to hundreds of milliseconds while nodes write to the same
    // disk, and the version posted here carries every change of the pass
    // anyway.
    if (manifest_changed) PersistManifest(procs);

    bool all_done = true;
    for (std::size_t i = 0; i < procs.size(); ++i) {
      const auto& proc = procs[i];
      if (launches[i].restart.pending()) {
        all_done = false;
        break;
      }
      if (proc.pid <= 0 || proc.exited) continue;
      if (studio && studio->Starting(i)) continue;
      all_done = false;
      break;
    }

    if (all_done) {
      if (studio) {
        studio->Finish(procs[studio->index()], process::stop_requested.load());
      }
      return;
    }

    // Two-phase shutdown (REQ-OPS-06): stop `hardware_node` first so the
    // bridge sends its shutdown neutral, closes its waits and UDP socket, and
    // stops forwarding before actuator owners exit. Bound quiescence at
    // kBridgeStopTimeout (SIGKILL and wait for reap if hung without quiescing);
    // once `hardware_node` has either exited or marked kFlagQuiesced, signal
    // the remaining members and share kStopTimeout (2 s) with any quiesced
    // bridge still flushing its `.tlog`.
    const auto running_bridge = [&]() -> std::optional<std::size_t> {
      for (std::size_t i = 0; i < procs.size(); ++i) {
        if (procs[i].name == kHardwareNodeName && procs[i].pid > 0 &&
            !procs[i].exited) {
          return i;
        }
      }
      return std::nullopt;
    };
    const auto bridge_quiesced = [&](std::size_t idx) -> bool {
      if (!registry) return false;
      const auto row =
          ReadRunRow(&*registry, procs[idx].pid, options_.session_id,
                     launches[idx].spawned_monotonic_ns,
                     [](const introspect::NodeRecord&, uint32_t) { return 0; });
      return row.has_value() && (row->flags & introspect::kFlagQuiesced) != 0;
    };
    const auto signal_remaining = [&](std::optional<std::size_t> skip_idx) {
      stop_phase = StopPhase::kAllSignaled;
      for (std::size_t i = 0; i < procs.size(); ++i) {
        if (skip_idx && i == *skip_idx) continue;
        const auto& proc = procs[i];
        if (proc.pid <= 0 || proc.exited) continue;
        // The exit this causes is reaped by a later pass, which reads the
        // kill_reason set here (EndedByOwnStopSignal).
        SignalProcessGroup(proc.pid, kStopSignal);
        if (launches[i].kill_reason.empty()) launches[i].kill_reason = kRunStop;
      }
      shutdown_deadline = options_.supervision_clock() + kStopTimeout;
    };
    if (stop_phase == StopPhase::kNone &&
        (process::stop_requested.load() || past_deadline ||
         endpoints_refused_)) {
      ConsoleLine(std::cout) << "[launcher] Stopping children...\n";
      if (const auto bridge_idx = running_bridge()) {
        stop_phase = StopPhase::kBridge;
        SignalProcessGroup(procs[*bridge_idx].pid, kStopSignal);
        if (launches[*bridge_idx].kill_reason.empty()) {
          launches[*bridge_idx].kill_reason = kRunStop;
        }
        bridge_stop_deadline =
            options_.supervision_clock() + kBridgeStopTimeout;
      } else {
        signal_remaining(std::nullopt);
      }
    } else if (stop_phase == StopPhase::kBridge) {
      const auto bridge_idx = running_bridge();
      if (!bridge_idx || (!bridge_killed && bridge_quiesced(*bridge_idx))) {
        signal_remaining(bridge_idx);
      } else if (!bridge_killed && now >= bridge_stop_deadline) {
        bridge_killed = true;
        SignalProcessGroup(procs[*bridge_idx].pid, SIGKILL);
        if (launches[*bridge_idx].kill_reason == kRunStop) {
          launches[*bridge_idx].kill_reason = kRunStopTimeout;
        }
      }
    }
    if (stop_phase == StopPhase::kAllSignaled && now >= shutdown_deadline) {
      for (std::size_t i = 0; i < procs.size(); ++i) {
        const auto& proc = procs[i];
        if (proc.pid <= 0 || proc.exited) continue;
        SignalProcessGroup(proc.pid, SIGKILL);
        if (launches[i].kill_reason == kRunStop)
          launches[i].kill_reason = kRunStopTimeout;
      }
    }

    // Sleeps until the earliest time a pass has something to decide without
    // an event; a child's exit and a stop signal wake it at once. Every
    // timed decision above must be here, or it waits for an unrelated wake.
    SupervisionWakeInputs wake_inputs;
    wake_inputs.now = now;
    wake_inputs.watchdog = watchdog;
    if (refreshes_locks) wake_inputs.next_lock_refresh = next_lock_refresh;
    wake_inputs.stop_phase = stop_phase;
    wake_inputs.bridge_killed = bridge_killed;
    wake_inputs.bridge_stop_deadline = bridge_stop_deadline;
    wake_inputs.shutdown_deadline = shutdown_deadline;
    wake_inputs.session_deadline = deadline;
    wake_inputs.sim_schedule_polling = sim_schedule_polling;
    if (status_observer != nullptr) {
      for (std::size_t i = 0; i < procs.size(); ++i) {
        if (procs[i].name == kHardwareNodeName && procs[i].pid > 0 &&
            !procs[i].exited && !launches[i].protocol_checked) {
          wake_inputs.bridge_protocol_polling = true;
          break;
        }
      }
    }
    // Each run the next pass watches (WatchRun): its row's next look.
    member_next_looks.clear();
    for (std::size_t i = 0; i < procs.size(); ++i) {
      if (procs[i].pid <= 0 || procs[i].exited ||
          launches[i].heartbeat_killed || (studio && i == studio->index()))
        continue;
      member_next_looks.push_back(
          launches[i].liveness.NextLook(launches[i].limits));
    }
    wake_inputs.member_next_looks = member_next_looks;
    pending_restarts.clear();
    for (const auto& launch : launches) {
      if (launch.restart.pending()) {
        pending_restarts.push_back(launch.restart.due_at());
      }
    }
    wake_inputs.pending_restarts = pending_restarts;
    if (studio) {
      wake_inputs.studio_next_check =
          studio->NextCheck(stop_phase != StopPhase::kNone);
    }
    const SupervisionTime wake = NextSupervisionWake(wake_inputs);
    wakeup.Wait(wake == SupervisionTime::max()
                    ? std::chrono::nanoseconds::max()
                    : wake - options_.supervision_clock());
  }
}

}  // namespace talos::launcher
