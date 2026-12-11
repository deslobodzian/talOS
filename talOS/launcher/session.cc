#include "talOS/launcher/session.h"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <nlohmann/json.hpp>
#include <random>
#include <string_view>
#include <utility>

#include "talOS/events/session_manifest.h"
#include "talOS/introspection/describe.h"
#include "talOS/launcher/console_line.h"
#include "talOS/process/signals_blocked.h"

namespace talos::launcher {

uint64_t GenerateSessionId() {
  const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                       std::chrono::system_clock::now().time_since_epoch())
                       .count();
  std::random_device rd;
  const uint64_t r = (static_cast<uint64_t>(rd()) << 32) | rd();
  const uint64_t id = static_cast<uint64_t>(now) ^ r;
  return id == 0 ? 1 : id;
}

std::string Quoted(std::string_view value) {
  return introspect::QuoteJsonString(value);
}

bool WriteFileAtomically(const std::string& path, std::string_view contents,
                         const SyncFunction& sync, std::string& error) {
  const std::string temporary = path + ".tmp";
  const auto fail = [&](std::string_view step, int code) {
    std::remove(temporary.c_str());
    error = std::string{step} + ": " + std::strerror(code);
    return false;
  };
  const int temporary_fd =
      ::open(temporary.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (temporary_fd < 0) return fail("create", errno);
  FILE* file = ::fdopen(temporary_fd, "wb");
  if (file == nullptr) {
    const int fdopen_error = errno;
    ::close(temporary_fd);
    return fail("create", fdopen_error);
  }
  int code = 0;
  if (std::fwrite(contents.data(), 1, contents.size(), file) !=
          contents.size() ||
      std::fflush(file) != 0 || (sync && sync(::fileno(file)) != 0))
    code = errno;
  if (std::fclose(file) != 0 && code == 0) code = errno;
  if (code != 0) return fail("write", code);
  if (std::rename(temporary.c_str(), path.c_str()) != 0)
    return fail("rename", errno);
  if (!sync) return true;
  const std::filesystem::path parent =
      std::filesystem::path{path}.parent_path();
  const int directory = ::open(parent.empty() ? "." : parent.c_str(),
                               O_RDONLY | O_CLOEXEC | O_DIRECTORY);
  if (directory < 0) return fail("open directory", errno);
  const int result = sync(directory);
  code = errno;
  ::close(directory);
  if (result != 0) return fail("sync directory", code);
  return true;
}

void ManifestWriter::Start() {
  if (running()) return;
  stopping_ = false;
  const process::SignalsBlocked blocked;
  worker_ = std::thread{[this] { Run(); }};
}

void ManifestWriter::Post(std::string contents) {
  {
    const std::lock_guard lock{mutex_};
    pending_ = std::move(contents);
  }
  wake_.notify_one();
}

void ManifestWriter::Stop() {
  if (!running()) return;
  {
    const std::lock_guard lock{mutex_};
    stopping_ = true;
  }
  wake_.notify_one();
  worker_.join();
}

void ManifestWriter::Run() {
  std::unique_lock lock{mutex_};
  for (;;) {
    wake_.wait(lock, [this] { return pending_ || stopping_; });
    if (!pending_) return;
    const std::string contents = std::move(*pending_);
    pending_.reset();
    lock.unlock();
    Persist(contents, sync_);
    lock.lock();
  }
}

void ManifestWriter::Persist(const std::string& contents,
                             const SyncFunction& sync) {
  std::string error;
  if (!WriteFileAtomically(path_, contents, sync, error)) {
    if (!failing_) {
      ConsoleLine(std::cerr)
          << "[launcher] cannot persist " << path_ << " (" << error
          << "); supervision continues and retries at the next "
             "change\n";
    }
    failing_ = true;
    return;
  }
  if (failing_) {
    ConsoleLine(std::cerr) << "[launcher] " << path_ << " persisted again\n";
    failing_ = false;
  }
}

int64_t WallClockNanos() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

bool NodeProcessInfo::RecordLogGap(const std::string& log) {
  failed = true;
  log_gap = true;
  if (std::find(gap_logs.begin(), gap_logs.end(), log) != gap_logs.end())
    return false;
  gap_logs.push_back(log);
  return true;
}

bool NodeProcessInfo::RecordRecorderFailure(const std::string& log) {
  const bool was_failed = failed;
  failed = true;
  if (log.empty()) return !was_failed;
  if (std::find(recorder_failed_logs.begin(), recorder_failed_logs.end(),
                log) != recorder_failed_logs.end()) {
    return !was_failed;
  }
  recorder_failed_logs.push_back(log);
  return true;
}

bool NodeProcessInfo::RecordRealtime(const process::RealtimeOutcome& outcome) {
  if (!realtime || outcome.grant() > realtime->grant()) {
    realtime = outcome;
    return true;
  }
  if (outcome.grant() == realtime->grant()) {
    const auto merged =
        static_cast<std::uint8_t>(realtime->refused | outcome.refused);
    if (merged != realtime->refused) {
      realtime->refused = merged;
      return true;
    }
  }
  return false;
}

uint64_t DeliveryCounts::requests_skipped_total() const {
  uint64_t total = 0;
  for (const auto& [subsystem, count] : requests_skipped) total += count;
  return total;
}

bool NodeProcessInfo::RecordDeliveryLoss(const DeliveryCounts& seen) {
  if (runs.empty() || runs.back().end_wall_ns != 0) return false;
  NodeRun& run = runs.back();
  DeliveryCounts& was = run.delivery ? *run.delivery : run.delivery.emplace();
  DeliveryCounts& total = delivery ? *delivery : delivery.emplace();
  bool became_nonzero = false;
  // A count only grows within a run; one read lower than before (never
  // expected) keeps the higher.
  const auto note = [&became_nonzero](uint64_t& run_count, uint64_t now,
                                      uint64_t& total) {
    if (now <= run_count) return;
    became_nonzero = became_nonzero || run_count == 0;
    total += now - run_count;
    run_count = now;
  };
  note(was.wake_failures, seen.wake_failures, total.wake_failures);
  note(was.stalled_arms, seen.stalled_arms, total.stalled_arms);
  note(was.wake_fallbacks, seen.wake_fallbacks, total.wake_fallbacks);
  const auto entry = [](std::vector<std::pair<std::string, uint64_t>>& counts,
                        const std::string& subsystem) -> uint64_t& {
    for (auto& [name, count] : counts) {
      if (name == subsystem) return count;
    }
    return counts.emplace_back(subsystem, 0).second;
  };
  for (const auto& [subsystem, count] : seen.requests_skipped) {
    if (count == 0) continue;
    note(entry(was.requests_skipped, subsystem), count,
         entry(total.requests_skipped, subsystem));
  }
  return became_nonzero;
}

void NodeProcessInfo::BeginRun(pid_t run_pid) {
  if (runs.size() >= kMaxRecordedRuns) {
    runs.erase(runs.begin() + 1);
    ++runs_dropped;
  }
  NodeRun& run = runs.emplace_back();
  run.pid = run_pid;
  run.start_wall_ns = WallClockNanos();
}

void NodeProcessInfo::EndRun(std::string_view reason, bool stopped_by_session) {
  if (runs.empty() || runs.back().end_wall_ns != 0) return;
  NodeRun& run = runs.back();
  run.end_wall_ns = WallClockNanos();
  run.exit_code = exit_code;
  run.exit_signal = exit_signal;
  run.reason = reason;
  run.stopped_by_session = stopped_by_session;
}

void NodeProcessInfo::RecordSpawnFailure() {
  BeginRun(-1);
  NodeRun& run = runs.back();
  run.end_wall_ns = run.start_wall_ns;
  run.reason = kRunSpawnFailed;
}

std::string RealtimeWarning(std::string_view name, pid_t pid,
                            const process::RealtimeOutcome& outcome,
                            bool simulation) {
  const process::RealtimeGrant grant = outcome.grant();
  if (!outcome.actuation_path() || grant == process::RealtimeGrant::kFull ||
      (simulation && grant == process::RealtimeGrant::kNotRequested)) {
    return "";
  }
  std::string line =
      "[launcher] warning: " + std::string{name} + " (pid " +
      std::to_string(pid) + ") " + process::TierName(outcome.tier) +
      " loop runs without its realtime grant: " + process::GrantName(grant);
  if (outcome.refused != 0) {
    line += " (" + process::RefusedStepNames(outcome.refused) + ")";
  }
  return line + "; the reasons are in its log\n";
}

namespace {

using OrderedJson = nlohmann::ordered_json;

constexpr std::size_t kDoubleBufferBytes = 32;
constexpr std::size_t kIndentStep = 2;

bool IsFlat(const OrderedJson& value) {
  return value.is_structured() &&
         std::all_of(value.begin(), value.end(),
                     [](const OrderedJson& c) { return !c.is_structured(); });
}

// Formats OrderedJson preserving key order, UTF-8-safe string escapes, shortest
// double text, and single-line leaf objects/arrays (manifest.json layout).
void FormatManifestJson(const OrderedJson& value, std::size_t indent,
                        std::string& out) {
  if (value.is_string()) {
    introspect::AppendJsonString(out, value.get_ref<const std::string&>());
    return;
  }
  if (value.is_number_float()) {
    std::array<char, kDoubleBufferBytes> buf{};
    const auto res =
        std::to_chars(buf.data(), buf.data() + buf.size(), value.get<double>());
    out.append(buf.data(), res.ptr);
    return;
  }
  if (!value.is_structured()) {
    out += value.dump();
    return;
  }
  const bool is_obj = value.is_object();
  if (value.empty()) {
    out += is_obj ? "{}" : "[]";
    return;
  }
  const bool flat = (!is_obj || indent > 0) && IsFlat(value);
  out += is_obj ? '{' : '[';
  bool first = true;
  for (const auto& it : value.items()) {
    if (flat) {
      if (!first) out += ", ";
    } else {
      out += first ? "\n" : ",\n";
      out.append(indent + kIndentStep, ' ');
    }
    first = false;
    if (is_obj) {
      introspect::AppendJsonString(out, it.key());
      out += ": ";
    }
    FormatManifestJson(it.value(), indent + kIndentStep, out);
  }
  if (!flat) {
    out += '\n';
    out.append(indent, ' ');
  }
  out += is_obj ? '}' : ']';
}

void AddDelivery(OrderedJson& out, const DeliveryCounts& d, bool by_subsystem) {
  out["wake_failures"] = d.wake_failures;
  out["stalled_arms"] = d.stalled_arms;
  out["wake_fallbacks"] = d.wake_fallbacks;
  out["requests_skipped"] = d.requests_skipped_total();
  if (!by_subsystem) return;
  OrderedJson subs = OrderedJson::object();
  for (const auto& [sub, count] : d.requests_skipped) subs[sub] = count;
  out["requests_skipped_by_subsystem"] = std::move(subs);
}

OrderedJson NodeToJson(const NodeProcessInfo& n) {
  namespace keys = event::session_manifest;
  OrderedJson node = {
      {"name", n.name},
      {"target", n.target},
      {"critical", n.critical},
      {"studio_bridge", n.studio_bridge},
      {"binary_path", n.binary_path},
      {"binary_sha256", n.binary_sha256},
      {"log_path", n.log_path},
      {std::string{keys::kLogPaths}, n.log_paths},
      {"pid", n.pid},
      {"exit_code", n.exit_code},
      {"exit_signal", n.exit_signal},
      {"restart_count", n.restart_count},
      {"quarantined", n.quarantined},
      {"retry_at_monotonic_ns", n.retry_at_monotonic_ns},
      {std::string{keys::kRecorderFailed}, n.failed},
      {std::string{keys::kRecorderFailedLogs}, n.recorder_failed_logs},
      {std::string{keys::kLogCapped}, n.log_capped},
      {std::string{keys::kLogGap}, n.log_gap},
      {std::string{keys::kGapLogs}, n.gap_logs},
      {"described", n.described},
      {"endpoint_mismatch", n.endpoint_mismatch},
      {"loop_tier", n.realtime ? process::TierName(n.realtime->tier) : ""},
      {"realtime", n.realtime ? process::GrantName(n.realtime->grant()) : ""},
      {"realtime_refused",
       n.realtime ? process::RefusedStepNames(n.realtime->refused) : ""},
  };
  if (n.delivery) AddDelivery(node, *n.delivery, /*by_subsystem=*/true);
  node["record_count"] = n.record_count;
  node["runs_dropped"] = n.runs_dropped;
  if (n.http_port) node["http_port"] = *n.http_port;
  OrderedJson runs = OrderedJson::array();
  for (const NodeRun& run : n.runs) {
    OrderedJson r = {
        {"pid", run.pid},
        {"start_wall_ns", run.start_wall_ns},
        {"end_wall_ns", run.end_wall_ns},
        {"exit_code", run.exit_code},
        {"exit_signal", run.exit_signal},
        {"reason", run.reason},
        {"stopped_by_session", run.stopped_by_session},
    };
    if (run.delivery) AddDelivery(r, *run.delivery, /*by_subsystem=*/false);
    runs.push_back(std::move(r));
  }
  node["runs"] = std::move(runs);
  return node;
}

}  // namespace

std::string SessionManifest::ToJson() const {
  namespace keys = event::session_manifest;
  OrderedJson doc = {
      {std::string{keys::kSessionId}, session_id},
      {std::string{keys::kConfigPath}, config_path},
      {"config_sha256", config_sha256},
      {"git_revision", git_revision},
      {"git_dirty", git_dirty},
  };
  if (!talos_git_revision.empty()) {
    doc["talos_git_revision"] = talos_git_revision;
    doc["talos_git_dirty"] = talos_git_dirty;
  }
  doc["output_dir"] = output_dir;
  doc["launcher_log"] = launcher_log;
  doc[std::string{keys::kSimulation}] = simulation;
  if (period_us) doc["period_us"] = *period_us;
  if (command_timeout_us) doc["command_timeout_us"] = *command_timeout_us;
  if (field) {
    doc["field"] = {{"length_m", field->length_m}, {"width_m", field->width_m}};
  }
  if (hardware_protocol_version) {
    doc[std::string{keys::kHardwareProtocolVersion}] =
        *hardware_protocol_version;
  }
  doc[std::string{keys::kStartWallNs}] = start_wall_ns;
  doc[std::string{keys::kEndWallNs}] = end_wall_ns;
  doc[std::string{keys::kFinalVersion}] = final_version;
  doc["stopped_before_start"] = stopped_before_start;
  doc["session_lock_lost"] = session_lock_lost;
  doc["directory_lock_lost"] = directory_lock_lost;
  doc["directory_lock_retaken"] = directory_lock_retaken;
  if (!studio_bridge_left_out.empty()) {
    doc["studio_bridge_left_out"] = studio_bridge_left_out;
  }
  OrderedJson nodes_json = OrderedJson::array();
  for (const auto& n : nodes) nodes_json.push_back(NodeToJson(n));
  doc[std::string{keys::kNodes}] = std::move(nodes_json);

  std::string out;
  FormatManifestJson(doc, 0, out);
  out += '\n';
  return out;
}

std::string NodeLogPath(const std::string& output_dir, std::string_view name,
                        int restart) {
  std::string path = output_dir + "/" + std::string{name};
  if (restart > 0) path += ".restart" + std::to_string(restart);
  return path + ".tlog";
}

}  // namespace talos::launcher
