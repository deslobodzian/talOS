#include "talOS/launcher/session.h"

#include <fcntl.h>
#include <pthread.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <random>
#include <sstream>
#include <string_view>
#include <utility>

#include "talOS/events/session_manifest.h"
#include "talOS/launcher/console_line.h"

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

namespace {

// Length of a well-formed RFC 3629 UTF-8 sequence starting at `text[0]` (a
// non-ASCII byte), or 0 if invalid.
std::size_t Utf8Length(std::string_view text) {
  const auto at = [&](std::size_t i) {
    return static_cast<unsigned char>(text[i]);
  };
  const unsigned char lead = at(0);
  std::size_t length = 0;
  unsigned char low = 0x80;
  unsigned char high = 0xBF;
  if (lead >= 0xC2 && lead <= 0xDF) {
    length = 2;
  } else if (lead >= 0xE0 && lead <= 0xEF) {
    length = 3;
    if (lead == 0xE0) low = 0xA0;
    if (lead == 0xED) high = 0x9F;
  } else if (lead >= 0xF0 && lead <= 0xF4) {
    length = 4;
    if (lead == 0xF0) low = 0x90;
    if (lead == 0xF4) high = 0x8F;
  } else {
    return 0;
  }
  if (text.size() < length) return 0;
  if (at(1) < low || at(1) > high) return 0;
  for (std::size_t i = 2; i < length; ++i) {
    if (at(i) < 0x80 || at(i) > 0xBF) return 0;
  }
  return length;
}

}  // namespace

std::string Quoted(std::string_view value) {
  constexpr char kHex[] = "0123456789abcdef";
  std::string out;
  out.reserve(value.size() + 2);
  const auto escape = [&](unsigned char c) {
    out += "\\u00";
    out += kHex[c >> 4];
    out += kHex[c & 15];
  };
  out += '"';
  for (std::size_t i = 0; i < value.size();) {
    const auto c = static_cast<unsigned char>(value[i]);
    if (c < 0x80) {
      if (c == '"' || c == '\\') {
        out += '\\';
        out += static_cast<char>(c);
      } else if (c < 0x20) {
        escape(c);
      } else {
        out += static_cast<char>(c);
      }
      ++i;
      continue;
    }
    const std::size_t length = Utf8Length(value.substr(i));
    if (length == 0) {
      escape(c);
      ++i;
    } else {
      out += value.substr(i, length);
      i += length;
    }
  }
  out += '"';
  return out;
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
  sigset_t all;
  sigset_t previous;
  sigfillset(&all);
  ::pthread_sigmask(SIG_SETMASK, &all, &previous);
  worker_ = std::thread{[this] { Run(); }};
  ::pthread_sigmask(SIG_SETMASK, &previous, nullptr);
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

// `"key": `, for a member that event::session_manifest reads back by the
// same name.
std::string Key(std::string_view key) { return Quoted(key) + ": "; }

// The shortest decimal that reads back as exactly `value` (std::to_chars
// without a precision), so 16.5 is written 16.5. `value` is finite: config
// load refuses any other [field] value.
std::string ShortestDouble(double value) {
  std::array<char, 32> buffer{};
  const auto result =
      std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
  return {buffer.data(), result.ptr};
}

}  // namespace

std::string SessionManifest::ToJson() const {
  namespace keys = event::session_manifest;
  std::ostringstream ss;
  ss << "{\n";
  ss << "  " << Key(keys::kSessionId) << session_id << ",\n";
  ss << "  " << Key(keys::kConfigPath) << Quoted(config_path) << ",\n";
  ss << "  \"config_sha256\": " << Quoted(config_sha256) << ",\n";
  ss << "  \"git_revision\": " << Quoted(git_revision) << ",\n";
  ss << "  \"git_dirty\": " << (git_dirty ? "true" : "false") << ",\n";
  if (!talos_git_revision.empty()) {
    ss << "  \"talos_git_revision\": " << Quoted(talos_git_revision) << ",\n";
    ss << "  \"talos_git_dirty\": " << (talos_git_dirty ? "true" : "false")
       << ",\n";
  }
  ss << "  \"output_dir\": " << Quoted(output_dir) << ",\n";
  ss << "  \"launcher_log\": " << Quoted(launcher_log) << ",\n";
  ss << "  \"simulation\": " << (simulation ? "true" : "false") << ",\n";
  if (period_us) ss << "  \"period_us\": " << *period_us << ",\n";
  if (command_timeout_us) {
    ss << "  \"command_timeout_us\": " << *command_timeout_us << ",\n";
  }
  if (field) {
    ss << "  \"field\": {\"length_m\": " << ShortestDouble(field->length_m)
       << ", \"width_m\": " << ShortestDouble(field->width_m) << "},\n";
  }
  if (hardware_protocol_version) {
    ss << "  " << Key(keys::kHardwareProtocolVersion)
       << *hardware_protocol_version << ",\n";
  }
  ss << "  \"start_wall_ns\": " << start_wall_ns << ",\n";
  ss << "  \"end_wall_ns\": " << end_wall_ns << ",\n";
  ss << "  " << Key(keys::kFinalVersion) << (final_version ? "true" : "false")
     << ",\n";
  ss << "  \"stopped_before_start\": "
     << (stopped_before_start ? "true" : "false") << ",\n";
  ss << "  \"session_lock_lost\": " << (session_lock_lost ? "true" : "false")
     << ",\n";
  ss << "  \"directory_lock_lost\": "
     << (directory_lock_lost ? "true" : "false") << ",\n";
  ss << "  \"directory_lock_retaken\": "
     << (directory_lock_retaken ? "true" : "false") << ",\n";
  if (!studio_bridge_left_out.empty()) {
    ss << "  \"studio_bridge_left_out\": " << Quoted(studio_bridge_left_out)
       << ",\n";
  }
  ss << "  " << Key(keys::kNodes) << "[\n";
  for (std::size_t i = 0; i < nodes.size(); ++i) {
    const auto& n = nodes[i];
    ss << "    {\n";
    ss << "      \"name\": " << Quoted(n.name) << ",\n";
    ss << "      \"target\": " << Quoted(n.target) << ",\n";
    ss << "      \"critical\": " << (n.critical ? "true" : "false") << ",\n";
    ss << "      \"studio_bridge\": " << (n.studio_bridge ? "true" : "false")
       << ",\n";
    ss << "      \"binary_path\": " << Quoted(n.binary_path) << ",\n";
    ss << "      \"binary_sha256\": " << Quoted(n.binary_sha256) << ",\n";
    ss << "      \"log_path\": " << Quoted(n.log_path) << ",\n";
    ss << "      " << Key(keys::kLogPaths) << "[";
    for (std::size_t j = 0; j < n.log_paths.size(); ++j) {
      ss << (j ? ", " : "") << Quoted(n.log_paths[j]);
    }
    ss << "],\n";
    ss << "      \"pid\": " << n.pid << ",\n";
    ss << "      \"exit_code\": " << n.exit_code << ",\n";
    ss << "      \"exit_signal\": " << n.exit_signal << ",\n";
    ss << "      \"restart_count\": " << n.restart_count << ",\n";
    ss << "      \"quarantined\": " << (n.quarantined ? "true" : "false")
       << ",\n";
    ss << "      \"retry_at_monotonic_ns\": " << n.retry_at_monotonic_ns
       << ",\n";
    ss << "      " << Key(keys::kRecorderFailed)
       << (n.failed ? "true" : "false") << ",\n";
    ss << "      " << Key(keys::kRecorderFailedLogs) << "[";
    for (std::size_t j = 0; j < n.recorder_failed_logs.size(); ++j) {
      ss << (j ? ", " : "") << Quoted(n.recorder_failed_logs[j]);
    }
    ss << "],\n";
    ss << "      " << Key(keys::kLogCapped) << (n.log_capped ? "true" : "false")
       << ",\n";
    ss << "      " << Key(keys::kLogGap) << (n.log_gap ? "true" : "false")
       << ",\n";
    ss << "      " << Key(keys::kGapLogs) << "[";
    for (std::size_t j = 0; j < n.gap_logs.size(); ++j) {
      ss << (j ? ", " : "") << Quoted(n.gap_logs[j]);
    }
    ss << "],\n";
    ss << "      \"described\": " << (n.described ? "true" : "false") << ",\n";
    ss << "      \"endpoint_mismatch\": "
       << (n.endpoint_mismatch ? "true" : "false") << ",\n";
    ss << "      \"loop_tier\": "
       << Quoted(n.realtime ? process::TierName(n.realtime->tier) : "")
       << ",\n";
    ss << "      \"realtime\": "
       << Quoted(n.realtime ? process::GrantName(n.realtime->grant()) : "")
       << ",\n";
    ss << "      \"realtime_refused\": "
       << Quoted(n.realtime ? process::RefusedStepNames(n.realtime->refused)
                            : "")
       << ",\n";
    // Absent until a run's registry row was seen, so a reader can tell
    // nothing lost from never watched.
    if (n.delivery) {
      const DeliveryCounts& d = *n.delivery;
      ss << "      \"wake_failures\": " << d.wake_failures << ",\n";
      ss << "      \"stalled_arms\": " << d.stalled_arms << ",\n";
      ss << "      \"wake_fallbacks\": " << d.wake_fallbacks << ",\n";
      ss << "      \"requests_skipped\": " << d.requests_skipped_total()
         << ",\n";
      ss << "      \"requests_skipped_by_subsystem\": {";
      for (std::size_t j = 0; j < d.requests_skipped.size(); ++j) {
        ss << (j ? ", " : "") << Quoted(d.requests_skipped[j].first) << ": "
           << d.requests_skipped[j].second;
      }
      ss << "},\n";
    }
    ss << "      \"record_count\": " << n.record_count << ",\n";
    ss << "      \"runs_dropped\": " << n.runs_dropped << ",\n";
    if (n.http_port) {
      ss << "      \"http_port\": " << *n.http_port << ",\n";
    }
    // Last: a run holds no nested object or array, and no node field
    // follows the runs.
    ss << "      \"runs\": [";
    for (std::size_t j = 0; j < n.runs.size(); ++j) {
      const NodeRun& run = n.runs[j];
      ss << (j ? ",\n        {" : "\n        {") << "\"pid\": " << run.pid
         << ", \"start_wall_ns\": " << run.start_wall_ns
         << ", \"end_wall_ns\": " << run.end_wall_ns
         << ", \"exit_code\": " << run.exit_code
         << ", \"exit_signal\": " << run.exit_signal
         << ", \"reason\": " << Quoted(run.reason)
         << ", \"stopped_by_session\": "
         << (run.stopped_by_session ? "true" : "false");
      if (run.delivery) {
        ss << ", \"wake_failures\": " << run.delivery->wake_failures
           << ", \"stalled_arms\": " << run.delivery->stalled_arms
           << ", \"wake_fallbacks\": " << run.delivery->wake_fallbacks
           << ", \"requests_skipped\": "
           << run.delivery->requests_skipped_total();
      }
      ss << "}";
    }
    ss << (n.runs.empty() ? "]\n" : "\n      ]\n");
    ss << "    }" << (i + 1 < nodes.size() ? "," : "") << "\n";
  }
  ss << "  ]\n";
  ss << "}\n";
  return ss.str();
}

std::string NodeLogPath(const std::string& output_dir, std::string_view name,
                        int restart) {
  std::string path = output_dir + "/" + std::string{name};
  if (restart > 0) path += ".restart" + std::to_string(restart);
  return path + ".tlog";
}

}  // namespace talos::launcher
