#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/events/input_replay.h"
#include "talOS/events/session_manifest.h"
#include "talOS/events/time.h"
#include "talOS/schema/identity.h"

namespace talos::event::detail {

std::string Shape(const schema::Identity& schema, std::uint32_t bytes);

// Base log path and segment index (max uint64_t for the unnumbered active
// file) of a `.tlog` file.
std::pair<std::string, std::uint64_t> LogAndPlace(const std::string& file);
std::string LogOfFile(const std::string& file);

// Signed 64-bit saturating helpers for timer offset/deadline math.
std::int64_t SaturatingAdd(std::int64_t a, std::int64_t b);
std::int64_t SaturatingSub(std::int64_t a, std::int64_t b);
std::int64_t AdvanceDeadline(std::int64_t deadline_ns, std::int64_t period_ns,
                             std::uint64_t cycles);

// Discovers and orders every `.tlog` file belonging to `path` (directory or
// single file of a rotated log), grouped by base log, oldest segment first.
std::vector<std::string> SessionFiles(const std::string& path);

// What the session manifest says a member's logs lost.
struct ManifestMarks {
  bool log_gap{false};
  bool log_capped{false};
  bool recorder_failed{false};
};

// Parsed session manifest marks plus member entries for writer-completeness
// checks.
struct SessionManifestInfo {
  std::map<std::string, ManifestMarks> marks;
  std::vector<session_manifest::Member> nodes;
};

SessionManifestInfo LoadManifestInfo(const std::filesystem::path& directory,
                                     std::uint64_t session_id);

// One recorded dispatch of the replayed program (receipt or timer firing)
// collected during log ingest for timeline synthesis.
struct OwnDispatch {
  bool firing{false};
  std::size_t receipt{0};
  std::uint16_t source{0};
  MonotonicTime event_time;
  MonotonicTime now;
  MonotonicTime coalesced_through;
  std::uint16_t watcher{0};
  std::uint64_t dropped{0};
};

// Per-timer armed state tracked across segments of the replayed program's
// first run.
struct TimerState {
  bool armed{false};
  std::optional<std::int64_t> deadline_ns;
  std::int64_t offset_ns{0};
  std::int64_t period_ns{0};
};

// Cost of one damaged stretch to one topic source in a read log.
struct Stretch {
  std::uint32_t topic{0};
  std::optional<MonotonicTime> bound;
  std::uint64_t offset{0};
  bool recoverable{false};
  bool is_sender{false};
  std::uint64_t from{0};
  std::optional<std::uint64_t> to;
};

struct OpenStretch {
  std::size_t log_idx{0};
  std::size_t stretch_idx{0};
};

struct LogTopic {
  std::uint32_t topic{0};
  bool writer{false};
  bool watched_by_replayed{false};
};

// Per-file summary gathered during ingest for loss/refusal evaluation.
struct ReadLog {
  std::string path;
  std::optional<MonotonicTime> gap;
  std::vector<Stretch> damage;
  bool exit{false};
  bool truncated{false};
  std::string segment_refusal;
  bool head_missing_only{false};
  std::vector<LogTopic> topics;
};

// Intermediate state passed through the three RecordedSession build phases:
// log ingest -> replayed timeline synthesis -> completeness/refusal analysis.
struct SessionBuildState {
  std::uint64_t session_id{0};
  MonotonicTime start;
  MonotonicTime end;
  MonotonicTime loop_start;
  MonotonicTime run_start;
  MonotonicTime loop_end;
  std::string run_start_refused_log;
  std::string run_start_refused_reason;
  std::string run_start_capped_log;
  std::string run_start_capped_base_log;
  std::string run_start_capped_reason;
  std::vector<RecordedTopic> topics;
  std::vector<RecordedMessage> messages;
  std::vector<RecordedFiring> firings;
  std::vector<RecordedDrain> drains;
  std::vector<std::byte> bytes;

  std::map<std::pair<std::uint32_t, std::uint64_t>, std::size_t> seen;
  std::map<std::pair<std::uint32_t, std::uint64_t>, std::size_t> own_seen;
  std::vector<RecordedMessage> own;
  std::vector<std::int64_t> own_publish_ns;
  std::map<std::string, std::pair<MonotonicTime, std::vector<OwnDispatch>>>
      own_runs;
  std::vector<bool> watched_by_replayed;

  std::optional<std::pair<MonotonicTime, MonotonicTime>> replayed_run;
  std::optional<MonotonicTime> replayed_end;
  std::string replayed_run_log;
  std::string replayed_run_first_read;
  std::string replayed_run_skipped_incomplete;
  bool replayed_run_fired{false};
  std::string replayed_run_broken;
  std::optional<MonotonicTime> replayed_run_dispatch;
  std::optional<MonotonicTime> replayed_run_loss;
  bool replayed_run_timed{false};
  bool replayed_run_from_head{true};

  std::vector<ReadLog> logs;
  bool has_unconsumed_incomplete{false};
};

// Phase 1 (input_replay.cc): reads every `.tlog` file, verifies session/schema
// and segment continuity, collects messages/dispatches/damage, and resolves
// the replayed program's first-run start/end bounds.
void IngestSessionLogs(const std::string& path, std::string_view replayed,
                       const std::vector<std::string>& log_paths,
                       SessionBuildState& state);

// Phase 2 (input_replay_analysis.cc): cross-checks `own` against `seen`,
// validates cross-run sequence monotonicity, and synthesizes `drains` and
// `firings` for the replayed program.
void BuildReplayedTimeline(std::string_view replayed, SessionBuildState& state);

// Phase 3 (input_replay_analysis.cc): loads `manifest.json`, evaluates
// writer-completeness, sets per-topic gaps/refusals/caps and run-start
// refusals, counts messages, and sorts messages into feed order.
void EvaluateSessionCompleteness(const std::vector<std::string>& log_paths,
                                 SessionBuildState& state);

}  // namespace talos::event::detail
