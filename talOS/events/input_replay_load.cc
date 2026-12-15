#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "talOS/events/input_replay.h"
#include "talOS/events/input_replay_internal.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/manifest.h"

namespace talos::event::detail {

namespace {

// Carried per-file state propagated into the next contiguous segment of the
// same base log so damage bounds, open stretches, monotonic sequence
// watermarks, and timer schedules remain seamless across segment boundaries.
struct Carried {
  MonotonicTime origin;
  std::optional<std::int64_t> last_now;
  std::vector<std::optional<std::int64_t>> last_receipt;
  std::vector<std::optional<std::uint64_t>> last_sequence;
  std::vector<std::optional<std::uint64_t>> last_monotonic_seq;
  std::vector<std::optional<OpenStretch>> open_stretches;
  std::optional<MonotonicTime> gap_start;
  std::vector<std::optional<std::int64_t>> timer_offset;
  std::vector<TimerState> timer_state;
  bool timer_state_uncertain{false};
};

struct ContinuityCheck {
  bool header_continues{false};
  std::string segment_refusal;
  bool head_missing_only{false};
};

ContinuityCheck CheckHeaderContinuity(const LogContinuity& cont,
                                      const std::string& base_log,
                                      std::uint64_t place,
                                      const log::LogReader& reader) {
  ContinuityCheck out;
  if (!cont.has_readable) {
    if (!cont.skipped_incomplete.empty()) {
      out.segment_refusal = "its earlier segment " + cont.skipped_incomplete +
                            " of " + base_log +
                            " could not be read (its header is incomplete)";
    } else if (place != 0 && place != kActiveFilePlace) {
      out.segment_refusal = "its first segment " +
                            log::LogSegmentPath(base_log, 0) + " of " +
                            base_log + " is missing";
      out.head_missing_only = true;
    }
    return out;
  }
  if (!cont.skipped_incomplete.empty()) {
    out.segment_refusal = "segment " + cont.skipped_incomplete + " of " +
                          base_log +
                          " before it could not be read (its header is "
                          "incomplete)";
  } else if (place != kActiveFilePlace && place != cont.prev_place + 1) {
    out.segment_refusal = "segment " +
                          log::LogSegmentPath(base_log, cont.prev_place + 1) +
                          " of " + base_log + " before it is missing";
  } else if (reader.start_time() != cont.prev_origin ||
             reader.manifest().size() != cont.prev_manifest_size) {
    out.segment_refusal = "it does not continue " + cont.prev_read + " in " +
                          base_log + " (different origin or manifest)";
  } else if (cont.prev_truncated) {
    out.segment_refusal = "segment " + cont.prev_read + " of " + base_log +
                          " before it ended with a damaged tail";
  } else {
    out.header_continues = true;
  }
  return out;
}

// Registers every timer, sender, and watcher from `reader`'s manifest into
// session-wide topic tables and per-file source maps, returning true if any
// timer was armed at registration time.
bool RegisterManifestSources(
    const log::LogReader& reader, bool own_log,
    std::map<std::string, std::uint32_t, std::less<>>& topic_index,
    std::vector<bool>& by_writer, FileIngestState& file,
    std::vector<LogTopic>& recorded, SessionBuildState& state) {
  bool timed = false;
  std::map<std::string_view, std::uint16_t> watchers_of_topic;
  for (const Registration& registration : reader.manifest()) {
    if (registration.kind == SourceKind::TIMER &&
        registration.id < file.timer_offset.size()) {
      file.timer_state[registration.id] =
          TimerState{.armed = registration.armed,
                     .offset_ns = registration.offset_ns,
                     .period_ns = registration.period_ns};
      if (registration.armed) {
        file.timer_offset[registration.id] = registration.offset_ns;
        timed = true;
      }
    }
    if (registration.kind != SourceKind::SENDER &&
        registration.kind != SourceKind::WATCHER) {
      continue;
    }
    const bool writer = registration.kind == SourceKind::SENDER;
    auto [it, inserted] = topic_index.try_emplace(
        registration.name, static_cast<std::uint32_t>(state.topics.size()));
    if (inserted) {
      state.topics.push_back({registration.name, registration.message_bytes,
                              registration.schema, reader.process_name(), 0});
      by_writer.push_back(writer);
      state.watched_by_replayed.push_back(false);
    } else {
      RecordedTopic& topic = state.topics[it->second];
      if (!(topic.schema == registration.schema) ||
          topic.message_bytes != registration.message_bytes) {
        throw std::runtime_error(
            "the session records topic '" + registration.name + "' as " +
            Shape(topic.schema, topic.message_bytes) + " (" +
            topic.recorded_by + ") and as " +
            Shape(registration.schema, registration.message_bytes) + " (" +
            reader.process_name() + ")");
      }
      if (writer && !by_writer[it->second]) {
        topic.recorded_by = reader.process_name();
        by_writer[it->second] = true;
      }
    }
    if (own_log && !writer) {
      state.watched_by_replayed[it->second] = true;
    }
    if (registration.id < file.topic_of.size()) {
      file.topic_of[registration.id] = it->second;
      if (!writer) {
        file.watcher_of[registration.id] =
            watchers_of_topic[registration.name]++;
      }
    }
    recorded.push_back(LogTopic{.topic = it->second,
                                .writer = writer,
                                .watched_by_replayed = own_log && !writer});
  }
  return timed;
}

// Per-session tracking of the replayed program's first run across its segments.
struct ReplayedRunTracker {
  std::set<std::string> logs;
  std::string file;
  std::optional<std::uint64_t> first_dispatch_index;
  std::vector<TimerState> timers;
  bool timers_uncertain{false};
  std::optional<MonotonicTime> last_event;
};

void UpdateReplayedRun(const log::LogReader& reader,
                       const FileIngestState& file,
                       const std::string& skipped_incomplete_before, bool timed,
                       const Carried* continued, SessionBuildState& state,
                       ReplayedRunTracker& tracker) {
  if (!state.replayed_run || reader.start_time() < state.replayed_run->first) {
    state.replayed_run.emplace(
        reader.start_time(),
        std::max(reader.start_time(),
                 file.run_start.value_or(reader.start_time())));
    state.replayed_run_log = file.base_log;
    state.replayed_run_first_read = file.log_path;
    state.replayed_run_skipped_incomplete = skipped_incomplete_before;
    tracker.file = file.log_path;
    state.replayed_run_fired = file.run_start.has_value();
    state.replayed_run_broken.clear();
    tracker.first_dispatch_index = file.first_file_dispatch;
    state.replayed_run_dispatch = file.first_dispatch;
    state.replayed_run_loss = file.gap_start;
    state.replayed_run_timed = timed;
    tracker.timers = file.timer_state;
    tracker.timers_uncertain = file.timer_state_uncertain;
    tracker.last_event = file.last_event;
    return;
  }
  if (reader.start_time() != state.replayed_run->first ||
      file.base_log != state.replayed_run_log) {
    return;
  }
  tracker.timers = file.timer_state;
  tracker.timers_uncertain = tracker.timers_uncertain ||
                             file.timer_state_uncertain ||
                             continued == nullptr || !file.next_segment;
  if (file.last_event) {
    tracker.last_event = tracker.last_event
                             ? std::max(*tracker.last_event, *file.last_event)
                             : *file.last_event;
  }
  if (state.replayed_run_fired) {
    return;
  }
  if (continued == nullptr || !file.next_segment) {
    if (state.replayed_run_broken.empty()) {
      state.replayed_run_broken = file.log_path;
    }
  } else if (state.replayed_run_broken.empty()) {
    if (!state.replayed_run_dispatch) {
      state.replayed_run_dispatch = file.first_dispatch;
    }
    state.replayed_run_loss = file.gap_start;
    if (file.run_start) {
      state.replayed_run->second =
          std::max(reader.start_time(), *file.run_start);
      tracker.file = file.log_path;
      state.replayed_run_fired = true;
    }
  }
}

// Clamps `replayed_end` to 1 ns before the earliest unfired armed timer
// deadline strictly after the last recorded TIMER/MESSAGE dispatch on a single
// clean run, avoiding fabricated firings on a late EXIT or an offset-0 timer
// whose only dispatch record is EXIT.
void ClampSingleRunEnd(const SessionBuildState& state,
                       const std::vector<TimerState>& timers,
                       bool timers_uncertain,
                       const std::optional<MonotonicTime>& last_event,
                       std::size_t replayed_log_count,
                       std::optional<MonotonicTime>& replayed_end) {
  if (!state.replayed_run || !replayed_end || replayed_log_count != 1 ||
      timers_uncertain) {
    return;
  }
  std::optional<MonotonicTime> earliest_unfired;
  for (const TimerState& timer : timers) {
    if (!timer.armed) {
      continue;
    }
    if (!state.replayed_run_from_head && !timer.deadline_ns.has_value() &&
        state.replayed_run_fired) {
      continue;
    }
    const MonotonicTime deadline =
        timer.deadline_ns.has_value()
            ? MonotonicTime::from_nanos(*timer.deadline_ns)
            : MonotonicTime::from_nanos(SaturatingAdd(
                  state.replayed_run->second.nanos(), timer.offset_ns));
    if (!last_event.has_value() || deadline > *last_event) {
      earliest_unfired =
          std::min(earliest_unfired.value_or(deadline), deadline);
    }
  }
  if (earliest_unfired && *earliest_unfired <= *replayed_end) {
    replayed_end =
        MonotonicTime::from_nanos(SaturatingSub(earliest_unfired->nanos(), 1));
  }
}

}  // namespace

std::pair<std::string, std::uint64_t> LogAndPlace(const std::string& file) {
  constexpr std::string_view kExtension = ".tlog";
  constexpr std::string_view kSegment = ".segment";
  std::string_view stem = file;
  if (!stem.ends_with(kExtension)) {
    return {file, kActiveFilePlace};
  }
  stem.remove_suffix(kExtension.size());
  std::size_t digits = 0;
  while (digits < stem.size() && std::isdigit(static_cast<unsigned char>(
                                     stem[stem.size() - 1 - digits])) != 0) {
    ++digits;
  }
  if (digits == 0) {
    return {file, kActiveFilePlace};
  }
  std::uint64_t k = 0;
  const char* const end = stem.data() + stem.size();
  if (const auto [at, error] = std::from_chars(end - digits, end, k);
      error != std::errc{} || at != end) {
    return {file, kActiveFilePlace};
  }
  stem.remove_suffix(digits);
  if (!stem.ends_with(kSegment)) {
    return {file, kActiveFilePlace};
  }
  stem.remove_suffix(kSegment.size());
  return {std::string{stem} + std::string{kExtension}, k};
}

std::string LogOfFile(const std::string& file) {
  return LogAndPlace(file).first;
}

std::vector<std::string> SessionFiles(const std::string& path) {
  std::error_code ec;
  if (std::filesystem::is_directory(path, ec)) {
    std::vector<std::string> files = log::FindLogFiles(path);
    std::ranges::stable_sort(files, {}, LogAndPlace);
    return files;
  }
  // LogSegmentFiles names a segment by its directory, "." for a bare name.
  std::filesystem::path file = std::filesystem::path{path}.lexically_normal();
  if (!file.has_parent_path()) {
    file = std::filesystem::path{"."} / file;
  }
  std::vector<std::string> files =
      log::LogSegmentFiles(LogOfFile(file.string()));
  if (std::find(files.begin(), files.end(), file.string()) == files.end()) {
    return {path};
  }
  return files;
}

void IngestSessionLogs(const std::string& path, std::string_view replayed,
                       const std::vector<std::string>& log_paths,
                       SessionBuildState& state) {
  std::map<std::string, std::uint32_t, std::less<>> topic_index;
  std::vector<bool> by_writer;
  ReplayedRunTracker tracker;
  std::map<std::string, Carried> carried;
  std::map<std::string, LogContinuity> log_continuity;
  bool first = true;

  for (const std::string& log_path : log_paths) {
    const auto [base_log, place] = LogAndPlace(log_path);
    LogContinuity& cont = log_continuity[base_log];

    std::optional<log::LogReader> opened;
    try {
      opened.emplace(log_path);
    } catch (const log::IncompleteLogHeader& e) {
      std::cerr << "warning: skipping " << log_path << ": " << e.what() << "\n";
      if (cont.skipped_incomplete.empty()) {
        cont.skipped_incomplete = log_path;
      }
      continue;
    }
    log::LogReader& reader = *opened;
    if (first) {
      state.session_id = reader.session_id();
      state.start = reader.start_time();
      state.end = reader.start_time();
      first = false;
    } else if (reader.session_id() != state.session_id) {
      throw std::runtime_error(log_path + " is from session " +
                               std::to_string(reader.session_id()) + ", not " +
                               std::to_string(state.session_id));
    }
    state.start = std::min(state.start, reader.start_time());
    state.end = std::max(state.end, reader.start_time());

    const bool own_log = !replayed.empty() && reader.process_name() == replayed;
    if (own_log) {
      tracker.logs.insert(base_log);
    }
    std::vector<OwnDispatch>* own_run =
        own_log ? &state.own_runs
                       .try_emplace(base_log, reader.start_time(),
                                    std::vector<OwnDispatch>{})
                       .first->second.second
                : nullptr;

    const std::size_t manifest_size = reader.manifest().size();
    FileIngestState file{
        .log_path = log_path,
        .base_log = base_log,
        .place = place,
        .own_log = own_log,
        .own_run = own_run,
        .topic_of = std::vector<std::uint32_t>(manifest_size, kNoTopic),
        .watcher_of = std::vector<std::uint16_t>(manifest_size, 0),
        .timer_offset = std::vector<std::optional<std::int64_t>>(manifest_size),
        .timer_state = std::vector<TimerState>(manifest_size),
        .last_receipt = std::vector<std::optional<std::int64_t>>(manifest_size),
        .last_sequence =
            std::vector<std::optional<std::uint64_t>>(manifest_size),
        .last_monotonic_seq =
            std::vector<std::optional<std::uint64_t>>(manifest_size),
        .open = std::vector<std::optional<OpenStretch>>(manifest_size),
        .last_sent_seq =
            std::vector<std::optional<std::uint64_t>>(manifest_size),
        .read = ReadLog{.path = log_path},
    };

    const std::string skipped_incomplete_before = cont.skipped_incomplete;
    ContinuityCheck check =
        CheckHeaderContinuity(cont, base_log, place, reader);
    file.header_continues = check.header_continues;
    file.segment_refusal = std::move(check.segment_refusal);
    file.head_missing_only = check.head_missing_only;
    cont.skipped_incomplete.clear();

    const Carried* continued = nullptr;
    if (file.header_continues && file.segment_refusal.empty()) {
      const auto previous = carried.find(cont.prev_read);
      if (previous != carried.end()) {
        continued = &previous->second;
        file.next_segment = true;
        file.last_now = continued->last_now;
        file.last_receipt = continued->last_receipt;
        file.last_sequence = continued->last_sequence;
        file.last_monotonic_seq = continued->last_monotonic_seq;
        file.open = continued->open_stretches;
        file.gap_start = continued->gap_start;
      }
    }

    std::vector<LogTopic> recorded;
    const bool timed = RegisterManifestSources(
        reader, own_log, topic_index, by_writer, file, recorded, state);
    if (continued != nullptr) {
      file.timer_offset = continued->timer_offset;
      file.timer_state = continued->timer_state;
      file.timer_state_uncertain = continued->timer_state_uncertain;
    }
    file.last_dispatch =
        file.header_continues ? cont.prev_last_dispatch : std::nullopt;
    if (file.header_continues &&
        cont.prev_last_sent_seq.size() == file.last_sent_seq.size()) {
      file.last_sent_seq = cont.prev_last_sent_seq;
    }

    IngestLogFileRecords(reader, cont, file, state);

    if (const std::string damage = log::DescribeDamage(reader.damage());
        !damage.empty()) {
      std::cerr << "warning: damaged log " << log_path << ": " << damage
                << (reader.damage().spans != 0
                        ? "; a replay fed from it stops before a damaged "
                          "stretch, or is refused, unless the session's logs "
                          "hold every message the stretch could have lost\n"
                        : "; its intact records replay\n");
    }
    if (!cont.has_readable && place == 0 && !file.seen_record_in_file &&
        !file.seen_loss_in_file) {
      file.last_dispatch = 0;
    }
    cont.has_readable = true;
    cont.prev_read = log_path;
    cont.prev_place = place;
    cont.prev_origin = reader.start_time();
    cont.prev_manifest_size = manifest_size;
    cont.prev_truncated = reader.truncated();
    cont.prev_last_dispatch = file.last_dispatch;
    cont.prev_last_sent_seq = std::move(file.last_sent_seq);

    carried[log_path] =
        Carried{.origin = reader.start_time(),
                .last_now = file.last_now,
                .last_receipt = file.last_receipt,
                .last_sequence = file.last_sequence,
                .last_monotonic_seq = file.last_monotonic_seq,
                .open_stretches = file.open,
                .gap_start = file.gap_start,
                .timer_offset = file.timer_offset,
                .timer_state = file.timer_state,
                .timer_state_uncertain = file.timer_state_uncertain};
    file.read.gap = file.gap;
    file.read.truncated = reader.truncated();
    file.read.segment_refusal = std::move(file.segment_refusal);
    file.read.head_missing_only = file.head_missing_only;
    file.read.topics = std::move(recorded);
    state.logs.push_back(std::move(file.read));

    if (own_log) {
      UpdateReplayedRun(reader, file, skipped_incomplete_before, timed,
                        continued, state, tracker);
    }
  }

  if (state.replayed_run && state.replayed_run_timed &&
      !state.replayed_run_fired && !state.replayed_run_loss &&
      state.replayed_run_dispatch) {
    state.replayed_run->second =
        std::max(state.replayed_run->first, *state.replayed_run_dispatch);
  }
  if (state.replayed_run) {
    const std::vector<std::string> files =
        log::LogSegmentFiles(state.replayed_run_log);
    const bool starts_mid_run = tracker.first_dispatch_index.has_value() &&
                                *tracker.first_dispatch_index > 1;
    state.replayed_run_from_head =
        !starts_mid_run &&
        (LogAndPlace(state.replayed_run_first_read).second == 0 ||
         (files.size() == 1 && files.front() == state.replayed_run_first_read));
  }
  ClampSingleRunEnd(state, tracker.timers, tracker.timers_uncertain,
                    tracker.last_event, tracker.logs.size(),
                    state.replayed_end);
  if (first) {
    throw std::runtime_error("no readable .tlog files in " + path);
  }
  state.has_unconsumed_incomplete = std::any_of(
      log_continuity.begin(), log_continuity.end(), [](const auto& entry) {
        return !entry.second.skipped_incomplete.empty();
      });
}

}  // namespace talos::event::detail
