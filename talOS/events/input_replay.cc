#include "talOS/events/input_replay.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "talOS/events/context.h"
#include "talOS/events/input_replay_internal.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"

namespace talos::event {

namespace detail {

namespace {

constexpr std::uint64_t kActiveFilePlace =
    std::numeric_limits<std::uint64_t>::max();
constexpr std::uint32_t kNoTopic = 0xFFFFFFFF;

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

// Structural and record-level continuity across all files of one base log.
struct LogContinuity {
  std::string skipped_incomplete;
  bool has_readable{false};
  std::string prev_read;
  std::uint64_t prev_place{0};
  MonotonicTime prev_origin;
  std::size_t prev_manifest_size{0};
  bool prev_truncated{false};
  std::optional<std::uint64_t> prev_last_dispatch;
  std::vector<std::optional<std::uint64_t>> prev_last_sent_seq;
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

std::string Shape(const schema::Identity& schema, std::uint32_t bytes) {
  return schema::Describe(schema) + ", " + std::to_string(bytes) + " bytes";
}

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

std::int64_t SaturatingAdd(std::int64_t a, std::int64_t b) {
  constexpr std::int64_t kMax = std::numeric_limits<std::int64_t>::max();
  constexpr std::int64_t kMin = std::numeric_limits<std::int64_t>::min();
  if (b > 0 && a > kMax - b) {
    return kMax;
  }
  if (b < 0 && a < kMin - b) {
    return kMin;
  }
  return a + b;
}

std::int64_t SaturatingSub(std::int64_t a, std::int64_t b) {
  constexpr std::int64_t kMax = std::numeric_limits<std::int64_t>::max();
  constexpr std::int64_t kMin = std::numeric_limits<std::int64_t>::min();
  if (b < 0 && a > kMax + b) {
    return kMax;
  }
  if (b > 0 && a < kMin + b) {
    return kMin;
  }
  return a - b;
}

std::int64_t AdvanceDeadline(std::int64_t deadline_ns, std::int64_t period_ns,
                             std::uint64_t cycles) {
  const std::uint64_t steps = std::max<std::uint64_t>(cycles, 1);
  if (period_ns <= 0) {
    return deadline_ns;
  }
  constexpr std::int64_t kMaxNs = std::numeric_limits<std::int64_t>::max();
  const std::int64_t base = std::max<std::int64_t>(deadline_ns, 0);
  const auto max_steps =
      static_cast<std::uint64_t>((kMaxNs - base) / period_ns);
  if (steps > max_steps) {
    return kMaxNs;
  }
  return deadline_ns + period_ns * static_cast<std::int64_t>(steps);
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
  std::set<std::string> replayed_logs;
  std::string replayed_run_file;
  std::optional<std::uint64_t> replayed_run_first_dispatch_index;
  std::vector<TimerState> replayed_run_timers;
  bool replayed_run_timers_uncertain = false;
  std::optional<MonotonicTime> replayed_run_last_event;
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
      replayed_logs.insert(base_log);
    }
    std::vector<OwnDispatch>* own_run =
        own_log ? &state.own_runs
                       .try_emplace(base_log, reader.start_time(),
                                    std::vector<OwnDispatch>{})
                       .first->second.second
                : nullptr;

    std::vector<std::uint32_t> topic_of(reader.manifest().size(), kNoTopic);
    std::vector<std::uint16_t> watcher_of(reader.manifest().size(), 0);
    std::map<std::string_view, std::uint16_t> watchers_of_topic;
    std::vector<std::optional<std::int64_t>> timer_offset(
        reader.manifest().size());
    std::vector<TimerState> timer_state(reader.manifest().size());
    bool timer_state_uncertain = false;
    const auto forget_timer_state = [&] {
      timer_state_uncertain = true;
      for (TimerState& timer : timer_state) {
        timer.armed = false;
        timer.deadline_ns.reset();
      }
    };
    std::optional<MonotonicTime> run_start;
    bool timed = false;
    std::optional<MonotonicTime> first_dispatch;
    std::optional<MonotonicTime> last_event;
    std::vector<LogTopic> recorded;
    std::optional<MonotonicTime> gap;
    std::optional<MonotonicTime> gap_start;
    std::optional<std::int64_t> last_now;
    std::vector<std::optional<std::int64_t>> last_receipt(
        reader.manifest().size());
    std::vector<std::optional<std::uint64_t>> last_sequence(
        reader.manifest().size());
    std::vector<std::optional<std::uint64_t>> last_monotonic_seq(
        reader.manifest().size());
    std::vector<std::optional<OpenStretch>> open(reader.manifest().size());

    const std::string skipped_incomplete_before = cont.skipped_incomplete;
    ContinuityCheck check =
        CheckHeaderContinuity(cont, base_log, place, reader);
    const bool header_continues = check.header_continues;
    std::string segment_refusal = std::move(check.segment_refusal);
    bool head_missing_only = check.head_missing_only;
    cont.skipped_incomplete.clear();

    const Carried* continued = nullptr;
    bool next_segment = false;
    if (header_continues && segment_refusal.empty()) {
      const auto previous = carried.find(cont.prev_read);
      if (previous != carried.end()) {
        continued = &previous->second;
        next_segment = true;
        last_now = continued->last_now;
        last_receipt = continued->last_receipt;
        last_sequence = continued->last_sequence;
        last_monotonic_seq = continued->last_monotonic_seq;
        open = continued->open_stretches;
        gap_start = continued->gap_start;
      }
    }
    ReadLog read{.path = log_path};
    const auto drop_carried_open = [&] {
      for (auto& slot : open) {
        if (slot.has_value() && slot->log_idx != state.logs.size()) {
          slot.reset();
        }
      }
    };
    const auto close_open_stretch = [&](std::uint32_t source_id, bool is_sender,
                                        std::uint64_t seq) {
      if (source_id >= open.size() || !open[source_id].has_value()) {
        return;
      }
      const OpenStretch ref = *open[source_id];
      if (ref.log_idx != state.logs.size() && !segment_refusal.empty()) {
        return;
      }
      Stretch& s = ref.log_idx == state.logs.size()
                       ? read.damage[ref.stretch_idx]
                       : state.logs[ref.log_idx].damage[ref.stretch_idx];
      if (s.recoverable && s.is_sender == is_sender) {
        s.to = seq;
        open[source_id].reset();
      }
    };

    bool dispatched = false;
    std::size_t spans = 0;
    std::uint64_t record_end = 0;
    for (const Registration& registration : reader.manifest()) {
      if (registration.kind == SourceKind::TIMER &&
          registration.id < timer_offset.size()) {
        timer_state[registration.id] =
            TimerState{.armed = registration.armed,
                       .offset_ns = registration.offset_ns,
                       .period_ns = registration.period_ns};
        if (registration.armed) {
          timer_offset[registration.id] = registration.offset_ns;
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
      if (registration.id < topic_of.size()) {
        topic_of[registration.id] = it->second;
        if (!writer) {
          watcher_of[registration.id] = watchers_of_topic[registration.name]++;
        }
      }
      recorded.push_back(LogTopic{.topic = it->second,
                                  .writer = writer,
                                  .watched_by_replayed = own_log && !writer});
    }
    if (continued != nullptr) {
      timer_offset = continued->timer_offset;
      timer_state = continued->timer_state;
      timer_state_uncertain = continued->timer_state_uncertain;
    }

    bool seen_loss_in_file = false;
    bool seen_record_in_file = false;
    std::optional<std::uint64_t> first_file_dispatch;
    std::optional<std::uint64_t> last_dispatch =
        header_continues ? cont.prev_last_dispatch : std::nullopt;
    std::vector<std::optional<std::uint64_t>> last_sent_seq(
        reader.manifest().size());
    if (header_continues &&
        cont.prev_last_sent_seq.size() == last_sent_seq.size()) {
      last_sent_seq = cont.prev_last_sent_seq;
    }
    std::vector<bool> checked_first_send(reader.manifest().size(), false);

    log::LogReader::Record record;
    while (reader.next(record)) {
      const log::RecordHeader& header = record.header;
      if (reader.damage().spans != spans) {
        seen_loss_in_file = true;
        if (own_log) {
          forget_timer_state();
        }
        const std::vector<std::optional<std::uint64_t>> prev_sent_seq =
            last_sent_seq;
        last_dispatch.reset();
        std::fill(last_sent_seq.begin(), last_sent_seq.end(), std::nullopt);
        const std::uint64_t offset =
            spans == 0 ? reader.damage().first_offset : record_end;
        spans = reader.damage().spans;
        const MonotonicTime since_last =
            last_now
                ? MonotonicTime::from_nanos(*last_now)
                : std::min(MonotonicTime::from_nanos(0), reader.start_time());
        gap_start = std::min(gap_start.value_or(since_last), since_last);
        for (const Registration& source : reader.manifest()) {
          if (source.id >= topic_of.size() || topic_of[source.id] == kNoTopic ||
              open[source.id].has_value()) {
            continue;
          }
          Stretch lost{.topic = topic_of[source.id], .offset = offset};
          if (source.kind == SourceKind::SENDER) {
            lost.bound = since_last;
            lost.recoverable = true;
            lost.is_sender = true;
            lost.from = (source.id < prev_sent_seq.size() &&
                         prev_sent_seq[source.id].has_value())
                            ? *prev_sent_seq[source.id] + 1
                            : 0;
          } else if (!own_log) {
            if (last_receipt[source.id].has_value()) {
              lost.bound = MonotonicTime::from_nanos(*last_receipt[source.id]);
            }
            lost.recoverable = true;
            lost.is_sender = false;
            lost.from = last_sequence[source.id].has_value()
                            ? *last_sequence[source.id] + 1
                            : 0;
          }
          open[source.id] = OpenStretch{.log_idx = state.logs.size(),
                                        .stretch_idx = read.damage.size()};
          read.damage.push_back(lost);
        }
      }
      if (!seen_record_in_file) {
        seen_record_in_file = true;
        if (!seen_loss_in_file) {
          first_file_dispatch = header.dispatch_index;
          if (!cont.has_readable && place == kActiveFilePlace &&
              header.dispatch_index > 1 && segment_refusal.empty()) {
            segment_refusal = "its first dispatch is " +
                              std::to_string(header.dispatch_index) +
                              ", not 1: its first segment " +
                              log::LogSegmentPath(base_log, 0) + " of " +
                              base_log + " is missing";
            head_missing_only = true;
          } else if (header_continues && cont.prev_last_dispatch.has_value() &&
                     header.dispatch_index > *cont.prev_last_dispatch + 1) {
            next_segment = false;
            if (segment_refusal.empty()) {
              segment_refusal = "dispatch index jumps from " +
                                std::to_string(*cont.prev_last_dispatch) +
                                " in " + cont.prev_read + " to " +
                                std::to_string(header.dispatch_index) + " in " +
                                log_path + ": a segment of " + base_log +
                                " between them is missing";
            }
            drop_carried_open();
          }
        }
      }
      record_end =
          record.offset + sizeof(log::RecordHeader) + header.stored_bytes;
      last_now = header.now_ns;
      if (header.dispatch_index != 0) {
        dispatched = true;
      }
      state.end = std::max(state.end, MonotonicTime::from_nanos(header.now_ns));
      if (own_log) {
        state.replayed_end =
            std::max(state.replayed_end.value_or(reader.start_time()),
                     MonotonicTime::from_nanos(header.now_ns));
      }
      if (const auto marked = log::GapOf(header, record.payload)) {
        seen_loss_in_file = true;
        if (own_log) {
          forget_timer_state();
        }
        if (marked->detailed) {
          last_dispatch = marked->detail.last_dispatch_index;
        } else {
          last_dispatch.reset();
        }
        std::fill(last_sent_seq.begin(), last_sent_seq.end(), std::nullopt);
        const MonotonicTime start = MonotonicTime::from_nanos(marked->start_ns);
        gap = std::min(gap.value_or(start), start);
        gap_start = std::min(gap_start.value_or(start), start);
        continue;
      }
      last_dispatch = header.dispatch_index;
      const auto kind = static_cast<EventKind>(header.kind);
      if (kind == EventKind::EXIT) {
        read.exit = true;
      }
      if (own_run != nullptr && kind == EventKind::TIMER) {
        const std::int64_t period_ns =
            header.source_id < timer_state.size()
                ? timer_state[header.source_id].period_ns
                : 0;
        own_run->push_back(
            {.firing = true,
             .source = header.source_id,
             .event_time = MonotonicTime::from_nanos(header.event_time_ns),
             .coalesced_through = MonotonicTime::from_nanos(
                 header.sequence > 1
                     ? AdvanceDeadline(header.event_time_ns, period_ns,
                                       header.sequence - 1)
                     : header.event_time_ns)});
      }
      if (kind == EventKind::TIMER || kind == EventKind::MESSAGE) {
        const MonotonicTime event_time =
            MonotonicTime::from_nanos(header.event_time_ns);
        last_event =
            last_event ? std::max(*last_event, event_time) : event_time;
      }
      if (!first_dispatch && header.dispatch_index != 0 &&
          (kind == EventKind::TIMER || kind == EventKind::MESSAGE ||
           kind == EventKind::EXIT)) {
        first_dispatch = MonotonicTime::from_nanos(header.now_ns);
      }
      if (kind == EventKind::MESSAGE &&
          header.source_id < last_receipt.size()) {
        last_receipt[header.source_id] = header.publish_time_ns;
        last_sequence[header.source_id] = header.sequence;
      }
      if (own_log && header.source_id < timer_state.size()) {
        TimerState& timer = timer_state[header.source_id];
        if (kind == EventKind::ARM_TIMER) {
          timer.armed = true;
          timer.deadline_ns = header.event_time_ns;
          timer.period_ns = static_cast<std::int64_t>(header.sequence);
        } else if (kind == EventKind::DISARM_TIMER) {
          timer.armed = false;
          timer.deadline_ns.reset();
        } else if (kind == EventKind::TIMER) {
          if (timer.period_ns > 0) {
            timer.armed = true;
            timer.deadline_ns = AdvanceDeadline(
                header.event_time_ns, timer.period_ns, header.sequence);
          } else {
            timer.armed = false;
            timer.deadline_ns.reset();
          }
        }
      }
      if (own_log && !run_start && header.source_id < timer_offset.size()) {
        const std::optional<std::int64_t>& offset =
            timer_offset[header.source_id];
        if (kind == EventKind::ARM_TIMER || kind == EventKind::DISARM_TIMER) {
          timer_offset[header.source_id].reset();
        } else if (kind == EventKind::TIMER && offset.has_value()) {
          std::int64_t start_ns = SaturatingSub(header.event_time_ns, *offset);
          if (gap_start.has_value()) {
            start_ns =
                std::max(start_ns, SaturatingSub(gap_start->nanos(), *offset));
          }
          run_start = MonotonicTime::from_nanos(start_ns);
        }
      }

      const bool receipt = kind == EventKind::MESSAGE;
      const bool send = kind == EventKind::SEND && header.aux == 0;
      if (send && header.source_id < last_sent_seq.size()) {
        if (header_continues && !seen_loss_in_file &&
            !checked_first_send[header.source_id]) {
          checked_first_send[header.source_id] = true;
          if (cont.prev_last_sent_seq.size() == last_sent_seq.size() &&
              cont.prev_last_sent_seq[header.source_id].has_value() &&
              header.sequence >
                  *cont.prev_last_sent_seq[header.source_id] + 1) {
            next_segment = false;
            if (segment_refusal.empty()) {
              const std::string topic_name =
                  header.source_id < topic_of.size() &&
                          topic_of[header.source_id] != kNoTopic
                      ? state.topics[topic_of[header.source_id]].name
                      : std::to_string(header.source_id);
              segment_refusal =
                  "topic '" + topic_name + "' sequence jumps from " +
                  std::to_string(*cont.prev_last_sent_seq[header.source_id]) +
                  " in " + cont.prev_read + " to " +
                  std::to_string(header.sequence) + " in " + log_path +
                  ": a segment of " + base_log + " between them is missing";
            }
            drop_carried_open();
          }
        }
        last_sent_seq[header.source_id] = header.sequence;
      }
      if ((!receipt && !send) || header.source_id >= topic_of.size() ||
          topic_of[header.source_id] == kNoTopic) {
        continue;
      }
      const std::uint32_t topic = topic_of[header.source_id];
      if (record.payload.size() != state.topics[topic].message_bytes) {
        continue;
      }
      const auto same_payload = [&](const RecordedMessage& known) {
        const std::span<const std::byte> known_payload{
            state.bytes.data() + known.offset,
            state.topics[topic].message_bytes};
        return std::equal(record.payload.begin(), record.payload.end(),
                          known_payload.begin());
      };
      const auto conflicting_records = [&] {
        throw ReplayError(
            "conflicting records for topic '" + state.topics[topic].name +
            "' sequence " + std::to_string(header.sequence) + " in " +
            log_path +
            " (different publish time or payload; a segment may have been "
            "re-created outside a launcher session)");
      };
      if (header.source_id < last_monotonic_seq.size()) {
        if (last_monotonic_seq[header.source_id].has_value() &&
            header.sequence <= *last_monotonic_seq[header.source_id]) {
          throw ReplayError(
              "non-monotonic sequence on topic '" + state.topics[topic].name +
              "' in " + log_path + ": sequence " +
              std::to_string(header.sequence) + " after " +
              std::to_string(*last_monotonic_seq[header.source_id]) +
              " (a segment may have been re-created outside a launcher "
              "session)");
        }
        last_monotonic_seq[header.source_id] = header.sequence;
      }
      close_open_stretch(header.source_id, /*is_sender=*/send, header.sequence);
      if (own_log && receipt) {
        const auto [it, inserted] = state.own_seen.try_emplace(
            {topic, header.sequence}, state.own.size());
        if (!inserted) {
          const RecordedMessage& known = state.own[it->second];
          if (header.publish_time_ns != state.own_publish_ns[it->second] ||
              !same_payload(known)) {
            conflicting_records();
          }
          own_run->push_back(
              {.receipt = it->second,
               .source = header.source_id,
               .event_time = MonotonicTime::from_nanos(header.event_time_ns),
               .now = MonotonicTime::from_nanos(header.now_ns),
               .watcher = watcher_of[header.source_id],
               .dropped = header.aux});
          continue;
        }
        own_run->push_back(
            {.receipt = state.own.size(),
             .source = header.source_id,
             .event_time = MonotonicTime::from_nanos(header.event_time_ns),
             .now = MonotonicTime::from_nanos(header.now_ns),
             .watcher = watcher_of[header.source_id],
             .dropped = header.aux});
        state.own.push_back({.topic = topic,
                             .sequence = header.sequence,
                             .offset = state.bytes.size()});
        state.own_publish_ns.push_back(header.publish_time_ns);
        state.bytes.insert(state.bytes.end(), record.payload.begin(),
                           record.payload.end());
        continue;
      }
      // Constructor sends carry no clock (now_ns == 0) before the first
      // dispatch; the transport stamped them at the loop's origin.
      const bool before_first_dispatch = send && !dispatched &&
                                         header.dispatch_index == 0 &&
                                         header.now_ns == 0;
      const MonotonicTime time =
          before_first_dispatch
              ? reader.start_time()
              : MonotonicTime::from_nanos(header.publish_time_ns);
      const auto [it, inserted] = state.seen.try_emplace(
          {topic, header.sequence}, state.messages.size());
      if (!inserted) {
        const RecordedMessage& known = state.messages[it->second];
        if (time != known.time || !same_payload(known)) {
          conflicting_records();
        }
        continue;
      }
      state.messages.push_back(
          {time, time, topic, header.sequence, state.bytes.size()});
      state.bytes.insert(state.bytes.end(), record.payload.begin(),
                         record.payload.end());
    }

    if (const std::string damage = log::DescribeDamage(reader.damage());
        !damage.empty()) {
      std::cerr << "warning: damaged log " << log_path << ": " << damage
                << (reader.damage().spans != 0
                        ? "; a replay fed from it stops before a damaged "
                          "stretch, or is refused, unless the session's logs "
                          "hold every message the stretch could have lost\n"
                        : "; its intact records replay\n");
    }
    if (!cont.has_readable && place == 0 && !seen_record_in_file &&
        !seen_loss_in_file) {
      last_dispatch = 0;
    }
    cont.has_readable = true;
    cont.prev_read = log_path;
    cont.prev_place = place;
    cont.prev_origin = reader.start_time();
    cont.prev_manifest_size = reader.manifest().size();
    cont.prev_truncated = reader.truncated();
    cont.prev_last_dispatch = last_dispatch;
    cont.prev_last_sent_seq = std::move(last_sent_seq);

    carried[log_path] = Carried{.origin = reader.start_time(),
                                .last_now = last_now,
                                .last_receipt = last_receipt,
                                .last_sequence = last_sequence,
                                .last_monotonic_seq = last_monotonic_seq,
                                .open_stretches = open,
                                .gap_start = gap_start,
                                .timer_offset = timer_offset,
                                .timer_state = timer_state,
                                .timer_state_uncertain = timer_state_uncertain};
    read.gap = gap;
    read.truncated = reader.truncated();
    read.segment_refusal = std::move(segment_refusal);
    read.head_missing_only = head_missing_only;
    read.topics = std::move(recorded);
    state.logs.push_back(std::move(read));

    if (own_log && (!state.replayed_run ||
                    reader.start_time() < state.replayed_run->first)) {
      state.replayed_run.emplace(
          reader.start_time(),
          std::max(reader.start_time(),
                   run_start.value_or(reader.start_time())));
      state.replayed_run_log = base_log;
      state.replayed_run_first_read = log_path;
      state.replayed_run_skipped_incomplete = skipped_incomplete_before;
      replayed_run_file = log_path;
      state.replayed_run_fired = run_start.has_value();
      state.replayed_run_broken.clear();
      replayed_run_first_dispatch_index = first_file_dispatch;
      state.replayed_run_dispatch = first_dispatch;
      state.replayed_run_loss = gap_start;
      state.replayed_run_timed = timed;
      replayed_run_timers = timer_state;
      replayed_run_timers_uncertain = timer_state_uncertain;
      replayed_run_last_event = last_event;
    } else if (own_log && state.replayed_run &&
               reader.start_time() == state.replayed_run->first &&
               base_log == state.replayed_run_log) {
      replayed_run_timers = timer_state;
      replayed_run_timers_uncertain = replayed_run_timers_uncertain ||
                                      timer_state_uncertain ||
                                      continued == nullptr || !next_segment;
      if (last_event) {
        replayed_run_last_event =
            replayed_run_last_event
                ? std::max(*replayed_run_last_event, *last_event)
                : *last_event;
      }
      if (!state.replayed_run_fired) {
        if (continued == nullptr || !next_segment) {
          if (state.replayed_run_broken.empty()) {
            state.replayed_run_broken = log_path;
          }
        } else if (state.replayed_run_broken.empty()) {
          if (!state.replayed_run_dispatch) {
            state.replayed_run_dispatch = first_dispatch;
          }
          state.replayed_run_loss = gap_start;
          if (run_start) {
            state.replayed_run->second =
                std::max(reader.start_time(), *run_start);
            replayed_run_file = log_path;
            state.replayed_run_fired = true;
          }
        }
      }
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
    const bool starts_mid_run = replayed_run_first_dispatch_index.has_value() &&
                                *replayed_run_first_dispatch_index > 1;
    state.replayed_run_from_head =
        !starts_mid_run &&
        (LogAndPlace(state.replayed_run_first_read).second == 0 ||
         (files.size() == 1 && files.front() == state.replayed_run_first_read));
  }
  ClampSingleRunEnd(state, replayed_run_timers, replayed_run_timers_uncertain,
                    replayed_run_last_event, replayed_logs.size(),
                    state.replayed_end);
  if (first) {
    throw std::runtime_error("no readable .tlog files in " + path);
  }
  state.has_unconsumed_incomplete = std::any_of(
      log_continuity.begin(), log_continuity.end(), [](const auto& entry) {
        return !entry.second.skipped_incomplete.empty();
      });
}

}  // namespace detail

RecordedSession::RecordedSession(const std::string& path,
                                 std::string_view replayed,
                                 InputReplayOptions options)
    : allow_capped_{options.allow_capped},
      log_paths_{detail::SessionFiles(path)} {
  if (log_paths_.empty()) {
    throw std::runtime_error("no .tlog files in " + path);
  }

  detail::SessionBuildState state;
  detail::IngestSessionLogs(path, replayed, log_paths_, state);
  detail::BuildReplayedTimeline(replayed, state);
  detail::EvaluateSessionCompleteness(log_paths_, state);

  session_id_ = state.session_id;
  start_ = state.start;
  end_ = state.end;
  loop_start_ = state.loop_start;
  run_start_ = state.run_start;
  loop_end_ = state.loop_end;
  run_start_refused_log_ = std::move(state.run_start_refused_log);
  run_start_refused_reason_ = std::move(state.run_start_refused_reason);
  run_start_capped_log_ = std::move(state.run_start_capped_log);
  run_start_capped_base_log_ = std::move(state.run_start_capped_base_log);
  run_start_capped_reason_ = std::move(state.run_start_capped_reason);
  topics_ = std::move(state.topics);
  messages_ = std::move(state.messages);
  firings_ = std::move(state.firings);
  drains_ = std::move(state.drains);
  bytes_ = std::move(state.bytes);
}

const RecordedTopic* RecordedSession::find(std::string_view name) const {
  for (const RecordedTopic& topic : topics_) {
    if (topic.name == name) {
      return &topic;
    }
  }
  return nullptr;
}

const RecordedTopic* MatchRecordedTopic(const RecordedSession& session,
                                        const Registration& registration) {
  const RecordedTopic* topic = session.find(registration.name);
  if (topic == nullptr) {
    return nullptr;
  }
  if (!(topic->schema == registration.schema) ||
      topic->message_bytes != registration.message_bytes) {
    throw ReplayError(
        "topic '" + registration.name + "' was recorded as " +
        detail::Shape(topic->schema, topic->message_bytes) + " by " +
        topic->recorded_by + "; this program reads it as " +
        detail::Shape(registration.schema, registration.message_bytes));
  }
  return topic;
}

void WarnCappedReplay(const std::vector<std::string>& capped_logs) {
  if (capped_logs.empty()) {
    return;
  }
  std::cerr << "warning: --allow-capped-replay: replaying capped log"
            << (capped_logs.size() == 1 ? "" : "s") << " ";
  for (std::size_t i = 0; i < capped_logs.size(); ++i) {
    if (i > 0) {
      std::cerr << ", ";
    }
    std::cerr << capped_logs[i];
  }
  std::cerr << " from the start of the kept window; pre-window history was "
               "lost to the byte cap\n";
}

}  // namespace talos::event
