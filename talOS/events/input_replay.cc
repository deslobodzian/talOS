#include "talOS/events/input_replay.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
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

void ForgetTimerState(FileIngestState& file) {
  file.timer_state_uncertain = true;
  for (TimerState& timer : file.timer_state) {
    timer.armed = false;
    timer.deadline_ns.reset();
  }
}

void DropCarriedOpenStretches(FileIngestState& file,
                              std::size_t current_log_idx) {
  for (auto& slot : file.open) {
    if (slot.has_value() && slot->log_idx != current_log_idx) {
      slot.reset();
    }
  }
}

void CloseOpenStretch(FileIngestState& file, SessionBuildState& state,
                      std::uint32_t source_id, bool is_sender,
                      std::uint64_t seq) {
  if (source_id >= file.open.size()) {
    return;
  }
  const std::optional<OpenStretch>& open_slot = file.open[source_id];
  if (!open_slot.has_value()) {
    return;
  }
  const OpenStretch ref = *open_slot;
  if (ref.log_idx != state.logs.size() && !file.segment_refusal.empty()) {
    return;
  }
  Stretch& stretch = ref.log_idx == state.logs.size()
                         ? file.read.damage[ref.stretch_idx]
                         : state.logs[ref.log_idx].damage[ref.stretch_idx];
  if (stretch.recoverable && stretch.is_sender == is_sender) {
    stretch.to = seq;
    file.open[source_id].reset();
  }
}

void RecordDamageSpan(const log::LogReader& reader, std::uint64_t record_end,
                      std::size_t& spans, FileIngestState& file,
                      SessionBuildState& state) {
  file.seen_loss_in_file = true;
  if (file.own_log) {
    ForgetTimerState(file);
  }
  const std::vector<std::optional<std::uint64_t>> prev_sent_seq =
      file.last_sent_seq;
  file.last_dispatch.reset();
  std::fill(file.last_sent_seq.begin(), file.last_sent_seq.end(), std::nullopt);
  const std::uint64_t offset = reader.damage().last_offset;
  static_cast<void>(record_end);
  spans = reader.damage().spans;
  const MonotonicTime since_last =
      file.last_now
          ? MonotonicTime::from_nanos(*file.last_now)
          : std::min(MonotonicTime::from_nanos(0), reader.start_time());
  file.gap_start = std::min(file.gap_start.value_or(since_last), since_last);
  for (const Registration& source : reader.manifest()) {
    if (source.id >= file.topic_of.size() ||
        file.topic_of[source.id] == kNoTopic ||
        file.open[source.id].has_value()) {
      continue;
    }
    Stretch lost{.topic = file.topic_of[source.id], .offset = offset};
    if (source.kind == SourceKind::SENDER) {
      lost.bound = since_last;
      lost.recoverable = true;
      lost.is_sender = true;
      const std::optional<std::uint64_t> prev_seq =
          source.id < prev_sent_seq.size() ? prev_sent_seq[source.id]
                                           : std::nullopt;
      lost.from = prev_seq.has_value() ? *prev_seq + 1 : 0;
    } else if (!file.own_log) {
      const std::optional<std::int64_t> last_rcpt =
          file.last_receipt[source.id];
      if (last_rcpt.has_value()) {
        lost.bound = MonotonicTime::from_nanos(*last_rcpt);
      }
      lost.recoverable = true;
      lost.is_sender = false;
      const std::optional<std::uint64_t> last_seq =
          file.last_sequence[source.id];
      lost.from = last_seq.has_value() ? *last_seq + 1 : 0;
    }
    file.open[source.id] = OpenStretch{.log_idx = state.logs.size(),
                                       .stretch_idx = file.read.damage.size()};
    file.read.damage.push_back(lost);
  }
}

void CheckFirstRecordDispatch(const LogContinuity& cont,
                              std::uint64_t dispatch_index,
                              FileIngestState& file,
                              std::size_t current_log_idx) {
  file.seen_record_in_file = true;
  if (file.seen_loss_in_file) {
    return;
  }
  file.first_file_dispatch = dispatch_index;
  if (!cont.has_readable && file.place == kActiveFilePlace &&
      dispatch_index > 1 && file.segment_refusal.empty()) {
    file.segment_refusal =
        "its first dispatch is " + std::to_string(dispatch_index) +
        ", not 1: its first segment " + log::LogSegmentPath(file.base_log, 0) +
        " of " + file.base_log + " is missing";
    file.head_missing_only = true;
  } else if (file.header_continues && cont.prev_last_dispatch.has_value() &&
             dispatch_index > *cont.prev_last_dispatch + 1) {
    file.next_segment = false;
    if (file.segment_refusal.empty()) {
      file.segment_refusal =
          "dispatch index jumps from " +
          std::to_string(*cont.prev_last_dispatch) + " in " + cont.prev_read +
          " to " + std::to_string(dispatch_index) + " in " + file.log_path +
          ": a segment of " + file.base_log + " between them is missing";
    }
    DropCarriedOpenStretches(file, current_log_idx);
  }
}

void UpdateOwnTimerState(const log::RecordHeader& header, EventKind kind,
                         FileIngestState& file) {
  if (header.source_id < file.timer_state.size()) {
    TimerState& timer = file.timer_state[header.source_id];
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
        timer.deadline_ns = AdvanceDeadline(header.event_time_ns,
                                            timer.period_ns, header.sequence);
      } else {
        timer.armed = false;
        timer.deadline_ns.reset();
      }
    }
  }
  if (!file.run_start && header.source_id < file.timer_offset.size()) {
    const std::optional<std::int64_t>& offset =
        file.timer_offset[header.source_id];
    if (kind == EventKind::ARM_TIMER || kind == EventKind::DISARM_TIMER) {
      file.timer_offset[header.source_id].reset();
    } else if (kind == EventKind::TIMER && offset.has_value()) {
      std::int64_t start_ns = SaturatingSub(header.event_time_ns, *offset);
      if (file.gap_start.has_value()) {
        start_ns =
            std::max(start_ns, SaturatingSub(file.gap_start->nanos(), *offset));
      }
      file.run_start = MonotonicTime::from_nanos(start_ns);
    }
  }
}

void CheckSendSequenceContinuity(const LogContinuity& cont,
                                 const log::RecordHeader& header,
                                 std::vector<bool>& checked_first_send,
                                 FileIngestState& file,
                                 const SessionBuildState& state) {
  if (file.header_continues && !file.seen_loss_in_file &&
      !checked_first_send[header.source_id]) {
    checked_first_send[header.source_id] = true;
    const std::optional<std::uint64_t> prev_sent =
        cont.prev_last_sent_seq.size() == file.last_sent_seq.size()
            ? cont.prev_last_sent_seq[header.source_id]
            : std::nullopt;
    if (prev_sent.has_value() && header.sequence > *prev_sent + 1) {
      file.next_segment = false;
      if (file.segment_refusal.empty()) {
        const std::string topic_name =
            header.source_id < file.topic_of.size() &&
                    file.topic_of[header.source_id] != kNoTopic
                ? state.topics[file.topic_of[header.source_id]].name
                : std::to_string(header.source_id);
        file.segment_refusal =
            "topic '" + topic_name + "' sequence jumps from " +
            std::to_string(*prev_sent) + " in " + cont.prev_read + " to " +
            std::to_string(header.sequence) + " in " + file.log_path +
            ": a segment of " + file.base_log + " between them is missing";
      }
      DropCarriedOpenStretches(file, state.logs.size());
    }
  }
  file.last_sent_seq[header.source_id] = header.sequence;
}

void RecordMessagePayload(const log::LogReader& reader,
                          const log::LogReader::Record& record, bool receipt,
                          bool send, bool dispatched, FileIngestState& file,
                          SessionBuildState& state) {
  const log::RecordHeader& header = record.header;
  const std::uint32_t topic = file.topic_of[header.source_id];
  if (record.payload.size() != state.topics[topic].message_bytes) {
    return;
  }
  const auto same_payload = [&](const RecordedMessage& known) {
    const std::span<const std::byte> known_payload{
        state.bytes.data() + known.offset, state.topics[topic].message_bytes};
    return std::equal(record.payload.begin(), record.payload.end(),
                      known_payload.begin());
  };
  const auto conflicting_records = [&] {
    throw ReplayError(
        "conflicting records for topic '" + state.topics[topic].name +
        "' sequence " + std::to_string(header.sequence) + " in " +
        file.log_path +
        " (different publish time or payload; a segment may have been "
        "re-created outside a launcher session)");
  };
  if (header.source_id < file.last_monotonic_seq.size()) {
    const std::optional<std::uint64_t> prev_mono =
        file.last_monotonic_seq[header.source_id];
    if (prev_mono.has_value() && header.sequence <= *prev_mono) {
      throw ReplayError(
          "non-monotonic sequence on topic '" + state.topics[topic].name +
          "' in " + file.log_path + ": sequence " +
          std::to_string(header.sequence) + " after " +
          std::to_string(*prev_mono) +
          " (a segment may have been re-created outside a launcher session)");
    }
    file.last_monotonic_seq[header.source_id] = header.sequence;
  }
  CloseOpenStretch(file, state, header.source_id, /*is_sender=*/send,
                   header.sequence);
  if (file.own_log && receipt) {
    const auto [it, inserted] =
        state.own_seen.try_emplace({topic, header.sequence}, state.own.size());
    if (!inserted) {
      const RecordedMessage& known = state.own[it->second];
      if (header.publish_time_ns != state.own_publish_ns[it->second] ||
          !same_payload(known)) {
        conflicting_records();
      }
      file.own_run->push_back(
          {.receipt = it->second,
           .source = header.source_id,
           .event_time = MonotonicTime::from_nanos(header.event_time_ns),
           .now = MonotonicTime::from_nanos(header.now_ns),
           .watcher = file.watcher_of[header.source_id],
           .dropped = header.aux});
      return;
    }
    file.own_run->push_back(
        {.receipt = state.own.size(),
         .source = header.source_id,
         .event_time = MonotonicTime::from_nanos(header.event_time_ns),
         .now = MonotonicTime::from_nanos(header.now_ns),
         .watcher = file.watcher_of[header.source_id],
         .dropped = header.aux});
    state.own.push_back({.topic = topic,
                         .sequence = header.sequence,
                         .offset = state.bytes.size()});
    state.own_publish_ns.push_back(header.publish_time_ns);
    state.bytes.insert(state.bytes.end(), record.payload.begin(),
                       record.payload.end());
    return;
  }
  // Constructor sends carry no clock (now_ns == 0) before the first dispatch;
  // the transport stamped them at the loop's origin.
  const bool before_first_dispatch =
      send && !dispatched && header.dispatch_index == 0 && header.now_ns == 0;
  const MonotonicTime time =
      before_first_dispatch ? reader.start_time()
                            : MonotonicTime::from_nanos(header.publish_time_ns);
  const auto [it, inserted] =
      state.seen.try_emplace({topic, header.sequence}, state.messages.size());
  if (!inserted) {
    const RecordedMessage& known = state.messages[it->second];
    if (time != known.time || !same_payload(known)) {
      conflicting_records();
    }
    return;
  }
  state.messages.push_back(
      {time, time, topic, header.sequence, state.bytes.size()});
  state.bytes.insert(state.bytes.end(), record.payload.begin(),
                     record.payload.end());
}

}  // namespace

std::string Shape(const schema::Identity& schema, std::uint32_t bytes) {
  return schema::Describe(schema) + ", " + std::to_string(bytes) + " bytes";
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

void IngestLogFileRecords(log::LogReader& reader, const LogContinuity& cont,
                          FileIngestState& file, SessionBuildState& state) {
  bool dispatched = false;
  std::size_t spans = 0;
  std::uint64_t record_end = 0;
  std::vector<bool> checked_first_send(reader.manifest().size(), false);

  log::LogReader::Record record;
  while (reader.next(record)) {
    const log::RecordHeader& header = record.header;
    if (reader.damage().spans != spans) {
      RecordDamageSpan(reader, record_end, spans, file, state);
    }
    if (!file.seen_record_in_file) {
      CheckFirstRecordDispatch(cont, header.dispatch_index, file,
                               state.logs.size());
    }
    record_end =
        record.offset + sizeof(log::RecordHeader) + header.stored_bytes;
    file.last_now = header.now_ns;
    if (header.dispatch_index != 0) {
      dispatched = true;
    }
    state.end = std::max(state.end, MonotonicTime::from_nanos(header.now_ns));
    if (file.own_log) {
      state.replayed_end =
          std::max(state.replayed_end.value_or(reader.start_time()),
                   MonotonicTime::from_nanos(header.now_ns));
    }
    if (const auto marked = log::GapOf(header, record.payload)) {
      file.seen_loss_in_file = true;
      if (file.own_log) {
        ForgetTimerState(file);
      }
      if (marked->detailed) {
        file.last_dispatch = marked->detail.last_dispatch_index;
      } else {
        file.last_dispatch.reset();
      }
      std::fill(file.last_sent_seq.begin(), file.last_sent_seq.end(),
                std::nullopt);
      const MonotonicTime start = MonotonicTime::from_nanos(marked->start_ns);
      file.gap = std::min(file.gap.value_or(start), start);
      file.gap_start = std::min(file.gap_start.value_or(start), start);
      continue;
    }
    file.last_dispatch = header.dispatch_index;
    const auto kind = static_cast<EventKind>(header.kind);
    if (kind == EventKind::EXIT) {
      file.read.exit = true;
    }
    if (file.own_run != nullptr && kind == EventKind::TIMER) {
      const std::int64_t period_ns =
          header.source_id < file.timer_state.size()
              ? file.timer_state[header.source_id].period_ns
              : 0;
      file.own_run->push_back(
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
      file.last_event =
          file.last_event ? std::max(*file.last_event, event_time) : event_time;
    }
    if (!file.first_dispatch && header.dispatch_index != 0 &&
        (kind == EventKind::TIMER || kind == EventKind::MESSAGE ||
         kind == EventKind::EXIT)) {
      file.first_dispatch = MonotonicTime::from_nanos(header.now_ns);
    }
    if (kind == EventKind::MESSAGE &&
        header.source_id < file.last_receipt.size()) {
      file.last_receipt[header.source_id] = header.publish_time_ns;
      file.last_sequence[header.source_id] = header.sequence;
    }
    if (file.own_log) {
      UpdateOwnTimerState(header, kind, file);
    }

    const bool receipt = kind == EventKind::MESSAGE;
    const bool send = kind == EventKind::SEND && header.aux == 0;
    if (send && header.source_id < file.last_sent_seq.size()) {
      CheckSendSequenceContinuity(cont, header, checked_first_send, file,
                                  state);
    }
    if ((!receipt && !send) || header.source_id >= file.topic_of.size() ||
        file.topic_of[header.source_id] == kNoTopic) {
      continue;
    }
    RecordMessagePayload(reader, record, receipt, send, dispatched, file,
                         state);
  }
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
