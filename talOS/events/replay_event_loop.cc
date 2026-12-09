#include "talOS/events/replay_event_loop.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>

namespace talos::event::detail {

ReplayEventLoopCore::ReplayEventLoopCore(log::LogReader& reader,
                                         Options options)
    : reader_{&reader}, options_{options} {
  load(reader);
}

void ReplayEventLoopCore::arm_timer(std::uint16_t id, MonotonicTime deadline,
                                    Duration period) {
  if (!timer_change_is_recorded(id, true, deadline, period)) {
    return;
  }
  const Recorded* recorded = take(EventKind::ARM_TIMER, id);
  if (recorded != nullptr &&
      (recorded->header.event_time_ns != deadline.nanos() ||
       recorded->header.sequence !=
           static_cast<std::uint64_t>(period.count()))) {
    report(Divergence{active_dispatch_, id, "timer schedule changed"});
  }
  record_operation(EventKind::ARM_TIMER, id, deadline, period);
}

void ReplayEventLoopCore::disarm_timer(std::uint16_t id) {
  if (!timer_change_is_recorded(id, false, {}, {})) {
    return;
  }
  take(EventKind::DISARM_TIMER, id);
  record_operation(EventKind::DISARM_TIMER, id);
}

void ReplayEventLoopCore::run() {
  if (const auto mismatch =
          compare_manifests(reader_->manifest(), manifest())) {
    throw ReplayError("log " + reader_->path() +
                      " does not match this program: " + *mismatch);
  }

  RunScope in_run{*this};
  now_ = reader_->start_time();
  begin_run();

  while (cursor_ < records_.size()) {
    const log::RecordHeader& header = records_[cursor_].header;
    const auto kind = static_cast<EventKind>(header.kind);

    if (kind == EventKind::EXIT) {
      ++cursor_;
      now_ = MonotonicTime::from_nanos(header.now_ns);
      reached_exit_ = true;
      break;
    }

    if (!running()) {
      report(Divergence{header.dispatch_index, header.source_id,
                        "program exited before the recorded run"});
      break;
    }

    if (is_operation(kind)) {
      // Reached at top level, so the handler that originally performed it did
      // not perform it this time.
      report(Divergence{header.dispatch_index, header.source_id,
                        std::string{"program skipped a recorded "} +
                            to_string(kind) + " on source " +
                            source_name(header.source_id)});
      ++cursor_;
      continue;
    }

    replay_dispatch();
  }

  end_run(now_);
}

void ReplayEventLoopCore::load(log::LogReader& reader) {
  // Adopting the recorded origin before registration lets the replayed program
  // build its initial schedule out of monotonic_now() identically to live.
  now_ = reader.start_time();
  set_start_time(now_);

  // Keep only the stored bytes: the zero tail is restored where a payload is
  // used, so a long replay holds what the file holds, not the padding.
  log::LogReader::Record record{};
  reader.rewind();
  std::uint64_t first_dispatch = 0;
  bool exit = false;
  while (reader.next(record)) {
    if (first_dispatch == 0) {
      first_dispatch = record.header.dispatch_index;
    }
    // The log is a hole-free record only up to its first GAP record.
    stopped_at_gap_ = log::GapOf(record.header, record.payload);
    if (stopped_at_gap_.has_value()) {
      break;
    }
    exit = static_cast<EventKind>(record.header.kind) == EventKind::EXIT;
    records_.push_back(Recorded{record.header, stored_.size()});
    const auto bytes = record.payload.first(record.header.stored_bytes);
    stored_.insert(stored_.end(), bytes.begin(), bytes.end());
  }
  if (reader.damage().spans != 0) {
    throw ReplayError("log " + reader.path() + " is missing damaged records (" +
                      log::DescribeDamage(reader.damage()) +
                      "); exact replay needs every record");
  }
  if (first_dispatch > 1) {
    throw ReplayError("log " + reader.path() + " starts at dispatch " +
                      std::to_string(first_dispatch) +
                      ", not 1 (a later segment of a rotated log?); exact "
                      "replay needs the run from its first dispatch");
  }
  // Drop any trailing dispatch split by a GAP record or missing EXIT so replay
  // ends on a clean dispatch boundary.
  std::uint64_t split = 0;
  if (stopped_at_gap_.has_value()) {
    split = stopped_at_gap_->first_dispatch_index;
  } else if (!exit) {
    split = records_.empty() ? 0 : records_.back().header.dispatch_index;
    ended_in_dispatch_ = split;
  }
  while (split != 0 && !records_.empty() &&
         records_.back().header.dispatch_index == split) {
    stored_.resize(records_.back().offset);
    records_.pop_back();
  }
}

std::span<const std::byte> ReplayEventLoopCore::stored(
    const Recorded& record) const {
  return {stored_.data() + record.offset, record.header.stored_bytes};
}

std::span<const std::byte> ReplayEventLoopCore::full_payload(
    const Recorded& record) {
  const std::span<const std::byte> bytes = stored(record);
  payload_.assign(record.header.payload_bytes, std::byte{0});
  std::copy(bytes.begin(), bytes.end(), payload_.begin());
  return payload_;
}

void ReplayEventLoopCore::on_handler_exit() {
  take(EventKind::HANDLER_EXIT, context().source_id);
}

void ReplayEventLoopCore::on_read(std::uint16_t id, MonotonicTime now,
                                  MonotonicTime publish_time,
                                  std::uint64_t sequence) {
  const Recorded* recorded = take(EventKind::READ, id);
  if (recorded != nullptr &&
      (recorded->header.now_ns != now.nanos() ||
       recorded->header.publish_time_ns != publish_time.nanos() ||
       recorded->header.sequence != sequence)) {
    report(Divergence{active_dispatch_, id,
                      "read a different value of source " + source_name(id)});
  }
}

bool ReplayEventLoopCore::is_operation(EventKind kind) {
  return kind == EventKind::SEND || kind == EventKind::ARM_TIMER ||
         kind == EventKind::DISARM_TIMER || kind == EventKind::HANDLER_EXIT ||
         kind == EventKind::READ;
}

std::string ReplayEventLoopCore::source_name(std::uint16_t id) const {
  const Manifest& m = manifest();
  if (id < m.size()) {
    return "'" + m[id].name + "'";
  }
  return "#" + std::to_string(id);
}

void ReplayEventLoopCore::report(const Divergence& divergence) {
  divergences_.push_back(divergence);
  if (options_.throw_on_divergence) {
    throw ReplayDivergence(divergence);
  }
}

void ReplayEventLoopCore::replay_dispatch() {
  const Recorded& record = records_[cursor_];
  const log::RecordHeader header = record.header;
  ++cursor_;

  now_ = MonotonicTime::from_nanos(header.now_ns);
  const MonotonicTime event_time =
      MonotonicTime::from_nanos(header.event_time_ns);

  if (header.source_id >= manifest().size()) {
    report(Divergence{header.dispatch_index, header.source_id,
                      "log refers to a source this program does not have"});
    return;
  }

  active_dispatch_ = header.dispatch_index;

  if (static_cast<EventKind>(header.kind) == EventKind::TIMER) {
    dispatch_timer(header.source_id, event_time, now_, header.sequence);
  } else {
    dispatch_message(header.source_id, event_time, now_, header.sequence,
                     header.aux, full_payload(record),
                     MonotonicTime::from_nanos(header.publish_time_ns));
  }

  active_dispatch_ = 0;

  // Anything the handler failed to consume belonged to this dispatch.
  while (cursor_ < records_.size()) {
    const log::RecordHeader& next = records_[cursor_].header;
    const auto kind = static_cast<EventKind>(next.kind);

    if (!is_operation(kind) || next.dispatch_index != header.dispatch_index) {
      break;
    }

    report(Divergence{next.dispatch_index, next.source_id,
                      std::string{"handler stopped before a recorded "} +
                          to_string(kind) + " on source " +
                          source_name(next.source_id)});
    ++cursor_;
  }
}

const ReplayEventLoopCore::Recorded* ReplayEventLoopCore::take(
    EventKind expected, std::uint16_t source_id) {
  // A gap or cut outside any dispatch (sends during construction) leaves the
  // remaining pre-dispatch sends unrecorded rather than divergent.
  if (cursor_ >= records_.size() && active_dispatch_ == 0 &&
      ((stopped_at_gap_.has_value() &&
        stopped_at_gap_->first_dispatch_index == 0) ||
       ended_in_dispatch_ == std::uint64_t{0})) {
    return nullptr;
  }
  if (cursor_ >= records_.size()) {
    report(Divergence{active_dispatch_, source_id,
                      std::string{"program performed an extra "} +
                          to_string(expected) + " after the log ended"});
    return nullptr;
  }

  const log::RecordHeader& header = records_[cursor_].header;
  const auto kind = static_cast<EventKind>(header.kind);

  if (kind != expected || header.source_id != source_id ||
      header.dispatch_index != active_dispatch_) {
    report(Divergence{active_dispatch_, source_id,
                      std::string{"expected "} + to_string(kind) +
                          " on source " + source_name(header.source_id) +
                          " but the program performed " + to_string(expected) +
                          " on source " + source_name(source_id)});
    return nullptr;
  }

  return &records_[cursor_++];
}

EventLoopCore::SendOutcome ReplayEventLoopCore::send_impl(
    std::uint16_t id, std::span<const std::byte> bytes) {
  const Recorded* recorded = take(EventKind::SEND, id);
  if (recorded == nullptr) {
    return SendOutcome{SendStatus::FAILED, 0};
  }

  // Compare against stored bytes plus the zero tail they stand for.
  const log::RecordHeader& header = recorded->header;
  const std::span<const std::byte> prefix = stored(*recorded);
  if (bytes.size() != header.payload_bytes ||
      !std::equal(prefix.begin(), prefix.end(), bytes.begin()) ||
      std::any_of(bytes.begin() + static_cast<std::ptrdiff_t>(prefix.size()),
                  bytes.end(), [](std::byte b) { return b != std::byte{0}; })) {
    report(Divergence{active_dispatch_, id,
                      "sent different bytes on source " + source_name(id)});
  }

  // Report the recorded outcome so re-recording reproduces the original log.
  return SendOutcome{static_cast<SendStatus>(header.aux), header.sequence};
}

}  // namespace talos::event::detail
