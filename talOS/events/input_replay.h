#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/events/recorder.h"
#include "talOS/events/replay_event_loop.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/events/time.h"
#include "talOS/schema/identity.h"

// Input replay: drive a program that was not in a recorded session (or a
// changed version of one that was) from the topics that session logged.
//
// Unlike ReplayEventLoop (which checks every output against the program's own
// log), input replay runs the program on a SimulatedEventLoop on the recorded
// clock, feeds recorded inputs on topics it watches, and lets it produce new
// outputs. A program present in the session runs on its own recorded timeline
// (origin, run start, live drains, and timer firings).
namespace talos::event {

namespace detail {
// Private simulated-channel and simulated-loop hooks used exclusively by
// //talOS/events:input_replay to feed recorded sequences, drop counts, and
// coalesced timer firings without exposing them to robot code or testing::Sim.
struct InputReplayAccess {
  static void skip_to(SimulatedChannel& channel, std::uint64_t sequence) {
    channel.skip_to(sequence);
  }
  static std::uint64_t next_sequence(const SimulatedEventLoopCore& loop,
                                     std::uint16_t id) {
    return loop.next_sequence(id);
  }
  static void set_next_sequence(SimulatedEventLoopCore& loop, std::uint16_t id,
                                std::uint64_t sequence) {
    loop.set_next_sequence(id, sequence);
  }
  static bool run_timers_found_at(SimulatedEventLoopCore& loop,
                                  std::uint16_t id, MonotonicTime found) {
    return loop.run_timers_found_at(id, found);
  }
};
}  // namespace detail

// Options controlling RecordedSession and ReplayInputs.
struct InputReplayOptions {
  // Replay byte-capped logs (`<log>.capped` or manifest `log_capped`) from the
  // start of the kept window instead of refusing them, printing a stderr
  // warning. Uncapped gaps, failed recorders, incomplete headers, missing
  // non-head segments, and unbounded damage are still refused.
  bool allow_capped{false};
};

// A topic as a session's logs recorded it.
struct RecordedTopic {
  std::string name;
  std::uint32_t message_bytes{0};
  schema::Identity schema;
  // Source process: the replayed program when it watched live, else its writer
  // when logged, otherwise the first reader.
  std::string recorded_by;
  std::size_t message_count{0};
  // Earliest bounded loss (GAP record or damaged stretch) in a log feeding
  // this topic, and that log; empty when none (or when recovered/writer-
  // complete).
  std::optional<MonotonicTime> first_gap;
  std::string first_gap_log;
  // Byte offset in `first_gap_log` when the loss is a damaged stretch.
  std::optional<std::uint64_t> first_gap_damage_offset;
  // First hard-refused log (in log_paths() order) feeding this topic (manifest
  // log_gap/recorder_failed without EXIT, missing/incomplete segment, dispatch
  // or sequence jump, or unbounded damaged stretch) and why. Empty when none.
  std::string refused_log;
  std::string refused_reason;
  // First byte-capped log feeding this topic and why; refused unless
  // InputReplayOptions::allow_capped is set.
  std::string capped_log;
  std::string capped_reason;
  // Distinct capped base logs feeding this topic, in log_paths() order.
  std::vector<std::string> capped_logs;
};

struct RecordedMessage {
  // Producer publish time (for the replayed program's receipt, <= delivered).
  MonotonicTime time;
  // When the replayed program observes it: `time`, or its live drain instant.
  MonotonicTime delivered;
  std::uint32_t topic{0};  // index into RecordedSession::topics()
  std::uint64_t sequence{0};
  std::size_t offset{0};  // payload offset in the session byte store
  // Live drain index (from 1) for the replayed program's receipt; 0 otherwise.
  std::uint64_t drain{0};
  // Dispatch-order feed position within the replayed program's drains; 0
  // for messages fed at publication time.
  std::size_t position{0};
};

// Where one of the replayed program's watchers stood live before its first
// receipt in a drain: that receipt's sequence less its dropped count.
struct RecordedCursor {
  std::uint32_t topic{0};  // index into RecordedSession::topics()
  // Which watcher of the topic in the program, in registration order.
  std::uint16_t watcher{0};
  std::uint64_t next_sequence{0};
};

// One receipt of one of the replayed program's watchers in a drain.
struct RecordedReceipt {
  std::uint32_t topic{0};  // index into RecordedSession::topics()
  // Which watcher of the topic in the program, in registration order.
  std::uint16_t watcher{0};
  std::uint64_t sequence{0};
  std::size_t position{0};
};

// One of the replayed program's own live drains (counted from 1 in
// RecordedMessage::drain), as ReplayInputs repeats it.
struct RecordedDrain {
  // Live drain instant, clamped to monotonic order with surrounding drains and
  // firings.
  MonotonicTime instant;
  // True when stamped with the following timer firing's deadline.
  bool timer_pass{false};
  // True when run immediately after the preceding drain in the same run with
  // no intervening firing or other drain.
  bool follows{false};
  std::vector<RecordedCursor> cursors;
  std::vector<RecordedReceipt> receipts;
};

// A timer firing in the replayed program's own logs, after `drains_before`
// live drains and before the next.
struct RecordedFiring {
  MonotonicTime deadline;
  std::uint16_t timer{0};  // source id
  std::uint64_t drains_before{0};
  // Last coalesced deadline (`deadline + (cycles - 1) * period`, saturated) so
  // replay counts identical missed periods via run_timers_found_at().
  MonotonicTime coalesced_through;
};

// Every message one session's logs recorded, by topic, together with the
// replayed program's timeline (drains, firings, loop start/run_start/end) and
// per-topic loss, refusal, and byte-cap status.
//
// Topics the replayed program watched live are fed exclusively from its own
// logs' receipts; all other topics merge across session logs by `(topic,
// sequence)` using producer publish times. Sidecar `.capped` markers,
// `manifest.json` (talOS/launcher/README.md, "Session manifest"), segment
// continuity, GAP records, and damaged stretches determine each topic's
// `first_gap`, `refused_log`, and `capped_log`, as well as `run_start`
// validity.
class RecordedSession {
 public:
  // `path` is a session directory or any file of a (possibly rotated) log;
  // `replayed` is the target process name, or empty for none. Throws
  // std::runtime_error on unreadable logs, mixed sessions, schema conflicts,
  // or invalid manifest.json; throws ReplayError on conflicting records for
  // the same `(topic, sequence)` or non-monotonic sequences.
  explicit RecordedSession(const std::string& path,
                           std::string_view replayed = {},
                           InputReplayOptions options = {});

  bool allow_capped() const { return allow_capped_; }
  const std::vector<std::string>& log_paths() const { return log_paths_; }
  std::uint64_t session_id() const { return session_id_; }

  // Earliest log origin and latest recorded timestamp across all session logs.
  MonotonicTime start() const { return start_; }
  MonotonicTime end() const { return end_; }

  // Loop origin, run start (derived from the first armed timer firing or first
  // dispatch when timed), and replay end (clamped before any unfired armed
  // deadline on a single clean run) for `replayed`, or start()/end() when not
  // logged.
  MonotonicTime loop_start() const { return loop_start_; }
  MonotonicTime run_start() const { return run_start_; }
  MonotonicTime loop_end() const { return loop_end_; }

  // Non-empty when `replayed`'s first timed run cannot reliably establish
  // `run_start` (missing/incomplete head segment without cap, broken segment
  // continuity before first firing, empty run, or loss before first firing).
  const std::string& run_start_refused_log() const {
    return run_start_refused_log_;
  }
  const std::string& run_start_refused_reason() const {
    return run_start_refused_reason_;
  }

  // Non-empty when `replayed`'s first timed run lost segment 0 to byte capping
  // (refused unless InputReplayOptions::allow_capped is set).
  const std::string& run_start_capped_log() const {
    return run_start_capped_log_;
  }
  const std::string& run_start_capped_base_log() const {
    return run_start_capped_base_log_;
  }
  const std::string& run_start_capped_reason() const {
    return run_start_capped_reason_;
  }

  const std::vector<RecordedTopic>& topics() const { return topics_; }
  // The topic called `name`, or null when no log recorded it.
  const RecordedTopic* find(std::string_view name) const;

  // Messages in feed order: delivered, drain, position, time, topic name,
  // sequence.
  const std::vector<RecordedMessage>& messages() const { return messages_; }
  // Replayed program's timer firings in recorded order; empty if not logged.
  const std::vector<RecordedFiring>& firings() const { return firings_; }
  // Replayed program's live drains in recorded order (`[drain - 1]`).
  const std::vector<RecordedDrain>& drains() const { return drains_; }
  std::span<const std::byte> payload(const RecordedMessage& message) const {
    return {bytes_.data() + message.offset,
            topics_[message.topic].message_bytes};
  }

 private:
  bool allow_capped_{false};
  std::vector<std::string> log_paths_;
  std::uint64_t session_id_{0};
  MonotonicTime start_;
  MonotonicTime end_;
  MonotonicTime loop_start_;
  MonotonicTime run_start_;
  MonotonicTime loop_end_;
  std::string run_start_refused_log_;
  std::string run_start_refused_reason_;
  std::string run_start_capped_log_;
  std::string run_start_capped_base_log_;
  std::string run_start_capped_reason_;
  std::vector<RecordedTopic> topics_;
  std::vector<RecordedMessage> messages_;
  std::vector<RecordedFiring> firings_;
  std::vector<RecordedDrain> drains_;
  std::vector<std::byte> bytes_;
};

struct InputReplayReport {
  struct Fed {
    std::string topic;
    std::string recorded_by;
    std::size_t messages{0};
  };
  // Watched topics recorded in the session, in registration order.
  std::vector<Fed> fed;
  // Watched topics absent from the session logs.
  std::vector<std::string> unrecorded;
  // Distinct capped base logs replayed under allow_capped.
  std::vector<std::string> capped_logs;
  struct Gap {
    std::string topic;
    std::string log;
    MonotonicTime at;
    // Set when the loss is a damaged stretch rather than a GAP record.
    std::optional<std::uint64_t> damage_offset;
  };
  // Set when replay stopped 1 ns before a loss in a fed topic's log.
  std::optional<Gap> stopped_at_gap;
  // Recorded firings whose timer was not due at the recorded deadline.
  std::size_t unmade_firings{0};
  std::optional<RecordedFiring> first_unmade_firing;
};

// Matches watcher `registration` against `session`: null when unrecorded, or
// the RecordedTopic when schemas and sizes agree; throws ReplayError on
// mismatch.
const RecordedTopic* MatchRecordedTopic(const RecordedSession& session,
                                        const Registration& registration);

// Prints a stderr warning naming each capped log replayed under allow_capped.
void WarnCappedReplay(const std::vector<std::string>& capped_logs);

namespace detail {
InputReplayReport ReplayInputsOnCore(SimulatedEventLoopCore& loop,
                                     SimulationEnvironment& environment,
                                     const RecordedSession& session,
                                     InputReplayOptions options);
}  // namespace detail

// Runs `loop` to `session.loop_end()` (stopping 1 ns before the earliest loss
// on any fed topic), feeding recorded inputs for watched topics not sent by
// the program itself, repeating the program's live drains and timer firings in
// order, and calling `loop.finish()`. `loop` must start at
// `session.loop_start()` with `run_start` at `session.run_start()`. Throws
// std::logic_error on origin mismatch and ReplayError on schema mismatches or
// refused/uncapped logs.
template <RecorderPolicy Recorder>
InputReplayReport ReplayInputs(SimulatedEventLoop<Recorder>& loop,
                               SimulationEnvironment& environment,
                               const RecordedSession& session,
                               InputReplayOptions options = {}) {
  return detail::ReplayInputsOnCore(loop, environment, session, options);
}

}  // namespace talos::event
