#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "talOS/events/event_loop_base.h"
#include "talOS/events/handles.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/recorder.h"
#include "talOS/events/time.h"

namespace talos::event {

// The log does not describe the program that is trying to replay it.
class ReplayError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// The program did something different from what the log says it did.
struct Divergence {
  std::uint64_t dispatch_index{0};
  std::uint16_t source_id{0};
  std::string detail;
};

class ReplayDivergence : public std::runtime_error {
 public:
  explicit ReplayDivergence(const Divergence& divergence)
      : std::runtime_error("replay diverged at dispatch " +
                           std::to_string(divergence.dispatch_index) + ": " +
                           divergence.detail),
        divergence_{divergence} {}

  const Divergence& divergence() const { return divergence_; }

 private:
  Divergence divergence_;
};

namespace detail {

// Non-template core of ReplayEventLoop holding the loaded dispatch tape,
// cursor, divergence log, and verification logic.
class ReplayEventLoopCore : public EventLoopCore {
 public:
  struct Options {
    // Stop at the first difference. Turn this off to collect every divergence
    // in one pass, which is what you want when bisecting a behaviour change.
    bool throw_on_divergence{true};
  };

  MonotonicTime now_impl() const { return now_; }

  // Firings come from the log, but the program must reproduce timer changes.
  void arm_timer(std::uint16_t id, MonotonicTime deadline, Duration period);
  void disarm_timer(std::uint16_t id);

  const std::vector<Divergence>& divergences() const { return divergences_; }
  bool diverged() const { return !divergences_.empty(); }

  // True when the recorded run ended with a clean exit rather than being cut
  // short by a truncated log.
  bool reached_exit() const { return reached_exit_; }

  // The gap the log stops at: every dispatch before its first dropped dispatch
  // was replayed, and none after. Empty for a log without one.
  const std::optional<log::LogGap>& stopped_at_gap() const {
    return stopped_at_gap_;
  }

  // For a log that ends without its EXIT and before any gap: the dispatch its
  // last record belongs to (0 for outside any dispatch, or no record), which
  // the cut may have split. Empty when the log reached EXIT or stops at a gap.
  const std::optional<std::uint64_t>& ended_in_dispatch() const {
    return ended_in_dispatch_;
  }

  void run();

 protected:
  ReplayEventLoopCore(log::LogReader& reader, Options options);
  ~ReplayEventLoopCore() = default;

  void on_handler_exit();
  void on_read(std::uint16_t id, MonotonicTime now, MonotonicTime publish_time,
               std::uint64_t sequence);
  SendOutcome send_impl(std::uint16_t id, std::span<const std::byte> bytes);

 private:
  struct Recorded {
    log::RecordHeader header;
    std::size_t offset;  // of its stored bytes in stored_
  };

  void load(log::LogReader& reader);
  std::span<const std::byte> stored(const Recorded& record) const;
  std::span<const std::byte> full_payload(const Recorded& record);
  static bool is_operation(EventKind kind);
  std::string source_name(std::uint16_t id) const;
  void report(const Divergence& divergence);
  void replay_dispatch();
  const Recorded* take(EventKind expected, std::uint16_t source_id);

  log::LogReader* reader_;
  Options options_;
  std::vector<Recorded> records_;
  std::vector<std::byte> stored_;   // every record's stored bytes, in order
  std::vector<std::byte> payload_;  // the dispatch payload being replayed
  std::vector<Divergence> divergences_;
  std::size_t cursor_{0};
  std::uint64_t active_dispatch_{0};
  MonotonicTime now_{};
  bool reached_exit_{false};
  std::optional<log::LogGap> stopped_at_gap_;
  std::optional<std::uint64_t> ended_in_dispatch_;
};

}  // namespace detail

// Re-runs a recorded program from its dispatch log.
//
// Nothing is re-derived: timer firings, message payloads and publish times
// come from the log in recorded order, and every send, read and timer change
// is checked against the original run. Stops before any GAP record
// (stopped_at_gap()) or truncated tail dispatch (ended_in_dispatch()).
// Construction refuses logs with missing damaged spans or first dispatch != 1;
// run() refuses manifest mismatches (ReplayError).
template <RecorderPolicy Recorder = NullRecorder>
class ReplayEventLoop
    : public EventLoopBase<ReplayEventLoop<Recorder>, Recorder,
                           detail::ReplayEventLoopCore> {
  using Base = EventLoopBase<ReplayEventLoop<Recorder>, Recorder,
                             detail::ReplayEventLoopCore>;
  friend Base;

 public:
  using Options = typename Base::Options;

  explicit ReplayEventLoop(log::LogReader& reader, Options options = Options{})
      : Base{typename Base::CoreArgsTag{}, reader, options} {}

  // Replays while recording again. A replay that does not diverge produces a
  // log identical to the input.
  ReplayEventLoop(log::LogReader& reader, Recorder recorder,
                  Options options = Options{})
      : Base{typename Base::WithRecorderTag{}, std::move(recorder), reader,
             options} {}
};

}  // namespace talos::event
