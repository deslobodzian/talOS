#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "talOS/events/event_loop_base.h"
#include "talOS/events/handles.h"
#include "talOS/events/recorder.h"
#include "talOS/events/scheduler.h"
#include "talOS/events/time.h"
#include "talOS/rtms/rtms.h"

namespace talos::event {

namespace detail {
struct InputReplayAccess;  // input_replay.h
}  // namespace detail

// A bounded overwriting topic, with the same retained window as RTMS.
class SimulatedChannel {
 public:
  explicit SimulatedChannel(std::uint32_t message_bytes);

  std::uint32_t message_bytes() const { return message_bytes_; }
  std::uint64_t next_sequence() const { return count_; }
  std::uint64_t oldest_sequence() const;

  std::uint64_t publish(std::span<const std::byte> bytes,
                        MonotonicTime publish_time);
  void copy_to(std::uint64_t sequence, std::span<std::byte> destination) const;
  MonotonicTime publish_time(std::uint64_t sequence) const;

  // The schema of the first endpoint registered on this topic, which every
  // later one must match, as an RTMS segment's header enforces.
  const schema::Identity& schema() const { return schema_; }
  void set_schema(const schema::Identity& schema);

 private:
  // Input replay's hook (input_replay.h, detail::InputReplayAccess): numbers
  // the next publication `sequence`, leaving prior sequences unread/lapped.
  friend struct detail::InputReplayAccess;
  void skip_to(std::uint64_t sequence);
  void check_sequence(std::uint64_t sequence) const;

  std::uint32_t message_bytes_;
  std::uint64_t count_{0};
  std::uint64_t floor_{0};  // oldest sequence skip_to left readable
  std::vector<std::byte> data_;
  std::array<MonotonicTime, MAX_SLOTS> publish_times_{};
  schema::Identity schema_;
};

// Topics shared between simulated loops in one test.
class SimulationEnvironment {
 public:
  // Looks the topic up without allocating a key string so harnesses stay
  // allocation-free inside AllocationProbe windows.
  SimulatedChannel& channel(std::string_view name, std::uint32_t message_bytes);

  // The channel for an endpoint of `schema`; mismatches throw
  // RegistrationError.
  SimulatedChannel& channel(std::string_view name, std::uint32_t message_bytes,
                            const schema::Identity& schema);

 private:
  std::map<std::string, SimulatedChannel, std::less<>> channels_;
};

namespace detail {

// Non-template core of SimulatedEventLoop owning the virtual clock, scheduler,
// topic cursors, and drain/stepping execution.
class SimulatedEventLoopCore : public EventLoopCore {
 public:
  struct Options {
    Duration tick_period{std::chrono::milliseconds{1}};
    std::size_t max_messages_per_tick{64};
    // Under Delivery::ON_PUBLISH a prompt watcher's publication drains the
    // loop at its publication time; tick_period matters only under POLL.
    Delivery delivery{Delivery::POLL};
    // The clock's origin: where it starts and what manifest timer offsets
    // count from.
    MonotonicTime start{};
    // When the run begins, if after `start`: the pre-run schedule counts from
    // here, and the clock jumps here at the first run.
    std::optional<MonotonicTime> run_start;
  };

  // Drains between timers one run_until() makes at one instant before throwing
  // std::runtime_error on a zero-time publish cycle.
  static constexpr std::size_t kMaxWokenDrainsPerInstant = 1000;

  std::uint64_t drains() const { return drains_; }

  // Fixed before the first run, like the realtime loop's.
  void set_delivery(Delivery delivery);
  Delivery delivery() const { return options_.delivery; }
  std::size_t max_messages_per_tick() const {
    return options_.max_messages_per_tick;
  }

  MonotonicTime now_impl() const { return now_; }

  void arm_timer(std::uint16_t id, MonotonicTime deadline, Duration period);
  void disarm_timer(std::uint16_t id);

  // Publishes onto a topic from outside any loop, as a sensor or another
  // process would.
  template <typename Message>
    requires std::is_trivially_copyable_v<Message>
  std::uint64_t inject(std::string_view topic, const Message& message) {
    return environment_
        ->channel(topic, static_cast<std::uint32_t>(sizeof(Message)))
        .publish(
            std::span<const std::byte>{
                reinterpret_cast<const std::byte*>(&message), sizeof(Message)},
            now_);
  }

  void run_for(Duration duration);
  bool started() const { return started_; }

  // Earliest armed deadline, unread prompt publication time (ON_PUBLISH), or
  // `now` when a drain left a backlog; MonotonicTime::max() when idle/exited.
  MonotonicTime next_deadline() const;

  // Topics keeping the loop due at `at`, in registration order (allocates).
  std::vector<std::string> due_prompt_topics(MonotonicTime at) const;

  // Advances the clock without draining or firing timers.
  void advance_until(MonotonicTime end);

  // Runs events in time order through `end` and returns quiescent.
  void run_until(MonotonicTime end);

  // Runs due timers through the first firing of timer `id`, returning whether
  // it fired (input replay stepping).
  bool run_timers_through(std::uint16_t id);

  // One drain at `now` (input replay stepping).
  void drain_now(bool woken = true);

  // Ends the run and closes the log. Call once after the last run_until.
  void finish();

 protected:
  SimulatedEventLoopCore(SimulationEnvironment& environment, Options options);
  ~SimulatedEventLoopCore() = default;

  void on_register(const Registration& registration);
  SendOutcome send_impl(std::uint16_t id, std::span<const std::byte> bytes);
  SendOutcome send_at_impl(std::uint16_t id, std::span<const std::byte> bytes,
                           std::int64_t publish_time_ns) {
    if (id >= cursors_.size() || cursors_[id].channel == nullptr) {
      return SendOutcome{SendStatus::FAILED, 0};
    }
    return SendOutcome{SendStatus::OK,
                       cursors_[id].channel->publish(
                           bytes, MonotonicTime::from_nanos(publish_time_ns))};
  }

 private:
  friend struct InputReplayAccess;
  std::uint64_t next_sequence(std::uint16_t id) const;
  void set_next_sequence(std::uint16_t id, std::uint64_t sequence);
  bool run_timers_found_at(std::uint16_t id, MonotonicTime found);
  void require_watcher(std::uint16_t id) const;

  struct Cursor {
    SimulatedChannel* channel{nullptr};
    std::uint64_t sequence{0};
  };

  static Options Checked(Options options);
  MonotonicTime current_time() const;
  void require_started() const;
  void fire(const Expiration& expiration);
  std::optional<MonotonicTime> next_publication(std::uint16_t id) const;
  std::optional<MonotonicTime> next_publication() const;
  std::string not_settling(MonotonicTime at) const;
  bool drain_messages(MonotonicTime tick_deadline, bool woken = false);
  bool redrains(std::uint16_t id) const;

  SimulationEnvironment* environment_;
  Options options_;
  Scheduler scheduler_;
  std::vector<Cursor> cursors_;
  // Prompt watchers, in registration order (Delivery::ON_PUBLISH only).
  std::vector<std::uint16_t> prompt_watchers_;
  MonotonicTime now_{};
  bool started_{false};
  bool finished_{false};
  std::uint64_t drains_{0};
  bool backlog_{false};
  bool backlog_woken_{false};
};

}  // namespace detail

// A loop on a virtual clock. Without an injected pause, time jumps straight to
// the next timer, prompt publication (ON_PUBLISH), or backlog drain.
template <RecorderPolicy Recorder = NullRecorder>
class SimulatedEventLoop
    : public EventLoopBase<SimulatedEventLoop<Recorder>, Recorder,
                           detail::SimulatedEventLoopCore> {
  using Base = EventLoopBase<SimulatedEventLoop<Recorder>, Recorder,
                             detail::SimulatedEventLoopCore>;
  friend Base;

 public:
  using Options = typename Base::Options;

  explicit SimulatedEventLoop(SimulationEnvironment& environment,
                              Options options = Options{})
      : Base{typename Base::CoreArgsTag{}, environment, options} {}

  SimulatedEventLoop(SimulationEnvironment& environment, Recorder recorder,
                     Options options = Options{})
      : Base{typename Base::WithRecorderTag{}, std::move(recorder), environment,
             options} {}

  // Finishes while Base::recorder_ is still alive.
  ~SimulatedEventLoop() { this->finish(); }
};

}  // namespace talos::event
