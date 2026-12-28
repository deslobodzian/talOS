#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "talOS/events/event_loop_base.h"
#include "talOS/events/handles.h"
#include "talOS/events/os/poller.h"
#include "talOS/events/recorder.h"
#include "talOS/events/scheduler.h"
#include "talOS/events/stall_guard.h"
#include "talOS/events/time.h"
#include "talOS/events/wake_channel_wait.h"
#include "talOS/rtms/rtms.h"
#include "talOS/rtms/wake.h"

namespace talos::event {

namespace detail {

// Non-template core of RealtimeEventLoop owning the OS poller, timer
// scheduler, wake channel wait, RTMS transports, and watch-fd plumbing.
class RealtimeEventLoopCore : public EventLoopCore {
 public:
  struct Options {
    // How often watched topics are drained under Delivery::POLL, besides
    // before each timer. 1 ms bounds message latency at one 1 kHz cycle.
    Duration tick_period{std::chrono::milliseconds{1}};

    // Cap on messages drained per topic per drain so one flooded topic cannot
    // starve timers.
    std::size_t max_messages_per_tick{64};

    // Ring slots per topic. Every process on a topic must agree.
    std::size_t slots{MAX_SLOTS};

    Delivery delivery{Delivery::POLL};

    // Under Delivery::ON_PUBLISH, the longest the loop blocks without draining
    // while it has prompt watchers (liveness backstop if a publisher dies
    // between publish and notify).
    Duration wake_backstop{std::chrono::seconds{1}};

    // Optional stop flag polled between dispatches; the loop exits on its own
    // thread once true. Waking a sleeping loop still uses watch_fd().
    const std::atomic<bool>* stop{nullptr};

    // Test seams, null in production.
    WakeReceiver (*make_wake_receiver)(){nullptr};
    bool (*arm_wake)(RTMSQueue& queue, std::size_t reader_id){nullptr};
    MonotonicTime (*now)(){nullptr};
  };

  // How often the loop has done each thing so far. Read between runs or from
  // a dispatch.
  struct Activity {
    std::uint64_t wakeups{0};         // returns from the poller's wait
    std::uint64_t drains{0};          // passes over the watched topics
    std::uint64_t stalled_arms{0};    // prompt watchers silenced by StallGuard
    std::uint64_t wake_fallbacks{0};  // ON_PUBLISH -> POLL receiver fallbacks
  };

  // Wake channel losses so far, safe to read from another thread once the run
  // has started (all counters should stay 0).
  struct WakeLoss {
    std::uint64_t wake_failures{0};
    std::uint64_t stalled_arms{0};
    std::uint64_t wake_fallbacks{0};
  };

  // Chosen once registration finishes and before run().
  void set_delivery(Delivery delivery);
  Delivery delivery() const { return options_.delivery; }
  Activity activity() const;

  // Reads only atomics and registration-fixed transports; safe from another
  // thread while running.
  WakeLoss wake_loss() const;

  // Watches `fd` for the run (level-triggered, outside any dispatch, not
  // recorded). Call before run().
  void watch_fd(int fd, std::function<void()> on_readable);

  // Replaces a watched fd in place during run() (zero allocations): removes
  // `old_fd` from the poller (if >= 0) and registers `new_fd` (if >= 0).
  // Passing `new_fd = -1` parks the watch slot until a reopened fd is passed.
  void replace_watch_fd(int old_fd, int new_fd);

  MonotonicTime now_impl() const { return clock_now(); }

  void arm_timer(std::uint16_t id, MonotonicTime deadline, Duration period);
  void disarm_timer(std::uint16_t id);

  // Runs until exit() is called.
  void run();
  void run_for(Duration duration);
  void run_until(MonotonicTime end);

 protected:
  explicit RealtimeEventLoopCore(Options options);
  ~RealtimeEventLoopCore() = default;

  void on_register(const Registration& registration);
  void on_exit_requested();
  SendOutcome send_impl(std::uint16_t id, std::span<const std::byte> bytes);
  SendOutcome send_at_impl(std::uint16_t id, std::span<const std::byte> bytes,
                           std::int64_t publish_time_ns);

 private:
  static constexpr std::uint32_t kMaxStalledArms =
      StallGuard::kDefaultMaxStalled;

  struct Transport {
    Transport() = default;
    Transport(const Transport&) = delete;
    Transport& operator=(const Transport&) = delete;
    Transport(Transport&& other) noexcept;
    Transport& operator=(Transport&& other) noexcept;
    ~Transport();
    void release();

    std::optional<RTMSQueue> queue;
    std::optional<std::size_t> reader_id;
    std::uint64_t next_sequence{0};
    std::uint64_t lost{0};
    bool prompt{false};
    StallGuard stall_guard{kMaxStalledArms};
  };

  struct FdWatch {
    int fd;
    std::function<void()> on_readable;
  };

  MonotonicTime clock_now() const;
  MonotonicTime current_time() const;
  void start_wakeups();
  std::optional<MonotonicTime> wait_for_publication(MonotonicTime deadline);
  bool keep_running();
  void serve_watched_fds();
  bool drain_messages(MonotonicTime tick_deadline, MonotonicTime now,
                      bool woken = false);
  bool has_unread_prompt() const;
  void rejoin(RTMSQueue& queue, Transport& transport);

  Options options_;
  Poller poller_;
  Scheduler scheduler_;
  // Declared before transports_ so reader slots naming the WakeReceiver are
  // released before wake_wait_ destroys the receiver.
  WakeChannelWait wake_wait_;
  std::vector<Transport> transports_;
  std::vector<std::uint16_t> watchers_;
  std::vector<std::uint16_t> prompt_watchers_;
  std::vector<FdWatch> fd_watches_;
  Activity activity_;
  bool backlog_{false};
  bool backlog_woken_{false};
};

}  // namespace detail

// The loop that runs on the robot.
//
// Timers come from the OS clock through the poller. Drains run before each
// timer dispatch, plus on a fixed tick (POLL) or on prompt-watcher wakes via
// WakeReceiver (ON_PUBLISH). watch_fd() wakes the same wait for external
// process plumbing (e.g. a stop signal).
template <RecorderPolicy Recorder = NullRecorder>
class RealtimeEventLoop
    : public EventLoopBase<RealtimeEventLoop<Recorder>, Recorder,
                           detail::RealtimeEventLoopCore> {
  using Base = EventLoopBase<RealtimeEventLoop<Recorder>, Recorder,
                             detail::RealtimeEventLoopCore>;
  friend Base;

 public:
  using Options = typename Base::Options;
  using Activity = typename Base::Activity;
  using WakeLoss = typename Base::WakeLoss;

  // Fixes the origin at construction so initial schedules built from
  // monotonic_now() match replay.
  explicit RealtimeEventLoop(Options options = Options{})
      : Base{typename Base::CoreArgsTag{}, options} {}

  explicit RealtimeEventLoop(Recorder recorder, Options options = Options{})
      : Base{typename Base::WithRecorderTag{}, std::move(recorder), options} {}
};

}  // namespace talos::event
