#pragma once

#include <atomic>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <stdexcept>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "talOS/events/callback.h"
#include "talOS/events/context.h"
#include "talOS/events/delivery.h"
#include "talOS/events/dispatch_observer.h"
#include "talOS/events/manifest.h"
#include "talOS/events/recorder.h"
#include "talOS/events/scheduler.h"
#include "talOS/events/time.h"

namespace talos::event {

// The message-poll timer is owned by the realtime loop, not by user code. It
// is deliberately outside the source id space so it never lands in a manifest:
// replay has nothing to poll, and a source that exists in one mode but not the
// other would break every log comparison.
inline constexpr std::uint16_t INTERNAL_POLL_TIMER_ID = 0xFFFF;
inline constexpr std::size_t MAX_SOURCES = 0xFFFE;

// Outcome of publishing a message, as recorded in the log.
enum class SendStatus : std::uint32_t {
  OK = 0,
  DROPPED = 1,  // transport refused it (buffer full under a reliable policy)
  FAILED = 2,   // transport error
};

class RegistrationError : public std::logic_error {
 public:
  using std::logic_error::logic_error;
};

inline constexpr std::size_t kSourceCountersAlignBytes = 128;

// Live activity for one event source (lock-free atomics; relaxed stores per
// dispatch so reporting threads can read mid-run without a data race, padded
// to 128 B to eliminate adjacent-source false sharing on ARM64 and x86).
struct alignas(kSourceCountersAlignBytes) SourceCounters {
  std::atomic<std::uint64_t> events{0};    // dispatches or accepted publishes
  std::atomic<std::uint64_t> dropped{0};   // laps, skips, failures, misses
  std::atomic<std::uint64_t> sequence{0};  // last transport sequence observed
  std::atomic<std::int64_t> last_now_ns{0};
  std::atomic<std::int64_t> last_latency_ns{0};
  std::atomic<std::int64_t> max_latency_ns{0};
  std::atomic<std::int64_t> last_exec_ns{0};
  std::atomic<std::int64_t> max_exec_ns{0};
  std::atomic<std::uint64_t> timer_overrun_count{0};
  std::atomic<std::uint64_t> rejoin_failures{0};
};

static_assert(alignof(SourceCounters) == kSourceCountersAlignBytes);
static_assert(sizeof(SourceCounters) == kSourceCountersAlignBytes);

namespace detail {

// Type-erased recorder hooks allowing non-template loop cores in .cc files to
// record against any RecorderPolicy. NullRecorder installs nullptr so unlogged
// loops make no indirect call.
struct RecorderOps {
  void (*start)(void*, const Manifest&, MonotonicTime);
  void (*dispatch)(void*, const Context&, std::span<const std::byte>);
  void (*send)(void*, const Context&, std::uint16_t, std::span<const std::byte>,
               std::uint32_t, std::uint64_t);
  void (*finish)(void*, const Context&);
  void (*flush)(void*);
};

template <RecorderPolicy Recorder>
const RecorderOps* recorder_ops_for() noexcept {
  if constexpr (std::is_same_v<Recorder, NullRecorder>) {
    return nullptr;
  } else {
    static constexpr RecorderOps kOps{
        [](void* ptr, const Manifest& manifest, MonotonicTime start) {
          static_cast<Recorder*>(ptr)->start(manifest, start);
        },
        [](void* ptr, const Context& context,
           std::span<const std::byte> payload) {
          static_cast<Recorder*>(ptr)->dispatch(context, payload);
        },
        [](void* ptr, const Context& context, std::uint16_t source_id,
           std::span<const std::byte> payload, std::uint32_t status,
           std::uint64_t sequence) {
          static_cast<Recorder*>(ptr)->send(context, source_id, payload, status,
                                            sequence);
        },
        [](void* ptr, const Context& context) {
          static_cast<Recorder*>(ptr)->finish(context);
        },
        [](void* ptr) { static_cast<Recorder*>(ptr)->flush(); },
    };
    return &kOps;
  }
}

}  // namespace detail

// Non-template core shared by every loop: source registration tables, atomic
// counters, dispatch context freezing, timer-change classification, and
// recorder invocation.
class EventLoopCore {
 public:
  struct SendOutcome {
    SendStatus status{SendStatus::OK};
    std::uint64_t sequence{0};
  };

  EventLoopCore() = default;
  EventLoopCore(const EventLoopCore&) = delete;
  EventLoopCore& operator=(const EventLoopCore&) = delete;
  EventLoopCore(EventLoopCore&&) = delete;
  EventLoopCore& operator=(EventLoopCore&&) = delete;

  const Manifest& manifest() const { return manifest_; }
  // Non-null and never reallocated from begin_run() until destruction.
  const SourceCounters* source_counters() const { return counters_.get(); }
  std::size_t source_counter_count() const;
  bool latest_only(std::uint16_t id) const { return sources_[id].latest_only; }
  MonotonicTime start_time() const { return start_time_; }
  const Context& context() const { return context_; }
  bool in_dispatch() const { return active_loop_ == this; }
  bool running() const { return running_; }
  std::uint64_t dispatch_count() const;
  // Null detaches; observer must remain valid until detached outside dispatch.
  void set_dispatch_observer(DispatchObserver* observer);
  // Marks watcher `id` prompt (ON_PUBLISH). Must be called before run().
  void set_prompt(std::uint16_t id);
  bool prompt(std::uint16_t id) const;

 protected:
  ~EventLoopCore() = default;

  struct Source {
    Registration registration;
    Thunk callback;
    std::vector<std::byte> buffer;  // staging for watcher payloads
    bool latest_only{false};
    bool prompt{false};  // set_prompt
  };

  std::vector<Source>& sources() { return sources_; }
  const std::vector<Source>& sources() const { return sources_; }
  Source& source(std::uint16_t id) { return sources_[id]; }

  void bind_hooks(void* recorder_ptr, const detail::RecorderOps* recorder_ops,
                  const void* clock_ptr,
                  MonotonicTime (*clock_now)(const void*)) noexcept {
    recorder_ptr_ = recorder_ptr;
    recorder_ops_ = recorder_ops;
    clock_ptr_ = clock_ptr;
    clock_now_ = clock_now;
  }

  // Default CRTP hooks overridden (hidden) by concrete loop cores as needed.
  void on_register(const Registration&) {}
  void on_exit_requested() {}
  void on_handler_exit() {}
  void on_read(std::uint16_t, MonotonicTime, MonotonicTime, std::uint64_t) {}

  void record_operation(EventKind kind, std::uint16_t id,
                        MonotonicTime deadline = {}, Duration period = {});
  void arm_scheduled_timer(Scheduler& scheduler, std::uint16_t id,
                           MonotonicTime deadline, Duration period);
  void disarm_scheduled_timer(Scheduler& scheduler, std::uint16_t id);
  bool timer_change_is_recorded(std::uint16_t id, bool armed,
                                MonotonicTime deadline, Duration period);

  void set_start_time(MonotonicTime start);
  bool registration_closed() const { return registration_closed_; }
  void mark_stopped() { running_ = false; }

  // Refuses re-entrant or concurrent runs and flags cross-thread timer edits.
  class RunScope {
   public:
    explicit RunScope(EventLoopCore& loop);
    ~RunScope();
    RunScope(const RunScope&) = delete;
    RunScope& operator=(const RunScope&) = delete;

   private:
    EventLoopCore& loop_;
  };

  void begin_run();
  void end_run(MonotonicTime now);

  void dispatch_timer(std::uint16_t id, MonotonicTime deadline,
                      MonotonicTime now, std::uint64_t cycles);
  void dispatch_message(std::uint16_t id, MonotonicTime event_time,
                        MonotonicTime now, std::uint64_t sequence,
                        std::uint64_t dropped,
                        std::span<const std::byte> payload,
                        MonotonicTime publish_time);

  void count_dropped(std::uint16_t id, std::uint64_t count);
  void count_timer_overrun(std::uint16_t id, std::uint64_t count);
  std::uint64_t count_rejoin_failure(std::uint16_t id);

  bool finish_send(std::uint16_t id, std::span<const std::byte> bytes,
                   SendOutcome outcome);
  bool can_record_read(std::uint16_t source_id) const;
  void record_read_entry(std::uint16_t source_id, MonotonicTime now,
                         MonotonicTime publish_time, std::uint64_t sequence);
  std::uint16_t add_source_entry(SourceKind kind, std::string_view name,
                                 std::uint32_t message_bytes,
                                 std::uint32_t alignment,
                                 const schema::Identity& schema, Thunk callback,
                                 bool latest_only);
  void pop_last_source();

 private:
  void invoke(const Context& context, std::span<const std::byte> payload);
  SourceCounters* counter(std::uint16_t id);
  std::uint64_t next_dispatch_index();

  std::vector<Source> sources_;
  Manifest manifest_;
  std::unique_ptr<SourceCounters[]> counters_;
  void* recorder_ptr_{nullptr};
  const detail::RecorderOps* recorder_ops_{nullptr};
  const void* clock_ptr_{nullptr};
  MonotonicTime (*clock_now_)(const void*){nullptr};

  Context context_{};
  // Written only by the loop thread; any thread may read it.
  std::atomic<std::uint64_t> dispatch_index_{0};
  std::atomic<DispatchObserver*> dispatch_observer_{nullptr};
  MonotonicTime start_time_{};
  inline static thread_local EventLoopCore* active_loop_{nullptr};
  std::atomic<bool> running_{false};
  std::atomic<bool> in_run_{false};
  bool registration_closed_{false};
};

// Shared CRTP shell for every loop: binds a RecorderPolicy to EventLoopCore
// and wires registration, monotonic_now, send_message, exit, and record_read
// to the concrete loop without virtual dispatch.
//
// The derived loop (or its Core base) supplies:
//   MonotonicTime now_impl() const
//   void on_register(const Registration&)          (optional side table setup)
//   SendOutcome send_impl(uint16_t id, std::span<const std::byte>)
//   void on_exit_requested()                        (wake a blocked wait)
template <typename Derived, RecorderPolicy Recorder,
          typename Core = EventLoopCore>
class EventLoopBase : public Core {
 public:
  EventLoopBase()
    requires std::same_as<Core, EventLoopCore>
  {
    attach_hooks();
  }

  explicit EventLoopBase(Recorder recorder)
    requires std::same_as<Core, EventLoopCore>
      : recorder_{std::move(recorder)} {
    attach_hooks();
  }

  EventLoopBase(const EventLoopBase&) = delete;
  EventLoopBase& operator=(const EventLoopBase&) = delete;
  EventLoopBase(EventLoopBase&&) = delete;
  EventLoopBase& operator=(EventLoopBase&&) = delete;

  Recorder& recorder() { return recorder_; }

  // The only clock a handler may read. Frozen for the duration of a dispatch
  // so that two reads inside one callback cannot disagree.
  MonotonicTime monotonic_now() const {
    if (this->in_dispatch()) {
      return this->context().now;
    }
    return this->registration_closed() ? derived().now_impl()
                                       : this->start_time();
  }

  std::uint16_t register_timer(std::string_view name, Thunk callback) {
    return add_source(SourceKind::TIMER, name, 0, 0, {}, callback);
  }

  std::uint16_t register_watcher(std::string_view topic,
                                 std::uint32_t message_bytes,
                                 std::uint32_t alignment,
                                 const schema::Identity& schema, Thunk callback,
                                 bool latest_only = false) {
    return add_source(SourceKind::WATCHER, topic, message_bytes, alignment,
                      schema, callback, latest_only);
  }

  std::uint16_t register_sender(std::string_view topic,
                                std::uint32_t message_bytes,
                                std::uint32_t alignment,
                                const schema::Identity& schema) {
    return add_source(SourceKind::SENDER, topic, message_bytes, alignment,
                      schema, Thunk{});
  }

  bool send_message(std::uint16_t id, std::span<const std::byte> bytes) {
    return this->finish_send(id, bytes, derived().send_impl(id, bytes));
  }

  // Safe from a handler or another thread, but not from a signal handler.
  void exit() {
    if (this->in_dispatch()) {
      derived().on_handler_exit();
      this->record_operation(EventKind::HANDLER_EXIT,
                             this->context().source_id);
    }
    this->mark_stopped();
    derived().on_exit_requested();
  }

  // Records that the current dispatch used the value of watcher `source_id`
  // published at `publish_time` with RTMS `sequence`, as of `now`.
  void record_read(std::uint16_t source_id, MonotonicTime now,
                   MonotonicTime publish_time, std::uint64_t sequence) {
    if (!this->can_record_read(source_id)) {
      return;
    }
    derived().on_read(source_id, now, publish_time, sequence);
    this->record_read_entry(source_id, now, publish_time, sequence);
  }

 protected:
  struct CoreArgsTag {};
  struct WithRecorderTag {};

  template <typename... Args>
  explicit EventLoopBase(CoreArgsTag, Args&&... args)
      : Core(std::forward<Args>(args)...) {
    attach_hooks();
  }

  template <typename... Args>
  EventLoopBase(WithRecorderTag, Recorder recorder, Args&&... args)
      : Core(std::forward<Args>(args)...), recorder_{std::move(recorder)} {
    attach_hooks();
  }

  ~EventLoopBase() { this->bind_hooks(nullptr, nullptr, nullptr, nullptr); }

  Derived& derived() { return static_cast<Derived&>(*this); }
  const Derived& derived() const { return static_cast<const Derived&>(*this); }

 private:
  void attach_hooks() noexcept {
    this->bind_hooks(&recorder_, detail::recorder_ops_for<Recorder>(), this,
                     &ReadClock);
  }

  static MonotonicTime ReadClock(const void* instance) {
    return static_cast<const Derived*>(instance)->now_impl();
  }

  std::uint16_t add_source(SourceKind kind, std::string_view name,
                           std::uint32_t message_bytes, std::uint32_t alignment,
                           const schema::Identity& schema, Thunk callback,
                           bool latest_only = false) {
    const std::uint16_t id = this->add_source_entry(
        kind, name, message_bytes, alignment, schema, callback, latest_only);
    try {
      derived().on_register(this->manifest().back());
    } catch (...) {
      this->pop_last_source();
      throw;
    }
    return id;
  }

  Recorder recorder_{};
};

// What a handler is allowed to assume about the loop it was given. Robot code
// is templated on the loop type and constrained by this, so the same handlers
// compile against the realtime, simulated and replay loops.
template <typename T>
concept EventLoopLike =
    requires(T loop, std::uint16_t id, std::span<const std::byte> bytes) {
      { loop.monotonic_now() } -> std::same_as<MonotonicTime>;
      { loop.context() } -> std::same_as<const Context&>;
      { loop.send_message(id, bytes) } -> std::same_as<bool>;
      { loop.exit() } -> std::same_as<void>;
    };

}  // namespace talos::event
