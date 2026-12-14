#pragma once

/*
 * Publishes one node's shape and activity into the live registry.
 *
 * Runs on a background thread (never as an event source, so observability does
 * not alter manifests or replay logs), reading only the loop's lock-free
 * atomics and immutable manifest. The one exception is the row's dispatch
 * count, stored from the loop thread via event::DispatchObserver so a busy host
 * cannot starve the launcher's stall check.
 *
 * Construct after the loop so reverse destruction order joins this thread
 * before the loop's counters go away. A registry open failure is logged once
 * and ignored rather than preventing the node from running.
 */

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <stop_token>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/events/dispatch_observer.h"
#include "talOS/events/manifest.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/registry.h"
#include "talOS/process/realtime_outcome.h"

namespace talos::introspect {

// Full refresh cadence for a running node's reporter (20 refreshes per
// kLivenessTimeout so a starved background thread never loses its row).
inline constexpr std::chrono::milliseconds kRefreshPeriod{250};
inline constexpr int kMinRefreshesPerLivenessTimeout = 20;
static_assert(kRefreshPeriod * kMinRefreshesPerLivenessTimeout <=
                  kLivenessTimeout,
              "a starved reporter must not lose its row");

class Reporter {
 public:
  // A topic owned directly by the node rather than through the event loop.
  // Callbacks run on the reporting thread and must be lock-free.
  struct ExtraSource {
    event::SourceKind kind{event::SourceKind::SENDER};
    std::string name;
    std::uint32_t message_bytes{0};
    std::uint32_t alignment{0};
    std::uint32_t flags{0};  // naming::kSourceFlag*

    std::function<std::uint64_t()> events;
    std::function<std::uint64_t()> dropped;
    std::function<std::uint64_t()> wake_failures;
  };

  // One of the node's Targets (talOS/devices/target.h): policy source names
  // and lock-free reader of the last selected index (-1 for none).
  struct Selection {
    std::vector<std::string> sources;
    std::function<std::int32_t()> selected;
  };

  struct Options {
    std::string name;
    std::string target;
    std::uint64_t session_id{0};
    bool simulation{false};
    bool replay{false};

    std::vector<ExtraSource> extra;
    // `topic` views are not copied and must outlive the Reporter.
    std::vector<EndpointAttribute> endpoints;
    std::vector<Selection> selections;
    std::function<bool()> outputs_held;
    std::chrono::milliseconds period{kRefreshPeriod};
    std::string registry_path{kRegistryPath};
    // Tests only: false leaves event-log flags to LogWriterOptions::gap_flags.
    bool copy_recording{true};
  };

  explicit Reporter(Options options);

  template <typename Loop>
  Reporter(Loop& loop, Options options) : Reporter(std::move(options)) {
    start(loop);
  }

  // Call after construction, before running the loop. Caller must keep the
  // loop and sampled nodes alive until this Reporter is destroyed, and destroy
  // it only while the loop is not running.
  template <typename Loop>
  void start(Loop& loop, std::vector<ExtraSource> extra,
             std::vector<EndpointAttribute> endpoints,
             std::vector<Selection> selections,
             std::function<bool()> outputs_held = {}) {
    stop();
    options_.extra = std::move(extra);
    options_.endpoints = std::move(endpoints);
    options_.selections = std::move(selections);
    options_.outputs_held = std::move(outputs_held);
    start(loop);
  }

  template <typename Loop>
  void start(Loop& loop) {
    start_with_view(MakeLoopView(loop));
  }

  ~Reporter();
  void stop();

  Reporter(const Reporter&) = delete;
  Reporter& operator=(const Reporter&) = delete;

  // Publishes the loop's realtime outcome once after ConfigureRealtime.
  void set_realtime(const process::RealtimeOutcome& outcome);

  // True once the slot has been claimed and the topology written.
  bool published() const { return published_.load(std::memory_order_acquire); }

  // Total reporting-thread wait wakeups, for measuring reporting overhead.
  std::uint64_t wakeups() const {
    return wakeups_.load(std::memory_order_relaxed);
  }

  // Row `flags` word and generation handle (all null without a row).
  NodeRegistration::FlagsWord row_flags();

  const std::string& error() const { return error_; }

 private:
  struct RecordingState {
    bool failed{false};
    bool capped{false};
    bool gap{false};
  };

  struct WakeLossSample {
    std::uint64_t wake_failures{0};
    std::uint64_t stalled_arms{0};
    std::uint64_t wake_fallbacks{0};
  };

  // Type-erased non-owning function table bridging any EventLoop type to the
  // out-of-line reporter implementation without heap allocation.
  struct LoopView {
    void* instance{nullptr};
    bool (*running)(void*){nullptr};
    event::Manifest (*manifest)(void*){nullptr};
    std::vector<std::uint32_t> (*source_flags)(void*){nullptr};
    void (*sample_sources)(void*, NodeRegistration&){nullptr};
    std::optional<RecordingState> (*recording)(void*){nullptr};
    std::optional<WakeLossSample> (*wake_loss)(void*){nullptr};
    void (*set_dispatch_observer)(void*, event::DispatchObserver*){nullptr};
  };

  template <typename Loop>
  static LoopView MakeLoopView(Loop& loop) {
    return LoopView{
        .instance = &loop,
        .running = [](void* p) { return static_cast<Loop*>(p)->running(); },
        .manifest = [](void* p) { return static_cast<Loop*>(p)->manifest(); },
        .source_flags =
            [](void* p) { return LoopSourceFlags(*static_cast<Loop*>(p)); },
        .sample_sources =
            [](void* p, NodeRegistration& reg) {
              auto& l = *static_cast<Loop*>(p);
              const auto* counters = l.source_counters();
              const std::size_t count = l.source_counter_count();
              for (std::size_t i = 0; i < count; ++i) {
                const auto& s = counters[i];
                reg.set_source(
                    static_cast<std::uint32_t>(i),
                    s.events.load(std::memory_order_relaxed),
                    s.dropped.load(std::memory_order_relaxed),
                    s.sequence.load(std::memory_order_relaxed),
                    s.last_now_ns.load(std::memory_order_relaxed),
                    s.last_latency_ns.load(std::memory_order_relaxed),
                    s.max_latency_ns.load(std::memory_order_relaxed),
                    s.last_exec_ns.load(std::memory_order_relaxed),
                    s.max_exec_ns.load(std::memory_order_relaxed),
                    s.timer_overrun_count.load(std::memory_order_relaxed));
              }
            },
        .recording = [](void* p) -> std::optional<RecordingState> {
          if constexpr (requires(Loop& l) {
                          l.recorder().failed();
                          l.recorder().capped();
                          l.recorder().gaps();
                        }) {
            auto& rec = static_cast<Loop*>(p)->recorder();
            return RecordingState{rec.failed(), rec.capped(), rec.gaps() > 0};
          } else {
            return std::nullopt;
          }
        },
        .wake_loss = [](void* p) -> std::optional<WakeLossSample> {
          if constexpr (requires(Loop& l) { l.wake_loss(); }) {
            const auto loss = static_cast<Loop*>(p)->wake_loss();
            return WakeLossSample{loss.wake_failures, loss.stalled_arms,
                                  loss.wake_fallbacks};
          } else {
            return std::nullopt;
          }
        },
        .set_dispatch_observer =
            [](void* p, event::DispatchObserver* observer) {
              static_cast<Loop*>(p)->set_dispatch_observer(observer);
            },
    };
  }

  // Stores the loop's dispatch count in the row from the loop thread.
  struct ProgressObserver final : event::DispatchObserver {
    NodeRegistration* registration{nullptr};
    void on_dispatch_count(std::uint64_t count) noexcept override;
  };

  void start_with_view(LoopView loop);
  void run(LoopView loop, const std::stop_token& stop);
  void sample(LoopView loop, NodeRegistration& registration);
  void detach();
  void pause(const std::stop_token& stop, std::chrono::milliseconds period);

  Options options_;
  std::size_t loop_sources_{0};
  std::atomic<bool> published_{false};
  std::atomic<std::uint64_t> wakeups_{0};
  std::string error_;
  std::optional<NodeRegistration> registration_;
  ProgressObserver progress_;
  std::function<void()> detach_;
  std::mutex pause_mutex_;
  std::condition_variable_any pause_;
  std::jthread thread_;
};

}  // namespace talos::introspect
