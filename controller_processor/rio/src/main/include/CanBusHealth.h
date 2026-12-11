#pragma once

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string_view>
#include <thread>
#include <utility>

#include "RioLog.h"
#include "hardware/config.h"
#include "hardware/messages.h"

// Off-loop CAN bus health tracking ("rio" in slot 0 + configured CANivores in
// hardware::CanBuses order; see README.md).
//
// Vendor bus-status calls (HAL_CAN_GetCANStatus, CANBus::GetStatus) run only on
// CanBusSampler's background thread and publish onto a per-config Board. The
// loop thread try-locks Board in Poll() (zero alloc, no blocking) and
// classifies each bus as kOk/kPending/kFailed/kStale (stale after kStaleReads *
// buses * kSamplePeriodUs). Simulation reports kSimulated; empty configs report
// kNone.
namespace talos::rio {

class CanBusHealth {
 public:
  static constexpr uint64_t kSamplePeriodUs = 100'000;
  static constexpr uint64_t kStaleReads = 3;
  static constexpr std::size_t kMaxBuses = hardware::kMaxCanBuses;
  // A bus name is at most 63 bytes (hardware::Validate).
  static constexpr std::size_t kMaxNameSize = 64;

  // One bus status read: whether its status was OK, the utilization it
  // reported (0 to 1) and its counters as the vendor reports them, and the
  // vendor status name (a static string) for the console.
  struct Sample {
    bool ok{false};
    double utilization_frac{0.0};
    uint32_t bus_off_count{0};
    uint32_t transmit_buffer_full_count{0};
    uint32_t receive_error_count{0};
    uint32_t transmit_error_count{0};
    const char* status{nullptr};
  };

  // The RoboRIO bus's read from what HAL_CAN_GetCANStatus returned: a
  // nonzero `status` is a failed read, never an exception.
  static Sample FromHal(float utilization_frac, uint32_t bus_off_count,
                        uint32_t transmit_buffer_full_count,
                        uint32_t receive_error_count,
                        uint32_t transmit_error_count, int32_t status);

  enum class Event : uint8_t {
    // The bus's slot stopped reading kOk: a failed read, or stale.
    kFailing,
    // It reads kOk again, ending the spell.
    kRecovered,
  };

  // What Poll reports for bus `bus`: the event; the last read's status name
  // (nullptr for a bus never read); whether a kFailing was for staleness
  // rather than a failed read; and the failed reads in the spell so far
  // (kRecovered: all of them).
  struct Change {
    std::size_t bus{0};
    Event event{Event::kFailing};
    const char* status{nullptr};
    bool stale{false};
    uint64_t spell_failures{0};
  };

 private:
  struct Published {
    bool read{false};
    bool ok{false};
    // The last good read's figures; read_state unused.
    hardware::CanBusSample figures{};
    uint64_t started_us{0};
    const char* status{nullptr};
    uint64_t failed_reads{0};
  };

 public:
  // Per-configuration board shared between CanBusHealth and its reader thread.
  // Bus names are immutable after build; an abandoned reader writes only to its
  // detached Board.
  class Board {
   public:
    std::size_t bus_count() const { return count_; }
    std::string_view bus(std::size_t index) const {
      return {names_[index].data(), sizes_[index]};
    }

    // Reader thread (zero alloc): picks next bus under lock, calls `read`
    // without holding mutex_, then publishes. Returns false once stopped.
    template <typename ReadBus>
    bool SampleNext(uint64_t now_us, ReadBus&& read) {
      auto fn = [&](std::string_view bus_name) {
        return std::forward<ReadBus>(read)(bus_name);
      };
      return SampleNextImpl(
          now_us, &fn, [](void* ctx, std::string_view bus_name) -> Sample {
            return (*static_cast<decltype(fn)*>(ctx))(bus_name);
          });
    }

    // Waits `period` or until stopped; false once stopped.
    bool WaitPeriod(std::chrono::microseconds period);
    // Marks reader exited; returns true if already abandoned.
    bool Exit();
    bool exited();

    // Stops reader and waits up to `bound`. On timeout, marks abandoned and
    // invokes `on_abandon(in_flight_bus)` under mutex_ before returning false.
    template <typename OnAbandon>
    bool StopAndWait(std::chrono::microseconds bound, OnAbandon&& on_abandon) {
      auto fn = [&](std::string_view bus_name) {
        std::forward<OnAbandon>(on_abandon)(bus_name);
      };
      return StopAndWaitImpl(bound, &fn,
                             [](void* ctx, std::string_view bus_name) {
                               (*static_cast<decltype(fn)*>(ctx))(bus_name);
                             });
    }

   private:
    friend class CanBusHealth;
    using ReadFn = Sample (*)(void* ctx, std::string_view bus_name);
    using AbandonFn = void (*)(void* ctx, std::string_view bus_name);

    bool SampleNextImpl(uint64_t now_us, void* ctx, ReadFn read);
    bool StopAndWaitImpl(std::chrono::microseconds bound, void* ctx,
                         AbandonFn on_abandon);
    // Building only, before the Board is shared.
    void Add(std::string_view name);

    std::array<std::array<char, kMaxNameSize>, kMaxBuses> names_{};
    std::array<std::size_t, kMaxBuses> sizes_{};
    std::size_t count_{0};

    // Under the mutex.
    std::mutex mutex_;
    std::condition_variable wake_;
    std::condition_variable exit_;
    bool stop_{false};
    bool exited_{false};
    bool abandoned_{false};
    bool reading_{false};
    std::size_t reading_index_{0};
    std::size_t next_{0};
    std::array<Published, kMaxBuses> published_{};
  };

  // Builds a new Board in hardware::CanBuses order (none for sim or empty
  // config). Allocates; never runs concurrently with Poll().
  void Configure(const hardware::Config& config, bool simulation);
  std::shared_ptr<Board> board() const { return board_; }
  std::size_t bus_count() const { return board_ ? board_->count_ : 0; }
  std::string_view bus(std::size_t index) const { return board_->bus(index); }
  uint64_t StaleUs() const {
    return kStaleReads * bus_count() * kSamplePeriodUs;
  }

  // Test helper: steps SampleNext on the current Board.
  template <typename ReadBus>
  void SampleNext(uint64_t now_us, ReadBus&& read) {
    const std::shared_ptr<Board> board = board_;
    if (board) board->SampleNext(now_us, std::forward<ReadBus>(read));
  }

  // Loop thread (try-lock only, zero alloc): snapshots published reads,
  // updates Slot() states, and invokes `on_change(Change)` on kOk transitions.
  template <typename OnChange>
  void Poll(uint64_t now_us, OnChange&& on_change) {
    auto fn = [&](const Change& change) {
      std::forward<OnChange>(on_change)(change);
    };
    PollImpl(now_us, &fn, [](void* ctx, const Change& change) {
      (*static_cast<decltype(fn)*>(ctx))(change);
    });
  }

  // Last polled health for slot `index` (kSimulated in sim; kNone out of
  // range).
  hardware::CanBusSample Slot(std::size_t index) const;

 private:
  using ChangeFn = void (*)(void* ctx, const Change& change);
  void PollImpl(uint64_t now_us, void* ctx, ChangeFn on_change);

  struct Spell {
    bool failing{false};
    uint64_t last_ok_failed_reads{0};
  };

  std::shared_ptr<Board> board_;
  std::size_t simulated_buses_{0};
  // Loop-thread state.
  std::array<Published, kMaxBuses> snapshot_{};
  std::array<hardware::CanBusSample, kMaxBuses> samples_{};
  std::array<Spell, kMaxBuses> spells_{};
  bool polled_{false};
  uint64_t first_poll_us_{0};
};

// Posts a CAN bus's slot leaving or returning to OK. Loop thread: a bounded
// format into the event, no allocation. Keyed per (bus, failing/recovered)
// under LogKind::kCanBusStatus so multi-bus faults and a bus's own
// failing <-> recovered transitions never suppress or overwrite each other.
void LogCanBusStatus(RioLog& log, std::string_view bus, uint64_t stale_us,
                     const CanBusHealth::Change& change);

// Background reader thread (`talos-canbus`, SCHED_OTHER nice 0) polling
// configured CAN buses for CanBusHealth (see README.md).
//
// Reconfigure() runs on the configure worker outside devices_mutex_. Stop()
// waits up to kStopBound before abandoning a reader stuck in a vendor call (up
// to kMaxStuckReaders concurrent abandoned readers); abandoned readers own
// everything they touch via shared_ptr<Board> and never reference CanBusSampler
// or PhoenixBackend.
class CanBusSampler {
 public:
  using Read = std::function<CanBusHealth::Sample(std::string_view bus)>;
  // Steady-clock microseconds, the clock of PhoenixBackend's Read.
  using Clock = uint64_t (*)();
  // One console line; called on the configure worker or the destroying
  // thread, never the loop.
  using Report = std::function<void(std::string_view line)>;
  static constexpr std::chrono::microseconds kStopBound{50'000};
  static constexpr int kMaxStuckReaders = 2;

  // The abandoned readers still blocked in a read. Shared with them, so the
  // count outlives the sampler.
  class StuckReaders {
   public:
    int count();
    // Waits until none is blocked, for at most `bound`; false if one still
    // is. For a test, which must not end with a reader still running.
    bool WaitUntilNone(std::chrono::milliseconds bound);

   private:
    friend class CanBusSampler;
    void Add();
    void Exited();

    std::mutex mutex_;
    std::condition_variable changed_;
    int count_{0};
  };

  CanBusSampler(
      CanBusHealth& health, Read read, Clock clock, Report report,
      uint64_t period_us = CanBusHealth::kSamplePeriodUs,
      std::chrono::microseconds stop_bound = kStopBound,
      std::shared_ptr<StuckReaders> stuck = std::make_shared<StuckReaders>());
  ~CanBusSampler();
  CanBusSampler(const CanBusSampler&) = delete;
  CanBusSampler& operator=(const CanBusSampler&) = delete;

  // The configure worker. When the reader cannot be created no bus is read,
  // and Poll reports each bus stale once StaleUs has passed: a configure does
  // not fail for want of CAN health.
  void Reconfigure(const hardware::Config& config, bool simulation);
  void Stop();
  bool running() const { return thread_.joinable(); }

 private:
  // The reader thread. Everything it touches it owns, so it can be abandoned
  // in `read` and still finish safely.
  static void Run(const std::shared_ptr<CanBusHealth::Board>& board,
                  const Read& read, Clock clock, uint64_t period_us,
                  const std::shared_ptr<StuckReaders>& stuck);
  // Joins the abandoned readers that have exited, freeing their slots.
  void Reap();

  CanBusHealth& health_;
  const Read read_;
  const Clock clock_;
  const Report report_;
  const uint64_t period_us_;
  const std::chrono::microseconds stop_bound_;
  const std::shared_ptr<StuckReaders> stuck_;
  // The running reader and its Board.
  std::thread thread_;
  std::shared_ptr<CanBusHealth::Board> board_;
  struct Abandoned {
    std::thread thread;
    std::shared_ptr<CanBusHealth::Board> board;
  };
  std::array<Abandoned, kMaxStuckReaders> abandoned_{};
};

}  // namespace talos::rio
