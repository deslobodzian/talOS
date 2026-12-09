#include "RioLog.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <utility>

#ifdef __linux__
#include <pthread.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace talos::rio {
namespace {

constexpr std::size_t kCacheLineBytes = 64;
constexpr std::size_t kPhaseCount = static_cast<std::size_t>(TickPhase::kCount);
constexpr std::size_t kLogKindCount = static_cast<std::size_t>(LogKind::kCount);
constexpr int kSeqlockMaxAttempts = 64;
constexpr double kNsPerUs = 1e3;
constexpr int kDrainPeriodMs = 20;
#ifdef __linux__
constexpr int kLoggerNice = 19;
#endif
constexpr uint64_t kP50Percent = 50;
constexpr uint64_t kP99Percent = 99;
constexpr uint64_t kPercentBase = 100;
constexpr std::size_t kLatencySummaryBytes = 96;
constexpr std::size_t kPhaseLineBytes = 512;
constexpr std::size_t kWorstPhaseLineBytes = 320;

// The least age that is a difference of two readings of one clock gone
// negative, not an age (RioLog::RecordCommandAge).
constexpr uint64_t kWrappedAgeUs = uint64_t{1} << 63;

uint64_t SteadyNowUs() {
  return std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace

struct RioLog::Impl {
  // Bounded multi-producer queue (Vyukov): one sequence number per cell, so
  // a producer claims a cell with one compare-exchange and never waits on the
  // consumer. The configure worker posts too, besides the loop thread.
  struct Cell {
    std::atomic<std::size_t> sequence{0};
    LogEvent event{};
  };

  struct Window {
    bool open{false};
    uint64_t start_us{0};
    uint64_t suppressed{0};
    uint32_t toggled{0};
    LogEvent last{};
  };

  struct PhaseWindow {
    uint64_t ticks{0};
    std::array<uint64_t, kPhaseCount> sum_ns{};
    std::array<uint64_t, kPhaseCount> max_ns{};
    uint32_t motors{0};
    uint32_t sensors{0};
  };

  // Per-window loop timing summary (overruns, late ticks, max work, max
  // interval, period, and the single worst-work tick's 8-phase split),
  // double-buffered in two atomic-seqlock slots indexed by `epoch & 1`.
  // The logger advances `timing_epoch_` (release) from E to E+1 only after
  // observing a published snapshot for epoch E; by single-writer happens-before
  // the loop thread will never write to epoch E-1 again, so the logger drains
  // any straggler ticks from E-1 before recycling that slot for E+1. Each slot
  // uses a fence-free atomic seqlock (seq odd acq_rel -> release payload stores
  // -> seq even release; paired with acquire loads in ReadTimingSlot) so
  // Drain() reads an indivisible snapshot with no locks, heap allocation, or
  // standalone atomic_thread_fence (-Werror=tsan).
  struct alignas(kCacheLineBytes) TimingSlot {
    std::atomic<uint64_t> seq{0};
    std::atomic<uint64_t> epoch{0};
    std::atomic<uint64_t> overruns{0};
    std::atomic<uint64_t> late_ticks{0};
    std::atomic<uint64_t> max_tick_us{0};
    std::atomic<uint64_t> max_interval_us{0};
    std::atomic<uint64_t> period_us{0};
    std::array<std::atomic<uint64_t>, kPhaseCount> worst_phase_ns{};
  };

  struct TimingSnapshot {
    bool valid{false};
    uint64_t epoch{0};
    uint64_t overruns{0};
    uint64_t late_ticks{0};
    uint64_t max_tick_us{0};
    uint64_t max_interval_us{0};
    uint64_t period_us{0};
    std::array<uint64_t, kPhaseCount> worst_phase_ns{};
  };

  // Latency: per figure, counts per kLatencyBucketUs bucket and one
  // overflow bucket (ages from kLatencyBuckets * kLatencyBucketUs), with the
  // sample count and the exact max.
  struct LatencyHistogram {
    std::array<uint32_t, kLatencyBuckets + 1> counts{};
    uint64_t samples{0};
    uint64_t max_us{0};

    void Add(uint64_t age_us) {
      const uint64_t bucket = age_us / kLatencyBucketUs;
      ++counts[bucket < kLatencyBuckets ? bucket : kLatencyBuckets];
      ++samples;
      max_us = std::max(max_us, age_us);
    }

    // "<p50>/<p99>/<max> us over <n>", or "-/-/- us over 0".
    std::string Summary() const {
      if (samples == 0) return "-/-/- us over 0";
      // Nearest rank: the upper edge of the bucket holding the ceil(p% of n)th
      // smallest sample, never above the exact max (so the overflow bucket's
      // percentiles read as the max).
      const auto percentile = [this](uint64_t percent) {
        const uint64_t rank =
            (samples * percent + (kPercentBase - 1)) / kPercentBase;
        uint64_t seen = 0;
        for (std::size_t i = 0; i < kLatencyBuckets; ++i) {
          seen += counts[i];
          if (seen >= rank) {
            return std::min((i + 1) * kLatencyBucketUs, max_us);
          }
        }
        return max_us;
      };
      char text[kLatencySummaryBytes];
      std::snprintf(text, sizeof(text), "%llu/%llu/%llu us over %llu",
                    static_cast<unsigned long long>(percentile(kP50Percent)),
                    static_cast<unsigned long long>(percentile(kP99Percent)),
                    static_cast<unsigned long long>(max_us),
                    static_cast<unsigned long long>(samples));
      return text;
    }
  };

  struct LatencyWindow {
    LatencyHistogram accepted;
    LatencyHistogram refused;
    LatencyHistogram driver_station;
  };

  struct PendingAge {
    bool present{false};
    bool accepted{false};
    uint64_t age_us{0};
  };

  explicit Impl(Sink sink_in) : sink{std::move(sink_in)} {
    static_assert((kCapacity & (kCapacity - 1)) == 0,
                  "the queue indexes cells with a mask");
    for (std::size_t i = 0; i < kCapacity; ++i) {
      cells[i].sequence.store(i, std::memory_order_relaxed);
    }
    if (!sink) {
      sink = [](std::string_view line) {
        WriteConsoleLine(SteadyNowUs(), line, stderr);
      };
    }
  }

  bool Pop(LogEvent& event) {
    std::size_t position = dequeue.load(std::memory_order_relaxed);
    for (;;) {
      Cell& cell = cells[position & (kCapacity - 1)];
      const std::size_t sequence =
          cell.sequence.load(std::memory_order_acquire);
      const auto difference =
          static_cast<std::ptrdiff_t>(sequence - (position + 1));
      if (difference == 0) {
        if (dequeue.compare_exchange_weak(position, position + 1,
                                          std::memory_order_relaxed)) {
          event = cell.event;
          cell.sequence.store(position + kCapacity, std::memory_order_release);
          return true;
        }
      } else if (difference < 0) {
        return false;
      } else {
        position = dequeue.load(std::memory_order_relaxed);
      }
    }
  }

  void FoldCommandAge() {
    if (!tick_command_age.present) return;
    auto& window = latency[latency_front];
    (tick_command_age.accepted ? window.accepted : window.refused)
        .Add(tick_command_age.age_us);
    tick_command_age.present = false;
  }

  void FoldDriverStationAge() {
    if (!tick_driver_station_age.present) return;
    latency[latency_front].driver_station.Add(tick_driver_station_age.age_us);
    tick_driver_station_age.present = false;
  }

  TimingSnapshot ReadTimingSlot(uint64_t expected_epoch) const {
    const TimingSlot& slot = timing[expected_epoch & 1u];
    for (int attempt = 0; attempt < kSeqlockMaxAttempts; ++attempt) {
      const uint64_t seq1 = slot.seq.load(std::memory_order_acquire);
      if ((seq1 & 1u) != 0) {
        std::this_thread::yield();
        continue;
      }
      TimingSnapshot snapshot{};
      snapshot.epoch = slot.epoch.load(std::memory_order_acquire);
      snapshot.overruns = slot.overruns.load(std::memory_order_acquire);
      snapshot.late_ticks = slot.late_ticks.load(std::memory_order_acquire);
      snapshot.max_tick_us = slot.max_tick_us.load(std::memory_order_acquire);
      snapshot.max_interval_us =
          slot.max_interval_us.load(std::memory_order_acquire);
      snapshot.period_us = slot.period_us.load(std::memory_order_acquire);
      for (std::size_t i = 0; i < kPhaseCount; ++i) {
        snapshot.worst_phase_ns[i] =
            slot.worst_phase_ns[i].load(std::memory_order_acquire);
      }
      const uint64_t seq2 = slot.seq.load(std::memory_order_acquire);
      if (seq1 == seq2) {
        snapshot.valid = true;
        return snapshot;
      }
      std::this_thread::yield();
    }
    return {};
  }

  void EmitPhasesAndLatency(const PhaseWindow& window,
                            const LatencyWindow& latency_window) {
    std::array<double, kPhaseCount> mean_us{};
    std::array<double, kPhaseCount> max_us{};
    for (std::size_t i = 0; i < kPhaseCount; ++i) {
      mean_us[i] = static_cast<double>(window.sum_ns[i]) /
                   static_cast<double>(window.ticks) / kNsPerUs;
      max_us[i] = static_cast<double>(window.max_ns[i]) / kNsPerUs;
    }
    const auto at = [](TickPhase phase) {
      return static_cast<std::size_t>(phase);
    };
    char text[kPhaseLineBytes];
    std::snprintf(
        text, sizeof(text),
        "[rio] tick phases: refresh mean/max %.1f/%.1f us, devices "
        "%.1f/%.1f us, control %.1f/%.1f us, health %.1f/%.1f us, other "
        "%.1f/%.1f us, link %.1f/%.1f us, driver station %.1f/%.1f us, "
        "loop %.1f/%.1f us over %llu ticks (motors=%u sensors=%u)\n",
        mean_us[at(TickPhase::kRefresh)], max_us[at(TickPhase::kRefresh)],
        mean_us[at(TickPhase::kDevices)], max_us[at(TickPhase::kDevices)],
        mean_us[at(TickPhase::kControl)], max_us[at(TickPhase::kControl)],
        mean_us[at(TickPhase::kHealth)], max_us[at(TickPhase::kHealth)],
        mean_us[at(TickPhase::kOther)], max_us[at(TickPhase::kOther)],
        mean_us[at(TickPhase::kLink)], max_us[at(TickPhase::kLink)],
        mean_us[at(TickPhase::kDriverStation)],
        max_us[at(TickPhase::kDriverStation)], mean_us[at(TickPhase::kLoop)],
        max_us[at(TickPhase::kLoop)],
        static_cast<unsigned long long>(window.ticks),
        static_cast<unsigned>(window.motors),
        static_cast<unsigned>(window.sensors));
    sink(text);
    sink("[rio] latency: command age accepted p50/p99/max " +
         latency_window.accepted.Summary() + ", refused " +
         latency_window.refused.Summary() +
         "; driver station refresh to send " +
         latency_window.driver_station.Summary() + "\n");
  }

  void WritePhases(uint64_t now_us, bool force) {
    if (phase_awaiting &&
        phase_served.load(std::memory_order_acquire) == phase_requested) {
      phase_awaiting = false;
      const uint64_t ticks = published_ticks.load(std::memory_order_relaxed);
      if (ticks > 0) {
        PhaseWindow window{};
        window.ticks = ticks;
        for (std::size_t i = 0; i < kPhaseCount; ++i) {
          window.sum_ns[i] =
              published_sum_ns[i].load(std::memory_order_relaxed);
          window.max_ns[i] =
              published_max_ns[i].load(std::memory_order_relaxed);
        }
        window.motors = published_motors.load(std::memory_order_relaxed);
        window.sensors = published_sensors.load(std::memory_order_relaxed);
        EmitPhasesAndLatency(window, latency[latency_published]);
      }
      // Empty for the loop's next switch to it, before the next request's
      // release store.
      latency[latency_published] = {};
    }
    if (force) {
      // On Stop(), the loop thread's release store to stop happens-before
      // Run()'s acquire load and this Flush(), so draining the open partial
      // window here is race-free; a flush asks for nothing further.
      if (phase_window.ticks > 0) {
        EmitPhasesAndLatency(phase_window, latency[latency_front]);
        phase_window = {};
        latency[latency_front] = {};
      }
      return;
    }
    if (!phase_clock_started) {
      phase_clock_started = true;
      next_phase_us = now_us + kPhaseWindowUs;
      return;
    }
    if (phase_awaiting || now_us < next_phase_us) return;
    // The window closes at the loop's next tick, which the next drain prints.
    ++phase_requested;
    phase_request.store(phase_requested, std::memory_order_release);
    phase_awaiting = true;
    next_phase_us = now_us + kPhaseWindowUs;
  }

  void WriteCoalesced(Window& window, uint64_t now_us) {
    std::string line = Format(window.last);
    line.pop_back();  // the newline
    line += " [" + std::to_string(window.suppressed) +
            " changes coalesced since the previous line";
    if (window.toggled != 0)
      line += "; bits toggled: " + DecodeTalonFaultBits(window.toggled);
    line += "]\n";
    sink(line);
    // Still changing: keep the window, so the next line is a second away.
    window.start_us = now_us;
    window.suppressed = 0;
    window.toggled = 0;
  }

  void Handle(const LogEvent& event, uint64_t now_us) {
    const auto kind = static_cast<std::size_t>(event.kind);
    if (kind >= windows.size()) return;
    Window& window =
        windows[kind][std::min<std::size_t>(event.index, kKeysPerKind - 1)];
    const uint32_t toggled =
        event.kind == LogKind::kMotorFault ? event.value ^ event.previous : 0;
    const bool expired =
        now_us >= window.start_us && now_us - window.start_us >= kWindowUs;
    if (window.open && (!expired || window.suppressed > 0)) {
      ++window.suppressed;
      window.toggled |= toggled;
      window.last = event;
      // An expired window still holding changes ends with this one: its
      // coalesced line, never a bare change line that would lose the count.
      if (expired) WriteCoalesced(window, now_us);
      return;
    }
    sink(Format(event));
    window.open = true;
    window.start_us = now_us;
    window.suppressed = 0;
    window.toggled = 0;
  }

  void WriteDue(uint64_t now_us, bool force) {
    for (auto& kind : windows) {
      for (auto& window : kind) {
        if (!window.open) continue;
        if (!force && (now_us < window.start_us ||
                       now_us - window.start_us < kWindowUs)) {
          continue;
        }
        if (window.suppressed == 0) {
          window.open = false;
          continue;
        }
        WriteCoalesced(window, now_us);
      }
    }

    WritePhases(now_us, force);
    if (!force && now_us < next_summary_us) return;
    next_summary_us = now_us + kWindowUs;
    const uint64_t dropped_now = dropped.load(std::memory_order_relaxed);
    if (dropped_now != reported_dropped) {
      sink("[rio] log queue full: " +
           std::to_string(dropped_now - reported_dropped) +
           " events dropped (total " + std::to_string(dropped_now) + ")\n");
      reported_dropped = dropped_now;
    }
    // The maxima, counts and worst-tick phase split cover this window only.
    // Read the current slot first: if the loop thread has already published
    // into `timing_current_epoch`, its single-writer happens-before guarantees
    // the previous slot (`timing_current_epoch - 1`) is quiescent and can be
    // drained of any stragglers before `timing_epoch` advances and recycles
    // that slot.
    const uint64_t current_epoch = timing_current_epoch;
    const TimingSnapshot curr_check = ReadTimingSlot(current_epoch);
    const bool curr_active =
        curr_check.valid && curr_check.epoch == current_epoch;

    TimingSnapshot prev{};
    bool prev_present = false;
    if (current_epoch > 1) {
      prev = ReadTimingSlot(current_epoch - 1);
      if (!prev.valid) {
        // Loop thread is mid-seqlock in the previous slot (only possible when
        // !curr_active): retry on the next drain without advancing the epoch.
        if (!force) next_summary_us = now_us;
        return;
      }
      prev_present = prev.epoch == current_epoch - 1;
    }

    const uint64_t straggler_overruns =
        prev_present && prev.overruns > prev_reported_overruns
            ? prev.overruns - prev_reported_overruns
            : 0;
    const uint64_t straggler_late =
        prev_present && prev.late_ticks > prev_reported_late_ticks
            ? prev.late_ticks - prev_reported_late_ticks
            : 0;

    TimingSnapshot curr{};
    bool curr_present = false;
    if (curr_active) {
      // Previous slot is now drained and quiescent; advance timing_epoch so
      // subsequent ticks write to the other slot while we take the final read
      // of `current_epoch`.
      timing_epoch.store(current_epoch + 1, std::memory_order_release);
      curr = ReadTimingSlot(current_epoch);
      if (!curr.valid || curr.epoch != current_epoch) {
        // A straggler was mid-seqlock for all 64 yields; report `curr_check`
        // now and catch the straggler's delta from `prev` on the next window.
        curr = curr_check;
      }
      curr_present = true;
      prev_reported_overruns = curr.overruns;
      prev_reported_late_ticks = curr.late_ticks;
      timing_current_epoch = current_epoch + 1;
    } else {
      // No tick has finished writing to `current_epoch` yet; keep the epoch
      // open so `current_epoch - 1` stays reserved for any in-flight straggler.
      if (prev_present) {
        prev_reported_overruns += straggler_overruns;
        prev_reported_late_ticks += straggler_late;
      }
      if (!curr_check.valid && !force) {
        next_summary_us = now_us;
      }
    }

    const uint64_t curr_overruns = curr_present ? curr.overruns : 0;
    const uint64_t curr_late = curr_present ? curr.late_ticks : 0;
    const uint64_t delta_overruns = straggler_overruns + curr_overruns;
    const uint64_t delta_late = straggler_late + curr_late;
    if (delta_overruns > 0 || delta_late > 0) {
      reported_overruns += delta_overruns;
      reported_late_ticks += delta_late;
      const bool use_prev = straggler_overruns > 0 || straggler_late > 0;
      const bool use_curr = curr_overruns > 0 || curr_late > 0;
      // Pick the worst work (and its own phase split) from the window(s) that
      // actually contributed a fault, never pairing a fault with a clean
      // window.
      const bool pick_prev_work =
          use_prev && (!use_curr || prev.max_tick_us > curr.max_tick_us);
      const uint64_t reported_max_tick =
          pick_prev_work ? prev.max_tick_us : curr.max_tick_us;
      const std::array<uint64_t, kPhaseCount> worst_ns =
          pick_prev_work ? prev.worst_phase_ns : curr.worst_phase_ns;
      const uint64_t reported_max_interval =
          std::max(use_prev ? prev.max_interval_us : uint64_t{0},
                   use_curr ? curr.max_interval_us : uint64_t{0});
      const uint64_t reported_period =
          use_curr ? curr.period_us : prev.period_us;
      const auto at = [](TickPhase phase) {
        return static_cast<std::size_t>(phase);
      };
      char phases[kWorstPhaseLineBytes];
      std::snprintf(
          phases, sizeof(phases),
          "; worst tick phases: refresh %.1f us, devices %.1f us, control %.1f "
          "us, health %.1f us, other %.1f us, link %.1f us, driver station "
          "%.1f us, loop %.1f us\n",
          static_cast<double>(worst_ns[at(TickPhase::kRefresh)]) / kNsPerUs,
          static_cast<double>(worst_ns[at(TickPhase::kDevices)]) / kNsPerUs,
          static_cast<double>(worst_ns[at(TickPhase::kControl)]) / kNsPerUs,
          static_cast<double>(worst_ns[at(TickPhase::kHealth)]) / kNsPerUs,
          static_cast<double>(worst_ns[at(TickPhase::kOther)]) / kNsPerUs,
          static_cast<double>(worst_ns[at(TickPhase::kLink)]) / kNsPerUs,
          static_cast<double>(worst_ns[at(TickPhase::kDriverStation)]) /
              kNsPerUs,
          static_cast<double>(worst_ns[at(TickPhase::kLoop)]) / kNsPerUs);
      sink("[rio] loop timing: " + std::to_string(delta_overruns) +
           " overruns (work longer than the period), " +
           std::to_string(delta_late) +
           " late ticks (started over 1.5 periods after the previous) since "
           "the last report; totals " +
           std::to_string(reported_overruns) + " and " +
           std::to_string(reported_late_ticks) + "; max work " +
           std::to_string(reported_max_tick) + " us, max interval " +
           std::to_string(reported_max_interval) + " us, period " +
           std::to_string(reported_period) + " us" + phases);
    }
  }

  void Run(RioLog& owner) {
#ifdef __linux__
    // Below every other thread of the program, the loop thread above all.
    pthread_setname_np(pthread_self(), "talos-log");
    setpriority(PRIO_PROCESS, static_cast<id_t>(syscall(SYS_gettid)),
                kLoggerNice);
#endif
    while (!stop.load(std::memory_order_acquire)) {
      owner.Drain(SteadyNowUs());
      std::this_thread::sleep_for(std::chrono::milliseconds{kDrainPeriodMs});
    }
    owner.Flush(SteadyNowUs());
  }

  Sink sink;
  std::array<Cell, kCapacity> cells{};
  alignas(kCacheLineBytes) std::atomic<std::size_t> enqueue{0};
  alignas(kCacheLineBytes) std::atomic<std::size_t> dequeue{0};
  std::atomic<uint64_t> dropped{0};
  std::atomic<uint64_t> overruns{0};
  std::atomic<uint64_t> late_ticks{0};

  // Tick phases. Loop-thread state: this tick's phases and the open window.
  std::array<uint64_t, kPhaseCount> tick_phase_ns{};
  // This tick's phases summed, and that sum and the time at the last boundary.
  uint64_t tick_total_ns{0};
  uint64_t boundary_total_ns{0};
  uint64_t boundary_ns{0};
  uint32_t tick_motors{0};
  uint32_t tick_sensors{0};
  PhaseWindow phase_window{};
  uint32_t phase_served_local{0};
  // The handed-over window: the loop thread stores it, then `phase_served`
  // (release) once `phase_request` differs from what it last served.
  std::atomic<uint32_t> phase_request{0};
  std::atomic<uint32_t> phase_served{0};
  std::atomic<uint64_t> published_ticks{0};
  std::array<std::atomic<uint64_t>, kPhaseCount> published_sum_ns{};
  std::array<std::atomic<uint64_t>, kPhaseCount> published_max_ns{};
  std::atomic<uint32_t> published_motors{0};
  std::atomic<uint32_t> published_sensors{0};

  std::atomic<uint64_t> timing_epoch{1};
  std::array<TimingSlot, 2> timing{};
  // Loop-thread-only timing state for `local_timing_epoch`.
  uint64_t local_timing_epoch{0};
  uint64_t local_total_overruns{0};
  uint64_t local_total_late_ticks{0};
  uint64_t local_window_overruns{0};
  uint64_t local_window_late_ticks{0};
  uint64_t local_max_tick_us{0};
  uint64_t local_max_interval_us{0};
  uint64_t local_period_us{0};
  std::array<uint64_t, kPhaseCount> local_worst_phase_ns{};

  // This tick's ages, folded at RecordTick after any handover.
  PendingAge tick_command_age{};
  PendingAge tick_driver_station_age{};
  // The loop writes latency[latency_front]; at a handover it moves to the
  // other buffer and names the one it left in latency_published, which the
  // logger reads after phase_served's acquire and clears before its next
  // request (release), which the loop loads with acquire before it switches
  // back, so that switch finds it empty.
  std::array<LatencyWindow, 2> latency{};
  uint32_t latency_front{0};
  uint32_t latency_published{0};

  // Logger-thread state.
  bool phase_clock_started{false};
  bool phase_awaiting{false};
  uint32_t phase_requested{0};
  uint64_t next_phase_us{0};
  std::array<std::array<Window, kKeysPerKind>, kLogKindCount> windows{};
  uint64_t reported_dropped{0};
  uint64_t reported_overruns{0};
  uint64_t reported_late_ticks{0};
  uint64_t timing_current_epoch{1};
  uint64_t prev_reported_overruns{0};
  uint64_t prev_reported_late_ticks{0};
  uint64_t next_summary_us{0};

  std::atomic<bool> stop{false};
  std::thread thread;
};

RioLog::RioLog(Sink sink) : impl_{std::make_unique<Impl>(std::move(sink))} {}

RioLog::~RioLog() { Stop(); }

bool RioLog::Post(const LogEvent& event) {
  std::size_t position = impl_->enqueue.load(std::memory_order_relaxed);
  for (;;) {
    Impl::Cell& cell = impl_->cells[position & (kCapacity - 1)];
    const std::size_t sequence = cell.sequence.load(std::memory_order_acquire);
    // Unsigned difference first: no signed overflow when the counters wrap.
    const auto difference = static_cast<std::ptrdiff_t>(sequence - position);
    if (difference == 0) {
      if (impl_->enqueue.compare_exchange_weak(position, position + 1,
                                               std::memory_order_relaxed)) {
        cell.event = event;
        cell.sequence.store(position + 1, std::memory_order_release);
        return true;
      }
    } else if (difference < 0) {
      impl_->dropped.fetch_add(1, std::memory_order_relaxed);
      return false;
    } else {
      position = impl_->enqueue.load(std::memory_order_relaxed);
    }
  }
}

void RioLog::RecordTick(uint64_t interval_us, uint64_t duration_us,
                        uint64_t period_us) {
  // Update the current 1 s timing window and publish counters, maxima, and
  // the single worst-work tick's phases atomically into timing[epoch & 1]
  // via a lock-free atomic seqlock, before tick_phase_ns is zeroed.
  const uint64_t epoch = impl_->timing_epoch.load(std::memory_order_acquire);
  const bool new_epoch = epoch != impl_->local_timing_epoch;
  if (new_epoch) {
    impl_->local_timing_epoch = epoch;
    impl_->local_window_overruns = 0;
    impl_->local_window_late_ticks = 0;
    impl_->local_max_tick_us = 0;
    impl_->local_max_interval_us = 0;
    impl_->local_period_us = 0;
    impl_->local_worst_phase_ns = {};
  }
  const bool is_overrun = duration_us > period_us;
  const bool is_late = interval_us > period_us + period_us / 2;
  if (is_overrun) {
    ++impl_->local_window_overruns;
    ++impl_->local_total_overruns;
    impl_->overruns.store(impl_->local_total_overruns,
                          std::memory_order_relaxed);
  }
  if (is_late) {
    ++impl_->local_window_late_ticks;
    ++impl_->local_total_late_ticks;
    impl_->late_ticks.store(impl_->local_total_late_ticks,
                            std::memory_order_relaxed);
  }
  const bool new_worst = new_epoch || duration_us > impl_->local_max_tick_us;
  if (new_worst) {
    impl_->local_max_tick_us = duration_us;
    impl_->local_worst_phase_ns = impl_->tick_phase_ns;
  }
  const bool new_max_interval =
      new_epoch || interval_us > impl_->local_max_interval_us;
  if (new_max_interval) {
    impl_->local_max_interval_us = interval_us;
  }
  const bool new_period = new_epoch || period_us != impl_->local_period_us;
  if (new_period) {
    impl_->local_period_us = period_us;
  }
  if (new_epoch || is_overrun || is_late || new_worst || new_max_interval ||
      new_period) {
    Impl::TimingSlot& slot = impl_->timing[epoch & 1u];
    const uint64_t seq = slot.seq.load(std::memory_order_relaxed);
    // Lock-free seqlock without standalone fences (-Werror=tsan rejects
    // atomic_thread_fence): odd acq_rel + release payload stores pair with
    // acquire payload loads in ReadTimingSlot() so any torn read from a newer
    // write synchronizes-with the odd sequence write before seq2 is read.
    slot.seq.exchange(seq + 1, std::memory_order_acq_rel);
    slot.epoch.store(epoch, std::memory_order_release);
    slot.overruns.store(impl_->local_window_overruns,
                        std::memory_order_release);
    slot.late_ticks.store(impl_->local_window_late_ticks,
                          std::memory_order_release);
    slot.max_tick_us.store(impl_->local_max_tick_us, std::memory_order_release);
    slot.max_interval_us.store(impl_->local_max_interval_us,
                               std::memory_order_release);
    slot.period_us.store(impl_->local_period_us, std::memory_order_release);
    for (std::size_t i = 0; i < kPhaseCount; ++i) {
      slot.worst_phase_ns[i].store(impl_->local_worst_phase_ns[i],
                                   std::memory_order_release);
    }
    slot.seq.store(seq + 2, std::memory_order_release);
  }

  // Hand the logger the window it asked for, without this tick, which opens
  // the next one. The acquire re-load runs only on a new request, once per
  // window: it reads the value the logger stored with release (it is the only
  // writer, and does not store again until this handover is served), so the
  // logger's clear of the latency set it printed happens-before this
  // switch back to it, in a form ThreadSanitizer models (it does not model a
  // standalone fence).
  if (impl_->phase_request.load(std::memory_order_relaxed) !=
      impl_->phase_served_local) {
    const uint32_t request =
        impl_->phase_request.load(std::memory_order_acquire);
    impl_->published_ticks.store(impl_->phase_window.ticks,
                                 std::memory_order_relaxed);
    for (std::size_t i = 0; i < kPhaseCount; ++i) {
      impl_->published_sum_ns[i].store(impl_->phase_window.sum_ns[i],
                                       std::memory_order_relaxed);
      impl_->published_max_ns[i].store(impl_->phase_window.max_ns[i],
                                       std::memory_order_relaxed);
    }
    impl_->published_motors.store(impl_->phase_window.motors,
                                  std::memory_order_relaxed);
    impl_->published_sensors.store(impl_->phase_window.sensors,
                                   std::memory_order_relaxed);
    impl_->latency_published = impl_->latency_front;
    impl_->latency_front ^= 1;
    impl_->phase_served.store(request, std::memory_order_release);
    impl_->phase_served_local = request;
    impl_->phase_window = {};
  }
  ++impl_->phase_window.ticks;
  for (std::size_t i = 0; i < kPhaseCount; ++i) {
    impl_->phase_window.sum_ns[i] += impl_->tick_phase_ns[i];
    impl_->phase_window.max_ns[i] =
        std::max(impl_->phase_window.max_ns[i], impl_->tick_phase_ns[i]);
    impl_->tick_phase_ns[i] = 0;
  }
  impl_->tick_total_ns = 0;
  impl_->boundary_total_ns = 0;
  impl_->phase_window.motors = impl_->tick_motors;
  impl_->phase_window.sensors = impl_->tick_sensors;
  impl_->FoldCommandAge();
  impl_->FoldDriverStationAge();
}

void RioLog::AddPhase(TickPhase phase, uint64_t duration_ns) {
  const auto i = static_cast<std::size_t>(phase);
  if (i >= kPhaseCount) return;
  impl_->tick_phase_ns[i] += duration_ns;
  impl_->tick_total_ns += duration_ns;
}

void RioLog::BeginTick(uint64_t now_ns) {
  impl_->boundary_ns = now_ns;
  impl_->boundary_total_ns = impl_->tick_total_ns;
}

void RioLog::ClosePhase(TickPhase phase, uint64_t now_ns) {
  const uint64_t elapsed =
      now_ns > impl_->boundary_ns ? now_ns - impl_->boundary_ns : 0;
  const uint64_t nested = impl_->tick_total_ns - impl_->boundary_total_ns;
  // The backend's phases lie inside the interval on the same clock, so
  // `nested` never exceeds it; the guard keeps a clock fault from wrapping.
  AddPhase(phase, elapsed > nested ? elapsed - nested : 0);
  impl_->boundary_ns = now_ns;
  impl_->boundary_total_ns = impl_->tick_total_ns;
}

void RioLog::SetTickDevices(std::size_t motors, std::size_t sensors) {
  impl_->tick_motors = static_cast<uint32_t>(motors);
  impl_->tick_sensors = static_cast<uint32_t>(sensors);
}

void RioLog::RecordCommandAge(uint64_t age_us, bool accepted) {
  if (age_us >= kWrappedAgeUs) return;
  impl_->FoldCommandAge();
  impl_->tick_command_age = {true, accepted, age_us};
}

void RioLog::RecordDriverStationAge(uint64_t age_us) {
  if (age_us >= kWrappedAgeUs) return;
  impl_->FoldDriverStationAge();
  impl_->tick_driver_station_age = {true, false, age_us};
}

void RioLog::Start() {
  if (impl_->thread.joinable()) return;
  impl_->stop.store(false, std::memory_order_relaxed);
  impl_->thread = std::thread([this] { impl_->Run(*this); });
}

void RioLog::Stop() {
  if (!impl_->thread.joinable()) return;
  impl_->stop.store(true, std::memory_order_release);
  impl_->thread.join();
}

void RioLog::Drain(uint64_t now_us) {
  LogEvent event;
  while (impl_->Pop(event)) impl_->Handle(event, now_us);
  impl_->WriteDue(now_us, false);
}

void RioLog::Flush(uint64_t now_us) {
  LogEvent event;
  while (impl_->Pop(event)) impl_->Handle(event, now_us);
  impl_->WriteDue(now_us, true);
}

uint64_t RioLog::dropped() const {
  return impl_->dropped.load(std::memory_order_relaxed);
}

uint64_t RioLog::overrun_count() const {
  return impl_->overruns.load(std::memory_order_relaxed);
}

uint64_t RioLog::late_tick_count() const {
  return impl_->late_ticks.load(std::memory_order_relaxed);
}

uint64_t RioLog::max_tick_us() const {
  const uint64_t epoch = impl_->timing_epoch.load(std::memory_order_relaxed);
  const Impl::TimingSlot& slot = impl_->timing[epoch & 1u];
  return slot.epoch.load(std::memory_order_relaxed) == epoch
             ? slot.max_tick_us.load(std::memory_order_relaxed)
             : 0;
}

uint64_t RioLog::max_interval_us() const {
  const uint64_t epoch = impl_->timing_epoch.load(std::memory_order_relaxed);
  const Impl::TimingSlot& slot = impl_->timing[epoch & 1u];
  return slot.epoch.load(std::memory_order_relaxed) == epoch
             ? slot.max_interval_us.load(std::memory_order_relaxed)
             : 0;
}

}  // namespace talos::rio
