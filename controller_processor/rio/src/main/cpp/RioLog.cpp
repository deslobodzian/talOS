#include "RioLog.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <limits>
#include <string>
#include <thread>
#include <utility>
#include <variant>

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

uint64_t SaturatingAdd(uint64_t a, uint64_t b) {
  return b > std::numeric_limits<uint64_t>::max() - a
             ? std::numeric_limits<uint64_t>::max()
             : a + b;
}

}  // namespace

struct RioLog::Impl {
  struct Window {
    bool open{false};
    uint64_t start_us{0};
    uint64_t suppressed{0};
    uint32_t toggled{0};
    LogEvent last{};
  };

  struct TimingWindow {
    bool has_tick{false};
    uint64_t overruns{0};
    uint64_t late_ticks{0};
    uint64_t max_tick_us{0};
    uint64_t max_interval_us{0};
    uint64_t period_us{0};
    std::array<uint64_t, kPhaseCount> worst_phase_ns{};
  };

  struct PhaseWindow {
    uint64_t ticks{0};
    std::array<uint64_t, kPhaseCount> sum_ns{};
    std::array<uint64_t, kPhaseCount> max_ns{};
    uint32_t motors{0};
    uint32_t sensors{0};
  };

  struct LatencySummary {
    uint64_t p50_us{0};
    uint64_t p99_us{0};
    uint64_t max_us{0};
    uint64_t samples{0};
  };

  struct PhaseLatencyWindow {
    PhaseWindow phases{};
    LatencySummary accepted{};
    LatencySummary refused{};
    LatencySummary driver_station{};
  };

  // Latency: per figure, counts per kLatencyBucketUs bucket and one overflow
  // bucket (ages from kLatencyBuckets * kLatencyBucketUs), with the sample
  // count and exact max. Loop-thread-only; summarized into 32-byte
  // LatencySummary records before entering the MPMC queue.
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

    // Nearest rank: upper edge of the bucket holding the ceil(p% of n)th
    // smallest sample, never above the exact max (so the overflow bucket's
    // percentiles read as the max).
    LatencySummary Summarize() const {
      LatencySummary out{};
      out.samples = samples;
      out.max_us = max_us;
      if (samples == 0) return out;
      const uint64_t rank50 =
          (samples * kP50Percent + (kPercentBase - 1)) / kPercentBase;
      const uint64_t rank99 =
          (samples * kP99Percent + (kPercentBase - 1)) / kPercentBase;
      out.p50_us = max_us;
      out.p99_us = max_us;
      bool found50 = false;
      uint64_t seen = 0;
      for (std::size_t i = 0; i < kLatencyBuckets; ++i) {
        seen += counts[i];
        if (!found50 && seen >= rank50) {
          out.p50_us = std::min((i + 1) * kLatencyBucketUs, max_us);
          found50 = true;
        }
        if (seen >= rank99) {
          out.p99_us = std::min((i + 1) * kLatencyBucketUs, max_us);
          break;
        }
      }
      return out;
    }
  };

  struct LatencyWindow {
    LatencyHistogram accepted;
    LatencyHistogram refused;
    LatencyHistogram driver_station;
  };

  using QueueItem = std::variant<LogEvent, TimingWindow, PhaseLatencyWindow>;

  // Bounded multi-producer queue (Vyukov): one sequence number per cell, so
  // a producer claims a cell with one compare-exchange and never waits on the
  // consumer. Carries LogEvents (from both the loop thread and the configure
  // worker) as well as periodic timing and phase/latency window summaries.
  struct Cell {
    std::atomic<std::size_t> sequence{0};
    QueueItem item{};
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

  bool Enqueue(const QueueItem& item, bool count_drop) {
    std::size_t position = enqueue.load(std::memory_order_relaxed);
    for (;;) {
      Cell& cell = cells[position & (kCapacity - 1)];
      const std::size_t sequence =
          cell.sequence.load(std::memory_order_acquire);
      // Unsigned difference first: no signed overflow when the counters wrap.
      const auto difference = static_cast<std::ptrdiff_t>(sequence - position);
      if (difference == 0) {
        if (enqueue.compare_exchange_weak(position, position + 1,
                                          std::memory_order_relaxed)) {
          cell.item = item;
          cell.sequence.store(position + 1, std::memory_order_release);
          return true;
        }
      } else if (difference < 0) {
        if (count_drop) {
          dropped.fetch_add(1, std::memory_order_relaxed);
        }
        return false;
      } else {
        position = enqueue.load(std::memory_order_relaxed);
      }
    }
  }

  bool Pop(QueueItem& item) {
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
          item = cell.item;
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

  PhaseLatencyWindow BuildPhaseLatencySummary() const {
    PhaseLatencyWindow summary{};
    summary.phases = local_phase;
    summary.accepted = local_latency.accepted.Summarize();
    summary.refused = local_latency.refused.Summarize();
    summary.driver_station = local_latency.driver_station.Summarize();
    return summary;
  }

  // "<p50>/<p99>/<max> us over <n>", or "-/-/- us over 0".
  static std::string FormatLatency(const LatencySummary& summary) {
    if (summary.samples == 0) return "-/-/- us over 0";
    char text[kLatencySummaryBytes];
    std::snprintf(text, sizeof(text), "%llu/%llu/%llu us over %llu",
                  static_cast<unsigned long long>(summary.p50_us),
                  static_cast<unsigned long long>(summary.p99_us),
                  static_cast<unsigned long long>(summary.max_us),
                  static_cast<unsigned long long>(summary.samples));
    return text;
  }

  void EmitTiming(const TimingWindow& window) {
    if (window.overruns == 0 && window.late_ticks == 0) return;
    reported_overruns += window.overruns;
    reported_late_ticks += window.late_ticks;
    const auto at = [](TickPhase phase) {
      return static_cast<std::size_t>(phase);
    };
    char phases[kWorstPhaseLineBytes];
    std::snprintf(
        phases, sizeof(phases),
        "; worst tick phases: refresh %.1f us, devices %.1f us, control %.1f "
        "us, health %.1f us, other %.1f us, link %.1f us, driver station "
        "%.1f us, loop %.1f us\n",
        static_cast<double>(window.worst_phase_ns[at(TickPhase::kRefresh)]) /
            kNsPerUs,
        static_cast<double>(window.worst_phase_ns[at(TickPhase::kDevices)]) /
            kNsPerUs,
        static_cast<double>(window.worst_phase_ns[at(TickPhase::kControl)]) /
            kNsPerUs,
        static_cast<double>(window.worst_phase_ns[at(TickPhase::kHealth)]) /
            kNsPerUs,
        static_cast<double>(window.worst_phase_ns[at(TickPhase::kOther)]) /
            kNsPerUs,
        static_cast<double>(window.worst_phase_ns[at(TickPhase::kLink)]) /
            kNsPerUs,
        static_cast<double>(
            window.worst_phase_ns[at(TickPhase::kDriverStation)]) /
            kNsPerUs,
        static_cast<double>(window.worst_phase_ns[at(TickPhase::kLoop)]) /
            kNsPerUs);
    sink("[rio] loop timing: " + std::to_string(window.overruns) +
         " overruns (work longer than the period), " +
         std::to_string(window.late_ticks) +
         " late ticks (started over 1.5 periods after the previous) since "
         "the last report; totals " +
         std::to_string(reported_overruns) + " and " +
         std::to_string(reported_late_ticks) + "; max work " +
         std::to_string(window.max_tick_us) + " us, max interval " +
         std::to_string(window.max_interval_us) + " us, period " +
         std::to_string(window.period_us) + " us" + phases);
  }

  void EmitPhasesAndLatency(const PhaseLatencyWindow& window) {
    if (window.phases.ticks == 0) return;
    std::array<double, kPhaseCount> mean_us{};
    std::array<double, kPhaseCount> max_us{};
    for (std::size_t i = 0; i < kPhaseCount; ++i) {
      mean_us[i] = static_cast<double>(window.phases.sum_ns[i]) /
                   static_cast<double>(window.phases.ticks) / kNsPerUs;
      max_us[i] = static_cast<double>(window.phases.max_ns[i]) / kNsPerUs;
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
        static_cast<unsigned long long>(window.phases.ticks),
        static_cast<unsigned>(window.phases.motors),
        static_cast<unsigned>(window.phases.sensors));
    sink(text);
    sink("[rio] latency: command age accepted p50/p99/max " +
         FormatLatency(window.accepted) + ", refused " +
         FormatLatency(window.refused) + "; driver station refresh to send " +
         FormatLatency(window.driver_station) + "\n");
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

  void HandleItem(const QueueItem& item, uint64_t now_us) {
    if (const auto* event = std::get_if<LogEvent>(&item)) {
      Handle(*event, now_us);
    } else if (const auto* timing = std::get_if<TimingWindow>(&item)) {
      EmitTiming(*timing);
    } else if (const auto* phase = std::get_if<PhaseLatencyWindow>(&item)) {
      EmitPhasesAndLatency(*phase);
    }
  }

  void FlushPendingWindows() {
    // On Stop(), the loop thread's release store to `stop` happens-before
    // Run()'s acquire load and this Flush(), so draining the open partial
    // windows here is race-free.
    EmitTiming(local_timing);
    local_timing = {};
    local_timing_elapsed_us = 0;
    max_tick_us.store(0, std::memory_order_relaxed);
    max_interval_us.store(0, std::memory_order_relaxed);

    if (local_phase.ticks > 0) {
      EmitPhasesAndLatency(BuildPhaseLatencySummary());
    }
    local_phase = {};
    local_latency = {};
    local_phase_elapsed_us = 0;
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

    if (!force && now_us < next_summary_us) return;
    next_summary_us = now_us + kWindowUs;
    const uint64_t dropped_now = dropped.load(std::memory_order_relaxed);
    if (dropped_now != reported_dropped) {
      sink("[rio] log queue full: " +
           std::to_string(dropped_now - reported_dropped) +
           " events dropped (total " + std::to_string(dropped_now) + ")\n");
      reported_dropped = dropped_now;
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
  std::atomic<uint64_t> max_tick_us{0};
  std::atomic<uint64_t> max_interval_us{0};

  // Loop-thread-only accumulators: plain non-atomic structs flushed into the
  // MPMC queue once per kWindowUs (timing) / kPhaseWindowUs (phases + latency),
  // or directly by Flush() after Stop()'s release/acquire handshake.
  std::array<uint64_t, kPhaseCount> tick_phase_ns{};
  uint64_t tick_total_ns{0};
  uint64_t boundary_total_ns{0};
  uint64_t boundary_ns{0};
  uint32_t tick_motors{0};
  uint32_t tick_sensors{0};
  uint64_t local_total_overruns{0};
  uint64_t local_total_late_ticks{0};
  TimingWindow local_timing{};
  uint64_t local_timing_elapsed_us{0};
  PhaseWindow local_phase{};
  LatencyWindow local_latency{};
  uint64_t local_phase_elapsed_us{0};

  // Logger-thread state.
  std::array<std::array<Window, kKeysPerKind>, kLogKindCount> windows{};
  uint64_t reported_dropped{0};
  uint64_t reported_overruns{0};
  uint64_t reported_late_ticks{0};
  uint64_t next_summary_us{0};

  std::atomic<bool> stop{false};
  std::thread thread;
};

RioLog::RioLog(Sink sink) : impl_{std::make_unique<Impl>(std::move(sink))} {}

RioLog::~RioLog() { Stop(); }

bool RioLog::Post(const LogEvent& event) {
  return impl_->Enqueue(event, /*count_drop=*/true);
}

void RioLog::RecordTick(uint64_t interval_us, uint64_t duration_us,
                        uint64_t period_us) {
  const bool is_overrun = duration_us > period_us;
  const bool is_late = interval_us > period_us + period_us / 2;
  if (is_overrun) {
    ++impl_->local_timing.overruns;
    ++impl_->local_total_overruns;
    impl_->overruns.store(impl_->local_total_overruns,
                          std::memory_order_relaxed);
  }
  if (is_late) {
    ++impl_->local_timing.late_ticks;
    ++impl_->local_total_late_ticks;
    impl_->late_ticks.store(impl_->local_total_late_ticks,
                            std::memory_order_relaxed);
  }
  if (!impl_->local_timing.has_tick ||
      duration_us > impl_->local_timing.max_tick_us) {
    impl_->local_timing.max_tick_us = duration_us;
    impl_->local_timing.worst_phase_ns = impl_->tick_phase_ns;
    impl_->max_tick_us.store(duration_us, std::memory_order_relaxed);
  }
  if (!impl_->local_timing.has_tick ||
      interval_us > impl_->local_timing.max_interval_us) {
    impl_->local_timing.max_interval_us = interval_us;
    impl_->max_interval_us.store(interval_us, std::memory_order_relaxed);
  }
  impl_->local_timing.period_us = period_us;
  impl_->local_timing.has_tick = true;

  ++impl_->local_phase.ticks;
  for (std::size_t i = 0; i < kPhaseCount; ++i) {
    impl_->local_phase.sum_ns[i] += impl_->tick_phase_ns[i];
    impl_->local_phase.max_ns[i] =
        std::max(impl_->local_phase.max_ns[i], impl_->tick_phase_ns[i]);
    impl_->tick_phase_ns[i] = 0;
  }
  impl_->tick_total_ns = 0;
  impl_->boundary_total_ns = 0;
  impl_->local_phase.motors = impl_->tick_motors;
  impl_->local_phase.sensors = impl_->tick_sensors;

  const uint64_t step_us = interval_us > 0 ? interval_us : period_us;
  impl_->local_timing_elapsed_us =
      SaturatingAdd(impl_->local_timing_elapsed_us, step_us);
  if (impl_->local_timing_elapsed_us >= kWindowUs) {
    const bool has_fault =
        impl_->local_timing.overruns > 0 || impl_->local_timing.late_ticks > 0;
    if (!has_fault ||
        impl_->Enqueue(impl_->local_timing, /*count_drop=*/false)) {
      impl_->local_timing = {};
      impl_->local_timing_elapsed_us = 0;
      impl_->max_tick_us.store(0, std::memory_order_relaxed);
      impl_->max_interval_us.store(0, std::memory_order_relaxed);
    }
  }

  impl_->local_phase_elapsed_us =
      SaturatingAdd(impl_->local_phase_elapsed_us, step_us);
  if (impl_->local_phase_elapsed_us >= kPhaseWindowUs) {
    const Impl::PhaseLatencyWindow summary = impl_->BuildPhaseLatencySummary();
    if (summary.phases.ticks == 0 ||
        impl_->Enqueue(summary, /*count_drop=*/false)) {
      impl_->local_phase = {};
      impl_->local_latency = {};
      impl_->local_phase_elapsed_us = 0;
    }
  }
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
  (accepted ? impl_->local_latency.accepted : impl_->local_latency.refused)
      .Add(age_us);
}

void RioLog::RecordDriverStationAge(uint64_t age_us) {
  if (age_us >= kWrappedAgeUs) return;
  impl_->local_latency.driver_station.Add(age_us);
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
  Impl::QueueItem item;
  while (impl_->Pop(item)) impl_->HandleItem(item, now_us);
  impl_->WriteDue(now_us, /*force=*/false);
}

void RioLog::Flush(uint64_t now_us) {
  Impl::QueueItem item;
  while (impl_->Pop(item)) impl_->HandleItem(item, now_us);
  impl_->FlushPendingWindows();
  impl_->WriteDue(now_us, /*force=*/true);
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
  return impl_->max_tick_us.load(std::memory_order_relaxed);
}

uint64_t RioLog::max_interval_us() const {
  return impl_->max_interval_us.load(std::memory_order_relaxed);
}

}  // namespace talos::rio
