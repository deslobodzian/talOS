#include "CanBusHealth.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <system_error>
#include <utility>

#ifndef _WIN32
#include <pthread.h>
#endif
#ifdef __linux__
#include <sched.h>
#endif

namespace talos::rio {
namespace {

constexpr uint64_t kUsPerMs = 1'000;
constexpr std::size_t kReportLineBytes = 160;
constexpr std::size_t kMaxBusNameBytes = CanBusHealth::kMaxNameSize - 1;
constexpr uint32_t kMaxErrorCounter = std::numeric_limits<uint8_t>::max();

}  // namespace

CanBusHealth::Sample CanBusHealth::FromHal(float utilization_frac,
                                           uint32_t bus_off_count,
                                           uint32_t transmit_buffer_full_count,
                                           uint32_t receive_error_count,
                                           uint32_t transmit_error_count,
                                           int32_t status) {
  if (status != 0) return {.status = "HAL_CAN_GetCANStatus failed"};
  return {true,
          utilization_frac,
          bus_off_count,
          transmit_buffer_full_count,
          receive_error_count,
          transmit_error_count,
          "OK"};
}

bool CanBusHealth::Board::SampleNextImpl(uint64_t now_us, void* ctx,
                                         ReadFn read) {
  std::size_t index = 0;
  {
    const std::lock_guard lock{mutex_};
    if (stop_) return false;
    index = next_;
    next_ = (next_ + 1) % count_;
    reading_ = true;
    reading_index_ = index;
  }
  const Sample sample = read(ctx, bus(index));
  const bool good = sample.ok && std::isfinite(sample.utilization_frac) &&
                    sample.utilization_frac >= 0.0;
  const std::lock_guard lock{mutex_};
  reading_ = false;
  Published& out = published_[index];
  out.read = true;
  out.ok = good;
  out.started_us = now_us;
  out.status = sample.status;
  if (good) {
    const auto saturate = [](uint32_t count) {
      return static_cast<uint8_t>(std::min<uint32_t>(count, kMaxErrorCounter));
    };
    out.figures.utilization_frac = static_cast<float>(sample.utilization_frac);
    out.figures.bus_off_count = sample.bus_off_count;
    out.figures.transmit_buffer_full_count = sample.transmit_buffer_full_count;
    out.figures.receive_error_count = saturate(sample.receive_error_count);
    out.figures.transmit_error_count = saturate(sample.transmit_error_count);
  } else {
    ++out.failed_reads;
  }
  return true;
}

bool CanBusHealth::Board::WaitPeriod(std::chrono::microseconds period) {
  std::unique_lock lock{mutex_};
  wake_.wait_for(lock, period, [this] { return stop_; });
  return !stop_;
}

bool CanBusHealth::Board::Exit() {
  const std::lock_guard lock{mutex_};
  exited_ = true;
  exit_.notify_all();
  return abandoned_;
}

bool CanBusHealth::Board::exited() {
  const std::lock_guard lock{mutex_};
  return exited_;
}

bool CanBusHealth::Board::StopAndWaitImpl(std::chrono::microseconds bound,
                                          void* ctx, AbandonFn on_abandon) {
  std::unique_lock lock{mutex_};
  stop_ = true;
  wake_.notify_all();
  if (exit_.wait_for(lock, bound, [this] { return exited_; })) return true;
  abandoned_ = true;
  on_abandon(ctx, reading_ ? bus(reading_index_) : std::string_view{});
  return false;
}

void CanBusHealth::Board::Add(std::string_view name) {
  if (count_ == kMaxBuses || name.size() >= kMaxNameSize) return;
  std::memcpy(names_[count_].data(), name.data(), name.size());
  sizes_[count_] = name.size();
  ++count_;
}

void CanBusHealth::Configure(const hardware::Config& config, bool simulation) {
  board_.reset();
  const hardware::CanBusList buses = hardware::CanBuses(config);
  simulated_buses_ = simulation ? buses.count : 0;
  const bool any_device =
      !config.motors.empty() || !config.sensors.empty() ||
      !config.digital_inputs.empty() || !config.digital_outputs.empty() ||
      !config.analog_inputs.empty() || !config.encoders.empty() ||
      !config.pwm_outputs.empty() || !config.leds.empty();
  if (!simulation && any_device) {
    auto board = std::make_shared<Board>();
    for (std::size_t i = 0; i < buses.count; ++i) board->Add(buses.names[i]);
    board_ = std::move(board);
  }
  snapshot_.fill({});
  samples_.fill({});
  spells_.fill({});
  polled_ = false;
  first_poll_us_ = 0;
}

void CanBusHealth::PollImpl(uint64_t now_us, void* ctx, ChangeFn on_change) {
  if (!board_) return;
  Board& board = *board_;
  const std::size_t count = board.count_;
  {
    const std::unique_lock lock{board.mutex_, std::try_to_lock};
    if (lock.owns_lock())
      for (std::size_t i = 0; i < count; ++i)
        snapshot_[i] = board.published_[i];
  }
  if (!polled_) {
    polled_ = true;
    first_poll_us_ = now_us;
  }
  const uint64_t stale_us = StaleUs();
  for (std::size_t i = 0; i < count; ++i) {
    const Published& p = snapshot_[i];
    // A read stamped after this tick's clock reading is current.
    const uint64_t since = p.read ? p.started_us : first_poll_us_;
    const bool fresh = since > now_us || now_us - since < stale_us;
    hardware::CanBusSample& sample = samples_[i];
    sample = p.figures;
    sample.read_failure_count = static_cast<uint32_t>(std::min<uint64_t>(
        p.failed_reads, std::numeric_limits<uint32_t>::max()));
    if (!fresh) {
      sample.read_state = hardware::CanBusReadState::kStale;
    } else if (!p.read) {
      sample.read_state = hardware::CanBusReadState::kPending;
    } else {
      sample.read_state = p.ok ? hardware::CanBusReadState::kOk
                               : hardware::CanBusReadState::kFailed;
    }
    const bool ok = sample.read_state == hardware::CanBusReadState::kOk;
    Spell& spell = spells_[i];
    if (ok) {
      if (spell.failing) {
        spell.failing = false;
        on_change(ctx, Change{i, Event::kRecovered, p.status, false,
                              p.failed_reads - spell.last_ok_failed_reads});
      }
      spell.last_ok_failed_reads = p.failed_reads;
    } else if (!spell.failing && (p.read || !fresh)) {
      spell.failing = true;
      const bool failed_read = fresh && p.read && !p.ok;
      on_change(ctx, Change{i, Event::kFailing, p.status, !failed_read,
                            p.failed_reads - spell.last_ok_failed_reads});
    }
  }
}

hardware::CanBusSample CanBusHealth::Slot(std::size_t index) const {
  if (index < simulated_buses_) {
    return {.read_state = hardware::CanBusReadState::kSimulated};
  }
  if (index >= bus_count()) return {};
  return samples_[index];
}

void LogCanBusStatus(RioLog& log, std::string_view bus, uint64_t stale_us,
                     const CanBusHealth::Change& change) {
  static_assert(hardware::kMaxCanBuses * 2 <= RioLog::kKeysPerKind,
                "two RioLog keys (failing, recovered) per CAN bus");
  LogEvent event;
  event.kind = LogKind::kCanBusStatus;
  const std::size_t bus_slot =
      std::min(change.bus, CanBusHealth::kMaxBuses - 1);
  event.index = static_cast<uint16_t>(
      bus_slot * 2 +
      (change.event == CanBusHealth::Event::kRecovered ? 1u : 0u));
  const int bus_length =
      static_cast<int>(std::min<std::size_t>(bus.size(), kMaxBusNameBytes));
  const char* bus_data = bus.empty() ? "" : bus.data();
  const char* status = change.status != nullptr ? change.status : "none";
  if (change.event == CanBusHealth::Event::kRecovered) {
    std::snprintf(event.text, sizeof event.text,
                  "[phoenix] CAN bus %.*s status read again (%llu failed "
                  "reads in the spell); /hw/status reads it OK",
                  bus_length, bus_data,
                  static_cast<unsigned long long>(change.spell_failures));
  } else if (change.stale) {
    std::snprintf(event.text, sizeof event.text,
                  "[phoenix] CAN bus %.*s status not read for %llu ms (last "
                  "status %s); /hw/status reads it STALE until it reads "
                  "again",
                  bus_length, bus_data,
                  static_cast<unsigned long long>(stale_us / kUsPerMs), status);
  } else {
    std::snprintf(event.text, sizeof event.text,
                  "[phoenix] CAN bus %.*s status read failing: %s; "
                  "/hw/status reads it FAILED until it reads again",
                  bus_length, bus_data, status);
  }
  log.Post(event);
}

int CanBusSampler::StuckReaders::count() {
  const std::lock_guard lock{mutex_};
  return count_;
}

bool CanBusSampler::StuckReaders::WaitUntilNone(
    std::chrono::milliseconds bound) {
  std::unique_lock lock{mutex_};
  return changed_.wait_for(lock, bound, [this] { return count_ <= 0; });
}

void CanBusSampler::StuckReaders::Add() {
  const std::lock_guard lock{mutex_};
  ++count_;
}

void CanBusSampler::StuckReaders::Exited() {
  const std::lock_guard lock{mutex_};
  --count_;
  changed_.notify_all();
}

void CanBusSampler::Run(const std::shared_ptr<CanBusHealth::Board>& board,
                        const Read& read, Clock clock, uint64_t period_us,
                        const std::shared_ptr<StuckReaders>& stuck) {
#ifdef __linux__
  pthread_setname_np(pthread_self(), "talos-canbus");
  const sched_param param{};
  pthread_setschedparam(pthread_self(), SCHED_OTHER, &param);
#elif defined(__APPLE__)
  pthread_setname_np("talos-canbus");
#endif
  // Never let a vendor-read exception escape the thread and invoke
  // std::terminate() mid-match; report it as a failed bus read instead.
  const auto safe_read = [&read](std::string_view bus) noexcept {
    try {
      return read(bus);
    } catch (...) {
      CanBusHealth::Sample failed{};
      failed.status = "exception in CAN bus status read";
      return failed;
    }
  };
  const std::chrono::microseconds period{period_us};
  while (board->SampleNext(clock(), safe_read) && board->WaitPeriod(period)) {
  }
  if (board->Exit()) stuck->Exited();
}

CanBusSampler::CanBusSampler(CanBusHealth& health, Read read, Clock clock,
                             Report report, uint64_t period_us,
                             std::chrono::microseconds stop_bound,
                             std::shared_ptr<StuckReaders> stuck)
    : health_{health},
      read_{std::move(read)},
      clock_{clock},
      report_{std::move(report)},
      period_us_{period_us},
      stop_bound_{stop_bound},
      stuck_{std::move(stuck)} {}

CanBusSampler::~CanBusSampler() {
  Stop();
  for (auto& slot : abandoned_) {
    if (!slot.thread.joinable()) continue;
    // One that has exited is past its last use of anything shared; one still
    // blocked owns what it touches (see the header).
    if (slot.board->exited()) {
      slot.thread.join();
    } else {
      slot.thread.detach();
    }
  }
}

void CanBusSampler::Reap() {
  for (auto& slot : abandoned_) {
    if (slot.thread.joinable() && slot.board->exited()) {
      slot.thread.join();
      slot.board.reset();
    }
  }
}

void CanBusSampler::Reconfigure(const hardware::Config& config,
                                bool simulation) {
  Stop();
  Reap();
  health_.Configure(config, simulation);
  std::shared_ptr<CanBusHealth::Board> board = health_.board();
  if (!board) return;
  const int stuck = stuck_->count();
  if (stuck >= kMaxStuckReaders) {
    char line[kReportLineBytes];
    std::snprintf(line, sizeof line,
                  "[phoenix] CAN bus readers: %d abandoned readers still "
                  "blocked in a status read; none started, so every CAN bus "
                  "reads stale",
                  stuck);
    if (report_) report_(line);
    return;
  }
  try {
    thread_ = std::thread{
        [board, read = read_, clock = clock_, period_us = period_us_,
         stuck = stuck_] { Run(board, read, clock, period_us, stuck); }};
    board_ = std::move(board);
  } catch (const std::system_error&) {  // NOLINT(bugprone-empty-catch)
    // No reads: Poll reports every bus stale (see the header).
  }
}

void CanBusSampler::Stop() {
  if (!thread_.joinable()) return;
  std::string in_flight;
  const bool exited =
      board_->StopAndWait(stop_bound_, [&](std::string_view bus) {
        stuck_->Add();
        in_flight.assign(bus);
      });
  if (exited) {
    thread_.join();
    board_.reset();
    return;
  }
  Reap();
  bool parked = false;
  for (auto& slot : abandoned_) {
    if (slot.thread.joinable()) continue;
    slot.thread = std::move(thread_);
    slot.board = std::move(board_);
    parked = true;
    break;
  }
  if (!parked) {
    thread_.detach();
    board_.reset();
  }
  const auto bound_ms = static_cast<unsigned long long>(
      std::chrono::duration_cast<std::chrono::milliseconds>(stop_bound_)
          .count());
  char line[kReportLineBytes];
  if (in_flight.empty()) {
    std::snprintf(line, sizeof line,
                  "[phoenix] CAN bus reader did not stop within %llu ms with "
                  "no read in flight; it was abandoned",
                  bound_ms);
  } else {
    std::snprintf(line, sizeof line,
                  "[phoenix] CAN bus %.63s status read did not return within "
                  "%llu ms; its reader was abandoned",
                  in_flight.c_str(), bound_ms);
  }
  if (report_) report_(line);
}

}  // namespace talos::rio
