#pragma once

// The PhoenixBackend desktop tests' shared harness, on the public backend API
// only (a test reaching into privates keeps that in its own friend fixture).
// CTRE's Phoenix 6 simulator serves every device from one thread on the real
// clock, so a delayed thread stops every device answering (TxFailed,
// RxTimeout) and publishing; the waits here poll the backend against a real
// deadline, kReadyTimeout, that only bounds a hang.

#include <frc/simulation/DriverStationSim.h>
#include <gtest/gtest.h>
#include <hal/HAL.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <iostream>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "PhoenixBackend.h"
#include "RioLog.h"
#include "hardware/config.h"
#include "hardware/config_error.h"
#include "hardware/gate.h"
#include "hardware/messages.h"

namespace talos::rio::testing {

// Each wait for the simulator to catch up gives up after this.
inline constexpr std::chrono::seconds kReadyTimeout{10};
// How often a wait reads the backend.
inline constexpr std::chrono::milliseconds kReadPeriod{10};

// HAL_Initialize: wait up to 500 ms, mode 0 (start the HAL if not running).
inline constexpr int32_t kHalTimeoutMs = 500;
inline constexpr int32_t kHalMode = 0;

// AwaitReady reports a wait at least this long, a sign of a stalled host.
inline constexpr int64_t kSlowReadyMs = 100;

// Phoenix stamps feedback with the host clock, so a stall (of its thread or
// the test's) ages every device's feedback past command_timeout_us, and the
// devices can sit at 0 V for tens of ms after. Pump counts feedback fresh
// below kFreshAgeUs (unused slots read 0), leaving the rest of the
// kFeedbackBoundUs window for the next call, and ends only after
// kSteadyReads fresh reads in a row (100 ms without a stall).
inline constexpr uint32_t kFreshAgeUs = 20'000;
inline constexpr int kSteadyReads = 10;
// The age at which the gateway, and Apply's follower check, count feedback
// invalid, for a config that keeps the default command_timeout_us.
inline const uint32_t kFeedbackBoundUs = hardware::Config{}.command_timeout_us;

inline void EnsureHal() {
  static const bool initialized = [] {
    HAL_Initialize(kHalTimeoutMs, kHalMode);
    return true;
  }();
  (void)initialized;
}

// CTRE zeroes outputs while the driver station reports disabled, so motor
// simulation tests run enabled (as in a live sim session) while this lives.
class EnabledDs {
 public:
  EnabledDs() {
    EnsureHal();
    frc::sim::DriverStationSim::SetEnabled(true);
    frc::sim::DriverStationSim::NotifyNewData();
  }
  ~EnabledDs() {
    frc::sim::DriverStationSim::SetEnabled(false);
    frc::sim::DriverStationSim::NotifyNewData();
  }
  EnabledDs(const EnabledDs&) = delete;
  EnabledDs& operator=(const EnabledDs&) = delete;
};

// A backend's RoboRIO console, not started, so the test drains it itself.
class CapturedConsole {
 public:
  CapturedConsole()
      : log_{[this](std::string_view line) { lines_.emplace_back(line); }} {}
  CapturedConsole(const CapturedConsole&) = delete;
  CapturedConsole& operator=(const CapturedConsole&) = delete;

  // For PhoenixBackend's constructor.
  RioLog* log() { return &log_; }

  // Every line written so far that contains each of `words`, after a flush
  // at the current time emits any pending rate-limit window.
  std::vector<std::string> Lines(
      std::initializer_list<std::string_view> words) {
    log_.Flush(static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count()));
    std::vector<std::string> found;
    for (const std::string& line : lines_) {
      if (std::all_of(words.begin(), words.end(), [&](std::string_view word) {
            return line.find(word) != std::string::npos;
          })) {
        found.push_back(line);
      }
    }
    return found;
  }

 private:
  // Declared before log_ so it outlives log_, whose sink writes here.
  std::vector<std::string> lines_;
  RioLog log_;
};

// The statuses of a request a stalled simulator dropped: waiting longer for
// the same request does not help, sending it again does.
inline bool IsTransportTimeout(int status) {
  using ctre::phoenix::StatusCode;
  return status == StatusCode::TxFailed || status == StatusCode::RxTimeout ||
         status == StatusCode::TxTimeout;
}

// Calls `request()` (a config request returning a StatusCode) again while it
// reports a transport timeout, until kReadyTimeout; any other status returns
// at once.
template <typename Request>
ctre::phoenix::StatusCode AwaitAnswer(Request request) {
  const auto deadline = std::chrono::steady_clock::now() + kReadyTimeout;
  auto status = request();
  while (IsTransportTimeout(status) &&
         std::chrono::steady_clock::now() < deadline) {
    status = request();
  }
  return status;
}

// Reads every kReadPeriod until `done()` holds; false once kReadyTimeout
// has passed.
template <typename Done>
bool ReadUntil(PhoenixBackend& backend, hardware::State& state, Done done) {
  const auto deadline = std::chrono::steady_clock::now() + kReadyTimeout;
  while (true) {
    backend.Read(state);
    if (done()) return true;
    if (std::chrono::steady_clock::now() >= deadline) return false;
    std::this_thread::sleep_for(kReadPeriod);
  }
}

// What a Gateway does after Configure(), with no Gateway here: hold outputs
// neutral, restore the devices Configure() left unavailable when its bounded
// retries ran out, and wait until every CAN motor and sensor reports fresh
// valid feedback and every motor zero output (a simulated device outlives
// its backend and resumes the previous test's last request once enabled). A
// config error other than a transport timeout fails at once; devices not
// ready by kReadyTimeout fail with their state.
inline ::testing::AssertionResult AwaitReady(PhoenixBackend& backend,
                                             const hardware::Config& config) {
  if (const auto error = backend.last_config_error();
      error && !IsTransportTimeout(error->vendor_status)) {
    return ::testing::AssertionFailure() << hardware::FormatConfigError(*error);
  }
  // Valid as the gateway judges it: the backend leaves feedback age to it.
  const auto valid = [&config](const auto& sample) {
    return sample.valid &&
           hardware::FeedbackFresh(sample.position_age_us,
                                   config.command_timeout_us) &&
           hardware::FeedbackFresh(sample.velocity_age_us,
                                   config.command_timeout_us);
  };
  hardware::State state{};
  bool restoring = false;
  bool restored = false;
  const auto start = std::chrono::steady_clock::now();
  const bool ready = ReadUntil(backend, state, [&] {
    backend.Neutral();  // Refreshed on every pass, as Gateway does per tick.
    if (restoring) {
      restoring =
          backend.PollRestore() == hardware::Backend::RestoreStatus::kPending;
    }
    if (!restoring && !backend.UnavailableDevices().empty()) {
      backend.BeginRestoreAfterReset(backend.UnavailableDevices());
      restoring = restored = true;
    }
    if (restoring) return false;
    for (std::size_t i = 0; i < config.motors.size(); ++i) {
      if (!valid(state.motors[i]) || state.motors[i].voltage != 0.0) {
        return false;
      }
    }
    for (std::size_t i = 0; i < config.sensors.size(); ++i) {
      if (!valid(state.sensors[i])) return false;
    }
    return true;
  });
  const auto waited_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now() - start)
                             .count();
  if (ready) {
    // Keep the simulator's timing visible in CI logs when it was slow.
    if (restored || waited_ms >= kSlowReadyMs) {
      std::cerr << "[test] Phoenix devices ready after " << waited_ms << " ms"
                << (restored ? ", restoring devices Configure left unavailable"
                             : "")
                << "\n";
    }
    return ::testing::AssertionSuccess();
  }
  auto failure = ::testing::AssertionFailure()
                 << "Phoenix devices not ready after " << waited_ms << " ms";
  for (const auto id : backend.UnavailableDevices()) {
    failure << "; device " << id << " unavailable";
  }
  if (const auto error = backend.last_config_error()) {
    failure << "; first Configure failure: "
            << hardware::FormatConfigError(*error);
  }
  for (std::size_t i = 0; i < config.motors.size(); ++i) {
    const auto& motor = state.motors[i];
    if (!motor.valid) {
      failure << "; motor " << config.motors[i].name
              << " feedback invalid (position age " << motor.position_age_us
              << " us)";
    } else if (motor.voltage != 0.0) {
      failure << "; motor " << config.motors[i].name << " still at "
              << motor.voltage << " V";
    }
  }
  for (std::size_t i = 0; i < config.sensors.size(); ++i) {
    if (!state.sensors[i].valid) {
      failure << "; sensor " << config.sensors[i].name
              << " feedback invalid (position age "
              << state.sensors[i].position_age_us << " us)";
    }
  }
  return failure;
}

// Configure(), then AwaitReady(): ASSERT_TRUE(ConfigureReady(backend, c)).
inline ::testing::AssertionResult ConfigureReady(
    PhoenixBackend& backend, const hardware::Config& config) {
  if (backend.Configure(config)) return AwaitReady(backend, config);
  const auto error = backend.last_config_error();
  return ::testing::AssertionFailure()
         << "Configure refused: "
         << (error ? hardware::FormatConfigError(*error) : "no config error");
}

// One restore pass of `ids`, as the gateway runs one after a reset.
inline ::testing::AssertionResult RestorePass(PhoenixBackend& backend,
                                              std::span<const uint16_t> ids) {
  const auto deadline = std::chrono::steady_clock::now() + kReadyTimeout;
  backend.BeginRestoreAfterReset(ids);
  while (backend.PollRestore() == hardware::Backend::RestoreStatus::kPending) {
    if (std::chrono::steady_clock::now() >= deadline) {
      return ::testing::AssertionFailure() << "restore still pending";
    }
    std::this_thread::sleep_for(kReadPeriod);
  }
  return ::testing::AssertionSuccess();
}

inline bool FeedbackFreshForPump(const hardware::State& state) {
  const auto fresh = [](const auto& sample) {
    return sample.position_age_us < kFreshAgeUs &&
           sample.velocity_age_us < kFreshAgeUs;
  };
  return std::all_of(state.motors.begin(), state.motors.end(), fresh) &&
         std::all_of(state.sensors.begin(), state.sensors.end(), fresh);
}

// Until the returned instant, Apply still finds the motor feedback this read
// got fresh (younger than kFeedbackBoundUs); `read_start` when any was not.
inline std::chrono::steady_clock::time_point FreshUntil(
    const hardware::State& state,
    std::chrono::steady_clock::time_point read_start) {
  uint32_t age_us = 0;
  for (const auto& motor : state.motors) {
    if (!motor.valid && motor.id != 0) return read_start;
    age_us = std::max({age_us, motor.position_age_us, motor.velocity_age_us});
  }
  if (age_us >= kFeedbackBoundUs) return read_start;
  return read_start + std::chrono::microseconds(kFeedbackBoundUs - age_us);
}

// Reads every kReadPeriod, then calls `step(fresh_until)` to re-apply the
// one-shot requests (production re-sends them on every bridge heartbeat, so
// on stale reads too); an Apply done before `fresh_until` saw fresh feedback.
// Stops at the first failed step, or once `iters` steps ran and the last
// kSteadyReads reads were fresh; fails once kReadyTimeout has passed.
template <typename Step>
::testing::AssertionResult Pump(PhoenixBackend& backend, hardware::State& state,
                                int iters, Step step) {
  const auto deadline = std::chrono::steady_clock::now() + kReadyTimeout;
  int fresh_reads = 0;
  for (int i = 0;; ++i) {
    const auto read_start = std::chrono::steady_clock::now();
    backend.Read(state);
    fresh_reads = FeedbackFreshForPump(state) ? fresh_reads + 1 : 0;
    if (i >= iters && fresh_reads >= kSteadyReads) {
      return ::testing::AssertionSuccess();
    }
    if (std::chrono::steady_clock::now() >= deadline) break;
    if (auto result = step(FreshUntil(state, read_start)); !result) {
      return result;
    }
    std::this_thread::sleep_for(kReadPeriod);
  }
  auto failure = ::testing::AssertionFailure()
                 << "no " << kSteadyReads << " fresh reads in a row within "
                 << kReadyTimeout.count() << " s; last read:";
  for (std::size_t i = 0; i < state.motors.size(); ++i) {
    failure << " motor slot " << i << " age "
            << std::max(state.motors[i].position_age_us,
                        state.motors[i].velocity_age_us)
            << " us;";
  }
  return failure;
}

inline constexpr int kDefaultPumpIters = 20;  // PumpReads' steps by default.

// Pump re-applying `requests`; adds, not returns, a failure.
inline void PumpReads(PhoenixBackend& backend, hardware::State& state,
                      std::span<const hardware::MotorRequest> requests,
                      int iters = kDefaultPumpIters) {
  const auto pumped = Pump(backend, state, iters, [&](auto) {
    backend.Apply(requests);
    return ::testing::AssertionSuccess();
  });
  if (!pumped) ADD_FAILURE() << pumped.message();
}

// A TalonFX on the "rio" bus, every slot's gains zero (often the point).
inline hardware::MotorConfig MakeMotorConfig(uint16_t id, std::string_view name,
                                             int can_id) {
  hardware::MotorConfig motor;
  motor.id = id;
  motor.name = name;
  motor.can_id = can_id;
  return motor;
}

// MakeMotorConfig as a TalonFXS driving `arrangement`.
inline hardware::MotorConfig MakeFxsMotorConfig(
    uint16_t id, std::string_view name, int can_id,
    hardware::MotorArrangement arrangement) {
  hardware::MotorConfig motor = MakeMotorConfig(id, name, can_id);
  motor.controller = hardware::ControllerKind::kTalonFXS;
  motor.motor_arrangement = arrangement;
  return motor;
}

// A quadrature encoder on DIO `dio_a`/`dio_b`.
inline hardware::EncoderConfig MakeQuadratureEncoderConfig(
    uint16_t id, std::string_view name, int dio_a, int dio_b,
    double counts_per_rev, double offset_rot) {
  hardware::EncoderConfig encoder;
  encoder.id = id;
  encoder.name = name;
  encoder.kind = hardware::EncoderKind::kQuadrature;
  encoder.dio_a = dio_a;
  encoder.dio_b = dio_b;
  encoder.counts_per_rev = counts_per_rev;
  encoder.offset_rot = offset_rot;
  return encoder;
}

// A duty-cycle (absolute) encoder on DIO `dio`; it has no second channel.
inline hardware::EncoderConfig MakeDutyEncoderConfig(uint16_t id,
                                                     std::string_view name,
                                                     int dio,
                                                     double offset_rot) {
  hardware::EncoderConfig encoder;
  encoder.id = id;
  encoder.name = name;
  encoder.kind = hardware::EncoderKind::kDutyCycle;
  encoder.dio_a = dio;
  encoder.dio_b = -1;
  encoder.offset_rot = offset_rot;
  return encoder;
}

// A request for motor `id` in `mode` on slot 0, without feedforward.
inline hardware::MotorRequest MakeCommand(uint16_t id, hardware::Mode mode,
                                          double demand) {
  hardware::MotorRequest request;
  request.id = id;
  request.mode = mode;
  request.demand = demand;
  return request;
}

}  // namespace talos::rio::testing
