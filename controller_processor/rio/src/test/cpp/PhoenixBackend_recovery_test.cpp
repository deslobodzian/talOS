// Regression tests for PhoenixBackend recovery, diagnostic frame rates, limit
// switches, fault/staleness handling, async configure/restore exceptions,
// per-device reset polling, and the loop watchdog's neutral path.
#include <frc/DigitalInput.h>
#include <frc/simulation/PWMSim.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <ctre/phoenix6/controls/NeutralOut.hpp>
#include <exception>
#include <functional>
#include <future>
#include <initializer_list>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "PhoenixBackend.h"
#include "PhoenixBackend_test_support.h"
#include "PhoenixTestSupport.h"
#include "hardware/feedback.h"
#include "hardware/gateway.h"

namespace hw = talos::hardware;
namespace ph = ctre::phoenix6;

namespace {

using talos::rio::testing::ApplyTalonDefaults;
using talos::rio::testing::AwaitAnswer;
using talos::rio::testing::CapturedConsole;
using talos::rio::testing::ConfigureReady;
using talos::rio::testing::ContainsId;
using talos::rio::testing::EnabledDs;
using talos::rio::testing::EnsureHal;
using talos::rio::testing::kFreshAgeUs;
using talos::rio::testing::kReadyTimeout;
using talos::rio::testing::MakeCommand;
using talos::rio::testing::MakeDigitalOutput;
using talos::rio::testing::MakeMotorConfig;
using talos::rio::testing::MakePwmOutput;
using talos::rio::testing::Pump;
using talos::rio::testing::PumpReads;
using talos::rio::testing::ReadUntil;
using talos::rio::testing::RefreshTalonConfig;
using talos::rio::testing::RestorePass;
using talos::rio::testing::SimMotorVoltage;

}  // namespace

class PhoenixBackendRecovery : public ::testing::Test {
 protected:
  static auto& Motor(PhoenixBackend& backend, std::size_t i) {
    return *backend.motors_[i];
  }
  static auto& FxsMotor(PhoenixBackend& backend, std::size_t i) {
    return *backend.fxs_motors_[i];
  }
  static auto& SensorEncoder(PhoenixBackend& backend, std::size_t i) {
    return *backend.sensors_[i].encoder;
  }
  static auto& SensorImu(PhoenixBackend& backend, std::size_t i) {
    return *backend.sensors_[i].imu;
  }
  static void SetResetPoller(
      PhoenixBackend& backend,
      std::function<bool(ctre::phoenix6::hardware::ParentDevice&)> poller) {
    backend.poll_device_reset_ = std::move(poller);
  }
  static auto& MotorConfig(PhoenixBackend& backend, std::size_t i) {
    return backend.config_.motors[i];
  }
  // The signals Read refreshes: these tests' devices are all on "rio", one
  // network, so one span covers them.
  static void Refreshed(PhoenixBackend& backend) {
    ASSERT_EQ(backend.refresh_group_count_, 1u);
    backend.refresh_groups_[0] = {0, backend.refresh_signals_.size()};
  }
  static void StopRefreshing(PhoenixBackend& backend,
                             ctre::phoenix6::BaseStatusSignal& signal) {
    std::erase(backend.refresh_signals_, &signal);
    Refreshed(backend);
  }
  static void ResumeRefreshing(PhoenixBackend& backend,
                               ctre::phoenix6::BaseStatusSignal& signal) {
    backend.refresh_signals_.push_back(&signal);
    Refreshed(backend);
  }
  // Holds the rotor still under whatever voltage the TalonFX applies, so it
  // draws stall current, by taking the backend's rotor model out of the loop.
  static void StallRotor(PhoenixBackend& backend) {
    backend.is_simulation_ = false;
    Motor(backend, 0)
        .GetSimState()
        .SetRotorVelocity(units::turns_per_second_t{0});
  }
  static void MarkUnavailable(PhoenixBackend& backend, uint16_t id) {
    backend.unavailable_.push_back(id);
  }
  static std::size_t UnavailableCapacity(const PhoenixBackend& backend) {
    return backend.unavailable_.capacity();
  }
  static std::size_t RestoringIdsCapacity(const PhoenixBackend& backend) {
    return backend.restoring_ids_.capacity();
  }
  static const uint16_t* UnavailableData(const PhoenixBackend& backend) {
    return backend.unavailable_.data();
  }
  static const uint16_t* RestoringIdsData(const PhoenixBackend& backend) {
    return backend.restoring_ids_.data();
  }
  static void PushRestoreOp(PhoenixBackend& backend, uint16_t id,
                            std::function<bool()> op) {
    backend.restore_operations_.push_back({id, std::move(op)});
  }
  static void PopRestoreOp(PhoenixBackend& backend) {
    backend.restore_operations_.pop_back();
  }
  static void SetRestoreException(PhoenixBackend& backend,
                                  std::exception_ptr ex) {
    using Result = decltype(backend.restore_.get());
    std::promise<Result> p;
    p.set_exception(std::move(ex));
    backend.restore_ = p.get_future();
  }
  using RestoreTask = PhoenixBackend::RestoreTask;
  static void SetRestoreLauncher(
      PhoenixBackend& backend,
      std::function<
          std::future<std::optional<std::vector<uint16_t>>>(RestoreTask)>
          launcher) {
    backend.launch_restore_ = std::move(launcher);
  }
  static ::testing::AssertionResult WaitRestoreReady(PhoenixBackend& backend) {
    if (!backend.restore_.valid())
      return ::testing::AssertionFailure() << "restore future is not valid";
    if (backend.restore_.wait_for(kReadyTimeout) != std::future_status::ready)
      return ::testing::AssertionFailure() << "restore stayed pending";
    return ::testing::AssertionSuccess();
  }
  static void SetConfigureFuture(PhoenixBackend& backend,
                                 std::future<bool> future) {
    backend.configure_ = std::move(future);
  }
  static ::testing::AssertionResult WaitConfigureReady(
      PhoenixBackend& backend) {
    if (!backend.configure_.valid())
      return ::testing::AssertionFailure() << "configure future is not valid";
    if (backend.configure_.wait_for(kReadyTimeout) != std::future_status::ready)
      return ::testing::AssertionFailure() << "configure stayed pending";
    return ::testing::AssertionSuccess();
  }
  static void StopRefreshingHealth(PhoenixBackend& backend) {
    auto& motor = Motor(backend, 0);
    std::erase_if(backend.refresh_signals_, [&](auto* signal) {
      return signal == &motor.GetDeviceTemp(false) ||
             signal == &motor.GetSupplyCurrent(false);
    });
    Refreshed(backend);
    // Exercise hardware telemetry handling, without the ambient sim override.
    backend.is_simulation_ = false;
  }
};

TEST_F(PhoenixBackendRecovery, DiagnosticRatesRespectPhoenixSharedFrames) {
  EnsureHal();
  hw::Config config;
  config.status_hz = 200;
  config.motors.push_back(MakeMotorConfig(1, "motor", 1));
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));
  auto& motor = Motor(backend, 0);
  EXPECT_DOUBLE_EQ(motor.GetPosition(false).GetAppliedUpdateFrequency().value(),
                   200);
  EXPECT_DOUBLE_EQ(motor.GetVelocity(false).GetAppliedUpdateFrequency().value(),
                   200);
  EXPECT_DOUBLE_EQ(
      motor.GetMotorVoltage(false).GetAppliedUpdateFrequency().value(), 200);
  EXPECT_DOUBLE_EQ(
      motor.GetStatorCurrent(false).GetAppliedUpdateFrequency().value(), 200);
  EXPECT_DOUBLE_EQ(
      motor.GetSupplyCurrent(false).GetAppliedUpdateFrequency().value(), 200);
  EXPECT_DOUBLE_EQ(
      motor.GetDeviceTemp(false).GetAppliedUpdateFrequency().value(), 200);
  EXPECT_DOUBLE_EQ(
      motor.GetFaultField(false).GetAppliedUpdateFrequency().value(), 50);
}

// REQ-CONTRACT-40
TEST_F(PhoenixBackendRecovery, AMasterWithFollowersSendsItsOutputAt20Hz) {
  EnsureHal();
  for (const double status_hz : {200.0, 8.0}) {
    SCOPED_TRACE(status_hz);
    hw::Config config;
    config.status_hz = status_hz;
    config.command_timeout_us = 500'000;
    auto follower = MakeMotorConfig(20, "follower", 2);
    follower.master_id = 10;
    config.motors = {MakeMotorConfig(10, "lift", 1), follower};
    PhoenixBackend backend(true);
    ASSERT_TRUE(ConfigureReady(backend, config));
    auto& master = Motor(backend, 0);
    EXPECT_GE(master.GetDutyCycle(false).GetAppliedUpdateFrequency().value(),
              20.0);
    EXPECT_GE(master.GetMotorVoltage(false).GetAppliedUpdateFrequency().value(),
              20.0);
    if (status_hz > 50.0) {
      for (auto* motion : std::initializer_list<ph::BaseStatusSignal*>{
               &master.GetPosition(false), &master.GetVelocity(false)}) {
        ASSERT_TRUE(AwaitAnswer([&] {
                      return motion->SetUpdateFrequency(units::hertz_t{50});
                    }).IsOK());
      }
      EXPECT_DOUBLE_EQ(
          master.GetDutyCycle(false).GetAppliedUpdateFrequency().value(), 50.0)
          << "the master's DutyCycle is requested faster than MotorVoltage";
    }

    ASSERT_TRUE(
        AwaitAnswer([&] {
          return ph::BaseStatusSignal::SetUpdateFrequencyForAll(
              units::hertz_t{4}, master.GetPosition(false),
              master.GetVelocity(false), master.GetMotorVoltage(false),
              master.GetDutyCycle(false), master.GetStatorCurrent(false),
              master.GetSupplyCurrent(false), master.GetDeviceTemp(false));
        }).IsOK());
    ASSERT_LT(master.GetDutyCycle(false).GetAppliedUpdateFrequency().value(),
              20.0);
    ASSERT_LT(master.GetMotorVoltage(false).GetAppliedUpdateFrequency().value(),
              20.0);
    ASSERT_TRUE(RestorePass(backend, std::array<uint16_t, 1>{10}));
    EXPECT_GE(master.GetDutyCycle(false).GetAppliedUpdateFrequency().value(),
              20.0);
    EXPECT_GE(master.GetMotorVoltage(false).GetAppliedUpdateFrequency().value(),
              20.0);
    if (status_hz > 50.0) {
      ASSERT_TRUE(AwaitAnswer([&] {
                    return ph::BaseStatusSignal::SetUpdateFrequencyForAll(
                        units::hertz_t{4}, master.GetPosition(false),
                        master.GetVelocity(false),
                        master.GetStatorCurrent(false),
                        master.GetSupplyCurrent(false));
                  }).IsOK());
      EXPECT_DOUBLE_EQ(
          master.GetDutyCycle(false).GetAppliedUpdateFrequency().value(), 50.0);
      EXPECT_DOUBLE_EQ(
          master.GetMotorVoltage(false).GetAppliedUpdateFrequency().value(),
          50.0);
    }
  }
}

TEST_F(PhoenixBackendRecovery, AppliesConfiguredHardwareLimitSwitches) {
  EnsureHal();
  hw::Config config;
  auto lift = MakeMotorConfig(1, "lift", 1);
  lift.forward_limit_switch = hw::LimitSwitch::kNormallyClosed;
  lift.reverse_limit_switch = hw::LimitSwitch::kDisabled;
  config.motors.push_back(lift);
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));
  ph::configs::TalonFXConfiguration applied;
  ASSERT_TRUE(RefreshTalonConfig(Motor(backend, 0), applied));
  const auto& limits = applied.HardwareLimitSwitch;
  EXPECT_TRUE(limits.ForwardLimitEnable);
  EXPECT_EQ(limits.ForwardLimitType.value,
            ph::signals::ForwardLimitTypeValue::NormallyClosed);
  EXPECT_EQ(limits.ForwardLimitSource.value,
            ph::signals::ForwardLimitSourceValue::LimitSwitchPin);
  EXPECT_FALSE(limits.ReverseLimitEnable);
}

// REQ-SAFE-48
TEST_F(PhoenixBackendRecovery, AppliesConfiguredSoftLimits) {
  EnsureHal();
  hw::Config config;
  auto arm = MakeMotorConfig(1, "arm", 1);
  arm.sensor_to_mechanism_ratio = 4.0;
  arm.soft_limits = true;
  arm.reverse_limit_rot = -0.125;
  arm.forward_limit_rot = 0.375;
  config.motors = {arm, MakeMotorConfig(2, "roller", 2)};
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));

  ph::configs::TalonFXConfiguration applied;
  ASSERT_TRUE(RefreshTalonConfig(Motor(backend, 0), applied));
  EXPECT_DOUBLE_EQ(
      applied.SoftwareLimitSwitch.ForwardSoftLimitThreshold.value(), 0.375);
  EXPECT_DOUBLE_EQ(
      applied.SoftwareLimitSwitch.ReverseSoftLimitThreshold.value(), -0.125);
  EXPECT_TRUE(applied.SoftwareLimitSwitch.ForwardSoftLimitEnable);
  EXPECT_TRUE(applied.SoftwareLimitSwitch.ReverseSoftLimitEnable);

  ASSERT_TRUE(RefreshTalonConfig(Motor(backend, 1), applied));
  EXPECT_FALSE(applied.SoftwareLimitSwitch.ForwardSoftLimitEnable);
  EXPECT_FALSE(applied.SoftwareLimitSwitch.ReverseSoftLimitEnable);
}

TEST_F(PhoenixBackendRecovery, StaleHealthDoesNotInvalidateMotionFeedback) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  config.motors.push_back(MakeMotorConfig(1, "motor", 1));
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));
  const std::array commands{MakeCommand(1, hw::Mode::kVoltage, 6.0)};
  hw::State state;
  PumpReads(backend, state, commands, 30);
  ASSERT_TRUE(state.motors[0].valid);
  StopRefreshingHealth(backend);
  PumpReads(backend, state, commands, 65);
  EXPECT_TRUE(state.motors[0].valid);
  EXPECT_GT(state.motors[0].voltage, 3.0);
  EXPECT_DOUBLE_EQ(state.motors[0].temperature_c, 0.0);
  EXPECT_DOUBLE_EQ(state.motors[0].supply_current_a, 0.0);
}

// REQ-CONTRACT-32
TEST_F(PhoenixBackendRecovery, InvalidMotionFeedbackZeroesSupplyCurrent) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  config.motors.push_back(MakeMotorConfig(1, "motor", 1));
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));
  const std::array commands{MakeCommand(1, hw::Mode::kVoltage, 6.0)};
  StallRotor(backend);
  hw::State state;
  PumpReads(backend, state, commands, 30);
  ASSERT_TRUE(state.motors[0].valid);
  ASSERT_GT(std::abs(state.motors[0].supply_current_a), 1.0);
  MarkUnavailable(backend, 1);
  auto& supply = Motor(backend, 0).GetSupplyCurrent(false);
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    return supply.GetTimestamp().GetLatency().value() < 0.02;
  }));
  EXPECT_FALSE(state.motors[0].valid);
  EXPECT_DOUBLE_EQ(state.motors[0].supply_current_a, 0.0);
  EXPECT_DOUBLE_EQ(state.motors[0].stator_current_a, 0.0);
  EXPECT_DOUBLE_EQ(state.motors[0].voltage, 0.0);
  EXPECT_DOUBLE_EQ(state.motors[0].position_rot, 0.0);
  EXPECT_DOUBLE_EQ(state.motors[0].velocity_rps, 0.0);
}

// REQ-SAFE-22
TEST_F(PhoenixBackendRecovery, LateFeedbackStaysValidAndIsReportedLate) {
  EnsureHal();
  CapturedConsole console;
  hw::Config config;
  config.motors.push_back(MakeMotorConfig(1, "motor", 1));
  PhoenixBackend backend(true, console.log());
  ASSERT_TRUE(ConfigureReady(backend, config));
  (void)console.Lines({});
  auto& position = Motor(backend, 0).GetPosition(false);
  StopRefreshing(backend, position);
  hw::State state;
  constexpr uint32_t kGapUs = 70'000;
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    return state.motors[0].position_age_us >= kGapUs;
  }));
  EXPECT_TRUE(state.motors[0].valid);
  ResumeRefreshing(backend, position);
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    return state.motors[0].position_age_us < kFreshAgeUs;
  }));
  EXPECT_TRUE(state.motors[0].valid);
  EXPECT_FALSE(console.Lines({"feedback LATE"}).empty());
  constexpr std::string_view kOnTime = "feedback ON TIME (peak_age_us=";
  uint64_t peak_age_us = 0;
  for (const auto& line : console.Lines({kOnTime})) {
    const auto at = line.find(kOnTime);
    peak_age_us = std::max<uint64_t>(
        peak_age_us, std::stoull(line.substr(at + kOnTime.size())));
  }
  EXPECT_GE(peak_age_us, kGapUs);
}

// REQ-CONTRACT-32
TEST_F(PhoenixBackendRecovery, StaleFaultFieldClearsLimitsAndKeepsFaults) {
  enum class Row { kForwardHardLimit, kStatorLimiter, kOverSupplyFault };
  constexpr uint32_t kOverSupplyVFlag = uint32_t{1} << 18;
  static_assert(hw::MotorFaulted(kOverSupplyVFlag));
  for (const Row row :
       {Row::kForwardHardLimit, Row::kStatorLimiter, Row::kOverSupplyFault}) {
    const uint32_t bit =
        row == Row::kForwardHardLimit ? hw::kMotorForwardHardLimitFlag
        : row == Row::kStatorLimiter  ? hw::kMotorCurrentLimitFlags
                                      : kOverSupplyVFlag;
    SCOPED_TRACE(row == Row::kForwardHardLimit ? "forward hard limit"
                 : row == Row::kStatorLimiter  ? "stator current limit"
                                               : "over-supply voltage fault");
    EnsureHal();
    EnabledDs ds;
    hw::Config config;
    auto motor = MakeMotorConfig(1, "motor", 1);
    motor.stator_limit_a = 10;
    config.motors.push_back(motor);
    PhoenixBackend backend(true);
    ASSERT_TRUE(ConfigureReady(backend, config));
    const std::array commands{MakeCommand(
        1, hw::Mode::kVoltage, row == Row::kStatorLimiter ? 6.0 : 2.0)};
    hw::State state;
    auto& sim = Motor(backend, 0).GetSimState();
    struct SimReset {
      ph::sim::TalonFXSimState& sim;
      ~SimReset() {
        sim.SetForwardLimit(false);
        sim.SetSupplyVoltage(units::volt_t{12.0});
      }
    } reset{sim};
    if (row == Row::kStatorLimiter) StallRotor(backend);
    if (row == Row::kForwardHardLimit) sim.SetForwardLimit(true);
    if (row == Row::kOverSupplyFault) sim.SetSupplyVoltage(units::volt_t{30.0});
    if (row != Row::kOverSupplyFault) PumpReads(backend, state, commands, 30);
    auto& faults = Motor(backend, 0).GetFaultField(false);
    ASSERT_TRUE(ReadUntil(backend, state, [&] {
      backend.Apply(commands);
      return state.motors[0].valid && (state.motors[0].fault_flags & bit) != 0;
    }));
    StopRefreshing(backend, faults);
    PumpReads(backend, state, commands, 30);
    ASSERT_GE(faults.GetTimestamp().GetLatency().value(), 0.05);
    EXPECT_TRUE(state.motors[0].valid);
    if (row == Row::kOverSupplyFault) {
      EXPECT_NE(state.motors[0].fault_flags & bit, 0u);
      EXPECT_TRUE(hw::MotorFaulted(state.motors[0].fault_flags));
      sim.SetSupplyVoltage(units::volt_t{12.0});
      ResumeRefreshing(backend, faults);
      ASSERT_TRUE(ReadUntil(backend, state, [&] {
        return (state.motors[0].fault_flags & kOverSupplyVFlag) == 0;
      }));
    } else {
      EXPECT_EQ(state.motors[0].fault_flags & hw::kMotorNotFaultFlags, 0u);
    }
  }
}

TEST_F(PhoenixBackendRecovery, RestoreDoesNotReconfigureUnrelatedMotor) {
  EnsureHal();
  hw::Config config;
  auto first = MakeMotorConfig(1, "first", 1);
  auto second = MakeMotorConfig(2, "second", 2);
  first.slots[0].p = 3;
  second.slots[0].p = 5;
  config.motors = {first, second};
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));
  ASSERT_TRUE(ApplyTalonDefaults(Motor(backend, 0)));
  ASSERT_TRUE(ApplyTalonDefaults(Motor(backend, 1)));
  ASSERT_TRUE(RestorePass(backend, std::array<uint16_t, 1>{1}));
  EXPECT_TRUE(backend.UnavailableDevices().empty());
  ph::configs::TalonFXConfiguration applied;
  ASSERT_TRUE(RefreshTalonConfig(Motor(backend, 0), applied));
  EXPECT_DOUBLE_EQ(applied.Slot0.kP, 3);
  ASSERT_TRUE(RefreshTalonConfig(Motor(backend, 1), applied));
  EXPECT_DOUBLE_EQ(applied.Slot0.kP, 0);
}

TEST_F(PhoenixBackendRecovery, SendFailureNeutralizesOnlyThatMotor) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  auto follower = MakeMotorConfig(20, "follower", 2);
  follower.master_id = 10;
  config.motors = {MakeMotorConfig(10, "master", 1), follower,
                   MakeMotorConfig(30, "independent", 3)};
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));
  const std::array commands{MakeCommand(10, hw::Mode::kVoltage, 6.0),
                            MakeCommand(20, hw::Mode::kVoltage, 0.0),
                            MakeCommand(30, hw::Mode::kVoltage, 6.0)};
  hw::State state;
  PumpReads(backend, state, commands, 30);
  for (std::size_t i = 0; i < config.motors.size(); ++i)
    ASSERT_TRUE(state.motors[i].valid) << i;
  MotorConfig(backend, 0).can_id = 99;
  int checked = 0;
  ASSERT_TRUE(Pump(backend, state, 30, [&](auto fresh_until) {
    if (!backend.Apply(commands))
      return ::testing::AssertionFailure() << "Apply refused";
    if (std::chrono::steady_clock::now() >= fresh_until)
      return ::testing::AssertionSuccess();
    ++checked;
    const auto failed = backend.ApplyFailedDevices();
    if (std::vector<uint16_t>(failed.begin(), failed.end()) ==
        std::vector<uint16_t>{20})
      return ::testing::AssertionSuccess();
    return ::testing::AssertionFailure() << "unexpected failed set";
  }));
  ASSERT_GT(checked, 0);
  EXPECT_GT(SimMotorVoltage(3), 3.0);
  EXPECT_GT(SimMotorVoltage(1), 3.0);
  EXPECT_NEAR(SimMotorVoltage(2), 0.0, 0.5);

  MotorConfig(backend, 0).can_id = 1;
  ASSERT_TRUE(Pump(backend, state, 30, [&](auto) {
    if (!backend.Apply(commands))
      return ::testing::AssertionFailure() << "Apply refused";
    if (!backend.ApplyFailedDevices().empty())
      return ::testing::AssertionFailure() << "a send still failed";
    return ::testing::AssertionSuccess();
  }));
  EXPECT_GT(SimMotorVoltage(2), 3.0);
}

// REQ-SAFE-26
// REQ-CONTRACT-32
TEST_F(PhoenixBackendRecovery, LowStatusHzDiagnosticsStayValidAcrossFrames) {
  for (const auto& [hz, expected_us] :
       std::array<std::pair<double, uint32_t>, 9>{
           {{200.0, 50'000u},
            {50.0, 50'000u},
            {25.0, 100'000u},
            {20.0, 125'000u},
            {10.0, 250'000u},
            {8.0, 312'500u},
            {0.0, 50'000u},
            {-10.0, 50'000u},
            {std::numeric_limits<double>::quiet_NaN(), 50'000u}}}) {
    EXPECT_EQ(hw::DiagnosticMaxAgeUs(hz), expected_us);
  }

  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  config.command_timeout_us = 500'000;
  config.status_hz = 10.0;
  config.motors.push_back(MakeMotorConfig(1, "motor", 1));

  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));

  auto& motor = Motor(backend, 0);
  auto& sim = motor.GetSimState();
  struct SimReset {
    ph::sim::TalonFXSimState& sim;
    ~SimReset() { sim.SetForwardLimit(false); }
  } reset{sim};
  StallRotor(backend);
  const std::array drive_reverse{MakeCommand(1, hw::Mode::kVoltage, -6.0)};
  hw::State state;
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    backend.Apply(drive_reverse);
    return state.motors[0].valid && std::abs(state.motors[0].voltage) > 1.0 &&
           std::abs(state.motors[0].stator_current_a) > 10.0 &&
           std::abs(state.motors[0].supply_current_a) > 1.0 &&
           (state.motors[0].fault_flags & hw::kMotorCurrentLimitFlags) != 0;
  }));

  auto& volts = motor.GetMotorVoltage(false);
  auto& amps = motor.GetStatorCurrent(false);
  auto& supply = motor.GetSupplyCurrent(false);
  auto& faults = motor.GetFaultField(false);
  const std::array<ph::BaseStatusSignal*, 4> diag_signals{&volts, &amps,
                                                          &supply, &faults};
  const auto diag_latencies = [&] {
    return std::array{volts.GetTimestamp().GetLatency().value(),
                      amps.GetTimestamp().GetLatency().value(),
                      supply.GetTimestamp().GetLatency().value(),
                      faults.GetTimestamp().GetLatency().value()};
  };

  int reads_over_50ms = 0;
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    backend.Apply(drive_reverse);
    const auto lats = diag_latencies();
    const double max_diag_age_s = *std::max_element(lats.begin(), lats.end());
    if (max_diag_age_s < 0.24) {
      EXPECT_TRUE(state.motors[0].valid);
      EXPECT_GT(std::abs(state.motors[0].voltage), 1.0);
      EXPECT_GT(std::abs(state.motors[0].stator_current_a), 10.0);
      EXPECT_GT(std::abs(state.motors[0].supply_current_a), 1.0);
      EXPECT_NE(state.motors[0].fault_flags & hw::kMotorCurrentLimitFlags, 0u);
      if (max_diag_age_s >= 0.055) ++reads_over_50ms;
    }
    return reads_over_50ms >= 10;
  }));

  sim.SetForwardLimit(true);
  const std::array drive_forward{MakeCommand(1, hw::Mode::kVoltage, 2.0)};
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    backend.Apply(drive_forward);
    return state.motors[0].valid &&
           (state.motors[0].fault_flags & hw::kMotorForwardHardLimitFlag) != 0;
  }));

  int limit_reads_over_50ms = 0;
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    backend.Apply(drive_forward);
    const double fault_age_s = faults.GetTimestamp().GetLatency().value();
    if (fault_age_s < 0.24) {
      EXPECT_NE(state.motors[0].fault_flags & hw::kMotorForwardHardLimitFlag,
                0u);
      if (fault_age_s >= 0.055) ++limit_reads_over_50ms;
    }
    return limit_reads_over_50ms >= 5;
  }));

  sim.SetForwardLimit(false);
  bool observed_mid_window = false;
  for (int attempt = 0; attempt < 5 && !observed_mid_window; ++attempt) {
    ASSERT_TRUE(ReadUntil(backend, state, [&] {
      backend.Apply(drive_reverse);
      const auto lats = diag_latencies();
      return state.motors[0].valid && std::abs(state.motors[0].voltage) > 1.0 &&
             std::abs(state.motors[0].stator_current_a) > 10.0 &&
             std::abs(state.motors[0].supply_current_a) > 1.0 &&
             (state.motors[0].fault_flags & hw::kMotorCurrentLimitFlags) != 0 &&
             std::all_of(lats.begin(), lats.end(),
                         [](double v) { return v < 0.05; });
    }));
    for (auto* sig : diag_signals) StopRefreshing(backend, *sig);

    ASSERT_TRUE(ReadUntil(backend, state, [&] {
      backend.Apply(drive_reverse);
      const auto lats = diag_latencies();
      return std::all_of(lats.begin(), lats.end(),
                         [](double v) { return v >= 0.07; });
    }));
    const auto lats = diag_latencies();
    if (*std::max_element(lats.begin(), lats.end()) >= 0.24) {
      for (auto* sig : diag_signals) ResumeRefreshing(backend, *sig);
      continue;
    }
    observed_mid_window = true;
    EXPECT_TRUE(state.motors[0].valid);
    EXPECT_GT(std::abs(state.motors[0].voltage), 1.0);
    EXPECT_GT(std::abs(state.motors[0].stator_current_a), 10.0);
    EXPECT_GT(std::abs(state.motors[0].supply_current_a), 1.0);
    EXPECT_NE(state.motors[0].fault_flags & hw::kMotorCurrentLimitFlags, 0u);
  }
  ASSERT_TRUE(observed_mid_window);

  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    backend.Apply(drive_reverse);
    const auto lats = diag_latencies();
    return std::all_of(lats.begin(), lats.end(),
                       [](double v) { return v >= 0.26; });
  }));
  EXPECT_TRUE(state.motors[0].valid);
  EXPECT_DOUBLE_EQ(state.motors[0].voltage, 0.0);
  EXPECT_DOUBLE_EQ(state.motors[0].stator_current_a, 0.0);
  EXPECT_DOUBLE_EQ(state.motors[0].supply_current_a, 0.0);
  EXPECT_EQ(state.motors[0].fault_flags & hw::kMotorNotFaultFlags, 0u);
  backend.Neutral();
}

// REQ-SAFE-21
TEST_F(PhoenixBackendRecovery, AsyncConfigureCatchesExceptionsAsFailure) {
  EnsureHal();
  CapturedConsole console;
  PhoenixBackend backend(true, console.log());

  hw::Config invalid;
  invalid.period_us = 0;
  ASSERT_NO_THROW(backend.BeginConfigure(invalid));
  ASSERT_TRUE(WaitConfigureReady(backend));
  hw::Backend::ConfigureStatus status = hw::Backend::ConfigureStatus::kPending;
  ASSERT_NO_THROW(status = backend.PollConfigure());
  EXPECT_EQ(status, hw::Backend::ConfigureStatus::kFailed);
  ASSERT_TRUE(backend.last_config_error().has_value());
  EXPECT_FALSE(backend.last_config_error()->message.empty());
  EXPECT_FALSE(console.Lines({"[phoenix]", "config failed"}).empty());

  frc::DigitalInput occupied_dio{7};
  hw::Config dio_conflict;
  hw::DigitalInputConfig di;
  di.id = 40;
  di.name = "conflict_di";
  di.dio = 7;
  dio_conflict.digital_inputs.push_back(di);
  hw::Gateway gateway{backend, 1};
  ASSERT_TRUE(gateway.BeginReconfigure(dio_conflict));
  ASSERT_TRUE(WaitConfigureReady(backend));
  ASSERT_NO_THROW(gateway.Tick(5000, false));
  EXPECT_FALSE(gateway.configuring());
  EXPECT_FALSE(gateway.configured());
  EXPECT_TRUE((gateway.snapshot().flags & hw::kHardwareFault) != 0);
  ASSERT_TRUE(gateway.config_error().has_value());
  EXPECT_FALSE(gateway.config_error()->message.empty());

  for (const auto& [ex, needle] :
       std::array<std::pair<std::exception_ptr, std::string_view>, 2>{
           {{std::make_exception_ptr(
                 std::runtime_error("injected future error")),
             "injected future error"},
            {std::make_exception_ptr(42), ""}}}) {
    std::promise<bool> p;
    p.set_exception(ex);
    SetConfigureFuture(backend, p.get_future());
    ASSERT_NO_THROW(status = backend.PollConfigure());
    EXPECT_EQ(status, hw::Backend::ConfigureStatus::kFailed);
    ASSERT_TRUE(backend.last_config_error().has_value());
    EXPECT_FALSE(backend.last_config_error()->message.empty());
    if (!needle.empty()) {
      EXPECT_NE(backend.last_config_error()->message.find(needle),
                std::string::npos);
    }
  }
}

// REQ-SAFE-24
// REQ-RT-07
TEST_F(PhoenixBackendRecovery,
       RestorePreallocatesAndCatchesExceptionsAsFailure) {
  EnsureHal();
  CapturedConsole console;
  hw::Config config;
  auto follower = MakeMotorConfig(20, "follower", 2);
  follower.master_id = 10;
  config.motors = {MakeMotorConfig(10, "lift", 1), follower};
  PhoenixBackend backend(true, console.log());
  ASSERT_TRUE(ConfigureReady(backend, config));

  constexpr std::size_t kBudget = hw::kMaxMotors + hw::kMaxSensors;
  EXPECT_GE(UnavailableCapacity(backend), kBudget);
  EXPECT_GE(RestoringIdsCapacity(backend), kBudget);
  const uint16_t* unavailable_before = UnavailableData(backend);
  const uint16_t* restoring_before = RestoringIdsData(backend);

  const std::array<uint16_t, 1> ids{10};
  hw::Backend::RestoreStatus status = hw::Backend::RestoreStatus::kPending;

  PushRestoreOp(backend, 10, []() -> bool {
    throw std::runtime_error("injected restore op error");
  });
  ASSERT_NO_THROW(backend.BeginRestoreAfterReset(ids));
  EXPECT_EQ(UnavailableData(backend), unavailable_before);
  EXPECT_EQ(RestoringIdsData(backend), restoring_before);
  ASSERT_TRUE(WaitRestoreReady(backend));
  ASSERT_NO_THROW(status = backend.PollRestore());
  EXPECT_EQ(status, hw::Backend::RestoreStatus::kFailed);
  EXPECT_TRUE(ContainsId(backend.UnavailableDevices(), 10));
  EXPECT_TRUE(ContainsId(backend.UnavailableDevices(), 20));
  EXPECT_FALSE(
      console
          .Lines({"[phoenix]", "restore failed", "injected restore op error"})
          .empty());
  PopRestoreOp(backend);

  PushRestoreOp(backend, 10, []() -> bool { throw 42; });
  ASSERT_NO_THROW(backend.BeginRestoreAfterReset(ids));
  ASSERT_TRUE(WaitRestoreReady(backend));
  ASSERT_NO_THROW(status = backend.PollRestore());
  EXPECT_EQ(status, hw::Backend::RestoreStatus::kFailed);
  EXPECT_TRUE(ContainsId(backend.UnavailableDevices(), 10));
  PopRestoreOp(backend);

  for (const auto& [ex, needle] :
       std::array<std::pair<std::exception_ptr, std::string_view>, 2>{
           {{std::make_exception_ptr(
                 std::runtime_error("injected future error")),
             "injected future error"},
            {std::make_exception_ptr(42), ""}}}) {
    SetRestoreException(backend, ex);
    ASSERT_NO_THROW(status = backend.PollRestore());
    EXPECT_EQ(status, hw::Backend::RestoreStatus::kFailed);
    EXPECT_TRUE(ContainsId(backend.UnavailableDevices(), 10));
    if (!needle.empty()) {
      EXPECT_FALSE(
          console.Lines({"[phoenix]", "restore failed", needle}).empty());
    }
  }

  SetRestoreLauncher(
      backend,
      [](const RestoreTask&)
          -> std::future<std::optional<std::vector<uint16_t>>> {
        throw std::system_error(
            std::make_error_code(std::errc::resource_unavailable_try_again),
            "injected EAGAIN");
      });
  ASSERT_NO_THROW(backend.BeginRestoreAfterReset(ids));
  ASSERT_NO_THROW(status = backend.PollRestore());
  EXPECT_EQ(status, hw::Backend::RestoreStatus::kFailed);
  EXPECT_TRUE(ContainsId(backend.UnavailableDevices(), 10));
  EXPECT_TRUE(ContainsId(backend.UnavailableDevices(), 20));
  EXPECT_FALSE(console.Lines({"[phoenix]", "restore failed", "injected EAGAIN"})
                   .empty());
  SetRestoreLauncher(backend, nullptr);

  ASSERT_TRUE(RestorePass(backend, ids));
  EXPECT_TRUE(backend.UnavailableDevices().empty());
}

// REQ-SAFE-24
TEST_F(PhoenixBackendRecovery, PollDeviceResetsReportsLogicalIdsClearsAndLogs) {
  EnsureHal();
  CapturedConsole console;
  hw::Config config;
  config.motors = {MakeMotorConfig(10, "lift", 1),
                   MakeMotorConfig(11, "intake", 4)};
  config.sensors = {
      hw::SensorConfig{20, "steer_enc", hw::SensorKind::kCANcoder, 2, "rio"},
      hw::SensorConfig{30, "imu", hw::SensorKind::kPigeon2, 3, "rio"}};

  PhoenixBackend backend(true, console.log());
  ASSERT_TRUE(ConfigureReady(backend, config));

  std::vector<uint16_t> reset_ids{999};
  backend.PollDeviceResets(reset_ids);
  reset_ids = {999};
  EXPECT_FALSE(backend.PollDeviceResets(reset_ids));
  EXPECT_TRUE(reset_ids.empty());

  std::vector<ph::hardware::ParentDevice*> latched;
  SetResetPoller(backend, [&latched](ph::hardware::ParentDevice& device) {
    const auto it = std::find(latched.begin(), latched.end(), &device);
    if (it == latched.end()) return false;
    latched.erase(it);
    return true;
  });

  reset_ids = {999};
  EXPECT_FALSE(backend.PollDeviceResets(reset_ids));
  EXPECT_TRUE(reset_ids.empty());

  latched = {&Motor(backend, 0), &SensorEncoder(backend, 0),
             &SensorImu(backend, 1)};
  reset_ids = {999};
  ASSERT_TRUE(backend.PollDeviceResets(reset_ids));
  EXPECT_EQ(reset_ids, (std::vector<uint16_t>{10, 20, 30}));

  for (const auto* line : {"[phoenix] device reset detected: motor lift "
                           "(id=10, bus=rio, can_id=1)",
                           "[phoenix] device reset detected: sensor steer_enc "
                           "(id=20, bus=rio, can_id=2)",
                           "[phoenix] device reset detected: sensor imu "
                           "(id=30, bus=rio, can_id=3)"}) {
    EXPECT_EQ(console.Lines({line}).size(), 1u) << line;
  }
  EXPECT_TRUE(console.Lines({"device reset detected:", "intake"}).empty());

  EXPECT_FALSE(backend.PollDeviceResets(reset_ids));
  EXPECT_TRUE(reset_ids.empty());

  latched = {&SensorImu(backend, 1)};
  ASSERT_TRUE(backend.PollDeviceResets(reset_ids));
  EXPECT_EQ(reset_ids, (std::vector<uint16_t>{30}));
  EXPECT_FALSE(backend.PollDeviceResets(reset_ids));
  EXPECT_TRUE(reset_ids.empty());
}

class PhoenixBackendWatchdog : public ::testing::Test {
 protected:
  static std::mutex& DevicesMutex(PhoenixBackend& backend) {
    return backend.devices_mutex_;
  }
  static std::string_view AppliedControl(PhoenixBackend& backend,
                                         std::size_t i) {
    return backend.motors_[i]->GetAppliedControl()->GetName();
  }
  // Puts `device` in motor slot `i`'s place and returns the one it held,
  // which still owns the signals Read refreshes for that slot.
  static std::unique_ptr<ctre::phoenix6::hardware::TalonFX> SwapMotor(
      PhoenixBackend& backend, std::size_t i,
      std::unique_ptr<ctre::phoenix6::hardware::TalonFX> device) {
    return std::exchange(backend.motors_[i], std::move(device));
  }
};

class PhoenixBackendWatchdogSendFailure
    : public PhoenixBackendWatchdog,
      public ::testing::WithParamInterface<std::size_t> {
 protected:
  // Test-only fault injection: a TalonFX handle every control request of
  // which fails as Phoenix fails one to a device that has left the bus
  // (Phoenix desktop simulation answers every send to a constructed device).
  class UnpluggedTalonFX final : public ctre::phoenix6::hardware::TalonFX {
   public:
    using TalonFX::TalonFX;

   protected:
    ctre::phoenix::StatusCode SetControlPrivate(
        const ctre::phoenix6::controls::ControlRequest& /*request*/) override {
      return ctre::phoenix::StatusCode::EcuIsNotPresent;
    }
  };
  // A CAN id no motor of the test's configuration has.
  static constexpr int kUnpluggedCanId = 62;
};

// REQ-SAFE-03, REQ-SAFE-25
TEST_P(PhoenixBackendWatchdogSendFailure,
       AFailedNeutralSendHoldsBackNoOtherOutput) {
  EnsureHal();
  EnabledDs ds;
  hw::Config c;
  c.motors = {MakeMotorConfig(10, "left", 1), MakeMotorConfig(20, "middle", 2),
              MakeMotorConfig(30, "right", 3)};
  c.digital_outputs.push_back(MakeDigitalOutput(40, "solenoid", 5));
  c.pwm_outputs.push_back(MakePwmOutput(50, "servo", 0));
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, c));
  const std::array commands{MakeCommand(10, hw::Mode::kVoltage, 6.0),
                            MakeCommand(20, hw::Mode::kVoltage, 6.0),
                            MakeCommand(30, hw::Mode::kVoltage, 6.0)};
  hw::State state;
  PumpReads(backend, state, commands, 5);

  const std::size_t dead = GetParam();
  auto unplugged =
      std::make_unique<UnpluggedTalonFX>(kUnpluggedCanId, ph::CANBus{"rio"});
  ASSERT_FALSE(unplugged->SetControl(ph::controls::NeutralOut{}).IsOK());
  auto device = SwapMotor(backend, dead, std::move(unplugged));

  frc::sim::PWMSim pwm_sim{0};
  const auto drive = [&] {
    ASSERT_TRUE(backend.ApplyOutputs(
        std::array{hw::DigitalOutputRequest{40, true}},
        std::array{hw::PwmRequest{50, hw::PwmMode::kPulse, 0.75}}));
    ASSERT_TRUE(backend.Apply(commands));
    for (std::size_t i = 0; i < c.motors.size(); ++i) {
      if (i != dead) {
        ASSERT_EQ(AppliedControl(backend, i), "VoltageOut") << i;
      }
    }
    ASSERT_TRUE(backend.Read(state));
    ASSERT_TRUE(state.digital_outputs[0].value);
    ASSERT_GT(pwm_sim.GetPulseMicrosecond(), 0);
  };
  const auto expect_neutral = [&] {
    for (std::size_t i = 0; i < c.motors.size(); ++i) {
      if (i != dead) {
        EXPECT_EQ(AppliedControl(backend, i), "NeutralOut") << i;
      }
    }
    ASSERT_TRUE(backend.Read(state));
    EXPECT_FALSE(state.digital_outputs[0].value);
    EXPECT_EQ(pwm_sim.GetPulseMicrosecond(), 0);
  };
  {
    SCOPED_TRACE("Neutral");
    ASSERT_NO_FATAL_FAILURE(drive());
    const uint64_t failures = backend.neutral_send_failure_count();
    backend.Neutral();
    EXPECT_EQ(backend.neutral_send_failure_count(), failures + 1);
    expect_neutral();
  }
  {
    SCOPED_TRACE("WatchdogNeutral");
    ASSERT_NO_FATAL_FAILURE(drive());
    const uint64_t failures = backend.neutral_send_failure_count();
    bool sent = true;
    std::thread watchdog{[&] { sent = backend.WatchdogNeutral(); }};
    watchdog.join();
    EXPECT_FALSE(sent);
    EXPECT_EQ(backend.neutral_send_failure_count(), failures);
    expect_neutral();
  }
  SwapMotor(backend, dead, std::move(device));
  backend.Neutral();
}

INSTANTIATE_TEST_SUITE_P(DeadSlot, PhoenixBackendWatchdogSendFailure,
                         ::testing::Range<std::size_t>(0, 3));

// REQ-SAFE-25
TEST_F(PhoenixBackendWatchdog, NeutralizesEveryOutputUnlessAConfigureHoldsIt) {
  EnsureHal();
  EnabledDs ds;
  hw::Config c;
  c.motors = {MakeMotorConfig(10, "left", 1), MakeMotorConfig(20, "right", 2)};
  c.digital_outputs.push_back(MakeDigitalOutput(40, "solenoid", 5));
  c.pwm_outputs.push_back(MakePwmOutput(50, "servo", 0));
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, c));

  const std::array commands{MakeCommand(10, hw::Mode::kVoltage, 6.0),
                            MakeCommand(20, hw::Mode::kVoltage, 6.0)};
  ASSERT_TRUE(backend.ApplyOutputs(
      std::array{hw::DigitalOutputRequest{40, true}},
      std::array{hw::PwmRequest{50, hw::PwmMode::kPulse, 0.75}}));
  hw::State state;
  PumpReads(backend, state, commands, 5);
  frc::sim::PWMSim pwm_sim{0};
  ASSERT_GT(pwm_sim.GetPulseMicrosecond(), 0);

  {
    std::unique_lock configuring{DevicesMutex(backend)};
    std::promise<bool> sent;
    auto returned = sent.get_future();
    std::thread watchdog{[&] { sent.set_value(backend.WatchdogNeutral()); }};
    const auto status = returned.wait_for(kReadyTimeout);
    configuring.unlock();
    watchdog.join();
    ASSERT_EQ(status, std::future_status::ready)
        << "WatchdogNeutral() waited on the configure's lock";
    EXPECT_FALSE(returned.get());
  }
  ASSERT_TRUE(backend.Read(state));
  EXPECT_TRUE(state.digital_outputs[0].value);
  EXPECT_GT(pwm_sim.GetPulseMicrosecond(), 0);
  EXPECT_EQ(AppliedControl(backend, 0), "VoltageOut");

  bool sent = false;
  std::thread watchdog{[&] { sent = backend.WatchdogNeutral(); }};
  watchdog.join();
  EXPECT_TRUE(sent);
  ASSERT_TRUE(backend.Read(state));
  EXPECT_FALSE(state.digital_outputs[0].value);
  EXPECT_DOUBLE_EQ(state.pwm_outputs[0].output, 0.0);
  EXPECT_EQ(pwm_sim.GetPulseMicrosecond(), 0);
  for (std::size_t i = 0; i < c.motors.size(); ++i)
    EXPECT_EQ(AppliedControl(backend, i), "NeutralOut") << i;
}

// REQ-SAFE-49: Device-reset restoration must replay the latest tuned PID and
// MotionMagic settings rather than stale initial Configure() values.
TEST_F(PhoenixBackendRecovery, ResetRestorePreservesTunedGainsAndMotionMagic) {
  EnsureHal();
  hw::Config config;
  auto fx = MakeMotorConfig(10, "arm_fx", 55);
  fx.max_velocity_rps = 80.0;
  fx.slots[0].p = 1.0;
  fx.cruise_velocity_rps = 15.0;
  fx.acceleration_rps2 = 30.0;
  config.motors.push_back(fx);

  auto fxs = talos::rio::testing::MakeFxsMotorConfig(
      20, "wrist_fxs", 56, hw::MotorArrangement::kMinionJst);
  fxs.max_velocity_rps = 60.0;
  fxs.slots[1].p = 0.5;
  fxs.cruise_velocity_rps = 10.0;
  fxs.acceleration_rps2 = 20.0;
  config.motors.push_back(fxs);

  PhoenixBackend backend(/*is_simulation=*/true);
  ASSERT_TRUE(ConfigureReady(backend, config));

  hw::MotorTuningRequest fx_req{};
  fx_req.motor_id = 10;
  fx_req.slot = 0;
  fx_req.gains = {14.5, 0.2,  0.6,  -0.15,
                  0.11, 0.02, 0.45, hw::GravityType::kArmCosine};
  fx_req.cruise_velocity_rps = 42.0;
  fx_req.acceleration_rps2 = 84.0;
  fx_req.jerk_rps3 = 250.0;
  fx_req.motion_magic_expo_kv = 0.16;
  fx_req.motion_magic_expo_ka = 0.08;
  hw::MotorTuningAck fx_ack{};
  ASSERT_TRUE(backend.ApplyMotorTuning(fx_req, fx_ack));

  hw::MotorTuningRequest fxs_req{};
  fxs_req.motor_id = 20;
  fxs_req.slot = 1;
  fxs_req.gains = {7.25, 0.05, 0.15, 0.2,
                   0.09, 0.01, -0.3, hw::GravityType::kElevatorStatic};
  fxs_req.cruise_velocity_rps = 28.0;
  fxs_req.acceleration_rps2 = 56.0;
  fxs_req.jerk_rps3 = 180.0;
  fxs_req.motion_magic_expo_kv = 0.14;
  fxs_req.motion_magic_expo_ka = 0.07;
  hw::MotorTuningAck fxs_ack{};
  ASSERT_TRUE(backend.ApplyMotorTuning(fxs_req, fxs_ack));

  // Simulate device reset by overwriting controller configs back to defaults,
  // then run RestorePass and assert tuned settings are restored.
  ApplyTalonDefaults(Motor(backend, 0));
  ASSERT_TRUE(AwaitAnswer([&] {
                return FxsMotor(backend, 1)
                    .GetConfigurator()
                    .Apply(ph::configs::TalonFXSConfiguration{});
              }).IsOK());

  ASSERT_TRUE(RestorePass(backend, std::array<uint16_t, 2>{10, 20}));

  ph::configs::TalonFXConfiguration restored_fx{};
  ASSERT_TRUE(RefreshTalonConfig(Motor(backend, 0), restored_fx));
  EXPECT_NEAR(restored_fx.Slot0.kP, 14.5, 1e-3);
  EXPECT_NEAR(restored_fx.Slot0.kS, -0.15, 1e-3);
  EXPECT_EQ(restored_fx.Slot0.GravityType.value,
            ph::signals::GravityTypeValue::Arm_Cosine);
  EXPECT_NEAR(restored_fx.MotionMagic.MotionMagicCruiseVelocity.value(), 42.0,
              1e-2);
  EXPECT_NEAR(restored_fx.MotionMagic.MotionMagicAcceleration.value(), 84.0,
              1e-2);
  EXPECT_NEAR(restored_fx.MotionMagic.MotionMagicExpo_kV.value(), 0.16, 1e-3);
  EXPECT_NEAR(restored_fx.MotionMagic.MotionMagicExpo_kA.value(), 0.08, 1e-3);

  ph::configs::TalonFXSConfiguration restored_fxs{};
  ASSERT_TRUE(
      AwaitAnswer([&] {
        return FxsMotor(backend, 1).GetConfigurator().Refresh(restored_fxs);
      }).IsOK());
  EXPECT_NEAR(restored_fxs.Slot1.kP, 7.25, 1e-3);
  EXPECT_NEAR(restored_fxs.Slot1.kG, -0.3, 1e-3);
  EXPECT_NEAR(restored_fxs.MotionMagic.MotionMagicCruiseVelocity.value(), 28.0,
              1e-2);
  EXPECT_NEAR(restored_fxs.MotionMagic.MotionMagicAcceleration.value(), 56.0,
              1e-2);
}
