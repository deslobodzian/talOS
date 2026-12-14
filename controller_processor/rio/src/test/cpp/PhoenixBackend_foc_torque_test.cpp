// Regression tests for PhoenixBackend FOC configuration and Pro licensing,
// restore worker isolation, TorqueCurrentFOC and peak-voltage caps, and
// fail-closed neutralization of out-of-contract motor/PWM requests.
#include <frc/simulation/PWMSim.h>
#include <frc/simulation/RoboRioSim.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <ctre/phoenix6/controls/DutyCycleOut.hpp>
#include <ctre/phoenix6/controls/NeutralOut.hpp>
#include <ctre/phoenix6/controls/TorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VoltageOut.hpp>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "PhoenixBackend.h"
#include "PhoenixBackend_test_support.h"
#include "PhoenixTestSupport.h"

namespace hw = talos::hardware;
namespace ph = ctre::phoenix6;

namespace {

using talos::rio::testing::ApplyTalonDefaults;
using talos::rio::testing::AwaitReady;
using talos::rio::testing::CapturedConsole;
using talos::rio::testing::ConfigureReady;
using talos::rio::testing::ContainsId;
using talos::rio::testing::EnabledDs;
using talos::rio::testing::EnsureHal;
using talos::rio::testing::IsTransportTimeout;
using talos::rio::testing::kReadyTimeout;
using talos::rio::testing::MakeCommand;
using talos::rio::testing::MakeDigitalOutput;
using talos::rio::testing::MakeMotorConfig;
using talos::rio::testing::MakePwmOutput;
using talos::rio::testing::PumpReads;
using talos::rio::testing::ReadUntil;
using talos::rio::testing::RefreshTalonConfig;
using talos::rio::testing::RestorePass;
using talos::rio::testing::SimMotorVoltage;

class SimBattery {
 public:
  explicit SimBattery(double volts) { Set(volts); }
  ~SimBattery() { Set(12.0); }
  SimBattery(const SimBattery&) = delete;
  SimBattery& operator=(const SimBattery&) = delete;
  static void Set(double volts) {
    frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{volts});
  }
};

}  // namespace

class PhoenixBackendFoc : public ::testing::Test {
 protected:
  static std::string AppliedControl(PhoenixBackend& backend, std::size_t i) {
    const auto control = backend.motors_[i]->GetAppliedControl();
    return std::string{control->GetName()};
  }
  // Motor `i`'s last control request, every field as Phoenix reports it.
  static std::map<std::string, std::string> AppliedFields(
      PhoenixBackend& backend, std::size_t i) {
    return backend.motors_[i]->GetAppliedControl()->GetControlInfo();
  }
  // The EnableFOC field of motor `i`'s last control request.
  static std::string AppliedEnableFoc(PhoenixBackend& backend, std::size_t i) {
    const auto info = AppliedFields(backend, i);
    const auto field = info.find("EnableFOC");
    return field == info.end() ? "(no EnableFOC field)" : field->second;
  }
  static ctre::phoenix6::hardware::TalonFX& Motor(PhoenixBackend& backend,
                                                  std::size_t i) {
    return *backend.motors_[i];
  }
  static std::string EnableFoc(bool enabled) {
    return ctre::phoenix6::controls::VoltageOut{units::volt_t{0}}
        .WithEnableFOC(enabled)
        .GetControlInfo()
        .at("EnableFOC");
  }
  // Stands in for each motor's IsProLicensed read: true or false as read,
  // nullopt when the read gets no answer.
  static void SetProLicensed(
      PhoenixBackend& backend,
      std::function<std::optional<bool>(std::size_t)> licensed) {
    backend.pro_licensed_ = std::move(licensed);
  }
  static void PushRestoreOp(PhoenixBackend& backend, uint16_t id,
                            std::function<bool()> op) {
    backend.restore_operations_.push_back({id, std::move(op)});
  }
  // Inserts `op` into the restore pass at `index`, in Configure's order: one
  // configuration per device, then the licence reads, then the signal rates.
  static void InsertRestoreOp(PhoenixBackend& backend, std::size_t index,
                              uint16_t id, std::function<bool()> op) {
    auto& operations = backend.restore_operations_;
    operations.insert(operations.begin() + static_cast<std::ptrdiff_t>(index),
                      {id, std::move(op)});
  }
  // Only on the thread that refuses (the restore worker), or after it.
  static bool LicenceRefused(const PhoenixBackend& backend, std::size_t i) {
    return backend.licence_refused_[i];
  }
  // Configures until no device's answer was lost to a stalled simulator
  // (AwaitAnswer's rule), so the first configure error is the one under
  // test, not a transport timeout recorded before it. A licence read the
  // seam leaves unanswered is the one under test.
  static ::testing::AssertionResult ConfigureAnswered(
      PhoenixBackend& backend, const hw::Config& config) {
    const auto deadline = std::chrono::steady_clock::now() + kReadyTimeout;
    for (;;) {
      if (!backend.Configure(config))
        return ::testing::AssertionFailure() << "Configure refused";
      const auto error = backend.last_config_error();
      if (!error || !IsTransportTimeout(error->vendor_status) ||
          error->operation == "check_pro_license")
        return ::testing::AssertionSuccess();
      if (std::chrono::steady_clock::now() >= deadline)
        return ::testing::AssertionFailure() << hw::FormatConfigError(*error);
    }
  }
  static ::testing::AssertionResult RestoreUnavailable(
      PhoenixBackend& backend) {
    const auto deadline = std::chrono::steady_clock::now() + kReadyTimeout;
    while (!backend.UnavailableDevices().empty()) {
      if (auto r = RestorePass(backend, backend.UnavailableDevices()); !r) {
        return r;
      }
      if (std::chrono::steady_clock::now() >= deadline)
        return ::testing::AssertionFailure() << "devices still unavailable";
    }
    return ::testing::AssertionSuccess();
  }
  // Applies `commands` until no send fails: a stalled simulator can fail
  // one (TxFailed), and the backend then sends that motor NeutralOut.
  static ::testing::AssertionResult ApplySent(
      PhoenixBackend& backend, std::span<const hw::MotorRequest> commands) {
    const auto deadline = std::chrono::steady_clock::now() + kReadyTimeout;
    for (;;) {
      if (!backend.Apply(commands))
        return ::testing::AssertionFailure() << "Apply refused";
      if (backend.ApplyFailedDevices().empty())
        return ::testing::AssertionSuccess();
      if (std::chrono::steady_clock::now() >= deadline)
        return ::testing::AssertionFailure() << "a send kept failing";
    }
  }
};

class PhoenixBackendFocModes : public PhoenixBackendFoc,
                               public ::testing::WithParamInterface<bool> {};

// REQ-CONTRACT-39
TEST_P(PhoenixBackendFocModes, EveryVoltageFamilyRequestCarriesTheMotorsFoc) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  auto motor = MakeMotorConfig(1, "motor", 1);
  motor.foc = GetParam();
  config.motors.push_back(motor);
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));
  ASSERT_NE(EnableFoc(true), EnableFoc(false));
  const std::array<std::pair<hw::Mode, std::string_view>, 5> modes{{
      {hw::Mode::kDutyCycle, "DutyCycleOut"},
      {hw::Mode::kVoltage, "VoltageOut"},
      {hw::Mode::kVelocity, "VelocityVoltage"},
      {hw::Mode::kPosition, "PositionVoltage"},
      {hw::Mode::kMotionMagic, "MotionMagicVoltage"},
  }};
  for (const auto& [mode, control] : modes) {
    const std::array commands{MakeCommand(1, mode, 0.0)};
    ASSERT_TRUE(ApplySent(backend, commands)) << control;
    EXPECT_EQ(AppliedControl(backend, 0), control);
    EXPECT_EQ(AppliedEnableFoc(backend, 0), EnableFoc(GetParam())) << control;
  }
}

INSTANTIATE_TEST_SUITE_P(Foc, PhoenixBackendFocModes, ::testing::Bool());

// REQ-CONTRACT-39
// REQ-SAFE-43
TEST_F(PhoenixBackendFoc,
       AnUnlicensedMotorAndItsFollowerFailUntilReconfigured) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  auto lift = MakeMotorConfig(10, "lift", 1);
  lift.foc = true;
  auto follower = MakeMotorConfig(20, "follower", 2);
  follower.master_id = 10;
  auto roller = MakeMotorConfig(30, "roller", 3);
  roller.foc = true;
  auto intake = MakeMotorConfig(40, "intake", 4);
  intake.foc = true;
  intake.max_torque_current_a = 5.0;
  auto roller_follower = MakeMotorConfig(50, "roller_follower", 5);
  roller_follower.master_id = 30;
  config.motors = {lift, follower, roller, intake, roller_follower};
  CapturedConsole console;
  PhoenixBackend backend(true, console.log());
  ASSERT_TRUE(ConfigureReady(backend, config));

  std::vector<std::size_t> checked;
  SetProLicensed(backend, [&checked](std::size_t i) {
    checked.push_back(i);
    return i != 0 && i != 3 && i != 4;
  });
  ASSERT_TRUE(ConfigureAnswered(backend, config));
  ASSERT_GE(checked.size(), 4u);
  EXPECT_EQ(std::vector<std::size_t>(checked.end() - 4, checked.end()),
            (std::vector<std::size_t>{0, 2, 3, 4}));
  const auto error = backend.last_config_error();
  ASSERT_TRUE(error);
  EXPECT_EQ(error->operation, "check_pro_license");
  EXPECT_EQ(error->device_name, "lift");
  EXPECT_EQ(error->can_id, 1);
  for (const auto* motor :
       {"'lift'", "'follower'", "'intake'", "'roller_follower'"}) {
    EXPECT_FALSE(
        console.Lines({"[phoenix]", "check_pro_license", motor}).empty())
        << motor;
  }
  EXPECT_TRUE(console.Lines({"check_pro_license", "'roller'"}).empty());
  ASSERT_TRUE(RestoreUnavailable(backend));

  const std::array commands{MakeCommand(10, hw::Mode::kVoltage, 6.0),
                            MakeCommand(20, hw::Mode::kVoltage, 0.0),
                            MakeCommand(30, hw::Mode::kVoltage, 6.0),
                            MakeCommand(40, hw::Mode::kTorqueCurrent, 2.0),
                            MakeCommand(50, hw::Mode::kVoltage, 0.0)};
  hw::State state;
  PumpReads(backend, state, commands, 30);
  for (const std::size_t i : {0U, 1U, 3U, 4U}) {
    EXPECT_FALSE(state.motors[i].valid) << i;
    EXPECT_EQ(state.motors[i].position_rot, 0.0) << i;
    EXPECT_EQ(state.motors[i].voltage, 0.0) << i;
  }
  EXPECT_TRUE(state.motors[2].valid);
  ASSERT_TRUE(ApplySent(backend, commands));
  EXPECT_EQ(AppliedControl(backend, 0), "NeutralOut");
  EXPECT_EQ(AppliedControl(backend, 1), "NeutralOut");
  EXPECT_EQ(AppliedControl(backend, 2), "VoltageOut");
  EXPECT_EQ(AppliedControl(backend, 3), "NeutralOut");
  EXPECT_EQ(AppliedControl(backend, 4), "NeutralOut");
  EXPECT_TRUE(backend.UnavailableDevices().empty());
  EXPECT_NEAR(SimMotorVoltage(1), 0.0, 0.5);
  EXPECT_GT(SimMotorVoltage(3), 3.0);

  SetProLicensed(backend, nullptr);
  ASSERT_TRUE(ConfigureReady(backend, config));
  PumpReads(backend, state, commands, 30);
  ASSERT_TRUE(ApplySent(backend, commands));
  EXPECT_EQ(AppliedControl(backend, 0), "VoltageOut");
  EXPECT_EQ(AppliedEnableFoc(backend, 0), EnableFoc(true));
  EXPECT_GT(state.motors[0].voltage, 3.0);
  EXPECT_GT(state.motors[1].voltage, 3.0);
}

// REQ-CONTRACT-39
TEST_F(PhoenixBackendFoc, ALicenceNotReadIsReadAgainByTheRestoreLoop) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  auto lift = MakeMotorConfig(10, "lift", 1);
  lift.foc = true;
  auto follower = MakeMotorConfig(20, "follower", 2);
  follower.master_id = 10;
  config.motors = {lift, follower};
  CapturedConsole console;
  PhoenixBackend backend(true, console.log());
  ASSERT_TRUE(ConfigureReady(backend, config));

  std::optional<bool> lift_licence;
  int reads = 0;
  SetProLicensed(backend, [&lift_licence, &reads](std::size_t i) {
    ++reads;
    return i == 0 ? lift_licence : std::optional<bool>{true};
  });
  ASSERT_TRUE(ConfigureAnswered(backend, config));
  const auto error = backend.last_config_error();
  ASSERT_TRUE(error);
  EXPECT_EQ(error->operation, "check_pro_license");
  EXPECT_EQ(error->device_name, "lift");
  EXPECT_TRUE(ContainsId(backend.UnavailableDevices(), 10));
  const std::array commands{MakeCommand(10, hw::Mode::kVoltage, 6.0),
                            MakeCommand(20, hw::Mode::kVoltage, 0.0)};
  hw::State state;
  ASSERT_TRUE(RestorePass(backend, backend.UnavailableDevices()));
  EXPECT_TRUE(ContainsId(backend.UnavailableDevices(), 10));
  backend.Read(state);
  EXPECT_FALSE(state.motors[0].valid);
  ASSERT_TRUE(ApplySent(backend, commands));
  EXPECT_EQ(AppliedControl(backend, 0), "NeutralOut");
  EXPECT_TRUE(console.Lines({"foc needs a Phoenix Pro licence"}).empty());

  lift_licence = true;
  ASSERT_TRUE(AwaitReady(backend, config));
  PumpReads(backend, state, commands, 30);
  EXPECT_TRUE(state.motors[0].valid);
  EXPECT_GT(state.motors[0].voltage, 3.0);
  EXPECT_GT(state.motors[1].voltage, 3.0);

  const int reads_before_reset = reads;
  ASSERT_TRUE(RestorePass(backend, std::array<uint16_t, 1>{10}));
  EXPECT_EQ(reads, reads_before_reset);
  EXPECT_TRUE(backend.UnavailableDevices().empty());
  PumpReads(backend, state, commands, 30);
  EXPECT_GT(state.motors[0].voltage, 3.0);
  EXPECT_GT(state.motors[1].voltage, 3.0);

  lift_licence.reset();
  ASSERT_TRUE(ConfigureAnswered(backend, config));
  ASSERT_TRUE(console.Lines({"foc needs a Phoenix Pro licence"}).empty());
  lift_licence = false;
  ASSERT_TRUE(RestoreUnavailable(backend));
  EXPECT_EQ(console
                .Lines({"[phoenix]", "check_pro_license", "'lift'",
                        "foc needs a Phoenix Pro licence"})
                .size(),
            1u);
  EXPECT_FALSE(
      console.Lines({"[phoenix]", "check_pro_license", "'follower'"}).empty());
  PumpReads(backend, state, commands, 30);
  EXPECT_FALSE(state.motors[0].valid);
  EXPECT_FALSE(state.motors[1].valid);
  ASSERT_TRUE(ApplySent(backend, commands));
  EXPECT_EQ(AppliedControl(backend, 0), "NeutralOut");
  EXPECT_EQ(AppliedControl(backend, 1), "NeutralOut");
  EXPECT_TRUE(backend.UnavailableDevices().empty());
}

// REQ-SAFE-24
TEST_F(PhoenixBackendFoc, AFailedRestoreLeavesOnlyItsDeviceUnavailable) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  auto lift = MakeMotorConfig(10, "lift", 1);
  lift.foc = true;
  config.motors = {lift, MakeMotorConfig(30, "roller", 3)};
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));
  SetProLicensed(backend, [](std::size_t i) -> std::optional<bool> {
    return i == 0 ? std::nullopt : std::optional<bool>{true};
  });
  ASSERT_TRUE(ConfigureAnswered(backend, config));
  ASSERT_TRUE(ContainsId(backend.UnavailableDevices(), 10));

  const std::array<uint16_t, 2> ids{10, 30};
  const auto deadline = std::chrono::steady_clock::now() + kReadyTimeout;
  do {
    ASSERT_TRUE(RestorePass(backend, ids));
    ASSERT_TRUE(ContainsId(backend.UnavailableDevices(), 10));
    ASSERT_LT(std::chrono::steady_clock::now(), deadline)
        << "roller still unavailable";
  } while (ContainsId(backend.UnavailableDevices(), 30));

  const std::array commands{MakeCommand(10, hw::Mode::kVoltage, 6.0),
                            MakeCommand(30, hw::Mode::kVoltage, 6.0)};
  hw::State state;
  PumpReads(backend, state, commands, 30);
  EXPECT_FALSE(state.motors[0].valid);
  EXPECT_TRUE(state.motors[1].valid);
  ASSERT_TRUE(ApplySent(backend, commands));
  EXPECT_EQ(AppliedControl(backend, 0), "NeutralOut");
  EXPECT_EQ(AppliedControl(backend, 1), "VoltageOut");
}

// REQ-SAFE-24
TEST_F(PhoenixBackendFoc, ARestoreRunsOnItsWorkerBesideTheLoopsTicks) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  auto lift = MakeMotorConfig(10, "lift", 1);
  lift.foc = true;
  auto follower = MakeMotorConfig(20, "follower", 2);
  follower.master_id = 10;
  auto arm = MakeMotorConfig(30, "arm", 3);
  arm.slots[0].p = 3;
  config.motors = {lift, follower, arm, MakeMotorConfig(40, "roller", 4)};
  std::atomic<bool> held{false};
  bool refused_when_held = false;
  std::promise<void> release;
  const std::shared_future<void> released = release.get_future().share();
  CapturedConsole console;
  PhoenixBackend backend(true, console.log());
  ASSERT_TRUE(ConfigureReady(backend, config));
  std::optional<bool> lift_licence;
  SetProLicensed(backend, [&lift_licence](std::size_t i) {
    return i == 0 ? lift_licence : std::optional<bool>{true};
  });
  ASSERT_TRUE(ConfigureAnswered(backend, config));
  ASSERT_TRUE(ContainsId(backend.UnavailableDevices(), 10));
  ASSERT_TRUE(ApplyTalonDefaults(Motor(backend, 2)));

  InsertRestoreOp(backend, config.motors.size() + 2, 10,
                  [&backend, &held, &refused_when_held, released] {
                    refused_when_held = LicenceRefused(backend, 0);
                    held.store(true, std::memory_order_relaxed);
                    (void)released.wait_for(kReadyTimeout);
                    return true;
                  });
  struct Release {
    std::promise<void>& promise;
    bool done{false};
    void operator()() {
      if (!done) promise.set_value();
      done = true;
    }
    ~Release() { (*this)(); }
  } release_worker{release};
  lift_licence = false;
  std::vector<uint16_t> ids = backend.UnavailableDevices();
  if (!ContainsId(ids, 30)) ids.push_back(30);
  const std::array commands{MakeCommand(10, hw::Mode::kVoltage, 6.0),
                            MakeCommand(20, hw::Mode::kVoltage, 0.0),
                            MakeCommand(30, hw::Mode::kVoltage, 6.0),
                            MakeCommand(40, hw::Mode::kVoltage, 6.0)};
  constexpr int kHeldTicks = 20;
  int held_ticks = 0;
  int ticks = 0;
  int refused_applies = 0;
  std::vector<int> chain_valid_ticks;
  std::vector<uint16_t> reset_ids;
  auto status = hw::Backend::RestoreStatus::kPending;
  hw::State state;
  backend.BeginRestoreAfterReset(ids);
  const bool ended = ReadUntil(backend, state, [&] {
    ++ticks;
    status = backend.PollRestore();
    backend.PollDeviceResets(reset_ids);
    backend.Neutral();
    if (!backend.Apply(commands) || !backend.ApplyOutputs({}, {}))
      ++refused_applies;
    if (status != hw::Backend::RestoreStatus::kPending) return true;
    if (state.motors[0].valid || state.motors[1].valid || state.motors[2].valid)
      chain_valid_ticks.push_back(ticks);
    if (held_ticks < kHeldTicks && held.load(std::memory_order_relaxed)) {
      ++held_ticks;
      if (held_ticks == kHeldTicks) release_worker();
    }
    return false;
  });
  ASSERT_TRUE(ended) << "restore still pending after " << ticks << " ticks";
  EXPECT_TRUE(refused_when_held);
  EXPECT_EQ(held_ticks, kHeldTicks);
  EXPECT_EQ(refused_applies, 0);
  EXPECT_TRUE(chain_valid_ticks.empty());
  ASSERT_EQ(status, hw::Backend::RestoreStatus::kDone);
  const auto unavailable = backend.UnavailableDevices();
  EXPECT_FALSE(ContainsId(unavailable, 10));
  EXPECT_FALSE(ContainsId(unavailable, 20));

  ASSERT_TRUE(RestoreUnavailable(backend));
  ph::configs::TalonFXConfiguration applied;
  ASSERT_TRUE(RefreshTalonConfig(Motor(backend, 2), applied));
  EXPECT_DOUBLE_EQ(applied.Slot0.kP, 3);
  PumpReads(backend, state, commands, 30);
  EXPECT_FALSE(state.motors[0].valid);
  EXPECT_FALSE(state.motors[1].valid);
  EXPECT_TRUE(state.motors[2].valid);
  EXPECT_GT(state.motors[2].voltage, 3.0);
  EXPECT_GT(state.motors[3].voltage, 3.0);
  ASSERT_TRUE(ApplySent(backend, commands));
  EXPECT_EQ(AppliedControl(backend, 0), "NeutralOut");
  EXPECT_EQ(AppliedControl(backend, 1), "NeutralOut");
  EXPECT_EQ(AppliedControl(backend, 2), "VoltageOut");
}

// REQ-CONTRACT-39
TEST_F(PhoenixBackendFoc,
       FollowerBeforeUnlicensedMasterIsNotReadAndNeverChurnsUnavailable) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  auto follower = MakeMotorConfig(20, "follower", 2);
  follower.master_id = 10;
  auto lift = MakeMotorConfig(10, "lift", 1);
  lift.foc = true;
  config.motors = {follower, lift};
  CapturedConsole console;
  PhoenixBackend backend(true, console.log());
  ASSERT_TRUE(ConfigureReady(backend, config));

  std::vector<std::size_t> checked;
  SetProLicensed(backend, [&checked](std::size_t i) -> std::optional<bool> {
    checked.push_back(i);
    return i == 1 ? std::optional<bool>{false} : std::nullopt;
  });
  ASSERT_TRUE(ConfigureAnswered(backend, config));
  EXPECT_EQ(std::count(checked.begin(), checked.end(), std::size_t{0}), 0);
  EXPECT_GE(std::count(checked.begin(), checked.end(), std::size_t{1}), 1);
  EXPECT_TRUE(backend.UnavailableDevices().empty());
  EXPECT_FALSE(
      console.Lines({"[phoenix]", "check_pro_license", "'lift'"}).empty());
  EXPECT_FALSE(
      console.Lines({"[phoenix]", "check_pro_license", "'follower'"}).empty());
  const std::array commands{MakeCommand(20, hw::Mode::kVoltage, 0.0),
                            MakeCommand(10, hw::Mode::kVoltage, 6.0)};
  hw::State state;
  const auto expect_both_refused = [&] {
    PumpReads(backend, state, commands, 15);
    EXPECT_FALSE(state.motors[0].valid);
    EXPECT_FALSE(state.motors[1].valid);
    ASSERT_TRUE(ApplySent(backend, commands));
    EXPECT_EQ(AppliedControl(backend, 0), "NeutralOut");
    EXPECT_EQ(AppliedControl(backend, 1), "NeutralOut");
  };
  expect_both_refused();

  std::optional<bool> master_licence;
  std::optional<bool> follower_licence;
  checked.clear();
  SetProLicensed(backend, [&](std::size_t i) -> std::optional<bool> {
    checked.push_back(i);
    return i == 1 ? master_licence : follower_licence;
  });
  ASSERT_TRUE(ConfigureAnswered(backend, config));
  ASSERT_FALSE(backend.UnavailableDevices().empty());

  checked.clear();
  master_licence = false;
  follower_licence = std::nullopt;
  PushRestoreOp(backend, 20, []() { return false; });
  ASSERT_TRUE(RestorePass(backend, backend.UnavailableDevices()));
  EXPECT_EQ(std::count(checked.begin(), checked.end(), std::size_t{0}), 0);
  EXPECT_TRUE(backend.UnavailableDevices().empty());
  expect_both_refused();
}

// REQ-SAFE-03, REQ-SAFE-04
TEST_F(PhoenixBackendFoc, ApplyNeutralizesNonFiniteInvalidSlotAndBadPwm) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  config.motors.push_back(MakeMotorConfig(10, "m1", 1));
  config.digital_outputs.push_back(MakeDigitalOutput(20, "solenoid", 5));
  config.pwm_outputs.push_back(MakePwmOutput(30, "servo", 0));

  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  const std::array valid_cmd{MakeCommand(10, hw::Mode::kVoltage, 4.0)};
  ASSERT_TRUE(ApplySent(backend, valid_cmd));
  ASSERT_EQ(AppliedControl(backend, 0), "VoltageOut");

  const std::array<hw::MotorRequest, 6> bad_motor_requests{
      hw::MotorRequest{10, hw::Mode::kDutyCycle, 0, nan, 0.0},
      hw::MotorRequest{10, hw::Mode::kVoltage, 0, inf, 0.0},
      hw::MotorRequest{10, hw::Mode::kVelocity, 0, 5.0, nan},
      hw::MotorRequest{10, hw::Mode::kPosition, /*slot=*/3, 1.0, 0.0},
      hw::MotorRequest{10, hw::Mode::kMotionMagic, 0, -inf, 0.0},
      hw::MotorRequest{10, hw::Mode::kMotionMagic, /*slot=*/4, 1.0, 0.0},
  };
  for (std::size_t k = 0; k < bad_motor_requests.size(); ++k) {
    ASSERT_TRUE(ApplySent(backend, valid_cmd)) << "setup " << k;
    ASSERT_EQ(AppliedControl(backend, 0), "VoltageOut") << "setup " << k;
    ASSERT_TRUE(ApplySent(backend, std::array{bad_motor_requests[k]}))
        << "case " << k;
    EXPECT_EQ(AppliedControl(backend, 0), "NeutralOut") << "case " << k;
  }

  const std::array dio_on{hw::DigitalOutputRequest{20, true}};
  const std::array dio_off{hw::DigitalOutputRequest{20, false}};
  const std::array pwm_on{hw::PwmRequest{30, hw::PwmMode::kPulse, 0.25}};
  const std::array pwm_off{hw::PwmRequest{30, hw::PwmMode::kOff, 0.0}};
  const frc::sim::PWMSim pwm_sim{0};
  for (const double bad_output : {nan, inf, -inf, 1.5, -1.5}) {
    ASSERT_TRUE(backend.ApplyOutputs(dio_on, pwm_on));
    ASSERT_GT(pwm_sim.GetPulseMicrosecond(), 0);
    ASSERT_TRUE(backend.ApplyOutputs(
        dio_on,
        std::array{hw::PwmRequest{30, hw::PwmMode::kPulse, bad_output}}));
    EXPECT_EQ(pwm_sim.GetPulseMicrosecond(), 0);
  }

  ASSERT_TRUE(backend.ApplyOutputs(dio_on, pwm_on));
  ASSERT_GT(pwm_sim.GetPulseMicrosecond(), 0);
  const std::array two_dos{dio_off[0], dio_off[0]};
  const std::array two_pwms{pwm_off[0], pwm_off[0]};
  EXPECT_FALSE(backend.ApplyOutputs({}, {}));
  EXPECT_FALSE(backend.ApplyOutputs({}, pwm_off));
  EXPECT_FALSE(backend.ApplyOutputs(dio_off, {}));
  EXPECT_FALSE(backend.ApplyOutputs(two_dos, pwm_off));
  EXPECT_FALSE(backend.ApplyOutputs(dio_off, two_pwms));
  hw::State state;
  ASSERT_TRUE(backend.Read(state));
  EXPECT_TRUE(state.digital_outputs[0].value);
  EXPECT_GT(pwm_sim.GetPulseMicrosecond(), 0);
}

// REQ-SAFE-03, REQ-SAFE-04
TEST_F(PhoenixBackendFoc,
       FollowerNeutralizesWhenMasterRequestIsDisallowedAtBackend) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  auto follower = MakeMotorConfig(20, "follower", 2);
  follower.master_id = 10;
  config.motors = {follower, MakeMotorConfig(10, "master", 1)};

  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));

  const std::array good_cmds{MakeCommand(20, hw::Mode::kVoltage, 0.0),
                             MakeCommand(10, hw::Mode::kVoltage, 4.0)};
  hw::State state;
  PumpReads(backend, state, good_cmds, 15);
  ASSERT_TRUE(ApplySent(backend, good_cmds));
  ASSERT_EQ(AppliedControl(backend, 0), "Follower");
  ASSERT_EQ(AppliedControl(backend, 1), "VoltageOut");

  const std::array nan_master{
      MakeCommand(20, hw::Mode::kVoltage, 0.0),
      MakeCommand(10, hw::Mode::kVoltage,
                  std::numeric_limits<double>::quiet_NaN())};
  ASSERT_TRUE(ApplySent(backend, nan_master));
  EXPECT_EQ(AppliedControl(backend, 1), "NeutralOut");
  EXPECT_EQ(AppliedControl(backend, 0), "NeutralOut");

  ASSERT_TRUE(ApplySent(backend, good_cmds));
  ASSERT_EQ(AppliedControl(backend, 0), "Follower");
  const std::array bad_torque_master{
      MakeCommand(20, hw::Mode::kTorqueCurrent, 0.0),
      MakeCommand(10, hw::Mode::kTorqueCurrent, 10.0)};
  ASSERT_TRUE(ApplySent(backend, bad_torque_master));
  EXPECT_EQ(AppliedControl(backend, 1), "NeutralOut");
  EXPECT_EQ(AppliedControl(backend, 0), "NeutralOut");
}

class PhoenixBackendTorque : public PhoenixBackendFoc {
 protected:
  static hw::MotorConfig TorqueMotor(uint16_t id, std::string_view name,
                                     int can_id) {
    auto m = MakeMotorConfig(id, name, can_id);
    m.foc = true;
    m.max_torque_current_a = 5.0;
    m.max_voltage = 4.0;
    return m;
  }
  static std::map<std::string, std::string> TorqueCurrentFoc(double amperes,
                                                             double duty) {
    return ph::controls::TorqueCurrentFOC{units::ampere_t{amperes}}
        .WithMaxAbsDutyCycle(duty)
        .WithUpdateFreqHz(units::hertz_t{0})
        .GetControlInfo();
  }
};

// REQ-SAFE-43
TEST_F(PhoenixBackendTorque, ARequestIsTorqueCurrentFocCappedAtMaxVoltage) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  config.motors.push_back(TorqueMotor(1, "gripper", 1));
  PhoenixBackend backend(true);
  SimBattery battery{0.0};
  ASSERT_TRUE(ConfigureReady(backend, config));
  ph::configs::TalonFXConfiguration applied;
  ASSERT_TRUE(RefreshTalonConfig(Motor(backend, 0), applied));
  EXPECT_DOUBLE_EQ(applied.TorqueCurrent.PeakForwardTorqueCurrent.value(), 5.0);
  EXPECT_DOUBLE_EQ(applied.TorqueCurrent.PeakReverseTorqueCurrent.value(),
                   -5.0);

  const std::array torque{MakeCommand(1, hw::Mode::kTorqueCurrent, -2.5)};
  ASSERT_TRUE(ApplySent(backend, torque));
  EXPECT_EQ(AppliedFields(backend, 0), TorqueCurrentFoc(-2.5, 0.0));
  hw::State state;
  for (const double invalid_v :
       {1.0, std::numeric_limits<double>::quiet_NaN()}) {
    battery.Set(invalid_v);
    backend.Read(state);
    ASSERT_TRUE(ApplySent(backend, torque));
    EXPECT_EQ(AppliedFields(backend, 0), TorqueCurrentFoc(-2.5, 0.0));
  }
  for (const double battery_v : {12.5, 8.0}) {
    battery.Set(battery_v);
    backend.Read(state);
    ASSERT_TRUE(ApplySent(backend, torque));
    EXPECT_EQ(AppliedFields(backend, 0),
              TorqueCurrentFoc(-2.5, 4.0 / battery_v));
  }
  for (const double lost_v :
       {0.0, 1.0, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()}) {
    battery.Set(lost_v);
    backend.Read(state);
    ASSERT_TRUE(ApplySent(backend, torque));
    EXPECT_EQ(AppliedFields(backend, 0), TorqueCurrentFoc(-2.5, 4.0 / 8.0));
  }

  battery.Set(2.0);
  backend.Read(state);
  ASSERT_TRUE(ApplySent(backend, torque));
  EXPECT_EQ(AppliedFields(backend, 0), TorqueCurrentFoc(-2.5, 1.0));

  const std::array neutral{MakeCommand(1, hw::Mode::kNeutral, 0.0)};
  ASSERT_TRUE(ApplySent(backend, neutral));
  EXPECT_EQ(AppliedControl(backend, 0), "NeutralOut");

  ASSERT_TRUE(ApplyTalonDefaults(Motor(backend, 0)));
  ASSERT_TRUE(RefreshTalonConfig(Motor(backend, 0), applied));
  ASSERT_NE(applied.TorqueCurrent.PeakForwardTorqueCurrent.value(), 5.0);
  ASSERT_NE(applied.TorqueCurrent.PeakReverseTorqueCurrent.value(), -5.0);
  ASSERT_TRUE(RestorePass(backend, std::array<uint16_t, 1>{1}));
  ASSERT_TRUE(RefreshTalonConfig(Motor(backend, 0), applied));
  EXPECT_DOUBLE_EQ(applied.TorqueCurrent.PeakForwardTorqueCurrent.value(), 5.0);
  EXPECT_DOUBLE_EQ(applied.TorqueCurrent.PeakReverseTorqueCurrent.value(),
                   -5.0);
}

// REQ-SAFE-43
TEST_F(PhoenixBackendTorque, AnOutOfContractRequestIsNeutralOut) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  auto no_limit = TorqueMotor(2, "roller", 2);
  no_limit.max_torque_current_a = 0;
  config.motors = {TorqueMotor(1, "gripper", 1), no_limit};
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));

  auto with_feedforward = MakeCommand(1, hw::Mode::kTorqueCurrent, 2.0);
  with_feedforward.feedforward_v = 1.0;
  const std::array<std::pair<hw::MotorRequest, std::string_view>, 4> bad{{
      {MakeCommand(1, hw::Mode::kTorqueCurrent, 5.5), "over the limit"},
      {MakeCommand(1, hw::Mode::kTorqueCurrent, -5.5), "under the limit"},
      {MakeCommand(1, hw::Mode::kTorqueCurrent, std::nan("")), "not finite"},
      {with_feedforward, "with a feedforward"},
  }};
  for (const auto& [request, why] : bad) {
    const std::array good{MakeCommand(1, hw::Mode::kTorqueCurrent, 5.0),
                          MakeCommand(2, hw::Mode::kTorqueCurrent, 1.0)};
    ASSERT_TRUE(ApplySent(backend, good)) << why;
    ASSERT_EQ(AppliedControl(backend, 0), "TorqueCurrentFOC") << why;
    EXPECT_EQ(AppliedControl(backend, 1), "NeutralOut") << "without a limit";
    const std::array commands{request, good[1]};
    ASSERT_TRUE(ApplySent(backend, commands)) << why;
    EXPECT_EQ(AppliedControl(backend, 0), "NeutralOut") << why;
  }
}

// REQ-SAFE-43
TEST_F(PhoenixBackendTorque, EveryApplyNeutralOutIsOneShot) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  auto follower = MakeMotorConfig(20, "follower", 2);
  follower.master_id = 10;
  config.motors = {MakeMotorConfig(10, "master", 1), follower,
                   TorqueMotor(30, "gripper", 3)};
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));

  const auto expect_one_shot_neutral = [&](std::size_t i,
                                           std::string_view why) {
    const auto applied = Motor(backend, i).GetAppliedControl();
    ASSERT_NE(applied, nullptr) << why;
    const auto neutral =
        std::dynamic_pointer_cast<const ph::controls::NeutralOut>(applied);
    ASSERT_NE(neutral, nullptr) << why << ": got " << applied->GetName();
    EXPECT_DOUBLE_EQ(neutral->UpdateFreqHz.value(), 0.0) << why;
  };

  const std::array drive{MakeCommand(10, hw::Mode::kVoltage, 4.0),
                         MakeCommand(20, hw::Mode::kVoltage, 0.0),
                         MakeCommand(30, hw::Mode::kTorqueCurrent, 2.0)};
  ASSERT_TRUE(ApplySent(backend, drive));

  const std::array neutral_all{MakeCommand(10, hw::Mode::kNeutral, 0.0),
                               MakeCommand(20, hw::Mode::kVoltage, 4.0),
                               MakeCommand(30, hw::Mode::kTorqueCurrent, 10.0)};
  ASSERT_TRUE(ApplySent(backend, neutral_all));
  expect_one_shot_neutral(0, "direct kNeutral");
  expect_one_shot_neutral(1, "follower neutral");
  expect_one_shot_neutral(2, "out-of-contract torque current");

  ASSERT_TRUE(ApplySent(backend, drive));
  ASSERT_EQ(AppliedControl(backend, 2), "TorqueCurrentFOC");
  backend.Neutral();
  for (std::size_t i = 0; i < config.motors.size(); ++i)
    expect_one_shot_neutral(i, "Neutral() on " + config.motors[i].name);
}

class PhoenixBackendPeakVoltage : public PhoenixBackendTorque {};

// REQ-SAFE-44
TEST_F(PhoenixBackendPeakVoltage, IsMaxVoltageAfterConfigureAndRestore) {
  EnsureHal();
  hw::Config config;
  auto master = MakeMotorConfig(1, "roller", 1);
  master.max_voltage = 2.0;
  auto follower = MakeMotorConfig(2, "roller_follower", 2);
  follower.master_id = master.id;
  follower.max_voltage = 3.5;
  auto independent = MakeMotorConfig(3, "intake", 3);
  independent.max_voltage = 5.0;
  config.motors = {master, follower, independent};
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));

  const auto expect_peak_voltage = [&](std::size_t i, double volts,
                                       std::string_view when) {
    ph::configs::TalonFXConfiguration applied;
    ASSERT_TRUE(RefreshTalonConfig(Motor(backend, i), applied))
        << config.motors[i].name << " " << when;
    EXPECT_DOUBLE_EQ(applied.Voltage.PeakForwardVoltage.value(), volts)
        << config.motors[i].name << " " << when;
    EXPECT_DOUBLE_EQ(applied.Voltage.PeakReverseVoltage.value(), -volts)
        << config.motors[i].name << " " << when;
  };

  expect_peak_voltage(0, 2.0, "after configure");
  expect_peak_voltage(1, 3.5, "after configure");
  expect_peak_voltage(2, 5.0, "after configure");

  for (std::size_t i = 0; i < config.motors.size(); ++i) {
    ASSERT_TRUE(ApplyTalonDefaults(Motor(backend, i))) << config.motors[i].name;
    ph::configs::TalonFXConfiguration applied;
    ASSERT_TRUE(RefreshTalonConfig(Motor(backend, i), applied));
    ASSERT_NE(applied.Voltage.PeakForwardVoltage.value(),
              config.motors[i].max_voltage);
    ASSERT_NE(applied.Voltage.PeakReverseVoltage.value(),
              -config.motors[i].max_voltage);
  }

  ASSERT_TRUE(RestorePass(backend, std::array<uint16_t, 1>{follower.id}));
  expect_peak_voltage(1, 3.5, "after follower restore");
  ASSERT_TRUE(
      RestorePass(backend, std::array<uint16_t, 2>{master.id, independent.id}));
  expect_peak_voltage(0, 2.0, "after master restore");
  expect_peak_voltage(2, 5.0, "after independent restore");
}

// REQ-SAFE-04
// REQ-SAFE-44
TEST_F(PhoenixBackendPeakVoltage, DutyCycleOutIsClampedToMaxVoltage) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  auto motor = MakeMotorConfig(1, "roller", 1);
  motor.max_voltage = 4.0;
  config.motors.push_back(motor);
  PhoenixBackend backend(true);
  SimBattery battery{0.0};
  ASSERT_TRUE(ConfigureReady(backend, config));

  const auto expect_duty = [&](double demand, double expected_output,
                               std::string_view why) {
    const std::array cmd{MakeCommand(1, hw::Mode::kDutyCycle, demand)};
    ASSERT_TRUE(ApplySent(backend, cmd)) << why;
    const auto applied = Motor(backend, 0).GetAppliedControl();
    ASSERT_NE(applied, nullptr) << why;
    const auto duty =
        std::dynamic_pointer_cast<const ph::controls::DutyCycleOut>(applied);
    ASSERT_NE(duty, nullptr) << why << ": got " << applied->GetName();
    EXPECT_NEAR(duty->Output, expected_output, 1e-9) << why;
    EXPECT_DOUBLE_EQ(duty->UpdateFreqHz.value(), 0.0) << why;
  };

  expect_duty(1.0, 0.0, "before first battery reading");
  hw::State state;
  for (const double invalid_v :
       {1.0, std::numeric_limits<double>::quiet_NaN()}) {
    battery.Set(invalid_v);
    backend.Read(state);
    expect_duty(1.0, 0.0, "invalid battery before first valid reading");
  }

  battery.Set(12.0);
  backend.Read(state);
  expect_duty(1.0, 4.0 / 12.0, "positive full duty at 12 V");
  expect_duty(-1.0, -4.0 / 12.0, "negative full duty at 12 V");
  expect_duty(0.2, 0.2, "in-range positive duty untouched");
  expect_duty(-0.2, -0.2, "in-range negative duty untouched");

  const std::array full_duty{MakeCommand(1, hw::Mode::kDutyCycle, 1.0)};
  PumpReads(backend, state, full_duty, 20);
  EXPECT_LE(state.motors[0].voltage, 4.0 + 0.5);
  EXPECT_GT(state.motors[0].voltage, 3.0);

  for (const double lost_v :
       {0.0, 1.0, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()}) {
    battery.Set(lost_v);
    backend.Read(state);
    expect_duty(1.0, 4.0 / 12.0, "lost battery reading keeps last cap");
  }

  battery.Set(2.0);
  backend.Read(state);
  expect_duty(1.0, 1.0, "2 V < 4 V max_voltage clamps cap to 1.0");
  expect_duty(-1.0, -1.0, "2 V < 4 V max_voltage clamps reverse cap to -1.0");
  expect_duty(1.5, 1.0, "out-of-range duty still clamped to 1.0");
  backend.Neutral();
}
