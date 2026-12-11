// Regression tests for PhoenixBackend device handling and simulation
// honesty: quadrature scaling from counts_per_rev, duty-cycle offsets, wrap
// and connection validity, no demand teleport when controller voltage is zero
// (missing gains exposed), neutral keeping rotor momentum with
// brake/coast-dependent decay, follower gating, late feedback left valid for
// the gateway to judge, per-device recovery, the loop watchdog's neutral, and
// a PWM output that is off sending no pulse rather than the centre pulse,
// and a motor's foc setting: EnableFOC on its requests, and a motor not read
// Phoenix Pro licensed held failed until the next configure; and a
// torque-current request: TorqueCurrentFOC within its peak and duty cap, and
// NeutralOut for one out of contract.
#include "PhoenixBackend.h"

#include <frc/DigitalInput.h>
#include <frc/simulation/DriverStationSim.h>
#include <frc/simulation/DutyCycleEncoderSim.h>
#include <frc/simulation/EncoderSim.h>
#include <frc/simulation/PWMSim.h>
#include <frc/simulation/RoboRioSim.h>
#include <gtest/gtest.h>
#include <hal/HAL.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctre/phoenix6/controls/DutyCycleOut.hpp>
#include <ctre/phoenix6/controls/NeutralOut.hpp>
#include <ctre/phoenix6/controls/TorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VoltageOut.hpp>
#include <filesystem>
#include <functional>
#include <future>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "PhoenixTestSupport.h"
#include "hardware/feedback.h"
#include "hardware/gate.h"
#include "hardware/gateway.h"
#include "hardware/sim_backend.h"

namespace hw = talos::hardware;
namespace ph = ctre::phoenix6;

// The GradleRIO google-test wiring links libgtest but not gtest_main.
int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
#ifdef __linux__
  // Phoenix's simulator runs every simulated device on one thread, which also
  // rewrites each device's persisted state under ctre_sim/ in the working
  // directory on every config write. With the disk under write-back load (CI
  // builds the other variant meanwhile) one rewrite blocks that thread, and
  // every device, for hundreds of milliseconds. A fresh RAM-backed directory
  // per run avoids the disk and keeps an earlier run's device state out.
  char dir[] = "/dev/shm/talos_phoenix_test_XXXXXX";
  const bool in_ram = mkdtemp(dir) != nullptr;
  if (in_ram) std::filesystem::current_path(dir);
#endif
  const int result = RUN_ALL_TESTS();
#ifdef __linux__
  std::error_code ignored;
  if (in_ram) std::filesystem::remove_all(dir, ignored);
#endif
  return result;
}

namespace {

using talos::rio::testing::AwaitAnswer;
using talos::rio::testing::AwaitReady;
using talos::rio::testing::CapturedConsole;
using talos::rio::testing::ConfigureReady;
using talos::rio::testing::EnabledDs;
using talos::rio::testing::EnsureHal;
using talos::rio::testing::FeedbackFreshForPump;
using talos::rio::testing::IsTransportTimeout;
using talos::rio::testing::kFeedbackBoundUs;
using talos::rio::testing::kFreshAgeUs;
using talos::rio::testing::kReadyTimeout;
using talos::rio::testing::kSteadyReads;
using talos::rio::testing::MakeCommand;
using talos::rio::testing::MakeDutyEncoderConfig;
using talos::rio::testing::MakeMotorConfig;
using talos::rio::testing::MakeQuadratureEncoderConfig;
using talos::rio::testing::Pump;
using talos::rio::testing::PumpReads;
using talos::rio::testing::ReadUntil;
using talos::rio::testing::RestorePass;

bool ContainsId(std::span<const uint16_t> ids, uint16_t id) {
  return std::find(ids.begin(), ids.end(), id) != ids.end();
}

double SimMotorVoltage(int can_id) {
  ph::hardware::TalonFX device{can_id, ph::CANBus{"rio"}};
  return device.GetSimState().GetMotorVoltage().value();
}

::testing::AssertionResult RefreshTalonConfig(
    ph::hardware::TalonFX& motor, ph::configs::TalonFXConfiguration& out) {
  const auto status =
      AwaitAnswer([&] { return motor.GetConfigurator().Refresh(out); });
  if (status.IsOK()) return ::testing::AssertionSuccess();
  return ::testing::AssertionFailure() << status.GetName();
}

::testing::AssertionResult ApplyTalonDefaults(ph::hardware::TalonFX& motor) {
  const ph::configs::TalonFXConfiguration defaults;
  const auto status =
      AwaitAnswer([&] { return motor.GetConfigurator().Apply(defaults); });
  if (status.IsOK()) return ::testing::AssertionSuccess();
  return ::testing::AssertionFailure() << status.GetName();
}

hw::DigitalOutputConfig MakeDigitalOutput(uint16_t id, std::string_view name,
                                          int dio) {
  hw::DigitalOutputConfig d;
  d.id = id;
  d.name = name;
  d.dio = dio;
  return d;
}

hw::PwmConfig MakePwmOutput(uint16_t id, std::string_view name, int channel) {
  hw::PwmConfig p;
  p.id = id;
  p.name = name;
  p.channel = channel;
  return p;
}

hw::Config MakeSwerveSpinConfig(bool with_remote_cancoders) {
  hw::Config config;
  constexpr std::array<const char*, 4> kCorners{"front_left", "front_right",
                                                "back_left", "back_right"};
  for (std::size_t i = 0; i < kCorners.size(); ++i) {
    auto drive = MakeMotorConfig(static_cast<uint16_t>(2 * i + 1),
                                 std::string(kCorners[i]) + "_drive",
                                 static_cast<int>(2 * i + 1));
    drive.sensor_to_mechanism_ratio = 6.75;
    auto steer = MakeMotorConfig(static_cast<uint16_t>(2 * i + 2),
                                 std::string(kCorners[i]) + "_steer",
                                 static_cast<int>(2 * i + 2));
    if (with_remote_cancoders) {
      const auto enc_id = static_cast<uint16_t>(10 + i);
      hw::SensorConfig enc{enc_id, std::string(kCorners[i]) + "_enc",
                           hw::SensorKind::kCANcoder, static_cast<int>(10 + i),
                           "rio"};
      enc.inverted = true;
      enc.offset_rot = 0.25;
      config.sensors.push_back(enc);
      steer.inverted = true;
      steer.feedback = hw::Feedback::kRemoteCANcoder;
      steer.feedback_sensor_id = enc_id;
      steer.rotor_to_sensor_ratio = 12.8;
      steer.sensor_to_mechanism_ratio = 1.0;
      steer.continuous_wrap = true;
      steer.slots[0].p = 12.0;
    } else {
      steer.sensor_to_mechanism_ratio = 12.8;
      steer.slots[0].p = 6.0;
    }
    config.motors.push_back(drive);
    config.motors.push_back(steer);
  }
  config.sensors.push_back(
      hw::SensorConfig{20, "imu", hw::SensorKind::kPigeon2, 30, "rio"});
  return config;
}

std::array<hw::MotorRequest, 8> MakeSwerveSpinCmd(double drive_v) {
  constexpr std::array<double, 4> kSpinAngles{0.375, 0.125, -0.375, -0.125};
  std::array<hw::MotorRequest, 8> cmd{};
  for (std::size_t i = 0; i < 4; ++i) {
    cmd[2 * i] = MakeCommand(static_cast<uint16_t>(2 * i + 1),
                             hw::Mode::kVoltage, drive_v);
    cmd[2 * i + 1] = MakeCommand(static_cast<uint16_t>(2 * i + 2),
                                 hw::Mode::kPosition, kSpinAngles[i]);
  }
  return cmd;
}

}  // namespace

TEST(PhoenixBackendPigeon, MountYawConfiguredAndInversionFlipsReadYaw) {
  EnsureHal();
  hw::Config config;
  config.motors.push_back(MakeMotorConfig(1, "m1", 1));
  hw::SensorConfig imu{9, "imu", hw::SensorKind::kPigeon2, 30, "rio"};
  imu.offset_rot = 0.125;
  imu.inverted = true;
  config.sensors.push_back(imu);
  PhoenixBackend backend(false);
  ASSERT_TRUE(ConfigureReady(backend, config));

  ph::hardware::Pigeon2 observer(30, ph::CANBus{"rio"});
  ph::configs::Pigeon2Configuration applied;
  ASSERT_TRUE(AwaitAnswer([&] {
                return observer.GetConfigurator().Refresh(applied);
              }).IsOK());
  EXPECT_NEAR(applied.MountPose.MountPoseYaw.value(), 45.0, 1e-3);
  observer.GetSimState().SetSupplyVoltage(units::volt_t{12.0});
  observer.GetSimState().SetRawYaw(units::degree_t{90.0});
  hw::State state{};
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    return state.sensors[0].valid &&
           std::abs(state.sensors[0].position_rot) > 1.0 / 360.0;
  })) << "no fresh yaw sample reflected the simulated raw yaw";
  auto& yaw = observer.GetYaw();
  ASSERT_TRUE(yaw.Refresh().GetStatus().IsOK());
  ASSERT_GT(std::abs(yaw.GetValue().value()), 1.0);
  EXPECT_NEAR(state.sensors[0].position_rot, -yaw.GetValue().value() / 360.0,
              1e-6);
}

TEST(PhoenixBackendEncoders, QuadratureScalingAppliesCountsPerRevAndOffset) {
  EnsureHal();
  hw::Config c;
  c.motors.push_back(MakeMotorConfig(1, "m1", 1));
  c.encoders.push_back(
      MakeQuadratureEncoderConfig(10, "quad", 0, 1, 2048, 0.25));

  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, c));

  auto sim = frc::sim::EncoderSim::CreateForChannel(0);
  sim.SetCount(4096);

  hw::State s;
  ASSERT_TRUE(backend.Read(s));
  EXPECT_TRUE(s.encoders[0].valid);
  EXPECT_NEAR(s.encoders[0].position_rot, 1.75, 1e-9);
}

TEST(PhoenixBackendEncoders, DutyCycleVelocityWrapsAndReconnectStartsAtRest) {
  EnsureHal();
  hw::Config config;
  config.motors.push_back(MakeMotorConfig(1, "m1", 1));
  config.encoders.push_back(MakeDutyEncoderConfig(11, "duty", 2, 0.125));
  PhoenixBackend backend(true);
  ASSERT_TRUE(backend.Configure(config));
  frc::sim::DutyCycleEncoderSim sim(2);
  sim.SetConnected(true);
  sim.Set(0.99);
  ASSERT_TRUE(AwaitReady(backend, config));
  hw::State state{};
  const auto before_first = std::chrono::steady_clock::now();
  ASSERT_TRUE(backend.Read(state));
  const auto after_first = std::chrono::steady_clock::now();
  ASSERT_TRUE(state.encoders[0].valid);
  EXPECT_NEAR(state.encoders[0].position_rot, 0.865, 1e-9);
  EXPECT_DOUBLE_EQ(state.encoders[0].velocity_rps, 0.0);

  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  sim.Set(0.01);
  const auto before_second = std::chrono::steady_clock::now();
  ASSERT_TRUE(backend.Read(state));
  const auto after_second = std::chrono::steady_clock::now();
  ASSERT_TRUE(state.encoders[0].valid);
  const double min_dt =
      std::chrono::duration<double>(before_second - after_first).count();
  const double max_dt =
      std::chrono::duration<double>(after_second - before_first).count();
  ASSERT_GT(min_dt, 0.0);
  EXPECT_GE(state.encoders[0].velocity_rps, 0.02 / max_dt - 1e-9);
  EXPECT_LE(state.encoders[0].velocity_rps, 0.02 / min_dt + 1e-9);

  sim.SetConnected(false);
  sim.Set(0.7);
  ASSERT_TRUE(backend.Read(state));
  EXPECT_FALSE(state.encoders[0].valid);
  EXPECT_DOUBLE_EQ(state.encoders[0].position_rot, 0.0);
  EXPECT_DOUBLE_EQ(state.encoders[0].velocity_rps, 0.0);
  EXPECT_TRUE(state.motors[0].valid);
  sim.SetConnected(true);
  sim.Set(0.4);
  ASSERT_TRUE(backend.Read(state));
  EXPECT_TRUE(state.encoders[0].valid);
  EXPECT_NEAR(state.encoders[0].position_rot, 0.275, 1e-9);
  EXPECT_DOUBLE_EQ(state.encoders[0].velocity_rps, 0.0);
}

// REQ-SAFE-22, REQ-CONTRACT-32
TEST(PhoenixBackendEncoders,
     NonFiniteDutyCycleReadingDoesNotPoisonNextValidTick) {
  EnsureHal();
  hw::Config config;
  config.motors.push_back(MakeMotorConfig(1, "m1", 1));
  config.encoders.push_back(MakeDutyEncoderConfig(11, "duty", 2, 0.125));
  PhoenixBackend backend(true);
  ASSERT_TRUE(backend.Configure(config));
  frc::sim::DutyCycleEncoderSim sim(2);
  sim.SetConnected(true);
  sim.Set(0.25);
  ASSERT_TRUE(AwaitReady(backend, config));

  hw::State state{};
  ASSERT_TRUE(backend.Read(state));
  ASSERT_TRUE(state.encoders[0].valid);

  for (const auto& [bad, good, expected] :
       std::array<std::tuple<double, double, double>, 2>{
           {{std::numeric_limits<double>::quiet_NaN(), 0.4, 0.275},
            {std::numeric_limits<double>::infinity(), 0.5, 0.375}}}) {
    sim.Set(bad);
    ASSERT_TRUE(backend.Read(state));
    EXPECT_FALSE(state.encoders[0].valid);
    EXPECT_DOUBLE_EQ(state.encoders[0].position_rot, 0.0);
    EXPECT_DOUBLE_EQ(state.encoders[0].velocity_rps, 0.0);

    sim.Set(good);
    ASSERT_TRUE(backend.Read(state));
    EXPECT_TRUE(state.encoders[0].valid);
    EXPECT_NEAR(state.encoders[0].position_rot, expected, 1e-9);
    EXPECT_DOUBLE_EQ(state.encoders[0].velocity_rps, 0.0);
  }
}

constexpr int32_t kCentrePulseUs = 1500;

// REQ-SAFE-03
TEST(PhoenixBackendNeutral, NeutralDeEnergizesDigitalOutputsAndDisablesPwm) {
  EnsureHal();
  hw::Config c;
  c.motors.push_back(MakeMotorConfig(1, "m1", 1));
  c.digital_outputs.push_back(MakeDigitalOutput(20, "solenoid", 5));
  c.pwm_outputs.push_back(MakePwmOutput(30, "servo", 0));

  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, c));

  ASSERT_TRUE(backend.ApplyOutputs(
      std::array{hw::DigitalOutputRequest{20, true}},
      std::array{hw::PwmRequest{30, hw::PwmMode::kPulse, 0.0}}));

  hw::State s;
  ASSERT_TRUE(backend.Read(s));
  EXPECT_TRUE(s.digital_outputs[0].valid);
  EXPECT_TRUE(s.digital_outputs[0].value);
  frc::sim::PWMSim pwm_sim{0};
  ASSERT_EQ(pwm_sim.GetPulseMicrosecond(), kCentrePulseUs);

  backend.Neutral();

  ASSERT_TRUE(backend.Read(s));
  EXPECT_TRUE(s.digital_outputs[0].valid);
  EXPECT_FALSE(s.digital_outputs[0].value);
  EXPECT_TRUE(s.pwm_outputs[0].valid);
  EXPECT_DOUBLE_EQ(s.pwm_outputs[0].output, 0.0);
  EXPECT_EQ(pwm_sim.GetPulseMicrosecond(), 0);
}

// REQ-SAFE-03
TEST(PhoenixBackendPwm, OffSendsNoPulseAndAPulseOfZeroIsTheCentre) {
  EnsureHal();
  hw::Config c;
  c.pwm_outputs = {MakePwmOutput(30, "servo", 0),
                   MakePwmOutput(31, "blower", 1)};
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, c));
  const frc::sim::PWMSim servo_sim{0};
  const frc::sim::PWMSim blower_sim{1};
  hw::State s;
  const auto apply = [&](hw::PwmRequest a, hw::PwmRequest b) {
    ASSERT_TRUE(backend.ApplyOutputs({}, std::array{a, b}));
    ASSERT_TRUE(backend.Read(s));
  };

  apply({30, hw::PwmMode::kPulse, 0.0}, {31, hw::PwmMode::kPulse, 0.75});
  EXPECT_EQ(servo_sim.GetPulseMicrosecond(), kCentrePulseUs);
  EXPECT_GT(blower_sim.GetPulseMicrosecond(), kCentrePulseUs);
  EXPECT_DOUBLE_EQ(s.pwm_outputs[0].output, 0.0);
  EXPECT_NEAR(s.pwm_outputs[1].output, 0.75, 0.01);

  apply({30}, {31});
  EXPECT_EQ(servo_sim.GetPulseMicrosecond(), 0);
  EXPECT_EQ(blower_sim.GetPulseMicrosecond(), 0);
  for (std::size_t i = 0; i < 2; ++i) {
    EXPECT_TRUE(s.pwm_outputs[i].valid) << i;
    EXPECT_DOUBLE_EQ(s.pwm_outputs[i].output, 0.0) << i;
  }

  apply({30, hw::PwmMode::kPulse, 0.0}, {31});
  EXPECT_EQ(servo_sim.GetPulseMicrosecond(), kCentrePulseUs);
  EXPECT_EQ(blower_sim.GetPulseMicrosecond(), 0);
}

// REQ-CONTRACT-35
TEST(PhoenixBackendNoMotor, EmptyAndDigitalOutputOnlyConfigsConfigureAndRead) {
  EnsureHal();
  {
    const hw::Config empty;
    PhoenixBackend backend(true);
    ASSERT_TRUE(ConfigureReady(backend, empty));
    EXPECT_TRUE(backend.UnavailableDevices().empty());
    hw::State s;
    EXPECT_TRUE(backend.Read(s));
    EXPECT_TRUE(s.health.valid);
    EXPECT_TRUE(backend.Apply({}));
    EXPECT_TRUE(backend.ApplyOutputs({}, {}));
    backend.Neutral();
    EXPECT_TRUE(backend.Read(s));
  }

  hw::Config outputs;
  outputs.digital_outputs.push_back(MakeDigitalOutput(20, "solenoid", 6));
  outputs.pwm_outputs.push_back(MakePwmOutput(30, "servo", 2));
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, outputs));
  const std::array on{hw::DigitalOutputRequest{20, true}};
  const std::array pulse{hw::PwmRequest{30, hw::PwmMode::kPulse, 0.5}};
  const std::array off{hw::PwmRequest{30, hw::PwmMode::kOff, 0.0}};
  const frc::sim::PWMSim pwm_sim{2};
  hw::State s;

  ASSERT_TRUE(backend.ApplyOutputs(on, pulse));
  ASSERT_TRUE(backend.Read(s));
  EXPECT_TRUE(s.digital_outputs[0].valid);
  EXPECT_TRUE(s.digital_outputs[0].value);
  EXPECT_TRUE(s.pwm_outputs[0].valid);
  EXPECT_NEAR(s.pwm_outputs[0].output, 0.5, 0.01);
  EXPECT_GT(pwm_sim.GetPulseMicrosecond(), kCentrePulseUs);

  ASSERT_TRUE(backend.ApplyOutputs(on, off));
  ASSERT_TRUE(backend.Read(s));
  EXPECT_TRUE(s.digital_outputs[0].valid);
  EXPECT_TRUE(s.digital_outputs[0].value);
  EXPECT_TRUE(s.pwm_outputs[0].valid);
  EXPECT_DOUBLE_EQ(s.pwm_outputs[0].output, 0.0);
  EXPECT_EQ(pwm_sim.GetPulseMicrosecond(), 0);

  ASSERT_TRUE(backend.ApplyOutputs(on, pulse));
  ASSERT_GT(pwm_sim.GetPulseMicrosecond(), kCentrePulseUs);
  backend.Neutral();
  ASSERT_TRUE(backend.Read(s));
  EXPECT_TRUE(s.digital_outputs[0].valid);
  EXPECT_FALSE(s.digital_outputs[0].value);
  EXPECT_TRUE(s.pwm_outputs[0].valid);
  EXPECT_DOUBLE_EQ(s.pwm_outputs[0].output, 0.0);
  EXPECT_EQ(pwm_sim.GetPulseMicrosecond(), 0);
}

TEST(PhoenixBackendHealth, ReportsBatteryVoltage) {
  EnsureHal();
  PhoenixBackend backend(true);
  hw::Config config;
  config.motors.push_back(MakeMotorConfig(1, "health_motor", 1));
  ASSERT_TRUE(backend.Configure(config));
  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{7.1});
  hw::State state;
  backend.Read(state);
  EXPECT_TRUE(state.health.valid);
  EXPECT_DOUBLE_EQ(state.health.battery_v, 7.1);
  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{12.0});
}

// REQ-DEV-06
TEST(PhoenixBackendHealth, SimulationRestsTheBatteryAtTheChargedSupply) {
  EnsureHal();
  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{12.0});
  PhoenixBackend backend(true);
  hw::State state;
  backend.Read(state);
  EXPECT_DOUBLE_EQ(state.health.battery_v, hw::kSimRestingSupplyV);
}

// REQ-OPS-20
TEST(PhoenixBackendHealth, AnAsynchronousConfigureReportsEachBusSimulated) {
  EnsureHal();
  PhoenixBackend backend(true);
  hw::Gateway gateway{backend, 1};
  uint64_t now = 0;
  const auto configure = [&](const hw::Config& config, int buses) {
    SCOPED_TRACE(buses);
    ASSERT_TRUE(gateway.BeginReconfigure(config));
    const auto deadline = std::chrono::steady_clock::now() + kReadyTimeout;
    while (!gateway.configured()) {
      ASSERT_LT(std::chrono::steady_clock::now(), deadline)
          << "the configure never completed";
      gateway.Tick(now += 5000, false);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::vector<int> indices;
    for (int i = 0; i < 2 * buses; ++i) {
      gateway.Tick(now += 5000, false);
      const hw::State s = gateway.snapshot();
      EXPECT_EQ(int{s.health.can_bus_count}, buses) << "tick " << i;
      EXPECT_EQ(s.health.can_bus.read_state, hw::CanBusReadState::kSimulated)
          << "tick " << i;
      indices.push_back(s.health.can_bus_index);
    }
    std::sort(indices.begin(), indices.end());
    indices.erase(std::unique(indices.begin(), indices.end()), indices.end());
    EXPECT_EQ(static_cast<int>(indices.size()), buses)
        << "not every bus's slot came round";
  };
  hw::Config two;
  two.motors.push_back(MakeMotorConfig(1, "rio_motor", 1));
  two.motors.push_back(MakeMotorConfig(2, "shooter_motor", 2));
  two.motors.back().bus = "Shooter";
  configure(two, 2);
  hw::Config one;
  one.motors.push_back(MakeMotorConfig(1, "rio_motor", 1));
  configure(one, 1);
}

// REQ-SAFE-22
TEST(PhoenixBackendBuses, DevicesOnTwoCanNetworksReadValidFeedback) {
  EnsureHal();
  hw::Config config;
  config.motors.push_back(MakeMotorConfig(41, "rio_motor", 41));
  config.motors.push_back(MakeMotorConfig(42, "shooter_motor", 42));
  config.motors.back().bus = "Shooter";
  config.sensors.push_back(hw::SensorConfig{
      43, "rio_encoder", hw::SensorKind::kCANcoder, 43, "rio"});
  config.sensors.push_back(hw::SensorConfig{
      44, "shooter_encoder", hw::SensorKind::kCANcoder, 44, "Shooter"});
  PhoenixBackend backend(true);
  EXPECT_TRUE(ConfigureReady(backend, config));
}

class PhoenixBackendZeroGains
    : public ::testing::TestWithParam<std::tuple<hw::Mode, double>> {};

TEST_P(PhoenixBackendZeroGains, ClosedLoopRequestDoesNotSupplyDemand) {
  EnsureHal();
  EnabledDs ds;
  hw::Config c;
  c.motors.push_back(MakeMotorConfig(1, "m1", 1));

  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, c));

  const auto [mode, demand] = GetParam();
  const std::array cmd{MakeCommand(1, mode, demand)};
  ASSERT_TRUE(backend.Apply(cmd));

  hw::State s;
  PumpReads(backend, s, cmd);
  EXPECT_LT(std::abs(s.motors[0].voltage), 0.5);
  EXPECT_LT(std::abs(s.motors[0].velocity_rps), 0.5);
  EXPECT_LT(std::abs(s.motors[0].position_rot), 0.5);
}

INSTANTIATE_TEST_SUITE_P(
    Modes, PhoenixBackendZeroGains,
    ::testing::Values(std::make_tuple(hw::Mode::kVelocity, 10.0),
                      std::make_tuple(hw::Mode::kPosition, 5.0)));

TEST(PhoenixBackendSim, ReportsAmbientAndPhoenixSupplyCurrent) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  config.motors.push_back(MakeMotorConfig(1, "health_motor", 1));
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));
  const std::array commands{MakeCommand(1, hw::Mode::kVoltage, 6.0)};
  hw::State state;
  PumpReads(backend, state, commands, 30);
  ASSERT_TRUE(state.motors[0].valid);
  EXPECT_DOUBLE_EQ(state.motors[0].temperature_c, 25.0);
  EXPECT_TRUE(std::isfinite(state.motors[0].supply_current_a));
  ph::hardware::TalonFX device{1, ph::CANBus{"rio"}};
  EXPECT_NEAR(state.motors[0].supply_current_a,
              device.GetSimState().GetSupplyCurrent().value(), 0.5);

  backend.Neutral();
  const std::array neutral{MakeCommand(1, hw::Mode::kNeutral, 0.0)};
  PumpReads(backend, state, neutral, 30);
  EXPECT_DOUBLE_EQ(state.motors[0].temperature_c, 25.0);
  EXPECT_NEAR(state.motors[0].supply_current_a, 0.0, 0.5);
}

namespace {

struct NeutralSample {
  double spinning_rps;
  double after_100ms_rps;
  double after_100ms_rot;
  double after_300ms_rps;
  double after_300ms_rot;
};

NeutralSample SpinThenNeutral(bool brake) {
  hw::Config c;
  auto motor = MakeMotorConfig(1, "m1", 1);
  motor.brake = brake;
  c.motors.push_back(motor);
  PhoenixBackend backend(true);
  EXPECT_TRUE(ConfigureReady(backend, c));

  std::array cmd{MakeCommand(1, hw::Mode::kDutyCycle, 0.5)};
  hw::State s;
  PumpReads(backend, s, cmd, 30);
  NeutralSample out{};
  out.spinning_rps = s.motors[0].velocity_rps;

  backend.Neutral();
  cmd[0] = MakeCommand(1, hw::Mode::kNeutral, 0.0);
  PumpReads(backend, s, cmd, 10);
  out.after_100ms_rps = s.motors[0].velocity_rps;
  out.after_100ms_rot = s.motors[0].position_rot;
  PumpReads(backend, s, cmd, 20);
  out.after_300ms_rps = s.motors[0].velocity_rps;
  out.after_300ms_rot = s.motors[0].position_rot;
  return out;
}

}  // namespace

TEST(PhoenixBackendSim, NeutralPreservesMomentumAndBrakeDecaysFasterThanCoast) {
  EnsureHal();
  EnabledDs ds;
  const NeutralSample brake = SpinThenNeutral(/*brake=*/true);
  const NeutralSample coast = SpinThenNeutral(/*brake=*/false);
  ASSERT_GT(brake.spinning_rps, 20.0);
  ASSERT_GT(coast.spinning_rps, 20.0);
  EXPECT_GT(coast.after_100ms_rps, 0.5 * coast.spinning_rps);
  EXPECT_LT(coast.after_100ms_rps, coast.spinning_rps);
  EXPECT_LT(coast.after_300ms_rps, coast.after_100ms_rps);
  EXPECT_GT(coast.after_300ms_rps, 0.0);
  EXPECT_GT(coast.after_300ms_rot, coast.after_100ms_rot);
  EXPECT_LT(brake.after_100ms_rps, 0.3 * brake.spinning_rps);
  EXPECT_GT(brake.after_100ms_rps, 0.0);
  EXPECT_LT(brake.after_100ms_rps / brake.spinning_rps,
            0.5 * coast.after_100ms_rps / coast.spinning_rps);
  EXPECT_LT(brake.after_300ms_rps, 0.5);
  EXPECT_GT(coast.after_300ms_rps, 10.0 * std::max(brake.after_300ms_rps, 0.1));
}

// REQ-DEV-06
TEST(PhoenixBackendSim, WpilibPlantReflectsMotorTypeFocGearingAndSupply) {
  EnsureHal();
  EnabledDs ds;
  hw::Config config;
  auto x60 = MakeMotorConfig(1, "x60", 1);
  auto x60_foc = MakeMotorConfig(2, "x60_foc", 2);
  x60_foc.foc = true;
  auto x44 = MakeMotorConfig(3, "x44", 3);
  x44.motor_type.value = hw::MotorType::kKrakenX44;
  auto geared_x60 = MakeMotorConfig(4, "geared_x60", 4);
  geared_x60.sensor_to_mechanism_ratio = 5.0;
  config.motors = {x60, x60_foc, x44, geared_x60};

  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));

  const std::array drive_6v{MakeCommand(1, hw::Mode::kVoltage, 6.0),
                            MakeCommand(2, hw::Mode::kVoltage, 6.0),
                            MakeCommand(3, hw::Mode::kVoltage, 6.0),
                            MakeCommand(4, hw::Mode::kVoltage, 6.0)};
  hw::State state;
  PumpReads(backend, state, drive_6v, 35);
  for (std::size_t i = 0; i < 4; ++i) ASSERT_TRUE(state.motors[i].valid) << i;

  EXPECT_GT(state.motors[0].velocity_rps, 45.0);
  EXPECT_GT(state.motors[2].velocity_rps, state.motors[0].velocity_rps * 1.20);
  EXPECT_GT(state.motors[0].velocity_rps, state.motors[1].velocity_rps + 1.0);
  EXPECT_NEAR(state.motors[3].velocity_rps, state.motors[0].velocity_rps / 5.0,
              0.5);

  const auto prev_v = frc::sim::RoboRioSim::GetVInVoltage();
  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{8.0});
  struct RestoreBattery {
    units::volt_t volts;
    ~RestoreBattery() { frc::sim::RoboRioSim::SetVInVoltage(volts); }
  } restore{prev_v};

  const std::array full_duty{MakeCommand(1, hw::Mode::kDutyCycle, 1.0),
                             MakeCommand(2, hw::Mode::kNeutral, 0.0),
                             MakeCommand(3, hw::Mode::kNeutral, 0.0),
                             MakeCommand(4, hw::Mode::kNeutral, 0.0)};
  PumpReads(backend, state, full_duty, 30);
  EXPECT_DOUBLE_EQ(state.health.battery_v, 8.0);
  EXPECT_NEAR(state.motors[0].voltage, 8.0, 0.5);

  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{hw::kSimRestingSupplyV});
  PumpReads(backend, state, full_duty, 20);
  EXPECT_DOUBLE_EQ(state.health.battery_v, hw::kSimRestingSupplyV);
  EXPECT_GT(state.motors[0].voltage, 11.5);

  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{3.0});
  PumpReads(backend, state, full_duty, 30);
  EXPECT_DOUBLE_EQ(state.health.battery_v, 3.0);
  EXPECT_NEAR(state.motors[0].voltage, 4.0, 0.5);
  backend.Neutral();
}

// REQ-DEV-06
TEST(PhoenixBackendSim, RemoteCancoderAppliesSensorToMechanismRatioOnce) {
  EnsureHal();
  EnabledDs ds;

  constexpr double kRotorToSensor = 4.0;
  constexpr double kSensorToMechanism = 3.0;
  constexpr double kTotalRatio = kRotorToSensor * kSensorToMechanism;

  hw::Config config;
  hw::SensorConfig enc{10, "remote_enc", hw::SensorKind::kCANcoder, 10, "rio"};
  config.sensors.push_back(enc);
  auto remote = MakeMotorConfig(2, "remote_motor", 2);
  remote.feedback = hw::Feedback::kRemoteCANcoder;
  remote.feedback_sensor_id = enc.id;
  remote.rotor_to_sensor_ratio = kRotorToSensor;
  remote.sensor_to_mechanism_ratio = kSensorToMechanism;
  config.motors = {MakeMotorConfig(1, "rotor_ref", 1), remote};

  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));

  const std::array drive_6v{MakeCommand(1, hw::Mode::kVoltage, 6.0),
                            MakeCommand(2, hw::Mode::kVoltage, 6.0)};
  hw::State state;
  int settled = 0;
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    const bool ready = FeedbackFreshForPump(state) && state.motors[0].valid &&
                       state.motors[1].valid && state.sensors[0].valid &&
                       state.motors[0].velocity_rps > 48.0 &&
                       state.motors[0].position_rot > 1.0;
    settled = ready ? settled + 1 : 0;
    if (settled >= kSteadyReads) return true;
    backend.Apply(drive_6v);
    return false;
  }));

  EXPECT_NEAR(state.sensors[0].velocity_rps,
              state.motors[0].velocity_rps / kRotorToSensor, 0.5);
  EXPECT_NEAR(state.motors[1].velocity_rps,
              state.motors[0].velocity_rps / kTotalRatio, 0.25);

  backend.Neutral();
  int stopped = 0;
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    const bool still = FeedbackFreshForPump(state) && state.motors[0].valid &&
                       state.motors[1].valid && state.sensors[0].valid &&
                       std::abs(state.motors[0].velocity_rps) < 1e-3 &&
                       std::abs(state.motors[1].velocity_rps) < 1e-3 &&
                       std::abs(state.sensors[0].velocity_rps) < 1e-3;
    stopped = still ? stopped + 1 : 0;
    if (stopped >= kSteadyReads) return true;
    backend.Neutral();
    return false;
  }));
  ASSERT_GT(state.motors[0].position_rot, 1.0);
  EXPECT_NEAR(state.motors[1].position_rot,
              state.motors[0].position_rot / kTotalRatio, 0.15);
  EXPECT_NEAR(
      std::remainder(state.sensors[0].position_rot -
                         state.motors[1].position_rot * kSensorToMechanism,
                     1.0),
      0.0, 0.05);
}

// REQ-DEV-06
TEST(PhoenixBackendPigeon,
     ChassisKinematicsDrivesYawAndNonChassisPreservesManualYaw) {
  EnsureHal();
  EnabledDs ds;

  // 1. Swerve chassis spinning in place CCW+, then reversing CW-.
  {
    const hw::Config config =
        MakeSwerveSpinConfig(/*with_remote_cancoders=*/false);
    PhoenixBackend backend(true);
    ASSERT_TRUE(ConfigureReady(backend, config));

    hw::State state;
    PumpReads(backend, state, MakeSwerveSpinCmd(6.0), 35);
    ASSERT_TRUE(state.sensors[0].valid);
    EXPECT_GT(state.sensors[0].velocity_rps, 0.1);
    EXPECT_GT(state.sensors[0].position_rot, 0.05);

    PumpReads(backend, state, MakeSwerveSpinCmd(-6.0), 35);
    EXPECT_LT(state.sensors[0].velocity_rps, -0.1);
    backend.Neutral();
  }

  // 2. Differential chassis fallback (left/right drive pairs, 0.60 m track).
  {
    hw::Config config;
    auto left = MakeMotorConfig(1, "left_drive", 1);
    left.sensor_to_mechanism_ratio = 6.75;
    auto right = MakeMotorConfig(2, "right_drive", 2);
    right.sensor_to_mechanism_ratio = 6.75;
    config.motors = {left, right};
    config.sensors.push_back(
        hw::SensorConfig{20, "imu", hw::SensorKind::kPigeon2, 30, "rio"});

    PhoenixBackend backend(true);
    ASSERT_TRUE(ConfigureReady(backend, config));

    const std::array spin_ccw{MakeCommand(1, hw::Mode::kVoltage, -6.0),
                              MakeCommand(2, hw::Mode::kVoltage, 6.0)};
    hw::State state;
    PumpReads(backend, state, spin_ccw, 30);
    ASSERT_TRUE(state.sensors[0].valid);
    EXPECT_GT(state.sensors[0].velocity_rps, 0.1);
    EXPECT_GT(state.sensors[0].position_rot, 0.05);
    backend.Neutral();
  }

  // 3. Non-chassis config under desktop simulation keeps manual SetRawYaw.
  {
    hw::Config config;
    config.motors.push_back(MakeMotorConfig(1, "roller", 1));
    config.sensors.push_back(
        hw::SensorConfig{20, "imu", hw::SensorKind::kPigeon2, 30, "rio"});

    PhoenixBackend backend(true);
    ASSERT_TRUE(ConfigureReady(backend, config));

    ph::hardware::Pigeon2 observer(30, ph::CANBus{"rio"});
    observer.GetSimState().SetRawYaw(units::degree_t{90.0});
    const std::array neutral{MakeCommand(1, hw::Mode::kNeutral, 0.0)};
    hw::State state;
    PumpReads(backend, state, neutral, 15);
    ASSERT_TRUE(state.sensors[0].valid);
    EXPECT_NEAR(state.sensors[0].position_rot, 0.25, 1e-3);
  }
}

// REQ-DEV-06
TEST(PhoenixBackendPigeon,
     SwerveRemoteCancoderWithMagnetOffsetAndInversionDrivesYawCcw) {
  EnsureHal();
  EnabledDs ds;

  const hw::Config config =
      MakeSwerveSpinConfig(/*with_remote_cancoders=*/true);
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));

  constexpr std::array<double, 4> kSpinAngles{0.375, 0.125, -0.375, -0.125};
  hw::State state;
  PumpReads(backend, state, MakeSwerveSpinCmd(6.0), 50);

  for (std::size_t i = 0; i < 4; ++i) {
    ASSERT_TRUE(state.sensors[i].valid) << i;
    const double err =
        std::remainder(state.sensors[i].position_rot - kSpinAngles[i], 1.0);
    EXPECT_NEAR(err, 0.0, 0.05) << "corner " << i;
  }
  ASSERT_TRUE(state.sensors[4].valid);
  EXPECT_GT(state.sensors[4].velocity_rps, 0.1);
  EXPECT_GT(state.sensors[4].position_rot, 0.05);
  backend.Neutral();
}

class PhoenixBackendFollower : public ::testing::TestWithParam<bool> {};

TEST_P(PhoenixBackendFollower, FollowsMasterAndNeutralizesWithMaster) {
  EnsureHal();
  EnabledDs ds;
  hw::Config c;
  auto follower = MakeMotorConfig(20, "follower", 2);
  follower.master_id = 10;
  follower.oppose_master = GetParam();
  c.motors = {follower, MakeMotorConfig(10, "master", 1)};
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, c));
  std::array commands{MakeCommand(20, hw::Mode::kVoltage, 0.0),
                      MakeCommand(10, hw::Mode::kVoltage, 6.0)};
  hw::State state;
  PumpReads(backend, state, commands, 30);
  ASSERT_TRUE(state.motors[0].valid);
  ASSERT_TRUE(state.motors[1].valid);
  EXPECT_GT(state.motors[1].voltage, 3.0);
  const double sign = GetParam() ? -1.0 : 1.0;
  EXPECT_GT(state.motors[0].voltage * sign, 3.0);
  EXPECT_GT(state.motors[0].velocity_rps * sign, 1.0);
  EXPECT_GT(SimMotorVoltage(2) * sign, 3.0);

  commands[1] = MakeCommand(10, hw::Mode::kNeutral, 0.0);
  commands[0] = MakeCommand(20, hw::Mode::kVoltage, 6.0);
  PumpReads(backend, state, commands);
  EXPECT_NEAR(state.motors[0].voltage, 0.0, 0.5);

  commands[1] = MakeCommand(10, hw::Mode::kVoltage, 6.0);
  PumpReads(backend, state, commands, 30);
  EXPECT_GT(std::abs(state.motors[0].voltage), 3.0);
  frc::sim::DriverStationSim::SetEnabled(false);
  frc::sim::DriverStationSim::NotifyNewData();
  PumpReads(backend, state, commands);
  EXPECT_NEAR(state.motors[0].voltage, 0.0, 0.5);
}

INSTANTIATE_TEST_SUITE_P(Direction, PhoenixBackendFollower, ::testing::Bool());

class PhoenixBackendFollowerFeedback
    : public ::testing::TestWithParam<std::tuple<bool, bool>> {
 protected:
  static ph::BaseStatusSignal& StaleSignal(PhoenixBackend& backend, bool remote,
                                           bool position) {
    if (remote) {
      if (position) {
        return backend.sensors_[0].encoder->GetAbsolutePosition(false);
      }
      return backend.sensors_[0].encoder->GetVelocity(false);
    }
    if (position) return backend.motors_[0]->GetPosition(false);
    return backend.motors_[0]->GetVelocity(false);
  }

  static bool Fresh(PhoenixBackend& backend, std::size_t i) {
    return backend.motors_[i]->GetPosition(false).GetTimestamp().GetLatency() <
           units::microsecond_t{kFreshAgeUs};
  }

  static void RefreshExcept(PhoenixBackend& backend,
                            ph::BaseStatusSignal& stale) {
    std::vector<ph::BaseStatusSignal*> signals;
    for (auto* signal : backend.signals_) {
      if (signal != &stale) signals.push_back(signal);
    }
    ph::BaseStatusSignal::RefreshAll(
        false, std::span<ph::BaseStatusSignal* const>{signals});
  }
};

TEST_P(PhoenixBackendFollowerFeedback,
       StaleOwnFeedbackNeutralizesOnlyFollower) {
  EnsureHal();
  EnabledDs ds;
  const auto [remote, position] = GetParam();
  hw::Config config;
  auto follower = MakeMotorConfig(20, "follower", 2);
  follower.master_id = 10;
  if (remote) {
    config.sensors.push_back(hw::SensorConfig{
        30, "follower_encoder", hw::SensorKind::kCANcoder, 3, "rio"});
    follower.feedback = hw::Feedback::kRemoteCANcoder;
    follower.feedback_sensor_id = 30;
  }
  config.motors = {follower, MakeMotorConfig(10, "master", 1)};
  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));
  const std::array commands{MakeCommand(20, hw::Mode::kVoltage, 0.0),
                            MakeCommand(10, hw::Mode::kVoltage, 6.0)};
  hw::State state;
  PumpReads(backend, state, commands, 30);
  ASSERT_TRUE(state.motors[0].valid);
  ASSERT_TRUE(state.motors[1].valid);
  if (remote) {
    ASSERT_TRUE(state.sensors[0].valid);
  }
  ASSERT_GT(state.motors[0].voltage, 3.0);
  ASSERT_GT(state.motors[1].voltage, 3.0);

  auto& stale = StaleSignal(backend, remote, position);
  std::this_thread::sleep_for(std::chrono::microseconds(kFeedbackBoundUs) +
                              std::chrono::milliseconds(20));
  const auto deadline = std::chrono::steady_clock::now() + kReadyTimeout;
  for (int i = 0, fresh_reads = 0; i < 20 || fresh_reads < kSteadyReads; ++i) {
    ASSERT_LT(std::chrono::steady_clock::now(), deadline);
    RefreshExcept(backend, stale);
    fresh_reads = Fresh(backend, 1) ? fresh_reads + 1 : 0;
    ASSERT_TRUE(backend.Apply(commands));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_GE(stale.GetTimestamp().GetLatency().value(), kFeedbackBoundUs * 1e-6);
  EXPECT_NEAR(SimMotorVoltage(2), 0.0, 0.5);
  EXPECT_GT(SimMotorVoltage(1), 3.0);

  PumpReads(backend, state, commands, 30);
  EXPECT_GT(state.motors[0].voltage, 3.0);
  EXPECT_GT(state.motors[1].voltage, 3.0);
}

INSTANTIATE_TEST_SUITE_P(SourceAndSignal, PhoenixBackendFollowerFeedback,
                         ::testing::Combine(::testing::Bool(),
                                            ::testing::Bool()));

class PhoenixBackendRecovery : public ::testing::Test {
 protected:
  static auto& Motor(PhoenixBackend& backend, std::size_t i) {
    return *backend.motors_[i];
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

namespace {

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

#ifndef __FRC_ROBORIO__
enum class CancoderLayout { kSharedFollowerFirst, kSharedFollowerLast, kOwn };

class PhoenixBackendSharedCancoder
    : public ::testing::TestWithParam<std::tuple<CancoderLayout, bool>> {
 protected:
  static constexpr double kTauRad = 2.0 * std::numbers::pi;
  static constexpr double kTravelRot = 0.06;
  static constexpr double kRateRps = 1.5;
  static constexpr double kMasterRatio = 2.0;
  static constexpr double kFollowerRatio = 5.0;

  static void PinPlants(PhoenixBackend& backend, std::size_t master,
                        std::size_t follower, bool opposed) {
    auto& m = backend.sim_plants_[master];
    auto& f = backend.sim_plants_[follower];
    const double sign = opposed ? -1.0 : 1.0;
    m.state(0) = kTravelRot * kTauRad;
    m.state(1) = kRateRps * kTauRad;
    f.state(0) = sign * m.state(0) * m.gear_ratio / f.gear_ratio;
    f.state(1) = sign * m.state(1) * m.gear_ratio / f.gear_ratio;
    backend.UpdateSimulation(0.0);
  }

  static void StepOnlyByHand(PhoenixBackend& backend, bool by_hand) {
    backend.is_simulation_ = !by_hand;
  }
};

// REQ-DEV-47
TEST_P(PhoenixBackendSharedCancoder, OneReadingWhateverTheOrder) {
  EnsureHal();
  EnabledDs ds;
  const auto [layout, opposed] = GetParam();
  const bool shared = layout != CancoderLayout::kOwn;
  hw::Config config;
  hw::SensorConfig sensor{30, "encoder", hw::SensorKind::kCANcoder, 3, "rio"};
  sensor.offset_rot = shared ? 0.2 : -0.35;
  config.sensors.push_back(sensor);
  auto master = MakeMotorConfig(10, "master", 1);
  if (shared) {
    master.feedback = hw::Feedback::kRemoteCANcoder;
    master.feedback_sensor_id = sensor.id;
    master.sensor_to_mechanism_ratio = kMasterRatio;
  } else {
    master.sensor_to_mechanism_ratio = kFollowerRatio;
  }
  auto follower = MakeMotorConfig(20, "follower", 2);
  follower.master_id = master.id;
  follower.oppose_master = opposed;
  follower.feedback = hw::Feedback::kRemoteCANcoder;
  follower.feedback_sensor_id = sensor.id;
  follower.sensor_to_mechanism_ratio = kFollowerRatio;
  const bool follower_first = layout == CancoderLayout::kSharedFollowerFirst;
  if (follower_first) {
    config.motors = {follower, master};
  } else {
    config.motors = {master, follower};
  }
  const std::size_t mi = follower_first ? 1 : 0;
  const std::size_t fi = 1 - mi;

  PhoenixBackend backend(true);
  ASSERT_TRUE(ConfigureReady(backend, config));
  StepOnlyByHand(backend, true);
  PinPlants(backend, mi, fi, opposed);

  const double driver_ratio = shared ? kMasterRatio : kFollowerRatio;
  const double want_position =
      std::remainder(kTravelRot * driver_ratio + sensor.offset_rot, 1.0);
  const double want_velocity = kRateRps * driver_ratio;
  const auto near = [](double a, double b) { return std::abs(a - b) < 2e-2; };
  const auto near_rot = [](double a, double b) {
    return std::abs(std::remainder(a - b, 1.0)) < 2e-3;
  };
  hw::State state;
  const auto agrees = [&] {
    const auto& s = state.sensors[0];
    const auto& m = state.motors[mi];
    const auto& f = state.motors[fi];
    const bool master_ok =
        shared ? near_rot(m.position_rot * kMasterRatio, want_position) &&
                     near(m.velocity_rps * kMasterRatio, want_velocity)
               : near(m.position_rot, kTravelRot) &&
                     near(m.velocity_rps, kRateRps);
    return near_rot(s.position_rot, want_position) &&
           near(s.velocity_rps, want_velocity) && master_ok &&
           near_rot(f.position_rot * kFollowerRatio, want_position) &&
           near(f.velocity_rps * kFollowerRatio, want_velocity);
  };
  EXPECT_TRUE(ReadUntil(backend, state, [&] {
    return FeedbackFreshForPump(state) && state.sensors[0].valid &&
           state.motors[0].valid && state.motors[1].valid && agrees();
  }));
  StepOnlyByHand(backend, false);
}

INSTANTIATE_TEST_SUITE_P(
    LayoutAndDirection, PhoenixBackendSharedCancoder,
    ::testing::Combine(::testing::Values(CancoderLayout::kSharedFollowerFirst,
                                         CancoderLayout::kSharedFollowerLast,
                                         CancoderLayout::kOwn),
                       ::testing::Bool()));
#endif  // __FRC_ROBORIO__
