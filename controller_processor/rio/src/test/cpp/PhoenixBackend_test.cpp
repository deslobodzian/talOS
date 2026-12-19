// Regression tests for PhoenixBackend device handling and simulation honesty:
// quadrature scaling from counts_per_rev, duty-cycle offsets, wrap and
// connection validity, PWM/DIO neutral and zero-pulse vs off semantics, health
// and multi-bus reporting, no demand teleport when controller voltage is zero
// (missing gains exposed), neutral keeping rotor momentum with
// brake/coast-dependent decay, WPILib plant and chassis yaw kinematics,
// follower gating, and shared-CANcoder simulation consistency.
#include "PhoenixBackend.h"

#include <frc/simulation/DriverStationSim.h>
#include <frc/simulation/DutyCycleEncoderSim.h>
#include <frc/simulation/EncoderSim.h>
#include <frc/simulation/PWMSim.h>
#include <frc/simulation/RoboRioSim.h>
#include <gtest/gtest.h>
#include <hal/HAL.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <numbers>
#include <span>
#include <string>
#include <system_error>
#include <thread>
#include <tuple>
#include <vector>

#include "PhoenixBackend_test_support.h"
#include "PhoenixTestSupport.h"
#include "VoltageDutyCap.h"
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
using talos::rio::testing::ConfigureReady;
using talos::rio::testing::EnabledDs;
using talos::rio::testing::EnsureHal;
using talos::rio::testing::FeedbackFreshForPump;
using talos::rio::testing::kFeedbackBoundUs;
using talos::rio::testing::kFreshAgeUs;
using talos::rio::testing::kReadyTimeout;
using talos::rio::testing::kSteadyReads;
using talos::rio::testing::MakeCommand;
using talos::rio::testing::MakeDigitalOutput;
using talos::rio::testing::MakeDutyEncoderConfig;
using talos::rio::testing::MakeMotorConfig;
using talos::rio::testing::MakePwmOutput;
using talos::rio::testing::MakeQuadratureEncoderConfig;
using talos::rio::testing::PumpReads;
using talos::rio::testing::ReadUntil;
using talos::rio::testing::SimMotorVoltage;

constexpr int32_t kCentrePulseUs = 1500;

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

// REQ-SAFE-02: Invalid/low (<= 1.0 V) battery readings do not silently freeze
// health.valid = true or last_battery_v_ on a stale value: readings before any
// valid sample are immediately invalid, and a sustained invalid spell
// invalidates health after the 5-tick (25 ms) debounce window and recovers
// cleanly once valid voltage returns.
TEST(PhoenixBackendHealth, InvalidBatteryVoltageDebouncesBeforeInvalidating) {
  EnsureHal();
  const auto prev_v = frc::sim::RoboRioSim::GetVInVoltage();
  struct RestoreBattery {
    units::volt_t volts;
    ~RestoreBattery() { frc::sim::RoboRioSim::SetVInVoltage(volts); }
  } restore{prev_v};

  PhoenixBackend backend(true);
  hw::Config config;
  config.motors.push_back(MakeMotorConfig(1, "health_debounce_motor", 1));
  ASSERT_TRUE(backend.Configure(config));

  // Before any valid sample, <= 1.0 V marks health invalid immediately.
  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{0.0});
  hw::State state;
  backend.Read(state);
  EXPECT_FALSE(state.health.valid);
  EXPECT_DOUBLE_EQ(state.health.battery_v, 0.0);

  // A valid reading establishes health.valid and last_battery_v_.
  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{12.0});
  backend.Read(state);
  EXPECT_TRUE(state.health.valid);
  EXPECT_DOUBLE_EQ(state.health.battery_v, 12.0);

  // Up to 4 consecutive invalid/low ticks (< 5-tick / 25 ms debounce) hold the
  // last valid voltage; a valid read resets the debounce counter.
  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{0.5});
  for (int tick = 0; tick < 4; ++tick) {
    backend.Read(state);
    EXPECT_TRUE(state.health.valid) << "tick " << tick;
    EXPECT_DOUBLE_EQ(state.health.battery_v, 12.0) << "tick " << tick;
  }
  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{11.5});
  backend.Read(state);
  EXPECT_TRUE(state.health.valid);
  EXPECT_DOUBLE_EQ(state.health.battery_v, 11.5);

  // 5 consecutive low ticks reach the debounce threshold and invalidate health.
  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{0.5});
  for (int tick = 0; tick < 4; ++tick) {
    backend.Read(state);
    EXPECT_TRUE(state.health.valid) << "second spell tick " << tick;
    EXPECT_DOUBLE_EQ(state.health.battery_v, 11.5)
        << "second spell tick " << tick;
  }
  backend.Read(state);
  EXPECT_FALSE(state.health.valid);
  EXPECT_DOUBLE_EQ(state.health.battery_v, 0.5);

  // Recovery on the next valid battery sample.
  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{12.2});
  backend.Read(state);
  EXPECT_TRUE(state.health.valid);
  EXPECT_DOUBLE_EQ(state.health.battery_v, 12.2);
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

// REQ-SAFE-07, REQ-SAFE-09: VoltageDutyCap fails closed (0.0) on non-finite
// max_voltage or battery_v, or battery_v <= kMinValidBatteryV, and clamps
// valid ratios into [0.0, 1.0].
TEST(VoltageDutyCapTest, FailsClosedOnNonFiniteOrLowBatteryAndClampsToUnit) {
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();
  constexpr double kNominalBatteryV = 12.0;

  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(kNaN, kNominalBatteryV), 0.0);
  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(kInf, kNominalBatteryV), 0.0);
  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(-kInf, kNominalBatteryV), 0.0);

  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(6.0, kNaN), 0.0);
  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(6.0, kInf), 0.0);
  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(6.0, -kInf), 0.0);

  EXPECT_DOUBLE_EQ(
      talos::rio::VoltageDutyCap(6.0, talos::rio::kMinValidBatteryV), 0.0);
  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(6.0, 0.5), 0.0);
  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(6.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(6.0, -12.0), 0.0);

  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(-2.0, kNominalBatteryV), 0.0);
  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(0.0, kNominalBatteryV), 0.0);
  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(6.0, kNominalBatteryV), 0.5);
  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(12.0, kNominalBatteryV), 1.0);
  EXPECT_DOUBLE_EQ(talos::rio::VoltageDutyCap(16.0, kNominalBatteryV), 1.0);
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
