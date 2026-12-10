// Wave 2 CTRE Phoenix 6 hardware backend regression tests:
// TalonFXS configuration/control/safety refusals, FusedCANcoder & SyncCANcoder
// Pro gating and isolation, closed-loop TorqueCurrentFOC & MotionMagicExpo
// modes, Pigeon2 pitch/roll mount pose and readback, CANrange configuration,
// readback and reset recovery, CANdle configuration, ApplyOutputs, change
// tracking, atomic mismatch refusal, fail-closed neutral and reset recovery,
// and full 20-motor + 2-LED capacity/ceiling configurations.

#include <frc/simulation/DriverStationSim.h>
#include <frc/simulation/PWMSim.h>
#include <frc/simulation/RoboRioSim.h>
#include <gtest/gtest.h>
#include <hal/HAL.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/CANdle.hpp>
#include <ctre/phoenix6/CANrange.hpp>
#include <ctre/phoenix6/Pigeon2.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/TalonFXS.hpp>
#include <ctre/phoenix6/controls/EmptyAnimation.hpp>
#include <ctre/phoenix6/controls/VoltageOut.hpp>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "PhoenixBackend.h"
#include "RioLog.h"
#include "hardware/config.h"
#include "hardware/gateway.h"
#include "hardware/messages.h"

namespace ph = ctre::phoenix6;
namespace hw = talos::hardware;
using namespace units::literals;

namespace {

constexpr double kDegreesPerRot = 360.0;
constexpr int kMaxWaitIterations = 200;
constexpr int kMaxRestorePolls = 1000;
constexpr units::millisecond_t kSignalWaitStep = 20_ms;

void EnsureHal() {
  static const bool once = [] {
    HAL_Initialize(500, 0);
    return true;
  }();
  (void)once;
}

struct EnabledDs {
  EnabledDs() {
    EnsureHal();
    frc::sim::DriverStationSim::SetEnabled(true);
    frc::sim::DriverStationSim::NotifyNewData();
  }
  ~EnabledDs() {
    frc::sim::DriverStationSim::SetEnabled(false);
    frc::sim::DriverStationSim::NotifyNewData();
  }
};

struct CapturedConsole {
  talos::rio::RioLog log{
      [this](std::string_view line) { lines.emplace_back(line); }};
  std::vector<std::string> lines;

  bool ContainsAll(std::initializer_list<std::string_view> needles) const {
    return std::any_of(lines.begin(), lines.end(), [&](const std::string& l) {
      return std::all_of(
          needles.begin(), needles.end(),
          [&](std::string_view n) { return l.find(n) != std::string::npos; });
    });
  }
};

bool IsTransportTimeout(int status) {
  using ctre::phoenix::StatusCode;
  return status == StatusCode::TxFailed || status == StatusCode::RxTimeout ||
         status == StatusCode::TxTimeout;
}

template <typename Request>
ctre::phoenix::StatusCode AwaitAnswer(Request request) {
  auto status = request();
  for (int i = 0; IsTransportTimeout(status) && i < kMaxWaitIterations; ++i) {
    status = request();
  }
  return status;
}

hw::MotorConfig BaseMotor(uint16_t id, const char* name, int can_id) {
  hw::MotorConfig m;
  m.id = id;
  m.name = name;
  m.can_id = can_id;
  return m;
}

hw::MotorConfig BaseFxsMotor(
    uint16_t id, const char* name, int can_id,
    hw::MotorArrangement arrangement = hw::MotorArrangement::kMinionJst) {
  hw::MotorConfig m = BaseMotor(id, name, can_id);
  m.controller = hw::ControllerKind::kTalonFXS;
  m.motor_arrangement = arrangement;
  return m;
}

std::string ExpectedEnableFoc(bool enabled) {
  return ph::controls::VoltageOut{0_V}
      .WithEnableFOC(enabled)
      .GetControlInfo()
      .at("EnableFOC");
}

}  // namespace

class PhoenixBackendWave2 : public ::testing::Test {
 protected:
  static ph::hardware::traits::CommonTalon& MotorTalon(PhoenixBackend& backend,
                                                       std::size_t i) {
    return *backend.MotorTalon(i);
  }
  static ph::hardware::ParentDevice& MotorDevice(PhoenixBackend& backend,
                                                 std::size_t i) {
    return *backend.MotorDevice(i);
  }
  static ph::hardware::TalonFXS& FxsMotor(PhoenixBackend& backend,
                                          std::size_t i) {
    return *backend.fxs_motors_[i];
  }
  static ph::hardware::CANcoder& SensorEncoder(PhoenixBackend& backend,
                                               std::size_t i) {
    return *backend.sensors_[i].encoder;
  }
  static ph::hardware::CANrange& SensorRange(PhoenixBackend& backend,
                                             std::size_t i) {
    return *backend.sensors_[i].range;
  }
  static ph::hardware::CANdle& LedDevice(PhoenixBackend& backend,
                                         std::size_t i) {
    return *backend.leds_[i];
  }
  static hw::MotorConfig& MutableMotorConfig(PhoenixBackend& backend,
                                             std::size_t i) {
    return backend.config_.motors[i];
  }
  static void SetProLicensed(
      PhoenixBackend& backend,
      std::function<std::optional<bool>(std::size_t)> licensed) {
    backend.pro_licensed_ = std::move(licensed);
  }
  static void SetResetPoller(
      PhoenixBackend& backend,
      std::function<bool(ph::hardware::ParentDevice&)> poller) {
    backend.poll_device_reset_ = std::move(poller);
  }
  static std::string AppliedControlName(ph::hardware::ParentDevice& device) {
    return std::string{device.GetAppliedControl()->GetName()};
  }
  static std::map<std::string, std::string> AppliedControlInfo(
      ph::hardware::ParentDevice& device) {
    return device.GetAppliedControl()->GetControlInfo();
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

  // Waits for one Phoenix status signal to publish a frame, without wall-clock
  // sleeps.
  static void WaitOneFrame(PhoenixBackend& backend) {
    if (!backend.signals_.empty()) {
      ph::BaseStatusSignal::WaitForAll(
          kSignalWaitStep,
          std::span<ph::BaseStatusSignal* const>{backend.signals_.data(), 1});
    } else if (!backend.leds_.empty()) {
      backend.leds_[0]->GetVersion(false).WaitForUpdate(kSignalWaitStep);
    } else {
      std::this_thread::yield();
    }
  }

  // Completes an async restore without wall-clock polling loops.
  static hw::Backend::RestoreStatus FinishRestore(PhoenixBackend& backend) {
    for (int i = 0; i < kMaxRestorePolls; ++i) {
      const auto status = backend.PollRestore();
      if (status != hw::Backend::RestoreStatus::kPending) return status;
      WaitOneFrame(backend);
    }
    return hw::Backend::RestoreStatus::kPending;
  }

  // Configures and ensures every configured device is ready and publishing
  // fresh status frames.
  static void ConfigureReady(PhoenixBackend& backend, const hw::Config& c) {
    ASSERT_TRUE(backend.Configure(c));
    backend.Neutral();
    for (int attempt = 0; attempt < 5 && !backend.UnavailableDevices().empty();
         ++attempt) {
      const auto missing = backend.UnavailableDevices();
      backend.BeginRestoreAfterReset(missing);
      ASSERT_EQ(FinishRestore(backend), hw::Backend::RestoreStatus::kDone);
    }
    ASSERT_TRUE(backend.UnavailableDevices().empty());
    hw::State s{};
    for (int i = 0; i < kMaxWaitIterations; ++i) {
      WaitOneFrame(backend);
      backend.Read(s);
      bool all_ok = true;
      for (std::size_t m = 0; m < c.motors.size(); ++m) {
        all_ok &= s.motors[m].valid &&
                  s.motors[m].position_age_us < c.command_timeout_us &&
                  s.motors[m].velocity_age_us < c.command_timeout_us;
      }
      for (std::size_t k = 0; k < c.sensors.size(); ++k) {
        all_ok &= s.sensors[k].valid &&
                  s.sensors[k].position_age_us < c.command_timeout_us &&
                  s.sensors[k].velocity_age_us < c.command_timeout_us;
      }
      if (all_ok) return;
    }
    FAIL() << "Configured Phoenix devices did not produce fresh valid samples";
  }

  template <typename Predicate>
  static bool ReadUntil(PhoenixBackend& backend, hw::State& state,
                        Predicate done) {
    for (int i = 0; i < kMaxWaitIterations; ++i) {
      backend.Read(state);
      if (done()) return true;
      WaitOneFrame(backend);
    }
    return false;
  }
};

// REQ-CONTRACT-02, REQ-SAFE-43
TEST_F(PhoenixBackendWave2, TalonFxsConfigControlAndFocTorqueRefusal) {
  EnabledDs ds;
  hw::Config c;
  auto m0 = BaseFxsMotor(1, "minion", 43, hw::MotorArrangement::kMinionJst);
  m0.inverted = true;
  m0.brake = false;
  m0.supply_limit_a = 35.0;
  m0.stator_limit_a = 65.0;
  m0.max_voltage = 11.0;
  m0.sensor_to_mechanism_ratio = 4.0;
  m0.continuous_wrap = true;
  m0.soft_limits = true;
  m0.reverse_limit_rot = -2.0;
  m0.forward_limit_rot = 5.0;
  m0.cruise_velocity_rps = 15.0;
  m0.acceleration_rps2 = 30.0;
  m0.motion_magic_expo_kv = 0.25;
  m0.motion_magic_expo_ka = 0.15;
  m0.slots[0].p = 1.5;
  m0.slots[1].v = 0.2;
  m0.slots[2].g = 0.4;
  m0.slots[2].gravity_type = hw::GravityType::kArmCosine;
  m0.motor_type.value = hw::MotorType::kMinion;
  c.motors.push_back(m0);

  auto m1 = BaseFxsMotor(2, "neo", 44, hw::MotorArrangement::kNeoJst);
  m1.motor_type.value = hw::MotorType::kNeo;
  c.motors.push_back(m1);

  auto m2 = BaseFxsMotor(3, "brushed", 45, hw::MotorArrangement::kBrushedDc);
  c.motors.push_back(m2);

  auto m3 = BaseFxsMotor(4, "neo550", 46, hw::MotorArrangement::kNeo550Jst);
  m3.motor_type.value = hw::MotorType::kNeo550;
  c.motors.push_back(m3);

  auto m4 = BaseFxsMotor(5, "vortex", 47, hw::MotorArrangement::kVortexJst);
  m4.motor_type.value = hw::MotorType::kVortex;
  c.motors.push_back(m4);

  PhoenixBackend backend(true);
  ConfigureReady(backend, c);

  // Verify TalonFXS config fields via a second handle on the same CAN ID.
  ph::hardware::TalonFXS obs0(43, ph::CANBus{"rio"});
  ph::configs::TalonFXSConfiguration applied0;
  ASSERT_TRUE(AwaitAnswer([&] {
                return obs0.GetConfigurator().Refresh(applied0);
              }).IsOK());
  EXPECT_EQ(applied0.Commutation.MotorArrangement,
            ph::signals::MotorArrangementValue::Minion_JST);
  EXPECT_EQ(applied0.ExternalFeedback.ExternalFeedbackSensorSource,
            ph::signals::ExternalFeedbackSensorSourceValue::Commutation);
  EXPECT_NEAR(applied0.ExternalFeedback.SensorToMechanismRatio.value(), 4.0,
              1e-3);
  EXPECT_EQ(applied0.MotorOutput.Inverted,
            ph::signals::InvertedValue::Clockwise_Positive);
  EXPECT_EQ(applied0.MotorOutput.NeutralMode,
            ph::signals::NeutralModeValue::Coast);
  EXPECT_NEAR(applied0.CurrentLimits.SupplyCurrentLimit.value(), 35.0, 1e-3);
  EXPECT_NEAR(applied0.CurrentLimits.StatorCurrentLimit.value(), 65.0, 1e-3);
  EXPECT_NEAR(applied0.Voltage.PeakForwardVoltage.value(), 11.0, 1e-3);
  EXPECT_TRUE(applied0.ClosedLoopGeneral.ContinuousWrap);
  EXPECT_TRUE(applied0.SoftwareLimitSwitch.ForwardSoftLimitEnable);
  EXPECT_NEAR(applied0.MotionMagic.MotionMagicExpo_kV.value(), 0.25, 1e-3);
  EXPECT_NEAR(applied0.MotionMagic.MotionMagicExpo_kA.value(), 0.15, 1e-3);
  EXPECT_NEAR(applied0.Slot0.kP, 1.5, 1e-3);
  EXPECT_NEAR(applied0.Slot1.kV, 0.2, 1e-3);
  EXPECT_NEAR(applied0.Slot2.kG, 0.4, 1e-3);
  EXPECT_EQ(applied0.Slot2.GravityType,
            ph::signals::GravityTypeValue::Arm_Cosine);
  EXPECT_FALSE(applied0.Audio.BeepOnConfig);

  const std::array<std::pair<int, ph::signals::MotorArrangementValue>, 4>
      other_arrangements{{
          {44, ph::signals::MotorArrangementValue::NEO_JST},
          {45, ph::signals::MotorArrangementValue::Brushed_DC},
          {46, ph::signals::MotorArrangementValue::NEO550_JST},
          {47, ph::signals::MotorArrangementValue::VORTEX_JST},
      }};
  for (const auto& [can_id, expected_arr] : other_arrangements) {
    ph::hardware::TalonFXS obs(can_id, ph::CANBus{"rio"});
    ph::configs::TalonFXSConfiguration applied;
    ASSERT_TRUE(AwaitAnswer([&] {
                  return obs.GetConfigurator().Refresh(applied);
                }).IsOK());
    EXPECT_EQ(applied.Commutation.MotorArrangement, expected_arr);
  }

  // Voltage-family controls on TalonFXS always carry EnableFOC = false.
  const std::string foc_false = ExpectedEnableFoc(false);
  const std::array<hw::MotorRequest, 5> drive_reqs{
      hw::MotorRequest{1, hw::Mode::kVoltage, 0, 4.0, 0.0},
      hw::MotorRequest{2, hw::Mode::kMotionMagicExpo, 1, 1.5, 0.25},
      hw::MotorRequest{3, hw::Mode::kDutyCycle, 0, 0.3, 0.0},
      hw::MotorRequest{4, hw::Mode::kVelocity, 0, 10.0, 0.0},
      hw::MotorRequest{5, hw::Mode::kPosition, 0, 1.0, 0.0},
  };
  ASSERT_TRUE(backend.Apply(drive_reqs));
  EXPECT_EQ(AppliedControlName(FxsMotor(backend, 0)), "VoltageOut");
  EXPECT_EQ(AppliedControlInfo(FxsMotor(backend, 0)).at("EnableFOC"),
            foc_false);
  EXPECT_EQ(AppliedControlName(FxsMotor(backend, 1)), "MotionMagicExpoVoltage");
  EXPECT_EQ(AppliedControlInfo(FxsMotor(backend, 1)).at("EnableFOC"),
            foc_false);
  EXPECT_EQ(AppliedControlName(FxsMotor(backend, 2)), "DutyCycleOut");
  EXPECT_EQ(AppliedControlInfo(FxsMotor(backend, 2)).at("EnableFOC"),
            foc_false);
  EXPECT_EQ(AppliedControlName(FxsMotor(backend, 3)), "VelocityVoltage");
  EXPECT_EQ(AppliedControlInfo(FxsMotor(backend, 3)).at("EnableFOC"),
            foc_false);
  EXPECT_EQ(AppliedControlName(FxsMotor(backend, 4)), "PositionVoltage");
  EXPECT_EQ(AppliedControlInfo(FxsMotor(backend, 4)).at("EnableFOC"),
            foc_false);

  // Defense-in-depth: forcing foc or max_torque_current_a on TalonFXS or
  // sending any IsTorqueCurrentMode fails closed to NeutralOut.
  for (const hw::Mode torque_mode :
       {hw::Mode::kTorqueCurrent, hw::Mode::kVelocityTorqueCurrent,
        hw::Mode::kPositionTorqueCurrent, hw::Mode::kMotionMagicTorqueCurrent,
        hw::Mode::kMotionMagicExpoTorqueCurrent}) {
    MutableMotorConfig(backend, 0).foc = true;
    MutableMotorConfig(backend, 0).max_torque_current_a = 40.0;
    const std::array<hw::MotorRequest, 5> reqs{
        hw::MotorRequest{1, torque_mode, 0, 5.0, 0.0},
        hw::MotorRequest{2, hw::Mode::kNeutral},
        hw::MotorRequest{3, hw::Mode::kNeutral},
        hw::MotorRequest{4, hw::Mode::kNeutral},
        hw::MotorRequest{5, hw::Mode::kNeutral},
    };
    ASSERT_TRUE(backend.Apply(reqs));
    EXPECT_EQ(AppliedControlName(FxsMotor(backend, 0)), "NeutralOut");
  }
  // Even a voltage request fails closed if foc is forced true on TalonFXS.
  const std::array<hw::MotorRequest, 5> forced_foc_voltage{
      hw::MotorRequest{1, hw::Mode::kVoltage, 0, 3.0, 0.0},
      hw::MotorRequest{2, hw::Mode::kNeutral},
      hw::MotorRequest{3, hw::Mode::kNeutral},
      hw::MotorRequest{4, hw::Mode::kNeutral},
      hw::MotorRequest{5, hw::Mode::kNeutral},
  };
  ASSERT_TRUE(backend.Apply(forced_foc_voltage));
  EXPECT_EQ(AppliedControlName(FxsMotor(backend, 0)), "NeutralOut");
}

// REQ-CONTRACT-39, REQ-DEV-47, REQ-SAFE-22
TEST_F(PhoenixBackendWave2, FusedAndSyncCANcoderConfigProCheckAndIsolation) {
  EnabledDs ds;
  for (const hw::Feedback fb :
       {hw::Feedback::kFusedCANcoder, hw::Feedback::kSyncCANcoder}) {
    hw::Config c;
    c.sensors.push_back(
        hw::SensorConfig{10, "enc_fx", hw::SensorKind::kCANcoder, 50, "rio"});
    c.sensors.push_back(
        hw::SensorConfig{11, "enc_fxs", hw::SensorKind::kCANcoder, 51, "rio"});

    auto fx = BaseMotor(1, "steer_fx", 54);
    fx.feedback = fb;
    fx.feedback_sensor_id = 10;
    fx.rotor_to_sensor_ratio = 12.8;
    fx.sensor_to_mechanism_ratio = 1.0;
    c.motors.push_back(fx);

    auto fxs = BaseFxsMotor(2, "steer_fxs", 44, hw::MotorArrangement::kNeoJst);
    fxs.feedback = fb;
    fxs.feedback_sensor_id = 11;
    fxs.rotor_to_sensor_ratio = 10.0;
    fxs.sensor_to_mechanism_ratio = 1.5;
    c.motors.push_back(fxs);

    // 1. Licensed configure verifies Feedback/ExternalFeedback enum mapping.
    {
      PhoenixBackend backend(true);
      std::vector<std::size_t> checked_indices;
      SetProLicensed(backend, [&](std::size_t idx) -> std::optional<bool> {
        checked_indices.push_back(idx);
        return true;
      });
      ConfigureReady(backend, c);
      EXPECT_EQ(checked_indices.size(), 2u);

      ph::hardware::TalonFX obs_fx(54, ph::CANBus{"rio"});
      ph::configs::TalonFXConfiguration fx_cfg;
      ASSERT_TRUE(AwaitAnswer([&] {
                    return obs_fx.GetConfigurator().Refresh(fx_cfg);
                  }).IsOK());
      const auto expected_fx_src =
          fb == hw::Feedback::kFusedCANcoder
              ? ph::signals::FeedbackSensorSourceValue::FusedCANcoder
              : ph::signals::FeedbackSensorSourceValue::SyncCANcoder;
      EXPECT_EQ(fx_cfg.Feedback.FeedbackSensorSource, expected_fx_src);
      EXPECT_EQ(fx_cfg.Feedback.FeedbackRemoteSensorID, 50);
      EXPECT_NEAR(fx_cfg.Feedback.RotorToSensorRatio.value(), 12.8, 1e-3);

      ph::hardware::TalonFXS obs_fxs(44, ph::CANBus{"rio"});
      ph::configs::TalonFXSConfiguration fxs_cfg;
      ASSERT_TRUE(AwaitAnswer([&] {
                    return obs_fxs.GetConfigurator().Refresh(fxs_cfg);
                  }).IsOK());
      const auto expected_fxs_src =
          fb == hw::Feedback::kFusedCANcoder
              ? ph::signals::ExternalFeedbackSensorSourceValue::FusedCANcoder
              : ph::signals::ExternalFeedbackSensorSourceValue::SyncCANcoder;
      EXPECT_EQ(fxs_cfg.ExternalFeedback.ExternalFeedbackSensorSource,
                expected_fxs_src);
      EXPECT_EQ(fxs_cfg.ExternalFeedback.FeedbackRemoteSensorID, 51);
      EXPECT_NEAR(fxs_cfg.ExternalFeedback.RotorToSensorRatio.value(), 10.0,
                  1e-3);
      EXPECT_NEAR(fxs_cfg.ExternalFeedback.SensorToMechanismRatio.value(), 1.5,
                  1e-3);

      // Resetting CANcoder 10 isolates motor 1 (Fused/Sync) during restore
      // without isolating unrelated motor 2.
      backend.BeginRestoreAfterReset(std::array<uint16_t, 1>{10});
      hw::State during{};
      backend.Read(during);
      EXPECT_FALSE(during.motors[0].valid);
      EXPECT_TRUE(during.motors[1].valid);
      ASSERT_TRUE(backend.Apply(std::array<hw::MotorRequest, 2>{
          hw::MotorRequest{1, hw::Mode::kVoltage, 0, 3.0, 0.0},
          hw::MotorRequest{2, hw::Mode::kVoltage, 0, 3.0, 0.0},
      }));
      EXPECT_EQ(AppliedControlName(MotorDevice(backend, 0)), "NeutralOut");
      EXPECT_EQ(AppliedControlName(MotorDevice(backend, 1)), "VoltageOut");
      ASSERT_EQ(FinishRestore(backend), hw::Backend::RestoreStatus::kDone);
      hw::State after{};
      ASSERT_TRUE(ReadUntil(backend, after, [&] {
        return after.motors[0].valid && after.motors[1].valid;
      }));
    }

    // 2. Unlicensed Fused/SyncCANcoder fails closed (invalid, NeutralOut, not
    // in UnavailableDevices, logged as check_pro_license).
    {
      CapturedConsole console;
      PhoenixBackend backend(false, &console.log);
      SetProLicensed(backend, [](std::size_t idx) -> std::optional<bool> {
        return idx != 0;  // motor 0 unlicensed, motor 1 licensed
      });
      ASSERT_TRUE(backend.Configure(c));
      console.log.Flush(1'000'000);
      ASSERT_TRUE(backend.last_config_error().has_value());
      EXPECT_EQ(backend.last_config_error()->operation, "check_pro_license");
      EXPECT_EQ(backend.last_config_error()->device_name, "steer_fx");
      EXPECT_TRUE(
          console.ContainsAll({"check_pro_license", "'steer_fx'", "Pro"}));
      const auto unavailable = backend.UnavailableDevices();
      EXPECT_EQ(std::find(unavailable.begin(), unavailable.end(), 1),
                unavailable.end());
      hw::State s{};
      ASSERT_TRUE(ReadUntil(backend, s, [&] { return s.motors[1].valid; }));
      EXPECT_FALSE(s.motors[0].valid);
      ASSERT_TRUE(backend.Apply(std::array<hw::MotorRequest, 2>{
          hw::MotorRequest{1, hw::Mode::kVoltage, 0, 4.0, 0.0},
          hw::MotorRequest{2, hw::Mode::kVoltage, 0, 4.0, 0.0},
      }));
      EXPECT_EQ(AppliedControlName(MotorDevice(backend, 0)), "NeutralOut");
      EXPECT_EQ(AppliedControlName(MotorDevice(backend, 1)), "VoltageOut");
    }
  }

  // 3. RemoteCANcoder on TalonFXS maps ExternalFeedbackSensorSource without
  // requiring a Phoenix Pro licence check.
  {
    hw::Config c;
    c.sensors.push_back(
        hw::SensorConfig{11, "enc_fxs", hw::SensorKind::kCANcoder, 51, "rio"});
    auto fxs = BaseFxsMotor(2, "steer_fxs", 44, hw::MotorArrangement::kNeoJst);
    fxs.feedback = hw::Feedback::kRemoteCANcoder;
    fxs.feedback_sensor_id = 11;
    c.motors.push_back(fxs);

    PhoenixBackend backend(true);
    int licence_checks = 0;
    SetProLicensed(backend, [&](std::size_t) -> std::optional<bool> {
      ++licence_checks;
      return true;
    });
    ConfigureReady(backend, c);
    EXPECT_EQ(licence_checks, 0);

    ph::hardware::TalonFXS obs_fxs(44, ph::CANBus{"rio"});
    ph::configs::TalonFXSConfiguration fxs_cfg;
    ASSERT_TRUE(AwaitAnswer([&] {
                  return obs_fxs.GetConfigurator().Refresh(fxs_cfg);
                }).IsOK());
    EXPECT_EQ(fxs_cfg.ExternalFeedback.ExternalFeedbackSensorSource,
              ph::signals::ExternalFeedbackSensorSourceValue::RemoteCANcoder);
    EXPECT_EQ(fxs_cfg.ExternalFeedback.FeedbackRemoteSensorID, 51);
  }
}

// REQ-SAFE-43, REQ-CONTRACT-39
TEST_F(PhoenixBackendWave2, ClosedLoopTorqueCurrentAndExpoApplyAndRefusals) {
  EnabledDs ds;
  hw::Config c;
  auto pro = BaseMotor(1, "pro_axis", 48);
  pro.foc = true;
  pro.max_torque_current_a = 40.0;
  pro.stator_limit_a = 80.0;
  pro.motion_magic_expo_kv = 0.18;
  pro.motion_magic_expo_ka = 0.09;
  c.motors.push_back(pro);

  auto non_foc = BaseMotor(2, "plain_axis", 49);
  non_foc.foc = false;
  non_foc.max_torque_current_a = 0.0;
  c.motors.push_back(non_foc);

  PhoenixBackend backend(true);
  ConfigureReady(backend, c);

  // Verify TalonFX MotionMagicExpo_kV / kA were written to the device.
  ph::hardware::TalonFX obs(48, ph::CANBus{"rio"});
  ph::configs::TalonFXConfiguration applied;
  ASSERT_TRUE(AwaitAnswer([&] {
                return obs.GetConfigurator().Refresh(applied);
              }).IsOK());
  EXPECT_NEAR(applied.MotionMagic.MotionMagicExpo_kV.value(), 0.18, 1e-3);
  EXPECT_NEAR(applied.MotionMagic.MotionMagicExpo_kA.value(), 0.09, 1e-3);

  // 1. All 5 new modes apply their exact Phoenix 6 ControlRequest with Slot &
  // FeedForward.
  struct ModeCase {
    hw::Mode mode;
    uint8_t slot;
    double demand;
    double ff;
    const char* expected_name;
  };
  const std::array<ModeCase, 5> cases{{
      {hw::Mode::kVelocityTorqueCurrent, 1, 25.0, 3.5,
       "VelocityTorqueCurrentFOC"},
      {hw::Mode::kPositionTorqueCurrent, 2, 1.25, -4.0,
       "PositionTorqueCurrentFOC"},
      {hw::Mode::kMotionMagicTorqueCurrent, 0, 2.0, 2.5,
       "MotionMagicTorqueCurrentFOC"},
      {hw::Mode::kMotionMagicExpo, 1, 3.0, 1.2, "MotionMagicExpoVoltage"},
      {hw::Mode::kMotionMagicExpoTorqueCurrent, 2, 4.0, 5.0,
       "MotionMagicExpoTorqueCurrentFOC"},
  }};
  for (const auto& tc : cases) {
    const std::array<hw::MotorRequest, 2> reqs{
        hw::MotorRequest{1, tc.mode, tc.slot, tc.demand, tc.ff},
        hw::MotorRequest{2, hw::Mode::kMotionMagicExpo, tc.slot, 1.0, 0.5},
    };
    ASSERT_TRUE(backend.Apply(reqs));
    EXPECT_EQ(AppliedControlName(MotorDevice(backend, 0)), tc.expected_name);
    const auto info = AppliedControlInfo(MotorDevice(backend, 0));
    EXPECT_EQ(info.at("Slot"), std::to_string(tc.slot));
    EXPECT_NE(info.find("FeedForward"), info.end());
    if (tc.mode == hw::Mode::kMotionMagicExpo) {
      EXPECT_EQ(info.at("EnableFOC"), ExpectedEnableFoc(true));
    }
    EXPECT_EQ(AppliedControlName(MotorDevice(backend, 1)),
              "MotionMagicExpoVoltage");
    EXPECT_EQ(AppliedControlInfo(MotorDevice(backend, 1)).at("EnableFOC"),
              ExpectedEnableFoc(false));
  }

  // 2. Safety refusals: non-FOC motor, excessive feedforward, invalid slot, or
  // non-finite demand/feedforward all fail closed to NeutralOut.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const hw::Mode torque_mode :
       {hw::Mode::kVelocityTorqueCurrent, hw::Mode::kPositionTorqueCurrent,
        hw::Mode::kMotionMagicTorqueCurrent,
        hw::Mode::kMotionMagicExpoTorqueCurrent}) {
    // Non-FOC / zero max_torque_current_a motor refuses all torque modes.
    ASSERT_TRUE(backend.Apply(std::array<hw::MotorRequest, 2>{
        hw::MotorRequest{1, hw::Mode::kNeutral},
        hw::MotorRequest{2, torque_mode, 0, 1.0, 0.0},
    }));
    EXPECT_EQ(AppliedControlName(MotorDevice(backend, 1)), "NeutralOut");

    // Feedforward exceeding max_torque_current_a (40 A) refuses to NeutralOut.
    ASSERT_TRUE(backend.Apply(std::array<hw::MotorRequest, 2>{
        hw::MotorRequest{1, torque_mode, 0, 1.0, 41.0},
        hw::MotorRequest{2, hw::Mode::kNeutral},
    }));
    EXPECT_EQ(AppliedControlName(MotorDevice(backend, 0)), "NeutralOut");

    // Slot > 2 refuses to NeutralOut.
    ASSERT_TRUE(backend.Apply(std::array<hw::MotorRequest, 2>{
        hw::MotorRequest{1, torque_mode, 3, 1.0, 1.0},
        hw::MotorRequest{2, hw::Mode::kNeutral},
    }));
    EXPECT_EQ(AppliedControlName(MotorDevice(backend, 0)), "NeutralOut");

    // Non-finite demand or feedforward refuses to NeutralOut.
    ASSERT_TRUE(backend.Apply(std::array<hw::MotorRequest, 2>{
        hw::MotorRequest{1, torque_mode, 0, nan, 0.0},
        hw::MotorRequest{2, hw::Mode::kMotionMagicExpo, 0, inf, 0.0},
    }));
    EXPECT_EQ(AppliedControlName(MotorDevice(backend, 0)), "NeutralOut");
    EXPECT_EQ(AppliedControlName(MotorDevice(backend, 1)), "NeutralOut");
  }

  // 3. Unlicensed Pro motor fails closed to NeutralOut for every closed-loop
  // TorqueCurrentFOC mode.
  {
    CapturedConsole console;
    PhoenixBackend unlicensed_backend(false, &console.log);
    SetProLicensed(unlicensed_backend,
                   [](std::size_t) -> std::optional<bool> { return false; });
    ASSERT_TRUE(unlicensed_backend.Configure(c));
    for (const hw::Mode torque_mode :
         {hw::Mode::kVelocityTorqueCurrent, hw::Mode::kPositionTorqueCurrent,
          hw::Mode::kMotionMagicTorqueCurrent,
          hw::Mode::kMotionMagicExpoTorqueCurrent}) {
      ASSERT_TRUE(unlicensed_backend.Apply(std::array<hw::MotorRequest, 2>{
          hw::MotorRequest{1, torque_mode, 0, 5.0, 1.0},
          hw::MotorRequest{2, hw::Mode::kNeutral},
      }));
      EXPECT_EQ(AppliedControlName(MotorDevice(unlicensed_backend, 0)),
                "NeutralOut");
    }
  }
}

// REQ-DEV-47
TEST_F(PhoenixBackendWave2, Pigeon2PitchRollMountPoseAndSimReadback) {
  EnabledDs ds;
  hw::Config c;
  hw::SensorConfig imu{10, "imu", hw::SensorKind::kPigeon2, 52, "rio"};
  imu.offset_rot = 0.25;
  imu.mount_pitch_rot = 0.05;
  imu.mount_roll_rot = -0.1;
  c.sensors.push_back(imu);

  PhoenixBackend backend(false);
  ConfigureReady(backend, c);

  ph::hardware::Pigeon2 observer(52, ph::CANBus{"rio"});
  ph::configs::Pigeon2Configuration applied;
  ASSERT_TRUE(AwaitAnswer([&] {
                return observer.GetConfigurator().Refresh(applied);
              }).IsOK());
  EXPECT_NEAR(applied.MountPose.MountPoseYaw.value(), 90.0, 1e-3);
  EXPECT_NEAR(applied.MountPose.MountPosePitch.value(), 18.0, 1e-3);
  EXPECT_NEAR(applied.MountPose.MountPoseRoll.value(), -36.0, 1e-3);

  observer.GetSimState().SetSupplyVoltage(12.0_V);
  observer.GetSimState().SetPitch(18.0_deg);
  observer.GetSimState().SetRoll(-36.0_deg);

  hw::State state{};
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    return state.sensors[0].valid &&
           std::abs(state.sensors[0].pitch_rot) > 0.01 &&
           std::abs(state.sensors[0].roll_rot) > 0.01;
  }));
  auto& pitch_sig = observer.GetPitch();
  auto& roll_sig = observer.GetRoll();
  ASSERT_TRUE(pitch_sig.Refresh().GetStatus().IsOK());
  ASSERT_TRUE(roll_sig.Refresh().GetStatus().IsOK());
  EXPECT_NEAR(state.sensors[0].pitch_rot,
              pitch_sig.GetValue().value() / kDegreesPerRot, 1e-5);
  EXPECT_NEAR(state.sensors[0].roll_rot,
              roll_sig.GetValue().value() / kDegreesPerRot, 1e-5);
  EXPECT_FALSE(state.sensors[0].detected);
  EXPECT_LT(state.sensors[0].position_age_us, c.command_timeout_us);
  EXPECT_LT(state.sensors[0].velocity_age_us, c.command_timeout_us);
}

// REQ-DEV-47, REQ-SAFE-24
TEST_F(PhoenixBackendWave2, CanRangeConfigSimReadbackAndResetRecovery) {
  EnabledDs ds;
  hw::Config c;
  // High status_hz must not fail CANrange's [5..50 Hz] ToFParams validation.
  c.status_hz = 250.0;
  hw::SensorConfig range{20, "intake_range", hw::SensorKind::kCANrange, 53,
                         "rio"};
  range.proximity_threshold_m = 0.45;
  range.proximity_hysteresis_m = 0.03;
  range.min_signal_strength = 3000.0;
  range.fov_center_x_deg = 2.0;
  range.fov_center_y_deg = -1.5;
  range.fov_range_x_deg = 20.0;
  range.fov_range_y_deg = 18.0;
  c.sensors.push_back(range);

  CapturedConsole console;
  PhoenixBackend backend(true, &console.log);
  ConfigureReady(backend, c);

  ph::hardware::CANrange observer(53, ph::CANBus{"rio"});
  ph::configs::CANrangeConfiguration applied;
  ASSERT_TRUE(AwaitAnswer([&] {
                return observer.GetConfigurator().Refresh(applied);
              }).IsOK());
  EXPECT_EQ(applied.ToFParams.UpdateMode,
            ph::signals::UpdateModeValue::ShortRange100Hz);
  EXPECT_NEAR(applied.ProximityParams.ProximityThreshold.value(), 0.45, 1e-3);
  EXPECT_NEAR(applied.ProximityParams.ProximityHysteresis.value(), 0.03, 1e-3);
  EXPECT_NEAR(
      applied.ProximityParams.MinSignalStrengthForValidMeasurement.value(),
      3000.0, 1e-1);
  EXPECT_NEAR(applied.FovParams.FOVCenterX.value(), 2.0, 1e-2);
  EXPECT_NEAR(applied.FovParams.FOVCenterY.value(), -1.5, 1e-2);
  EXPECT_NEAR(applied.FovParams.FOVRangeX.value(), 20.0, 1e-2);
  EXPECT_NEAR(applied.FovParams.FOVRangeY.value(), 18.0, 1e-2);

  // Near distance -> detected = true; far distance -> detected = false.
  observer.GetSimState().SetDistance(0.25_m);
  hw::State state{};
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    return state.sensors[0].valid &&
           std::abs(state.sensors[0].position_rot - 0.25) < 0.02 &&
           state.sensors[0].detected;
  }));
  EXPECT_TRUE(std::isfinite(state.sensors[0].velocity_rps));
  EXPECT_TRUE(std::isfinite(state.sensors[0].pitch_rot));
  EXPECT_EQ(state.sensors[0].roll_rot, 0.0);
  EXPECT_LT(state.sensors[0].position_age_us, c.command_timeout_us);
  EXPECT_LT(state.sensors[0].velocity_age_us, c.command_timeout_us);

  observer.GetSimState().SetDistance(1.25_m);
  ASSERT_TRUE(ReadUntil(backend, state, [&] {
    return state.sensors[0].valid &&
           std::abs(state.sensors[0].position_rot - 1.25) < 0.02 &&
           !state.sensors[0].detected;
  }));

  // Reset detection and config restore for CANrange.
  bool fire_reset = true;
  SetResetPoller(backend, [&](ph::hardware::ParentDevice& dev) {
    if (fire_reset && &dev == &SensorRange(backend, 0)) {
      fire_reset = false;
      return true;
    }
    return false;
  });
  std::vector<uint16_t> reset_ids;
  ASSERT_TRUE(backend.PollDeviceResets(reset_ids));
  ASSERT_EQ(reset_ids.size(), 1u);
  EXPECT_EQ(reset_ids[0], 20u);
  console.log.Flush(1'000'000);
  EXPECT_TRUE(console.ContainsAll(
      {"[phoenix] device reset detected: sensor intake_range"}));

  // Mutate CANrange config on the simulated device, then verify restore
  // re-applies our configured ProximityThreshold.
  ph::configs::CANrangeConfiguration altered;
  altered.ProximityParams.ProximityThreshold = 2.0_m;
  ASSERT_TRUE(AwaitAnswer([&] {
                return observer.GetConfigurator().Apply(altered);
              }).IsOK());
  backend.BeginRestoreAfterReset(reset_ids);
  ASSERT_EQ(FinishRestore(backend), hw::Backend::RestoreStatus::kDone);
  EXPECT_TRUE(backend.UnavailableDevices().empty());
  ph::configs::CANrangeConfiguration restored;
  ASSERT_TRUE(AwaitAnswer([&] {
                return observer.GetConfigurator().Refresh(restored);
              }).IsOK());
  EXPECT_NEAR(restored.ProximityParams.ProximityThreshold.value(), 0.45, 1e-3);
}

// REQ-SAFE-03, REQ-SAFE-24
TEST_F(PhoenixBackendWave2, CandleConfigApplyOutputsAtomicNeutralAndRecovery) {
  EnabledDs ds;
  hw::Config c;
  c.digital_outputs.push_back(hw::DigitalOutputConfig{1, "solenoid", 0});
  c.pwm_outputs.push_back(hw::PwmConfig{2, "servo", 0});
  c.leds.push_back(hw::LedConfig{30, "status_led", 55, "rio",
                                 hw::LedStripType::kRgbw, 0.75, 24});

  CapturedConsole console;
  PhoenixBackend backend(true, &console.log);
  ConfigureReady(backend, c);

  // Verify CANdle configuration via observer.
  ph::hardware::CANdle observer(55, ph::CANBus{"rio"});
  ph::configs::CANdleConfiguration applied;
  ASSERT_TRUE(AwaitAnswer([&] {
                return observer.GetConfigurator().Refresh(applied);
              }).IsOK());
  EXPECT_EQ(applied.LED.StripType, ph::signals::StripTypeValue::RGBW);
  EXPECT_NEAR(applied.LED.BrightnessScalar.value(), 0.75, 1e-3);
  EXPECT_EQ(applied.LED.LossOfSignalBehavior,
            ph::signals::LossOfSignalBehaviorValue::DisableLEDs);

  // Read populates LedSample validity.
  hw::State state{};
  EXPECT_TRUE(backend.Read(state));
  EXPECT_EQ(state.leds[0].id, 30u);
  EXPECT_TRUE(state.leds[0].valid);

  // Exercise all 7 LedMode values.
  const std::array<hw::DigitalOutputRequest, 1> dio_on{{1, true}};
  const std::array<hw::PwmRequest, 1> pwm_on{{2, hw::PwmMode::kPulse, 0.5}};
  const auto apply_led = [&](const hw::LedRequest& req) {
    ASSERT_TRUE(backend.ApplyOutputs(dio_on, pwm_on, std::array{req}));
  };

  const hw::LedRequest solid_req{
      30, hw::LedMode::kSolid, 200, 100, 50, 20, 8, 16, 0.0f, 255};
  apply_led(solid_req);
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "SolidColor");

  // Change-tracking: mutating the device directly and re-sending the identical
  // LedRequest skips CAN traffic; changing the request sends again.
  ASSERT_TRUE(
      LedDevice(backend, 0).SetControl(ph::controls::EmptyAnimation{0}).IsOK());
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "EmptyAnimation");
  apply_led(solid_req);
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "EmptyAnimation");

  apply_led(
      hw::LedRequest{30, hw::LedMode::kStrobe, 255, 0, 0, 0, 0, 0, 8.0f, 255});
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "StrobeAnimation");

  apply_led(
      hw::LedRequest{30, hw::LedMode::kRainbow, 0, 0, 0, 0, 0, 32, 60.0f, 200});
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "RainbowAnimation");

  apply_led(hw::LedRequest{30, hw::LedMode::kSingleFade, 0, 255, 0, 0, 0, 8,
                           50.0f, 255});
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "SingleFadeAnimation");

  apply_led(hw::LedRequest{30, hw::LedMode::kLarson, 0, 0, 255, 0, 8, 24, 30.0f,
                           255});
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "LarsonAnimation");

  apply_led(hw::LedRequest{30, hw::LedMode::kColorFlow, 255, 255, 0, 0, 0, 0,
                           20.0f, 128});
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "ColorFlowAnimation");

  // Explicit kOff clears animation slot 0 and blanks the strip.
  apply_led(hw::LedRequest{30, hw::LedMode::kOff});
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "SolidColor");
  EXPECT_EQ(AppliedControlInfo(LedDevice(backend, 0)).at("Color"),
            "RGBW(0, 0, 0, 0)");

  // Out-of-bounds strip range and non-finite rate fail closed to kOff.
  apply_led(hw::LedRequest{30, hw::LedMode::kColorFlow, 255, 255, 0, 0, 0, 0,
                           20.0f, 128});
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "ColorFlowAnimation");
  apply_led(hw::LedRequest{30, hw::LedMode::kStrobe, 255, 0, 0, 0, 0, 0,
                           std::numeric_limits<float>::quiet_NaN(), 255});
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "SolidColor");
  EXPECT_EQ(AppliedControlInfo(LedDevice(backend, 0)).at("Color"),
            "RGBW(0, 0, 0, 0)");

  // Restore ColorFlowAnimation before verifying atomic mismatch refusal.
  apply_led(hw::LedRequest{30, hw::LedMode::kColorFlow, 255, 255, 0, 0, 0, 0,
                           20.0f, 128});
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "ColorFlowAnimation");

  // Atomic mismatch refusal: mismatched leds span size must return false
  // BEFORE mutating DIO, PWM, or LED.
  hw::State before_mismatch{};
  ASSERT_TRUE(backend.Read(before_mismatch));
  const std::array<hw::DigitalOutputRequest, 1> dio_off{{1, false}};
  const std::array<hw::PwmRequest, 1> pwm_off{{2, hw::PwmMode::kOff, 0.0}};
  const std::array<hw::LedRequest, 2> two_leds{hw::LedRequest{30},
                                               hw::LedRequest{31}};
  EXPECT_FALSE(backend.ApplyOutputs(dio_off, pwm_off, {}));
  EXPECT_FALSE(backend.ApplyOutputs(dio_off, pwm_off, two_leds));
  hw::State after_mismatch{};
  ASSERT_TRUE(backend.Read(after_mismatch));
  EXPECT_TRUE(after_mismatch.digital_outputs[0].value);
  EXPECT_EQ(after_mismatch.pwm_outputs[0].output,
            before_mismatch.pwm_outputs[0].output);
  EXPECT_NEAR(after_mismatch.pwm_outputs[0].output, 0.5, 0.01);
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "ColorFlowAnimation");

  // Neutral() turns CANdle off (SolidColor black after EmptyAnimation(0)).
  backend.Neutral();
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "SolidColor");
  EXPECT_EQ(AppliedControlInfo(LedDevice(backend, 0)).at("Color"),
            "RGBW(0, 0, 0, 0)");

  // WatchdogNeutral() also turns CANdle off directly from an active animation.
  apply_led(
      hw::LedRequest{30, hw::LedMode::kRainbow, 0, 0, 0, 0, 0, 0, 100.0f, 255});
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "RainbowAnimation");
  EXPECT_TRUE(backend.WatchdogNeutral());
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "SolidColor");
  EXPECT_EQ(AppliedControlInfo(LedDevice(backend, 0)).at("Color"),
            "RGBW(0, 0, 0, 0)");

  // Reset detection + recovery clears applied_leds_ cache and re-applies
  // config.
  apply_led(solid_req);
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "SolidColor");

  bool fire_reset = true;
  SetResetPoller(backend, [&](ph::hardware::ParentDevice& dev) {
    if (fire_reset && &dev == &LedDevice(backend, 0)) {
      fire_reset = false;
      return true;
    }
    return false;
  });
  std::vector<uint16_t> reset_ids;
  ASSERT_TRUE(backend.PollDeviceResets(reset_ids));
  ASSERT_EQ(reset_ids.size(), 1u);
  EXPECT_EQ(reset_ids[0], 30u);
  console.log.Flush(1'000'000);
  EXPECT_TRUE(
      console.ContainsAll({"[phoenix] device reset detected: led status_led"}));

  ph::configs::CANdleConfiguration altered;
  altered.LED.BrightnessScalar = 0.25;
  ASSERT_TRUE(AwaitAnswer([&] {
                return observer.GetConfigurator().Apply(altered);
              }).IsOK());

  backend.BeginRestoreAfterReset(reset_ids);
  hw::State during{};
  backend.Read(during);
  EXPECT_FALSE(during.leds[0].valid);
  ASSERT_EQ(FinishRestore(backend), hw::Backend::RestoreStatus::kDone);
  EXPECT_TRUE(backend.UnavailableDevices().empty());
  hw::State after{};
  backend.Read(after);
  EXPECT_TRUE(after.leds[0].valid);

  ph::configs::CANdleConfiguration restored;
  ASSERT_TRUE(AwaitAnswer([&] {
                return observer.GetConfigurator().Refresh(restored);
              }).IsOK());
  EXPECT_NEAR(restored.LED.BrightnessScalar.value(), 0.75, 1e-3);

  // Because BeginRestoreAfterReset cleared the applied_leds_ cache, re-sending
  // the exact same solid_req after recovery DOES re-send it to the CANdle.
  ASSERT_TRUE(
      LedDevice(backend, 0).SetControl(ph::controls::EmptyAnimation{0}).IsOK());
  apply_led(solid_req);
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "SolidColor");
}

// REQ-CONTRACT-02, REQ-SAFE-24
TEST_F(PhoenixBackendWave2, FullCapacityTwentyMotorsAndTwoLeds) {
  EnabledDs ds;
  hw::Config c;
  // 16 TalonFX (CAN 14..29) + 4 TalonFXS (CAN 43..46) = 20 motors (kMaxMotors),
  // exercising raised ceilings (80 A supply, 160 A stator, 130 rps velocity).
  for (std::size_t i = 0; i < hw::kMaxMotors; ++i) {
    const uint16_t id = static_cast<uint16_t>(100 + i);
    const std::string name = "m_" + std::to_string(i);
    const int can_id =
        (i < 16) ? static_cast<int>(14 + i) : static_cast<int>(43 + (i - 16));
    hw::MotorConfig m = (i < 16)
                            ? BaseMotor(id, name.c_str(), can_id)
                            : BaseFxsMotor(id, name.c_str(), can_id,
                                           hw::MotorArrangement::kMinionJst);
    m.supply_limit_a = hw::kCeilingMaxSupplyCurrentA;
    m.stator_limit_a = hw::kCeilingMaxStatorCurrentA;
    m.max_velocity_rps = hw::kCeilingMaxVelocityRps;
    c.motors.push_back(m);
  }
  c.sensors.push_back(
      hw::SensorConfig{200, "imu_full", hw::SensorKind::kPigeon2, 52, "rio"});
  c.sensors.push_back(hw::SensorConfig{201, "range_full",
                                       hw::SensorKind::kCANrange, 53, "rio"});
  for (std::size_t i = 0; i < hw::kMaxLeds; ++i) {
    const uint16_t id = static_cast<uint16_t>(300 + i);
    const std::string name = "led_" + std::to_string(i);
    c.leds.push_back(hw::LedConfig{id, name.c_str(), static_cast<int>(55 + i),
                                   "rio", hw::LedStripType::kGrb, 1.0, 16});
  }
  ASSERT_NO_THROW(hw::Validate(c));
  ASSERT_TRUE(hw::CheckCeilings(c).ok);

  PhoenixBackend backend(true);
  ConfigureReady(backend, c);

  // Preallocated capacity covers kMaxMotors + kMaxSensors + kMaxLeds without
  // reallocating unavailable_ or restoring_ids_ on the loop thread.
  constexpr std::size_t kFullBudget =
      hw::kMaxMotors + hw::kMaxSensors + hw::kMaxLeds;
  EXPECT_GE(UnavailableCapacity(backend), kFullBudget);
  EXPECT_GE(RestoringIdsCapacity(backend), kFullBudget);
  const uint16_t* unavailable_before = UnavailableData(backend);

  hw::State state{};
  ASSERT_TRUE(backend.Read(state));
  for (std::size_t i = 0; i < hw::kMaxMotors; ++i) {
    EXPECT_TRUE(state.motors[i].valid) << "motor " << i;
  }
  EXPECT_TRUE(state.sensors[0].valid);
  EXPECT_TRUE(state.sensors[1].valid);
  for (std::size_t i = 0; i < hw::kMaxLeds; ++i) {
    EXPECT_EQ(state.leds[i].id, c.leds[i].id);
    EXPECT_TRUE(state.leds[i].valid) << "led " << i;
  }

  std::array<hw::MotorRequest, hw::kMaxMotors> motor_reqs{};
  for (std::size_t i = 0; i < hw::kMaxMotors; ++i) {
    motor_reqs[i] =
        hw::MotorRequest{c.motors[i].id, hw::Mode::kVoltage, 0, 2.0, 0.0};
  }
  std::array<hw::LedRequest, hw::kMaxLeds> led_reqs{
      hw::LedRequest{300, hw::LedMode::kSolid, 0, 255, 0, 0, 0, 0, 0.0f, 255},
      hw::LedRequest{301, hw::LedMode::kStrobe, 0, 0, 255, 0, 0, 0, 4.0f, 255},
  };
  ASSERT_TRUE(backend.Apply(motor_reqs));
  ASSERT_TRUE(backend.ApplyOutputs({}, {}, led_reqs));
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 0)), "SolidColor");
  EXPECT_EQ(AppliedControlName(LedDevice(backend, 1)), "StrobeAnimation");

  // Resetting all 20 motors + 2 sensors + 2 LEDs at once does not reallocate.
  SetResetPoller(backend, [](ph::hardware::ParentDevice&) { return true; });
  std::vector<uint16_t> resets;
  ASSERT_TRUE(backend.PollDeviceResets(resets));
  EXPECT_EQ(resets.size(), hw::kMaxMotors + 2 + hw::kMaxLeds);
  SetResetPoller(backend, nullptr);
  backend.BeginRestoreAfterReset(resets);
  EXPECT_EQ(UnavailableData(backend), unavailable_before);
  ASSERT_EQ(FinishRestore(backend), hw::Backend::RestoreStatus::kDone);
  EXPECT_TRUE(backend.UnavailableDevices().empty());

  backend.Neutral();
  for (std::size_t i = 0; i < hw::kMaxLeds; ++i) {
    EXPECT_EQ(AppliedControlName(LedDevice(backend, i)), "SolidColor");
    EXPECT_EQ(AppliedControlInfo(LedDevice(backend, i)).at("Color"),
              "RGBW(0, 0, 0, 0)");
  }
}
