// 1:1 differential parity test between `frc::trajectory::SwerveDynamicModel`
// and `talos::hardware::sim::PhysicsSimBackend::StepChassisDynamic`:
//   1. Peak forward acceleration from rest (traction-limited ~10.8 m/s^2, plus
//      zero wheel slip when commanded <= f_trac).
//   2. Peak forward acceleration at high speed (3.5 m/s: back-EMF + supply
//      limit + battery sag, strictly below low-speed acceleration).
//   3. Peak braking deceleration from 3.5 m/s (strongly asymmetric vs forward
//      acceleration at 3.5 m/s).
//   4. Coupled linear + angular acceleration (friction circle tradeoff).
//   5. Sagged battery bus voltage under full 4-motor load.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <string>
#include <vector>

#include "frc/trajectory/swerve_dynamics.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/sim_physics.h"

namespace frc::simulation {
namespace {

using frc::trajectory::ChassisAccel;
using frc::trajectory::DriveMotorSpec;
using frc::trajectory::SwerveDynamicModel;
using talos::hardware::Config;
using talos::hardware::Mode;
using talos::hardware::MotorConfig;
using talos::hardware::MotorRequest;
using talos::hardware::MotorType;
using talos::hardware::SensorKind;
using talos::hardware::State;
using talos::hardware::sim::BatteryModel;
using talos::hardware::sim::ChassisDynamics;
using talos::hardware::sim::MechanismSpec;
using talos::hardware::sim::MotorModelFor;
using talos::hardware::sim::PhysicsSimBackend;

constexpr double kTau = 2.0 * std::numbers::pi;
constexpr double kGearRatio = 6.75;
constexpr double kStatorLimitA = 80.0;
constexpr double kSupplyLimitA = 40.0;
constexpr double kWheelRadiusM = 0.0508;
constexpr double kMassKg = 60.0;
constexpr double kMoiKgM2 = 6.0;
constexpr double kTractionMu = 1.1;
constexpr double kNominalV = 12.6;
constexpr double kInternalOhm = 0.018;
constexpr double kBaseCurrentA = 4.0;
constexpr double kBrownoutV = 6.75;

Config MakeParityHardwareConfig() {
  Config cfg;
  cfg.commissioned = true;
  cfg.command_timeout_us = 100000;
  const std::array<const char*, 4> names{"front_left", "front_right",
                                         "back_left", "back_right"};
  for (std::size_t i = 0; i < names.size(); ++i) {
    MotorConfig drive;
    drive.id = static_cast<uint16_t>(2 * i + 1);
    drive.name = std::string(names[i]) + "_drive";
    drive.can_id = static_cast<int>(2 * i + 1);
    drive.bus = "can_s2";
    drive.motor_type.value = MotorType::kKrakenX60;
    drive.sensor_to_mechanism_ratio = kGearRatio;
    drive.stator_limit_a = kStatorLimitA;
    drive.supply_limit_a = kSupplyLimitA;
    drive.max_torque_current_a = kStatorLimitA;
    drive.max_voltage = 12.0;

    MotorConfig steer;
    steer.id = static_cast<uint16_t>(2 * i + 2);
    steer.name = std::string(names[i]) + "_steer";
    steer.can_id = static_cast<int>(2 * i + 2);
    steer.bus = "can_s2";
    steer.motor_type.value = MotorType::kKrakenX60;
    steer.continuous_wrap = true;
    steer.slots[0].p = 20.0;
    steer.slots[0].d = 0.2;
    steer.stator_limit_a = 80.0;
    steer.supply_limit_a = 80.0;
    steer.max_voltage = 12.0;

    cfg.motors.push_back(drive);
    cfg.motors.push_back(steer);
  }
  cfg.sensors.push_back({20, "imu", SensorKind::kPigeon2, 30, "can_s2"});
  return cfg;
}

SwerveDynamicModel MakeParityDynamicModel() {
  SwerveDynamicModel m;
  m.mass_kg = kMassKg;
  m.moment_of_inertia_kg_m2 = kMoiKgM2;
  m.traction_coefficient = kTractionMu;
  m.traction_margin = 1.0;
  m.module_count = 4;
  m.modules = {{
      {0.30, 0.30, kWheelRadiusM},
      {0.30, -0.30, kWheelRadiusM},
      {-0.30, 0.30, kWheelRadiusM},
      {-0.30, -0.30, kWheelRadiusM},
  }};
  m.drive_motor = DriveMotorSpec::KrakenX60(kGearRatio, kStatorLimitA,
                                            kSupplyLimitA, 12.0, 0.0);
  m.battery = {kNominalV, kInternalOhm, kBaseCurrentA, kBrownoutV};
  m.Validate();
  return m;
}

void StepBackend(PhysicsSimBackend& backend, State& s, uint64_t& now_us,
                 uint64_t step_us, int steps) {
  for (int i = 0; i < steps; ++i) {
    now_us += step_us;
    s.sample_time_us = now_us;
    backend.Read(s);
  }
}

void InitBackend(PhysicsSimBackend& backend, State& s, uint64_t& now_us) {
  backend.SetChassisDynamics({.mass_kg = kMassKg,
                              .moment_of_inertia_kg_m2 = kMoiKgM2,
                              .traction_coefficient = kTractionMu});
  backend.SetBatteryModel({.nominal_voltage_v = kNominalV,
                           .internal_resistance_ohm = kInternalOhm,
                           .base_current_a = kBaseCurrentA,
                           .brownout_voltage_v = kBrownoutV});
  ASSERT_TRUE(backend.Configure(MakeParityHardwareConfig()));
  StepBackend(backend, s, now_us, 5000, 1);  // initial tick (dt = 0)
}

// REQ-DEV-15
// Guards: SwerveDynamicModel matches PhysicsSimBackend::StepChassisDynamic to
// within 5% across traction-limited launch from rest (and zero slip below
// f_trac), high-speed forward acceleration (3.5 m/s), asymmetric high-speed
// braking from 3.5 m/s, coupled linear+angular friction-circle tradeoff, and
// sagged battery bus voltage under full 4-motor load.
TEST(SwerveDynamicsParityTest, MatchesPhysicsSimBackendAcrossAllRegimes) {
  const SwerveDynamicModel model = MakeParityDynamicModel();
  constexpr double kStepS = 0.005;
  constexpr uint64_t kStepUs = 5000;

  // 1a. Peak forward acceleration from rest: traction-limited (~10.79 m/s^2).
  double sim_accel_rest = 0.0;
  {
    PhysicsSimBackend backend;
    State s{};
    uint64_t now_us = 0;
    InitBackend(backend, s, now_us);

    std::array<MotorRequest, 8> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, 12.0,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        0.0, 0.0};
    }
    ASSERT_TRUE(backend.Apply(cmd));
    const double vx0 = backend.truth().vx_mps;
    StepBackend(backend, s, now_us, kStepUs, 4);  // 20 ms
    sim_accel_rest = (backend.truth().vx_mps - vx0) / (4.0 * kStepS);

    const ChassisAccel pred =
        model.ProjectAccelerationField(0.0, 0.0, 0.0, 0.0, 20.0, 0.0, 0.0);
    EXPECT_NEAR(pred.ax_mps2, 10.787, 0.05);
    EXPECT_NEAR(sim_accel_rest, pred.ax_mps2, 0.05 * pred.ax_mps2);
  }

  // 1b. Zero wheel slip when commanded below traction limit (f_cmd <= f_trac).
  {
    PhysicsSimBackend backend;
    State s{};
    uint64_t now_us = 0;
    InitBackend(backend, s, now_us);

    const double target_f_n = 0.90 * model.max_tire_force_per_module_n();
    const double target_i_a = (target_f_n * kWheelRadiusM / kGearRatio) /
                              model.drive_motor.torque_constant_nm_per_a();
    const double cmd_v = target_i_a * model.drive_motor.resistance_ohm();
    std::array<MotorRequest, 8> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, cmd_v,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        0.0, 0.0};
    }
    ASSERT_TRUE(backend.Apply(cmd));
    StepBackend(backend, s, now_us, kStepUs, 2);  // 10 ms
    const double ground_vx = backend.truth().vx_mps;
    const double enc_vx = s.motors[0].velocity_rps * kTau * kWheelRadiusM;
    EXPECT_GT(ground_vx, 0.05);
    EXPECT_NEAR(enc_vx, ground_vx, 1e-4);
  }

  // 2 & 5. High-speed forward acceleration at 3.5 m/s (back-EMF + supply limit
  // + battery sag) and sagged bus voltage parity.
  double sim_accel_35 = 0.0;
  double vx_at_35 = 0.0;
  {
    PhysicsSimBackend backend;
    State s{};
    uint64_t now_us = 0;
    InitBackend(backend, s, now_us);

    // Accelerate at full throttle until reaching ~3.5 m/s.
    std::array<MotorRequest, 8> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, 12.0,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        0.0, 0.0};
    }
    ASSERT_TRUE(backend.Apply(cmd));
    for (int step = 0; step < 400 && backend.truth().vx_mps < 3.5; ++step) {
      StepBackend(backend, s, now_us, kStepUs, 1);
    }
    ASSERT_GE(backend.truth().vx_mps, 3.45);
    // Let wheel re-adhere cleanly if it slipped during low-speed launch.
    const double v_before = backend.truth().vx_mps;
    StepBackend(backend, s, now_us, kStepUs, 1);
    const double v_after = backend.truth().vx_mps;
    sim_accel_35 = (v_after - v_before) / kStepS;
    vx_at_35 = 0.5 * (v_before + v_after);
    const double sim_bus_v = s.health.battery_v;

    double pred_bus_v = 0.0;
    const ChassisAccel pred = model.ProjectAccelerationField(
        0.0, vx_at_35, 0.0, 0.0, 20.0, 0.0, 0.0, 0.0, &pred_bus_v);

    // High-speed forward accel is strictly lower than rest launch accel and
    // agrees within 5%.
    EXPECT_LT(sim_accel_35, 0.6 * sim_accel_rest);
    EXPECT_GT(pred.ax_mps2, 0.5);
    EXPECT_NEAR(sim_accel_35, pred.ax_mps2, 0.05 * pred.ax_mps2);

    // Battery sag voltage under full 4-motor load matches within 5% (typically
    // < 0.2%).
    EXPECT_LT(sim_bus_v, kNominalV - 1.5);
    EXPECT_NEAR(pred_bus_v, sim_bus_v, 0.05 * sim_bus_v);
    EXPECT_NEAR(
        model.PredictSupplyVoltageBody(vx_at_35, 0.0, 0.0, 20.0, 0.0, 0.0),
        sim_bus_v, 0.05 * sim_bus_v);
  }

  // 3. Peak braking deceleration from 3.5 m/s (strongly asymmetric vs forward
  // acceleration at 3.5 m/s).
  {
    PhysicsSimBackend backend;
    State s{};
    uint64_t now_us = 0;
    InitBackend(backend, s, now_us);

    std::array<MotorRequest, 8> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, 12.0,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        0.0, 0.0};
    }
    ASSERT_TRUE(backend.Apply(cmd));
    for (int step = 0; step < 400 && backend.truth().vx_mps < 3.5; ++step) {
      StepBackend(backend, s, now_us, kStepUs, 1);
    }
    ASSERT_GE(backend.truth().vx_mps, 3.45);

    // Command full reverse voltage (-12 V) for braking.
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i].demand = -12.0;
    }
    ASSERT_TRUE(backend.Apply(cmd));
    const double v_before = backend.truth().vx_mps;
    StepBackend(backend, s, now_us, kStepUs, 2);  // 10 ms
    const double v_after = backend.truth().vx_mps;
    const double sim_brake_ax = (v_after - v_before) / (2.0 * kStepS);
    const double v_mid = 0.5 * (v_before + v_after);

    const ChassisAccel pred_brake =
        model.ProjectAccelerationField(0.0, v_mid, 0.0, 0.0, -20.0, 0.0, 0.0);

    // Braking magnitude is substantially larger than forward acceleration at
    // 3.5 m/s (asymmetric due to supply limit + back-EMF) and matches model
    // within 5%.
    EXPECT_LT(sim_brake_ax, -1.75 * sim_accel_35);
    EXPECT_NEAR(sim_brake_ax, pred_brake.ax_mps2,
                0.05 * std::abs(pred_brake.ax_mps2));
  }

  // 4. Coupled linear + angular acceleration: friction circle trades off
  // linear and angular acceleration identically in sim and model.
  // Align wheel headings with patch acceleration (alpha / ax == 1 / r_eff)
  // while requesting a combined wrench where outer modules hit the tire
  // friction circle and inner modules stay unsaturated, so both sim and model
  // evaluate the exact same wheel-heading force decomposition.
  {
    PhysicsSimBackend backend;
    State s{};
    uint64_t now_us = 0;
    InitBackend(backend, s, now_us);

    // Choose (ax, alpha) so the wheel angle for zero lateral scrub matches the
    // A^+ force direction on all 4 corners: for a symmetric square (±0.3, ±0.3)
    // with m=60, I=6, spin wheels to pure-twist tangent angles and spin up to
    // a combined moving turn (vx, omega), then apply coupled (ax, alpha).
    constexpr double kReqAx = 8.0;
    constexpr double kReqAlpha = 12.0;
    const double fx_req = kMassKg * kReqAx;
    const double tau_req = kMoiKgM2 * kReqAlpha;
    const double sum_r2 = 4.0 * (0.30 * 0.30 + 0.30 * 0.30);

    // First check pure coupled wrench parity using exact per-module torque
    // current commands on a symmetric layout whose default MOI = m*mean(r^2)
    // makes patch-acceleration angle identical to force angle (zero scrub).
    PhysicsSimBackend coupled_backend;
    coupled_backend.SetChassisDynamics(
        {.mass_kg = kMassKg,
         .moment_of_inertia_kg_m2 = 0.0,  // default m * mean(r^2) = 10.8
         .traction_coefficient = kTractionMu});
    coupled_backend.SetBatteryModel({.nominal_voltage_v = kNominalV,
                                     .internal_resistance_ohm = kInternalOhm,
                                     .base_current_a = kBaseCurrentA,
                                     .brownout_voltage_v = kBrownoutV});
    ASSERT_TRUE(coupled_backend.Configure(MakeParityHardwareConfig()));
    State cs{};
    uint64_t c_us = 0;
    StepBackend(coupled_backend, cs, c_us, 5000, 1);

    SwerveDynamicModel coupled_model = model;
    coupled_model.moment_of_inertia_kg_m2 = 0.0;
    coupled_model.Validate();
    const double moi_default = coupled_model.effective_moi_kg_m2();
    const double tau_default = moi_default * kReqAlpha;

    std::array<MotorRequest, 8> cmd{};
    std::array<double, 4> wheel_amps{};
    for (std::size_t i = 0; i < 4; ++i) {
      const double mx = coupled_model.modules[i].x_m;
      const double my = coupled_model.modules[i].y_m;
      const double fxi = fx_req / 4.0 - my * (tau_default / sum_r2);
      const double fyi = mx * (tau_default / sum_r2);
      const double f_mag = std::hypot(fxi, fyi);
      wheel_amps[i] = (f_mag * kWheelRadiusM / kGearRatio) /
                      coupled_model.drive_motor.torque_constant_nm_per_a();
      const double wheel_dir_rot = std::atan2(fyi, fxi) / kTau;
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kNeutral, 0, 0.0,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        wheel_dir_rot, 0.0};
    }
    ASSERT_TRUE(coupled_backend.Apply(cmd));
    StepBackend(coupled_backend, cs, c_us, kStepUs, 100);

    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kTorqueCurrent, 0,
                    wheel_amps[i], 0.0};
    }
    ASSERT_TRUE(coupled_backend.Apply(cmd));
    const double vx0 = coupled_backend.truth().vx_mps;
    const double om0 = coupled_backend.truth().omega_radps;
    constexpr uint64_t kShortUs = 2000;
    StepBackend(coupled_backend, cs, c_us, kShortUs, 1);
    const double sim_ax = (coupled_backend.truth().vx_mps - vx0) / 0.002;
    const double sim_alpha =
        (coupled_backend.truth().omega_radps - om0) / 0.002;

    const ChassisAccel pred = coupled_model.ProjectAccelerationField(
        0.0, 0.0, 0.0, 0.0, kReqAx, 0.0, kReqAlpha);

    // Both linear and angular acceleration are strictly below their uncoupled
    // traction peaks due to friction-circle sharing, and match sim within 5%.
    EXPECT_LT(sim_ax, 0.85 * sim_accel_rest);
    EXPECT_GT(sim_ax, 3.0);
    EXPECT_GT(sim_alpha, 5.0);
    EXPECT_NEAR(sim_ax, pred.ax_mps2, 0.05 * pred.ax_mps2);
    EXPECT_NEAR(sim_alpha, pred.alpha_radps2, 0.05 * pred.alpha_radps2);

    // Also verify explicit MOI = 6.0 scales angular acceleration proportionally
    // in both PhysicsSimBackend and SwerveDynamicModel (pure spin at rest).
    (void)tau_req;
    const std::array<double, 4> spin_angles{0.375, 0.125, -0.375, -0.125};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kNeutral, 0, 0.0,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        spin_angles[i], 0.0};
    }
    ASSERT_TRUE(backend.Apply(cmd));
    StepBackend(backend, s, now_us, kStepUs, 100);
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, 12.0,
                    0.0};
    }
    ASSERT_TRUE(backend.Apply(cmd));
    const double spin_om0 = backend.truth().omega_radps;
    StepBackend(backend, s, now_us, kShortUs, 2);
    const double sim_spin_alpha =
        (backend.truth().omega_radps - spin_om0) / 0.004;
    const ChassisAccel pred_spin =
        model.ProjectAccelerationField(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 100.0);
    EXPECT_NEAR(sim_spin_alpha, pred_spin.alpha_radps2,
                0.05 * pred_spin.alpha_radps2);
  }
}

// REQ-DEV-15
// Guards: With quasi-static weight transfer (`cg_height_m = 0.25` on 60 kg,
// +-0.30 m stance, mu = 1.1), SwerveDynamicModel matches PhysicsSimBackend's
// ~68% front-axle unloading at 8 m/s^2, early front-wheel slip threshold around
// ~5.63 m/s^2, and equal-effort launch acceleration within 5%.
TEST(SwerveDynamicsParityTest,
     QuasiStaticWeightTransferMatchesPhysicsSimBackend) {
  constexpr double kCgHeight = 0.25;
  constexpr double kStepS = 0.005;
  constexpr uint64_t kStepUs = 5000;

  SwerveDynamicModel model = MakeParityDynamicModel();
  model.cg_height_m = kCgHeight;
  model.drive_motor =
      DriveMotorSpec::KrakenX60(kGearRatio, 55.0, 400.0, 12.0, 0.0);
  model.battery.internal_resistance_ohm = 0.0;
  model.Validate();

  // 1. Front normal-force unloading at 8 m/s^2 is ~68% (147.1 N -> 47.1 N).
  const double static_f = model.max_tire_force_per_module_n();
  const double front_at_8 = model.max_tire_force_for_module_n(0, 8.0, 0.0);
  const double rear_at_8 = model.max_tire_force_for_module_n(2, 8.0, 0.0);
  EXPECT_NEAR(1.0 - front_at_8 / static_f, 0.680, 0.005);
  EXPECT_NEAR(rear_at_8 / static_f - 1.0, 0.680, 0.005);

  // 2. Equal-effort A^+ feasibility crosses the ~5.63 m/s^2 front slip onset.
  EXPECT_TRUE(model.IsAccelerationFeasibleBody(0.0, 0.0, 0.0, 5.4, 0.0, 0.0));
  EXPECT_FALSE(model.IsAccelerationFeasibleBody(0.0, 0.0, 0.0, 5.8, 0.0, 0.0));

  // 3. Equal-effort 55 A launch matches PhysicsSimBackend within 5%, strictly
  // below flat (cg_height_m = 0) launch acceleration.
  Config cfg = MakeParityHardwareConfig();
  for (std::size_t i = 0; i < 4; ++i) {
    cfg.motors[2 * i].stator_limit_a = 55.0;
    cfg.motors[2 * i].supply_limit_a = 400.0;
  }

  PhysicsSimBackend tall;
  tall.SetChassisDynamics({.mass_kg = kMassKg,
                           .moment_of_inertia_kg_m2 = kMoiKgM2,
                           .traction_coefficient = kTractionMu,
                           .cg_height_m = kCgHeight});
  tall.SetBatteryModel({.nominal_voltage_v = kNominalV,
                        .internal_resistance_ohm = 0.0,
                        .base_current_a = kBaseCurrentA,
                        .brownout_voltage_v = kBrownoutV});
  ASSERT_TRUE(tall.Configure(cfg));

  State s{};
  uint64_t now_us = 0;
  StepBackend(tall, s, now_us, kStepUs, 1);  // dt = 0
  std::array<MotorRequest, 8> cmd{};
  for (std::size_t i = 0; i < 4; ++i) {
    cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, 12.0,
                  0.0};
    cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0, 0.0,
                      0.0};
  }
  ASSERT_TRUE(tall.Apply(cmd));
  StepBackend(tall, s, now_us, kStepUs, 4);  // settle damped weight transfer
  const double v0 = tall.truth().vx_mps;
  StepBackend(tall, s, now_us, kStepUs, 4);  // measure steady launch accel
  const double sim_accel = (tall.truth().vx_mps - v0) / (4.0 * kStepS);
  const double v_mid = 0.5 * (v0 + tall.truth().vx_mps);

  // Model predicts equal-effort projected acceleration at 55 A stator (~9.44
  // m/s^2 requested).
  const ChassisAccel pred =
      model.ProjectAccelerationField(0.0, v_mid, 0.0, 0.0, 9.44, 0.0, 0.0);
  EXPECT_NEAR(sim_accel, pred.ax_mps2, 0.05 * pred.ax_mps2);
  EXPECT_LT(sim_accel, 7.6);
  EXPECT_GT(sim_accel, 6.2);

  // Front wheels slip (encoder > ground), rear wheels grip (encoder == ground).
  const double enc_fl = s.motors[0].velocity_rps * kTau * kWheelRadiusM;
  const double enc_rl = s.motors[4].velocity_rps * kTau * kWheelRadiusM;
  EXPECT_GT(enc_fl, tall.truth().vx_mps * 1.3);
  EXPECT_NEAR(enc_rl, tall.truth().vx_mps, 1e-3);
}

// REQ-DEV-15, REQ-DEV-26, REQ-DEV-53: Kraken FOC motor constants and reflected
// drive-wheel inertia (bound MechanismSpec in PhysicsSimBackend vs
// drive_wheel_inertia_kg_m2 in SwerveDynamicModel) agree across simulation and
// analytical model within 2%, with zero gripped wheel slip.
TEST(SwerveDynamicsParity, ReflectedDriveWheelInertiaAndFocParity) {
  // 1. Direct FOC factory parity with talOS/hardware/sim_models.h
  // MotorModelFor.
  {
    const auto sim_x60 = MotorModelFor(MotorType::kKrakenX60, /*foc=*/true);
    const auto dyn_x60 = DriveMotorSpec::KrakenX60Foc(kGearRatio);
    EXPECT_DOUBLE_EQ(dyn_x60.free_speed_rps_at_12v,
                     sim_x60.free_speed_rps_at_12v);
    EXPECT_DOUBLE_EQ(dyn_x60.stall_current_a_at_12v,
                     sim_x60.stall_current_a_at_12v);
    EXPECT_DOUBLE_EQ(dyn_x60.stall_torque_nm_at_12v,
                     sim_x60.stall_torque_nm_at_12v);
    EXPECT_DOUBLE_EQ(dyn_x60.free_current_a_at_12v,
                     sim_x60.free_current_a_at_12v);

    const auto sim_x44 = MotorModelFor(MotorType::kKrakenX44, /*foc=*/true);
    const auto dyn_x44 = DriveMotorSpec::KrakenX44Foc(kGearRatio);
    EXPECT_DOUBLE_EQ(dyn_x44.free_speed_rps_at_12v,
                     sim_x44.free_speed_rps_at_12v);
    EXPECT_DOUBLE_EQ(dyn_x44.stall_current_a_at_12v,
                     sim_x44.stall_current_a_at_12v);
    EXPECT_DOUBLE_EQ(dyn_x44.stall_torque_nm_at_12v,
                     sim_x44.stall_torque_nm_at_12v);
    EXPECT_DOUBLE_EQ(dyn_x44.free_current_a_at_12v,
                     sim_x44.free_current_a_at_12v);
  }

  // 2. Coupled reflected drive-wheel inertia parity during 60 A FOC launch.
  constexpr double kWheelInertiaKgM2 = 0.015;
  constexpr double kStatorLimitA = 60.0;
  constexpr uint64_t kStepUs = 5000;
  constexpr double kStepS = 0.005;
  Config cfg = MakeParityHardwareConfig();
  std::vector<MechanismSpec> drive_mechs;
  for (std::size_t i = 0; i < 4; ++i) {
    cfg.motors[2 * i].foc = true;
    cfg.motors[2 * i].stator_limit_a = kStatorLimitA;
    cfg.motors[2 * i].supply_limit_a = 400.0;
    drive_mechs.push_back(MechanismSpec{
        .motor = cfg.motors[2 * i].name.str(),
        .inertia_kg_m2 = kWheelInertiaKgM2,
    });
  }

  auto run_launch = [&](bool with_wheel_inertia) {
    PhysicsSimBackend backend;
    backend.SetChassisDynamics({.mass_kg = kMassKg,
                                .moment_of_inertia_kg_m2 = kMoiKgM2,
                                .traction_coefficient = 2.0});
    backend.SetBatteryModel({.nominal_voltage_v = kNominalV,
                             .internal_resistance_ohm = 0.0,
                             .base_current_a = kBaseCurrentA,
                             .brownout_voltage_v = kBrownoutV});
    if (with_wheel_inertia) {
      backend.SetMechanisms(drive_mechs);
    }
    EXPECT_TRUE(backend.Configure(cfg));
    State s{};
    uint64_t now_us = 0;
    StepBackend(backend, s, now_us, kStepUs, 1);  // dt = 0
    std::array<MotorRequest, 8> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, 12.0,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        0.0, 0.0};
    }
    EXPECT_TRUE(backend.Apply(cmd));
    StepBackend(backend, s, now_us, kStepUs, 6);  // 30 ms launch
    const double accel = backend.truth().vx_mps / (6.0 * kStepS);
    const double enc_mps = s.motors[0].velocity_rps * kTau * kWheelRadiusM;
    EXPECT_NEAR(enc_mps, backend.truth().vx_mps, 1e-4);
    return accel;
  };

  const double sim_no_jw = run_launch(/*with_wheel_inertia=*/false);
  const double sim_with_jw = run_launch(/*with_wheel_inertia=*/true);

  SwerveDynamicModel model = MakeParityDynamicModel();
  model.traction_coefficient = 2.0;
  model.drive_motor =
      DriveMotorSpec::KrakenX60Foc(kGearRatio, kStatorLimitA, 400.0, 12.0, 0.0);
  model.battery.internal_resistance_ohm = 0.0;
  model.drive_wheel_inertia_kg_m2 = kWheelInertiaKgM2;
  model.Validate();

  const ChassisAccel pred =
      model.ProjectAccelerationField(0.0, 0.0, 0.0, 0.0, 30.0, 0.0, 0.0);
  EXPECT_NEAR(sim_with_jw, pred.ax_mps2, 0.02 * pred.ax_mps2);
  const double reflected_mass_kg =
      4.0 * kWheelInertiaKgM2 / (kWheelRadiusM * kWheelRadiusM);
  EXPECT_NEAR(sim_with_jw / sim_no_jw, kMassKg / (kMassKg + reflected_mass_kg),
              0.02);
}

// REQ-DEV-15, REQ-DEV-26, REQ-DEV-53:
// Direct `SwerveDynamicModel` <-> `PhysicsSimBackend::StepChassisDynamic`
// anchor on the exact `swerve_robot.xml` composite parameters tested in
// `//talOS/simulation/mujoco:swerve_mujoco_parity_test` (60 kg, composite yaw
// MOI 8.20308 kg*m^2, CG height 0.16339 m, FOC Kraken X60, reflected
// drive-wheel inertia 4.814314e-3 kg*m^2) across all 5 regimes:
//   1. Straight traction-limited launch from rest.
//   2. High-speed motor-limited acceleration (~3.25 m/s) with FOC + reflected
//      drive-wheel inertia + battery sag.
//   3. Braking deceleration & longitudinal weight transfer.
//   4. Pure yaw spin with reflected drive-wheel rotational inertia.
//   5. Diagonal 45-deg strafe isotropy.
TEST(SwerveDynamicsParityTest, SwerveRobotXmlParametersThreeWayAnchor) {
  constexpr double kCompositeMoiKgM2 = 8.20308;
  constexpr double kCompositeCgHeightM = 0.16339;
  constexpr double kWheelMassKg = 0.25;
  constexpr double kRotorInertiaKgM2 = 1.0e-4;
  constexpr double kDriveWheelInertiaKgM2 =
      0.4 * kWheelMassKg * kWheelRadiusM * kWheelRadiusM +
      kGearRatio * kGearRatio * kRotorInertiaKgM2;
  constexpr uint64_t kStepUs = 5000;
  constexpr double kStepS = 0.005;
  constexpr double kRelTol = 0.04;

  auto make_model = [&](double stator_a, double supply_a, bool foc,
                        double r_int_ohm) {
    SwerveDynamicModel m = MakeParityDynamicModel();
    m.moment_of_inertia_kg_m2 = kCompositeMoiKgM2;
    m.cg_height_m = kCompositeCgHeightM;
    m.drive_wheel_inertia_kg_m2 = kDriveWheelInertiaKgM2;
    m.drive_motor = foc ? DriveMotorSpec::KrakenX60Foc(kGearRatio, stator_a,
                                                       supply_a, 12.0, 0.0)
                        : DriveMotorSpec::KrakenX60(kGearRatio, stator_a,
                                                    supply_a, 12.0, 0.0);
    m.battery.internal_resistance_ohm = r_int_ohm;
    m.Validate();
    return m;
  };

  auto init_sim = [&](PhysicsSimBackend& b, State& s, uint64_t& now_us,
                      double stator_a, double supply_a, bool foc,
                      double r_int_ohm) {
    Config cfg = MakeParityHardwareConfig();
    std::vector<MechanismSpec> drive_mechs;
    for (std::size_t i = 0; i < 4; ++i) {
      cfg.motors[2 * i].foc = foc;
      cfg.motors[2 * i].stator_limit_a = stator_a;
      cfg.motors[2 * i].supply_limit_a = supply_a;
      cfg.motors[2 * i].max_torque_current_a = stator_a;
      drive_mechs.push_back(MechanismSpec{
          .motor = cfg.motors[2 * i].name.str(),
          .inertia_kg_m2 = kDriveWheelInertiaKgM2,
      });
    }
    b.SetChassisDynamics({.mass_kg = kMassKg,
                          .moment_of_inertia_kg_m2 = kCompositeMoiKgM2,
                          .traction_coefficient = kTractionMu,
                          .cg_height_m = kCompositeCgHeightM});
    b.SetBatteryModel({.nominal_voltage_v = kNominalV,
                       .internal_resistance_ohm = r_int_ohm,
                       .base_current_a = kBaseCurrentA,
                       .brownout_voltage_v = kBrownoutV});
    b.SetMechanisms(drive_mechs);
    ASSERT_TRUE(b.Configure(cfg));
    StepBackend(b, s, now_us, kStepUs, 1);
  };

  // 1. Straight traction-limited launch from rest (80 A FOC).
  {
    const SwerveDynamicModel model =
        make_model(80.0, 80.0, /*foc=*/true, kInternalOhm);
    PhysicsSimBackend b;
    State s{};
    uint64_t now_us = 0;
    init_sim(b, s, now_us, 80.0, 80.0, /*foc=*/true, kInternalOhm);
    std::array<MotorRequest, 8> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, 12.0,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        0.0, 0.0};
    }
    ASSERT_TRUE(b.Apply(cmd));
    StepBackend(b, s, now_us, kStepUs, 4);
    const double v0 = b.truth().vx_mps;
    StepBackend(b, s, now_us, kStepUs, 40);
    const double sim_ax = (b.truth().vx_mps - v0) / (40.0 * kStepS);
    const double v_mid = 0.5 * (v0 + b.truth().vx_mps);
    const ChassisAccel pred =
        model.ProjectAccelerationField(0.0, v_mid, 0.0, 0.0, 20.0, 0.0, 0.0);
    EXPECT_NEAR(sim_ax, pred.ax_mps2, kRelTol * pred.ax_mps2);
  }

  // 2. High-speed motor-limited acceleration (~3.25 m/s, 80 A stator / 40 A
  // supply FOC + reflected wheel inertia + battery sag).
  {
    const SwerveDynamicModel model =
        make_model(80.0, 40.0, /*foc=*/true, kInternalOhm);
    PhysicsSimBackend b;
    State s{};
    uint64_t now_us = 0;
    init_sim(b, s, now_us, 80.0, 40.0, /*foc=*/true, kInternalOhm);
    std::array<MotorRequest, 8> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, 12.0,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        0.0, 0.0};
    }
    ASSERT_TRUE(b.Apply(cmd));
    for (int t = 0; t < 300 && b.truth().vx_mps < 3.25; ++t) {
      StepBackend(b, s, now_us, kStepUs, 1);
    }
    ASSERT_GE(b.truth().vx_mps, 3.25);
    const double v0 = b.truth().vx_mps;
    StepBackend(b, s, now_us, kStepUs, 6);
    const double sim_ax = (b.truth().vx_mps - v0) / (6.0 * kStepS);
    const double v_mid = 0.5 * (v0 + b.truth().vx_mps);
    double pred_bus_v = 0.0;
    const ChassisAccel pred = model.ProjectAccelerationField(
        0.0, v_mid, 0.0, 0.0, 20.0, 0.0, 0.0, 0.0, &pred_bus_v);
    EXPECT_NEAR(sim_ax, pred.ax_mps2, kRelTol * pred.ax_mps2);
    EXPECT_NEAR(s.health.battery_v, pred_bus_v, 0.03 * pred_bus_v);
  }

  // 3. Braking & longitudinal weight transfer (55 A non-FOC, stiff battery).
  {
    const SwerveDynamicModel model =
        make_model(55.0, 400.0, /*foc=*/false, 0.0);
    PhysicsSimBackend b;
    State s{};
    uint64_t now_us = 0;
    init_sim(b, s, now_us, 55.0, 400.0, /*foc=*/false, 0.0);
    std::array<MotorRequest, 8> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, 12.0,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        0.0, 0.0};
    }
    ASSERT_TRUE(b.Apply(cmd));
    for (int t = 0; t < 400 && b.truth().vx_mps < 3.0; ++t) {
      StepBackend(b, s, now_us, kStepUs, 1);
    }
    ASSERT_GE(b.truth().vx_mps, 3.0);
    for (std::size_t i = 0; i < 4; ++i) cmd[2 * i].demand = -12.0;
    ASSERT_TRUE(b.Apply(cmd));
    StepBackend(b, s, now_us, kStepUs, 6);
    const double v0 = b.truth().vx_mps;
    StepBackend(b, s, now_us, kStepUs, 8);
    const double sim_ax = (b.truth().vx_mps - v0) / (8.0 * kStepS);
    const double v_mid = 0.5 * (v0 + b.truth().vx_mps);
    const ChassisAccel pred =
        model.ProjectAccelerationField(0.0, v_mid, 0.0, 0.0, -20.0, 0.0, 0.0);
    EXPECT_NEAR(sim_ax, pred.ax_mps2, kRelTol * std::abs(pred.ax_mps2));
  }

  // 4. Pure yaw spin (40 A sub-traction FOC + reflected rotational inertia).
  {
    const SwerveDynamicModel model = make_model(40.0, 120.0, /*foc=*/true, 0.0);
    PhysicsSimBackend b;
    State s{};
    uint64_t now_us = 0;
    init_sim(b, s, now_us, 40.0, 120.0, /*foc=*/true, 0.0);
    const std::array<double, 4> spin_rot{0.375, 0.125, -0.375, -0.125};
    std::array<MotorRequest, 8> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kNeutral, 0, 0.0,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        spin_rot[i], 0.0};
    }
    ASSERT_TRUE(b.Apply(cmd));
    StepBackend(b, s, now_us, kStepUs, 100);
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kTorqueCurrent, 0,
                    40.0, 0.0};
    }
    ASSERT_TRUE(b.Apply(cmd));
    const double om0 = b.truth().omega_radps;
    StepBackend(b, s, now_us, kStepUs, 6);
    const double sim_alpha = (b.truth().omega_radps - om0) / (6.0 * kStepS);
    const ChassisAccel pred =
        model.ProjectAccelerationField(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 100.0);
    EXPECT_NEAR(sim_alpha, pred.alpha_radps2, kRelTol * pred.alpha_radps2);
  }

  // 5. Diagonal 45-deg traction-limited strafe isotropy (80 A FOC).
  {
    const SwerveDynamicModel model =
        make_model(80.0, 80.0, /*foc=*/true, kInternalOhm);
    PhysicsSimBackend b;
    State s{};
    uint64_t now_us = 0;
    init_sim(b, s, now_us, 80.0, 80.0, /*foc=*/true, kInternalOhm);
    std::array<MotorRequest, 8> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kNeutral, 0, 0.0,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        0.125, 0.0};
    }
    ASSERT_TRUE(b.Apply(cmd));
    StepBackend(b, s, now_us, kStepUs, 100);
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, 12.0,
                    0.0};
    }
    ASSERT_TRUE(b.Apply(cmd));
    StepBackend(b, s, now_us, kStepUs, 4);
    const double vx0 = b.truth().vx_mps;
    const double vy0 = b.truth().vy_mps;
    StepBackend(b, s, now_us, kStepUs, 40);
    const double sim_ax = (b.truth().vx_mps - vx0) / (40.0 * kStepS);
    const double sim_ay = (b.truth().vy_mps - vy0) / (40.0 * kStepS);
    const double sim_mag = std::hypot(sim_ax, sim_ay);
    const ChassisAccel pred = model.ProjectAccelerationField(
        0.0, 0.5 * (vx0 + b.truth().vx_mps), 0.5 * (vy0 + b.truth().vy_mps),
        0.0, 15.0, 15.0, 0.0);
    const double pred_mag = std::hypot(pred.ax_mps2, pred.ay_mps2);
    EXPECT_NEAR(sim_mag, pred_mag, kRelTol * pred_mag);
    EXPECT_NEAR(std::atan2(sim_ay, sim_ax), 0.25 * std::numbers::pi, 0.02);
  }
}

}  // namespace
}  // namespace frc::simulation
