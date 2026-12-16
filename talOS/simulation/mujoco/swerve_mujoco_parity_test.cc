// 3-way swerve chassis dynamics parity test grounded in `parity/SKILL.md`
// (Level 1 instantaneous, Level 2 matched-state single-step, Level 3 open-loop
// rollout + falsification control) and `talOS/dynamics/dc_motor_model.h`:
//
// Compares:
//   1. Analytical swerve dynamics (exact `talOS/dynamics/dc_motor_model.h`
//      `DcMotorSpec`, `LimitWindingVoltage`, `QuasiStaticNormalForces`,
//      exact bracketed battery-sag solver, and reflected drive-wheel inertia
//      M_eff; directly anchored 1:1 to `frc::trajectory::SwerveDynamicModel`
//      on the identical `swerve_robot.xml` parameters in
//      `//frc/simulation:swerve_dynamics_parity_test`).
//   2. `talos::hardware::sim::PhysicsSimBackend::StepChassisDynamic` (2D
//      coupled 3x3 implicit active-set swerve chassis + AOS brush tire model +
//      reflected drive-wheel `MechanismSpec` inertia).
//   3. `talos::simulation::mujoco::MujocoPlant` loaded with generated
//      `swerve_robot.xml` and driven through `PhysicsSimBackend::SetPlant` with
//      the exact same `Config`, `BatteryModel`, FOC motor constants, and 5 ms
//      control ticks.
//
// Regimes verified:
//   1. Straight traction-limited launch from rest (accel + velocity rollout).
//   2. High-speed motor-limited acceleration (~3.0-3.5 m/s) with reflected
//      drive-rotor + wheel inertia parity & zero-inertia falsification control.
//   3. Braking & longitudinal weight transfer (`cg_height_m > 0`: nominal
//      `swerve_robot.xml` and perturbed 0.25 m CG; `QueryWheelContacts`
//      front/rear normal forces vs `QuasiStaticNormalForces`).
//   4. Pure yaw spin (rotational inertia + reflected wheel inertia parity).
//   5. Diagonal 45-deg strafe (elliptic friction cone isotropy + dt-independent
//      lateral slip parity at dt = 5 ms vs 20 ms).

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/dynamics/dc_motor_model.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/sim_models.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/hardware/sim_plant.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco {
namespace {

using dynamics::DcMotorSpec;
using dynamics::kGravityMps2;
using dynamics::LimitWindingVoltage;
using dynamics::QuasiStaticNormalForces;
using hardware::Config;
using hardware::Mode;
using hardware::MotorConfig;
using hardware::MotorRequest;
using hardware::MotorType;
using hardware::SensorKind;
using hardware::State;
using hardware::sim::BatteryModel;
using hardware::sim::ChassisDynamics;
using hardware::sim::MechanismSpec;
using hardware::sim::PhysicsOptions;
using hardware::sim::PhysicsSimBackend;
using hardware::sim::PlantPerturbations;
using hardware::sim::SwerveModuleSpec;

constexpr double kTwoPiRad = 2.0 * std::numbers::pi;
constexpr double kDegPerRad = 180.0 / std::numbers::pi;
constexpr double kRadPerDeg = std::numbers::pi / 180.0;

// Exact parameters matching
// `talOS/simulation/mujoco/robots/examples/swerve_robot.toml`.
constexpr std::size_t kModuleCount = 4;
constexpr std::size_t kTotalMotors = 11;
constexpr double kRobotMassKg = 60.0;
constexpr double kModuleHalfSpanM = 0.30;
constexpr double kWheelRadiusM = 0.0508;
constexpr double kWheelMassKg = 0.25;
constexpr double kDriveGear = 6.75;
constexpr double kSteerGear = 12.8;
constexpr double kMechanismGear = 1.0;
constexpr double kRotorInertiaKgM2 = 1.0e-4;
// Solid sphere wheel (2/5 m r^2) + reflected drive rotor inertia (G^2 * J_r).
constexpr double kWheelOwnInertiaKgM2 =
    0.4 * kWheelMassKg * kWheelRadiusM * kWheelRadiusM;
constexpr double kDriveWheelInertiaKgM2 =
    kWheelOwnInertiaKgM2 + kDriveGear * kDriveGear * kRotorInertiaKgM2;
constexpr double kTractionMu = 1.1;

constexpr double kNominalBatteryV = 12.6;
constexpr double kBatteryInternalOhm = 0.018;
constexpr double kBatteryBaseCurrentA = 4.0;
constexpr double kBrownoutVoltageV = 6.75;
constexpr double kMaxMotorVoltageV = 12.0;
constexpr double kSteerStatorLimitA = 80.0;
constexpr double kSteerSupplyLimitA = 80.0;
constexpr double kSteerKp = 30.0;
constexpr double kSteerKd = 1.0;

constexpr uint64_t kControlStepUs = 5000;
constexpr double kControlStepS = 0.005;
constexpr uint64_t kCoarseStepUs = 20000;
constexpr double kCoarseStepS = 0.020;
constexpr uint64_t kCommandTimeoutUs = 100000;
constexpr uint16_t kImuId = 20;
constexpr int kImuCanId = 30;

constexpr double kMaxAllowedPenetrationM = 0.005;
constexpr int kBatteryBisectIters = 56;
constexpr int kWeightTransferIters = 16;
constexpr double kWeightTransferTolMps2 = 1e-5;

constexpr std::array<const char*, kModuleCount> kModuleNames = {
    "front_left",
    "front_right",
    "back_left",
    "back_right",
};
constexpr std::array<double, kModuleCount> kModuleXsM = {
    kModuleHalfSpanM,
    kModuleHalfSpanM,
    -kModuleHalfSpanM,
    -kModuleHalfSpanM,
};
constexpr std::array<double, kModuleCount> kModuleYsM = {
    kModuleHalfSpanM,
    -kModuleHalfSpanM,
    kModuleHalfSpanM,
    -kModuleHalfSpanM,
};
constexpr std::array<const char*, 3> kIdleMechanismNames = {
    "roller",
    "feeder",
    "flywheel",
};

std::string Runfile(const char* env_var) {
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* path = std::getenv(env_var);
  if (!runfiles || path == nullptr) {
    throw std::runtime_error("runfiles: " + error + ", unset " + env_var);
  }
  return runfiles->Rlocation(path);
}

Config MakeSwerveRobotConfig(double drive_stator_limit_a,
                             double drive_supply_limit_a, bool foc) {
  Config cfg;
  cfg.commissioned = true;
  cfg.command_timeout_us = kCommandTimeoutUs;
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    MotorConfig drive;
    drive.id = static_cast<uint16_t>(2 * i + 1);
    drive.name = std::string(kModuleNames[i]) + "_drive";
    drive.can_id = static_cast<int>(2 * i + 1);
    drive.bus = "rio";
    drive.motor_type.value = MotorType::kKrakenX60;
    drive.foc = foc;
    drive.sensor_to_mechanism_ratio = kDriveGear;
    drive.stator_limit_a = drive_stator_limit_a;
    drive.supply_limit_a = drive_supply_limit_a;
    drive.max_torque_current_a = drive_stator_limit_a;
    drive.max_voltage = kMaxMotorVoltageV;
    drive.brake = true;

    MotorConfig steer;
    steer.id = static_cast<uint16_t>(2 * i + 2);
    steer.name = std::string(kModuleNames[i]) + "_steer";
    steer.can_id = static_cast<int>(2 * i + 2);
    steer.bus = "rio";
    steer.motor_type.value = MotorType::kKrakenX60;
    steer.foc = foc;
    steer.sensor_to_mechanism_ratio = kSteerGear;
    steer.continuous_wrap = true;
    steer.slots[0].p = kSteerKp;
    steer.slots[0].d = kSteerKd;
    steer.stator_limit_a = kSteerStatorLimitA;
    steer.supply_limit_a = kSteerSupplyLimitA;
    steer.max_torque_current_a = kSteerStatorLimitA;
    steer.max_voltage = kMaxMotorVoltageV;
    steer.brake = true;

    cfg.motors.push_back(drive);
    cfg.motors.push_back(steer);
  }
  for (std::size_t i = 0; i < kIdleMechanismNames.size(); ++i) {
    MotorConfig mech;
    mech.id = static_cast<uint16_t>(2 * kModuleCount + i + 1);
    mech.name = kIdleMechanismNames[i];
    mech.can_id = static_cast<int>(mech.id);
    mech.bus = "rio";
    mech.motor_type.value = MotorType::kKrakenX60;
    mech.foc = foc;
    mech.sensor_to_mechanism_ratio = kMechanismGear;
    mech.stator_limit_a = kSteerStatorLimitA;
    mech.supply_limit_a = kSteerSupplyLimitA;
    mech.max_voltage = kMaxMotorVoltageV;
    mech.brake = true;
    cfg.motors.push_back(mech);
  }
  cfg.sensors.push_back(
      {kImuId, "imu", SensorKind::kPigeon2, kImuCanId, "rio"});
  return cfg;
}

std::vector<SwerveModuleSpec> MakeSwerveModuleSpecs() {
  std::vector<SwerveModuleSpec> specs;
  specs.reserve(kModuleCount);
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    specs.push_back(SwerveModuleSpec{
        .drive = std::string(kModuleNames[i]) + "_drive",
        .steer = std::string(kModuleNames[i]) + "_steer",
        .x_m = kModuleXsM[i],
        .y_m = kModuleYsM[i],
    });
  }
  return specs;
}

std::vector<MechanismSpec> MakeDriveWheelInertiaSpecs() {
  std::vector<MechanismSpec> mechs;
  mechs.reserve(kModuleCount);
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    mechs.push_back(MechanismSpec{
        .motor = std::string(kModuleNames[i]) + "_drive",
        .inertia_kg_m2 = kDriveWheelInertiaKgM2,
    });
  }
  return mechs;
}

BatteryModel MakeBatteryModel(double internal_ohm = kBatteryInternalOhm) {
  return BatteryModel{
      .nominal_voltage_v = kNominalBatteryV,
      .internal_resistance_ohm = internal_ohm,
      .base_current_a = kBatteryBaseCurrentA,
      .brownout_voltage_v = kBrownoutVoltageV,
  };
}

struct CompiledChassisProperties {
  double total_mass_kg{0.0};
  double moi_zz_kg_m2{0.0};
  double cg_x_m{0.0};
  double cg_y_m{0.0};
  double cg_z_m{0.0};
  double bound_drive_inertia_kg_m2{0.0};
};

// Queries exact compiled composite inertial properties of the resting robot
// directly from MuJoCo's `mjModel` + `mjData` (`crb` composite rigid-body
// inertia about `subtree_com`, excluding joint armatures).
CompiledChassisProperties QueryCompiledProperties(const MujocoPlant& plant) {
  const mjModel* m = plant.model();
  const mjData* d = plant.data();
  const int root = plant.robot_root_body();
  CompiledChassisProperties props;
  props.total_mass_kg = m->body_subtreemass[root];
  // crb[10*root + 0..5] = [Ixx, Iyy, Izz, Ixy, Ixz, Iyz] about subtree_com.
  props.moi_zz_kg_m2 = d->crb[10 * root + 2];
  props.cg_x_m = d->subtree_com[3 * root + 0] - d->xpos[3 * root + 0];
  props.cg_y_m = d->subtree_com[3 * root + 1] - d->xpos[3 * root + 1];
  props.cg_z_m = d->subtree_com[3 * root + 2];
  for (const MujocoPlant::Binding& b : plant.bindings()) {
    if (b.motor == 0) {
      props.bound_drive_inertia_kg_m2 = b.inertia_kg_m2;
      break;
    }
  }
  return props;
}

void StepBackend(PhysicsSimBackend& backend, State& s, uint64_t& now_us,
                 uint64_t step_us, int steps) {
  for (int i = 0; i < steps; ++i) {
    now_us += step_us;
    s.sample_time_us = now_us;
    ASSERT_TRUE(backend.Read(s));
  }
}

void VerifyPlantHealth(const MujocoPlant& plant) {
  const PlantHealthMetrics& h = plant.health_metrics();
  EXPECT_EQ(h.solver_saturation_steps, 0u);
  EXPECT_LE(h.max_penetration_m, kMaxAllowedPenetrationM);
  for (std::size_t w = 0; w < kMujocoWarningCount; ++w) {
    EXPECT_EQ(h.warning_counts[w], 0) << "MuJoCo warning " << w;
  }
}

struct DualRig {
  Config cfg;
  BatteryModel battery;
  std::unique_ptr<MujocoPlant> plant;
  PhysicsSimBackend mj_backend;
  PhysicsSimBackend dyn_backend;
  State mj_state{};
  State dyn_state{};
  uint64_t mj_now_us{0};
  uint64_t dyn_now_us{0};
  CompiledChassisProperties props{};

  DualRig(const Config& config, const BatteryModel& bat,
          const PlantPerturbations& perturbations = {},
          bool coupled_wheel_inertia_in_dyn = true)
      : cfg(config),
        battery(bat),
        mj_backend(PhysicsOptions{.wheel_radius_m = kWheelRadiusM}),
        dyn_backend(PhysicsOptions{.wheel_radius_m = kWheelRadiusM}) {
    InstallMujocoProcessHandlers();
    PlantModel pm;
    pm.robot_xml = Runfile("SWERVE_ROBOT_XML");
    pm.perturbations = perturbations;
    const auto plant_motors = PhysicsSimBackend::PlantMotors(cfg);
    plant = MakePlant(pm, plant_motors);
    mj_backend.SetPlant(plant.get());
    mj_backend.SetBatteryModel(battery);
    if (!mj_backend.Configure(cfg)) {
      throw std::runtime_error("mj_backend.Configure failed");
    }
    // Initial dt=0 tick + 0.15 s settle on carpet so resting normal forces,
    // subtree_com, and composite crb inertia are fully settled.
    StepBackend(mj_backend, mj_state, mj_now_us, kControlStepUs, 1);
    constexpr int kSettleTicks = 30;  // 0.15 s
    StepBackend(mj_backend, mj_state, mj_now_us, kControlStepUs, kSettleTicks);
    props = QueryCompiledProperties(*plant);

    dyn_backend.SetSwerveModules(MakeSwerveModuleSpecs());
    dyn_backend.SetChassisDynamics(ChassisDynamics{
        .mass_kg = props.total_mass_kg,
        .moment_of_inertia_kg_m2 = props.moi_zz_kg_m2,
        .traction_coefficient = kTractionMu,
        .cg_height_m = props.cg_z_m,
    });
    dyn_backend.SetBatteryModel(battery);
    if (coupled_wheel_inertia_in_dyn) {
      dyn_backend.SetMechanisms(MakeDriveWheelInertiaSpecs());
    }
    if (!dyn_backend.Configure(cfg)) {
      throw std::runtime_error("dyn_backend.Configure failed");
    }
    StepBackend(dyn_backend, dyn_state, dyn_now_us, kControlStepUs, 1);
  }

  void ApplyBoth(std::span<const MotorRequest> cmd) {
    ASSERT_TRUE(mj_backend.Apply(cmd));
    ASSERT_TRUE(dyn_backend.Apply(cmd));
  }

  void StepBoth(int ticks, uint64_t step_us = kControlStepUs) {
    StepBackend(mj_backend, mj_state, mj_now_us, step_us, ticks);
    StepBackend(dyn_backend, dyn_state, dyn_now_us, step_us, ticks);
  }

  // Commands all 4 steer modules to target angles (rad) with neutral drives
  // and settles until both rigs align within 0.5 deg.
  void SteerAndSettle(const std::array<double, kModuleCount>& angles_rad) {
    std::array<MotorRequest, kTotalMotors> cmd{};
    for (std::size_t i = 0; i < kModuleCount; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kNeutral, 0, 0.0,
                    0.0};
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        angles_rad[i] / kTwoPiRad, 0.0};
    }
    for (std::size_t i = 0; i < kIdleMechanismNames.size(); ++i) {
      cmd[2 * kModuleCount + i] = {
          static_cast<uint16_t>(2 * kModuleCount + i + 1), Mode::kNeutral, 0,
          0.0, 0.0};
    }
    ApplyBoth(cmd);
    constexpr int kSteerSettleTicks = 120;  // 0.60 s
    StepBoth(kSteerSettleTicks);
    constexpr double kSteerTolRad = 0.5 * kRadPerDeg;
    for (std::size_t i = 0; i < kModuleCount; ++i) {
      const double mj_rad = mj_state.motors[2 * i + 1].position_rot * kTwoPiRad;
      const double dyn_rad =
          dyn_state.motors[2 * i + 1].position_rot * kTwoPiRad;
      ASSERT_NEAR(mj_rad, angles_rad[i], kSteerTolRad)
          << "MuJoCo module " << i << " failed to settle steer";
      ASSERT_NEAR(dyn_rad, angles_rad[i], kSteerTolRad)
          << "StepChassisDynamic module " << i << " failed to settle steer";
    }
  }
};

std::array<MotorRequest, kTotalMotors> MakeDriveCommands(
    Mode drive_mode, double drive_demand,
    const std::array<double, kModuleCount>& steer_angles_rad) {
  std::array<MotorRequest, kTotalMotors> cmd{};
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), drive_mode, 0, drive_demand,
                  0.0};
    cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                      steer_angles_rad[i] / kTwoPiRad, 0.0};
  }
  for (std::size_t i = 0; i < kIdleMechanismNames.size(); ++i) {
    cmd[2 * kModuleCount + i] = {
        static_cast<uint16_t>(2 * kModuleCount + i + 1), Mode::kNeutral, 0, 0.0,
        0.0};
  }
  return cmd;
}

// Solves the monotone battery bus equilibrium
//   f(V) = V + R_int * max(0, I_base + 4 * I_sup(V)) - V_oc = 0
// by bracketed bisection so steep FOC motor load curves (R_int * dI/dV > 1)
// never oscillate.
double SolveBusVoltageBisect(const BatteryModel& bat, const DcMotorSpec& motor,
                             double drive_stator_a, double drive_supply_a,
                             double cmd_volts, double rotor_rps) {
  if (!(bat.internal_resistance_ohm > 0.0)) return bat.nominal_voltage_v;
  const double r_ohm = motor.resistance_ohm();
  const double v_bemf = motor.back_emf_v_per_rps() * rotor_rps;
  const auto residual = [&](double v_v) {
    const double v_lim =
        LimitWindingVoltage(motor, cmd_volts, v_v, rotor_rps, kMaxMotorVoltageV,
                            drive_stator_a, drive_supply_a);
    const double i_stator = (v_lim - v_bemf) / r_ohm;
    double i_sup = (v_v > 0.0) ? (v_lim * i_stator) / v_v : 0.0;
    if (drive_supply_a > 0.0) i_sup = std::min(i_sup, drive_supply_a);
    const double i_tot = std::max(
        0.0, bat.base_current_a + static_cast<double>(kModuleCount) * i_sup);
    return v_v + bat.internal_resistance_ohm * i_tot - bat.nominal_voltage_v;
  };
  double lo_v = 0.0;
  double hi_v = bat.nominal_voltage_v;
  for (int iter = 0; iter < kBatteryBisectIters; ++iter) {
    const double mid_v = 0.5 * (lo_v + hi_v);
    if (residual(mid_v) < 0.0) {
      lo_v = mid_v;
    } else {
      hi_v = mid_v;
    }
  }
  return 0.5 * (lo_v + hi_v);
}

struct AnalyticalPrediction {
  double linear_accel_mps2{0.0};
  double angular_accel_radps2{0.0};
  double bus_voltage_v{0.0};
  std::array<double, kModuleCount> normal_n{};
};

// Closed-form analytical prediction built directly on `talOS/dynamics`
// (`DcMotorSpec`, `LimitWindingVoltage`, `QuasiStaticNormalForces`) matching
// `frc::trajectory::SwerveDynamicModel` (including reflected wheel inertia
// M_eff = M_body + sum(J_w / r^2) and exact bracketed battery sag).
AnalyticalPrediction PredictStraightOrStrafe(
    const CompiledChassisProperties& props, const BatteryModel& bat,
    const DcMotorSpec& motor, double drive_stator_a, double drive_supply_a,
    double cmd_volts, double speed_mps, double heading_rad,
    double wheel_inertia_kg_m2) {
  const double ux = std::cos(heading_rad);
  const double uy = std::sin(heading_rad);
  const double r_ohm = motor.resistance_ohm();
  const double kt = motor.torque_constant_nm_per_a();
  const double ke_rps = motor.back_emf_v_per_rps();
  const double bm = motor.no_load_damping_nm_per_radps();
  const double rotor_omega = (speed_mps / kWheelRadiusM) * kDriveGear;
  const double rotor_rps = rotor_omega / kTwoPiRad;
  const double v_bemf = ke_rps * rotor_rps;
  const double m_wheel_eff =
      wheel_inertia_kg_m2 / (kWheelRadiusM * kWheelRadiusM);

  const double v_bus = SolveBusVoltageBisect(
      bat, motor, drive_stator_a, drive_supply_a, cmd_volts, rotor_rps);
  const double v_lim =
      LimitWindingVoltage(motor, cmd_volts, v_bus, rotor_rps, kMaxMotorVoltageV,
                          drive_stator_a, drive_supply_a);
  const double tau_rotor = kt * (v_lim - v_bemf) / r_ohm - bm * rotor_omega;
  const double f_motor = (kDriveGear * tau_rotor) / kWheelRadiusM;

  double a_est = 0.0;
  std::array<double, kModuleCount> normals{};
  for (int pass = 0; pass < kWeightTransferIters; ++pass) {
    QuasiStaticNormalForces(props.total_mass_kg, props.cg_z_m,
                            kModuleXsM.data(), kModuleYsM.data(), kModuleCount,
                            a_est * ux, a_est * uy, normals.data(),
                            props.cg_x_m, props.cg_y_m);
    double f_sum = 0.0;
    double m_eff = props.total_mass_kg;
    for (std::size_t i = 0; i < kModuleCount; ++i) {
      const double f_trac = kTractionMu * normals[i];
      const double f_gripped = f_motor - m_wheel_eff * a_est;
      if (std::abs(f_gripped) > f_trac) {
        f_sum += std::copysign(f_trac, f_gripped);
      } else {
        f_sum += f_motor;
        m_eff += m_wheel_eff;
      }
    }
    const double a_next = f_sum / m_eff;
    const double a_damped = 0.5 * a_est + 0.5 * a_next;
    const bool converged = std::abs(a_next - a_est) <= kWeightTransferTolMps2;
    a_est = converged ? a_next : a_damped;
    if (converged) break;
  }

  QuasiStaticNormalForces(props.total_mass_kg, props.cg_z_m, kModuleXsM.data(),
                          kModuleYsM.data(), kModuleCount, a_est * ux,
                          a_est * uy, normals.data(), props.cg_x_m,
                          props.cg_y_m);
  return AnalyticalPrediction{
      .linear_accel_mps2 = a_est,
      .angular_accel_radps2 = 0.0,
      .bus_voltage_v = v_bus,
      .normal_n = normals,
  };
}

AnalyticalPrediction PredictPureYawSpin(const CompiledChassisProperties& props,
                                        const DcMotorSpec& motor,
                                        double torque_current_a,
                                        double wheel_inertia_kg_m2) {
  std::array<double, kModuleCount> normals{};
  QuasiStaticNormalForces(props.total_mass_kg, props.cg_z_m, kModuleXsM.data(),
                          kModuleYsM.data(), kModuleCount, 0.0, 0.0,
                          normals.data(), props.cg_x_m, props.cg_y_m);
  const double kt = motor.torque_constant_nm_per_a();
  const double f_motor = (kDriveGear * kt * torque_current_a) / kWheelRadiusM;
  const double m_wheel_eff =
      wheel_inertia_kg_m2 / (kWheelRadiusM * kWheelRadiusM);
  const double r_mod = std::hypot(kModuleHalfSpanM, kModuleHalfSpanM);

  double tau_sum = 0.0;
  double i_eff = props.moi_zz_kg_m2;
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const double f_trac = kTractionMu * normals[i];
    if (std::abs(f_motor) > f_trac) {
      tau_sum += std::copysign(f_trac, f_motor) * r_mod;
    } else {
      tau_sum += f_motor * r_mod;
      i_eff += m_wheel_eff * r_mod * r_mod;
    }
  }
  return AnalyticalPrediction{
      .linear_accel_mps2 = 0.0,
      .angular_accel_radps2 = tau_sum / i_eff,
      .bus_voltage_v = kNominalBatteryV,
      .normal_n = normals,
  };
}

// REQ-DEV-15, REQ-DEV-26, REQ-DEV-53:
// Regime 1 — Straight traction-limited launch from rest (80 A Kraken X60 FOC).
// Verifies compiled mass/CG/MOI/inertia of `swerve_robot.xml`, traction-limited
// launch acceleration parity over a steady 0.20 s window (filtering rigid-tire
// sub-millimetre pitch bounce), and 0.30 s open-loop launch velocity rollout.
TEST(SwerveMujocoParityTest, StraightTractionLimitedLaunchParity) {
  constexpr double kLaunchStatorA = 80.0;
  constexpr double kLaunchSupplyA = 80.0;
  constexpr int kWarmupTicks = 4;    // 20 ms initial torque ramp
  constexpr int kMeasureTicks = 40;  // 0.20 s steady traction window
  constexpr int kRolloutTicks = 60;  // 0.30 s total open-loop rollout
  constexpr double kExpectedMassKg = 60.0;
  constexpr double kExpectedMoiMinKgM2 = 8.0;
  constexpr double kExpectedMoiMaxKgM2 = 8.5;
  constexpr double kExpectedCgZMinM = 0.15;
  constexpr double kExpectedCgZMaxM = 0.18;
  constexpr double kAccelRelTol = 0.04;
  constexpr double kRolloutRelTol = 0.04;

  const Config cfg =
      MakeSwerveRobotConfig(kLaunchStatorA, kLaunchSupplyA, /*foc=*/true);
  DualRig rig(cfg, MakeBatteryModel());

  // Verify compiled `swerve_robot.xml` composite inertia matches expectations.
  EXPECT_NEAR(rig.props.total_mass_kg, kExpectedMassKg, 1e-6);
  EXPECT_GT(rig.props.moi_zz_kg_m2, kExpectedMoiMinKgM2);
  EXPECT_LT(rig.props.moi_zz_kg_m2, kExpectedMoiMaxKgM2);
  EXPECT_GT(rig.props.cg_z_m, kExpectedCgZMinM);
  EXPECT_LT(rig.props.cg_z_m, kExpectedCgZMaxM);
  EXPECT_NEAR(rig.props.bound_drive_inertia_kg_m2, kDriveWheelInertiaKgM2,
              1e-3 * kDriveWheelInertiaKgM2);

  const std::array<double, kModuleCount> straight_angles = {0.0, 0.0, 0.0, 0.0};
  const auto cmd =
      MakeDriveCommands(Mode::kVoltage, kMaxMotorVoltageV, straight_angles);
  rig.ApplyBoth(cmd);

  rig.StepBoth(kWarmupTicks);
  const double mj_vx0 = rig.mj_backend.truth().vx_mps;
  const double dyn_vx0 = rig.dyn_backend.truth().vx_mps;
  rig.StepBoth(kMeasureTicks);
  const double mj_vx1 = rig.mj_backend.truth().vx_mps;
  const double dyn_vx1 = rig.dyn_backend.truth().vx_mps;

  const double window_s = static_cast<double>(kMeasureTicks) * kControlStepS;
  const double mj_ax = (mj_vx1 - mj_vx0) / window_s;
  const double dyn_ax = (dyn_vx1 - dyn_vx0) / window_s;
  const double v_mid = 0.5 * (mj_vx0 + mj_vx1);
  ASSERT_TRUE(std::isfinite(mj_ax) && std::isfinite(dyn_ax));

  const AnalyticalPrediction pred = PredictStraightOrStrafe(
      rig.props, rig.battery, DcMotorSpec::KrakenX60Foc(), kLaunchStatorA,
      kLaunchSupplyA, kMaxMotorVoltageV, v_mid, /*heading_rad=*/0.0,
      kDriveWheelInertiaKgM2);
  ASSERT_TRUE(std::isfinite(pred.linear_accel_mps2));

  // Level-3 open-loop rollout to 0.30 s total.
  rig.StepBoth(kRolloutTicks - kWarmupTicks - kMeasureTicks);
  const double mj_vx_end = rig.mj_backend.truth().vx_mps;
  const double dyn_vx_end = rig.dyn_backend.truth().vx_mps;
  ASSERT_TRUE(std::isfinite(mj_vx_end) && std::isfinite(dyn_vx_end));

  std::cout << "[Parity R1 Straight Launch] analytical="
            << pred.linear_accel_mps2 << " m/s^2, StepChassisDynamic=" << dyn_ax
            << " m/s^2, MujocoPlant=" << mj_ax
            << " m/s^2 | v(0.30s): dyn=" << dyn_vx_end
            << " m/s, mj=" << mj_vx_end
            << " m/s | props: m=" << rig.props.total_mass_kg
            << " kg, Iz=" << rig.props.moi_zz_kg_m2 << " kg*m^2, cg=("
            << rig.props.cg_x_m << ", " << rig.props.cg_y_m << ", "
            << rig.props.cg_z_m << ") m\n";

  // Traction-limited launch at mu=1.1 is ~10.79 m/s^2 (reduced slightly when
  // front wheels lift/unload under 80 A + cg_z=0.163 m while rear wheels hit
  // stator limit).
  EXPECT_GT(pred.linear_accel_mps2, 9.0);
  EXPECT_LE(pred.linear_accel_mps2, kTractionMu * kGravityMps2 + 0.1);
  EXPECT_NEAR(mj_ax, pred.linear_accel_mps2,
              kAccelRelTol * pred.linear_accel_mps2);
  EXPECT_NEAR(dyn_ax, pred.linear_accel_mps2,
              kAccelRelTol * pred.linear_accel_mps2);
  EXPECT_NEAR(mj_ax, dyn_ax, kAccelRelTol * pred.linear_accel_mps2);
  EXPECT_NEAR(mj_vx_end, dyn_vx_end, kRolloutRelTol * dyn_vx_end);
  VerifyPlantHealth(*rig.plant);
}

// REQ-DEV-15, REQ-DEV-26, REQ-DEV-53:
// Regime 2 — High-speed motor-limited acceleration (~3.0-3.5 m/s) with FOC +
// supply limit + battery sag, explicitly verifying reflected drive-rotor +
// wheel inertia parity across all 3 layers AND a calibrated null control
// (`drive_wheel_inertia = 0` overpredicting by +12.4%).
TEST(SwerveMujocoParityTest,
     HighSpeedMotorLimitedAccelAndReflectedInertiaParity) {
  constexpr double kStatorLimitA = 80.0;
  constexpr double kSupplyLimitA = 40.0;
  constexpr double kRampTorqueA = 40.0;  // grip-safe ramp (no launch wheelspin)
  constexpr double kTargetSpeedMps = 3.10;
  constexpr int kMaxRampTicks = 400;
  constexpr int kMeasureTicks = 6;  // 30 ms steady high-speed window
  constexpr double kAnalyticalAccelRelTol = 0.05;
  constexpr double kSimAccelRelTol = 0.03;
  constexpr double kBusRelTol = 0.02;
  constexpr double kNullControlRelTol = 0.02;

  const Config cfg =
      MakeSwerveRobotConfig(kStatorLimitA, kSupplyLimitA, /*foc=*/true);
  DualRig rig(cfg, MakeBatteryModel(), /*perturbations=*/{},
              /*coupled_wheel_inertia_in_dyn=*/true);
  // Calibrated null control: identical StepChassisDynamic WITHOUT reflected
  // drive-wheel inertia (J_w = 0).
  DualRig null_rig(cfg, MakeBatteryModel(), /*perturbations=*/{},
                   /*coupled_wheel_inertia_in_dyn=*/false);

  const std::array<double, kModuleCount> straight_angles = {0.0, 0.0, 0.0, 0.0};
  // Ramp smoothly under traction limit so all 4 wheels enter the 3.1 m/s
  // high-speed window cleanly gripped without leftover launch wheelspin.
  const auto ramp_cmd =
      MakeDriveCommands(Mode::kTorqueCurrent, kRampTorqueA, straight_angles);
  rig.ApplyBoth(ramp_cmd);
  null_rig.ApplyBoth(ramp_cmd);

  for (int t = 0;
       t < kMaxRampTicks && rig.mj_backend.truth().vx_mps < kTargetSpeedMps;
       ++t) {
    rig.StepBoth(1);
  }
  ASSERT_GE(rig.mj_backend.truth().vx_mps, kTargetSpeedMps);
  // Advance dyn_backend and null_rig individually to match MuJoCo's exact
  // pre-window speed (Level-2 matched-state comparison).
  while (rig.dyn_backend.truth().vx_mps < rig.mj_backend.truth().vx_mps) {
    StepBackend(rig.dyn_backend, rig.dyn_state, rig.dyn_now_us, kControlStepUs,
                1);
  }
  for (int t = 0; t < kMaxRampTicks && null_rig.dyn_backend.truth().vx_mps <
                                           rig.mj_backend.truth().vx_mps;
       ++t) {
    StepBackend(null_rig.dyn_backend, null_rig.dyn_state, null_rig.dyn_now_us,
                kControlStepUs, 1);
  }

  // Command full 12 V throttle at ~3.10 m/s (back-EMF + 40 A supply limit +
  // battery sag); step 2 ticks (10 ms) to settle the contact/pitch transient
  // before measuring steady high-speed acceleration.
  const auto full_cmd =
      MakeDriveCommands(Mode::kVoltage, kMaxMotorVoltageV, straight_angles);
  rig.ApplyBoth(full_cmd);
  null_rig.ApplyBoth(full_cmd);
  constexpr int kStepTransientTicks = 2;
  rig.StepBoth(kStepTransientTicks);
  StepBackend(null_rig.dyn_backend, null_rig.dyn_state, null_rig.dyn_now_us,
              kControlStepUs, kStepTransientTicks);

  const double mj_v0 = rig.mj_backend.truth().vx_mps;
  const double dyn_v0 = rig.dyn_backend.truth().vx_mps;
  const double null_v0 = null_rig.dyn_backend.truth().vx_mps;
  double mj_bus_sum_v = 0.0;
  double dyn_bus_sum_v = 0.0;
  for (int t = 0; t < kMeasureTicks; ++t) {
    rig.StepBoth(1);
    mj_bus_sum_v += rig.mj_state.health.battery_v;
    dyn_bus_sum_v += rig.dyn_state.health.battery_v;
  }
  StepBackend(null_rig.dyn_backend, null_rig.dyn_state, null_rig.dyn_now_us,
              kControlStepUs, kMeasureTicks);
  const double mj_v1 = rig.mj_backend.truth().vx_mps;
  const double dyn_v1 = rig.dyn_backend.truth().vx_mps;
  const double null_v1 = null_rig.dyn_backend.truth().vx_mps;

  const double window_s = static_cast<double>(kMeasureTicks) * kControlStepS;
  const double mj_ax = (mj_v1 - mj_v0) / window_s;
  const double dyn_ax = (dyn_v1 - dyn_v0) / window_s;
  const double null_ax = (null_v1 - null_v0) / window_s;
  const double mj_v_mid = 0.5 * (mj_v0 + mj_v1);
  const double dyn_v_mid = 0.5 * (dyn_v0 + dyn_v1);
  const double mj_bus_v = mj_bus_sum_v / static_cast<double>(kMeasureTicks);
  const double dyn_bus_v = dyn_bus_sum_v / static_cast<double>(kMeasureTicks);
  ASSERT_TRUE(std::isfinite(mj_ax) && std::isfinite(dyn_ax) &&
              std::isfinite(null_ax) && std::isfinite(mj_bus_v));

  const AnalyticalPrediction pred_mj = PredictStraightOrStrafe(
      rig.props, rig.battery, DcMotorSpec::KrakenX60Foc(), kStatorLimitA,
      kSupplyLimitA, kMaxMotorVoltageV, mj_v_mid, /*heading_rad=*/0.0,
      kDriveWheelInertiaKgM2);
  const AnalyticalPrediction pred_dyn = PredictStraightOrStrafe(
      rig.props, rig.battery, DcMotorSpec::KrakenX60Foc(), kStatorLimitA,
      kSupplyLimitA, kMaxMotorVoltageV, dyn_v_mid, /*heading_rad=*/0.0,
      kDriveWheelInertiaKgM2);
  const AnalyticalPrediction pred_no_jw = PredictStraightOrStrafe(
      rig.props, rig.battery, DcMotorSpec::KrakenX60Foc(), kStatorLimitA,
      kSupplyLimitA, kMaxMotorVoltageV, mj_v_mid, /*heading_rad=*/0.0,
      /*wheel_inertia_kg_m2=*/0.0);

  const double reflected_mass_kg = static_cast<double>(kModuleCount) *
                                   kDriveWheelInertiaKgM2 /
                                   (kWheelRadiusM * kWheelRadiusM);
  const double expected_inertia_ratio =
      rig.props.total_mass_kg / (rig.props.total_mass_kg + reflected_mass_kg);

  std::cout << "[Parity R2 High-Speed FOC + Reflected Inertia] v_mid="
            << mj_v_mid << " m/s: analytical(Jw)=" << pred_mj.linear_accel_mps2
            << " m/s^2, StepChassisDynamic(Jw)=" << dyn_ax
            << " m/s^2, MujocoPlant=" << mj_ax
            << " m/s^2 | null(Jw=0): analytical="
            << pred_no_jw.linear_accel_mps2 << ", dyn=" << null_ax
            << " (ratio=" << (mj_ax / null_ax)
            << " vs theory=" << expected_inertia_ratio
            << ") | V_bus: analytical=" << pred_mj.bus_voltage_v
            << " V, dyn=" << dyn_bus_v << " V, mj=" << mj_bus_v << " V\n";

  // Strictly motor-limited (well below traction limit).
  EXPECT_GT(pred_mj.linear_accel_mps2, 2.0);
  EXPECT_LT(pred_mj.linear_accel_mps2, 7.5);
  EXPECT_NEAR(mj_ax, pred_mj.linear_accel_mps2,
              kAnalyticalAccelRelTol * pred_mj.linear_accel_mps2);
  EXPECT_NEAR(dyn_ax, pred_dyn.linear_accel_mps2,
              kAnalyticalAccelRelTol * pred_dyn.linear_accel_mps2);
  EXPECT_NEAR(mj_ax, dyn_ax, kSimAccelRelTol * pred_mj.linear_accel_mps2);

  // Bus voltage sag parity across all 3 layers.
  EXPECT_LT(mj_bus_v, kNominalBatteryV - 1.5);
  EXPECT_NEAR(mj_bus_v, pred_mj.bus_voltage_v,
              kBusRelTol * pred_mj.bus_voltage_v);
  EXPECT_NEAR(dyn_bus_v, pred_dyn.bus_voltage_v,
              kBusRelTol * pred_dyn.bus_voltage_v);

  // Falsification control: omitting reflected wheel inertia overpredicts
  // MuJoCo by ~12.4% (ratio ~ 60 / 67.46 = 0.8894).
  EXPECT_NEAR(mj_ax / null_ax, expected_inertia_ratio, kNullControlRelTol);
  EXPECT_NEAR(dyn_ax / null_ax, expected_inertia_ratio, kNullControlRelTol);
  VerifyPlantHealth(*rig.plant);
}

// REQ-DEV-15, REQ-DEV-26, REQ-DEV-53:
// Regime 3 — Braking & longitudinal weight transfer (`cg_height_m > 0`).
// Tests both nominal `swerve_robot.xml` (~0.163 m CG) and perturbed tall CG
// (0.25 m via `PlantPerturbations`, verifying composite CG shift scaling).
// Compares braking deceleration AND time-averaged steady-braking
// `MujocoPlant::QueryWheelContacts` front/rear normal forces against
// `talos::dynamics::QuasiStaticNormalForces`.
TEST(SwerveMujocoParityTest, BrakingAndLongitudinalWeightTransferParity) {
  constexpr double kStatorLimitA = 55.0;
  constexpr double kSupplyLimitA = 400.0;
  constexpr double kLaunchSpeedMps = 3.2;
  constexpr double kTallCgTargetZM = 0.25;
  constexpr double kCgPerturbTolM = 5e-4;
  constexpr int kMaxRampTicks = 400;
  constexpr uint64_t kSubstepUs = 2500;
  constexpr double kSubstepS = 0.0025;
  constexpr int kBrakeSettleTicks = 12;      // 60 ms pitch-reversal settle
  constexpr int kBrakeMeasureSubsteps = 72;  // 0.18 s (every 2.5 ms substep)
  constexpr double kDecelRelTol = 0.05;
  constexpr double kNormalForceRelTol = 0.05;
  constexpr double kTotalWeightRelTol = 0.03;

  const Config cfg =
      MakeSwerveRobotConfig(kStatorLimitA, kSupplyLimitA, /*foc=*/false);
  const BatteryModel stiff_bat = MakeBatteryModel(/*internal_ohm=*/0.0);

  // Query nominal `swerve_robot.xml` CG height to compute the exact delta
  // needed for the 0.25 m tall-CG perturbation case.
  double nominal_cg_z_m = 0.0;
  {
    DualRig probe(cfg, stiff_bat);
    nominal_cg_z_m = probe.props.cg_z_m;
  }

  for (const double extra_cg_z_m : {0.0, kTallCgTargetZM - nominal_cg_z_m}) {
    SCOPED_TRACE(extra_cg_z_m == 0.0 ? "nominal_cg" : "tall_cg_0.25m");
    PlantPerturbations pert;
    pert.cg_offset_z_m = extra_cg_z_m;
    DualRig rig(cfg, stiff_bat, pert);
    if (extra_cg_z_m > 0.0) {
      EXPECT_NEAR(rig.props.cg_z_m, kTallCgTargetZM, kCgPerturbTolM);
    }

    const std::array<double, kModuleCount> straight_angles = {0.0, 0.0, 0.0,
                                                              0.0};
    const auto fwd_cmd =
        MakeDriveCommands(Mode::kVoltage, kMaxMotorVoltageV, straight_angles);
    rig.ApplyBoth(fwd_cmd);
    for (int t = 0;
         t < kMaxRampTicks && rig.mj_backend.truth().vx_mps < kLaunchSpeedMps;
         ++t) {
      rig.StepBoth(1);
    }
    ASSERT_GE(rig.mj_backend.truth().vx_mps, kLaunchSpeedMps);
    while (rig.dyn_backend.truth().vx_mps < rig.mj_backend.truth().vx_mps) {
      StepBackend(rig.dyn_backend, rig.dyn_state, rig.dyn_now_us,
                  kControlStepUs, 1);
    }

    // Apply full reverse braking voltage (-12 V).
    const auto brake_cmd =
        MakeDriveCommands(Mode::kVoltage, -kMaxMotorVoltageV, straight_angles);
    rig.ApplyBoth(brake_cmd);
    rig.StepBoth(kBrakeSettleTicks);

    const double mj_v0 = rig.mj_backend.truth().vx_mps;
    const double dyn_v0 = rig.dyn_backend.truth().vx_mps;
    std::array<double, kModuleCount> normal_sum_n{};
    // Sample every single 2.5 ms MuJoCo substep to avoid 2:1 aliasing of
    // slipping rear-wheel contact pulses against 5 ms control ticks.
    for (int t = 0; t < kBrakeMeasureSubsteps; ++t) {
      rig.StepBoth(1, kSubstepUs);
      std::array<WheelContactSample, kModuleCount> wc{};
      ASSERT_EQ(rig.plant->QueryWheelContacts(wc), kModuleCount);
      for (std::size_t i = 0; i < kModuleCount; ++i) {
        ASSERT_TRUE(std::isfinite(wc[i].normal_force_n));
        normal_sum_n[i] += static_cast<double>(wc[i].normal_force_n);
      }
    }
    const double mj_v1 = rig.mj_backend.truth().vx_mps;
    const double dyn_v1 = rig.dyn_backend.truth().vx_mps;
    ASSERT_GT(mj_v1, 0.5) << "robot must stay moving forward throughout window";
    const double window_s =
        static_cast<double>(kBrakeMeasureSubsteps) * kSubstepS;
    const double mj_ax = (mj_v1 - mj_v0) / window_s;
    const double dyn_ax = (dyn_v1 - dyn_v0) / window_s;
    const double v_mid = 0.5 * (mj_v0 + mj_v1);
    ASSERT_TRUE(std::isfinite(mj_ax) && std::isfinite(dyn_ax));

    const AnalyticalPrediction pred = PredictStraightOrStrafe(
        rig.props, stiff_bat, DcMotorSpec::KrakenX60(), kStatorLimitA,
        kSupplyLimitA, -kMaxMotorVoltageV, v_mid, /*heading_rad=*/0.0,
        kDriveWheelInertiaKgM2);

    // Quasi-static normal forces evaluated at the exact measured MuJoCo braking
    // deceleration (Level-1 Newton-Euler pitch-moment equilibrium identity).
    std::array<double, kModuleCount> qs_normals_n{};
    QuasiStaticNormalForces(rig.props.total_mass_kg, rig.props.cg_z_m,
                            kModuleXsM.data(), kModuleYsM.data(), kModuleCount,
                            mj_ax, 0.0, qs_normals_n.data(), rig.props.cg_x_m,
                            rig.props.cg_y_m);

    std::array<double, kModuleCount> mj_normals_n{};
    double total_mj_normal_n = 0.0;
    for (std::size_t i = 0; i < kModuleCount; ++i) {
      mj_normals_n[i] =
          normal_sum_n[i] / static_cast<double>(kBrakeMeasureSubsteps);
      total_mj_normal_n += mj_normals_n[i];
    }
    const double mj_front_n = 0.5 * (mj_normals_n[0] + mj_normals_n[1]);
    const double mj_rear_n = 0.5 * (mj_normals_n[2] + mj_normals_n[3]);
    const double qs_front_n = 0.5 * (qs_normals_n[0] + qs_normals_n[1]);
    const double qs_rear_n = 0.5 * (qs_normals_n[2] + qs_normals_n[3]);
    const double static_weight_n = rig.props.total_mass_kg * kGravityMps2;
    const double static_wheel_n =
        static_weight_n / static_cast<double>(kModuleCount);

    std::cout << "[Parity R3 Braking + Weight Transfer cg_z="
              << rig.props.cg_z_m
              << " m] ax: analytical=" << pred.linear_accel_mps2
              << ", dyn=" << dyn_ax << ", mj=" << mj_ax
              << " m/s^2 | N_front: qs=" << qs_front_n
              << " N, mj=" << mj_front_n << " N | N_rear: qs=" << qs_rear_n
              << " N, mj=" << mj_rear_n << " N | sum(N)=" << total_mj_normal_n
              << " N (mg=" << static_weight_n << " N)\n";

    // Braking deceleration parity across all 3 layers.
    EXPECT_LT(mj_ax, -5.0);
    EXPECT_NEAR(mj_ax, pred.linear_accel_mps2,
                kDecelRelTol * std::abs(pred.linear_accel_mps2));
    EXPECT_NEAR(dyn_ax, pred.linear_accel_mps2,
                kDecelRelTol * std::abs(pred.linear_accel_mps2));

    // Weight transfer: front axle loads up strongly, rear axle unloads,
    // total normal force conserves robot weight, and per-axle loads match
    // `QuasiStaticNormalForces` within 5% of static wheel load.
    EXPECT_GT(mj_front_n, 1.3 * static_wheel_n);
    EXPECT_LT(mj_rear_n, 0.7 * static_wheel_n);
    EXPECT_NEAR(total_mj_normal_n, static_weight_n,
                kTotalWeightRelTol * static_weight_n);
    EXPECT_NEAR(mj_front_n, qs_front_n, kNormalForceRelTol * static_wheel_n);
    EXPECT_NEAR(mj_rear_n, qs_rear_n, kNormalForceRelTol * static_wheel_n);
    VerifyPlantHealth(*rig.plant);
  }
}

// REQ-DEV-15, REQ-DEV-26, REQ-DEV-53:
// Regime 4 — Pure yaw spin (angular acceleration & rotational inertia parity).
// Verifies both motor-limited sub-traction torque-current spin (isolating
// composite yaw MOI + reflected wheel inertia 4 * (J_w/r^2) * R_mod^2, with a
// J_w=0 null control) AND traction-limited spin parity.
TEST(SwerveMujocoParityTest, PureYawSpinAndRotationalInertiaParity) {
  constexpr double kSpinStatorLimitA = 100.0;
  constexpr double kSpinSupplyLimitA = 100.0;
  constexpr double kSubTractionTorqueA = 40.0;
  constexpr double kTractionTorqueA = 80.0;
  constexpr int kSubTractionTicks = 6;  // 30 ms clean gripped spin
  constexpr int kTractionTicks = 30;    // 0.15 s steady traction spin
  constexpr double kSubTractionRelTol = 0.03;
  constexpr double kTractionRelTol = 0.04;
  constexpr double kNullRatioTol = 0.03;
  constexpr double kMaxLinearDriftMps = 0.02;

  // Tangent angles for pure CCW (+Z) yaw spin on a square (+-0.30, +-0.30):
  // fl (+0.3, +0.3) -> +135 deg, fr (+0.3, -0.3) -> +45 deg,
  // bl (-0.3, +0.3) -> -135 deg, br (-0.3, -0.3) -> -45 deg.
  const std::array<double, kModuleCount> spin_angles_rad = {
      0.75 * std::numbers::pi,
      0.25 * std::numbers::pi,
      -0.75 * std::numbers::pi,
      -0.25 * std::numbers::pi,
  };

  const Config cfg = MakeSwerveRobotConfig(kSpinStatorLimitA, kSpinSupplyLimitA,
                                           /*foc=*/true);
  const BatteryModel stiff_bat = MakeBatteryModel(/*internal_ohm=*/0.0);

  // 4a. Sub-traction pure torque-current spin: isolates I_z + 4 (J_w/r^2) R^2.
  {
    DualRig rig(cfg, stiff_bat, /*perturbations=*/{},
                /*coupled_wheel_inertia_in_dyn=*/true);
    DualRig null_rig(cfg, stiff_bat, /*perturbations=*/{},
                     /*coupled_wheel_inertia_in_dyn=*/false);
    rig.SteerAndSettle(spin_angles_rad);
    null_rig.SteerAndSettle(spin_angles_rad);

    const auto cmd = MakeDriveCommands(Mode::kTorqueCurrent,
                                       kSubTractionTorqueA, spin_angles_rad);
    rig.ApplyBoth(cmd);
    null_rig.ApplyBoth(cmd);

    const double mj_om0 = rig.mj_backend.truth().omega_radps;
    const double dyn_om0 = rig.dyn_backend.truth().omega_radps;
    const double null_om0 = null_rig.dyn_backend.truth().omega_radps;
    rig.StepBoth(kSubTractionTicks);
    StepBackend(null_rig.dyn_backend, null_rig.dyn_state, null_rig.dyn_now_us,
                kControlStepUs, kSubTractionTicks);

    const double window_s =
        static_cast<double>(kSubTractionTicks) * kControlStepS;
    const double mj_alpha =
        (rig.mj_backend.truth().omega_radps - mj_om0) / window_s;
    const double dyn_alpha =
        (rig.dyn_backend.truth().omega_radps - dyn_om0) / window_s;
    const double null_alpha =
        (null_rig.dyn_backend.truth().omega_radps - null_om0) / window_s;
    ASSERT_TRUE(std::isfinite(mj_alpha) && std::isfinite(dyn_alpha) &&
                std::isfinite(null_alpha));

    const AnalyticalPrediction pred =
        PredictPureYawSpin(rig.props, DcMotorSpec::KrakenX60Foc(),
                           kSubTractionTorqueA, kDriveWheelInertiaKgM2);
    const double r_mod_sq = 2.0 * kModuleHalfSpanM * kModuleHalfSpanM;
    const double reflected_moi =
        static_cast<double>(kModuleCount) *
        (kDriveWheelInertiaKgM2 / (kWheelRadiusM * kWheelRadiusM)) * r_mod_sq;
    const double expected_ratio =
        rig.props.moi_zz_kg_m2 / (rig.props.moi_zz_kg_m2 + reflected_moi);

    std::cout << "[Parity R4a Sub-Traction Yaw Spin 40 A FOC] analytical="
              << pred.angular_accel_radps2 << " rad/s^2, dyn(Jw)=" << dyn_alpha
              << " rad/s^2, mj=" << mj_alpha
              << " rad/s^2 | null(Jw=0)=" << null_alpha
              << " (ratio=" << (mj_alpha / null_alpha)
              << " vs theory=" << expected_ratio << ")\n";

    EXPECT_NEAR(mj_alpha, pred.angular_accel_radps2,
                kSubTractionRelTol * pred.angular_accel_radps2);
    EXPECT_NEAR(dyn_alpha, pred.angular_accel_radps2,
                kSubTractionRelTol * pred.angular_accel_radps2);
    EXPECT_NEAR(mj_alpha, dyn_alpha,
                kSubTractionRelTol * pred.angular_accel_radps2);
    EXPECT_NEAR(mj_alpha / null_alpha, expected_ratio, kNullRatioTol);
    EXPECT_LT(std::hypot(rig.mj_backend.truth().vx_mps,
                         rig.mj_backend.truth().vy_mps),
              kMaxLinearDriftMps);
    VerifyPlantHealth(*rig.plant);
  }

  // 4b. Traction-limited pure yaw spin at 80 A (F_motor = 206 N > 162 N).
  {
    DualRig rig(cfg, stiff_bat);
    rig.SteerAndSettle(spin_angles_rad);
    const auto cmd = MakeDriveCommands(Mode::kTorqueCurrent, kTractionTorqueA,
                                       spin_angles_rad);
    rig.ApplyBoth(cmd);
    const double mj_om0 = rig.mj_backend.truth().omega_radps;
    const double dyn_om0 = rig.dyn_backend.truth().omega_radps;
    rig.StepBoth(kTractionTicks);
    const double window_s = static_cast<double>(kTractionTicks) * kControlStepS;
    const double mj_alpha =
        (rig.mj_backend.truth().omega_radps - mj_om0) / window_s;
    const double dyn_alpha =
        (rig.dyn_backend.truth().omega_radps - dyn_om0) / window_s;
    const AnalyticalPrediction pred =
        PredictPureYawSpin(rig.props, DcMotorSpec::KrakenX60Foc(),
                           kTractionTorqueA, kDriveWheelInertiaKgM2);

    // Compute true world-frame COM velocity: v_com = v_origin + omega x r_com.
    const int root = rig.plant->robot_root_body();
    const mjData* d = rig.plant->data();
    const double rx_m = d->subtree_com[3 * root + 0] - d->xpos[3 * root + 0];
    const double ry_m = d->subtree_com[3 * root + 1] - d->xpos[3 * root + 1];
    const double om_radps = rig.mj_backend.truth().omega_radps;
    const double v_com_x = rig.mj_backend.truth().vx_mps - om_radps * ry_m;
    const double v_com_y = rig.mj_backend.truth().vy_mps + om_radps * rx_m;
    const double mj_com_drift_mps = std::hypot(v_com_x, v_com_y);
    const double mj_rim_speed_mps =
        std::abs(om_radps) * std::hypot(kModuleHalfSpanM, kModuleHalfSpanM);
    std::cout << "[Parity R4b Traction-Limited Yaw Spin 80 A] analytical="
              << pred.angular_accel_radps2 << " rad/s^2, dyn=" << dyn_alpha
              << " rad/s^2, mj=" << mj_alpha
              << " rad/s^2 | com_drift=" << mj_com_drift_mps
              << " m/s, origin_drift="
              << std::hypot(rig.mj_backend.truth().vx_mps,
                            rig.mj_backend.truth().vy_mps)
              << " m/s (rim=" << mj_rim_speed_mps << " m/s)\n";

    EXPECT_NEAR(mj_alpha, pred.angular_accel_radps2,
                kTractionRelTol * pred.angular_accel_radps2);
    EXPECT_NEAR(dyn_alpha, pred.angular_accel_radps2,
                kTractionRelTol * pred.angular_accel_radps2);
    // COM translational drift stays tiny relative to wheel rim speed (small
    // residual is physical from swerve_robot.xml's +4.8 mm forward CG offset
    // shifting front-axle traction by +1.6% during slipping spin).
    constexpr double kMaxComDriftFractionOfRim = 0.05;
    EXPECT_LT(mj_com_drift_mps, kMaxComDriftFractionOfRim * mj_rim_speed_mps);
    VerifyPlantHealth(*rig.plant);
  }
}

// REQ-DEV-15, REQ-DEV-26, REQ-DEV-53:
// Regime 5 — Diagonal 45-deg strafe (elliptic friction cone isotropy +
// dt-independent lateral slip parity at dt = 5 ms vs 20 ms under 2-deg steer
// misalignment).
TEST(SwerveMujocoParityTest,
     DiagonalStrafeIsotropyAndTimestepIndependentSlipParity) {
  constexpr double kLaunchStatorA = 80.0;
  constexpr double kLaunchSupplyA = 80.0;
  constexpr double kDiagAngleRad = 0.25 * std::numbers::pi;
  constexpr int kWarmupTicks = 4;    // 20 ms
  constexpr int kMeasureTicks = 40;  // 0.20 s steady traction window
  constexpr double kHeadingTolDeg = 1.0;
  constexpr double kIsotropyRelTol = 0.03;
  constexpr double kAccelRelTol = 0.04;

  const Config cfg =
      MakeSwerveRobotConfig(kLaunchStatorA, kLaunchSupplyA, /*foc=*/true);
  const BatteryModel bat = MakeBatteryModel();

  // 5a. Measure 0-deg straight traction launch magnitude in MuJoCo over the
  // identical 0.20 s window for direct elliptic-cone isotropy comparison.
  double mj_straight_a = 0.0;
  {
    DualRig straight_rig(cfg, bat);
    const std::array<double, kModuleCount> zero_angles = {0.0, 0.0, 0.0, 0.0};
    straight_rig.ApplyBoth(
        MakeDriveCommands(Mode::kVoltage, kMaxMotorVoltageV, zero_angles));
    straight_rig.StepBoth(kWarmupTicks);
    const double v0 = straight_rig.mj_backend.truth().vx_mps;
    straight_rig.StepBoth(kMeasureTicks);
    const double v1 = straight_rig.mj_backend.truth().vx_mps;
    mj_straight_a =
        (v1 - v0) / (static_cast<double>(kMeasureTicks) * kControlStepS);
  }

  // 5b. 45-deg diagonal traction-limited launch across all 3 layers.
  {
    DualRig diag_rig(cfg, bat);
    const std::array<double, kModuleCount> diag_angles = {
        kDiagAngleRad, kDiagAngleRad, kDiagAngleRad, kDiagAngleRad};
    diag_rig.SteerAndSettle(diag_angles);
    diag_rig.ApplyBoth(
        MakeDriveCommands(Mode::kVoltage, kMaxMotorVoltageV, diag_angles));

    diag_rig.StepBoth(kWarmupTicks);
    const double mj_vx0 = diag_rig.mj_backend.truth().vx_mps;
    const double mj_vy0 = diag_rig.mj_backend.truth().vy_mps;
    const double dyn_vx0 = diag_rig.dyn_backend.truth().vx_mps;
    const double dyn_vy0 = diag_rig.dyn_backend.truth().vy_mps;
    diag_rig.StepBoth(kMeasureTicks);
    const double mj_vx1 = diag_rig.mj_backend.truth().vx_mps;
    const double mj_vy1 = diag_rig.mj_backend.truth().vy_mps;
    const double dyn_vx1 = diag_rig.dyn_backend.truth().vx_mps;
    const double dyn_vy1 = diag_rig.dyn_backend.truth().vy_mps;

    const double window_s = static_cast<double>(kMeasureTicks) * kControlStepS;
    const double mj_ax = (mj_vx1 - mj_vx0) / window_s;
    const double mj_ay = (mj_vy1 - mj_vy0) / window_s;
    const double dyn_ax = (dyn_vx1 - dyn_vx0) / window_s;
    const double dyn_ay = (dyn_vy1 - dyn_vy0) / window_s;
    const double mj_a_mag = std::hypot(mj_ax, mj_ay);
    const double dyn_a_mag = std::hypot(dyn_ax, dyn_ay);
    const double mj_heading_deg = std::atan2(mj_ay, mj_ax) * kDegPerRad;
    const double dyn_heading_deg = std::atan2(dyn_ay, dyn_ax) * kDegPerRad;
    const double v_mid =
        0.5 * (std::hypot(mj_vx0, mj_vy0) + std::hypot(mj_vx1, mj_vy1));
    ASSERT_TRUE(std::isfinite(mj_a_mag) && std::isfinite(dyn_a_mag));

    const AnalyticalPrediction pred = PredictStraightOrStrafe(
        diag_rig.props, bat, DcMotorSpec::KrakenX60Foc(), kLaunchStatorA,
        kLaunchSupplyA, kMaxMotorVoltageV, v_mid, kDiagAngleRad,
        kDriveWheelInertiaKgM2);

    std::cout << "[Parity R5a Diagonal 45-deg Strafe] analytical="
              << pred.linear_accel_mps2 << " m/s^2, dyn=" << dyn_a_mag
              << " m/s^2 (" << dyn_heading_deg << " deg), mj=" << mj_a_mag
              << " m/s^2 (" << mj_heading_deg
              << " deg) | isotropy diag/straight=" << (mj_a_mag / mj_straight_a)
              << "\n";

    EXPECT_NEAR(mj_heading_deg, 45.0, kHeadingTolDeg);
    EXPECT_NEAR(dyn_heading_deg, 45.0, kHeadingTolDeg);
    // Elliptic friction cone isotropy: 45-deg diagonal traction equals 0-deg
    // straight traction (pyramidal cones inflate diagonal traction by sqrt(2)).
    EXPECT_NEAR(mj_a_mag, mj_straight_a, kIsotropyRelTol * mj_straight_a);
    EXPECT_NEAR(mj_a_mag, pred.linear_accel_mps2,
                kAccelRelTol * pred.linear_accel_mps2);
    EXPECT_NEAR(dyn_a_mag, pred.linear_accel_mps2,
                kAccelRelTol * pred.linear_accel_mps2);
    VerifyPlantHealth(*diag_rig.plant);
  }

  // 5c. dt-independent lateral slip parity at 3.0 m/s under a 2-deg steer
  // misalignment (actuation-conditioned on a stiff bus so transient steer
  // current does not confound tire-slip parity): StepChassisDynamic at dt=5 ms
  // vs dt=20 ms agrees within 2% and matches MujocoPlant without traction
  // collapse.
  {
    constexpr double kMisalignRad = 2.0 * kRadPerDeg;
    constexpr double kSlipStatorA = 80.0;
    constexpr double kSlipSupplyA = 40.0;
    constexpr double kCruiseSpeedMps = 3.0;
    constexpr double kWindowS = 0.040;
    constexpr double kDtInvarianceRelTol = 0.02;
    constexpr double kCrossLayerRelTol = 0.05;
    constexpr int kMaxCruiseTicks = 300;

    const Config slip_cfg =
        MakeSwerveRobotConfig(kSlipStatorA, kSlipSupplyA, /*foc=*/true);
    const BatteryModel stiff_bat = MakeBatteryModel(/*internal_ohm=*/0.0);
    const std::array<double, kModuleCount> straight_angles = {0.0, 0.0, 0.0,
                                                              0.0};
    const std::array<double, kModuleCount> misaligned_angles = {
        kMisalignRad, kMisalignRad, kMisalignRad, kMisalignRad};

    auto run_dyn_dt = [&](uint64_t step_us, double step_s,
                          const CompiledChassisProperties& props) {
      PhysicsSimBackend b(PhysicsOptions{.wheel_radius_m = kWheelRadiusM});
      b.SetSwerveModules(MakeSwerveModuleSpecs());
      b.SetChassisDynamics(ChassisDynamics{
          .mass_kg = props.total_mass_kg,
          .moment_of_inertia_kg_m2 = props.moi_zz_kg_m2,
          .traction_coefficient = kTractionMu,
          .cg_height_m = props.cg_z_m,
      });
      b.SetBatteryModel(stiff_bat);
      b.SetMechanisms(MakeDriveWheelInertiaSpecs());
      EXPECT_TRUE(b.Configure(slip_cfg));
      State s{};
      uint64_t now_us = 0;
      StepBackend(b, s, now_us, step_us, 1);
      const auto ramp_cmd =
          MakeDriveCommands(Mode::kVoltage, kMaxMotorVoltageV, straight_angles);
      EXPECT_TRUE(b.Apply(ramp_cmd));
      for (int t = 0; t < kMaxCruiseTicks && b.truth().vx_mps < kCruiseSpeedMps;
           ++t) {
        StepBackend(b, s, now_us, step_us, 1);
      }
      const auto mis_cmd = MakeDriveCommands(Mode::kVoltage, kMaxMotorVoltageV,
                                             misaligned_angles);
      EXPECT_TRUE(b.Apply(mis_cmd));
      const int n_steps =
          std::max(1, static_cast<int>(std::lround(kWindowS / step_s)));
      const double vx0 = b.truth().vx_mps;
      StepBackend(b, s, now_us, step_us, n_steps);
      return (b.truth().vx_mps - vx0) / (static_cast<double>(n_steps) * step_s);
    };

    DualRig mj_rig(slip_cfg, stiff_bat);
    const auto ramp_cmd =
        MakeDriveCommands(Mode::kVoltage, kMaxMotorVoltageV, straight_angles);
    mj_rig.ApplyBoth(ramp_cmd);
    for (int t = 0; t < kMaxCruiseTicks &&
                    mj_rig.mj_backend.truth().vx_mps < kCruiseSpeedMps;
         ++t) {
      StepBackend(mj_rig.mj_backend, mj_rig.mj_state, mj_rig.mj_now_us,
                  kControlStepUs, 1);
    }
    const auto mis_cmd =
        MakeDriveCommands(Mode::kVoltage, kMaxMotorVoltageV, misaligned_angles);
    ASSERT_TRUE(mj_rig.mj_backend.Apply(mis_cmd));
    const double mj_vx0 = mj_rig.mj_backend.truth().vx_mps;
    constexpr int kFineTicks = 8;  // 40 ms
    StepBackend(mj_rig.mj_backend, mj_rig.mj_state, mj_rig.mj_now_us,
                kControlStepUs, kFineTicks);
    const double mj_ax = (mj_rig.mj_backend.truth().vx_mps - mj_vx0) / kWindowS;

    const double dyn_5ms_ax =
        run_dyn_dt(kControlStepUs, kControlStepS, mj_rig.props);
    const double dyn_20ms_ax =
        run_dyn_dt(kCoarseStepUs, kCoarseStepS, mj_rig.props);
    ASSERT_TRUE(std::isfinite(mj_ax) && std::isfinite(dyn_5ms_ax) &&
                std::isfinite(dyn_20ms_ax));

    std::cout << "[Parity R5b 2-deg Misalignment dt-Invariance @ 3.0 m/s] "
                 "dyn(5ms)="
              << dyn_5ms_ax << " m/s^2, dyn(20ms)=" << dyn_20ms_ax
              << " m/s^2, mj=" << mj_ax << " m/s^2\n";

    EXPECT_GT(mj_ax, 2.0);
    EXPECT_NEAR(dyn_5ms_ax, dyn_20ms_ax, kDtInvarianceRelTol * dyn_5ms_ax);
    EXPECT_NEAR(mj_ax, dyn_5ms_ax, kCrossLayerRelTol * mj_ax);
    VerifyPlantHealth(*mj_rig.plant);
  }
}

}  // namespace
}  // namespace talos::simulation::mujoco
