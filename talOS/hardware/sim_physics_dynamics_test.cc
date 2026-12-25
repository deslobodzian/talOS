// World kinematics, rigid-body mechanism ODE, battery sag & brownout
// hysteresis, and swerve chassis dynamics tests for PhysicsSimBackend.
// All tests step an explicit sim clock; no wall-clock, no sockets, no live sim.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <tuple>
#include <vector>

#include "sim_physics.h"
#include "sim_physics_test_support.h"

namespace talos::hardware {
namespace {

using namespace sim_physics_test;  // NOLINT(google-build-using-namespace)

std::array<MotorRequest, kMaxMotors> FourDriveVoltageCmd(double volts) {
  std::array<MotorRequest, kMaxMotors> cmd{};
  for (std::size_t i = 0; i < 4; ++i) {
    cmd[2 * i] = Voltage(static_cast<uint16_t>(2 * i + 1), volts);
  }
  return cmd;
}

// Four independently controlled modules; all observations cross Read() with
// an explicit sim clock. Non-centered layouts exercise translation elimination
// in the chassis least-squares solve rather than assuming symmetry.
struct WorldFixture {
  static constexpr double kTau = kTauRad;
  static constexpr double kRadius = 0.0508;
  PhysicsSimBackend backend;
  State state{};
  uint64_t now_us{};
  std::array<MotorRequest, kMaxMotors> commands{};
  std::array<double, 4> x{0.3, 0.3, -0.3, -0.3};
  std::array<double, 4> y{0.3, -0.3, 0.3, -0.3};

  explicit WorldFixture(sim::PhysicsOptions options = {},
                        bool off_center = false)
      : backend{options} {
    Config config;
    for (std::size_t i = 0; i < 4; ++i) {
      auto drive = TestMotor(2 * i + 1, "drive", static_cast<int>(2 * i + 1));
      auto steer = TestMotor(2 * i + 2, "steer", static_cast<int>(2 * i + 2));
      drive.name += std::to_string(i);
      steer.name += std::to_string(i);
      steer.slots[0].p = 1.0;
      config.motors.push_back(drive);
      config.motors.push_back(steer);
    }
    config.sensors.push_back(PigeonSensor(20, "imu", 30));
    EXPECT_TRUE(backend.Configure(config));
    for (std::size_t i = 0; i < 4; ++i) {
      if (off_center) {
        x[i] += 0.15;
        y[i] += 0.07;
      }
      backend.SetSwerveModuleGeometry(2 * i + 1, 2 * i + 2, x[i], y[i]);
    }
    StepBackend(backend, state, now_us, 5000, 1);
  }

  void Drive(double vx, double vy, double omega) {
    for (std::size_t i = 0; i < 4; ++i) {
      const double wheel_vx = vx - omega * y[i];
      const double wheel_vy = vy + omega * x[i];
      commands[2 * i + 1] = PositionReq(static_cast<uint16_t>(2 * i + 2),
                                        std::atan2(wheel_vy, wheel_vx) / kTau);
    }
    EXPECT_TRUE(backend.Apply(commands));
    Advance(2000);  // Settle azimuths before applying drive power.
    for (std::size_t i = 0; i < 4; ++i) {
      const double speed = std::hypot(vx - omega * y[i], vy + omega * x[i]);
      // Duty scales the resting supply; free speed is 100 rps at 12 V.
      commands[2 * i] = Duty(2 * i + 1, speed / (100.0 * kTau * kRadius) *
                                            12.0 / kSimRestingSupplyV);
    }
    EXPECT_TRUE(backend.Apply(commands));
  }

  void Advance(int steps) { StepBackend(backend, state, now_us, 5000, steps); }
};

TEST(SimWorld, ZeroErrorStraightRotationAndArcMatchCommandedChassisMotion) {
  for (const auto& [vx, vy, omega] :
       {std::tuple{1.0, 0.0, 0.0}, std::tuple{0.0, 0.0, 0.8},
        std::tuple{0.8, 0.3, 0.6}}) {
    WorldFixture world{
        {.start_x_m = 2.0, .start_y_m = 3.0, .start_yaw_rad = 0.0}, true};
    world.Drive(vx, vy, omega);
    world.Advance(400);  // Reach steady commanded speed.
    const auto before = world.backend.truth();
    world.Advance(200);
    const auto& after = world.backend.truth();
    const double sinc = omega == 0.0 ? 1.0 : std::sin(omega) / omega;
    const double cosc = omega == 0.0 ? 0.0 : (1.0 - std::cos(omega)) / omega;
    const double dx = sinc * vx - cosc * vy;
    const double dy = cosc * vx + sinc * vy;
    EXPECT_NEAR(after.x_m,
                before.x_m + std::cos(before.yaw_rad) * dx -
                    std::sin(before.yaw_rad) * dy,
                1e-8);
    EXPECT_NEAR(after.y_m,
                before.y_m + std::sin(before.yaw_rad) * dx +
                    std::cos(before.yaw_rad) * dy,
                1e-8);
    EXPECT_NEAR(after.yaw_rad, before.yaw_rad + omega, 1e-8);
    EXPECT_NEAR(after.vx_mps,
                std::cos(after.yaw_rad) * vx - std::sin(after.yaw_rad) * vy,
                1e-8);
    EXPECT_NEAR(after.vy_mps,
                std::sin(after.yaw_rad) * vx + std::cos(after.yaw_rad) * vy,
                1e-8);
    EXPECT_NEAR(after.omega_radps, omega, 1e-8);
    EXPECT_NEAR(world.state.sensors[0].position_rot,
                after.yaw_rad / WorldFixture::kTau, 1e-12);
    EXPECT_NEAR(world.state.sensors[0].velocity_rps, omega / WorldFixture::kTau,
                1e-8);
  }
}

TEST(SimWorld, RadiusErrorChangesGroundTravelButNotWheelEncoders) {
  WorldFixture nominal;
  WorldFixture larger{{.wheel_radius_error_frac = 0.2}};
  nominal.Drive(1.0, 0.0, 0.0);
  larger.Drive(1.0, 0.0, 0.0);
  nominal.Advance(400);
  larger.Advance(400);
  const double odometric_travel = larger.state.motors[0].position_rot *
                                  WorldFixture::kTau * WorldFixture::kRadius;
  EXPECT_NEAR(larger.backend.truth().x_m, 1.2 * odometric_travel, 1e-10);
  EXPECT_DOUBLE_EQ(larger.state.motors[0].position_rot,
                   nominal.state.motors[0].position_rot);
  EXPECT_DOUBLE_EQ(larger.state.motors[0].velocity_rps,
                   nominal.state.motors[0].velocity_rps);
  EXPECT_NEAR(nominal.backend.truth().x_m, odometric_travel, 1e-10);
}

TEST(SimWorld, SlipReducesTravelOnlyDuringWheelAcceleration) {
  WorldFixture nominal;
  WorldFixture slipping{{.wheel_slip_gain = 0.3}};
  nominal.Drive(1.0, 0.0, 0.0);
  slipping.Drive(1.0, 0.0, 0.0);
  nominal.Advance(40);
  slipping.Advance(40);
  EXPECT_LT(slipping.backend.truth().x_m, nominal.backend.truth().x_m);
  EXPECT_DOUBLE_EQ(slipping.state.motors[0].position_rot,
                   nominal.state.motors[0].position_rot);
  nominal.Advance(360);
  slipping.Advance(360);
  const double nominal_before = nominal.backend.truth().x_m;
  const double slip_before = slipping.backend.truth().x_m;
  nominal.Advance(200);
  slipping.Advance(200);
  EXPECT_NEAR(slipping.backend.truth().x_m - slip_before,
              nominal.backend.truth().x_m - nominal_before, 1e-10);
  EXPECT_NEAR(slipping.backend.truth().vx_mps, 1.0, 1e-10);
}

TEST(SimWorld, GyroDriftIsLinearAndDoesNotRotatePhysicalTruth) {
  WorldFixture world{{.gyro_drift_radps = 0.03}};
  for (int second = 1; second <= 3; ++second) {
    world.Advance(200);
    const auto& truth = world.backend.truth();
    EXPECT_DOUBLE_EQ(truth.yaw_rad, 0.0);
    EXPECT_NEAR(world.state.sensors[0].position_rot * WorldFixture::kTau -
                    truth.yaw_rad,
                0.03 * second, 1e-12);
    EXPECT_NEAR(world.state.sensors[0].velocity_rps, 0.03 / WorldFixture::kTau,
                1e-12);
  }
}

TEST(SimWorld, StartPoseSurvivesControllerRestartWhileReportedGyroZeroes) {
  WorldFixture world{
      {.start_x_m = 2.0, .start_y_m = 4.0, .start_yaw_rad = 0.7}};
  EXPECT_DOUBLE_EQ(world.backend.truth().x_m, 2.0);
  EXPECT_DOUBLE_EQ(world.backend.truth().y_m, 4.0);
  EXPECT_DOUBLE_EQ(world.backend.truth().yaw_rad, 0.7);
  EXPECT_DOUBLE_EQ(world.state.sensors[0].position_rot, 0.0);
  world.Drive(1.0, 0.0, 0.3);
  world.Advance(200);
  const auto before = world.backend.truth();
  world.backend.RestartController();
  world.Advance(1);
  const auto& after = world.backend.truth();
  EXPECT_DOUBLE_EQ(after.x_m, before.x_m);
  EXPECT_DOUBLE_EQ(after.y_m, before.y_m);
  EXPECT_DOUBLE_EQ(after.yaw_rad, before.yaw_rad);
  EXPECT_DOUBLE_EQ(after.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(after.vy_mps, 0.0);
  EXPECT_DOUBLE_EQ(after.omega_radps, 0.0);
  EXPECT_DOUBLE_EQ(world.state.sensors[0].position_rot, 0.0);
  EXPECT_DOUBLE_EQ(world.state.sensors[0].velocity_rps, 0.0);
  EXPECT_DOUBLE_EQ(world.state.motors[0].position_rot, 0.0);
  EXPECT_DOUBLE_EQ(world.state.motors[0].velocity_rps, 0.0);
}

TEST(SimWorld, ExplicitGyroOverridesDoNotTeleportTruth) {
  WorldFixture world{{.start_yaw_rad = 0.7}};
  world.backend.SetGyro(2.0, -0.25);
  world.Advance(200);
  EXPECT_DOUBLE_EQ(world.backend.truth().yaw_rad, 0.7);
  EXPECT_NEAR(world.state.sensors[0].position_rot, 1.75, 1e-12);
  EXPECT_DOUBLE_EQ(world.state.sensors[0].velocity_rps, -0.25);
}

// REQ-DEV-05, REQ-DEV-23: physics uses configured wheel_radius_m and explicit
// swerve module coordinates instead of hard-coded 0.0508 m / ±0.30 m, overrides
// inferred conventional-name placement without duplicating modules, and keeps
// the explicit geometry across a later Configure() (pushed config).
TEST(SimWorld, SecondGeometryControlsLinearAndYawMotionAndSurvivesReconfigure) {
  static constexpr double kTau = WorldFixture::kTau;
  static constexpr double kWheelRadius = 0.06;
  const std::array<const char*, 4> names{"front_left", "front_right",
                                         "back_left", "back_right"};
  const std::array<double, 4> xs{0.40, 0.40, -0.40, -0.40};
  const std::array<double, 4> ys{0.25, -0.25, 0.25, -0.25};

  Config config;
  std::vector<sim::SwerveModuleSpec> specs;
  for (std::size_t i = 0; i < 4; ++i) {
    auto drive = TestMotor(2 * i + 1, "drive", static_cast<int>(2 * i + 1));
    drive.name = std::string(names[i]) + "_drive";
    auto steer = TestMotor(2 * i + 2, "steer", static_cast<int>(2 * i + 2));
    steer.name = std::string(names[i]) + "_steer";
    steer.slots[0].p = 1.0;
    config.motors.push_back(drive);
    config.motors.push_back(steer);
    specs.push_back({drive.name.str(), steer.name.str(), xs[i], ys[i]});
  }
  config.sensors.push_back({20, "imu", SensorKind::kPigeon2, 30, "can_s2"});

  PhysicsSimBackend backend{{.wheel_radius_m = kWheelRadius}};
  backend.SetSwerveModules(specs);
  ASSERT_TRUE(backend.Configure(config));
  // Simulate a later config pushed over the wire: explicit module geometry
  // must survive without falling back to ±0.30 m inference.
  ASSERT_TRUE(backend.Configure(config));

  State state{};
  uint64_t now_us = 0;
  std::array<MotorRequest, kMaxMotors> commands{};
  auto drive_chassis = [&](double vx, double vy, double omega) {
    for (std::size_t i = 0; i < 4; ++i) {
      const double wheel_vx = vx - omega * ys[i];
      const double wheel_vy = vy + omega * xs[i];
      commands[2 * i] = MotorRequest{static_cast<uint16_t>(2 * i + 1),
                                     Mode::kNeutral, 0, 0.0, 0.0};
      commands[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition,
                             0, std::atan2(wheel_vy, wheel_vx) / kTau, 0.0};
    }
    ASSERT_TRUE(backend.Apply(commands));
    StepBackend(backend, state, now_us, 5000, 2000);
    for (std::size_t i = 0; i < 4; ++i) {
      const double speed = std::hypot(vx - omega * ys[i], vy + omega * xs[i]);
      commands[2 * i] = Duty(2 * i + 1, speed / (100.0 * kTau * kWheelRadius) *
                                            12.0 / kSimRestingSupplyV);
    }
    ASSERT_TRUE(backend.Apply(commands));
    StepBackend(backend, state, now_us, 5000, 400);
  };

  // Pure linear translation: ground speed scales with 0.06 m, not 0.0508 m.
  drive_chassis(1.2, 0.0, 0.0);
  const auto before_linear = backend.truth();
  StepBackend(backend, state, now_us, 5000, 200);
  const auto after_linear = backend.truth();
  EXPECT_NEAR(after_linear.x_m - before_linear.x_m, 1.2, 1e-8);
  EXPECT_NEAR(after_linear.y_m - before_linear.y_m, 0.0, 1e-8);
  EXPECT_NEAR(after_linear.vx_mps, 1.2, 1e-8);
  EXPECT_NEAR(after_linear.omega_radps, 0.0, 1e-8);
  EXPECT_NEAR(state.motors[0].velocity_rps * kTau * kWheelRadius, 1.2, 1e-8);

  // Pure yaw rotation: angular velocity matches (±0.40, ±0.25) and 0.06 m,
  // not inferred ±0.30 m or duplicated modules.
  drive_chassis(0.0, 0.0, 0.9);
  const auto before_rot = backend.truth();
  StepBackend(backend, state, now_us, 5000, 200);
  const auto after_rot = backend.truth();
  EXPECT_NEAR(after_rot.yaw_rad - before_rot.yaw_rad, 0.9, 1e-8);
  EXPECT_NEAR(after_rot.omega_radps, 0.9, 1e-8);
  EXPECT_NEAR(state.sensors[0].velocity_rps, 0.9 / kTau, 1e-8);
  EXPECT_NEAR(after_rot.x_m - before_rot.x_m, 0.0, 1e-8);
  EXPECT_NEAR(after_rot.y_m - before_rot.y_m, 0.0, 1e-8);

  // Non-positive or non-finite wheel_radius_m falls back to 0.0508 m.
  for (const double bad_radius :
       {0.0, -0.06, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()}) {
    WorldFixture fallback{{.wheel_radius_m = bad_radius}};
    fallback.Drive(1.0, 0.0, 0.0);
    fallback.Advance(400);
    EXPECT_NEAR(fallback.backend.truth().vx_mps, 1.0, 1e-8);
  }
}

// REQ-DEV-10, REQ-DEV-05: StepChassis applies drive motor inversion, steer
// motor inversion, and remote CANcoder direction + offset_rot, matching
// PhoenixBackend's chassis kinematics.
TEST(SimWorld,
     StepChassisAppliesDriveInversionSteerInversionAndCancoderOffset) {
  // Remote-CANcoder swerve with alternating drive inversion, inverted steer,
  // and nonzero CANcoder offset_rot drives CCW yaw cleanly (matching
  // PhoenixBackendPigeon.SwerveRemoteCancoderWithMagnetOffsetAndInversionDrivesYawCcw).
  {
    Config config;
    const std::array<const char*, 4> names{"front_left", "front_right",
                                           "back_left", "back_right"};
    const std::array<double, 4> spin_angles{0.375, 0.125, -0.375, -0.125};
    for (std::size_t i = 0; i < names.size(); ++i) {
      const auto enc_id = static_cast<uint16_t>(10 + i);
      SensorConfig enc{enc_id, std::string(names[i]) + "_enc",
                       SensorKind::kCANcoder, static_cast<int>(10 + i),
                       "can_s2"};
      enc.inverted = true;
      enc.offset_rot = 0.25;
      config.sensors.push_back(enc);

      auto drive = TestMotor(static_cast<uint16_t>(2 * i + 1), "drive",
                             static_cast<int>(2 * i + 1));
      drive.name = std::string(names[i]) + "_drive";
      drive.inverted = (i % 2 == 1);
      drive.sensor_to_mechanism_ratio = 6.75;

      auto steer = TestMotor(static_cast<uint16_t>(2 * i + 2), "steer",
                             static_cast<int>(2 * i + 2));
      steer.name = std::string(names[i]) + "_steer";
      steer.inverted = true;
      steer.feedback = Feedback::kRemoteCANcoder;
      steer.feedback_sensor_id = enc_id;
      steer.rotor_to_sensor_ratio = 12.8;
      steer.continuous_wrap = true;
      steer.slots[0].p = 12.0;

      config.motors.push_back(drive);
      config.motors.push_back(steer);
    }
    config.sensors.push_back({20, "imu", SensorKind::kPigeon2, 30, "can_s2"});

    PhysicsSimBackend backend;
    ASSERT_TRUE(backend.Configure(config));
    std::array<MotorRequest, kMaxMotors> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        spin_angles[i], 0.0};
    }
    ASSERT_TRUE(backend.Apply(cmd));
    State state{};
    uint64_t now_us = 0;
    StepBackend(backend, state, now_us, 5000, 400);
    for (std::size_t i = 0; i < 4; ++i) {
      EXPECT_NEAR(
          std::remainder(state.sensors[i].position_rot - spin_angles[i], 1.0),
          0.0, 0.02)
          << "corner " << i;
    }
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, 6.0,
                    0.0};
    }
    ASSERT_TRUE(backend.Apply(cmd));
    StepBackend(backend, state, now_us, 5000, 200);
    EXPECT_GT(backend.truth().omega_radps, 0.5);
    EXPECT_GT(backend.truth().yaw_rad, 0.2);
    EXPECT_GT(state.sensors[4].velocity_rps, 0.1);
    EXPECT_GT(state.sensors[4].position_rot, 0.05);
  }

  // Inverted rotor-feedback drive and steer motors translate in the commanded
  // robot-frame direction (+y left when steered to +0.25 rot).
  {
    Config config;
    const std::array<const char*, 4> names{"front_left", "front_right",
                                           "back_left", "back_right"};
    for (std::size_t i = 0; i < names.size(); ++i) {
      auto drive = TestMotor(static_cast<uint16_t>(2 * i + 1), "drive",
                             static_cast<int>(2 * i + 1));
      drive.name = std::string(names[i]) + "_drive";
      drive.inverted = true;
      drive.sensor_to_mechanism_ratio = 6.75;
      auto steer = TestMotor(static_cast<uint16_t>(2 * i + 2), "steer",
                             static_cast<int>(2 * i + 2));
      steer.name = std::string(names[i]) + "_steer";
      steer.inverted = true;
      steer.slots[0].p = 12.0;
      config.motors.push_back(drive);
      config.motors.push_back(steer);
    }
    PhysicsSimBackend backend;
    ASSERT_TRUE(backend.Configure(config));
    std::array<MotorRequest, kMaxMotors> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kPosition, 0,
                        0.25, 0.0};
    }
    ASSERT_TRUE(backend.Apply(cmd));
    State state{};
    uint64_t now_us = 0;
    StepBackend(backend, state, now_us, 5000, 400);
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kVoltage, 0, 6.0,
                    0.0};
    }
    ASSERT_TRUE(backend.Apply(cmd));
    StepBackend(backend, state, now_us, 5000, 200);
    EXPECT_GT(backend.truth().vy_mps, 1.0);
    EXPECT_GT(backend.truth().y_m, 0.5);
    EXPECT_NEAR(backend.truth().vx_mps, 0.0, 1e-2);
    EXPECT_NEAR(backend.truth().omega_radps, 0.0, 1e-2);
  }
}

Config FourCornerSwerveConfig(double gear_ratio = 6.75,
                              double stator_limit_a = 80.0,
                              double supply_limit_a = 400.0) {
  Config config;
  config.commissioned = true;
  config.command_timeout_us = 100000;
  for (std::size_t i = 0; i < kSwerveCornerNames.size(); ++i) {
    auto drive = TestMotor(static_cast<uint16_t>(2 * i + 1), "drive",
                           static_cast<int>(2 * i + 1));
    drive.name = std::string(kSwerveCornerNames[i]) + "_drive";
    drive.sensor_to_mechanism_ratio = gear_ratio;
    drive.stator_limit_a = stator_limit_a;
    drive.supply_limit_a = supply_limit_a;
    drive.max_voltage = 12.0;

    auto steer = TestMotor(static_cast<uint16_t>(2 * i + 2), "steer",
                           static_cast<int>(2 * i + 2));
    steer.name = std::string(kSwerveCornerNames[i]) + "_steer";
    steer.continuous_wrap = true;
    steer.slots[0].p = 20.0;
    steer.slots[0].d = 0.2;
    steer.stator_limit_a = 80.0;
    steer.supply_limit_a = 80.0;

    config.motors.push_back(drive);
    config.motors.push_back(steer);
  }
  config.sensors.push_back(PigeonSensor(20, "imu", 30));
  return config;
}

// REQ-DEV-10: Rigid-body mechanism ODE obeys analytical current-limited
// flywheel spin-up (delta_omega ~= (G * k_t * I_lim / J_mech) * dt), scales
// monotonically in inertia J and gear ratio G, honors static friction stiction,
// and survives Configure().
TEST(SimMechanismOde, FlywheelSpinUpInertiaGearingAndStaticFriction) {
  constexpr double kGear = 2.0;
  constexpr double kInertia = 0.02;
  constexpr double kStatorLimit = 40.0;
  constexpr double kDt = 0.05;  // 10 x 5 ms
  const sim::MotorModel x60 = sim::MotorModelFor(MotorType::kKrakenX60);
  const double expected_delta_rps =
      (kGear * x60.torque_constant_nm_per_a() * kStatorLimit / kInertia) * kDt /
      kTauRad;

  Config cfg = SingleMotorConfig();
  cfg.motors[0].sensor_to_mechanism_ratio = kGear;
  cfg.motors[0].stator_limit_a = kStatorLimit;
  cfg.motors[0].supply_limit_a = 400.0;

  // SetMechanisms before Configure() must survive Configure().
  PhysicsRig rig;
  rig.backend.SetMechanisms({{.motor = "roller",
                              .inertia_kg_m2 = kInertia,
                              .load = sim::LoadKind::kFlywheel}});
  ASSERT_TRUE(rig.Configure(cfg));
  ASSERT_TRUE(rig.Apply(Voltage(1, 12.0)));
  rig.Step(1);   // dt = 0
  rig.Step(10);  // 50 ms
  EXPECT_NEAR(rig.state.motors[0].velocity_rps, expected_delta_rps,
              0.02 * expected_delta_rps);
  EXPECT_NEAR(rig.state.motors[0].stator_current_a, kStatorLimit, 0.5);

  // Monotonicity in J: larger inertia yields strictly slower spin-up, scaling
  // inversely with J while current-limited.
  double prev_vel = std::numeric_limits<double>::infinity();
  std::array<double, 3> vels_by_j{};
  const std::array<double, 3> inertias{0.005, 0.02, 0.08};
  for (std::size_t idx = 0; idx < inertias.size(); ++idx) {
    PhysicsRig b;
    b.backend.SetMechanisms({{.motor = "roller",
                              .inertia_kg_m2 = inertias[idx],
                              .load = sim::LoadKind::kFlywheel}});
    ASSERT_TRUE(b.Configure(cfg));
    ASSERT_TRUE(b.Apply(Voltage(1, 12.0)));
    b.Step(11);
    vels_by_j[idx] = b.state.motors[0].velocity_rps;
    EXPECT_LT(vels_by_j[idx], prev_vel);
    prev_vel = vels_by_j[idx];
  }
  EXPECT_NEAR(vels_by_j[0] / vels_by_j[1], 4.0, 0.05);
  EXPECT_NEAR(vels_by_j[1] / vels_by_j[2], 4.0, 0.05);

  // Monotonicity in G: higher gear ratio multiplies mechanism torque
  // (G * k_t * I_lim) so current-limited initial acceleration increases with G.
  double prev_gear_vel = 0.0;
  for (const double gear : {1.0, 2.0, 4.0}) {
    Config gcfg = cfg;
    gcfg.motors[0].sensor_to_mechanism_ratio = gear;
    PhysicsRig b;
    b.backend.SetMechanisms({{.motor = "roller",
                              .inertia_kg_m2 = 0.05,
                              .load = sim::LoadKind::kFlywheel}});
    ASSERT_TRUE(b.Configure(gcfg));
    ASSERT_TRUE(b.Apply(Voltage(1, 12.0)));
    b.Step(6);  // dt=0 + 25 ms, still current-limited
    EXPECT_GT(b.state.motors[0].velocity_rps, prev_gear_vel);
    prev_gear_vel = b.state.motors[0].velocity_rps;
  }

  // Static friction holds the shaft at 0 below breakaway torque and lets it
  // spin above breakaway torque.
  {
    PhysicsRig b;
    b.backend.SetMechanisms({{.motor = "roller",
                              .inertia_kg_m2 = 0.01,
                              .load = sim::LoadKind::kRoller,
                              .viscous_damping_nm_per_radps = 0.0,
                              .static_friction_nm = 2.0}});
    ASSERT_TRUE(
        b.Configure(cfg));  // G = 2 -> 1.0 N*m rotor breakaway (~51.6 A)
    // Stator limit 40 A gives G * k_t * 40 = 1.55 N*m < 2.0 N*m static
    // friction.
    ASSERT_TRUE(b.Apply(Voltage(1, 12.0)));
    b.Step(20);
    EXPECT_DOUBLE_EQ(b.state.motors[0].velocity_rps, 0.0);
    EXPECT_DOUBLE_EQ(b.state.motors[0].position_rot, 0.0);

    // Raise stator limit to 80 A -> 3.10 N*m > 2.0 N*m: breaks away cleanly.
    Config strong = cfg;
    strong.motors[0].stator_limit_a = 80.0;
    ASSERT_TRUE(b.Configure(strong));
    ASSERT_TRUE(b.Apply(Voltage(1, 12.0)));
    b.Step(21);
    EXPECT_GT(b.state.motors[0].velocity_rps, 1.0);
  }
}

// REQ-DEV-10: Active followers (aligned or opposed, in any config order) sum
// torque onto the root master's shared rigid-body shaft, doubling acceleration
// for two identical current-limited motors.
TEST(SimMechanismOde, MasterAndFollowerDoubleAccelerationOnSharedShaft) {
  auto make_single = []() {
    Config c = SingleMotorConfig();
    c.motors[0].sensor_to_mechanism_ratio = 2.0;
    c.motors[0].stator_limit_a = 40.0;
    c.motors[0].supply_limit_a = 400.0;
    return c;
  };

  PhysicsRig single_rig;
  single_rig.backend.SetMechanisms({{.motor = "roller",
                                     .inertia_kg_m2 = 0.05,
                                     .load = sim::LoadKind::kFlywheel}});
  ASSERT_TRUE(single_rig.Configure(make_single()));
  ASSERT_TRUE(single_rig.Apply(Voltage(1, 12.0)));
  single_rig.Step(11);
  const double single_vel = single_rig.state.motors[0].velocity_rps;
  ASSERT_GT(single_vel, 0.2);

  for (const bool oppose : {false, true}) {
    for (const bool follower_first : {false, true}) {
      SCOPED_TRACE(testing::Message() << "oppose=" << oppose
                                      << " follower_first=" << follower_first);
      Config dual = make_single();
      auto follower = TestMotor(2, "follower", 2);
      follower.master_id = 1;
      follower.oppose_master = oppose;
      follower.sensor_to_mechanism_ratio = 2.0;
      follower.stator_limit_a = 40.0;
      follower.supply_limit_a = 400.0;
      dual.motors.push_back(follower);
      if (follower_first) std::swap(dual.motors[0], dual.motors[1]);
      const std::size_t master_idx = follower_first ? 1 : 0;
      const std::size_t slave_idx = 1 - master_idx;

      PhysicsRig dual_rig;
      dual_rig.backend.SetMechanisms({{.motor = "roller",
                                       .inertia_kg_m2 = 0.05,
                                       .load = sim::LoadKind::kFlywheel}});
      ASSERT_TRUE(dual_rig.Configure(dual));
      std::array<MotorRequest, 2> cmd{};
      cmd[master_idx] = Voltage(1, 12.0);
      cmd[slave_idx] = Duty(2, 0.0);  // Non-neutral activates follower.
      ASSERT_TRUE(dual_rig.Apply(cmd));
      dual_rig.Step(11);

      EXPECT_NEAR(dual_rig.state.motors[master_idx].velocity_rps,
                  2.0 * single_vel, 0.03 * single_vel);
      EXPECT_NEAR(dual_rig.state.motors[slave_idx].velocity_rps,
                  dual_rig.state.motors[master_idx].velocity_rps *
                      (oppose ? -1.0 : 1.0),
                  1e-9);
    }
  }
}

// REQ-DEV-10: In the rigid-body ODE, brake neutral applies shorted-winding
// back-EMF braking (V = 0), stopping far faster than coast neutral (I = 0,
// decaying only via viscous damping and static friction).
TEST(SimMechanismOde, BrakeNeutralStopsFasterThanCoastNeutral) {
  auto run_neutral = [](bool brake, double viscous) {
    Config cfg = SingleMotorConfig();
    cfg.motors[0].brake = brake;
    cfg.motors[0].stator_limit_a = 400.0;
    cfg.motors[0].supply_limit_a = 400.0;
    PhysicsRig rig;
    rig.backend.SetMechanisms({{.motor = "roller",
                                .inertia_kg_m2 = 0.005,
                                .load = sim::LoadKind::kFlywheel,
                                .viscous_damping_nm_per_radps = viscous}});
    EXPECT_TRUE(rig.Configure(cfg));
    EXPECT_TRUE(rig.Apply(Voltage(1, 12.0)));
    rig.Step(121);  // dt=0 + 0.6 s spin-up
    const double peak = rig.state.motors[0].velocity_rps;
    rig.backend.Neutral();
    rig.Step(100);  // 0.5 s unpowered decay
    return std::pair{peak, rig.state.motors[0].velocity_rps};
  };

  const auto [brake_peak, brake_after] = run_neutral(true, 0.0);
  const auto [coast_peak, coast_after] = run_neutral(false, 0.0);
  const auto [damped_peak, damped_after] = run_neutral(false, 0.005);

  ASSERT_GT(brake_peak, 60.0);
  ASSERT_NEAR(brake_peak, coast_peak, 1e-9);
  EXPECT_LT(brake_after, 0.4 * brake_peak);
  EXPECT_GT(coast_after, 0.95 * coast_peak);
  EXPECT_LT(damped_after, coast_after);
  EXPECT_GT(damped_after, brake_after);
}

// REQ-DEV-10: No-load motor viscous damping preserves exact CTRE 12 V free
// speed and free current across Kraken X60, Kraken X44, and Falcon 500.
TEST(SimMechanismOde, TwelveVoltFreeSpeedAndFreeCurrentMatchDatasheet) {
  struct Case {
    MotorType type;
    double free_rps;
    double free_a;
  };
  for (const Case& c : {Case{MotorType::kKrakenX60, 6000.0 / 60.0, 2.0},
                        Case{MotorType::kKrakenX44, 7530.0 / 60.0, 2.0},
                        Case{MotorType::kFalcon500, 6380.0 / 60.0, 1.5}}) {
    SCOPED_TRACE(static_cast<int>(c.type));
    Config cfg = SingleMotorConfig();
    cfg.motors[0].motor_type.value = c.type;
    cfg.motors[0].stator_limit_a = 1000.0;
    cfg.motors[0].supply_limit_a = 1000.0;
    PhysicsRig rig;
    rig.backend.SetMechanisms({{.motor = "roller",
                                .inertia_kg_m2 = 0.001,
                                .load = sim::LoadKind::kRoller}});
    ASSERT_TRUE(rig.Configure(cfg));
    ASSERT_TRUE(rig.Apply(Voltage(1, 12.0)));
    rig.Step(501);  // dt=0 + 2.5 s -> > 12 time constants
    EXPECT_NEAR(rig.state.motors[0].velocity_rps, c.free_rps,
                0.001 * c.free_rps);
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, c.free_a,
                0.02 * c.free_a);
  }
}

// REQ-DEV-10: Property test — rigid-body ODE stays unconditionally stable
// (finite, bounded by free speed, non-oscillatory) down to tiny inertia J.
TEST(SimMechanismOde, SmallInertiaRemainsNumericallyStable) {
  for (const double j : {1e-7, 1e-6, 1e-5, 1e-4, 1e-3}) {
    for (const double gear : {1.0, 5.0}) {
      for (const uint64_t dt_us :
           {uint64_t{1000}, uint64_t{5000}, uint64_t{20000}}) {
        SCOPED_TRACE(testing::Message()
                     << "j=" << j << " gear=" << gear << " dt_us=" << dt_us);
        Config cfg = SingleMotorConfig();
        cfg.motors[0].sensor_to_mechanism_ratio = gear;
        cfg.motors[0].stator_limit_a = 80.0;
        cfg.motors[0].supply_limit_a = 40.0;
        PhysicsRig rig;
        rig.backend.SetMechanisms({{.motor = "roller",
                                    .inertia_kg_m2 = j,
                                    .load = sim::LoadKind::kRoller}});
        ASSERT_TRUE(rig.Configure(cfg));
        ASSERT_TRUE(rig.Apply(Voltage(1, 12.0)));
        rig.Step(1, dt_us);
        const double free_mech_rps = 100.0 / gear;
        double prev_vel = 0.0;
        for (int step = 0; step < 30; ++step) {
          rig.Step(1, dt_us);
          ASSERT_TRUE(std::isfinite(rig.state.motors[0].velocity_rps));
          ASSERT_TRUE(std::isfinite(rig.state.motors[0].position_rot));
          EXPECT_GE(rig.state.motors[0].velocity_rps, prev_vel - 1e-6);
          EXPECT_LE(rig.state.motors[0].velocity_rps, free_mech_rps * 1.005);
          prev_vel = rig.state.motors[0].velocity_rps;
        }
        // Brake neutral from speed must also decay monotonically to >= 0.
        rig.backend.Neutral();
        for (int step = 0; step < 20; ++step) {
          rig.Step(1, dt_us);
          ASSERT_TRUE(std::isfinite(rig.state.motors[0].velocity_rps));
          EXPECT_LE(rig.state.motors[0].velocity_rps, prev_vel + 1e-6);
          EXPECT_GE(rig.state.motors[0].velocity_rps, -1e-9);
          prev_vel = rig.state.motors[0].velocity_rps;
        }
      }
    }
  }
}

// REQ-DEV-10: Two master motors sharing the same CAN id on different buses
// bind MechanismSpec by unique motor name, so attaching a spec to "flywheel"
// on "can_s2" drives "flywheel" with the rigid-body ODE while "fl_drive" on
// "canivore" keeps the legacy first-order lag (and survives Configure()).
TEST(SimMechanismOde, SharedCanIdAcrossBusesBindsByMotorName) {
  constexpr double kGear = 2.0;
  constexpr double kInertia = 0.08;
  constexpr double kStatorLimit = 40.0;
  constexpr double kDt = 0.05;  // 10 x 5 ms
  const sim::MotorModel x60 = sim::MotorModelFor(MotorType::kKrakenX60);
  const double expected_ode_rps =
      (kGear * x60.torque_constant_nm_per_a() * kStatorLimit / kInertia) * kDt /
      kTauRad;

  auto make_motor = [](uint16_t id, const char* name, const char* bus) {
    MotorConfig m = TestMotor(id, name, /*can_id=*/1);
    m.bus = bus;
    m.sensor_to_mechanism_ratio = kGear;
    m.stator_limit_a = kStatorLimit;
    m.supply_limit_a = 400.0;
    return m;
  };

  // Reference legacy lag velocity for an identical motor with no MechanismSpec.
  Config legacy_cfg;
  legacy_cfg.commissioned = true;
  legacy_cfg.command_timeout_us = 100000;
  legacy_cfg.motors.push_back(make_motor(1, "fl_drive", "canivore"));
  PhysicsRig legacy_rig;
  ASSERT_TRUE(legacy_rig.Configure(legacy_cfg));
  ASSERT_TRUE(legacy_rig.Apply(Voltage(1, 12.0)));
  legacy_rig.Step(11);
  const double legacy_rps = legacy_rig.state.motors[0].velocity_rps;
  ASSERT_GT(legacy_rps, 5.0 * expected_ode_rps);

  // Two master motors sharing can_id = 1 across two buses; fl_drive appears
  // first in config_.motors so CAN-id matching would misbind fl_drive instead
  // of flywheel.
  Config cfg;
  cfg.commissioned = true;
  cfg.command_timeout_us = 100000;
  cfg.motors.push_back(make_motor(1, "fl_drive", "canivore"));
  cfg.motors.push_back(make_motor(2, "flywheel", "can_s2"));

  PhysicsRig rig;
  rig.backend.SetMechanisms({{.motor = "flywheel",
                              .inertia_kg_m2 = kInertia,
                              .load = sim::LoadKind::kFlywheel}});
  ASSERT_TRUE(rig.Configure(cfg));
  ASSERT_TRUE(rig.Apply(std::array{Voltage(1, 12.0), Voltage(2, 12.0)}));
  rig.Step(11);  // dt=0 + 50 ms

  // "fl_drive" (index 0, canivore, can_id = 1) keeps the legacy lag.
  EXPECT_NEAR(rig.state.motors[0].velocity_rps, legacy_rps, 1e-9);
  // "flywheel" (index 1, rio, can_id = 1) runs the rigid-body ODE.
  EXPECT_NEAR(rig.state.motors[1].velocity_rps, expected_ode_rps,
              0.02 * expected_ode_rps);
}

// REQ-DEV-10: Battery sag solves V_batt = V_oc - R_int * (I_base + sum I_sup)
// deterministically, converges with zero oscillation even when R_eq < R_int,
// trips and recovers auto-brownout, and respects SetSupplyVoltage /
// ClearSupplyVoltageOverride and R_int = 0 backward compatibility.
TEST(SimBatteryModel, SagMultiMotorStallBrownoutOverrideAndBackwardCompat) {
  // 1. Single stalled motor + base current satisfies V_oc - I_total * R_int.
  {
    Config cfg = SingleMotorConfig();
    cfg.motors[0].stator_limit_a = 80.0;
    cfg.motors[0].supply_limit_a = 80.0;
    PhysicsRig rig;
    const sim::BatteryModel batt{.nominal_voltage_v = 12.6,
                                 .internal_resistance_ohm = 0.025,
                                 .base_current_a = 4.0,
                                 .brownout_voltage_v = 6.75};
    rig.backend.SetBatteryModel(batt);
    ASSERT_TRUE(rig.Configure(cfg));

    // Unloaded resting voltage reflects base_current_a.
    rig.Step(1);
    EXPECT_NEAR(rig.state.health.battery_v, 12.6 - 0.025 * 4.0, 1e-6);
    EXPECT_FALSE(rig.state.health.brownout);

    // Under stall (dt = 0 after fresh Configure -> rotor at rest), bus voltage
    // satisfies V_batt = V_oc - R_int * (base + supply_current_a).
    ASSERT_TRUE(rig.Configure(cfg));
    ASSERT_TRUE(rig.Apply(Voltage(1, 12.0)));
    rig.Step(1);
    const double expected_v =
        batt.nominal_voltage_v -
        batt.internal_resistance_ohm *
            (batt.base_current_a + rig.state.motors[0].supply_current_a);
    EXPECT_LT(rig.state.health.battery_v, 12.5);
    EXPECT_NEAR(rig.state.health.battery_v, expected_v, 1e-5);
    EXPECT_FALSE(rig.state.health.brownout);
  }

  // 2. Multi-motor stall where R_eq < R_int: 4 Kraken X60s stalled against
  // hard stops (R_eq = 12 / (4 * 366) = 0.00820 ohm < R_int = 0.020 ohm).
  // Exact analytical solution: V = V_oc * R_eq / (R_eq + R_int), zero
  // oscillation across ticks, auto-brownout trips and recovers on Neutral().
  {
    Config cfg;
    cfg.commissioned = true;
    cfg.command_timeout_us = 100000;
    std::vector<sim::HardStop> stops;
    std::array<MotorRequest, 4> cmd{};
    for (int i = 0; i < 4; ++i) {
      auto m = TestMotor(static_cast<uint16_t>(i + 1),
                         ("m" + std::to_string(i)).c_str(), i + 1);
      m.stator_limit_a = 1000.0;
      m.supply_limit_a = 1000.0;
      cfg.motors.push_back(m);
      stops.push_back(
          {.motor = m.name.str(), .min_rot = -0.01, .max_rot = 0.0});
      cmd[i] = Voltage(static_cast<uint16_t>(i + 1), 12.0);
    }
    PhysicsRig rig;
    rig.backend.SetHardStops(stops);
    rig.backend.SetBatteryModel({.nominal_voltage_v = 12.8,
                                 .internal_resistance_ohm = 0.02,
                                 .base_current_a = 0.0,
                                 .brownout_voltage_v = 6.75});
    ASSERT_TRUE(rig.Configure(cfg));

    const double r_eq = (12.0 / 366.0) / 4.0;
    const double expected_stall_v = 12.8 * r_eq / (r_eq + 0.02);
    ASSERT_LT(r_eq, 0.02);
    ASSERT_LT(expected_stall_v, 6.75);

    ASSERT_TRUE(rig.Apply(cmd));
    rig.Step(1);  // dt = 0
    for (int step = 0; step < 15; ++step) {
      rig.Step(1);
      EXPECT_NEAR(rig.state.health.battery_v, expected_stall_v, 1e-4)
          << "step " << step;
      EXPECT_TRUE(rig.state.health.brownout) << "step " << step;
    }

    // Explicit SetSupplyVoltage overrides BatteryModel and clears
    // auto-brownout.
    rig.backend.SetSupplyVoltage(11.5);
    rig.Step(1);
    EXPECT_DOUBLE_EQ(rig.state.health.battery_v, 11.5);
    EXPECT_FALSE(rig.state.health.brownout);

    // ClearSupplyVoltageOverride resumes BatteryModel -> sags and browns out.
    rig.backend.ClearSupplyVoltageOverride();
    rig.Step(1);
    EXPECT_NEAR(rig.state.health.battery_v, expected_stall_v, 1e-4);
    EXPECT_TRUE(rig.state.health.brownout);

    // Neutral removes load -> battery recovers and brownout clears.
    rig.backend.Neutral();
    rig.Step(1);
    EXPECT_DOUBLE_EQ(rig.state.health.battery_v, 12.8);
    EXPECT_FALSE(rig.state.health.brownout);
  }

  // 3. Backward compatibility: R_int = 0 with nominal = 12.8 is bit-for-bit
  // identical to never calling SetBatteryModel.
  {
    const Config cfg = SingleMotorConfig();
    PhysicsRig unset_rig, default_batt_rig;
    default_batt_rig.backend.SetBatteryModel(sim::BatteryModel{});
    ASSERT_TRUE(unset_rig.Configure(cfg));
    ASSERT_TRUE(default_batt_rig.Configure(cfg));
    ASSERT_TRUE(unset_rig.Apply(Voltage(1, 8.0)));
    ASSERT_TRUE(default_batt_rig.Apply(Voltage(1, 8.0)));
    unset_rig.Step(50);
    default_batt_rig.Step(50);
    EXPECT_DOUBLE_EQ(unset_rig.state.health.battery_v,
                     default_batt_rig.state.health.battery_v);
    EXPECT_EQ(unset_rig.state.health.brownout,
              default_batt_rig.state.health.brownout);
    EXPECT_DOUBLE_EQ(unset_rig.state.motors[0].position_rot,
                     default_batt_rig.state.motors[0].position_rot);
    EXPECT_DOUBLE_EQ(unset_rig.state.motors[0].velocity_rps,
                     default_batt_rig.state.motors[0].velocity_rps);
    EXPECT_DOUBLE_EQ(unset_rig.state.motors[0].voltage,
                     default_batt_rig.state.motors[0].voltage);
    EXPECT_DOUBLE_EQ(unset_rig.state.motors[0].stator_current_a,
                     default_batt_rig.state.motors[0].stator_current_a);
    EXPECT_DOUBLE_EQ(unset_rig.state.motors[0].supply_current_a,
                     default_batt_rig.state.motors[0].supply_current_a);
  }
}

// REQ-DEV-10, REQ-DEV-55: Warm-started bracketed secant / Illinois battery
// solver satisfies V_batt = V_oc - R_int * max(0, I_base + sum I_sup) to
// <= 1e-6 V across dynamic load steps, stall, regen, and brownout recovery,
// matches cold-started equilibrium within EXPECT_DOUBLE_EQ, and is bit-exact
// deterministic across identical runs.
TEST(SimBatteryModel, WarmStartSolverAccuracyEquivalenceAndDeterminism) {
  Config cfg;
  cfg.commissioned = true;
  cfg.command_timeout_us = 100000;
  for (int i = 0; i < 4; ++i) {
    auto m = TestMotor(static_cast<uint16_t>(i + 1),
                       ("m" + std::to_string(i)).c_str(), i + 1);
    m.stator_limit_a = (i < 2) ? 100.0 : 80.0;
    m.supply_limit_a = (i < 2) ? 60.0 : 50.0;
    cfg.motors.push_back(m);
  }
  const sim::BatteryModel batt{.nominal_voltage_v = 12.8,
                               .internal_resistance_ohm = 0.025,
                               .base_current_a = 4.0,
                               .brownout_voltage_v = 6.75};

  PhysicsRig rig_a;
  PhysicsRig rig_b;
  rig_a.backend.SetBatteryModel(batt);
  rig_b.backend.SetBatteryModel(batt);
  ASSERT_TRUE(rig_a.Configure(cfg));
  ASSERT_TRUE(rig_b.Configure(cfg));

  constexpr int kTotalTicks = 80;
  for (int tick = 0; tick < kTotalTicks; ++tick) {
    // Exercise spinup, step down, reversal/regen, and neutral recovery.
    const double v0 = tick < 25   ? 12.0
                      : tick < 50 ? 5.0
                      : tick < 65 ? -10.0
                                  : 0.0;
    const double d1 = tick < 30 ? 0.85 : tick < 60 ? -0.6 : 0.0;
    const std::array<MotorRequest, 4> cmds = {
        Voltage(1, v0),
        MotorRequest{2, Mode::kDutyCycle, 0, d1, 0.0},
        Voltage(3, tick < 40 ? 9.0 : 0.0),
        MotorRequest{4, Mode::kTorqueCurrent, 0, tick < 55 ? 60.0 : 0.0, 0.0},
    };
    ASSERT_TRUE(rig_a.Apply(cmds));
    ASSERT_TRUE(rig_b.Apply(cmds));
    rig_a.Step(1);
    rig_b.Step(1);

    // 1. Bit-for-bit determinism across identical runs.
    EXPECT_DOUBLE_EQ(rig_a.state.health.battery_v, rig_b.state.health.battery_v)
        << "tick " << tick;
    for (std::size_t i = 0; i < 4; ++i) {
      EXPECT_DOUBLE_EQ(rig_a.state.motors[i].voltage,
                       rig_b.state.motors[i].voltage)
          << "tick " << tick << " motor " << i;
      EXPECT_DOUBLE_EQ(rig_a.state.motors[i].velocity_rps,
                       rig_b.state.motors[i].velocity_rps)
          << "tick " << tick << " motor " << i;
    }

    // 2. Exact KVL/battery residual at tick 0 (dt = 0, motors at rest so
    // post-step supply current equals tick-start solved supply current).
    if (tick == 0) {
      double motor_sup_a = 0.0;
      for (std::size_t i = 0; i < 4; ++i) {
        motor_sup_a += rig_a.state.motors[i].supply_current_a;
      }
      const double expected_v =
          batt.nominal_voltage_v -
          batt.internal_resistance_ohm *
              std::max(0.0, batt.base_current_a + motor_sup_a);
      EXPECT_NEAR(rig_a.state.health.battery_v, expected_v, 1e-6);
    }
  }

  // 3. Warm-started vs cold-started exact equilibrium match: a backend with
  // previous supply_v_ ~ 7 V (after heavy load) and a fresh backend (resting
  // 12.7 V) solving the exact same stalled load converge to EXPECT_DOUBLE_EQ.
  {
    Config stall_cfg;
    stall_cfg.commissioned = true;
    stall_cfg.command_timeout_us = 100000;
    std::vector<sim::HardStop> stops;
    std::array<MotorRequest, 2> cmd{};
    for (int i = 0; i < 2; ++i) {
      auto m = TestMotor(static_cast<uint16_t>(i + 1),
                         ("s" + std::to_string(i)).c_str(), i + 1);
      m.stator_limit_a = 120.0;
      m.supply_limit_a = 90.0;
      stall_cfg.motors.push_back(m);
      stops.push_back(
          {.motor = m.name.str(), .min_rot = -0.01, .max_rot = 0.0});
      cmd[i] = Voltage(static_cast<uint16_t>(i + 1), i == 0 ? 12.0 : 6.0);
    }
    PhysicsRig warm, cold;
    for (PhysicsRig* r : {&warm, &cold}) {
      r->backend.SetHardStops(stops);
      r->backend.SetBatteryModel(batt);
      ASSERT_TRUE(r->Configure(stall_cfg));
    }
    // Drive `warm` at high load first so its cached supply_v_ is deeply sagged.
    const std::array<MotorRequest, 2> heavy = {Voltage(1, 12.0),
                                               Voltage(2, 12.0)};
    ASSERT_TRUE(warm.Apply(heavy));
    warm.Step(5);
    ASSERT_LT(warm.backend.supply_voltage(), 11.0);

    // Now apply the identical target command to both `warm` and `cold`.
    ASSERT_TRUE(warm.Apply(cmd));
    ASSERT_TRUE(cold.Apply(cmd));
    warm.Step(1);
    cold.Step(1);
    EXPECT_DOUBLE_EQ(warm.backend.supply_voltage(),
                     cold.backend.supply_voltage());
  }
}

// REQ-DEV-10: Coupled 2D chassis dynamics limits acceleration by mass, scales
// angular acceleration by moment_of_inertia_kg_m2 (with mass * mean(r^2)
// default), produces physical wheel slip (encoder_speed > ground_speed) under
// traction_coefficient, and stays bit-for-bit compatible when omitted.
TEST(SimChassisDynamics, MassMoiTractionSlipAndBackwardCompat) {
  constexpr double kGear = 6.75;
  constexpr double kWheelRadius = sim::PhysicsOptions::kDefaultWheelRadiusM;
  constexpr double kStatorLimit = 60.0;
  const sim::MotorModel x60 = sim::MotorModelFor(MotorType::kKrakenX60);

  // 1. Mass acceleration limit & non-slipping wheel coupling (infinite
  // traction).
  {
    const Config cfg = FourCornerSwerveConfig(kGear, kStatorLimit, 400.0);
    auto run_mass = [&](double mass_kg) {
      PhysicsRig b;
      b.backend.SetChassisDynamics({.mass_kg = mass_kg});  // Survives Configure
      EXPECT_TRUE(b.Configure(cfg));
      EXPECT_TRUE(b.Apply(FourDriveVoltageCmd(12.0)));
      b.Step(11);  // dt=0 + 50 ms
      const double enc_speed =
          b.state.motors[0].velocity_rps * kTauRad * kWheelRadius;
      return std::pair{b.backend.truth().vx_mps, enc_speed};
    };

    const auto [vx_40, enc_40] = run_mass(40.0);
    const auto [vx_80, enc_80] = run_mass(80.0);
    const double wheel_force =
        kGear * x60.torque_constant_nm_per_a() * kStatorLimit / kWheelRadius;
    const double expected_vx_40 = (4.0 * wheel_force / 40.0) * 0.05;
    EXPECT_NEAR(vx_40, expected_vx_40, 0.03 * expected_vx_40);
    EXPECT_NEAR(vx_80, 0.5 * vx_40, 0.02 * vx_40);
    // Infinite traction: no slip, wheel encoder speed equals ground speed.
    EXPECT_NEAR(enc_40, vx_40, 1e-6);
    EXPECT_NEAR(enc_80, vx_80, 1e-6);
  }

  // 2. Rotational MOI scaling and default mass * mean(x_i^2 + y_i^2).
  {
    const Config cfg = FourCornerSwerveConfig(kGear, kStatorLimit, 400.0);
    const std::array<double, 4> spin_angles{0.375, 0.125, -0.375, -0.125};
    auto run_spin = [&](double moi) {
      PhysicsRig b;
      b.backend.SetChassisDynamics(
          {.mass_kg = 50.0, .moment_of_inertia_kg_m2 = moi});
      EXPECT_TRUE(b.Configure(cfg));
      std::array<MotorRequest, kMaxMotors> cmd{};
      for (std::size_t i = 0; i < 4; ++i) {
        cmd[2 * i + 1] =
            PositionReq(static_cast<uint16_t>(2 * i + 2), spin_angles[i]);
      }
      EXPECT_TRUE(b.Apply(cmd));
      b.Step(100);  // Steer modules into spin tangent.
      for (std::size_t i = 0; i < 4; ++i) {
        cmd[2 * i] = Voltage(static_cast<uint16_t>(2 * i + 1), 12.0);
      }
      EXPECT_TRUE(b.Apply(cmd));
      b.Step(10);  // 50 ms spin acceleration
      EXPECT_NEAR(b.state.sensors[0].position_rot,
                  b.backend.truth().yaw_rad / kTauRad, 1e-9);
      return b.backend.truth().omega_radps;
    };

    // Default MOI for (±0.3, ±0.3): 50 * (0.09 + 0.09) = 9.0 kg*m^2.
    const double omega_default = run_spin(0.0);
    const double omega_explicit_9 = run_spin(9.0);
    const double omega_18 = run_spin(18.0);
    EXPECT_DOUBLE_EQ(omega_default, omega_explicit_9);
    EXPECT_GT(omega_default, 0.5);
    EXPECT_NEAR(omega_18, 0.5 * omega_default, 0.03 * omega_default);
  }

  // 3. Finite traction_coefficient caps ground acceleration to mu * g and
  // spins slipping wheels up on excess torque (encoder_speed > ground_speed).
  {
    const Config cfg = FourCornerSwerveConfig(kGear, 80.0, 400.0);
    constexpr double kMu = 0.4;
    constexpr double kG = 9.80665;
    PhysicsRig rig;
    rig.backend.SetChassisDynamics(
        {.mass_kg = 50.0, .traction_coefficient = kMu});
    ASSERT_TRUE(rig.Configure(cfg));
    ASSERT_TRUE(rig.Apply(FourDriveVoltageCmd(12.0)));
    rig.Step(11);  // dt=0 + 50 ms
    const double ground_vx = rig.backend.truth().vx_mps;
    const double encoder_vx =
        rig.state.motors[0].velocity_rps * kTauRad * kWheelRadius;
    EXPECT_NEAR(ground_vx, kMu * kG * 0.05, 0.01);
    EXPECT_GT(encoder_vx, ground_vx * 2.0);

    // Lateral scrub: steer wheels 90 deg while moving in +x and neutral drive;
    // lateral friction decelerates +x smoothly without instability.
    std::array<MotorRequest, kMaxMotors> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kNeutral, 0, 0.0,
                    0.0};
      cmd[2 * i + 1] = PositionReq(static_cast<uint16_t>(2 * i + 2), 0.25);
    }
    ASSERT_TRUE(rig.Apply(cmd));
    rig.Step(60);
    EXPECT_TRUE(std::isfinite(rig.backend.truth().vx_mps));
    EXPECT_LT(std::abs(rig.backend.truth().vx_mps), ground_vx);
  }

  // 4. Backward compatibility: omitted or mass_kg <= 0 stays bit-for-bit
  // identical to legacy kinematics.
  {
    const Config cfg = FourCornerSwerveConfig(kGear, 80.0, 400.0);
    PhysicsRig unset_rig, zero_mass_rig;
    zero_mass_rig.backend.SetChassisDynamics(
        sim::ChassisDynamics{.mass_kg = 0.0});
    ASSERT_TRUE(unset_rig.Configure(cfg));
    ASSERT_TRUE(zero_mass_rig.Configure(cfg));
    auto cmd = FourDriveVoltageCmd(6.0);
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i + 1] = PositionReq(static_cast<uint16_t>(2 * i + 2), 0.1);
    }
    ASSERT_TRUE(unset_rig.Apply(cmd));
    ASSERT_TRUE(zero_mass_rig.Apply(cmd));
    unset_rig.Step(40);
    zero_mass_rig.Step(40);
    EXPECT_DOUBLE_EQ(unset_rig.backend.truth().x_m,
                     zero_mass_rig.backend.truth().x_m);
    EXPECT_DOUBLE_EQ(unset_rig.backend.truth().y_m,
                     zero_mass_rig.backend.truth().y_m);
    EXPECT_DOUBLE_EQ(unset_rig.backend.truth().yaw_rad,
                     zero_mass_rig.backend.truth().yaw_rad);
    EXPECT_DOUBLE_EQ(unset_rig.backend.truth().vx_mps,
                     zero_mass_rig.backend.truth().vx_mps);
    EXPECT_DOUBLE_EQ(unset_rig.backend.truth().vy_mps,
                     zero_mass_rig.backend.truth().vy_mps);
    EXPECT_DOUBLE_EQ(unset_rig.backend.truth().omega_radps,
                     zero_mass_rig.backend.truth().omega_radps);
  }
}

// REQ-DEV-10: Quasi-static weight transfer (cg_height_m > 0) unloads the front
// axle under forward acceleration (~68% drop at 8 m/s^2 on +-0.30 m stance),
// causing front wheels to slip above ~5.63 m/s^2 under equal-effort launch
// while rear wheels remain gripped; cg_height_m == 0 matches flat behavior
// bit-for-bit.
TEST(SimChassisDynamics, QuasiStaticWeightTransferUnloadsFrontAxleOnLaunch) {
  constexpr double kGear = 6.75;
  constexpr double kWheelRadius = sim::PhysicsOptions::kDefaultWheelRadiusM;
  constexpr double kMass = 60.0;
  constexpr double kMu = 1.1;
  constexpr double kCgHeight = 0.25;
  const auto full_cmd = FourDriveVoltageCmd(12.0);

  // 1. cg_height_m == 0 matches default-omitted chassis dynamics bit-for-bit.
  {
    const Config cfg = FourCornerSwerveConfig(kGear, 55.0, 400.0);
    PhysicsRig b_default, b_zero;
    b_default.backend.SetChassisDynamics(
        {.mass_kg = kMass, .traction_coefficient = kMu});
    b_zero.backend.SetChassisDynamics(
        {.mass_kg = kMass, .traction_coefficient = kMu, .cg_height_m = 0.0});
    ASSERT_TRUE(b_default.Configure(cfg));
    ASSERT_TRUE(b_zero.Configure(cfg));
    ASSERT_TRUE(b_default.Apply(full_cmd));
    ASSERT_TRUE(b_zero.Apply(full_cmd));
    b_default.Step(12);
    b_zero.Step(12);
    EXPECT_DOUBLE_EQ(b_default.backend.truth().vx_mps,
                     b_zero.backend.truth().vx_mps);
    EXPECT_DOUBLE_EQ(b_default.state.motors[0].velocity_rps,
                     b_zero.state.motors[0].velocity_rps);
  }

  // 2. Equal-effort launch at 55 A stator limit (~141.6 N/wheel -> 9.44 m/s^2
  // demand, below flat static limit 161.8 N/wheel):
  //   - cg_height_m = 0.0: all 4 wheels grip with zero slip.
  //   - cg_height_m = 0.25: front axle unloads and slips heavily while rear
  //     axle gains normal force and remains completely gripped.
  {
    const Config cfg = FourCornerSwerveConfig(kGear, 55.0, 400.0);
    PhysicsRig flat, tall;
    flat.backend.SetChassisDynamics(
        {.mass_kg = kMass, .traction_coefficient = kMu, .cg_height_m = 0.0});
    tall.backend.SetChassisDynamics({.mass_kg = kMass,
                                     .traction_coefficient = kMu,
                                     .cg_height_m = kCgHeight});
    ASSERT_TRUE(flat.Configure(cfg));
    ASSERT_TRUE(tall.Configure(cfg));
    ASSERT_TRUE(flat.Apply(full_cmd));
    ASSERT_TRUE(tall.Apply(full_cmd));
    flat.Step(11);  // dt=0 + 50 ms
    tall.Step(11);

    const auto wheel_mps = [&](const State& s, std::size_t idx) {
      return s.motors[idx].velocity_rps * kTauRad * kWheelRadius;
    };
    const double flat_vx = flat.backend.truth().vx_mps;
    EXPECT_NEAR(wheel_mps(flat.state, 0), flat_vx, 1e-4);
    EXPECT_NEAR(wheel_mps(flat.state, 4), flat_vx, 1e-4);

    const double tall_vx = tall.backend.truth().vx_mps;
    // Front wheels unload and spin faster than ground speed; rear wheels grip.
    EXPECT_GT(wheel_mps(tall.state, 0), tall_vx * 1.4);
    EXPECT_GT(wheel_mps(tall.state, 2), tall_vx * 1.4);
    EXPECT_NEAR(wheel_mps(tall.state, 4), tall_vx, 1e-3);
    EXPECT_NEAR(wheel_mps(tall.state, 6), tall_vx, 1e-3);
    // Net forward speed is lower because front wheels shed traction.
    EXPECT_LT(tall_vx, flat_vx * 0.85);
    // Steady-state equal-effort accel ~6.94 m/s^2 over 50 ms -> ~0.35 m/s.
    EXPECT_NEAR(tall_vx, 6.94 * 0.05, 0.04);
  }

  // 3. Equal-effort launch across the ~5.63 m/s^2 front-axle slip threshold:
  // 30 A stator (~5.15 m/s^2) grips cleanly; 36 A (~6.18 m/s^2) slips front.
  {
    auto run_stator = [&](double stator_a) {
      const Config cfg = FourCornerSwerveConfig(kGear, stator_a, 400.0);
      PhysicsRig b;
      b.backend.SetChassisDynamics({.mass_kg = kMass,
                                    .traction_coefficient = kMu,
                                    .cg_height_m = kCgHeight});
      EXPECT_TRUE(b.Configure(cfg));
      EXPECT_TRUE(b.Apply(full_cmd));
      b.Step(13);  // dt=0 + 60 ms
      const double enc_fl =
          b.state.motors[0].velocity_rps * kTauRad * kWheelRadius;
      return std::pair{b.backend.truth().vx_mps, enc_fl};
    };
    const auto [vx_below, enc_below] = run_stator(30.0);
    const auto [vx_above, enc_above] = run_stator(36.0);
    EXPECT_NEAR(enc_below, vx_below, 1e-3);
    EXPECT_GT(enc_above - vx_above, 0.05);
  }
}

// REQ-DEV-55: With brownout_disables_outputs = true, dropping below
// brownout_voltage_v latches brownout and neutralizes motors, DIO, and PWM
// until supply recovers to >= brownout_recovery_voltage_v; with the default
// false, existing REQ-DEV-10 non-disabling behavior is preserved.
TEST(SimPhysics, BrownoutDisablesOutputsWithRecoveryHysteresis) {
  auto make_cfg = [] {
    Config cfg = SingleMotorConfig();
    cfg.motors[0].stator_limit_a = 0.0;
    cfg.motors[0].supply_limit_a = 0.0;
    cfg.digital_outputs.push_back(
        DigitalOutputConfig{.id = 10, .name = "solenoid", .dio = 1});
    cfg.pwm_outputs.push_back(
        PwmConfig{.id = 20, .name = "servo", .channel = 2});
    return cfg;
  };
  const std::array<DigitalOutputRequest, 1> dio{{{10, true}}};
  const std::array<PwmRequest, 1> pwm{{{20, PwmMode::kPulse, 0.75}}};
  auto setup_rig = [&](const sim::BatteryModel& batt) {
    PhysicsRig rig;
    rig.backend.SetBatteryModel(batt);
    EXPECT_TRUE(rig.Configure(make_cfg()));
    EXPECT_TRUE(rig.Apply(Voltage(1, 6.0)));
    EXPECT_TRUE(rig.backend.ApplyOutputs(dio, pwm));
    return rig;
  };
  auto expect_active = [](const State& s, bool brownout) {
    EXPECT_EQ(s.health.brownout, brownout);
    EXPECT_NEAR(s.motors[0].voltage, 6.0, 1e-6);
    EXPECT_TRUE(s.digital_outputs[0].value);
    EXPECT_DOUBLE_EQ(s.pwm_outputs[0].output, 0.75);
  };
  auto expect_neutral = [](const State& s) {
    EXPECT_TRUE(s.health.brownout);
    EXPECT_DOUBLE_EQ(s.motors[0].voltage, 0.0);
    EXPECT_FALSE(s.digital_outputs[0].value);
    EXPECT_DOUBLE_EQ(s.pwm_outputs[0].output, 0.0);
  };

  // Part A: Explicit supply override exercises exact hysteresis thresholds.
  {
    auto rig = setup_rig({.nominal_voltage_v = 12.8,
                          .brownout_voltage_v = 6.75,
                          .brownout_disables_outputs = true,
                          .brownout_recovery_voltage_v = 7.5});
    rig.Step(1);
    expect_active(rig.state, /*brownout=*/false);

    // Drop below 6.75 V: brownout latches, all outputs neutralize.
    rig.backend.SetSupplyVoltage(6.5);
    rig.Step(1);
    expect_neutral(rig.state);
    EXPECT_FALSE(rig.backend.GetDigitalOutput(10));
    EXPECT_EQ(rig.backend.GetPwm(20).mode, PwmMode::kOff);

    // Recover above brownout_voltage_v (6.75 V) but still below recovery
    // (7.5 V): hysteresis holds brownout latched and outputs neutralized.
    rig.backend.SetSupplyVoltage(7.2);
    rig.Step(1);
    expect_neutral(rig.state);

    // Reach recovery threshold (7.5 V): unlatches and outputs resume.
    rig.backend.SetSupplyVoltage(7.5);
    rig.Step(1);
    expect_active(rig.state, /*brownout=*/false);
  }

  // Part B: Load-induced voltage sag latches brownout, drops load next tick,
  // and stays latched when base load holds bus below recovery voltage.
  {
    // Resting voltage = 9.0 - 0.1 * 20 = 7.0 V (in [6.75, 7.5)).
    auto rig = setup_rig({.nominal_voltage_v = 9.0,
                          .internal_resistance_ohm = 0.1,
                          .base_current_a = 20.0,
                          .brownout_voltage_v = 6.75,
                          .brownout_disables_outputs = true});
    // Tick 1: motor load sags bus below 6.75 V -> trips brownout & neutralizes.
    rig.Step(1);
    expect_neutral(rig.state);
    EXPECT_LT(rig.state.health.battery_v, 6.75);

    // Tick 2: unloaded bus rises to resting 7.0 V, still < default 7.5 V
    // recovery -> stays latched browned-out and neutral.
    rig.Step(1);
    EXPECT_NEAR(rig.state.health.battery_v, 7.0, 1e-6);
    expect_neutral(rig.state);
  }

  // Part C: Default brownout_disables_outputs = false keeps legacy behavior.
  {
    auto rig = setup_rig({.nominal_voltage_v = 12.8,
                          .brownout_voltage_v = 6.75,
                          .brownout_disables_outputs = false});
    rig.backend.SetSupplyVoltage(6.0);
    rig.Step(1);
    expect_active(rig.state, /*brownout=*/true);
  }
}

// REQ-DEV-10, REQ-DEV-53: Free-glide spinning invariance under zero external
// force (v_x ~ 4 m/s, omega ~ 10 rad/s over 2 s at dt = 5 ms and 20 ms) must
// preserve straight-line inertial flight with zero phantom lateral drift from
// SE(2) double rotation.
TEST(SimChassisDynamics, FreeGlideSpinningHasZeroPhantomLateralDrift) {
  constexpr double kGear = 2.0;
  constexpr double kWheelRadiusM = sim::PhysicsOptions::kDefaultWheelRadiusM;
  constexpr double kMassKg = 50.0;
  constexpr double kMoiKgM2 = 5.0;
  constexpr double kTargetVxMps = 4.0;
  constexpr double kTargetOmegaRadS = 10.0;
  constexpr double kGlideDurationS = 2.0;
  constexpr double kIceMu = 1e-12;
  constexpr double kMaxDriftM = 1e-6;
  constexpr std::array<double, 4> kModX{0.3, 0.3, -0.3, -0.3};
  constexpr std::array<double, 4> kModY{0.3, -0.3, 0.3, -0.3};

  for (const uint64_t step_us : {uint64_t{5000}, uint64_t{20000}}) {
    SCOPED_TRACE(step_us);
    // Phase 1: Steer modules to the exact combined (vx = 4 m/s, omega = 10
    // rad/s) kinematic tangent and accelerate cleanly using closed-loop wheel
    // velocity control.
    Config cfg = FourCornerSwerveConfig(kGear, 300.0, 400.0);
    for (std::size_t i = 0; i < 4; ++i) {
      cfg.motors[2 * i].brake = false;
      cfg.motors[2 * i].slots[0].p = 2.0;
      cfg.motors[2 * i].slots[0].v = 0.24;
      cfg.motors[2 * i + 1].slots[0].p = 10.0;
    }
    PhysicsRig rig;
    rig.backend.SetChassisDynamics(
        {.mass_kg = 10.0, .moment_of_inertia_kg_m2 = 1.0});
    ASSERT_TRUE(rig.Configure(cfg));

    std::array<MotorRequest, kMaxMotors> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      const double wx = kTargetVxMps - kTargetOmegaRadS * kModY[i];
      const double wy = kTargetOmegaRadS * kModX[i];
      cmd[2 * i + 1] = PositionReq(static_cast<uint16_t>(2 * i + 2),
                                   std::atan2(wy, wx) / kTauRad);
    }
    ASSERT_TRUE(rig.Apply(cmd));
    rig.Step(40);  // Settle steer azimuths at rest.
    for (std::size_t i = 0; i < 4; ++i) {
      const double wx = kTargetVxMps - kTargetOmegaRadS * kModY[i];
      const double wy = kTargetOmegaRadS * kModX[i];
      const double speed = std::hypot(wx, wy);
      cmd[2 * i] = VelocityReq(static_cast<uint16_t>(2 * i + 1),
                               speed / (kTauRad * kWheelRadiusM));
    }
    ASSERT_TRUE(rig.Apply(cmd));
    rig.Step(100);  // Reach coupled (|v| ~ 4 m/s, omega ~ 10 rad/s).
    ASSERT_GT(rig.backend.truth().omega_radps, 9.0);
    ASSERT_GT(
        std::hypot(rig.backend.truth().vx_mps, rig.backend.truth().vy_mps),
        3.5);

    // Phase 2: Frictionless free glide (F ~ 0, tau_z ~ 0) for 2.0 s.
    rig.backend.SetChassisDynamics({.mass_kg = kMassKg,
                                    .moment_of_inertia_kg_m2 = kMoiKgM2,
                                    .traction_coefficient = kIceMu});
    std::array<MotorRequest, kMaxMotors> neutral_cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      neutral_cmd[2 * i] = {static_cast<uint16_t>(2 * i + 1), Mode::kNeutral, 0,
                            0.0, 0.0};
      neutral_cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2),
                                Mode::kNeutral, 0, 0.0, 0.0};
    }
    ASSERT_TRUE(rig.Apply(neutral_cmd));

    const auto start = rig.backend.truth();
    const int glide_steps = static_cast<int>(
        std::llround(kGlideDurationS * 1e6 / static_cast<double>(step_us)));
    rig.Step(glide_steps, step_us);
    const auto& end = rig.backend.truth();

    const double expected_x = start.x_m + start.vx_mps * kGlideDurationS;
    const double expected_y = start.y_m + start.vy_mps * kGlideDurationS;
    const double speed0 = std::hypot(start.vx_mps, start.vy_mps);
    const double ux = start.vx_mps / speed0;
    const double uy = start.vy_mps / speed0;
    const double dx = end.x_m - start.x_m;
    const double dy = end.y_m - start.y_m;
    const double perp_drift_m = std::abs(-uy * dx + ux * dy);
    EXPECT_LT(perp_drift_m, kMaxDriftM);
    EXPECT_NEAR(end.x_m, expected_x, kMaxDriftM);
    EXPECT_NEAR(end.y_m, expected_y, kMaxDriftM);
    EXPECT_NEAR(end.omega_radps, start.omega_radps, 1e-6);
  }
}

}  // namespace
}  // namespace talos::hardware
