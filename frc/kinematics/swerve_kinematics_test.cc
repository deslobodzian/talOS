#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>

#include "frc/kinematics/geometry.h"
#include "frc/kinematics/geometry_toml.h"
#include "frc/kinematics/swerve.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"

namespace drivetrain {
namespace {

constexpr double kTau = 2 * std::numbers::pi;

std::string Runfile(const char* env) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* location = std::getenv(env);
  if (!runfiles || location == nullptr) {
    throw std::runtime_error(std::string{"runfile unavailable: "} + env + " " +
                             error);
  }
  return runfiles->Rlocation(location);
}

std::string ConfigPath() { return Runfile("TALOS_TEST_CONFIG"); }

talos::config::RobotConfig Config() {
  return talos::config::ParseRobotConfig(ConfigPath());
}

SwerveGeometry Geometry() {
  return BuildSwerveGeometry(Config(), "drivetrain");
}

// --- kinematics ----------------------------------------------------------

TEST(Swerve, TranslationAndReverseTakeTheShorterSteeringPath) {
  const SwerveGeometry geometry = Geometry();
  SwerveKinematics kinematics{geometry};
  const double rps = 1.0 / (kTau * geometry.modules[0].wheel_radius_m);
  for (const double vx : {1.0, -1.0}) {
    const auto modules = kinematics.ToModuleStates({vx, 0, 0}, {});
    if (!modules.has_value()) {
      FAIL() << "ToModuleStates returned nullopt";
    }
    for (const ModuleState& m : *modules) {
      EXPECT_NEAR(m.drive_rps, vx * rps, 1e-12);  // reversed, not turned
      EXPECT_NEAR(m.steer_rot, 0, 1e-12);
    }
  }
  const auto sideways = kinematics.ToModuleStates({0, 1, 0}, {});
  if (!sideways.has_value()) {
    FAIL() << "ToModuleStates returned nullopt";
  }
  for (const ModuleState& m : *sideways) EXPECT_NEAR(m.steer_rot, 0.25, 1e-12);
}

TEST(Swerve, SteersFromTheCurrentAzimuthAndAStoppedWheelHolds) {
  const SwerveGeometry geometry = Geometry();
  SwerveKinematics kinematics{geometry};
  // Wound up 3 turns: forward is reached without unwinding.
  std::array<ModuleState, kModuleCount> current{};
  for (ModuleState& m : current) m.steer_rot = 3.0;
  const auto forward = kinematics.ToModuleStates({1, 0, 0}, current);
  ASSERT_TRUE(forward.has_value());
  for (const ModuleState& m : *forward) {
    EXPECT_GT(m.drive_rps, 0);
    EXPECT_NEAR(m.steer_rot, 3.0, 1e-12);
  }
  // 0.4 rotations off forward: reverse and turn 0.1 rather than 0.4.
  for (ModuleState& m : current) m.steer_rot = 0.4;
  const auto reversed = kinematics.ToModuleStates({1, 0, 0}, current);
  ASSERT_TRUE(reversed.has_value());
  for (const ModuleState& m : *reversed) {
    EXPECT_LT(m.drive_rps, 0);
    EXPECT_NEAR(m.steer_rot, 0.5, 1e-12);
  }
  // No motion: every wheel stays where it points.
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    current[i].steer_rot = 0.1 * static_cast<double>(i);
  }
  const auto stopped = kinematics.ToModuleStates({0, 0, 0}, current);
  ASSERT_TRUE(stopped.has_value());
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    EXPECT_EQ((*stopped)[i].drive_rps, 0);
    EXPECT_NEAR((*stopped)[i].steer_rot, 0.1 * i, 1e-12);
  }
}

TEST(Swerve, SubThresholdRotationHoldsModuleAngles) {
  // Heading-hold noise after the driver lets go: a rotation whose wheel
  // speeds stay under kHoldFraction of each module's top speed must not
  // re-steer.
  const SwerveGeometry geometry = Geometry();
  SwerveKinematics kinematics{geometry};
  std::array<ModuleState, kModuleCount> current{};
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    current[i].steer_rot = 0.05 * static_cast<double>(i);
  }
  double radius_m = 0.0;
  double max_mps = std::numeric_limits<double>::infinity();
  for (const SwerveModule& module : geometry.modules) {
    radius_m = std::max(radius_m, std::hypot(module.x_m, module.y_m));
    max_mps = std::min(max_mps,
                       WheelSpeed(module.max_drive_rps, module.wheel_radius_m));
  }
  constexpr double kFraction = SwerveKinematics::kHoldFraction;
  const double below = 0.9 * kFraction * max_mps / radius_m;
  for (const double omega : {1e-4, below, -below}) {
    SCOPED_TRACE(omega);
    const auto held = kinematics.ToModuleStates({0, 0, omega}, current, 0.005);
    ASSERT_TRUE(held.has_value());
    for (std::size_t i = 0; i < kModuleCount; ++i) {
      EXPECT_EQ((*held)[i].drive_rps, 0) << geometry.modules[i].name;
      EXPECT_NEAR((*held)[i].steer_rot, current[i].steer_rot, 1e-12)
          << geometry.modules[i].name;
    }
  }
  // Just above the threshold every wheel steers to its rotation angle.
  const double above = 1.1 * kFraction * max_mps / radius_m;
  const auto turning = kinematics.ToModuleStates({0, 0, above}, {}, 0.005);
  ASSERT_TRUE(turning.has_value());
  EXPECT_NEAR((*turning)[0].steer_rot, 0.125, 1e-9);  // back_left
  EXPECT_NE((*turning)[0].drive_rps, 0);
}

TEST(Swerve, RotationDesaturationAndInvalidInput) {
  const SwerveGeometry geometry = Geometry();
  SwerveKinematics kinematics{geometry};
  const auto spin = kinematics.ToModuleStates({0, 0, 1}, {});
  if (!spin.has_value()) {
    FAIL() << "ToModuleStates returned nullopt";
  }
  EXPECT_LT((*spin)[0].drive_rps, 0);  // back_left
  EXPECT_NEAR((*spin)[0].steer_rot, 0.125, 1e-12);
  EXPECT_GT((*spin)[1].drive_rps, 0);  // back_right
  EXPECT_NEAR((*spin)[1].steer_rot, -0.125, 1e-12);

  const auto fast = kinematics.ToModuleStates({100, 0, 0}, {});
  if (!fast.has_value()) {
    FAIL() << "ToModuleStates returned nullopt";
  }
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    EXPECT_NEAR((*fast)[i].drive_rps, geometry.modules[i].max_drive_rps, 1e-12);
  }

  EXPECT_FALSE(kinematics.ToModuleStates(
      {std::numeric_limits<double>::quiet_NaN(), 0, 0}, {}));
  EXPECT_FALSE(kinematics.ToModuleStates(
      {0, 0, std::numeric_limits<double>::infinity()}, {}));
}

TEST(Swerve, EachModuleIsLimitedByItsOwnDriveAndWheel) {
  // One module with a slower drive and one with a bigger wheel: the same
  // factor scales every wheel until the tightest reaches its own maximum.
  SwerveGeometry geometry = Geometry();
  geometry.modules[1].max_drive_rps = 10;
  geometry.modules[2].wheel_radius_m *= 2;
  SwerveKinematics kinematics{geometry};
  const auto fast = kinematics.ToModuleStates({100, 0, 0}, {});
  if (!fast.has_value()) {
    FAIL() << "Expected module states for valid chassis speeds";
  }
  const auto& fast_states = *fast;
  EXPECT_NEAR(fast_states[1].drive_rps, 10, 1e-9);
  EXPECT_NEAR(fast_states[0].drive_rps, 10, 1e-9);
  EXPECT_NEAR(fast_states[3].drive_rps, 10, 1e-9);
  EXPECT_NEAR(fast_states[2].drive_rps, 5, 1e-9);  // same ground speed
}

TEST(Swerve, EveryUsableSubsetRecoversTheCommandedTwist) {
  SwerveKinematics kinematics{Geometry()};
  const ChassisSpeeds target{1.0, -0.5, 0.8};
  for (unsigned mask = 0; mask < 16; ++mask) {
    SCOPED_TRACE(mask);
    const bool usable = std::popcount(mask) >= 2;
    EXPECT_EQ(kinematics.UsableSubset(mask), usable);
    const auto initial = kinematics.ToModuleStates(target, {}, 0.0, mask);
    ASSERT_EQ(initial.has_value(), usable);
    if (!usable) {
      const auto speeds = kinematics.ToChassisSpeeds({}, mask);
      EXPECT_EQ(speeds.vx_mps, 0);
      EXPECT_EQ(speeds.vy_mps, 0);
      EXPECT_EQ(speeds.omega_radps, 0);
      continue;
    }
    const auto aligned = kinematics.ToModuleStates(target, *initial, 0.0, mask);
    ASSERT_TRUE(aligned.has_value());
    const auto speeds = kinematics.ToChassisSpeeds(*aligned, mask);
    EXPECT_NEAR(speeds.vx_mps, target.vx_mps, 1e-9);
    EXPECT_NEAR(speeds.vy_mps, target.vy_mps, 1e-9);
    EXPECT_NEAR(speeds.omega_radps, target.omega_radps, 1e-9);
  }
}

TEST(Swerve, SingularAndIllConditionedSubsetsAreNotDrivenOrSolved) {
  for (double separation : {0.0, 1e-8}) {
    auto geometry = Geometry();
    geometry.modules[1].x_m = geometry.modules[0].x_m + separation;
    geometry.modules[1].y_m = geometry.modules[0].y_m;
    SwerveKinematics kinematics{geometry};
    EXPECT_FALSE(kinematics.UsableSubset(3));
    EXPECT_FALSE(kinematics.ToModuleStates({1, 0, 0}, {}, 0, 3));
    const auto speeds = kinematics.ToChassisSpeeds({}, 3);
    EXPECT_EQ(speeds.vx_mps, 0);
    EXPECT_EQ(speeds.vy_mps, 0);
    EXPECT_EQ(speeds.omega_radps, 0);
    EXPECT_TRUE(kinematics.UsableSubset(15));
  }
}

TEST(Swerve, CosineScalingSuppressesMisalignedDrive) {
  const auto geometry = Geometry();
  SwerveKinematics kinematics{geometry};
  const double full = WheelRps(1.0, geometry.modules[0].wheel_radius_m);
  for (double angle : {0.0, 0.125, 0.25}) {
    std::array<ModuleState, kModuleCount> current{};
    for (auto& module : current) module.steer_rot = angle;
    const auto states = kinematics.ToModuleStates({1, 0, 0}, current);
    if (!states.has_value()) {
      FAIL() << "Expected module states for valid chassis speeds";
    }
    const auto& module_states = *states;
    for (const auto& state : module_states) {
      EXPECT_NEAR(state.drive_rps, full * std::cos(angle * kTau), 1e-12);
    }
  }
}

TEST(Swerve, DiscretizationCompensatesCombinedTranslationAndRotation) {
  SwerveKinematics kinematics{Geometry()};
  constexpr double dt = 0.02;
  const auto initial = kinematics.ToModuleStates({1, 0.5, 2}, {}, dt);
  if (!initial.has_value()) {
    FAIL() << "Expected initial module states";
  }
  const auto aligned = kinematics.ToModuleStates({1, 0.5, 2}, *initial, dt);
  if (!aligned.has_value()) {
    FAIL() << "Expected aligned module states";
  }
  const auto actual = kinematics.ToChassisSpeeds(*aligned);
  // Independent Twist2d log oracle for (vx,vy,omega,dt)=(1,0.5,2,0.02):
  // a=0.02, c=a*cot(a), (vx',vy')=(c+0.5*a, -a+0.5*c).
  EXPECT_NEAR(actual.vx_mps, 1.0098666631109754, 1e-12);
  EXPECT_NEAR(actual.vy_mps, 0.47993333155548773, 1e-12);
  EXPECT_NEAR(actual.omega_radps, 2.0, 1e-12);
  EXPECT_GT(std::abs(actual.vy_mps - 0.5), 0.01);
}

TEST(Swerve, ForwardKinematicsHandlesOffCenterNonSquareLayout) {
  auto geometry = Geometry();
  const std::array<double, kModuleCount> xs{0.1, 0.9, 0.2, 1.1};
  const std::array<double, kModuleCount> ys{-0.2, 0.1, 0.6, 0.8};
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    geometry.modules[i].x_m = xs[i];
    geometry.modules[i].y_m = ys[i];
  }
  SwerveKinematics kinematics{geometry};
  std::array<ModuleState, kModuleCount> sideways{};
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    sideways[i] = {WheelRps(0.5, geometry.modules[i].wheel_radius_m), 0.25};
  }
  const auto translation = kinematics.ToChassisSpeeds(sideways);
  EXPECT_NEAR(translation.vx_mps, 0.0, 1e-15);
  EXPECT_NEAR(translation.vy_mps, 0.5, 1e-15);
  EXPECT_NEAR(translation.omega_radps, 0.0, 1e-15);
  for (const ChassisSpeeds requested :
       {ChassisSpeeds{0.4, -0.3, 0.2}, ChassisSpeeds{-0.2, 0.5, -0.4}}) {
    const auto initial = kinematics.ToModuleStates(requested, {});
    ASSERT_TRUE(initial.has_value());
    const auto aligned = kinematics.ToModuleStates(requested, *initial);
    ASSERT_TRUE(aligned.has_value());
    const auto recovered = kinematics.ToChassisSpeeds(*aligned);
    EXPECT_NEAR(recovered.vx_mps, requested.vx_mps, 1e-12);
    EXPECT_NEAR(recovered.vy_mps, requested.vy_mps, 1e-12);
    EXPECT_NEAR(recovered.omega_radps, requested.omega_radps, 1e-12);
  }
}

// --- geometry from config ------------------------------------------------

TEST(SwerveGeometry, RejectsUnknownAndCrossedDeviceReferences) {
  const auto config = Config();
  const toml::table* geometry =
      talos::config::GetSubsystemTable(config, "drivetrain", "geometry");
  ASSERT_NE(geometry, nullptr);

  auto mutated = *geometry;
  mutated["modules"].as_array()->get(0)->as_table()->insert_or_assign(
      "drive", "no_such_motor");
  EXPECT_THROW(BuildSwerveGeometry(config, "drivetrain", mutated),
               std::invalid_argument);

  // Another module's encoder: the steer motor's feedback sensor no longer
  // matches, which must not be silently accepted.
  mutated = *geometry;
  mutated["modules"].as_array()->get(0)->as_table()->insert_or_assign(
      "encoder", "front_right_encoder");
  EXPECT_THROW(BuildSwerveGeometry(config, "drivetrain", mutated),
               std::invalid_argument);

  // A steer motor on its own rotor: azimuth would be relative to boot.
  auto rotor = config;
  for (auto& motor : rotor.hardware.motors) {
    if (motor.name == "front_left_steer") {
      motor.feedback = talos::hardware::Feedback::kRotor;
    }
  }
  try {
    BuildSwerveGeometry(rotor, "drivetrain", *geometry);
    ADD_FAILURE() << "Rotor steer feedback was accepted";
  } catch (const std::invalid_argument& error) {
    EXPECT_NE(std::string{error.what()}.find("RemoteCANcoder"),
              std::string::npos)
        << error.what();
  }

  // A steer motor whose frame is not declared absolute: the devices layer
  // would hold its positions neutral until a rezero that never comes.
  auto relative = config;
  for (auto& motor : relative.hardware.motors) {
    if (motor.name == "front_left_steer") {
      motor.absolute_position_frame.value = false;
    }
  }
  try {
    BuildSwerveGeometry(relative, "drivetrain", *geometry);
    ADD_FAILURE() << "A steer motor without an absolute frame was accepted";
  } catch (const std::invalid_argument& error) {
    EXPECT_NE(std::string{error.what()}.find("position_frame"),
              std::string::npos)
        << error.what();
  }

  // An encoder geared to the module: its frame does not survive a reset.
  auto geared = config;
  for (auto& motor : geared.hardware.motors) {
    if (motor.name == "front_left_steer") motor.sensor_to_mechanism_ratio = 2;
  }
  try {
    BuildSwerveGeometry(geared, "drivetrain", *geometry);
    ADD_FAILURE() << "A geared steer encoder was accepted";
  } catch (const std::invalid_argument& error) {
    EXPECT_NE(std::string{error.what()}.find("sensor_to_mechanism_ratio"),
              std::string::npos)
        << error.what();
  }

  // A drive motor used as a steer motor (no continuous wrap).
  mutated = *geometry;
  mutated["modules"].as_array()->get(0)->as_table()->insert_or_assign(
      "steer", "front_left_drive");
  EXPECT_THROW(BuildSwerveGeometry(config, "drivetrain", mutated),
               std::invalid_argument);
}

TEST(SwerveGeometry, RequiresExactlyFourModulesAndAPositiveWheelRadius) {
  const auto config = Config();
  const toml::table* geometry =
      talos::config::GetSubsystemTable(config, "drivetrain", "geometry");
  ASSERT_NE(geometry, nullptr);

  auto short_table = *geometry;
  short_table["modules"].as_array()->pop_back();
  EXPECT_THROW(BuildSwerveGeometry(config, "drivetrain", short_table),
               std::invalid_argument);

  auto bad_radius = *geometry;
  bad_radius.insert_or_assign("wheel_radius_m", 0.0);
  EXPECT_THROW(BuildSwerveGeometry(config, "drivetrain", bad_radius),
               std::invalid_argument);
}

// REQ-CONTRACT-38: steering with the wheel held moves the drive by
// coupling x steer; the wheel's own rotation excludes it, and a drive demand
// adds it back. No coupling, and a non-finite steer reading, leave every
// value bit-identical.
TEST(Swerve, SteerCouplingSignAndZeroDefault) {
  EXPECT_DOUBLE_EQ(WheelFromDrive(1.0, 0.25, 0.5), 0.875);
  EXPECT_DOUBLE_EQ(WheelFromDrive(1.0, -0.25, 0.5), 1.125);
  EXPECT_DOUBLE_EQ(DriveFromWheel(0.875, 0.25, 0.5), 1.0);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const double drive : {0.0, -0.0, 1.0 / 3.0, -7.25e5}) {
    for (const double steer : {0.0, 0.3, -1e9, nan, inf}) {
      EXPECT_EQ(std::bit_cast<std::uint64_t>(WheelFromDrive(drive, steer, 0.0)),
                std::bit_cast<std::uint64_t>(drive));
      EXPECT_EQ(std::bit_cast<std::uint64_t>(DriveFromWheel(drive, steer, 0.0)),
                std::bit_cast<std::uint64_t>(drive));
    }
    EXPECT_EQ(WheelFromDrive(drive, nan, 0.5), drive);
    EXPECT_EQ(DriveFromWheel(drive, -inf, 0.5), drive);
  }
}

// REQ-CONTRACT-38: couple_ratio, for the drivetrain or one module, is refused
// when non-finite or beyond +-10 drive-rotor rotations per module rotation,
// naming the key; at the bound it is accepted.
TEST(SwerveGeometry, CoupleRatioIsFiniteAndBounded) {
  const auto config = Config();
  const toml::table* geometry =
      talos::config::GetSubsystemTable(config, "drivetrain", "geometry");
  ASSERT_NE(geometry, nullptr);
  for (const double bad :
       {std::numeric_limits<double>::quiet_NaN(), 10.5, -10.5}) {
    SCOPED_TRACE(bad);
    auto drivetrain_wide = *geometry;
    drivetrain_wide.insert_or_assign("couple_ratio", bad);
    try {
      BuildSwerveGeometry(config, "drivetrain", drivetrain_wide);
      ADD_FAILURE() << "accepted";
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string{error.what()}.find("couple_ratio"),
                std::string::npos)
          << error.what();
    }
    auto one_module = *geometry;
    one_module["modules"].as_array()->get(1)->as_table()->insert_or_assign(
        "couple_ratio", bad);
    EXPECT_THROW(BuildSwerveGeometry(config, "drivetrain", one_module),
                 std::invalid_argument);
  }
  auto at_bound = *geometry;
  at_bound.insert_or_assign("couple_ratio", -10.0);
  at_bound["modules"].as_array()->get(1)->as_table()->insert_or_assign(
      "couple_ratio", 3.5);
  const SwerveGeometry built =
      BuildSwerveGeometry(config, "drivetrain", at_bound);
  EXPECT_EQ(built.modules[0].drive_per_steer_rot, -10.0);
  EXPECT_EQ(built.modules[1].drive_per_steer_rot, 3.5);
  EXPECT_EQ(Geometry().modules[0].drive_per_steer_rot, 0.0);
}

// REQ-CONTRACT-38: the coupling is in drive-rotor rotations; the node works
// in the drive's mechanism (wheel) rotations, so a drive geared 2:1 takes
// half of it.
TEST(SwerveGeometry, CouplingDividesByTheDriveRatio) {
  auto config = Config();
  for (auto& motor : config.hardware.motors)
    if (motor.name == "front_left_drive") motor.sensor_to_mechanism_ratio = 2.0;
  auto table =
      *talos::config::GetSubsystemTable(config, "drivetrain", "geometry");
  table.insert_or_assign("couple_ratio", 0.5);
  const SwerveGeometry built = BuildSwerveGeometry(config, "drivetrain", table);
  EXPECT_EQ(built.modules[2].drive_per_steer_rot, 0.25);
  EXPECT_EQ(built.modules[0].drive_per_steer_rot, 0.5);
}

// REQ-CONTRACT-38: that division holds only for a Rotor-feedback drive, so a
// coupling on any other drive is refused; no coupling needs nothing.
TEST(SwerveGeometry, CouplingNeedsARotorFeedbackDrive) {
  auto config = Config();
  for (auto& motor : config.hardware.motors)
    if (motor.name == "front_left_drive")
      motor.feedback = talos::hardware::Feedback::kRemoteCANcoder;
  auto table =
      *talos::config::GetSubsystemTable(config, "drivetrain", "geometry");
  table.insert_or_assign("couple_ratio", 0.5);
  EXPECT_THROW(BuildSwerveGeometry(config, "drivetrain", table),
               std::invalid_argument);
  table.insert_or_assign("couple_ratio", 0.0);
  EXPECT_NO_THROW(BuildSwerveGeometry(config, "drivetrain", table));
}

}  // namespace
}  // namespace drivetrain
