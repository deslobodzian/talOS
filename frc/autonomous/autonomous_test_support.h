#pragma once

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/autonomous/action.h"
#include "frc/autonomous/progress.h"
#include "frc/autonomous/routine_runner.h"
#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/straight_line.h"
#include "geometry/geometry_generated.h"
#include "talOS/geometry/se2.h"
#include "talOS/node/handles.h"
#include "talOS/node/testing.h"

namespace frc::autonomous::testing {

inline constexpr double kFieldLengthM = 16.0;
inline constexpr double kFieldWidthM = 8.0;
inline constexpr double kCorridorM = 0.25;
inline constexpr double kSampleStepM = 0.05;
inline constexpr double kTickDtS = 0.02;
inline constexpr std::int64_t kTickDtNs = 20'000'000LL;
inline constexpr std::int64_t kStartTimeNs = 1'000'000'000LL;
inline constexpr std::uint64_t kSampleBaseNs = 5'000'000'000ULL;
inline constexpr double kPosTolM = 0.12;
inline constexpr double kYawTolRad = 0.08;
inline constexpr double kExactEps = 1e-9;
inline constexpr double kDwellSpeedEpsMps = 1e-6;
inline constexpr int kMaxSimTicks = 600;
inline constexpr double kHalfPiRad = 0.5 * std::numbers::pi;
inline constexpr double kQuarterPiRad = 0.25 * std::numbers::pi;
inline constexpr double kNominalBatteryV = 12.6;
inline constexpr double kLowBatteryV = 7.5;
inline constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
inline constexpr double kInf = std::numeric_limits<double>::infinity();
inline constexpr talos::Duration kTickPeriod = std::chrono::milliseconds{20};
inline constexpr talos::Duration kCommandTimeout =
    std::chrono::milliseconds{100};
inline constexpr talos::Duration kSampleFreshBound =
    std::chrono::milliseconds{140};

inline constexpr frc::trajectory::StraightLineLimits kTestStraightLineLimits{
    .max_linear_mps = 3.0,
    .max_linear_accel_mps2 = 4.0,
    .max_angular_radps = 3.0,
    .max_angular_accel_radps2 = 6.0,
};

inline talos::geometry::SE2<double> MakePose(double x_m, double y_m,
                                             double yaw_rad) {
  return talos::geometry::SE2<double>{
      yaw_rad, talos::geometry::SE2<double>::Vector2{x_m, y_m}};
}

inline talos::Time TickTime(int tick,
                            std::int64_t start_ns = kStartTimeNs) noexcept {
  return talos::Time::from_nanos(start_ns +
                                 static_cast<std::int64_t>(tick) * kTickDtNs);
}

// Integrates robot-frame DriveCommand forward one tick in the field frame.
struct KinematicPlant {
  talos::geometry::SE2<double> pose = MakePose(0.0, 0.0, 0.0);
  double vx_robot_mps = 0.0;
  double vy_robot_mps = 0.0;
  double omega_radps = 0.0;

  void Apply(const DriveCommand& cmd, double dt_s) {
    if (cmd.active) {
      vx_robot_mps = cmd.vx_mps;
      vy_robot_mps = cmd.vy_mps;
      omega_radps = cmd.omega_radps;
    } else {
      vx_robot_mps = 0.0;
      vy_robot_mps = 0.0;
      omega_radps = 0.0;
    }
    const double yaw = pose.angle();
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double vx_field = c * vx_robot_mps - s * vy_robot_mps;
    const double vy_field = s * vx_robot_mps + c * vy_robot_mps;
    pose = MakePose(pose.translation().x() + vx_field * dt_s,
                    pose.translation().y() + vy_field * dt_s,
                    pose.angle() + omega_radps * dt_s);
  }
};

// Simple straight spatial path along +X from (1, 2) to (3, 2).
inline frc::trajectory::SpatialPath MakeSimpleSpatialPath(
    std::vector<frc::trajectory::SpatialEventMarker> markers = {}) {
  const std::vector<frc::trajectory::SpatialWaypoint> wps = {
      {.x_m = 1.0, .y_m = 2.0, .yaw_rad = 0.0, .corridor_m = kCorridorM},
      {.x_m = 3.0, .y_m = 2.0, .yaw_rad = 0.0, .corridor_m = kCorridorM},
  };
  const frc::trajectory::SpatialSpeedLimits limits{
      .max_linear_mps = 2.5,
      .max_linear_accel_mps2 = 3.5,
      .max_centripetal_accel_mps2 = 3.5,
  };
  return frc::trajectory::SpatialPath::FromWaypoints(wps, {}, {}, markers,
                                                     limits, kSampleStepM);
}

inline RoutineMotionConfig MakeTestMotionConfig() {
  RoutineMotionConfig cfg;
  cfg.mpcc.dt_s = 0.05;
  cfg.mpcc.max_linear_mps = 3.0;
  cfg.mpcc.max_linear_accel_mps2 = 4.0;
  cfg.mpcc.max_angular_radps = 3.0;
  cfg.mpcc.max_angular_accel_radps2 = 6.0;
  cfg.mpcc.position_tolerance_m = 0.10;
  cfg.mpcc.yaw_tolerance_rad = 0.06;
  cfg.mpcc.end_speed_tolerance_mps = 0.15;
  cfg.mpcc.end_omega_tolerance_radps = 0.20;
  cfg.follower.max_linear_mps = 3.5;
  cfg.follower.max_angular_radps = 4.0;
  cfg.follower.position_tolerance_m = 0.08;
  cfg.follower.heading_tolerance_rad = 0.06;
  cfg.straight_line = kTestStraightLineLimits;
  return cfg;
}

inline RunnerInput PoseInput(int tick, const talos::geometry::SE2<double>& pose,
                             bool pose_valid = true) {
  return RunnerInput{
      .now = TickTime(tick),
      .pose = pose,
      .pose_valid = pose_valid,
  };
}

inline RunnerOutput StepPlant(RoutineRunner& runner, KinematicPlant& plant,
                              int tick, std::uint64_t sample_time_ns = 0) {
  const RunnerOutput out = runner.Step(RunnerInput{
      .now = TickTime(tick),
      .pose = plant.pose,
      .vx_mps = plant.vx_robot_mps,
      .vy_mps = plant.vy_robot_mps,
      .omega_radps = plant.omega_radps,
      .pose_valid = true,
      .pose_sample_time_ns = sample_time_ns,
  });
  plant.Apply(out.drive, kTickDtS);
  return out;
}

inline RunnerOutput RunToFinish(RoutineRunner& runner, KinematicPlant& plant,
                                int start_tick = 0) {
  RunnerOutput out{};
  for (int t = start_tick; t < kMaxSimTicks; ++t) {
    out = StepPlant(runner, plant, t);
    if (out.phase != RunnerPhase::kRunning) {
      break;
    }
  }
  return out;
}

inline void ExpectRestDrive(const RunnerOutput& out) {
  EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  EXPECT_TRUE(out.drive.active);
  EXPECT_NEAR(out.drive.vx_mps, 0.0, kExactEps);
  EXPECT_NEAR(out.drive.vy_mps, 0.0, kExactEps);
  EXPECT_NEAR(out.drive.omega_radps, 0.0, kExactEps);
}

inline void ExpectReleasedDrive(const RunnerOutput& out) {
  EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  EXPECT_FALSE(out.drive.active);
  EXPECT_DOUBLE_EQ(out.drive.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(out.drive.vy_mps, 0.0);
  EXPECT_DOUBLE_EQ(out.drive.omega_radps, 0.0);
}

class ScopedShmObject {
 public:
  ScopedShmObject() {
    const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
    object_ = "/autonomous/" + std::string{info->test_suite_name()} + "/" +
              info->name();
    UnlinkProgressShm(object_);
  }
  ~ScopedShmObject() { UnlinkProgressShm(object_); }
  ScopedShmObject(const ScopedShmObject&) = delete;
  ScopedShmObject& operator=(const ScopedShmObject&) = delete;

  const std::string& name() const { return object_; }

 private:
  std::string object_;
};

inline std::string MakeBaseToml(std::string_view extra_auto_toml = "",
                                std::string_view extra_root_toml = "") {
  return std::string{R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.mechanism.motors.actuator]
can_id = 1
max_velocity_rps = 80.0
)"} + std::string{extra_root_toml} +
         "\n[subsystems.autonomous]\nperiod_us = 20000\n" +
         std::string{extra_auto_toml} + "\n";
}

inline void PublishPose(talos::testing::Sim& sim, double x_m = 2.0,
                        double y_m = 2.0, double yaw_rad = 0.0,
                        bool valid = true, bool localized = true,
                        double vx_mps = 0.0, double vy_mps = 0.0,
                        double omega_radps = 0.0,
                        std::optional<talos::Time> sample_time = std::nullopt) {
  sim.publish(
      "/pose_estimator/state",
      geometry::PoseEstimate{
          static_cast<std::uint64_t>(sample_time.value_or(sim.now()).nanos()),
          geometry::Pose2d{x_m, y_m, yaw_rad},
          geometry::Twist2d{vx_mps, vy_mps, omega_radps},
          valid,
          localized,
          0,
          0,
      });
}

}  // namespace frc::autonomous::testing
