#pragma once

// Shared pure `MpccConfig` assembly used by both
// `frc::autonomous::DriveController::BuildRoutineMotionConfig` and offline
// tooling (such as Studio's auto builder and path optimizers) with zero
// dependency on `talOS/node` or `talOS/configuration`.

#include <optional>

#include "frc/trajectory/mpcc_types.h"
#include "frc/trajectory/straight_line.h"
#include "frc/trajectory/swerve_dynamics.h"

namespace frc::trajectory {

inline constexpr double kDefaultMpccPositionToleranceM = 0.10;
inline constexpr double kDefaultMpccYawToleranceRad = 0.05;
inline constexpr double kDefaultMpccControlPeriodS = 0.02;
inline constexpr double kMinMpccMaxStepS = 1e-3;
inline constexpr double kMaxMpccMaxStepS = 1.0;

// Autonomous drive limits, tolerances, loop period, opt-in lag compensation,
// and optional 1:1 swerve dynamics mapped into `MpccConfig`.
struct MpccDriveParams {
  double max_linear_mps = kDefaultAutoDriveLimits.max_linear_mps;
  double max_linear_accel_mps2 = kDefaultAutoDriveLimits.max_linear_accel_mps2;
  double max_angular_radps = kDefaultAutoDriveLimits.max_angular_radps;
  double max_angular_accel_radps2 =
      kDefaultAutoDriveLimits.max_angular_accel_radps2;
  double position_tolerance_m = kDefaultMpccPositionToleranceM;
  double yaw_tolerance_rad = kDefaultMpccYawToleranceRad;
  double control_period_s = kDefaultMpccControlPeriodS;
  double delay_compensation_s = 0.0;
  double velocity_lag_compensation_s = 0.0;
  std::optional<SwerveDynamicModel> dynamics;
};

// Builds the authoritative `MpccConfig` from `params`. Keeps prediction step
// `dt_s` decoupled from `control_period_s` and clamps `max_step_s` around
// `2 * control_period_s` into `[kMinMpccMaxStepS, kMaxMpccMaxStepS]`
// (REQ-CONTRACT-29).
MpccConfig BuildMpccConfig(const MpccDriveParams& params) noexcept;

}  // namespace frc::trajectory
