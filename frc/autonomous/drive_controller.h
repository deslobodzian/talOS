#pragma once

// Autonomous drive configuration, pose usability, and RoutineRunner motion
// bridge.
//
// Encapsulates the sample-freshness double-fault bound
// (`command_timeout + 2 * period`, e.g. 140 ms at 100 ms / 20 ms), field-box
// pose usability via FieldMirror, and RoutineMotionConfig assembly (replan
// step thresholds, 2 * period stall cap, and Phase::DRIVE tagging). Owns no
// topics or target lanes.

#include <cstdint>
#include <functional>
#include <optional>
#include <string_view>

#include "autonomous/autonomous_message_generated.h"
#include "frc/autonomous/field_mirror.h"
#include "frc/autonomous/routine_runner.h"
#include "frc/autonomous/swerve_dynamics_config.h"
#include "frc/trajectory/mpcc_config_builder.h"
#include "frc/trajectory/straight_line.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "geometry/geometry_generated.h"
#include "talOS/configuration/field_config.h"
#include "talOS/node/node.h"

namespace frc::autonomous {

inline constexpr double kDefaultPositionToleranceM =
    frc::trajectory::kDefaultMpccPositionToleranceM;
inline constexpr double kDefaultYawToleranceRad =
    frc::trajectory::kDefaultMpccYawToleranceRad;
inline constexpr double kDefaultMaxLinearMps =
    frc::trajectory::kDefaultAutoDriveLimits.max_linear_mps;
inline constexpr double kDefaultMaxAngularRadps =
    frc::trajectory::kDefaultAutoDriveLimits.max_angular_radps;
inline constexpr double kDefaultMaxLinearAccelMps2 =
    frc::trajectory::kDefaultAutoDriveLimits.max_linear_accel_mps2;
inline constexpr double kDefaultMaxAngularAccelRadps2 =
    frc::trajectory::kDefaultAutoDriveLimits.max_angular_accel_radps2;
inline constexpr double kDefaultReplanStepM = 0.15;
inline constexpr double kDefaultReplanStepRad = 0.1;
// Year-agnostic default floor dimensions (REQ-CONTRACT-48); seasonal robots
// configure `[field]` in robot.toml, pass `default_field`, or override
// `field_length_m` / `field_width_m`.
inline constexpr double kDefaultFieldLengthM = 16.0;
inline constexpr double kDefaultFieldWidthM = 8.0;
inline constexpr double kDefaultXyFeedbackPerMMps = 2.0;
inline constexpr double kDefaultYawFeedbackPerRadRadps = 1.0;

struct DriveConfig {
  double position_tolerance_m = kDefaultPositionToleranceM;
  double yaw_tolerance_rad = kDefaultYawToleranceRad;
  double max_linear_mps = kDefaultMaxLinearMps;
  double max_angular_radps = kDefaultMaxAngularRadps;
  double max_linear_accel_mps2 = kDefaultMaxLinearAccelMps2;
  // On paths, which slow for their bends and take a live limit; straight
  // drive_to lines keep to max_linear_accel_mps2, which paths use too if unset.
  std::optional<double> path_max_linear_accel_mps2;
  double max_angular_accel_radps2 = kDefaultMaxAngularAccelRadps2;
  double replan_step_m = kDefaultReplanStepM;
  double replan_step_rad = kDefaultReplanStepRad;
  double field_length_m = kDefaultFieldLengthM;
  double field_width_m = kDefaultFieldWidthM;
  double xy_feedback_per_m_mps = kDefaultXyFeedbackPerMMps;
  double yaw_feedback_per_rad_radps = kDefaultYawFeedbackPerRadRadps;
  talos::Duration period{};
  talos::Duration command_timeout{};
  // Opt-in MPCC transport delay and first-order velocity lag compensation (s);
  // 0.0 disables each (bit-identical to uncompensated behavior).
  double delay_compensation_s = 0.0;
  double velocity_lag_compensation_s = 0.0;
  // Optional 1:1 swerve dynamic model forwarded to RoutineMotionConfig::mpcc.
  std::optional<frc::trajectory::SwerveDynamicModel> swerve_dynamics;
};

class DriveController {
 public:
  // Loads and validates all drive-controller and field-dimension parameters
  // from `node`, throwing std::invalid_argument naming the exact key on error.
  // Field dimensions fall back to `[field]` in robot.toml, then `default_field`
  // when supplied, then kDefaultFieldLengthM / kDefaultFieldWidthM.
  static DriveConfig LoadConfig(
      const talos::Node& node, talos::Duration command_timeout,
      std::optional<talos::config::FieldConfig> default_field = std::nullopt);

  explicit DriveController(const DriveConfig& config);

  double field_length_m() const noexcept { return config_.field_length_m; }
  double field_width_m() const noexcept { return config_.field_width_m; }
  const FieldMirror& field_mirror() const noexcept { return field_mirror_; }
  const DriveConfig& config() const noexcept { return config_; }

  // Returns true iff the drivetrain sample timestamp `sample_time_ns` is
  // non-zero, not in the future, and at most `command_timeout + 2 * period`
  // old (140 ms at 100 ms / 20 ms).
  bool SampleFresh(const geometry::PoseEstimate& estimate,
                   talos::Time now) const noexcept;

  // Returns true iff `pose` is fresh, valid, localized, sample-fresh, inside
  // the field usable-pose box [-L, 2L] x [-W, 2W], and has finite velocity.
  bool HasUsableLocalizedPose(
      const talos::Subscription<geometry::PoseEstimate>& pose,
      talos::Time now) const noexcept;

  // Builds a RoutineMotionConfig matching this controller's tolerances,
  // kinematic limits, optional swerve dynamics, replan thresholds, 2 * period
  // stall cap, and phase tags.
  RoutineMotionConfig BuildRoutineMotionConfig(
      std::function<void(std::string_view, std::string_view)>
          on_stop_subsystem = {},
      std::uint8_t motion_phase_tag =
          static_cast<std::uint8_t>(::autonomous::Phase::DRIVE),
      std::optional<std::uint8_t> wait_phase_tag = std::nullopt) const;

 private:
  DriveConfig config_;
  FieldMirror field_mirror_;
};

}  // namespace frc::autonomous
