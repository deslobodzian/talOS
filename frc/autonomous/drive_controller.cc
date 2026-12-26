#include "frc/autonomous/drive_controller.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <string_view>
#include <utility>

#include "frc/autonomous/params.h"
#include "talOS/configuration/field_config.h"
#include "talOS/geometry/se2.h"

namespace frc::autonomous {
namespace {

double Seconds(talos::Duration duration) noexcept {
  return std::chrono::duration<double>(duration).count();
}

bool UsableVelocity(const geometry::Twist2d& v) noexcept {
  return std::isfinite(v.vx_mps()) && std::isfinite(v.vy_mps()) &&
         std::isfinite(v.omega_radps());
}

}  // namespace

DriveConfig DriveController::LoadConfig(
    const talos::Node& node, talos::Duration command_timeout,
    std::optional<talos::config::FieldConfig> default_field) {
  const talos::config::FieldConfig field_fallback =
      node.field().value_or(default_field.value_or(talos::config::FieldConfig{
          .length_m = kDefaultFieldLengthM,
          .width_m = kDefaultFieldWidthM,
      }));

  DriveConfig cfg{};
  cfg.position_tolerance_m =
      PositiveParam(node, "position_tolerance_m", kDefaultPositionToleranceM);
  cfg.yaw_tolerance_rad =
      PositiveParam(node, "yaw_tolerance_rad", kDefaultYawToleranceRad);
  cfg.max_linear_mps =
      PositiveParam(node, "max_linear_mps", kDefaultMaxLinearMps);
  cfg.max_angular_radps =
      PositiveParam(node, "max_angular_radps", kDefaultMaxAngularRadps);
  cfg.max_linear_accel_mps2 =
      PositiveParam(node, "max_linear_accel_mps2", kDefaultMaxLinearAccelMps2);
  cfg.path_max_linear_accel_mps2 = PositiveParam(
      node, "path_max_linear_accel_mps2", cfg.max_linear_accel_mps2);
  cfg.max_angular_accel_radps2 = PositiveParam(node, "max_angular_accel_radps2",
                                               kDefaultMaxAngularAccelRadps2);
  cfg.replan_step_m = PositiveParam(node, "replan_step_m", kDefaultReplanStepM);
  cfg.replan_step_rad =
      PositiveParam(node, "replan_step_rad", kDefaultReplanStepRad);
  cfg.field_length_m =
      PositiveFieldDimension(node, "field_length_m", field_fallback.length_m);
  cfg.field_width_m =
      PositiveFieldDimension(node, "field_width_m", field_fallback.width_m);
  cfg.xy_feedback_per_m_mps =
      PositiveParam(node, "xy_feedback_per_m_mps", kDefaultXyFeedbackPerMMps);
  cfg.yaw_feedback_per_rad_radps = PositiveParam(
      node, "yaw_feedback_per_rad_radps", kDefaultYawFeedbackPerRadRadps);
  cfg.period = node.period();
  cfg.command_timeout = command_timeout;
  cfg.delay_compensation_s = FiniteParam(node, "delay_compensation_s", 0.0);
  if (cfg.delay_compensation_s < 0.0 ||
      cfg.delay_compensation_s > frc::trajectory::kMaxMpccDelayCompensationS) {
    BadParameter(node, "delay_compensation_s", "must be in [0, 0.5]");
  }
  cfg.velocity_lag_compensation_s =
      FiniteParam(node, "velocity_lag_compensation_s", 0.0);
  if (cfg.velocity_lag_compensation_s < 0.0 ||
      cfg.velocity_lag_compensation_s >
          frc::trajectory::kMaxMpccVelocityLagCompensationS) {
    BadParameter(node, "velocity_lag_compensation_s", "must be in [0, 0.5]");
  }
  return cfg;
}

DriveController::DriveController(const DriveConfig& config)
    : config_(config),
      field_mirror_(talos::config::FieldConfig{
          .length_m = config.field_length_m,
          .width_m = config.field_width_m,
      }) {}

bool DriveController::SampleFresh(const geometry::PoseEstimate& estimate,
                                  talos::Time now) const noexcept {
  // Double-fault bound (`command_timeout + 2 * period`, 140 ms at 100 ms /
  // 20 ms): catches a stalled pose estimator whose publication stays fresh
  // while carrying an old drivetrain sample.
  const std::uint64_t sample_ns = estimate.sample_time_ns();
  const std::int64_t now_ns = now.nanos();
  const std::int64_t max_age_ns =
      (config_.command_timeout + 2 * config_.period).count();
  if (sample_ns == 0 || now_ns <= 0 || max_age_ns < 0 ||
      sample_ns > static_cast<std::uint64_t>(now_ns)) {
    return false;
  }
  return static_cast<std::uint64_t>(now_ns) - sample_ns <=
         static_cast<std::uint64_t>(max_age_ns);
}

bool DriveController::HasUsableLocalizedPose(
    const talos::Subscription<geometry::PoseEstimate>& pose,
    talos::Time now) const noexcept {
  if (!pose.fresh() || !pose->valid() || !pose->localized()) return false;
  if (!SampleFresh(*pose, now) || !UsableVelocity(pose->velocity())) {
    return false;
  }
  const geometry::Pose2d& p = pose->pose();
  const talos::geometry::SE2<double> se2{
      p.yaw_rad(), talos::geometry::SE2<double>::Vector2{p.x_m(), p.y_m()}};
  return field_mirror_.IsUsablePose(se2);
}

RoutineMotionConfig DriveController::BuildRoutineMotionConfig(
    std::function<void(std::string_view, std::string_view)> on_stop_subsystem,
    std::uint8_t motion_phase_tag,
    std::optional<std::uint8_t> wait_phase_tag) const {
  RoutineMotionConfig cfg{};
  cfg.mpcc = frc::trajectory::BuildMpccConfig(frc::trajectory::MpccDriveParams{
      .max_linear_mps = config_.max_linear_mps,
      .max_linear_accel_mps2 = config_.path_max_linear_accel_mps2.value_or(
          config_.max_linear_accel_mps2),
      .max_angular_radps = config_.max_angular_radps,
      .max_angular_accel_radps2 = config_.max_angular_accel_radps2,
      .position_tolerance_m = config_.position_tolerance_m,
      .yaw_tolerance_rad = config_.yaw_tolerance_rad,
      .control_period_s = Seconds(config_.period),
      .delay_compensation_s = config_.delay_compensation_s,
      .velocity_lag_compensation_s = config_.velocity_lag_compensation_s,
      .dynamics = config_.swerve_dynamics,
  });

  cfg.follower.translation = {.kp = config_.xy_feedback_per_m_mps};
  cfg.follower.heading = {.kp = config_.yaw_feedback_per_rad_radps};
  cfg.follower.max_linear_mps = config_.max_linear_mps;
  cfg.follower.max_angular_radps = config_.max_angular_radps;
  cfg.follower.position_tolerance_m = config_.position_tolerance_m;
  cfg.follower.heading_tolerance_rad = config_.yaw_tolerance_rad;
  cfg.follower.max_step_s = Seconds(2 * config_.period);

  cfg.straight_line = {
      .max_linear_mps = config_.max_linear_mps,
      .max_linear_accel_mps2 = config_.max_linear_accel_mps2,
      .max_angular_radps = config_.max_angular_radps,
      .max_angular_accel_radps2 = config_.max_angular_accel_radps2,
  };
  cfg.on_stop_subsystem = std::move(on_stop_subsystem);
  cfg.drive_to_replan_step_m = config_.replan_step_m;
  cfg.drive_to_replan_step_rad = config_.replan_step_rad;
  cfg.motion_phase_tag = motion_phase_tag;
  cfg.wait_phase_tag = wait_phase_tag;
  return cfg;
}

}  // namespace frc::autonomous
