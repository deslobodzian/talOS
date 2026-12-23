#include <chrono>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

#include "drivetrain/topics.h"
#include "examples/mujoco_auto/main_processor/drivetrain/drivetrain.h"

namespace mujoco_auto {
namespace {

using frc::pose_estimator::ModuleOffsets;
using frc::pose_estimator::ModulePositions;
using frc::pose_estimator::SE2d;
using frc::pose_estimator::Se2EkfConfig;
using frc::pose_estimator::WrapAngleRad;
using frc::trajectory::AllianceFlip;
using frc::trajectory::FieldDimensions;
using frc::trajectory::IsValidFieldDimensions;
using frc::trajectory::TryFlipPose;

constexpr double kNsPerSecond = 1e9;
constexpr double kDefaultMaxSteerRadps = 20.0;
constexpr double kDefaultOdometryMaxLagS = 1.5;
constexpr double kDefaultOdomStdXM = 0.01;
constexpr double kDefaultOdomStdYM = 0.01;
constexpr double kDefaultOdomStdYawRad = 0.005;
constexpr double kDefaultPriorStdXM = 0.05;
constexpr double kDefaultPriorStdYM = 0.05;
constexpr double kDefaultPriorStdYawRad = 0.02;

double FiniteParam(const talos::Node& node, std::string_view key,
                   double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value)) {
    throw std::invalid_argument("drivetrain: parameter '" + std::string{key} +
                                "' must be finite");
  }
  return value;
}

double PositiveParam(const talos::Node& node, std::string_view key,
                     double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("drivetrain: parameter '" + std::string{key} +
                                "' must be positive and finite");
  }
  return value;
}

bool IsKnownAlliance(talos::driver_station::Alliance alliance) noexcept {
  return alliance == talos::driver_station::Alliance::kBlue ||
         alliance == talos::driver_station::Alliance::kRed;
}

std::optional<ModulePositions> ExtractModulePositions(
    const ::drivetrain::DrivetrainState& state) noexcept {
  const ModulePositions positions = {{
      {state.module0().distance_m(), state.module0().angle_rad()},
      {state.module1().distance_m(), state.module1().angle_rad()},
      {state.module2().distance_m(), state.module2().angle_rad()},
      {state.module3().distance_m(), state.module3().angle_rad()},
  }};
  for (const auto& mod : positions) {
    if (!std::isfinite(mod.distance_m) || !std::isfinite(mod.angle_rad)) {
      return std::nullopt;
    }
  }
  return positions;
}

}  // namespace

Drivetrain::Config Drivetrain::ParseConfig(
    const talos::Node& node, const ::drivetrain::SwerveGeometry& geometry) {
  Config cfg{};
  cfg.max_steer_radps =
      PositiveParam(node, "max_steer_radps", kDefaultMaxSteerRadps);

  const double init_x_m = FiniteParam(node, "initial_x_m", 0.0);
  const double init_y_m = FiniteParam(node, "initial_y_m", 0.0);
  const double init_yaw_rad = FiniteParam(node, "initial_yaw_rad", 0.0);
  cfg.initial_pose = SE2d(WrapAngleRad(init_yaw_rad), {init_x_m, init_y_m});

  const std::string flip = node.param<std::string>("alliance_flip", "rotate");
  if (flip == "rotate") {
    cfg.alliance_flip = AllianceFlip::kRotate;
  } else if (flip == "mirror") {
    cfg.alliance_flip = AllianceFlip::kMirror;
  } else {
    throw std::invalid_argument(
        "drivetrain: parameter 'alliance_flip' must be \"rotate\" or "
        "\"mirror\", got '" +
        flip + "'");
  }

  cfg.seed_alliance_flip = node.param<bool>("seed_alliance_flip", true);
  if (const auto field = node.field()) {
    cfg.field =
        FieldDimensions{.length_m = field->length_m, .width_m = field->width_m};
  }
  if (cfg.seed_alliance_flip && !IsValidFieldDimensions(cfg.field)) {
    throw std::invalid_argument(
        "drivetrain: [field] length_m and width_m must be finite and positive "
        "when seed_alliance_flip is true");
  }

  ModuleOffsets offsets{};
  for (std::size_t i = 0; i < ::drivetrain::kModuleCount; ++i) {
    offsets[i] = {geometry.modules[i].x_m, geometry.modules[i].y_m};
  }
  const double period_s = std::chrono::duration<double>{node.period()}.count();
  cfg.ekf_config = Se2EkfConfig{
      .module_offsets = offsets,
      .update_period_s = period_s,
      .min_step_s = period_s,
      .max_lag_s = kDefaultOdometryMaxLagS,
      .initial_pose = cfg.initial_pose,
      .odometry_std_x_m = kDefaultOdomStdXM,
      .odometry_std_y_m = kDefaultOdomStdYM,
      .odometry_std_yaw_rad = kDefaultOdomStdYawRad,
      .prior_std_x_m = kDefaultPriorStdXM,
      .prior_std_y_m = kDefaultPriorStdYM,
      .prior_std_yaw_rad = kDefaultPriorStdYawRad,
  };
  return cfg;
}

Drivetrain::Drivetrain(talos::Node& node)
    : node_{node},
      swerve_{node},
      cfg_{ParseConfig(node, swerve_.geometry())},
      target_{node},
      ds_{node},
      state_pub_{node.publish<::drivetrain::DrivetrainState>(
          ::drivetrain::topics::kState)},
      pose_pub_{node.publish<geometry::PoseEstimate>(kDrivetrainPoseTopic)},
      ekf_{cfg_.ekf_config} {}

void Drivetrain::ObserveDriverStation() noexcept {
  if (!seed_open_ || !ds_.connected()) return;
  if (ds_.enabled()) {
    seed_open_ = false;
    return;
  }
  const talos::driver_station::Alliance alliance = ds_.alliance();
  if (IsKnownAlliance(alliance)) {
    seed_alliance_ = alliance;
  }
}

void Drivetrain::UpdateOdometry(
    const ::drivetrain::DrivetrainState& state) noexcept {
  if (!state.modules_valid() || !state.yaw_valid() ||
      state.sample_time_ns() == 0 || !std::isfinite(state.yaw_rad())) {
    return;
  }
  const std::optional<ModulePositions> positions =
      ExtractModulePositions(state);
  if (!positions.has_value()) return;

  const std::uint64_t sample_ns = state.sample_time_ns();
  const double time_s = static_cast<double>(sample_ns) / kNsPerSecond;
  if (!ekf_.started()) {
    ekf_.Start(time_s, state.yaw_rad(), *positions);
    latest_sample_ns_ = sample_ns;
    return;
  }
  if (sample_ns > latest_sample_ns_) {
    if (ekf_.AddOdometry(time_s, state.yaw_rad(), *positions)) {
      latest_sample_ns_ = sample_ns;
    }
  }
}

void Drivetrain::ApplySeedIfNeeded() noexcept {
  if (!ekf_.started()) return;
  if (cfg_.seed_alliance_flip && !seed_alliance_.has_value()) return;
  const bool alliance_changed =
      cfg_.seed_alliance_flip && seed_alliance_ != seeded_alliance_;
  if (seeded_ && !alliance_changed) return;

  SE2d target_pose = cfg_.initial_pose;
  if (cfg_.seed_alliance_flip &&
      seed_alliance_ == talos::driver_station::Alliance::kRed) {
    const auto flipped =
        TryFlipPose(cfg_.initial_pose, cfg_.alliance_flip, cfg_.field);
    if (!flipped.has_value()) return;
    target_pose = *flipped;
  }
  ekf_.Reset(ekf_.last_yaw_rad(), ekf_.last_positions(), target_pose);
  seeded_ = true;
  seeded_alliance_ = seed_alliance_;
}

void Drivetrain::update() {
  ObserveDriverStation();
  const ::drivetrain::DrivetrainState& state = swerve_.Sample();
  if (const ::drivetrain::ChassisTarget* target = target_.get()) {
    swerve_.Drive(*target);
  } else {
    swerve_.Stop();
  }
  state_pub_.send(state);

  UpdateOdometry(state);
  ApplySeedIfNeeded();

  const bool valid = ekf_.started() && state.modules_valid() &&
                     state.yaw_valid() && state.sample_time_ns() > 0;
  const bool localized = valid && seeded_;
  const SE2d pose = ekf_.started() ? ekf_.pose() : cfg_.initial_pose;

  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double omega_radps = 0.0;
  if (valid && std::isfinite(state.vx_mps()) && std::isfinite(state.vy_mps()) &&
      std::isfinite(state.omega_radps())) {
    vx_mps = state.vx_mps();
    vy_mps = state.vy_mps();
    omega_radps = state.omega_radps();
  }

  pose_pub_.send(geometry::PoseEstimate{
      state.sample_time_ns(),
      geometry::Pose2d{pose.translation().x(), pose.translation().y(),
                       pose.angle()},
      geometry::Twist2d{vx_mps, vy_mps, omega_radps},
      valid,
      localized,
      /*accepted_observation_count=*/0u,
      /*rejected_observation_count=*/0u,
  });
}

}  // namespace mujoco_auto
