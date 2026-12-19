#include "frc/pose_estimator/pose_estimator_node.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>

#include "drivetrain/topics.h"
#include "pose_estimator/topics.h"
#include "talOS/introspection/names.h"

namespace frc::pose_estimator {
namespace {

constexpr std::string_view kDrivetrainSubsystem = "drivetrain";
constexpr double kUsPerSecond = 1e6;
constexpr double kNsPerSecond = 1e9;
constexpr double kNsPerUs = 1'000.0;

constexpr double kDefaultFutureToleranceUs = 20'000.0;
constexpr double kDefaultDrivetrainTimeoutUs = 100'000.0;
// Typical swerve wheel free speed is ~4.6 m/s; default includes >2x margin.
constexpr double kDefaultMaxOdometrySpeedMps = 10.0;
constexpr double kDefaultMaxOdometryYawRateRadps = 25.0;
constexpr double kDefaultMaxInnovationM = 3.0;
constexpr double kDefaultMaxYawInnovationRad = 0.2618;

constexpr double kDefaultKalmanStdXM = 0.1;
constexpr double kDefaultKalmanStdYM = 0.1;
constexpr double kDefaultKalmanStdYawRad = 0.1;
constexpr double kDefaultOdomStdXM = 0.01;
constexpr double kDefaultOdomStdYM = 0.01;
constexpr double kDefaultOdomStdYawRad = 0.005;
constexpr double kDefaultPriorStdXM = 1.0;
constexpr double kDefaultPriorStdYM = 1.0;
constexpr double kDefaultPriorStdYawRad = 0.5;
constexpr double kHalfFactor = 0.5;

// Major semi-axis (1-sigma) of the 2x2 planar position covariance block in
// body-tangent coordinates (yaw, x, y). Rotation-invariant and zero-allocation.
double MaxPositionStdM(const Eigen::Matrix3d& cov) noexcept {
  const double a = cov(1, 1);
  const double b = cov(1, 2);
  const double c = cov(2, 2);
  if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c)) {
    return 0.0;
  }
  const double half_trace = kHalfFactor * (a + c);
  const double half_diff = kHalfFactor * (a - c);
  const double lambda_max = half_trace + std::hypot(half_diff, b);
  if (!std::isfinite(lambda_max) || lambda_max <= 0.0) {
    return 0.0;
  }
  return std::sqrt(lambda_max);
}

double PositiveParam(const talos::Node& node, std::string_view key,
                     double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("pose_estimator: " + std::string(key) +
                                " must be positive and finite");
  }
  return value;
}

double FiniteParam(const talos::Node& node, std::string_view key,
                   double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value)) {
    throw std::invalid_argument("pose_estimator: " + std::string(key) +
                                " must be finite");
  }
  return value;
}

bool IsKnownAlliance(talos::driver_station::Alliance alliance) noexcept {
  return alliance == talos::driver_station::Alliance::kBlue ||
         alliance == talos::driver_station::Alliance::kRed;
}

std::optional<ModulePositions> ExtractModulePositions(
    const drivetrain::DrivetrainState& state) noexcept {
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

ModuleOffsets ReadModuleOffsets(const talos::Node& node) {
  ModuleOffsets offsets{};
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const std::string prefix = "geometry.modules[" + std::to_string(i) + "]";
    const double x_m =
        node.param_of<double>(kDrivetrainSubsystem, prefix + ".x_m");
    const double y_m =
        node.param_of<double>(kDrivetrainSubsystem, prefix + ".y_m");
    if (!std::isfinite(x_m) || !std::isfinite(y_m)) {
      throw std::invalid_argument("pose_estimator: drivetrain " + prefix +
                                  " offset must be finite");
    }
    offsets[i] = {x_m, y_m};
  }
  return offsets;
}

double ReadDrivetrainPeriodS(const talos::Node& node) {
  const double period_us =
      node.param_of<double>(kDrivetrainSubsystem, "period_us");
  if (!std::isfinite(period_us) || period_us <= 0.0) {
    throw std::invalid_argument(
        "pose_estimator: drivetrain period_us must be positive and finite");
  }
  return period_us / kUsPerSecond;
}

std::string ResolveCameraTopic(std::string_view entry) {
  if (entry.empty()) {
    throw std::invalid_argument(
        "pose_estimator: cameras must list non-empty camera node names or "
        "absolute topics");
  }
  if (entry.front() == '/') {
    if (const auto err = talos::introspect::naming::CheckTopicName(entry)) {
      throw std::invalid_argument(
          "pose_estimator: invalid camera topic in cameras: " + *err);
    }
    return std::string(entry);
  }
  if (entry.find('/') != std::string_view::npos) {
    throw std::invalid_argument(
        "pose_estimator: cameras entry '" + std::string(entry) +
        "' must not contain '/'; prefix absolute topics with '/'");
  }
  return "/" + std::string(entry) + "/state";
}

}  // namespace

PoseEstimatorNode::ParsedConfig PoseEstimatorNode::ParseConfig(
    talos::Node& node) {
  ParsedConfig out{};
  const ModuleOffsets module_offsets = ReadModuleOffsets(node);
  const double max_age_us =
      node.param<double>("max_observation_age_us", kMaxObservationAgeLimitUs);
  if (!std::isfinite(max_age_us) || max_age_us <= 0.0 ||
      max_age_us > kMaxObservationAgeLimitUs) {
    throw std::invalid_argument(
        "pose_estimator: max_observation_age_us must be in (0, 1500000]");
  }
  out.max_age_s = max_age_us / kUsPerSecond;
  out.future_tolerance_s =
      PositiveParam(node, "observation_future_tolerance_us",
                    kDefaultFutureToleranceUs) /
      kUsPerSecond;
  const double drivetrain_timeout_us =
      PositiveParam(node, "drivetrain_timeout_us", kDefaultDrivetrainTimeoutUs);
  out.drivetrain_timeout_ns =
      static_cast<std::int64_t>(std::llround(drivetrain_timeout_us * kNsPerUs));
  out.max_odometry_speed_mps = PositiveParam(node, "max_odometry_speed_mps",
                                             kDefaultMaxOdometrySpeedMps);
  out.max_odometry_yaw_rate_radps = PositiveParam(
      node, "max_odometry_yaw_rate_radps", kDefaultMaxOdometryYawRateRadps);

  const std::optional<talos::config::FieldConfig> field = node.field();
  if (!field.has_value() || !std::isfinite(field->length_m) ||
      !std::isfinite(field->width_m) || field->length_m <= 0.0 ||
      field->width_m <= 0.0) {
    throw std::invalid_argument(
        "pose_estimator: [field] length_m and width_m are required in "
        "robot.toml");
  }
  out.field_length_m = field->length_m;
  out.field_width_m = field->width_m;

  out.max_innovation_m =
      PositiveParam(node, "max_innovation_m", kDefaultMaxInnovationM);
  out.max_yaw_innovation_rad = PositiveParam(node, "max_yaw_innovation_rad",
                                             kDefaultMaxYawInnovationRad);

  const double init_x_m = FiniteParam(node, "initial_x_m", 0.0);
  const double init_y_m = FiniteParam(node, "initial_y_m", 0.0);
  const double init_yaw_rad = FiniteParam(node, "initial_yaw_rad", 0.0);
  const SE2d initial_pose(WrapAngleRad(init_yaw_rad), {init_x_m, init_y_m});

  const std::string flip = node.param<std::string>("alliance_flip", "rotate");
  if (flip == "rotate") {
    out.alliance_flip = AllianceFlip::kRotate;
  } else if (flip == "mirror") {
    out.alliance_flip = AllianceFlip::kMirror;
  } else {
    throw std::invalid_argument(
        "pose_estimator: alliance_flip must be \"rotate\" or \"mirror\", got " +
        flip);
  }

  // Read and validate every backend table so switching backends or migrating
  // configs from Python never leaves undeclared keys in --describe.
  const std::string backend = node.param<std::string>("backend", "ekf");
  const double kalman_std_x =
      PositiveParam(node, "kalman.state_std_x_m", kDefaultKalmanStdXM);
  const double kalman_std_y =
      PositiveParam(node, "kalman.state_std_y_m", kDefaultKalmanStdYM);
  const double kalman_std_yaw =
      PositiveParam(node, "kalman.state_std_yaw_rad", kDefaultKalmanStdYawRad);
  const double odom_std_x =
      PositiveParam(node, "factor_graph.odometry_std_x_m", kDefaultOdomStdXM);
  const double odom_std_y =
      PositiveParam(node, "factor_graph.odometry_std_y_m", kDefaultOdomStdYM);
  const double odom_std_yaw = PositiveParam(
      node, "factor_graph.odometry_std_yaw_rad", kDefaultOdomStdYawRad);
  const double prior_std_x =
      PositiveParam(node, "factor_graph.prior_std_x_m", kDefaultPriorStdXM);
  const double prior_std_y =
      PositiveParam(node, "factor_graph.prior_std_y_m", kDefaultPriorStdYM);
  const double prior_std_yaw = PositiveParam(
      node, "factor_graph.prior_std_yaw_rad", kDefaultPriorStdYawRad);
  const double drivetrain_period_s = ReadDrivetrainPeriodS(node);

  if (backend != "ekf" && backend != "kalman") {
    if (backend == "factor_graph") {
      throw std::invalid_argument(
          "pose_estimator: C++ pose_estimator_node does not support backend "
          "\"factor_graph\" (supported C++ backends: \"ekf\", \"kalman\"; "
          "use //frc/pose_estimator:pose_estimator for \"factor_graph\")");
    }
    throw std::invalid_argument(
        "pose_estimator: backend must be \"ekf\" or \"kalman\", got " +
        backend);
  }

  out.update_period_ns = node.period().count();
  const double update_period_s =
      static_cast<double>(out.update_period_ns) / kNsPerSecond;
  const bool use_kalman_std = (backend == "kalman");
  out.ekf_cfg = Se2EkfConfig{
      .module_offsets = module_offsets,
      .update_period_s = update_period_s,
      .min_step_s = drivetrain_period_s,
      .max_lag_s = out.max_age_s,
      .initial_pose = initial_pose,
      .odometry_std_x_m = use_kalman_std ? kalman_std_x : odom_std_x,
      .odometry_std_y_m = use_kalman_std ? kalman_std_y : odom_std_y,
      .odometry_std_yaw_rad = use_kalman_std ? kalman_std_yaw : odom_std_yaw,
      .prior_std_x_m = prior_std_x,
      .prior_std_y_m = prior_std_y,
      .prior_std_yaw_rad = prior_std_yaw,
  };

  const std::vector<std::string> raw_cameras =
      node.param<std::vector<std::string>>("cameras");
  out.camera_topics.reserve(raw_cameras.size());
  for (const std::string& cam : raw_cameras) {
    std::string topic = ResolveCameraTopic(cam);
    if (std::find(out.camera_topics.begin(), out.camera_topics.end(), topic) ==
        out.camera_topics.end()) {
      out.camera_topics.push_back(std::move(topic));
    }
  }
  return out;
}

PoseEstimatorNode::PoseEstimatorNode(talos::Node& node)
    : PoseEstimatorNode(node, ParseConfig(node)) {}

PoseEstimatorNode::PoseEstimatorNode(talos::Node& node, ParsedConfig cfg)
    : node_(node),
      ekf_(cfg.ekf_cfg),
      max_age_s_(cfg.max_age_s),
      future_tolerance_s_(cfg.future_tolerance_s),
      drivetrain_timeout_(cfg.drivetrain_timeout_ns),
      drivetrain_timeout_ns_(cfg.drivetrain_timeout_ns),
      max_odometry_speed_mps_(cfg.max_odometry_speed_mps),
      max_odometry_yaw_rate_radps_(cfg.max_odometry_yaw_rate_radps),
      field_length_m_(cfg.field_length_m),
      field_width_m_(cfg.field_width_m),
      max_innovation_m_(cfg.max_innovation_m),
      max_yaw_innovation_rad_(cfg.max_yaw_innovation_rad),
      alliance_flip_(cfg.alliance_flip),
      relocalization_camera_count_(
          std::min<std::size_t>(2, cfg.camera_topics.size())),
      update_period_ns_(cfg.update_period_ns),
      seed_pose_(cfg.ekf_cfg.initial_pose) {
  // Pre-allocate all per-camera queues and the update() sort scratch buffer so
  // steady-state update() and drain callbacks make zero heap allocations.
  pending_.resize(cfg.camera_topics.size());
  batch_.reserve(cfg.camera_topics.size() * kMaxPendingObservations);

  drive_sub_ = node_.subscribe<drivetrain::DrivetrainState>(
      drivetrain::topics::kState,
      [this](const drivetrain::DrivetrainState& state) {
        OnDrivetrainState(state);
      },
      talos::Wake::kAtDrain);

  camera_subs_.reserve(cfg.camera_topics.size());
  for (std::size_t idx = 0; idx < cfg.camera_topics.size(); ++idx) {
    camera_subs_.push_back(node_.subscribe<geometry::PoseObservation>(
        cfg.camera_topics[idx],
        [this, idx](const geometry::PoseObservation& obs) {
          EnqueueObservation(idx, obs);
        },
        talos::Wake::kAtDrain, {.optional = true}));
  }

  state_pub_ =
      node_.publish<geometry::PoseEstimate>(::pose_estimator::topics::kState);
  status_pub_ = node_.publish<::pose_estimator::PoseEstimatorStatus>(
      ::pose_estimator::topics::kStatus);
  seed_sub_ = node_.subscribe<::pose_estimator::PoseSeed>(
      ::pose_estimator::topics::kSeed,
      [this](const ::pose_estimator::PoseSeed& seed) { OnPoseSeed(seed); },
      talos::Wake::kAtDrain, {.optional = true});
  ds_ = talos::DriverStation{node_};
}

void PoseEstimatorNode::EnqueueObservation(
    std::size_t camera_index, const geometry::PoseObservation& observation) {
  if (!observation.valid() || observation.tag_count() < 1) {
    return;  // No measurement: neither fused nor counted.
  }
  PushPending(camera_index, observation, /*deferred=*/false);
}

void PoseEstimatorNode::PushPending(
    std::size_t camera_index, const geometry::PoseObservation& observation,
    bool deferred) {
  CameraQueue& q = pending_[camera_index];
  if (q.count >= kMaxPendingObservations) {
    q.head = (q.head + 1) % kMaxPendingObservations;
    --q.count;
    ++rejected_count_;
  }
  q.items[(q.head + q.count) % kMaxPendingObservations] = {observation,
                                                           deferred};
  ++q.count;
}

void PoseEstimatorNode::OnDrivetrainState(
    const drivetrain::DrivetrainState& state) {
  if (Integrate(state)) {
    drive_sample_ = state;
  }
}

void PoseEstimatorNode::OnPoseSeed(const ::pose_estimator::PoseSeed& seed) {
  if (seed_sub_.fresh(drivetrain_timeout_)) {
    pending_seed_ = seed;
  }
}

void PoseEstimatorNode::update() {
  ObserveDriverStation();
  ConsumePoseSeed();

  std::optional<drivetrain::DrivetrainState> drive = drive_sample_;
  const std::int64_t now_ns = node_.now().nanos();
  if (gap_invalidated_) {
    drive_sample_.reset();
    drive.reset();
    gap_invalidated_ = false;
  } else if (drive.has_value()) {
    const bool stale_delivery = !drive_sub_.fresh(drivetrain_timeout_);
    const std::int64_t sample_age_ns =
        now_ns - static_cast<std::int64_t>(latest_ns_);
    if (stale_delivery || sample_age_ns > drivetrain_timeout_ns_) {
      drive.reset();
    }
  }

  const bool can_seed = !seed_flip_ || seed_alliance_.has_value();
  if (has_first_ && can_seed) {
    const bool alliance_changed =
        seed_flip_ && seed_alliance_ != seeded_alliance_ && !vision_localized_;
    if (seed_dirty_ || alliance_changed) {
      ApplySeed();
    }
    localized_ = true;
  }

  if (has_first_ && !vision_clock_started_) {
    vision_clock_started_ = true;
    last_vision_ns_ = now_ns;
  }

  // Drain every camera queue into the pre-reserved batch buffer and sort
  // in-place (zero allocation; explicit monotonic `order` preserves stability).
  batch_.clear();
  std::size_t order = 0;
  for (std::size_t cam = 0; cam < pending_.size(); ++cam) {
    CameraQueue& q = pending_[cam];
    for (std::size_t i = 0; i < q.count; ++i) {
      const PendingItem& item = q.items[(q.head + i) % kMaxPendingObservations];
      batch_.push_back({item.observation.sample_time_ns(), order++, cam,
                        item.observation, item.deferred});
    }
    q.head = 0;
    q.count = 0;
  }
  std::sort(batch_.begin(), batch_.end(),
            [](const BatchItem& a, const BatchItem& b) {
              if (a.sample_time_ns != b.sample_time_ns) {
                return a.sample_time_ns < b.sample_time_ns;
              }
              return a.order < b.order;
            });

  for (const BatchItem& item : batch_) {
    if (!item.deferred && AwaitsOdometry(item.observation)) {
      PushPending(item.camera_index, item.observation, /*deferred=*/true);
    } else {
      Observe(item.observation, item.camera_index);
    }
  }

  const SE2d pose = has_first_ ? ekf_.pose() : SE2d::Identity();
  const bool valid = drive.has_value();
  last_valid_ = valid;

  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double omega_radps = 0.0;
  if (drive.has_value() && std::isfinite(drive->vx_mps()) &&
      std::isfinite(drive->vy_mps()) && std::isfinite(drive->omega_radps())) {
    vx_mps = drive->vx_mps();
    vy_mps = drive->vy_mps();
    omega_radps = drive->omega_radps();
  }

  state_pub_.send(geometry::PoseEstimate(
      latest_ns_,
      geometry::Pose2d(pose.translation().x(), pose.translation().y(),
                       pose.angle()),
      geometry::Twist2d(vx_mps, vy_mps, omega_radps), valid, localized_,
      accepted_count_, rejected_count_));

  const double vision_blind_s = VisionBlindS(now_ns);
  const double max_pos_std_m =
      has_first_ ? MaxPositionStdM(ekf_.covariance()) : 0.0;
  const bool odometry_rejected_this_tick =
      odometry_rejected_count_ > last_reported_odometry_rejected_count_;
  last_reported_odometry_rejected_count_ = odometry_rejected_count_;
  const bool alert_warning_vision_blind = !pending_.empty() &&
                                          vision_clock_started_ &&
                                          vision_blind_s > kVisionBlindWarningS;
  const bool alert_warning_odometry_fault =
      odometry_rejected_this_tick || (has_first_ && !valid);

  const std::uint64_t vision_blind_us =
      vision_blind_s > 0.0
          ? static_cast<std::uint64_t>(vision_blind_s * 1'000'000.0)
          : 0u;
  // The deterministic Joseph-form SE(2) EKF never throws or restarts.
  status_pub_.send(::pose_estimator::PoseEstimatorStatus(
      /*factor_graph_odometry_failure_count=*/0,
      /*factor_graph_observation_failure_count=*/0,
      /*alert_warning_factor_graph_failure=*/false, alert_warning_vision_blind,
      alert_warning_odometry_fault, consecutive_vision_rejects_,
      odometry_rejected_count_, vision_blind_us, max_pos_std_m));
}

void PoseEstimatorNode::ObserveDriverStation() {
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

void PoseEstimatorNode::ConsumePoseSeed() {
  if (!pending_seed_.has_value()) return;
  const ::pose_estimator::PoseSeed seed = *pending_seed_;
  pending_seed_.reset();
  if (!ds_.connected() || ds_.enabled()) return;
  if (!std::isfinite(seed.x_m()) || !std::isfinite(seed.y_m()) ||
      !std::isfinite(seed.yaw_rad())) {
    return;
  }
  const bool flip = seed.alliance_flip();
  if (flip) {
    const talos::driver_station::Alliance alliance = ds_.alliance();
    if (IsKnownAlliance(alliance)) {
      seed_alliance_ = alliance;
    } else if (!seed_open_) {
      return;
    } else {
      seed_alliance_.reset();
    }
  }
  seed_pose_ = SE2d(WrapAngleRad(seed.yaw_rad()), {seed.x_m(), seed.y_m()});
  seed_flip_ = flip;
  seed_dirty_ = true;
  if (has_first_) {
    seed_anchor_ = ekf_.LatestOdometry();
  } else {
    seed_anchor_.reset();
  }
  vision_localized_ = false;
  reloc_count_ = 0;
  single_cam_reloc_count_ = 0;
  consecutive_vision_rejects_ = 0;
}

void PoseEstimatorNode::ApplySeed() {
  double x_m = seed_pose_.translation().x();
  double y_m = seed_pose_.translation().y();
  double yaw_rad = seed_pose_.angle();
  if (seed_flip_ && seed_alliance_ == talos::driver_station::Alliance::kRed) {
    if (alliance_flip_ == AllianceFlip::kMirror) {
      x_m = field_length_m_ - x_m;
      yaw_rad = std::numbers::pi - yaw_rad;
    } else {
      x_m = field_length_m_ - x_m;
      y_m = field_width_m_ - y_m;
      yaw_rad = yaw_rad + std::numbers::pi;
    }
  }
  const SE2d anchor =
      seed_anchor_.has_value() ? *seed_anchor_ : ekf_.initial_pose();
  const SE2d seeded = SE2d(WrapAngleRad(yaw_rad), {x_m, y_m}) *
                      anchor.inverse() * ekf_.LatestOdometry();
  ekf_.Reset(ekf_.last_yaw_rad(), ekf_.last_positions(), seeded);
  seeded_alliance_ = seed_alliance_;
  seed_dirty_ = false;
}

bool PoseEstimatorNode::Integrate(const drivetrain::DrivetrainState& state) {
  if (!drive_sub_.fresh(drivetrain_timeout_)) return false;
  const std::optional<ModulePositions> positions =
      ExtractModulePositions(state);
  if (!state.modules_valid() || !state.yaw_valid() ||
      state.sample_time_ns() == 0 || !positions.has_value() ||
      !std::isfinite(state.yaw_rad()) || !std::isfinite(state.vx_mps()) ||
      !std::isfinite(state.vy_mps()) || !std::isfinite(state.omega_radps())) {
    return false;
  }
  const std::uint64_t sample_ns = state.sample_time_ns();
  if (sample_ns < checked_ns_ ||
      (sample_ns == checked_ns_ && checked_ns_ > latest_ns_)) {
    return false;
  }
  if (sample_ns > latest_ns_) {
    const double time_s = static_cast<double>(sample_ns) / kNsPerSecond;
    const double yaw_rad = state.yaw_rad();
    if (!has_first_) {
      ekf_.Start(time_s, yaw_rad, *positions);
      has_first_ = true;
      first_ns_ = sample_ns;
    } else if (!IsPlausible(sample_ns, yaw_rad, *positions)) {
      ++odometry_rejected_count_;
      drive_sample_.reset();
      ekf_.Reset(yaw_rad, *positions, std::nullopt);
      ref_head_ = 0;
      ref_count_ = 0;
      RememberReference(sample_ns, yaw_rad, *positions);
      checked_ns_ = sample_ns;
      return false;
    } else {
      if (last_valid_ && static_cast<std::int64_t>(sample_ns - latest_ns_) >
                             drivetrain_timeout_ns_) {
        gap_invalidated_ = true;
      }
      if (!ekf_.AddOdometry(time_s, yaw_rad, *positions)) {
        ++odometry_rejected_count_;
        drive_sample_.reset();
        ekf_.Reset(yaw_rad, *positions, std::nullopt);
        ref_head_ = 0;
        ref_count_ = 0;
        RememberReference(sample_ns, yaw_rad, *positions);
        checked_ns_ = sample_ns;
        return false;
      }
    }
    RememberReference(sample_ns, yaw_rad, *positions);
    ++odometry_integrated_count_;
    latest_ns_ = sample_ns;
    checked_ns_ = sample_ns;
  }
  return true;
}

bool PoseEstimatorNode::IsPlausible(
    std::uint64_t time_ns, double yaw_rad,
    const ModulePositions& positions) const noexcept {
  if (ref_count_ == 0) return true;
  const auto ref_at = [&](std::size_t idx) -> const ReferenceSample& {
    return reference_[(ref_head_ + idx) % kMaxReferenceSamples];
  };
  const ReferenceSample* ref = &ref_at(0);
  for (std::size_t i = ref_count_; i-- > 0;) {
    const ReferenceSample& cand = ref_at(i);
    if (static_cast<std::int64_t>(time_ns - cand.sample_time_ns) >=
        update_period_ns_) {
      ref = &cand;
      break;
    }
  }
  const std::int64_t raw_dt_ns =
      static_cast<std::int64_t>(time_ns - ref->sample_time_ns);
  const double dt_s =
      static_cast<double>(std::max(raw_dt_ns, update_period_ns_)) /
      kNsPerSecond;
  double max_wheel_delta_m = 0.0;
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    max_wheel_delta_m = std::max(
        max_wheel_delta_m,
        std::abs(positions[i].distance_m - ref->positions[i].distance_m));
  }
  const double yaw_step_rad = std::abs(WrapAngleRad(yaw_rad - ref->yaw_rad));
  return max_wheel_delta_m <= max_odometry_speed_mps_ * dt_s &&
         yaw_step_rad <= max_odometry_yaw_rate_radps_ * dt_s;
}

void PoseEstimatorNode::RememberReference(
    std::uint64_t time_ns, double yaw_rad,
    const ModulePositions& positions) noexcept {
  if (ref_count_ == kMaxReferenceSamples) {
    ref_head_ = (ref_head_ + 1) % kMaxReferenceSamples;
    --ref_count_;
  }
  reference_[(ref_head_ + ref_count_) % kMaxReferenceSamples] = {
      time_ns, yaw_rad, positions};
  ++ref_count_;

  while (ref_count_ > 1) {
    const ReferenceSample& second =
        reference_[(ref_head_ + 1) % kMaxReferenceSamples];
    if (static_cast<std::int64_t>(time_ns - second.sample_time_ns) >=
        update_period_ns_) {
      ref_head_ = (ref_head_ + 1) % kMaxReferenceSamples;
      --ref_count_;
    } else {
      break;
    }
  }
}

bool PoseEstimatorNode::AwaitsOdometry(
    const geometry::PoseObservation& obs) const noexcept {
  if (!has_first_) return false;
  const double time_s =
      static_cast<double>(obs.sample_time_ns()) / kNsPerSecond;
  const double latest_s = static_cast<double>(latest_ns_) / kNsPerSecond;
  const double now_s = static_cast<double>(node_.now().nanos()) / kNsPerSecond;
  return (time_s - latest_s > future_tolerance_s_) && (time_s <= now_s);
}

void PoseEstimatorNode::Observe(const geometry::PoseObservation& obs,
                                std::size_t camera_index) {
  if (Acceptable(obs, camera_index) &&
      ekf_.AddObservation(
          static_cast<double>(obs.sample_time_ns()) / kNsPerSecond,
          SE2d(WrapAngleRad(obs.pose().yaw_rad()),
               {obs.pose().x_m(), obs.pose().y_m()}),
          obs.x_std_m(), obs.y_std_m(), obs.yaw_std_rad())) {
    ++accepted_count_;
    consecutive_vision_rejects_ = 0;
    vision_clock_started_ = true;
    last_vision_ns_ = node_.now().nanos();
  } else {
    ++rejected_count_;
    if (consecutive_vision_rejects_ <
        std::numeric_limits<std::uint32_t>::max()) {
      ++consecutive_vision_rejects_;
    }
  }
}

bool PoseEstimatorNode::Acceptable(const geometry::PoseObservation& obs,
                                   std::size_t camera_index) {
  const double x_m = obs.pose().x_m();
  const double y_m = obs.pose().y_m();
  const double yaw_rad = obs.pose().yaw_rad();
  const double x_std_m = obs.x_std_m();
  const double y_std_m = obs.y_std_m();
  const double yaw_std_rad = obs.yaw_std_rad();
  if (!std::isfinite(x_m) || !std::isfinite(y_m) || !std::isfinite(yaw_rad) ||
      !std::isfinite(x_std_m) || !std::isfinite(y_std_m) ||
      !std::isfinite(yaw_std_rad) ||
      std::min(x_std_m, y_std_m) < kMinObservationStdM ||
      yaw_std_rad < kMinObservationStdRad || !has_first_ || x_m < 0.0 ||
      x_m > field_length_m_ || y_m < 0.0 || y_m > field_width_m_ ||
      obs.sample_time_ns() < first_ns_) {
    return false;
  }

  const double latest_s = static_cast<double>(latest_ns_) / kNsPerSecond;
  const double time_s =
      static_cast<double>(obs.sample_time_ns()) / kNsPerSecond;
  if (time_s - latest_s > future_tolerance_s_ ||
      latest_s - time_s > max_age_s_) {
    return false;
  }

  const double reference_time_s = std::min(time_s, latest_s);
  const SE2d pose(WrapAngleRad(yaw_rad), {x_m, y_m});
  if (!localized_) {
    if (Relocalizes(obs.sample_time_ns(), reference_time_s, pose,
                    camera_index)) {
      localized_ = true;
      vision_localized_ = true;
    }
    return true;  // Never gate a field observation against an untrusted seed.
  }

  const SE2d reference = ekf_.PoseAt(reference_time_s);
  if (PosesAgree(pose, reference)) {
    reloc_count_ = 0;
    single_cam_reloc_count_ = 0;
    return true;
  }

  const bool multi_cam_reloc =
      Relocalizes(obs.sample_time_ns(), reference_time_s, pose, camera_index);
  const bool single_cam_reloc =
      !multi_cam_reloc &&
      TrySingleCameraRelocalize(obs, reference_time_s, pose, camera_index);
  if (!multi_cam_reloc && !single_cam_reloc) {
    return false;
  }
  reloc_count_ = 0;
  single_cam_reloc_count_ = 0;
  vision_localized_ = true;
  // Confirmed new pose: reset backend there (moved by odometry since
  // reference_time_s to newest sample) so old evidence cannot outvote it.
  const SE2d moved = pose * ekf_.OdometryAt(reference_time_s).inverse() *
                     ekf_.LatestOdometry();
  ekf_.Reset(ekf_.last_yaw_rad(), ekf_.last_positions(), moved);
  return true;
}

bool PoseEstimatorNode::PosesAgree(const SE2d& pose,
                                   const SE2d& reference) const noexcept {
  const double dist_m = (pose.translation() - reference.translation()).norm();
  const double yaw_delta_rad =
      std::abs(WrapAngleRad(pose.angle() - reference.angle()));
  return dist_m <= max_innovation_m_ &&
         yaw_delta_rad <= max_yaw_innovation_rad_;
}

bool PoseEstimatorNode::Relocalizes(std::uint64_t sample_ns, double time_s,
                                    const SE2d& pose,
                                    std::size_t camera_index) {
  const double now_s = static_cast<double>(node_.now().nanos()) / kNsPerSecond;
  for (std::size_t i = 0; i < reloc_count_; ++i) {
    if (reloc_[i].camera_index == camera_index &&
        sample_ns <= reloc_[i].sample_time_ns) {
      return false;
    }
  }

  if (reloc_count_ > 0) {
    std::uint64_t min_ns = sample_ns;
    std::uint64_t max_ns = sample_ns;
    for (std::size_t i = 0; i < reloc_count_; ++i) {
      min_ns = std::min(min_ns, reloc_[i].sample_time_ns);
      max_ns = std::max(max_ns, reloc_[i].sample_time_ns);
    }
    const double capture_span_s =
        static_cast<double>(max_ns - min_ns) / kNsPerSecond;
    if (capture_span_s > kRelocalizationWindowS ||
        now_s - reloc_[0].arrival_s > kRelocalizationWindowS) {
      reloc_count_ = 0;
    }
  }

  const SE2d odometry = ekf_.OdometryAt(time_s);
  for (std::size_t i = 0; i < reloc_count_; ++i) {
    const SE2d moved = reloc_[i].pose * reloc_[i].odometry.inverse() * odometry;
    if (!PosesAgree(pose, moved)) {
      reloc_count_ = 0;
      break;
    }
  }

  if (reloc_count_ == kRelocalizationCount) {
    for (std::size_t i = 1; i < kRelocalizationCount; ++i) {
      reloc_[i - 1] = reloc_[i];
    }
    --reloc_count_;
  }
  reloc_[reloc_count_++] = {sample_ns, odometry, now_s, pose, camera_index};

  if (reloc_count_ < kRelocalizationCount) return false;

  // Count distinct cameras among the candidates without heap allocation.
  std::size_t distinct = 0;
  for (std::size_t i = 0; i < reloc_count_; ++i) {
    bool seen = false;
    for (std::size_t j = 0; j < i; ++j) {
      if (reloc_[j].camera_index == reloc_[i].camera_index) {
        seen = true;
        break;
      }
    }
    if (!seen) ++distinct;
  }
  if (distinct < relocalization_camera_count_) return false;

  reloc_count_ = 0;
  return true;
}

double PoseEstimatorNode::VisionBlindS(std::int64_t now_ns) const noexcept {
  if (pending_.empty() || !vision_clock_started_ || now_ns <= last_vision_ns_) {
    return 0.0;
  }
  const double elapsed_s =
      static_cast<double>(now_ns - last_vision_ns_) / kNsPerSecond;
  return std::isfinite(elapsed_s) && elapsed_s > 0.0 ? elapsed_s : 0.0;
}

bool PoseEstimatorNode::TrySingleCameraRelocalize(
    const geometry::PoseObservation& obs, double time_s, const SE2d& pose,
    std::size_t camera_index) {
  // Never permit single-camera relocalization on single-tag observations.
  if (obs.tag_count() < kSingleCamRelocMinTagCount) {
    return false;
  }

  const std::uint64_t sample_ns = obs.sample_time_ns();
  const std::int64_t now_ns = node_.now().nanos();
  const double now_s = static_cast<double>(now_ns) / kNsPerSecond;

  if (single_cam_reloc_count_ > 0 && single_cam_reloc_camera_ != camera_index) {
    single_cam_reloc_count_ = 0;
  }
  single_cam_reloc_camera_ = camera_index;

  for (std::size_t i = 0; i < single_cam_reloc_count_; ++i) {
    if (sample_ns <= single_cam_reloc_[i].sample_time_ns) {
      return false;
    }
  }

  // Drop candidates older than the sliding consistency window without clearing
  // fresher candidates that still fall inside the window.
  std::size_t expired = 0;
  while (expired < single_cam_reloc_count_) {
    const RelocalizationCandidate& cand = single_cam_reloc_[expired];
    const double capture_span_s =
        static_cast<double>(sample_ns - cand.sample_time_ns) / kNsPerSecond;
    if (capture_span_s > kSingleCamRelocWindowS ||
        now_s - cand.arrival_s > kSingleCamRelocWindowS) {
      ++expired;
    } else {
      break;
    }
  }
  if (expired > 0) {
    for (std::size_t i = expired; i < single_cam_reloc_count_; ++i) {
      single_cam_reloc_[i - expired] = single_cam_reloc_[i];
    }
    single_cam_reloc_count_ -= expired;
  }

  const SE2d odometry = ekf_.OdometryAt(time_s);
  const double max_spread_m =
      std::min(kSingleCamRelocMaxSpreadM, max_innovation_m_);
  const double max_yaw_spread_rad =
      std::min(kSingleCamRelocMaxYawSpreadRad, max_yaw_innovation_rad_);
  for (std::size_t i = 0; i < single_cam_reloc_count_; ++i) {
    const SE2d moved = single_cam_reloc_[i].pose *
                       single_cam_reloc_[i].odometry.inverse() * odometry;
    const double dist_m = (pose.translation() - moved.translation()).norm();
    const double yaw_delta_rad =
        std::abs(WrapAngleRad(pose.angle() - moved.angle()));
    if (!std::isfinite(dist_m) || !std::isfinite(yaw_delta_rad) ||
        dist_m > max_spread_m || yaw_delta_rad > max_yaw_spread_rad) {
      single_cam_reloc_count_ = 0;
      break;
    }
  }

  if (single_cam_reloc_count_ == kSingleCamRelocCount) {
    for (std::size_t i = 1; i < kSingleCamRelocCount; ++i) {
      single_cam_reloc_[i - 1] = single_cam_reloc_[i];
    }
    --single_cam_reloc_count_;
  }
  single_cam_reloc_[single_cam_reloc_count_++] = {sample_ns, odometry, now_s,
                                                  pose, camera_index};

  if (single_cam_reloc_count_ < kSingleCamRelocCount) {
    return false;
  }
  if (consecutive_vision_rejects_ < kSingleCamRelocMinConsecutiveRejects) {
    return false;
  }
  const double pos_std_m = MaxPositionStdM(ekf_.covariance());
  const double blind_s = VisionBlindS(now_ns);
  if (pos_std_m <= kSingleCamRelocMinPosStdM &&
      blind_s <= kVisionBlindWarningS) {
    return false;
  }

  single_cam_reloc_count_ = 0;
  return true;
}

}  // namespace frc::pose_estimator
