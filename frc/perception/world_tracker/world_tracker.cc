#include "frc/perception/world_tracker/world_tracker.h"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

#include "talOS/geometry/so2.h"

namespace frc::perception::world_tracker {
namespace {

constexpr double kNsPerSecond = 1e9;
constexpr double kNsPerUs = 1'000.0;
constexpr double kHalfFactor = 0.5;
constexpr double kFieldMarginM = 1.0;
constexpr double kMaxPredictDtS = 1.0;
constexpr double kMinDtS = 1e-6;
constexpr double kChi2Gate3d = 11.345;
constexpr double kGateRejectCost = 1000.0;
constexpr double kConfidenceEmaAlpha = 0.4;
constexpr double kConfidenceHitBoost = 0.05;
constexpr double kConfidenceDecayTauS = 2.0;
constexpr double kYawUpdateMinSpeedMps = 0.1;
constexpr double kJerkVarianceDivisor = 3.0;

constexpr double kInitVelVarPieceMps2 = 2.0;
constexpr double kInitVelVarRobotMps2 = 4.0;
constexpr double kPieceVelTauS = 0.8;
constexpr double kRobotVelTauS = 1.2;
constexpr double kPiecePosNoiseM = 0.04;
constexpr double kPieceVelNoiseMps = 1.2;
constexpr double kRobotPosNoiseM = 0.05;
constexpr double kRobotVelNoiseMps = 2.0;
constexpr double kObjectivePosNoiseM = 0.01;
constexpr double kPieceGateM = 1.2;
constexpr double kRobotGateM = 1.8;
constexpr double kObjectiveGateM = 1.2;

std::uint64_t UsToNs(double us, std::string_view key, bool allow_zero = false) {
  if (!std::isfinite(us) || (allow_zero ? (us < 0.0) : (us <= 0.0))) {
    throw std::invalid_argument("world_tracker: " + std::string(key) +
                                " must be positive and finite");
  }
  return static_cast<std::uint64_t>(std::llround(us * kNsPerUs));
}

bool IsPose3dFinite(const world::Pose3d& p) noexcept {
  return std::isfinite(p.x_m()) && std::isfinite(p.y_m()) &&
         std::isfinite(p.z_m()) && std::isfinite(p.roll_rad()) &&
         std::isfinite(p.pitch_rad()) && std::isfinite(p.yaw_rad()) &&
         std::isfinite(p.vx_mps()) && std::isfinite(p.vy_mps()) &&
         std::isfinite(p.vz_mps()) && std::isfinite(p.wx_radps()) &&
         std::isfinite(p.wy_radps()) && std::isfinite(p.wz_radps());
}

double MaxGateM(world::ObjectClass cls) noexcept {
  switch (cls) {
    case world::ObjectClass::GamePiece:
      return kPieceGateM;
    case world::ObjectClass::RobotBlue:
    case world::ObjectClass::RobotRed:
      return kRobotGateM;
    case world::ObjectClass::FieldObjective:
      return kObjectiveGateM;
    default:
      return 0.0;
  }
}

double InitialVelVar(world::ObjectClass cls) noexcept {
  switch (cls) {
    case world::ObjectClass::GamePiece:
      return kInitVelVarPieceMps2;
    case world::ObjectClass::RobotBlue:
    case world::ObjectClass::RobotRed:
      return kInitVelVarRobotMps2;
    default:
      return 0.0;
  }
}

bool ComputeMahalanobisD2(const Eigen::Vector3d& r, const Eigen::Matrix3d& cov,
                          double& d2_out) noexcept {
  const Eigen::Matrix3d s = kHalfFactor * (cov + cov.transpose());
  if (!s.allFinite() || !r.allFinite()) return false;
  const Eigen::LDLT<Eigen::Matrix3d> ldlt(s);
  if (ldlt.info() != Eigen::Success) return false;
  const Eigen::Vector3d inv_r = ldlt.solve(r);
  if (!inv_r.allFinite()) return false;
  const double d2 = r.dot(inv_r);
  if (!std::isfinite(d2) || d2 < 0.0) return false;
  d2_out = d2;
  return true;
}

bool ComputeGateD2(const Eigen::Matrix<double, 6, 1>& x,
                   const Eigen::Matrix<double, 6, 6>& p,
                   world::ObjectClass track_cls, std::uint32_t track_class_id,
                   const Measurement3d& meas, double max_d2,
                   double& d2_out) noexcept {
  if (track_cls != meas.object_class) return false;
  if (track_class_id != 0 && meas.class_id != 0 &&
      track_class_id != meas.class_id) {
    return false;
  }
  const Eigen::Vector3d diff = meas.p_field - x.head<3>();
  if (diff.norm() > MaxGateM(track_cls)) return false;
  double d2 = 0.0;
  if (!ComputeMahalanobisD2(diff, p.block<3, 3>(0, 0) + meas.R_field, d2) ||
      d2 > max_d2) {
    return false;
  }
  d2_out = d2;
  return true;
}

bool UpdateTrackKalman(Eigen::Matrix<double, 6, 1>& x,
                       Eigen::Matrix<double, 6, 6>& p,
                       const Measurement3d& meas) noexcept {
  const Eigen::Vector3d r = meas.p_field - x.head<3>();
  const Eigen::Matrix3d p_pos = p.block<3, 3>(0, 0);
  const Eigen::Matrix3d s_raw = p_pos + meas.R_field;
  const Eigen::Matrix3d s = kHalfFactor * (s_raw + s_raw.transpose());
  if (!r.allFinite() || !s.allFinite()) return false;

  const Eigen::LDLT<Eigen::Matrix3d> ldlt(s);
  if (ldlt.info() != Eigen::Success) return false;
  const Eigen::Matrix3d s_inv = ldlt.solve(Eigen::Matrix3d::Identity());
  if (!s_inv.allFinite()) return false;

  const Eigen::Matrix<double, 6, 3> k_gain = p.block<6, 3>(0, 0) * s_inv;
  Eigen::Matrix<double, 6, 1> x_next = x + k_gain * r;
  if (meas.object_class == world::ObjectClass::FieldObjective) {
    x_next.tail<3>().setZero();
  }

  Eigen::Matrix<double, 6, 6> i_kh = Eigen::Matrix<double, 6, 6>::Identity();
  i_kh.block<6, 3>(0, 0) -= k_gain;
  Eigen::Matrix<double, 6, 6> p_next =
      i_kh * p * i_kh.transpose() + k_gain * meas.R_field * k_gain.transpose();
  p_next = kHalfFactor * (p_next + p_next.transpose());

  if (!x_next.allFinite() || !p_next.allFinite()) return false;
  x = x_next;
  p = p_next;
  return true;
}

void SolveHungarian(
    std::size_t n,
    const std::array<std::array<double, kMaxWorldObjects + 1>,
                     kMaxWorldObjects + 1>& cost,
    std::array<std::size_t, kMaxWorldObjects + 1>& row_to_col) noexcept {
  std::array<double, kMaxWorldObjects + 1> u{};
  std::array<double, kMaxWorldObjects + 1> v{};
  std::array<std::size_t, kMaxWorldObjects + 1> p{};
  std::array<std::size_t, kMaxWorldObjects + 1> way{};
  for (std::size_t i = 1; i <= n; ++i) {
    p[0] = i;
    std::size_t j0 = 0;
    std::array<double, kMaxWorldObjects + 1> minv{};
    minv.fill(std::numeric_limits<double>::infinity());
    std::array<bool, kMaxWorldObjects + 1> used{};
    do {
      used[j0] = true;
      const std::size_t i0 = p[j0];
      double delta = std::numeric_limits<double>::infinity();
      std::size_t j1 = 0;
      for (std::size_t j = 1; j <= n; ++j) {
        if (used[j]) continue;
        const double cur = cost[i0][j] - u[i0] - v[j];
        if (cur < minv[j]) {
          minv[j] = cur;
          way[j] = j0;
        }
        if (minv[j] < delta) {
          delta = minv[j];
          j1 = j;
        }
      }
      for (std::size_t j = 0; j <= n; ++j) {
        if (used[j]) {
          u[p[j]] += delta;
          v[j] -= delta;
        } else {
          minv[j] -= delta;
        }
      }
      j0 = j1;
    } while (p[j0] != 0);
    do {
      const std::size_t j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0 != 0);
  }
  row_to_col.fill(0);
  for (std::size_t j = 1; j <= n; ++j) {
    if (p[j] != 0) row_to_col[p[j]] = j;
  }
}

void RecordSlotTickExposure(
    std::array<std::uint32_t, kMaxWorldObjects>& tick_mask,
    std::array<std::array<std::uint64_t, kMaxTrackerCameras>, kMaxWorldObjects>&
        cam_times,
    std::size_t slot_idx, const Measurement3d& meas) noexcept {
  for (std::size_t c = 0; c < kMaxTrackerCameras; ++c) {
    if ((meas.source_mask & (std::uint32_t{1} << c)) != 0) {
      tick_mask[slot_idx] |= (std::uint32_t{1} << c);
      cam_times[slot_idx][c] = meas.sample_time_ns;
    }
  }
}

bool SlotAllowsMerge(
    const std::array<std::uint32_t, kMaxWorldObjects>& tick_mask,
    const std::array<std::array<std::uint64_t, kMaxTrackerCameras>,
                     kMaxWorldObjects>& cam_times,
    std::size_t slot_idx, const Measurement3d& meas) noexcept {
  if (meas.source_mask == 0) return false;
  for (std::size_t c = 0; c < kMaxTrackerCameras; ++c) {
    const std::uint32_t bit = (std::uint32_t{1} << c);
    if ((meas.source_mask & bit) != 0 && (tick_mask[slot_idx] & bit) != 0 &&
        cam_times[slot_idx][c] == meas.sample_time_ns) {
      return false;
    }
  }
  return true;
}

std::uint32_t CountValidDetections(
    const world::ObjectDetectionFrame& frame) noexcept {
  std::uint32_t count = 0;
  for (std::uint32_t i = 0; i < frame.detection_count(); ++i) {
    if (frame.detections()->Get(i)->valid()) ++count;
  }
  return count;
}

std::uint64_t AbsTimeDiff(std::uint64_t a, std::uint64_t b) noexcept {
  return (a >= b) ? (a - b) : (b - a);
}

}  // namespace

WorldTracker::WorldTracker(const TrackerConfig& config)
    : priors_(config.priors),
      has_field_bounds_(config.has_field_bounds),
      field_length_m_(config.field_length_m),
      field_width_m_(config.field_width_m),
      max_detection_age_ns_(
          UsToNs(config.max_detection_age_us, "max_detection_age_us")),
      future_tolerance_ns_(UsToNs(config.future_tolerance_us,
                                  "future_tolerance_us", /*allow_zero=*/true)),
      pose_timeout_ns_(UsToNs(config.pose_timeout_us, "pose_timeout_us")),
      vision_timeout_ns_(UsToNs(config.vision_timeout_us, "vision_timeout_us")),
      triangulation_window_ns_(UsToNs(config.triangulation_window_us,
                                      "triangulation_window_us",
                                      /*allow_zero=*/true)),
      confirm_hits_(config.confirm_hits),
      confirm_window_ns_(UsToNs(config.confirm_window_us, "confirm_window_us")),
      coast_after_ns_(UsToNs(config.coast_after_us, "coast_after_us")),
      tentative_ttl_ns_(UsToNs(config.tentative_ttl_us, "tentative_ttl_us")),
      max_coast_ns_(UsToNs(config.max_coast_us, "max_coast_us")),
      max_objective_coast_ns_(
          UsToNs(config.max_objective_coast_us, "max_objective_coast_us")),
      scratch_(std::make_unique<ScratchBuffers>()) {
  if (config.cameras.empty() || config.cameras.size() > kMaxTrackerCameras) {
    throw std::invalid_argument(
        "world_tracker: cameras must contain between 1 and 8 entries");
  }
  if (confirm_hits_ < 1) {
    throw std::invalid_argument("world_tracker: confirm_hits must be >= 1");
  }
  if (has_field_bounds_) {
    if (!std::isfinite(field_length_m_) || field_length_m_ <= 0.0 ||
        !std::isfinite(field_width_m_) || field_width_m_ <= 0.0) {
      throw std::invalid_argument(
          "world_tracker: field dimensions must be positive and finite");
    }
  }
  ValidateClassPriors(priors_);

  std::set<std::string> seen_names;
  std::set<std::uint32_t> seen_ids;
  cameras_.reserve(config.cameras.size());
  for (std::size_t i = 0; i < config.cameras.size(); ++i) {
    CameraSpec spec = config.cameras[i];
    spec.camera_index = static_cast<std::uint32_t>(i);
    if (!seen_names.insert(spec.name).second) {
      throw std::invalid_argument("world_tracker: duplicate camera name '" +
                                  spec.name + "'");
    }
    CameraModel model = CameraModel::FromSpec(spec);
    if (!seen_ids.insert(model.camera_id()).second) {
      throw std::invalid_argument(
          "world_tracker: camera_id hash collision on '" + spec.name + "'");
    }
    cameras_.push_back(std::move(model));
  }
}

int WorldTracker::FindCameraIndex(std::uint32_t camera_id) const noexcept {
  for (std::size_t i = 0; i < cameras_.size(); ++i) {
    if (cameras_[i].camera_id() == camera_id) return static_cast<int>(i);
  }
  return -1;
}

bool WorldTracker::FieldAccepts(const Eigen::Vector3d& p_field) const noexcept {
  if (!p_field.allFinite()) return false;
  if (!has_field_bounds_) return true;
  return p_field.x() >= -kFieldMarginM &&
         p_field.x() <= field_length_m_ + kFieldMarginM &&
         p_field.y() >= -kFieldMarginM &&
         p_field.y() <= field_width_m_ + kFieldMarginM;
}

void WorldTracker::MarkVisionSeen(std::uint64_t now_ns) noexcept {
  vision_clock_started_ = true;
  last_vision_ns_ = now_ns;
}

void WorldTracker::OnPose(const world::Pose3d& pose,
                          std::uint64_t rx_ns) noexcept {
  if (!pose.valid() || !IsPose3dFinite(pose)) {
    latest_pose_valid_ = false;
    latest_pose_rx_ns_ = rx_ns;
    return;
  }
  if (pose_count_ > 0) {
    const std::size_t newest_idx =
        (pose_head_ + pose_count_ - 1) % kPoseHistoryCapacity;
    if (pose.sample_time_ns() <= pose_history_[newest_idx].sample_time_ns()) {
      latest_pose_valid_ = true;
      latest_pose_rx_ns_ = rx_ns;
      return;
    }
  }
  if (pose_count_ == kPoseHistoryCapacity) {
    pose_head_ = (pose_head_ + 1) % kPoseHistoryCapacity;
    --pose_count_;
  }
  const std::size_t write_idx =
      (pose_head_ + pose_count_) % kPoseHistoryCapacity;
  pose_history_[write_idx] = pose;
  ++pose_count_;

  latest_pose_valid_ = true;
  latest_pose_rx_ns_ = rx_ns;
  latest_pose_sample_ns_ = pose.sample_time_ns();
}

void WorldTracker::OnDetectionFrame(const world::ObjectDetectionFrame& frame,
                                    std::uint64_t rx_ns) noexcept {
  if (!frame.valid()) return;
  const int cam_idx = FindCameraIndex(frame.camera_id());
  if (cam_idx < 0 || frame.detection_count() > kMaxDetectionsPerFrame) {
    ++rejected_detection_count_;
    return;
  }
  if (frame.detection_count() == 0) return;
  if (scratch_->pending_count >= kMaxPendingFrames) {
    ++rejected_detection_count_;
    return;
  }
  scratch_->pending[scratch_->pending_count++] = {
      frame, rx_ns, static_cast<std::uint32_t>(cam_idx), false};
}

PoseLookupStatus WorldTracker::InterpolatePose(
    std::uint64_t sample_time_ns, std::uint64_t now_ns,
    world::Pose3d& out) const noexcept {
  if (sample_time_ns + max_detection_age_ns_ < now_ns) {
    return PoseLookupStatus::kTooOld;
  }
  if (pose_count_ == 0) return PoseLookupStatus::kNoPose;

  const auto at = [&](std::size_t idx) -> const world::Pose3d& {
    return pose_history_[(pose_head_ + idx) % kPoseHistoryCapacity];
  };
  const world::Pose3d& oldest = at(0);
  const world::Pose3d& newest = at(pose_count_ - 1);

  if (sample_time_ns < oldest.sample_time_ns()) {
    return PoseLookupStatus::kTooOld;
  }
  if (sample_time_ns > newest.sample_time_ns()) {
    if (sample_time_ns - newest.sample_time_ns() <= future_tolerance_ns_) {
      out = newest;
      return PoseLookupStatus::kOk;
    }
    return (sample_time_ns <= now_ns) ? PoseLookupStatus::kAwaitsPose
                                      : PoseLookupStatus::kTooFuture;
  }

  std::size_t lo = 0;
  std::size_t hi = pose_count_ - 1;
  while (lo + 1 < hi) {
    const std::size_t mid = lo + (hi - lo) / 2;
    if (at(mid).sample_time_ns() <= sample_time_ns)
      lo = mid;
    else
      hi = mid;
  }
  const world::Pose3d& p0 = at(lo);
  const world::Pose3d& p1 = at(hi);
  const std::uint64_t dt_ns = p1.sample_time_ns() - p0.sample_time_ns();
  const double alpha =
      (dt_ns == 0)
          ? 0.0
          : std::clamp(
                static_cast<double>(sample_time_ns - p0.sample_time_ns()) /
                    static_cast<double>(dt_ns),
                0.0, 1.0);

  const double z0 = p0.altitude_valid() ? p0.z_m() : 0.0;
  const double z1 = p1.altitude_valid() ? p1.z_m() : 0.0;
  const double r0 = p0.attitude_valid() ? p0.roll_rad() : 0.0;
  const double r1 = p1.attitude_valid() ? p1.roll_rad() : 0.0;
  const double pt0 = p0.attitude_valid() ? p0.pitch_rad() : 0.0;
  const double pt1 = p1.attitude_valid() ? p1.pitch_rad() : 0.0;

  const Eigen::Quaterniond q0(RotationFromRpy(r0, pt0, p0.yaw_rad()));
  const Eigen::Quaterniond q1(RotationFromRpy(r1, pt1, p1.yaw_rad()));
  const Eigen::Quaterniond q = q0.normalized().slerp(alpha, q1.normalized());
  const Eigen::Matrix3d r_interp = q.normalized().toRotationMatrix();

  const double pitch_interp = std::asin(std::clamp(-r_interp(2, 0), -1.0, 1.0));
  const double roll_interp = std::atan2(r_interp(2, 1), r_interp(2, 2));
  const double yaw_interp = std::atan2(r_interp(1, 0), r_interp(0, 0));

  const auto lerp = [alpha](double a, double b) { return a + alpha * (b - a); };
  out = world::Pose3d(
      sample_time_ns, lerp(p0.x_m(), p1.x_m()), lerp(p0.y_m(), p1.y_m()),
      lerp(z0, z1), roll_interp, pitch_interp, yaw_interp,
      lerp(p0.vx_mps(), p1.vx_mps()), lerp(p0.vy_mps(), p1.vy_mps()),
      lerp(p0.vz_mps(), p1.vz_mps()), lerp(p0.wx_radps(), p1.wx_radps()),
      lerp(p0.wy_radps(), p1.wy_radps()), lerp(p0.wz_radps(), p1.wz_radps()),
      true, p0.attitude_valid() && p1.attitude_valid(),
      p0.altitude_valid() && p1.altitude_valid());
  return PoseLookupStatus::kOk;
}

void WorldTracker::AddCurrentRay(const FieldRay& ray) noexcept {
  if (current_ray_count_ < kMaxCachedRays) {
    scratch_->current_rays[current_ray_count_++] = ray;
  } else {
    ++rejected_detection_count_;
  }
}

void WorldTracker::CacheRay(const FieldRay& ray) noexcept {
  if (cached_ray_count_ == kMaxCachedRays) {
    for (std::size_t i = 1; i < kMaxCachedRays; ++i) {
      scratch_->cached_rays[i - 1] = scratch_->cached_rays[i];
    }
    --cached_ray_count_;
  }
  scratch_->cached_rays[cached_ray_count_++] = ray;
}

bool WorldTracker::AddMeasurement(
    const Measurement3d& meas, std::uint32_t contributing_detections) noexcept {
  if (measurement_count_ < kMaxWorldObjects) {
    scratch_->meas_contrib[measurement_count_] = contributing_detections;
    scratch_->measurements[measurement_count_++] = meas;
    accepted_detection_count_ += contributing_detections;
    return true;
  }
  std::size_t lowest = 0;
  for (std::size_t i = 1; i < kMaxWorldObjects; ++i) {
    if (scratch_->measurements[i].confidence_frac <
        scratch_->measurements[lowest].confidence_frac) {
      lowest = i;
    }
  }
  if (meas.confidence_frac > scratch_->measurements[lowest].confidence_frac) {
    const std::uint32_t evicted = scratch_->meas_contrib[lowest];
    accepted_detection_count_ = accepted_detection_count_ >= evicted
                                    ? (accepted_detection_count_ - evicted)
                                    : 0u;
    rejected_detection_count_ += evicted;
    scratch_->measurements[lowest] = meas;
    scratch_->meas_contrib[lowest] = contributing_detections;
    accepted_detection_count_ += contributing_detections;
    return true;
  }
  rejected_detection_count_ += contributing_detections;
  return false;
}

void WorldTracker::ProcessFrame(const PendingFrame& item,
                                std::uint64_t now_ns) noexcept {
  world::Pose3d interp_pose{};
  const PoseLookupStatus lookup =
      InterpolatePose(item.frame.sample_time_ns(), now_ns, interp_pose);
  if (lookup == PoseLookupStatus::kAwaitsPose) {
    const std::size_t cam_idx = item.camera_index;
    if (!item.deferred &&
        scratch_->awaits_pose_count[cam_idx] < kMaxAwaitsPosePerCam) {
      PendingFrame deferred = item;
      deferred.deferred = true;
      scratch_->awaits_pose[cam_idx][scratch_->awaits_pose_count[cam_idx]++] =
          deferred;
      return;
    }
    rejected_detection_count_ += CountValidDetections(item.frame);
    return;
  }
  if (lookup != PoseLookupStatus::kOk) {
    rejected_detection_count_ += CountValidDetections(item.frame);
    return;
  }

  const CameraModel& cam = cameras_[item.camera_index];
  for (std::uint32_t i = 0; i < item.frame.detection_count(); ++i) {
    const world::ObjectDetection& det = *item.frame.detections()->Get(i);
    if (!det.valid()) continue;

    FieldRay ray{};
    if (!cam.DetectionToFieldRay(interp_pose, det, priors_.min_confidence_frac,
                                 ray)) {
      ++rejected_detection_count_;
      continue;
    }
    ray.sample_time_ns = item.frame.sample_time_ns();

    if (det.has_depth()) {
      Measurement3d meas{};
      bool bad_depth = false;
      if (cam.TryMonocularDepth(ray, det, priors_, meas, bad_depth) &&
          FieldAccepts(meas.p_field)) {
        if (AddMeasurement(meas, 1u)) MarkVisionSeen(now_ns);
      } else {
        ++rejected_detection_count_;
      }
      continue;
    }
    AddCurrentRay(ray);
  }
}

void WorldTracker::RunTriangulation(std::uint64_t now_ns) noexcept {
  std::size_t cand_count = 0;
  const auto try_add_pair = [&](std::size_t idx_a, std::size_t idx_b,
                                bool b_is_cached, const FieldRay& ray_a,
                                const FieldRay& ray_b) {
    if (cand_count >= kMaxTriangulationCandidates) return;
    if (AbsTimeDiff(ray_a.sample_time_ns, ray_b.sample_time_ns) >
        triangulation_window_ns_) {
      return;
    }
    Measurement3d meas{};
    double gap_m = 0.0;
    if (!TriangulateRays(ray_a, cameras_[ray_a.camera_index], ray_b,
                         cameras_[ray_b.camera_index], priors_, meas, gap_m)) {
      return;
    }
    if (!FieldAccepts(meas.p_field)) return;
    scratch_->tri_candidates[cand_count++] = {idx_a, idx_b, b_is_cached, gap_m,
                                              meas};
  };

  for (std::size_t i = 0; i < current_ray_count_; ++i) {
    for (std::size_t j = i + 1; j < current_ray_count_; ++j) {
      try_add_pair(i, j, /*b_is_cached=*/false, scratch_->current_rays[i],
                   scratch_->current_rays[j]);
    }
    for (std::size_t k = 0; k < cached_ray_count_; ++k) {
      if (scratch_->cached_rays[k].consumed) continue;
      try_add_pair(i, k, /*b_is_cached=*/true, scratch_->current_rays[i],
                   scratch_->cached_rays[k]);
    }
  }

  std::sort(scratch_->tri_candidates.begin(),
            scratch_->tri_candidates.begin() + cand_count,
            [](const TriangulationCandidate& a,
               const TriangulationCandidate& b) { return a.gap_m < b.gap_m; });

  for (std::size_t c = 0; c < cand_count; ++c) {
    const TriangulationCandidate& cand = scratch_->tri_candidates[c];
    FieldRay& ray_a = scratch_->current_rays[cand.idx_a];
    FieldRay& ray_b = cand.b_is_cached ? scratch_->cached_rays[cand.idx_b]
                                       : scratch_->current_rays[cand.idx_b];
    if (ray_a.consumed || ray_b.consumed) continue;
    ray_a.consumed = true;
    ray_b.consumed = true;
    if (AddMeasurement(cand.meas, cand.b_is_cached ? 1u : 2u)) {
      MarkVisionSeen(now_ns);
    }
  }

  std::size_t keep = 0;
  for (std::size_t k = 0; k < cached_ray_count_; ++k) {
    if (!scratch_->cached_rays[k].consumed) {
      scratch_->cached_rays[keep++] = scratch_->cached_rays[k];
    }
  }
  cached_ray_count_ = keep;
}

void WorldTracker::RunGeometryPriors(std::uint64_t now_ns) noexcept {
  for (std::size_t i = 0; i < current_ray_count_; ++i) {
    const FieldRay& ray = scratch_->current_rays[i];
    if (ray.consumed) continue;
    Measurement3d meas{};
    if (cameras_[ray.camera_index].TryGeometryPrior(ray, priors_, meas) &&
        FieldAccepts(meas.p_field)) {
      if (AddMeasurement(meas, 1u)) MarkVisionSeen(now_ns);
    } else if (ray.object_class != world::ObjectClass::FieldObjective ||
               priors_.allow_size_range_prior) {
      ++rejected_detection_count_;
    }
    CacheRay(ray);
  }
}

void WorldTracker::PredictTracks(std::uint64_t now_ns) noexcept {
  if (!has_last_predict_) {
    has_last_predict_ = true;
    last_predict_ns_ = now_ns;
    return;
  }
  const double raw_dt_s =
      (now_ns > last_predict_ns_)
          ? static_cast<double>(now_ns - last_predict_ns_) / kNsPerSecond
          : 0.0;
  last_predict_ns_ = now_ns;
  if (raw_dt_s < kMinDtS) return;
  const double dt_s = std::min(raw_dt_s, kMaxPredictDtS);

  const Eigen::Matrix3d eye3 = Eigen::Matrix3d::Identity();
  for (TrackSlot& track : tracks_) {
    if (!track.active()) continue;
    if (track.object_class == world::ObjectClass::FieldObjective) {
      track.x.tail<3>().setZero();
      track.P.block<3, 3>(0, 0) +=
          eye3 * (kObjectivePosNoiseM * kObjectivePosNoiseM * dt_s);
      track.P = kHalfFactor * (track.P + track.P.transpose());
      continue;
    }

    const bool is_piece = (track.object_class == world::ObjectClass::GamePiece);
    const double tau = is_piece ? kPieceVelTauS : kRobotVelTauS;
    const double q_p = is_piece ? kPiecePosNoiseM : kRobotPosNoiseM;
    const double q_v = is_piece ? kPieceVelNoiseMps : kRobotVelNoiseMps;
    const double damp = std::exp(-dt_s / tau);
    const double pos_gain = tau * (1.0 - damp);

    Eigen::Matrix<double, 6, 6> f = Eigen::Matrix<double, 6, 6>::Identity();
    f.block<3, 3>(0, 3) = eye3 * pos_gain;
    f.block<3, 3>(3, 3) = eye3 * damp;

    const double qv2 = q_v * q_v;
    const double dt2 = dt_s * dt_s;
    const double var_p =
        (q_p * q_p) * dt_s + (qv2 * dt2 * dt_s) / kJerkVarianceDivisor;
    const double cov_pv = kHalfFactor * qv2 * dt2;
    const double var_v = qv2 * dt_s;

    Eigen::Matrix<double, 6, 6> q = Eigen::Matrix<double, 6, 6>::Zero();
    q.block<3, 3>(0, 0) = eye3 * var_p;
    q.block<3, 3>(0, 3) = eye3 * cov_pv;
    q.block<3, 3>(3, 0) = eye3 * cov_pv;
    q.block<3, 3>(3, 3) = eye3 * var_v;

    const Eigen::Matrix<double, 6, 1> x_next = f * track.x;
    Eigen::Matrix<double, 6, 6> p_next = f * track.P * f.transpose() + q;
    p_next = kHalfFactor * (p_next + p_next.transpose());
    if (!x_next.allFinite() || !p_next.allFinite()) {
      track = TrackSlot{};
      continue;
    }
    track.x = x_next;
    track.P = p_next;
  }
}

void WorldTracker::ApplyTrackHit(std::size_t slot_idx,
                                 const Measurement3d& meas,
                                 std::uint64_t now_ns,
                                 bool allow_confirm_inc) noexcept {
  TrackSlot& track = tracks_[slot_idx];
  if (track.class_id == 0 && meas.class_id != 0) {
    track.class_id = meas.class_id;
  }
  track.source_mask |= meas.source_mask;
  track.depth_source = meas.depth_source;
  const double blended =
      (1.0 - kConfidenceEmaAlpha) * static_cast<double>(track.confidence_frac) +
      kConfidenceEmaAlpha * static_cast<double>(meas.confidence_frac) +
      kConfidenceHitBoost;
  track.confidence_frac = static_cast<float>(std::clamp(blended, 0.0, 1.0));
  track.last_hit_confidence_frac = track.confidence_frac;
  if (track.object_class != world::ObjectClass::FieldObjective) {
    const double speed = std::hypot(track.x(3), track.x(4));
    if (speed > kYawUpdateMinSpeedMps) {
      track.yaw_rad = std::atan2(track.x(4), track.x(3));
    }
  }

  const std::uint64_t hit_ns = std::min(meas.sample_time_ns, now_ns);
  track.last_seen_ns = std::max(track.last_seen_ns, hit_ns);
  const bool new_meas_time = meas.sample_time_ns > track.last_hit_meas_ns;
  track.last_hit_meas_ns =
      std::max(track.last_hit_meas_ns, meas.sample_time_ns);
  if (allow_confirm_inc || new_meas_time) {
    if (hit_ns >= track.confirm_window_start_ns &&
        hit_ns - track.confirm_window_start_ns <= confirm_window_ns_) {
      ++track.hits_in_window;
    } else {
      track.confirm_window_start_ns = hit_ns;
      track.hits_in_window = 1;
    }
  }
  if (track.tracking_state == world::TrackingState::Coasted ||
      (track.tracking_state == world::TrackingState::Tentative &&
       track.hits_in_window >= confirm_hits_)) {
    track.tracking_state = world::TrackingState::Confirmed;
  }
  RecordSlotTickExposure(scratch_->slot_tick_mask,
                         scratch_->slot_cam_last_time_ns, slot_idx, meas);
}

void WorldTracker::SpawnTrack(const Measurement3d& meas,
                              std::uint64_t now_ns) noexcept {
  std::size_t slot_idx = kMaxWorldObjects;
  for (std::size_t i = 0; i < kMaxWorldObjects; ++i) {
    if (!tracks_[i].active()) {
      slot_idx = i;
      break;
    }
  }
  if (slot_idx == kMaxWorldObjects) {
    float lowest_conf = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < kMaxWorldObjects; ++i) {
      if (tracks_[i].tracking_state == world::TrackingState::Coasted &&
          tracks_[i].confidence_frac < lowest_conf) {
        lowest_conf = tracks_[i].confidence_frac;
        slot_idx = i;
      }
    }
    if (slot_idx == kMaxWorldObjects) return;
  }

  TrackSlot& slot = tracks_[slot_idx];
  slot = TrackSlot{};
  slot.track_id = next_track_id_++;
  slot.class_id = meas.class_id;
  slot.source_mask = meas.source_mask;
  slot.object_class = meas.object_class;
  slot.tracking_state = (confirm_hits_ <= 1) ? world::TrackingState::Confirmed
                                             : world::TrackingState::Tentative;
  slot.depth_source = meas.depth_source;
  slot.x.head<3>() = meas.p_field;
  slot.x.tail<3>().setZero();
  slot.P.setZero();
  slot.P.block<3, 3>(0, 0) = meas.R_field;
  slot.P.block<3, 3>(3, 3) =
      Eigen::Matrix3d::Identity() * InitialVelVar(meas.object_class);
  slot.radius_m = meas.radius_m;
  slot.confidence_frac = meas.confidence_frac;
  slot.last_hit_confidence_frac = meas.confidence_frac;
  slot.last_seen_ns = std::min(meas.sample_time_ns, now_ns);
  slot.last_hit_meas_ns = meas.sample_time_ns;
  slot.confirm_window_start_ns = slot.last_seen_ns;
  slot.hits_in_window = 1;
  RecordSlotTickExposure(scratch_->slot_tick_mask,
                         scratch_->slot_cam_last_time_ns, slot_idx, meas);
}

void WorldTracker::AssociateAndUpdate(std::uint64_t now_ns) noexcept {
  std::size_t active_count = 0;
  for (std::size_t i = 0; i < kMaxWorldObjects; ++i) {
    if (tracks_[i].active()) {
      scratch_->active_indices[active_count++] = i;
    }
  }
  scratch_->meas_matched.fill(false);
  scratch_->slot_tick_mask.fill(0u);

  const std::size_t n = std::max(active_count, measurement_count_);
  if (active_count > 0 && measurement_count_ > 0) {
    for (std::size_t r = 1; r <= n; ++r) {
      for (std::size_t c = 1; c <= n; ++c) {
        scratch_->cost[r][c] = kGateRejectCost;
      }
    }
    for (std::size_t ai = 0; ai < active_count; ++ai) {
      const TrackSlot& track = tracks_[scratch_->active_indices[ai]];
      for (std::size_t mj = 0; mj < measurement_count_; ++mj) {
        scratch_->gated[ai][mj] = false;
        double d2 = 0.0;
        if (!ComputeGateD2(track.x, track.P, track.object_class, track.class_id,
                           scratch_->measurements[mj], kChi2Gate3d, d2)) {
          continue;
        }
        scratch_->gated[ai][mj] = true;
        scratch_->cost[ai + 1][mj + 1] = d2;
      }
    }

    SolveHungarian(n, scratch_->cost, scratch_->row_to_col);
    for (std::size_t ai = 0; ai < active_count; ++ai) {
      const std::size_t mj = scratch_->row_to_col[ai + 1] - 1;
      if (mj >= measurement_count_ || !scratch_->gated[ai][mj]) continue;

      const std::size_t slot_idx = scratch_->active_indices[ai];
      TrackSlot& track = tracks_[slot_idx];
      const Measurement3d& meas = scratch_->measurements[mj];
      if (!UpdateTrackKalman(track.x, track.P, meas)) {
        track = TrackSlot{};
        continue;
      }
      scratch_->meas_matched[mj] = true;
      ApplyTrackHit(slot_idx, meas, now_ns, /*allow_confirm_inc=*/true);
    }
  }

  for (std::size_t mj = 0; mj < measurement_count_; ++mj) {
    if (scratch_->meas_matched[mj]) continue;
    const Measurement3d& meas = scratch_->measurements[mj];
    std::size_t best_slot = kMaxWorldObjects;
    double best_d2 = kChi2Gate3d;
    for (std::size_t si = 0; si < kMaxWorldObjects; ++si) {
      if (!tracks_[si].active()) continue;
      if (!SlotAllowsMerge(scratch_->slot_tick_mask,
                           scratch_->slot_cam_last_time_ns, si, meas)) {
        continue;
      }
      const TrackSlot& cand = tracks_[si];
      double d2 = 0.0;
      if (ComputeGateD2(cand.x, cand.P, cand.object_class, cand.class_id, meas,
                        best_d2, d2)) {
        best_d2 = d2;
        best_slot = si;
      }
    }
    if (best_slot < kMaxWorldObjects &&
        UpdateTrackKalman(tracks_[best_slot].x, tracks_[best_slot].P, meas)) {
      ApplyTrackHit(best_slot, meas, now_ns, /*allow_confirm_inc=*/false);
    } else {
      SpawnTrack(meas, now_ns);
    }
  }
}

void WorldTracker::UpdateTrackLifecycle(std::uint64_t now_ns) noexcept {
  for (TrackSlot& track : tracks_) {
    if (!track.active()) continue;
    const std::uint64_t age_ns =
        (now_ns > track.last_seen_ns) ? (now_ns - track.last_seen_ns) : 0;
    if (track.tracking_state == world::TrackingState::Coasted && age_ns > 0) {
      const double age_s = static_cast<double>(age_ns) / kNsPerSecond;
      const float decayed = static_cast<float>(
          static_cast<double>(track.last_hit_confidence_frac) *
          std::exp(-age_s / kConfidenceDecayTauS));
      track.confidence_frac = std::clamp(decayed, 0.0f, 1.0f);
    }
    if (track.tracking_state == world::TrackingState::Tentative &&
        age_ns > tentative_ttl_ns_) {
      track = TrackSlot{};
    } else if (track.tracking_state == world::TrackingState::Confirmed &&
               age_ns > coast_after_ns_) {
      track.tracking_state = world::TrackingState::Coasted;
    } else if (track.tracking_state == world::TrackingState::Coasted) {
      const std::uint64_t limit_ns =
          (track.object_class == world::ObjectClass::FieldObjective)
              ? max_objective_coast_ns_
              : max_coast_ns_;
      if (age_ns > limit_ns) track = TrackSlot{};
    }
  }
}

void WorldTracker::BuildOutput(
    std::uint64_t now_ns, bool pose_valid, world::WorldState& out_state,
    world::WorldTrackerStatus& out_status) const noexcept {
  out_state = world::WorldState{};
  out_status = world::WorldTrackerStatus{};

  std::array<std::size_t, kMaxWorldObjects> valid_slots{};
  std::size_t count = 0;
  for (std::size_t i = 0; i < kMaxWorldObjects; ++i) {
    const TrackSlot& t = tracks_[i];
    if (!t.active()) continue;
    if (!t.x.allFinite() || !std::isfinite(t.yaw_rad) ||
        !std::isfinite(t.radius_m) || !std::isfinite(t.confidence_frac)) {
      continue;
    }
    valid_slots[count++] = i;
  }

  std::sort(valid_slots.begin(), valid_slots.begin() + count,
            [this](std::size_t a, std::size_t b) {
              return tracks_[a].track_id < tracks_[b].track_id;
            });

  out_state.mutate_sample_time_ns(now_ns);
  out_state.mutate_object_count(static_cast<std::uint32_t>(count));
  out_state.mutate_sequence_count(sequence_count_);
  out_state.mutate_valid(pose_valid);
  out_state.mutate_pose_valid(pose_valid);

  auto* objs = out_state.mutable_objects();
  for (std::size_t i = 0; i < count; ++i) {
    const TrackSlot& t = tracks_[valid_slots[i]];
    const auto f = [](double v) { return static_cast<float>(v); };
    objs->Mutate(
        static_cast<flatbuffers::uoffset_t>(i),
        world::WorldObject(t.last_seen_ns, t.track_id, t.class_id, f(t.x(0)),
                           f(t.x(1)), f(t.x(2)), f(t.x(3)), f(t.x(4)),
                           f(t.x(5)), f(talos::geometry::WrapAngle(t.yaw_rad)),
                           t.radius_m, t.confidence_frac, t.source_mask,
                           t.object_class, t.tracking_state, t.depth_source));
  }

  const bool vision_stale =
      vision_clock_started_
          ? (now_ns > last_vision_ns_ &&
             now_ns - last_vision_ns_ > vision_timeout_ns_)
          : (now_ns > start_ns_ && now_ns - start_ns_ > vision_timeout_ns_);

  out_status = world::WorldTrackerStatus(
      static_cast<std::uint32_t>(count), accepted_detection_count_,
      rejected_detection_count_, !pose_valid, vision_stale);
}

void WorldTracker::Step(std::uint64_t now_ns, world::WorldState& out_state,
                        world::WorldTrackerStatus& out_status) noexcept {
  if (!has_started_) {
    has_started_ = true;
    start_ns_ = now_ns;
  }

  // Prune expired cached triangulation rays.
  std::size_t keep_cached = 0;
  for (std::size_t i = 0; i < cached_ray_count_; ++i) {
    if (AbsTimeDiff(now_ns, scratch_->cached_rays[i].sample_time_ns) <=
        triangulation_window_ns_) {
      scratch_->cached_rays[keep_cached++] = scratch_->cached_rays[i];
    }
  }
  cached_ray_count_ = keep_cached;
  current_ray_count_ = 0;
  measurement_count_ = 0;

  // Assemble batch from deferred awaits_pose_ + new pending_ frames, sorted by
  // capture time.
  std::size_t batch_count = 0;
  for (std::size_t cam = 0; cam < cameras_.size(); ++cam) {
    for (std::size_t i = 0; i < scratch_->awaits_pose_count[cam]; ++i) {
      scratch_->batch[batch_count++] = scratch_->awaits_pose[cam][i];
    }
    scratch_->awaits_pose_count[cam] = 0;
  }
  for (std::size_t i = 0; i < scratch_->pending_count; ++i) {
    scratch_->batch[batch_count++] = scratch_->pending[i];
  }
  scratch_->pending_count = 0;

  std::sort(scratch_->batch.begin(), scratch_->batch.begin() + batch_count,
            [](const PendingFrame& a, const PendingFrame& b) {
              return a.frame.sample_time_ns() < b.frame.sample_time_ns();
            });

  for (std::size_t i = 0; i < batch_count; ++i) {
    ProcessFrame(scratch_->batch[i], now_ns);
  }

  RunTriangulation(now_ns);
  RunGeometryPriors(now_ns);
  PredictTracks(now_ns);
  AssociateAndUpdate(now_ns);
  UpdateTrackLifecycle(now_ns);

  const bool pose_valid =
      latest_pose_valid_ && (now_ns >= latest_pose_rx_ns_) &&
      ((now_ns - latest_pose_rx_ns_) <= pose_timeout_ns_) &&
      (latest_pose_sample_ns_ <= now_ns + future_tolerance_ns_) &&
      (now_ns <= latest_pose_sample_ns_ + pose_timeout_ns_);

  ++sequence_count_;
  BuildOutput(now_ns, pose_valid, out_state, out_status);
}

}  // namespace frc::perception::world_tracker
