#pragma once

// 3D multi-object tracker with Pose3d SLERP history, priority-ordered depth
// resolution (monocular depth -> 1-to-1 cross-camera triangulation ->
// floor-plane / size-prior geometry), fixed-capacity 32x32 Hungarian
// assignment, and 6-state damped constant-velocity Joseph-form Kalman filtering
// (//frc/perception/world_tracker:world_tracker).

#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "frc/perception/world_tracker/camera_model.h"
#include "world/world_generated.h"

namespace frc::perception::world_tracker {

inline constexpr std::size_t kPoseHistoryCapacity = 128;
inline constexpr std::size_t kMaxDetectionsPerFrame = 32;
inline constexpr std::size_t kMaxWorldObjects = 32;
inline constexpr std::size_t kMaxAwaitsPosePerCam = 32;
inline constexpr std::size_t kMaxPendingFrames = 128;
inline constexpr std::size_t kMaxCachedRays = 64;
inline constexpr std::size_t kMaxTriangulationCandidates = 256;

inline constexpr double kDefaultMaxDetectionAgeUs = 250'000.0;
inline constexpr double kDefaultFutureToleranceUs = 20'000.0;
inline constexpr double kDefaultPoseTimeoutUs = 150'000.0;
inline constexpr double kDefaultVisionTimeoutUs = 2'000'000.0;
inline constexpr double kDefaultTriangulationWindowUs = 50'000.0;
inline constexpr std::uint32_t kDefaultConfirmHits = 2;
inline constexpr double kDefaultConfirmWindowUs = 500'000.0;
inline constexpr double kDefaultCoastAfterUs = 250'000.0;
inline constexpr double kDefaultTentativeTtlUs = 400'000.0;
inline constexpr double kDefaultMaxCoastUs = 1'500'000.0;
inline constexpr double kDefaultMaxObjectiveCoastUs = 5'000'000.0;

struct TrackerConfig {
  std::vector<CameraSpec> cameras;
  ClassPriorConfig priors{};
  bool has_field_bounds{false};
  double field_length_m{0.0};
  double field_width_m{0.0};
  double max_detection_age_us{kDefaultMaxDetectionAgeUs};
  double future_tolerance_us{kDefaultFutureToleranceUs};
  double pose_timeout_us{kDefaultPoseTimeoutUs};
  double vision_timeout_us{kDefaultVisionTimeoutUs};
  double triangulation_window_us{kDefaultTriangulationWindowUs};
  std::uint32_t confirm_hits{kDefaultConfirmHits};
  double confirm_window_us{kDefaultConfirmWindowUs};
  double coast_after_us{kDefaultCoastAfterUs};
  double tentative_ttl_us{kDefaultTentativeTtlUs};
  double max_coast_us{kDefaultMaxCoastUs};
  double max_objective_coast_us{kDefaultMaxObjectiveCoastUs};
};

enum class PoseLookupStatus : std::uint8_t {
  kOk,
  kNoPose,
  kTooOld,
  kAwaitsPose,
  kTooFuture,
};

class WorldTracker {
 public:
  explicit WorldTracker(const TrackerConfig& config);

  std::size_t camera_count() const noexcept { return cameras_.size(); }
  const CameraModel& camera(std::size_t index) const { return cameras_[index]; }

  // Records a Pose3d sample (rejects invalid or non-finite samples).
  void OnPose(const world::Pose3d& pose, std::uint64_t rx_ns) noexcept;

  // Queues an incoming detection frame for the next Step().
  void OnDetectionFrame(const world::ObjectDetectionFrame& frame,
                        std::uint64_t rx_ns) noexcept;

  // Interpolates a Pose3d at `sample_time_ns` using linear translation and
  // quaternion SLERP. Exposed for deterministic unit testing.
  PoseLookupStatus InterpolatePose(std::uint64_t sample_time_ns,
                                   std::uint64_t now_ns,
                                   world::Pose3d& out) const noexcept;

  // Runs one tracker update at `now_ns` with zero heap allocations.
  void Step(std::uint64_t now_ns, world::WorldState& out_state,
            world::WorldTrackerStatus& out_status) noexcept;

  std::uint32_t accepted_detection_count() const noexcept {
    return accepted_detection_count_;
  }
  std::uint32_t rejected_detection_count() const noexcept {
    return rejected_detection_count_;
  }

 private:
  struct PendingFrame {
    world::ObjectDetectionFrame frame{};
    std::uint64_t rx_ns{0};
    std::uint32_t camera_index{0};
    bool deferred{false};
  };

  struct TrackSlot {
    bool active() const noexcept {
      return tracking_state != world::TrackingState::Empty;
    }

    std::uint32_t track_id{0};
    std::uint32_t class_id{0};
    std::uint32_t source_mask{0};
    world::ObjectClass object_class{world::ObjectClass::Unknown};
    world::TrackingState tracking_state{world::TrackingState::Empty};
    world::DepthSource depth_source{world::DepthSource::None};
    Eigen::Matrix<double, 6, 1> x{Eigen::Matrix<double, 6, 1>::Zero()};
    Eigen::Matrix<double, 6, 6> P{Eigen::Matrix<double, 6, 6>::Identity()};
    double yaw_rad{0.0};
    float radius_m{0.0f};
    float confidence_frac{0.0f};
    std::uint64_t last_seen_ns{0};
    std::uint64_t last_hit_meas_ns{0};
    float last_hit_confidence_frac{0.0f};
    std::uint64_t confirm_window_start_ns{0};
    std::uint32_t hits_in_window{0};
  };

  struct TriangulationCandidate {
    std::size_t idx_a{0};
    std::size_t idx_b{0};
    bool b_is_cached{false};
    double gap_m{0.0};
    Measurement3d meas{};
  };

  struct ScratchBuffers {
    std::array<std::array<PendingFrame, kMaxAwaitsPosePerCam>,
               kMaxTrackerCameras>
        awaits_pose{};
    std::array<std::size_t, kMaxTrackerCameras> awaits_pose_count{};
    std::array<PendingFrame, kMaxPendingFrames> pending{};
    std::size_t pending_count{0};
    std::array<PendingFrame,
               kMaxPendingFrames + kMaxAwaitsPosePerCam * kMaxTrackerCameras>
        batch{};
    std::array<FieldRay, kMaxCachedRays> current_rays{};
    std::array<FieldRay, kMaxCachedRays> cached_rays{};
    std::array<TriangulationCandidate, kMaxTriangulationCandidates>
        tri_candidates{};
    std::array<Measurement3d, kMaxWorldObjects> measurements{};
    std::array<std::uint32_t, kMaxWorldObjects> meas_contrib{};
    std::array<std::array<double, kMaxWorldObjects + 1>, kMaxWorldObjects + 1>
        cost{};
    std::array<std::array<bool, kMaxWorldObjects>, kMaxWorldObjects> gated{};
    std::array<std::size_t, kMaxWorldObjects + 1> row_to_col{};
    std::array<std::size_t, kMaxWorldObjects> active_indices{};
    std::array<bool, kMaxWorldObjects> meas_matched{};
    std::array<std::uint32_t, kMaxWorldObjects> slot_tick_mask{};
    std::array<std::array<std::uint64_t, kMaxTrackerCameras>, kMaxWorldObjects>
        slot_cam_last_time_ns{};
  };

  int FindCameraIndex(std::uint32_t camera_id) const noexcept;
  bool FieldAccepts(const Eigen::Vector3d& p_field) const noexcept;
  void MarkVisionSeen(std::uint64_t now_ns) noexcept;
  void AddCurrentRay(const FieldRay& ray) noexcept;
  void CacheRay(const FieldRay& ray) noexcept;
  bool AddMeasurement(const Measurement3d& meas,
                      std::uint32_t contributing_detections) noexcept;
  void ProcessFrame(const PendingFrame& item, std::uint64_t now_ns) noexcept;
  void RunTriangulation(std::uint64_t now_ns) noexcept;
  void RunGeometryPriors(std::uint64_t now_ns) noexcept;
  void PredictTracks(std::uint64_t now_ns) noexcept;
  void AssociateAndUpdate(std::uint64_t now_ns) noexcept;
  void UpdateTrackLifecycle(std::uint64_t now_ns) noexcept;
  void ApplyTrackHit(std::size_t slot_idx, const Measurement3d& meas,
                     std::uint64_t now_ns, bool allow_confirm_inc) noexcept;
  void SpawnTrack(const Measurement3d& meas, std::uint64_t now_ns) noexcept;
  void BuildOutput(std::uint64_t now_ns, bool pose_valid,
                   world::WorldState& out_state,
                   world::WorldTrackerStatus& out_status) const noexcept;

  std::vector<CameraModel> cameras_;
  ClassPriorConfig priors_{};
  bool has_field_bounds_{false};
  double field_length_m_{0.0};
  double field_width_m_{0.0};

  std::uint64_t max_detection_age_ns_{0};
  std::uint64_t future_tolerance_ns_{0};
  std::uint64_t pose_timeout_ns_{0};
  std::uint64_t vision_timeout_ns_{0};
  std::uint64_t triangulation_window_ns_{0};
  std::uint32_t confirm_hits_{kDefaultConfirmHits};
  std::uint64_t confirm_window_ns_{0};
  std::uint64_t coast_after_ns_{0};
  std::uint64_t tentative_ttl_ns_{0};
  std::uint64_t max_coast_ns_{0};
  std::uint64_t max_objective_coast_ns_{0};

  std::array<world::Pose3d, kPoseHistoryCapacity> pose_history_{};
  std::size_t pose_head_{0};
  std::size_t pose_count_{0};

  bool latest_pose_valid_{false};
  std::uint64_t latest_pose_rx_ns_{0};
  std::uint64_t latest_pose_sample_ns_{0};

  bool has_started_{false};
  std::uint64_t start_ns_{0};
  bool vision_clock_started_{false};
  std::uint64_t last_vision_ns_{0};
  bool has_last_predict_{false};
  std::uint64_t last_predict_ns_{0};

  std::uint32_t next_track_id_{1};
  std::uint32_t sequence_count_{0};
  std::uint32_t accepted_detection_count_{0};
  std::uint32_t rejected_detection_count_{0};

  std::array<TrackSlot, kMaxWorldObjects> tracks_{};
  std::size_t current_ray_count_{0};
  std::size_t cached_ray_count_{0};
  std::size_t measurement_count_{0};

  std::unique_ptr<ScratchBuffers> scratch_;
};

}  // namespace frc::perception::world_tracker
