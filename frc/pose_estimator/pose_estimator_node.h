#pragma once

// Native C++23 swerve pose estimator node
// (//frc/pose_estimator:pose_estimator_cc).
//
// Fuses every DrivetrainState sample (at sample_time_ns) with latency-
// compensated camera PoseObservation feeds through either the deterministic
// zero-allocation SE(2) EKF (Se2Ekf, backends "ekf"/"kalman") or the native
// zero-allocation fixed-lag SE(2) factor-graph smoother (Se2FactorGraph,
// backend "factor_graph"), publishing geometry::PoseEstimate on
// /pose_estimator/state and pose_estimator::PoseEstimatorStatus on
// /pose_estimator/status every tick regardless of robot_enabled
// (REQ-CONTRACT-26, REQ-RT-06).
//
// Wrap PoseEstimatorNode in a thin talos_cc_node inside your robot repository.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "drivetrain/drive_message_generated.h"
#include "frc/pose_estimator/pose_backend.h"
#include "frc/pose_estimator/pose_estimator_config.h"
#include "geometry/geometry_generated.h"
#include "pose_estimator/pose_estimator_message_generated.h"
#include "talOS/devices/driver_station.h"
#include "talOS/node/node.h"

namespace frc::pose_estimator {

// Observations queued per camera between two update() ticks.
inline constexpr std::size_t kMaxPendingObservations = 64;
// Accepted drivetrain samples retained to judge plausibility over one update.
inline constexpr std::size_t kMaxReferenceSamples = 64;
// Sustained mutually consistent observations required for relocalization.
inline constexpr std::size_t kRelocalizationCount = 3;
inline constexpr double kRelocalizationWindowS = 0.5;
// Vision-blind warning threshold and single-camera multi-tag relocalization
// gates (breaks single-camera innovation-gate deadlock without permitting
// single-tag relocalization).
inline constexpr double kVisionBlindWarningS = 5.0;
inline constexpr std::uint32_t kSingleCamRelocMinConsecutiveRejects = 15;
inline constexpr std::size_t kSingleCamRelocCount = 5;
inline constexpr std::uint32_t kSingleCamRelocMinTagCount = 2;
inline constexpr double kSingleCamRelocWindowS = 1.0;
inline constexpr double kSingleCamRelocMaxSpreadM = 0.25;
inline constexpr double kSingleCamRelocMaxYawSpreadRad = 0.10;
inline constexpr double kSingleCamRelocMinPosStdM = 0.5;
// Minimum plausible camera standard deviations.
inline constexpr double kMinObservationStdM = 1e-4;
inline constexpr double kMinObservationStdRad = 1e-4;

class PoseEstimatorNode {
 public:
  explicit PoseEstimatorNode(talos::Node& node);

  void update();

  std::uint64_t odometry_integrated_count() const noexcept {
    return odometry_integrated_count_;
  }
  std::uint64_t odometry_rejected_count() const noexcept {
    return odometry_rejected_count_;
  }
  std::uint32_t observation_accepted_count() const noexcept {
    return accepted_count_;
  }
  std::uint32_t observation_rejected_count() const noexcept {
    return rejected_count_;
  }
  std::uint32_t consecutive_vision_rejects() const noexcept {
    return consecutive_vision_rejects_;
  }
  std::uint32_t outlier_rejected_count() const noexcept {
    return outlier_rejected_count_;
  }
  std::uint32_t outlier_recovery_count() const noexcept {
    return outlier_recovery_count_;
  }

 private:
  PoseEstimatorNode(talos::Node& node, ParsedPoseEstimatorConfig cfg);

  struct PendingItem {
    geometry::PoseObservation observation{};
    bool deferred{false};
  };

  struct CameraQueue {
    std::array<PendingItem, kMaxPendingObservations> items{};
    std::size_t head{0};
    std::size_t count{0};
  };

  struct BatchItem {
    std::uint64_t sample_time_ns{0};
    std::size_t order{0};
    std::size_t camera_index{0};
    geometry::PoseObservation observation{};
    bool deferred{false};
  };

  struct ReferenceSample {
    std::uint64_t sample_time_ns{0};
    double yaw_rad{0.0};
    ModulePositions positions{};
  };

  struct RelocalizationCandidate {
    std::uint64_t sample_time_ns{0};
    SE2d odometry{};
    double arrival_s{0.0};
    SE2d pose{};
    std::size_t camera_index{0};
    bool include_yaw{true};
  };

  void OnDrivetrainState(const drivetrain::DrivetrainState& state);
  void EnqueueObservation(std::size_t camera_index,
                          const geometry::PoseObservation& observation);
  void PushPending(std::size_t camera_index,
                   const geometry::PoseObservation& observation, bool deferred);
  void OnPoseSeed(const ::pose_estimator::PoseSeed& seed);

  void ObserveDriverStation();
  void ConsumePoseSeed();
  void ApplySeed();

  bool Integrate(const drivetrain::DrivetrainState& state);
  bool IsPlausible(std::uint64_t time_ns, double yaw_rad,
                   const ModulePositions& positions) const noexcept;
  void RememberReference(std::uint64_t time_ns, double yaw_rad,
                         const ModulePositions& positions) noexcept;

  bool AwaitsOdometry(const geometry::PoseObservation& obs) const noexcept;
  void Observe(const geometry::PoseObservation& obs, std::size_t camera_index);
  bool StaticCheck(const geometry::PoseObservation& obs, bool& include_yaw,
                   double& reference_time_s) const noexcept;
  bool PosesAgree(const SE2d& pose, const SE2d& reference,
                  bool include_yaw) const noexcept;
  bool Relocalizes(std::uint64_t sample_ns, double time_s, const SE2d& pose,
                   bool include_yaw, std::size_t camera_index);
  bool TrySingleCameraRelocalize(const geometry::PoseObservation& obs,
                                 double time_s, const SE2d& pose,
                                 bool include_yaw, std::size_t camera_index);
  bool HandleOutlierRecovery(const geometry::PoseObservation& obs,
                             double time_s, const SE2d& pose, bool include_yaw,
                             std::size_t camera_index);
  SE2d AverageClusterAtLatest(const RelocalizationCandidate* candidates,
                              std::size_t count) const noexcept;
  void ApplyRecoveredPose(const SE2d& recovered_pose, std::int64_t now_ns,
                          bool count_as_accepted) noexcept;
  double VisionBlindS(std::int64_t now_ns) const noexcept;

  talos::Node& node_;
  PoseBackend backend_;

  double max_age_s_{0.0};
  double future_tolerance_s_{0.0};
  talos::Duration drivetrain_timeout_{0};
  std::int64_t drivetrain_timeout_ns_{0};
  double max_odometry_speed_mps_{0.0};
  double max_odometry_yaw_rate_radps_{0.0};
  double field_length_m_{0.0};
  double field_width_m_{0.0};
  double max_innovation_m_{0.0};
  double max_yaw_innovation_rad_{0.0};
  double untrusted_yaw_std_rad_{kDefaultUntrustedYawStdRad};
  OutlierRecoveryConfig outlier_recovery_{};
  AllianceFlip alliance_flip_{AllianceFlip::kRotate};
  std::size_t relocalization_camera_count_{0};
  std::int64_t update_period_ns_{0};

  talos::Subscription<drivetrain::DrivetrainState> drive_sub_;
  std::vector<talos::Subscription<geometry::PoseObservation>> camera_subs_;
  talos::Publisher<geometry::PoseEstimate> state_pub_;
  talos::Publisher<::pose_estimator::PoseEstimatorStatus> status_pub_;
  talos::Subscription<::pose_estimator::PoseSeed> seed_sub_;
  talos::DriverStation ds_;

  // Pre-allocated in constructor; never resized during update() or callbacks.
  std::vector<CameraQueue> pending_;
  std::vector<BatchItem> batch_;

  bool has_first_{false};
  std::uint64_t first_ns_{0};
  std::uint64_t latest_ns_{0};
  std::uint64_t checked_ns_{0};
  std::uint32_t accepted_count_{0};
  std::uint32_t rejected_count_{0};
  std::uint32_t consecutive_vision_rejects_{0};
  std::uint32_t outlier_rejected_count_{0};
  std::uint32_t outlier_recovery_count_{0};
  std::uint64_t odometry_integrated_count_{0};
  std::uint64_t odometry_rejected_count_{0};
  std::uint64_t last_reported_odometry_rejected_count_{0};
  std::uint64_t last_reported_solver_failure_count_{0};
  bool vision_clock_started_{false};
  std::int64_t last_vision_ns_{0};

  std::optional<drivetrain::DrivetrainState> drive_sample_;
  bool last_valid_{false};
  bool gap_invalidated_{false};

  std::array<ReferenceSample, kMaxReferenceSamples> reference_{};
  std::size_t ref_head_{0};
  std::size_t ref_count_{0};

  std::array<RelocalizationCandidate, kRelocalizationCount> reloc_{};
  std::size_t reloc_count_{0};

  std::array<RelocalizationCandidate, kSingleCamRelocCount> single_cam_reloc_{};
  std::size_t single_cam_reloc_count_{0};
  std::size_t single_cam_reloc_camera_{0};

  std::array<RelocalizationCandidate, kMaxOutlierRecoveryCount>
      outlier_cluster_{};
  std::size_t outlier_cluster_count_{0};

  bool localized_{false};
  bool vision_localized_{false};
  bool seed_open_{true};
  std::optional<talos::driver_station::Alliance> seed_alliance_;
  std::optional<talos::driver_station::Alliance> seeded_alliance_;
  SE2d seed_pose_{};
  bool seed_flip_{true};
  std::optional<SE2d> seed_anchor_;
  bool seed_dirty_{false};
  std::optional<::pose_estimator::PoseSeed> pending_seed_;
};

}  // namespace frc::pose_estimator
