// Standalone talOS-only synthetic peer node for rtms_udp e2e soak testing
// (//talOS/rtms_udp/cross_host:synthetic_peer_node).
//
// Depends only on talOS/node and talOS/msgs (zero //frc/... dependencies).
// Configured via [subsystems.synthetic_peer_node] role = "rt" | "vision":
// - "rt": publishes /synthetic_peer_node/state (world::Pose3d) and subscribes
//   to /synthetic_peer_node/status (world::WorldState, 2072 B),
//   /synthetic_peer_node/event (world::ObjectDetectionFrame, 1432 B), and
//   /synthetic_peer_node/state/se2 (geometry::PoseObservation, 64 B).
// - "vision": subscribes to /synthetic_peer_node/state (world::Pose3d) and
//   publishes WorldState, ObjectDetectionFrame, and PoseObservation.

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "geometry/geometry_generated.h"
#include "talOS/node/node.h"
#include "world/world_generated.h"

namespace {

constexpr std::uint64_t kExposureLatencyNs = 5'000'000ULL;
constexpr double kRobotXM = 2.5;
constexpr double kRobotYM = 4.0;
constexpr double kRobotZM = 0.15;
constexpr double kRollRad = 0.04;
constexpr double kPitchRad = -0.03;
constexpr double kYawRad = 0.25;
constexpr double kObsStdM = 0.05;
constexpr double kObsYawStdRad = 0.03;
constexpr float kDetectionConfidenceFrac = 0.92f;
constexpr float kPiecePixelX = 640.0f;
constexpr float kPiecePixelY = 360.0f;
constexpr float kPieceBboxPx = 28.0f;
constexpr float kObjXM = 4.8f;
constexpr float kObjYM = 4.1f;
constexpr float kObjZM = 0.075f;
constexpr float kObjRadiusM = 0.075f;
constexpr float kRobotXMFloat = 5.6f;
constexpr float kRobotYMFloat = 3.5f;
constexpr float kRobotZMFloat = 0.25f;
constexpr float kRobotRadiusM = 0.45f;
constexpr std::uint32_t kCameraId = 1;
constexpr std::uint32_t kPieceTrackId = 1;
constexpr std::uint32_t kRobotTrackId = 2;
constexpr std::uint32_t kTagCount = 2;

constexpr const char* kPose3dTopic = "/synthetic_peer_node/state";
constexpr const char* kPoseObsTopic = "/synthetic_peer_node/state/se2";
constexpr const char* kDetectionsTopic = "/synthetic_peer_node/event";
constexpr const char* kWorldStateTopic = "/synthetic_peer_node/status";

class SyntheticPeerNode {
 public:
  explicit SyntheticPeerNode(talos::Node& node)
      : node_(node), is_vision_(ParseIsVision(node)) {
    if (is_vision_) {
      ego_sub_ = node_.subscribe<world::Pose3d>(kPose3dTopic);
      obs_pub_ = node_.publish<geometry::PoseObservation>(kPoseObsTopic);
      det_pub_ = node_.publish<world::ObjectDetectionFrame>(kDetectionsTopic);
      world_pub_ = node_.publish<world::WorldState>(kWorldStateTopic);
    } else {
      ego_pub_ = node_.publish<world::Pose3d>(kPose3dTopic);
      obs_sub_ = node_.subscribe<geometry::PoseObservation>(kPoseObsTopic);
      det_sub_ = node_.subscribe<world::ObjectDetectionFrame>(kDetectionsTopic);
      world_sub_ = node_.subscribe<world::WorldState>(kWorldStateTopic);
    }
  }

  void update() {
    const std::int64_t raw_ns = node_.now().nanos();
    const std::uint64_t now_ns =
        raw_ns > 0 ? static_cast<std::uint64_t>(raw_ns) : 1u;
    const std::uint64_t det_ns =
        now_ns > kExposureLatencyNs
            ? std::max<std::uint64_t>(1u, now_ns - kExposureLatencyNs)
            : 1u;

    if (!is_vision_) {
      ego_pub_.send(world::Pose3d(now_ns, kRobotXM, kRobotYM, kRobotZM,
                                  kRollRad, kPitchRad, kYawRad, 0.0, 0.0, 0.0,
                                  0.0, 0.0, 0.0, true, true, true));
      return;
    }

    ++seq_;
    obs_pub_.send(geometry::PoseObservation(
        det_ns, geometry::Pose2d(kRobotXM, kRobotYM, kYawRad), kObsStdM,
        kObsStdM, kObsYawStdRad, kTagCount, true));

    world::ObjectDetectionFrame det{};
    det.mutate_sample_time_ns(det_ns);
    det.mutate_camera_id(kCameraId);
    det.mutate_detection_count(2u);
    det.mutate_sequence_count(seq_);
    det.mutate_valid(true);
    det.mutable_detections()->Mutate(
        0u, world::ObjectDetection(
                kDetectionConfidenceFrac, kPiecePixelX, kPiecePixelY,
                kPieceBboxPx, kPieceBboxPx, 0.0f, 0.0f, 0.0f, 0.0f, 1u,
                world::ObjectClass::GamePiece, false, false, true));
    det.mutable_detections()->Mutate(
        1u, world::ObjectDetection(
                kDetectionConfidenceFrac, kPiecePixelX, kPiecePixelY,
                kPieceBboxPx, kPieceBboxPx, 0.0f, 0.0f, 3.2f, 0.05f, 2u,
                world::ObjectClass::RobotBlue, true, false, true));
    det_pub_.send(det);

    world::WorldState ws{};
    ws.mutate_sample_time_ns(now_ns);
    ws.mutate_object_count(2u);
    ws.mutate_sequence_count(seq_);
    ws.mutate_valid(true);
    ws.mutate_pose_valid(true);

    world::WorldObject piece{};
    piece.mutate_last_seen_ns(det_ns);
    piece.mutate_track_id(kPieceTrackId);
    piece.mutate_class_id(1u);
    piece.mutate_x_m(kObjXM);
    piece.mutate_y_m(kObjYM);
    piece.mutate_z_m(kObjZM);
    piece.mutate_radius_m(kObjRadiusM);
    piece.mutate_confidence_frac(kDetectionConfidenceFrac);
    piece.mutate_source_mask(1u);
    piece.mutate_object_class(world::ObjectClass::GamePiece);
    piece.mutate_tracking_state(world::TrackingState::Confirmed);
    piece.mutate_depth_source(world::DepthSource::GeometryPrior);
    ws.mutable_objects()->Mutate(0u, piece);

    world::WorldObject robot{};
    robot.mutate_last_seen_ns(det_ns);
    robot.mutate_track_id(kRobotTrackId);
    robot.mutate_class_id(2u);
    robot.mutate_x_m(kRobotXMFloat);
    robot.mutate_y_m(kRobotYMFloat);
    robot.mutate_z_m(kRobotZMFloat);
    robot.mutate_radius_m(kRobotRadiusM);
    robot.mutate_confidence_frac(kDetectionConfidenceFrac);
    robot.mutate_source_mask(1u);
    robot.mutate_object_class(world::ObjectClass::RobotBlue);
    robot.mutate_tracking_state(world::TrackingState::Confirmed);
    robot.mutate_depth_source(world::DepthSource::MonocularDepth);
    ws.mutable_objects()->Mutate(1u, robot);

    world_pub_.send(ws);
  }

 private:
  static bool ParseIsVision(const talos::Node& node) {
    const std::string role = node.param<std::string>("role", "rt");
    if (role == "rt") return false;
    if (role == "vision") return true;
    throw std::invalid_argument("synthetic_peer_node: unknown role '" + role +
                                "' (expected 'rt' or 'vision')");
  }

  talos::Node& node_;
  bool is_vision_{false};
  std::uint32_t seq_{0};

  talos::Publisher<world::Pose3d> ego_pub_;
  talos::Subscription<world::Pose3d> ego_sub_;
  talos::Publisher<geometry::PoseObservation> obs_pub_;
  talos::Subscription<geometry::PoseObservation> obs_sub_;
  talos::Publisher<world::ObjectDetectionFrame> det_pub_;
  talos::Subscription<world::ObjectDetectionFrame> det_sub_;
  talos::Publisher<world::WorldState> world_pub_;
  talos::Subscription<world::WorldState> world_sub_;
};

}  // namespace

TALOS_NODE(SyntheticPeerNode)
