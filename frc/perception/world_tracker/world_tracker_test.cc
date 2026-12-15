#include "frc/perception/world_tracker/world_tracker.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>

#include "world/world_generated.h"

namespace frc::perception::world_tracker {
namespace {

constexpr double kDegToRad = std::numbers::pi / 180.0;

TrackerConfig MakeTwoCamConfig() {
  TrackerConfig cfg;
  CameraSpec left;
  left.name = "cam_left";
  left.x_m = 0.20;
  left.y_m = 0.30;
  left.z_m = 0.60;
  left.pitch_rad = 0.10;
  left.yaw_rad = -0.15;
  left.width_px = 1280.0;
  left.height_px = 720.0;
  left.fx_px = 800.0;
  left.fy_px = 800.0;
  left.max_range_m = 10.0;

  CameraSpec right = left;
  right.name = "cam_right";
  right.y_m = -0.30;
  right.yaw_rad = 0.15;

  cfg.cameras = {left, right};
  cfg.has_field_bounds = true;
  cfg.field_length_m = 16.0;
  cfg.field_width_m = 8.0;
  return cfg;
}

void ProjectPoint(const CameraModel& cam, const world::Pose3d& pose,
                  const Eigen::Vector3d& p_field, float& u_px, float& v_px) {
  Eigen::Matrix3d r_fr;
  Eigen::Vector3d t_fr;
  ASSERT_TRUE(ExtractRobotTransform(pose, r_fr, t_fr));
  const Eigen::Vector3d p_robot = r_fr.transpose() * (p_field - t_fr);
  const Eigen::Vector3d p_cam =
      cam.mount_rotation().transpose() * (p_robot - cam.mount_translation());
  ASSERT_GT(p_cam.x(), 0.0);
  u_px =
      static_cast<float>(cam.cx_px() - cam.fx_px() * (p_cam.y() / p_cam.x()));
  v_px =
      static_cast<float>(cam.cy_px() - cam.fy_px() * (p_cam.z() / p_cam.x()));
}

world::ObjectDetectionFrame MakeFrame(
    std::uint64_t sample_ns, std::uint32_t cam_id,
    std::initializer_list<world::ObjectDetection> dets) {
  world::ObjectDetectionFrame frame{};
  frame.mutate_sample_time_ns(sample_ns);
  frame.mutate_camera_id(cam_id);
  frame.mutate_detection_count(static_cast<std::uint32_t>(dets.size()));
  frame.mutate_valid(true);
  auto* arr = frame.mutable_detections();
  std::uint32_t idx = 0;
  for (const auto& d : dets) {
    arr->Mutate(idx++, d);
  }
  return frame;
}

// REQ-CONTRACT-25: Pose3d SLERP interpolates position linearly and rotation on
// SO(3) while gating stale/future timestamps.
TEST(WorldTrackerTest, Pose3dSlerpInterpolationAndBounds) {
  WorldTracker tracker(MakeTwoCamConfig());
  const world::Pose3d p0(1'000'000'000ULL, 2.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                         0.0, 0.0, 0.0, 0.0, 0.0, true, true, true);
  const world::Pose3d p1(1'040'000'000ULL, 3.0, 1.0, 0.4, 20.0 * kDegToRad,
                         -10.0 * kDegToRad, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                         true, true, true);
  tracker.OnPose(p0, 1'000'000'000ULL);
  tracker.OnPose(p1, 1'040'000'000ULL);

  world::Pose3d mid{};
  ASSERT_EQ(tracker.InterpolatePose(1'020'000'000ULL, 1'050'000'000ULL, mid),
            PoseLookupStatus::kOk);
  EXPECT_NEAR(mid.x_m(), 2.5, 1e-9);
  EXPECT_NEAR(mid.z_m(), 0.2, 1e-9);
  EXPECT_NEAR(mid.yaw_rad(), 0.25, 0.02);
  EXPECT_NEAR(mid.roll_rad(), 10.0 * kDegToRad, 0.02);

  EXPECT_EQ(tracker.InterpolatePose(900'000'000ULL, 1'050'000'000ULL, mid),
            PoseLookupStatus::kTooOld);
  EXPECT_EQ(tracker.InterpolatePose(1'080'000'000ULL, 1'090'000'000ULL, mid),
            PoseLookupStatus::kAwaitsPose);
  EXPECT_EQ(tracker.InterpolatePose(1'200'000'000ULL, 1'050'000'000ULL, mid),
            PoseLookupStatus::kTooFuture);
}

// REQ-CONTRACT-25: two cameras observing two distinct airborne objects
// triangulate greedily 1-to-1 with zero ghost tracks and suppress Priority 3.
TEST(WorldTrackerTest, TwoCameraOneToOneTriangulationProducesNoGhosts) {
  TrackerConfig cfg = MakeTwoCamConfig();
  cfg.confirm_hits = 1;
  WorldTracker tracker(cfg);

  const world::Pose3d pose(1'000'000'000ULL, 1.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                           0.0, 0.0, 0.0, 0.0, 0.0, true, true, true);
  tracker.OnPose(pose, 1'000'000'000ULL);

  const Eigen::Vector3d obj_a(4.5, 4.6, 1.2);
  const Eigen::Vector3d obj_b(4.5, 3.4, 1.5);
  float u_la = 0, v_la = 0, u_lb = 0, v_lb = 0;
  float u_ra = 0, v_ra = 0, u_rb = 0, v_rb = 0;
  ProjectPoint(tracker.camera(0), pose, obj_a, u_la, v_la);
  ProjectPoint(tracker.camera(0), pose, obj_b, u_lb, v_lb);
  ProjectPoint(tracker.camera(1), pose, obj_a, u_ra, v_ra);
  ProjectPoint(tracker.camera(1), pose, obj_b, u_rb, v_rb);

  const auto det = [](float u, float v) {
    return world::ObjectDetection(0.9f, u, v, 40.0f, 40.0f, 0.0f, 0.0f, 0.0f,
                                  0.0f, 0u, world::ObjectClass::FieldObjective,
                                  false, false, true);
  };
  tracker.OnDetectionFrame(
      MakeFrame(1'000'000'000ULL, tracker.camera(0).camera_id(),
                {det(u_la, v_la), det(u_lb, v_lb)}),
      1'000'000'000ULL);
  tracker.OnDetectionFrame(
      MakeFrame(1'000'000'000ULL, tracker.camera(1).camera_id(),
                {det(u_ra, v_ra), det(u_rb, v_rb)}),
      1'000'000'000ULL);

  world::WorldState state{};
  world::WorldTrackerStatus status{};
  tracker.Step(1'005'000'000ULL, state, status);

  ASSERT_TRUE(state.valid());
  ASSERT_EQ(state.object_count(), 2u);
  EXPECT_EQ(status.active_track_count(), 2u);

  for (std::uint32_t i = 0; i < state.object_count(); ++i) {
    const world::WorldObject& obj = *state.objects()->Get(i);
    EXPECT_EQ(obj.object_class(), world::ObjectClass::FieldObjective);
    EXPECT_EQ(obj.depth_source(), world::DepthSource::MultiCameraTriangulation);
    EXPECT_EQ(obj.source_mask(), 0b11u);
    EXPECT_EQ(obj.tracking_state(), world::TrackingState::Confirmed);
    EXPECT_DOUBLE_EQ(obj.vx_mps(), 0.0);
    EXPECT_DOUBLE_EQ(obj.vy_mps(), 0.0);
    EXPECT_DOUBLE_EQ(obj.vz_mps(), 0.0);
  }
  const Eigen::Vector3d p0(state.objects()->Get(0)->x_m(),
                           state.objects()->Get(0)->y_m(),
                           state.objects()->Get(0)->z_m());
  const Eigen::Vector3d p1(state.objects()->Get(1)->x_m(),
                           state.objects()->Get(1)->y_m(),
                           state.objects()->Get(1)->z_m());
  const bool direct_match =
      (p0 - obj_a).norm() < 0.05 && (p1 - obj_b).norm() < 0.05;
  const bool swapped_match =
      (p0 - obj_b).norm() < 0.05 && (p1 - obj_a).norm() < 0.05;
  EXPECT_TRUE(direct_match || swapped_match);
}

// REQ-CONTRACT-25: monocular depth tracks moving robot velocity and confirms /
// coasts / expires cleanly; tracks are sorted by ascending track_id.
TEST(WorldTrackerTest, TracksLifecycleConfirmationCoastingAndExpiry) {
  TrackerConfig cfg = MakeTwoCamConfig();
  cfg.confirm_hits = 2;
  cfg.coast_after_us = 250'000.0;
  cfg.max_coast_us = 1'000'000.0;
  WorldTracker tracker(cfg);

  const world::Pose3d pose(1'000'000'000ULL, 1.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                           0.0, 0.0, 0.0, 0.0, 0.0, true, true, true);
  const Eigen::Vector3d cam0_origin =
      Eigen::Vector3d(1.0, 4.0, 0.0) + tracker.camera(0).mount_translation();

  world::WorldState state{};
  world::WorldTrackerStatus status{};
  std::uint64_t t_ns = 1'000'000'000ULL;

  // Step 1: single hit -> Tentative.
  const Eigen::Vector3d pos1(4.0, 4.0, 0.25);
  float u1 = 0, v1 = 0;
  ProjectPoint(tracker.camera(0), pose, pos1, u1, v1);
  tracker.OnPose(pose, t_ns);
  tracker.OnDetectionFrame(
      MakeFrame(t_ns, tracker.camera(0).camera_id(),
                {world::ObjectDetection(
                    0.9f, u1, v1, 80.0f, 80.0f, 0.0f, 0.0f,
                    static_cast<float>((pos1 - cam0_origin).norm()), 0.05f, 7u,
                    world::ObjectClass::RobotRed, true, false, true)}),
      t_ns);
  tracker.Step(t_ns, state, status);
  ASSERT_EQ(state.object_count(), 1u);
  EXPECT_EQ(state.objects()->Get(0)->tracking_state(),
            world::TrackingState::Tentative);
  EXPECT_EQ(state.objects()->Get(0)->depth_source(),
            world::DepthSource::MonocularDepth);
  EXPECT_EQ(state.objects()->Get(0)->source_mask(), 0b01u);
  const std::uint32_t track_id = state.objects()->Get(0)->track_id();

  // Steps 2..6: moving robot at +1.0 m/s in X -> Confirmed with positive vx.
  for (int k = 1; k <= 5; ++k) {
    t_ns += 50'000'000ULL;
    const world::Pose3d pose_k(t_ns, 1.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                               0.0, 0.0, 0.0, 0.0, true, true, true);
    const Eigen::Vector3d pos_k(4.0 + 0.05 * k, 4.0, 0.25);
    float uk = 0, vk = 0;
    ProjectPoint(tracker.camera(0), pose_k, pos_k, uk, vk);
    tracker.OnPose(pose_k, t_ns);
    tracker.OnDetectionFrame(
        MakeFrame(t_ns, tracker.camera(0).camera_id(),
                  {world::ObjectDetection(
                      0.9f, uk, vk, 80.0f, 80.0f, 0.0f, 0.0f,
                      static_cast<float>((pos_k - cam0_origin).norm()), 0.05f,
                      7u, world::ObjectClass::RobotRed, true, false, true)}),
        t_ns);
    tracker.Step(t_ns, state, status);
  }
  ASSERT_EQ(state.object_count(), 1u);
  EXPECT_EQ(state.objects()->Get(0)->track_id(), track_id);
  EXPECT_EQ(state.objects()->Get(0)->tracking_state(),
            world::TrackingState::Confirmed);
  EXPECT_GT(state.objects()->Get(0)->vx_mps(), 0.2f);

  // Coast after 300 ms without detections -> Coasted (with pose refreshed).
  t_ns += 300'000'000ULL;
  tracker.OnPose(world::Pose3d(t_ns, 1.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                               0.0, 0.0, 0.0, 0.0, true, true, true),
                 t_ns);
  tracker.Step(t_ns, state, status);
  ASSERT_EQ(state.object_count(), 1u);
  EXPECT_EQ(state.objects()->Get(0)->tracking_state(),
            world::TrackingState::Coasted);

  // Expire past max_coast_us (1.0 s) -> Empty.
  t_ns += 900'000'000ULL;
  tracker.OnPose(world::Pose3d(t_ns, 1.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                               0.0, 0.0, 0.0, 0.0, true, true, true),
                 t_ns);
  tracker.Step(t_ns, state, status);
  EXPECT_EQ(state.object_count(), 0u);
}

// REQ-CONTRACT-25: Hungarian gating separates nearby distinct classes without
// cross-association, and non-finite inputs never corrupt active tracks.
TEST(WorldTrackerTest, RejectsNonFiniteInputsAndSeparatesClasses) {
  TrackerConfig cfg = MakeTwoCamConfig();
  cfg.confirm_hits = 1;
  WorldTracker tracker(cfg);

  const std::uint64_t t0 = 1'000'000'000ULL;
  const world::Pose3d pose(t0, 1.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                           0.0, 0.0, true, true, true);
  tracker.OnPose(pose, t0);

  const float kNaN = std::numeric_limits<float>::quiet_NaN();
  const Eigen::Vector3d p_piece(3.0, 4.0, 0.075);
  const Eigen::Vector3d p_robot(3.1, 4.0, 0.25);
  float up = 0, vp = 0, ur = 0, vr = 0;
  ProjectPoint(tracker.camera(0), pose, p_piece, up, vp);
  ProjectPoint(tracker.camera(0), pose, p_robot, ur, vr);

  tracker.OnDetectionFrame(
      MakeFrame(t0, tracker.camera(0).camera_id(),
                {
                    world::ObjectDetection(
                        0.9f, up, vp, 20.0f, 20.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u,
                        world::ObjectClass::GamePiece, false, false, true),
                    world::ObjectDetection(
                        0.9f, ur, vr, 80.0f, 80.0f, 0.0f, 0.0f, 0.0f, 0.0f, 2u,
                        world::ObjectClass::RobotBlue, false, false, true),
                    world::ObjectDetection(
                        0.9f, kNaN, vp, 20.0f, 20.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                        1u, world::ObjectClass::GamePiece, false, false, true),
                    world::ObjectDetection(
                        0.9f, up, vp, 20.0f, 20.0f, 0.0f, 0.0f, kNaN, 0.1f, 1u,
                        world::ObjectClass::GamePiece, true, false, true),
                }),
      t0);

  // Also inject a non-finite Pose3d; it must not overwrite the valid pose.
  const double kInf = std::numeric_limits<double>::infinity();
  tracker.OnPose(world::Pose3d(t0 + 1'000'000ULL, kInf, 4.0, 0.0, 0.0, 0.0, 0.0,
                               0.0, 0.0, 0.0, 0.0, 0.0, 0.0, true, true, true),
                 t0 + 1'000'000ULL);
  tracker.OnPose(pose, t0 + 2'000'000ULL);

  world::WorldState state{};
  world::WorldTrackerStatus status{};
  tracker.Step(t0 + 5'000'000ULL, state, status);

  ASSERT_TRUE(state.valid());
  EXPECT_EQ(state.object_count(), 2u);
  EXPECT_EQ(status.accepted_detection_count(), 2u);
  EXPECT_EQ(status.rejected_detection_count(), 2u);
  EXPECT_LT(state.objects()->Get(0)->track_id(),
            state.objects()->Get(1)->track_id());
  EXPECT_TRUE(std::isfinite(state.objects()->Get(0)->x_m()));
  EXPECT_TRUE(std::isfinite(state.objects()->Get(1)->x_m()));
}

// REQ-CONTRACT-25: two cameras observing the same object without triangulating
// (e.g. mixed has_depth or small triangulation angle) converge into one
// Confirmed track with merged source_mask across ticks without splitting.
TEST(WorldTrackerTest,
     NonTriangulatedMultiCameraConvergesWithoutDuplicateTracks) {
  TrackerConfig cfg = MakeTwoCamConfig();
  cfg.confirm_hits = 2;
  WorldTracker tracker(cfg);

  const Eigen::Vector3d p_piece(7.5, 4.0, 0.075);
  std::uint64_t t_ns = 1'000'000'000ULL;
  world::WorldState state{};
  world::WorldTrackerStatus status{};

  for (int tick = 0; tick < 4; ++tick) {
    t_ns += 20'000'000ULL;
    const world::Pose3d pose(t_ns, 1.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                             0.0, 0.0, 0.0, true, true, true);
    tracker.OnPose(pose, t_ns);

    float ul = 0, vl = 0, ur = 0, vr = 0;
    ProjectPoint(tracker.camera(0), pose, p_piece, ul, vl);
    ProjectPoint(tracker.camera(1), pose, p_piece, ur, vr);
    const double depth_l = (p_piece - (Eigen::Vector3d(1.0, 4.0, 0.0) +
                                       tracker.camera(0).mount_translation()))
                               .norm();

    // Cam 0 supplies monocular depth while Cam 1 supplies 2D ray -> neither
    // pairs via Priority 2 triangulation, yet both must update the same track.
    tracker.OnDetectionFrame(
        MakeFrame(t_ns, tracker.camera(0).camera_id(),
                  {world::ObjectDetection(
                      0.9f, ul, vl, 30.0f, 30.0f, 0.0f, 0.0f,
                      static_cast<float>(depth_l), 0.08f, 1u,
                      world::ObjectClass::GamePiece, true, false, true)}),
        t_ns);
    tracker.OnDetectionFrame(
        MakeFrame(t_ns, tracker.camera(1).camera_id(),
                  {world::ObjectDetection(
                      0.9f, ur, vr, 30.0f, 30.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u,
                      world::ObjectClass::GamePiece, false, false, true)}),
        t_ns);
    tracker.Step(t_ns, state, status);

    ASSERT_EQ(state.object_count(), 1u) << "tick=" << tick;
    EXPECT_EQ(state.objects()->Get(0)->source_mask(), 0b11u) << "tick=" << tick;
    if (tick == 0) {
      EXPECT_EQ(state.objects()->Get(0)->tracking_state(),
                world::TrackingState::Tentative);
    } else {
      EXPECT_EQ(state.objects()->Get(0)->tracking_state(),
                world::TrackingState::Confirmed);
    }
  }
}

// REQ-CONTRACT-25: two nearby objects in the same camera exposure on Tick 1
// remain separate tracks rather than collapsing into one track.
TEST(WorldTrackerTest, TickOneNearbySameCameraDetectionsDoNotCollapse) {
  TrackerConfig cfg = MakeTwoCamConfig();
  cfg.confirm_hits = 1;
  WorldTracker tracker(cfg);

  const std::uint64_t t0 = 1'000'000'000ULL;
  const world::Pose3d pose(t0, 1.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                           0.0, 0.0, true, true, true);
  tracker.OnPose(pose, t0);

  const Eigen::Vector3d p_a(4.0, 4.0, 0.075);
  const Eigen::Vector3d p_b(4.20, 4.0, 0.075);
  float ua = 0, va = 0, ub = 0, vb = 0;
  ProjectPoint(tracker.camera(0), pose, p_a, ua, va);
  ProjectPoint(tracker.camera(0), pose, p_b, ub, vb);

  tracker.OnDetectionFrame(
      MakeFrame(t0, tracker.camera(0).camera_id(),
                {
                    world::ObjectDetection(
                        0.9f, ua, va, 30.0f, 30.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u,
                        world::ObjectClass::GamePiece, false, false, true),
                    world::ObjectDetection(
                        0.9f, ub, vb, 30.0f, 30.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u,
                        world::ObjectClass::GamePiece, false, false, true),
                }),
      t0);

  world::WorldState state{};
  world::WorldTrackerStatus status{};
  tracker.Step(t0 + 5'000'000ULL, state, status);
  EXPECT_EQ(state.object_count(), 2u);
}

// REQ-CONTRACT-25: Coasted confidence decays cleanly as exp(-age_s / tau)
// independent of tick frequency (no super-exponential underflow).
TEST(WorldTrackerTest, CoastedConfidenceDecaysRateInvariantly) {
  const auto run_at_step_ns = [](std::uint64_t step_ns) -> float {
    TrackerConfig cfg = MakeTwoCamConfig();
    cfg.confirm_hits = 1;
    cfg.coast_after_us = 250'000.0;
    cfg.max_coast_us = 2'000'000.0;
    cfg.pose_timeout_us = 2'000'000.0;
    WorldTracker tracker(cfg);

    const std::uint64_t t0 = 1'000'000'000ULL;
    const world::Pose3d pose(t0, 1.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                             0.0, 0.0, 0.0, true, true, true);
    float u = 0, v = 0;
    ProjectPoint(tracker.camera(0), pose, Eigen::Vector3d(3.5, 4.0, 0.075), u,
                 v);
    tracker.OnPose(pose, t0);
    tracker.OnDetectionFrame(
        MakeFrame(t0, tracker.camera(0).camera_id(),
                  {world::ObjectDetection(
                      0.9f, u, v, 30.0f, 30.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u,
                      world::ObjectClass::GamePiece, false, false, true)}),
        t0);

    world::WorldState state{};
    world::WorldTrackerStatus status{};
    tracker.Step(t0, state, status);
    EXPECT_EQ(state.object_count(), 1u);

    const std::uint64_t t_end = t0 + 1'200'000'000ULL;
    for (std::uint64_t t = t0 + step_ns; t <= t_end; t += step_ns) {
      tracker.OnPose(world::Pose3d(t, 1.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                   0.0, 0.0, 0.0, 0.0, true, true, true),
                     t);
      tracker.Step(t, state, status);
    }
    EXPECT_EQ(state.object_count(), 1u);
    EXPECT_EQ(state.objects()->Get(0)->tracking_state(),
              world::TrackingState::Coasted);
    return state.objects()->Get(0)->confidence_frac();
  };

  const float conf_50hz = run_at_step_ns(20'000'000ULL);
  const float conf_200hz = run_at_step_ns(5'000'000ULL);
  EXPECT_GT(conf_200hz, 0.4f);
  EXPECT_NEAR(conf_50hz, conf_200hz, 1e-5f);
}

}  // namespace
}  // namespace frc::perception::world_tracker
