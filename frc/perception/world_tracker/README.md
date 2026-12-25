# world_tracker

3D multi-object perception and tracking library (`//frc/perception/world_tracker:world_tracker_node`).
Fuses latency-compensated 3D ego poses (`world.Pose3d`) with monocular or
depth-augmented object detections (`world.ObjectDetectionFrame`) to publish
tracked 3D game pieces, alliance/opponent robots, and field objectives on
`/world/state` (`world.WorldState`) and health/alert telemetry on `/world/status`
(`world.WorldTrackerStatus`).

Wrap `frc::perception::world_tracker::WorldTrackerNode` in a thin
`talos_cc_node` inside your robot repository (recommended subsystem name
`"world"`). It runs identically against MuJoCo synthetic detections and an
external vision system (Theia) with no stereo or depth camera requirement.

## Topics and Schema

Schemas live in [world.fbs](../../../talOS/msgs/world.fbs) (`//talOS/msgs:world`):

| Direction | Topic (Default) | Message | Notes |
|---|---|---|---|
| Input | `/ego_pose3d/state` (`ego_pose_topic`) | `world.Pose3d` | Produced by `EgoPose3dNode` ([pose_estimator](../../pose_estimator/README.md)); never perturbs the 200 Hz SE(2) control state |
| Input | `/<cam>/event/detections` (`detection_topics`) | `world.ObjectDetectionFrame` | Optional `Wake::kAtDrain` subscriptions; simulation uses `/sim/event/detections` |
| Output | `state` (`/world/state`) | `world.WorldState` | Up to 32 tracked `WorldObject` slots sorted by ascending `track_id` |
| Output | `status` (`/world/status`) | `world.WorldTrackerStatus` | Active/accepted/rejected counts and `alert_warning_pose_stale` / `alert_warning_vision_stale` |

## Coordinate Frames

- **Field frame**: origin at the field centre, `+X` toward the blue wall, `+Y` left, `+Z` up.
- **Robot body frame**: `+X` forward, `+Y` left, `+Z` up; intrinsic `Z-Y'-X''`
  (`yaw_rad`, `pitch_rad`, `roll_rad`).
- **Camera optical frame**: `+X` forward (optical axis), `+Y` left, `+Z` up.
- **Image pixels**: origin top-left `(0, 0)`, `+u` right, `+v` down.

## Depth Resolution Priorities

1. **Priority 1 — Optional Monocular Depth (`has_depth == true`)**:
   Projects along the un-tilted 3D ray using `depth_m` and `depth_std_m`
   (`DepthSource::MonocularDepth`). Non-finite or non-positive depth/std values
   are rejected fail-closed.
2. **Priority 2 — Multi-Camera Triangulation**:
   Pairs un-anchored rays from distinct cameras (`camera_index_a != camera_index_b`)
   within `triangulation_window_us` greedily 1-to-1 by minimum skew-ray gap,
   emitting `DepthSource::MultiCameraTriangulation` with
   `source_mask = (1u << a) | (1u << b)` and suppressing Priority 3 fallback for
   consumed rays.
3. **Priority 3 — Floor-Plane & Size-Prior Geometry**:
   For unconsumed rays, intersects the class's nominal floor-plane height
   (`piece_center_z_m` / `robot_center_z_m`) when `dir_field.z < -0.02`. If
   floor intersection is unavailable (e.g. elevated `FieldObjective` or upward
   ray) and `allow_size_range_prior = true`, estimates range from
   `bbox_height_px` and known object height (`DepthSource::GeometryPrior`).

## Configuration Parameters

- `cameras`: non-empty list of 1–8 camera subsystem names. For each `<cam>`,
  `WorldTrackerNode` reads `[subsystems.<cam>.camera]` (falling back to
  `.mount`) for `x_m`, `y_m`, `z_m`, `roll_rad`, `pitch_rad`, `yaw_rad`, plus
  `fx`/`fy` or `hfov_rad`/`vfov_rad` (defaulting `1280x720` when omitted with
  FOV), `cx`, `cy`, `max_range_m`, and `pixel_bearing_std_rad`.
- `ego_pose_topic` (default `"/ego_pose3d/state"`), `detection_topics` (default
  `["/<cam>/event/detections", ...]`).
- Class priors: `piece_radius_m` (`0.075`), `piece_center_z_m` (`0.075`),
  `robot_radius_m` (`0.45`), `robot_center_z_m` (`0.25`),
  `objective_radius_m` (`0.35`), `objective_height_m` (`0.0`),
  `allow_size_range_prior` (`false`).
- Gating & lifecycle: `min_confidence_frac` (`0.35`), `max_detection_age_us`
  (`250000`), `future_tolerance_us` (`20000`), `pose_timeout_us` (`150000`),
  `vision_timeout_us` (`2000000`), `triangulation_window_us` (`50000`),
  `min_triangulation_angle_rad` (`0.087`), `max_triangulation_gap_m` (`0.35`),
  `confirm_hits` (`2`), `confirm_window_us` (`500000`), `coast_after_us`
  (`250000`), `tentative_ttl_us` (`400000`), `max_coast_us` (`1500000`),
  `max_objective_coast_us` (`5000000`).

## External Vision (Theia) Integration Boundary

External vision systems (Theia) stay strictly decoupled outside `talOS` and
integrate solely by publishing `world.ObjectDetectionFrame` messages onto
`/<cam>/event/detections` or `/vision/event/detections`:

- Stamp `sample_time_ns` with the image exposure timestamp on the `talos::Node`
  monotonic clock.
- Set `camera_id` to the 32-bit FNV-1a hash of the configured camera subsystem
  name in `cameras`.
- Populate `(u_center_px, v_center_px)` (or optical bearings `bearing_yaw_rad`,
  `bearing_pitch_rad`) with `has_depth = false` for floor-plane / triangulation
  mode, or set `has_depth = true`, `depth_m > 0`, `depth_std_m > 0` to enable
  monocular depth estimation with zero changes to `world_tracker` or
  `world.fbs`.
