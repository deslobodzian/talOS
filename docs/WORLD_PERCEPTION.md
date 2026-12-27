# 3D World Perception Architecture & External Vision Contract

This document defines the end-to-end 3D world perception pipeline in `talOS` and the topic, message, coordinate-frame, timestamp, and `camera_id` contract shared interchangeably by MuJoCo synthetic vision and the external vision system (Theia).

## 1. End-to-End Architecture

```text
  SE(2) EKF (/pose_estimator/state, 200 Hz, untouched control state)
        + Pigeon2 attitude (/drivetrain/state/attitude)
        + optional elevation (/altitude/state)
        v
  EgoPose3dNode (/ego_pose3d/state, world::Pose3d)
        |
        +-----------------------------------------+
                                                  v
  External vision (Theia)                   WorldTrackerNode
    /<cam>/event/detections   ---\                |
    or /vision/event/detections --+--> world_tracker
  MuJoCo synthetic detector   ---/     |          |
    /sim/event/detections              v          v
                              /world/state   /world/status
                          (world::WorldState)     |
                                       |          |
                                       v          v
                              TLM3 + .tlog -> Studio 3D Viewer
```

Key architectural boundaries:

- **SE(2) control isolation**: `frc/pose_estimator/pose_estimator_node` (`geometry::PoseEstimate` on `/pose_estimator/state`) remains untouched as the fail-closed `flat_body` control state for drivetrain and autonomous. `EgoPose3dNode` (`//frc/pose_estimator:ego_pose3d_cc`, publishing `world::Pose3d` on `/ego_pose3d/state`) fuses SE(2) state with `world::ChassisAttitude` (`/drivetrain/state/attitude`) and optional `world::ChassisAltitude` (`/altitude/state`) purely for 3D ray un-tilting and visualization.
- **Zero-allocation fixed contracts**: All RTMS messages in `talOS/msgs/world.fbs` are fixed-size FlatBuffers `struct` types (`std::is_trivially_copyable_v<M>`, `alignof(M) <= 8`) with bounded capacities (`32` detections per exposure frame, `32` tracked objects per world snapshot).
- **Interchangeable perception boundary**: `WorldTrackerNode` (`frc/perception/world_tracker/`) consumes `world::ObjectDetectionFrame` identically whether produced by the external vision system (Theia) on hardware or by `MujocoGatewayExtension` in simulation.

## 2. External Vision (Theia) Integration Contract

External vision implementations stay strictly decoupled outside `talOS` (and never require modifying external repositories or `talOS/msgs/world.fbs`). A vision producer only needs to link `//talOS/msgs:world` (C++) or `//talOS/msgs:world_py` (Python) and publish `world::ObjectDetectionFrame` messages matching the contract below.

### 2.1 Topics & Ownership

| Producer | Topic | Owner / Role | Live TLM3 | `.tlog` / Replay |
|---|---|---|---|---|
| Per-camera external vision node | `/<cam>/event/detections` | `<cam>` / `event` | Skipped (0 ch) | Recorded & replayed |
| Multi-camera external vision node | `/vision/event/detections` | `vision` / `event` | Skipped (0 ch) | Recorded & replayed |
| MuJoCo simulation gateway | `/sim/event/detections` | `sim` / `event` | Skipped (0 ch) | Recorded & replayed |

Because `ForEachTelemetryTopic` only selects topics with role `state` or `status`, `event` detection streams consume zero live `TLM3` channels while still recording automatically to `.tlog` for deterministic replay.

### 2.2 Frame, Camera ID, and Timestamp Rules

1. **Exposure Timestamp (`sample_time_ns`)**:
   - Must be stamped in nanoseconds on the `talos::Node` monotonic clock (`node.now_ns()` or offset-corrected hardware capture timestamp from the camera exposure instant).
   - `world_tracker` uses `sample_time_ns` to SLERP-interpolate `world::Pose3d` from its history ring buffer so camera rays are un-tilted at the exact capture instant rather than processing time.
2. **Camera Identifier (`camera_id`)**:
   - Deterministic 32-bit FNV-1a hash of the camera subsystem name configured under `[subsystems.<cam>.camera]` (or `[subsystems.<cam>.mount]`), matching `talos::hardware::sim::VisionCameraId(name)` in `talOS/hardware/sim_vision_id.h`:
     - Offset basis: `2166136261` (`0x811C9DC5`)
     - Prime: `16777619` (`0x01000193`)
     - Byte order: unsigned ASCII bytes of `<cam>` in order, `hash ^= byte; hash *= prime`.
3. **Camera Optical Frame & Extrinsics**:
   - Optical camera frame: `+X` forward along optical axis, `+Y` left, `+Z` up.
   - Robot body frame: `+X` forward, `+Y` left, `+Z` up.
   - Configured extrinsics (`x_m`, `y_m`, `z_m`, `roll_rad`, `pitch_rad`, `yaw_rad`) rotate optical rays from camera frame into robot body frame via intrinsic `Z-Y'-X''` Euler angles (`Rz(yaw) * Ry(pitch) * Rx(roll)`).
4. **Image Pixel Convention**:
   - Origin `(0, 0)` at top-left of the image; `+u` right, `+v` down.
   - Pinhole relation: `y_cam = (cx - u_center_px) / fx`, `z_cam = (cy - v_center_px) / fy`, `ray_cam = normalize(1.0, y_cam, z_cam)`.
   - Default intrinsics when omitted from `[subsystems.<cam>.camera]`: `width = 1280`, `height = 720`, `cx = 640`, `cy = 360`, with `fx`/`fy` derived from `hfov_rad`/`vfov_rad`.

### 2.3 Monocular 2D & Optional Monocular Depth Path

No stereo camera, RGB-D sensor, or LiDAR is required:

- **Monocular 2D detections (`has_depth = false`)**:
  - Populate `u_center_px`, `v_center_px`, `bbox_width_px`, `bbox_height_px`, `confidence_frac`, `object_class` (`GamePiece = 1`, `RobotBlue = 2`, `RobotRed = 3`, `FieldObjective = 4`), optional `class_id`, and `valid = true`.
  - Optionally populate `bearing_yaw_rad` (positive left) and `bearing_pitch_rad` (positive up) with `has_bearing = true`.
  - Leave `has_depth = false`, `depth_m = 0.0`, `depth_std_m = 0.0`.
  - `world_tracker` resolves 3D position via multi-camera triangulation (when 2+ cameras overlap) or un-tilted floor-plane ray intersection / object dimension priors.
- **Optional monocular depth fusion (`has_depth = true`)**:
  - When a monocular depth model is attached, set `has_depth = true`, `depth_m > 0` (Euclidean range in metres along the camera ray from optical center to object center), and `depth_std_m > 0` (1-sigma uncertainty in metres).
  - All numeric fields must satisfy `std::isfinite`; non-finite or non-positive depth values are rejected fail-closed by `world_tracker`.
  - No changes to `world.fbs`, topic contracts, or `world_tracker` configuration are needed to enable monocular depth.

### 2.4 Tracker Outputs & FMS `/drive` Radio Budget

- `WorldTrackerNode` publishes `world::WorldState` on `/world/state` (`<= 520` TLM3 channels) and `world::WorldTrackerStatus` on `/world/status` (`5` channels, including `alert_warning_pose_stale` and `alert_warning_vision_stale`).
- Both live `TLM3` and `.tlog` replay (`studio_review`) flatten `/world/state` and `/ego_pose3d/state` identically so Studio's 3D viewer renders game pieces, alliance/opponent robots, field objectives, velocities, track IDs, and 3D robot tilt uniformly.
- `DriveMask` (`studio/bridge/drive.h`) excludes `/world/state`, `/ego_pose3d/state`, `/drivetrain/state/attitude`, `/sim/event/detections`, and `/<cam>/event/detections` to preserve the `28 KB/s` FMS `/drive` radio budget.

## 3. MuJoCo Synthetic Object Detector

`MujocoGatewayExtension` unconditionally declares `/sim/event/detections` (`world::ObjectDetectionFrame`) in `Topics()` so `--describe` and runtime endpoint manifests always match. Publishing is opt-in under `[simulation.mujoco.vision]`:

```toml
[simulation.mujoco.vision]
field_layout = "vision/field_tags.json"
cameras = ["front_cam", "rear_cam"]
publish_detections = true
detection_hz = 20.0
simulate_monocular_depth = false
pixel_noise_std_px = 1.5
depth_noise_std_m = 0.05
dropout_prob = 0.02
robot_bodies = [
  { body = "ally_bot", class = "robot_blue", radius_m = 0.45, id = 1 },
  { body = "opp_bot", class = "robot_red", radius_m = 0.45, id = 2 },
]
objective_sites = [
  { site = "blue_goal", radius_m = 0.45, id = 1 },
]
```

Key guarantees:

- **3D Occlusion**: `MujocoPlant::IsRayClearIgnoringBody(origin, target, ego_ignore_body_id, target_ignore_body_id)` ignores the ego robot subtree and (when `target_ignore_body_id > 0`) the target body subtree so objects do not self-occlude, while guarding `target_ignore_body_id > 0` so static `worldbody` (`0`) walls/obstacles always occlude both dynamic objects and static `objective_sites`.
- **Deterministic Noise**: Uses `hardware::sim::SplitMix64` (seeded from `[simulation.mujoco] seed`, camera index, and tick) for dropout, Gaussian pixel jitter, and optional monocular depth noise.
- **Piece Types**: A game piece's `class_id` is its row in `/sim/state/pieces`' `classes`, counted from 1, because `class_id` 0 means "type unknown" to the world tracker. Studio draws a tracked piece in that row's shape, size, and color.
- **Zero-Allocation Hot Path**: `AfterTick()` / `PublishDetections()` performs zero heap allocations once configured.
