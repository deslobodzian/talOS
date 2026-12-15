#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/simulation/mujoco/game.h"
#include "talOS/simulation/mujoco/plant.h"
#include "world/world_generated.h"

namespace talos::simulation::mujoco {

inline constexpr std::string_view kSimDetectionsTopic = "/sim/event/detections";
inline constexpr uint64_t kDefaultDetectionPeriodUs = 50'000;
inline constexpr std::size_t kMaxDetectionsPerFrame = 32;
inline constexpr double kDefaultCameraWidthPx = 1280.0;
inline constexpr double kDefaultCameraHeightPx = 720.0;
inline constexpr double kDefaultCameraHfovRad = 1.2248;  // 2*atan(640/910.5)
inline constexpr double kDefaultCameraVfovRad = 0.7532;  // 2*atan(360/910.5)
inline constexpr double kDefaultCameraMaxRangeM = 8.0;

struct VisionCamera {
  std::string name;
  uint32_t camera_id{0};
  std::array<double, 3> pos_m{};
  std::array<double, 3> rpy_rad{};
  // Camera optical axes (+X forward, +Y left, +Z up) in robot frame,
  // precomputed from intrinsic Z-Y'-X'' Euler angles rpy_rad.
  std::array<double, 3> fwd_robot{1.0, 0.0, 0.0};
  std::array<double, 3> left_robot{0.0, 1.0, 0.0};
  std::array<double, 3> up_robot{0.0, 0.0, 1.0};
  double hfov_rad{0.0};
  double vfov_rad{0.0};
  double sin_half_hfov{0.0};
  double cos_half_hfov{1.0};
  double sin_half_vfov{0.0};
  double cos_half_vfov{1.0};
  double tan_half_hfov{0.0};
  double tan_half_vfov{0.0};
  double width_px{kDefaultCameraWidthPx};
  double height_px{kDefaultCameraHeightPx};
  double cx_px{0.5 * kDefaultCameraWidthPx};
  double cy_px{0.5 * kDefaultCameraHeightPx};
  double fx_px{0.0};
  double fy_px{0.0};
  double max_range_m{kDefaultCameraMaxRangeM};
};

struct SyntheticTarget {
  enum class Kind : std::uint8_t { kPiece = 0, kRobot = 1, kObjective = 2 };

  Kind kind{Kind::kPiece};
  int body_id{-1};
  int site_id{-1};
  // Body subtree (> 0) ignored by occlusion rays (0 = worldbody, never
  // ignored).
  int target_ignore_body_id{-1};
  world::ObjectClass object_class{world::ObjectClass::Unknown};
  uint32_t class_id{0};
  double radius_m{0.075};
};

struct SyntheticDetectionConfig {
  uint64_t seed{1};
  bool simulate_monocular_depth{false};
  double pixel_noise_std_px{1.5};
  double depth_noise_std_m{0.05};
  double dropout_prob{0.02};
};

struct DetectionCandidate {
  double range_m{0.0};
  double cam_x_m{0.0};
  double u_true_px{0.0};
  double v_true_px{0.0};
  std::array<double, 3> target_pos{};
  std::size_t order{0};
};

// How many gateway ticks of `period_us` apart /sim/event/detections is
// written: defaults to ~20 Hz (50 ms) when `detection_hz` is omitted.
constexpr uint32_t DetectionsEveryTicks(uint32_t period_us,
                                        std::optional<double> detection_hz) {
  if (period_us == 0) return 1;
  uint64_t target_period_us = kDefaultDetectionPeriodUs;
  if (detection_hz.has_value()) {
    if (!std::isfinite(*detection_hz) || !(*detection_hz > 0.0)) return 1;
    const double raw_us = 1'000'000.0 / *detection_hz;
    if (!std::isfinite(raw_us) ||
        raw_us >= static_cast<double>(std::numeric_limits<uint64_t>::max())) {
      return std::numeric_limits<uint32_t>::max();
    }
    target_period_us = raw_us <= 1.0 ? 1 : static_cast<uint64_t>(raw_us + 0.5);
  }
  const uint64_t every =
      (target_period_us + static_cast<uint64_t>(period_us) / 2) / period_us;
  if (every == 0) return 1;
  if (every > std::numeric_limits<uint32_t>::max()) {
    return std::numeric_limits<uint32_t>::max();
  }
  return static_cast<uint32_t>(every);
}

// Parses camera mount extrinsics and pinhole intrinsics for `cam_name` from
// `[subsystems.<cam_name>.camera]` or `.mount`. Throws std::invalid_argument
// on missing or out-of-range values.
VisionCamera ParseVisionCameraConfig(const config::RobotConfig& config,
                                     const std::string& cam_name);

// Resolves configured `robot_bodies` and `objective_sites` against `plant`'s
// compiled model, throwing std::invalid_argument on unknown or invalid entries.
void CollectConfiguredDetectionTargets(
    const config::SimulationMujocoVisionConfig& vision_cfg,
    const MujocoPlant& plant, std::unordered_set<int>& out_robot_body_ids,
    std::vector<SyntheticTarget>& out_targets);

// Projects visible, unoccluded simulated targets into `cam` and writes a
// deterministic noisy `world::ObjectDetectionFrame` into `out_frame`. Zero
// heap allocation when `scratch_candidates` is pre-reserved for
// `targets.size()`.
void GenerateCameraDetections(
    const MujocoPlant& plant, const VisionCamera& cam, std::size_t camera_index,
    uint64_t tick, uint64_t sample_time_ns, uint32_t sequence_count,
    const SyntheticDetectionConfig& cfg, const GameRules* game,
    std::span<const SyntheticTarget> targets,
    std::vector<DetectionCandidate>& scratch_candidates, uint64_t& rays_cast,
    world::ObjectDetectionFrame& out_frame);

}  // namespace talos::simulation::mujoco
