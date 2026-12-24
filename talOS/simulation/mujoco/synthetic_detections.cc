#include "talOS/simulation/mujoco/synthetic_detections.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <stdexcept>

#include "talOS/configuration/config_toml.h"
#include "talOS/hardware/sim_noise.h"
#include "talOS/hardware/sim_vision_id.h"
#include "talOS/simulation/mujoco/plant_internal.h"

namespace talos::simulation::mujoco {
namespace {

constexpr double kMinDetectionRangeM = 0.05;
constexpr double kMinDetectionDepthM = 0.05;
constexpr double kBackingClearanceM = 0.02;
constexpr double kMinBboxPx = 1.0;
constexpr double kDepthRangeSlope = 0.1;
constexpr double kMinDepthM = 0.05;
constexpr double kMinDepthStdM = 1e-3;
constexpr double kBaseConfidence = 0.98;
constexpr double kConfidenceRangeDecayPerM = 0.03;
constexpr double kMinConfidence = 0.50;
constexpr double kMaxConfidence = 0.99;

std::array<double, 3> RotateByRowMajor(const mjtNum* mat,
                                       const std::array<double, 3>& vec) {
  return {
      mat[0] * vec[0] + mat[1] * vec[1] + mat[2] * vec[2],
      mat[3] * vec[0] + mat[4] * vec[1] + mat[5] * vec[2],
      mat[6] * vec[0] + mat[7] * vec[1] + mat[8] * vec[2],
  };
}

double Dot3(const std::array<double, 3>& a, const std::array<double, 3>& b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

bool AllFinite(const mjtNum* values, std::size_t count) {
  for (std::size_t i = 0; i < count; ++i) {
    if (!std::isfinite(values[i])) return false;
  }
  return true;
}

std::optional<double> ReadOptionalTomlNumber(const toml::table* table,
                                             std::string_view key,
                                             const std::string& where) {
  if (table == nullptr) return std::nullopt;
  const toml::node* node = table->get(key);
  if (node == nullptr) return std::nullopt;
  if (!node->is_number()) {
    throw std::invalid_argument(where + " must be a finite number");
  }
  const auto value = node->value<double>();
  if (!value || !std::isfinite(*value)) {
    throw std::invalid_argument(where + " must be a finite number");
  }
  return value;
}

}  // namespace

VisionCamera ParseVisionCameraConfig(const config::RobotConfig& config,
                                     const std::string& cam_name) {
  const toml::table* sub = talos::config::GetSubsystemTable(config, cam_name);
  const toml::table* cam_tbl = nullptr;
  const toml::table* mount_tbl = nullptr;
  std::string table_prefix;
  std::string cam_section;
  if (sub != nullptr) {
    cam_tbl = (*sub)["camera"].as_table();
    mount_tbl = (*sub)["mount"].as_table();
    table_prefix = "[subsystems." + cam_name + "]";
    cam_section = "[subsystems." + cam_name + ".camera] ";
  } else {
    std::string owner;
    const toml::table* entry = nullptr;
    if (const auto* subs =
            talos::config::TomlData(config)["subsystems"].as_table()) {
      for (const auto& [sub_key, sub_node] : *subs) {
        const auto* sub_tbl = sub_node.as_table();
        if (sub_tbl == nullptr) continue;
        const auto* cams_tbl = (*sub_tbl)["cameras"].as_table();
        if (cams_tbl == nullptr) continue;
        const auto* cand = (*cams_tbl)[cam_name].as_table();
        if (cand == nullptr) continue;
        if (entry != nullptr) {
          throw std::invalid_argument(
              "[simulation.mujoco.vision] cameras names '" + cam_name +
              "', which is declared under multiple subsystems: [subsystems." +
              owner + ".cameras." + cam_name + "] and [subsystems." +
              std::string(sub_key.str()) + ".cameras." + cam_name + "]");
        }
        owner = std::string(sub_key.str());
        entry = cand;
      }
    }
    if (entry == nullptr) {
      throw std::invalid_argument(
          "[simulation.mujoco.vision] cameras names '" + cam_name +
          "', which is not declared under [subsystems] or any "
          "[subsystems.<owner>.cameras]");
    }
    cam_tbl = entry;
    table_prefix = "[subsystems." + owner + ".cameras." + cam_name + "]";
    cam_section = table_prefix + " ";
  }
  const auto require_mount = [&](const char* leaf) -> double {
    const std::string cam_where = cam_section + leaf;
    const std::string mount_where =
        "[subsystems." + cam_name + ".mount] " + leaf;
    const auto cam_val = ReadOptionalTomlNumber(cam_tbl, leaf, cam_where);
    const auto mount_val = ReadOptionalTomlNumber(mount_tbl, leaf, mount_where);
    if (cam_val.has_value()) return *cam_val;
    if (mount_val.has_value()) return *mount_val;
    if (sub != nullptr) {
      throw std::invalid_argument(
          "[simulation.mujoco.vision] cameras: [subsystems." + cam_name +
          "] is missing camera." + leaf + " (or mount." + leaf + ")");
    }
    throw std::invalid_argument("[simulation.mujoco.vision] cameras: " +
                                table_prefix + " is missing " + leaf);
  };
  const auto opt_param = [&](const char* leaf) -> std::optional<double> {
    const std::string cam_where = cam_section + leaf;
    const std::string mount_where =
        "[subsystems." + cam_name + ".mount] " + leaf;
    const auto cam_val = ReadOptionalTomlNumber(cam_tbl, leaf, cam_where);
    const auto mount_val = ReadOptionalTomlNumber(mount_tbl, leaf, mount_where);
    return cam_val.has_value() ? cam_val : mount_val;
  };

  VisionCamera cam;
  cam.name = cam_name;
  cam.camera_id = hardware::sim::VisionCameraId(cam_name);
  cam.pos_m = {require_mount("x_m"), require_mount("y_m"),
               require_mount("z_m")};
  cam.rpy_rad = {require_mount("roll_rad"), require_mount("pitch_rad"),
                 require_mount("yaw_rad")};

  const auto max_range = opt_param("max_range_m");
  if (max_range.has_value() && !(*max_range > 0.0)) {
    throw std::invalid_argument(table_prefix + " max_range_m must be positive");
  }
  cam.max_range_m = max_range.value_or(kDefaultCameraMaxRangeM);

  const auto width_opt = opt_param("width");
  if (width_opt.has_value() && !(*width_opt > 0.0)) {
    throw std::invalid_argument(table_prefix + " width must be positive");
  }
  const auto height_opt = opt_param("height");
  if (height_opt.has_value() && !(*height_opt > 0.0)) {
    throw std::invalid_argument(table_prefix + " height must be positive");
  }
  cam.width_px = width_opt.value_or(kDefaultCameraWidthPx);
  cam.height_px = height_opt.value_or(kDefaultCameraHeightPx);

  const auto cx_opt = opt_param("cx");
  if (cx_opt.has_value() && !(*cx_opt >= 0.0 && *cx_opt <= cam.width_px)) {
    throw std::invalid_argument(table_prefix + " cx must be in [0, width]");
  }
  const auto cy_opt = opt_param("cy");
  if (cy_opt.has_value() && !(*cy_opt >= 0.0 && *cy_opt <= cam.height_px)) {
    throw std::invalid_argument(table_prefix + " cy must be in [0, height]");
  }
  cam.cx_px = cx_opt.value_or(0.5 * cam.width_px);
  cam.cy_px = cy_opt.value_or(0.5 * cam.height_px);

  const auto hfov_opt = opt_param("hfov_rad");
  const auto vfov_opt = opt_param("vfov_rad");
  const auto fx_opt = opt_param("fx");
  const auto fy_opt = opt_param("fy");
  if (fx_opt.has_value() && !(*fx_opt > 0.0)) {
    throw std::invalid_argument(table_prefix + " fx must be positive");
  }
  if (fy_opt.has_value() && !(*fy_opt > 0.0)) {
    throw std::invalid_argument(table_prefix + " fy must be positive");
  }
  constexpr double kMinFovRad = 0.01;
  if (hfov_opt.has_value()) {
    if (!(*hfov_opt > 0.0 && *hfov_opt < std::numbers::pi)) {
      throw std::invalid_argument(table_prefix +
                                  " hfov_rad must be in (0, pi)");
    }
    cam.hfov_rad = *hfov_opt;
  } else if (fx_opt.has_value()) {
    cam.hfov_rad = std::clamp(2.0 * std::atan(cam.width_px / (2.0 * *fx_opt)),
                              kMinFovRad, std::numbers::pi - kMinFovRad);
  } else {
    cam.hfov_rad = kDefaultCameraHfovRad;
  }
  if (vfov_opt.has_value()) {
    if (!(*vfov_opt > 0.0 && *vfov_opt < std::numbers::pi)) {
      throw std::invalid_argument(table_prefix +
                                  " vfov_rad must be in (0, pi)");
    }
    cam.vfov_rad = *vfov_opt;
  } else if (fy_opt.has_value()) {
    cam.vfov_rad = std::clamp(2.0 * std::atan(cam.height_px / (2.0 * *fy_opt)),
                              kMinFovRad, std::numbers::pi - kMinFovRad);
  } else {
    cam.vfov_rad = kDefaultCameraVfovRad;
  }
  cam.fx_px =
      fx_opt.value_or(cam.width_px / (2.0 * std::tan(0.5 * cam.hfov_rad)));
  cam.fy_px =
      fy_opt.value_or(cam.height_px / (2.0 * std::tan(0.5 * cam.vfov_rad)));
  // Precompute camera-local axes (+X forward, +Y left, +Z up) in robot frame
  // from intrinsic Z-Y'-X'' Euler angles, plus half-FOV trig for frustum
  // culling.
  const double cr = std::cos(cam.rpy_rad[0]);
  const double sr = std::sin(cam.rpy_rad[0]);
  const double cp = std::cos(cam.rpy_rad[1]);
  const double sp = std::sin(cam.rpy_rad[1]);
  const double cy = std::cos(cam.rpy_rad[2]);
  const double sy = std::sin(cam.rpy_rad[2]);
  cam.fwd_robot = {cy * cp, sy * cp, -sp};
  cam.left_robot = {cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr};
  cam.up_robot = {cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr};
  cam.sin_half_hfov = std::sin(0.5 * cam.hfov_rad);
  cam.cos_half_hfov = std::cos(0.5 * cam.hfov_rad);
  cam.sin_half_vfov = std::sin(0.5 * cam.vfov_rad);
  cam.cos_half_vfov = std::cos(0.5 * cam.vfov_rad);
  cam.tan_half_hfov = cam.sin_half_hfov / cam.cos_half_hfov;
  cam.tan_half_vfov = cam.sin_half_vfov / cam.cos_half_vfov;
  return cam;
}

void CollectConfiguredDetectionTargets(
    const config::SimulationMujocoVisionConfig& vision_cfg,
    const MujocoPlant& plant, std::unordered_set<int>& out_robot_body_ids,
    std::vector<SyntheticTarget>& out_targets) {
  const mjModel* compiled = plant.model();
  if (compiled == nullptr) return;
  for (const config::SimulationVisionRobotBody& rb : vision_cfg.robot_bodies) {
    const int body_id = mj_name2id(compiled, mjOBJ_BODY, rb.body.c_str());
    if (body_id <= 0 || body_id >= compiled->nbody) {
      throw std::invalid_argument(
          "[simulation.mujoco.vision] robot_bodies: unknown or worldbody '" +
          rb.body + "'");
    }
    if (compiled->body_rootid[body_id] == plant.robot_root_body()) {
      throw std::invalid_argument("[simulation.mujoco.vision] robot_bodies: '" +
                                  rb.body + "' belongs to the ego robot");
    }
    if (!std::isfinite(rb.radius_m) || !(rb.radius_m > 0.0)) {
      throw std::invalid_argument("[simulation.mujoco.vision] robot_bodies: '" +
                                  rb.body +
                                  "' radius_m must be finite and positive");
    }
    out_robot_body_ids.insert(body_id);
    out_targets.push_back(SyntheticTarget{
        .kind = SyntheticTarget::Kind::kRobot,
        .body_id = body_id,
        .target_ignore_body_id = body_id,
        .object_class =
            rb.object_class == config::SimulationVisionRobotClass::kBlue
                ? world::ObjectClass::RobotBlue
                : world::ObjectClass::RobotRed,
        .class_id = rb.id,
        .radius_m = rb.radius_m,
    });
  }
  for (const config::SimulationVisionObjectiveSite& os :
       vision_cfg.objective_sites) {
    const int site_id = mj_name2id(compiled, mjOBJ_SITE, os.site.c_str());
    if (site_id < 0 || site_id >= compiled->nsite) {
      throw std::invalid_argument(
          "[simulation.mujoco.vision] objective_sites: unknown site '" +
          os.site + "'");
    }
    if (!std::isfinite(os.radius_m) || !(os.radius_m > 0.0)) {
      throw std::invalid_argument(
          "[simulation.mujoco.vision] objective_sites: '" + os.site +
          "' radius_m must be finite and positive");
    }
    out_targets.push_back(SyntheticTarget{
        .kind = SyntheticTarget::Kind::kObjective,
        .site_id = site_id,
        .target_ignore_body_id = compiled->site_bodyid[site_id],
        .object_class = world::ObjectClass::FieldObjective,
        .class_id = os.id,
        .radius_m = os.radius_m,
    });
  }
}

void GenerateCameraDetections(
    const MujocoPlant& plant, const VisionCamera& cam, std::size_t camera_index,
    uint64_t tick, uint64_t sample_time_ns, uint32_t sequence_count,
    const SyntheticDetectionConfig& cfg, const GameRules* game,
    std::span<const SyntheticTarget> targets,
    std::vector<DetectionCandidate>& scratch_candidates, uint64_t& rays_cast,
    world::ObjectDetectionFrame& out_frame) {
  out_frame = world::ObjectDetectionFrame{};
  out_frame.mutate_sample_time_ns(sample_time_ns);
  out_frame.mutate_camera_id(cam.camera_id);
  out_frame.mutate_sequence_count(sequence_count);

  const mjModel* m = plant.model();
  const mjData* d = plant.data();
  const int root = plant.robot_root_body();
  if (m == nullptr || d == nullptr || root < 0 || root >= m->nbody) {
    return;
  }
  const mjtNum* root_pos = d->xpos + static_cast<std::ptrdiff_t>(3) * root;
  const mjtNum* root_mat = d->xmat + static_cast<std::ptrdiff_t>(9) * root;
  if (!AllFinite(root_pos, 3) || !AllFinite(root_mat, 9)) {
    return;
  }

  const std::array<double, 3> cam_offset =
      RotateByRowMajor(root_mat, cam.pos_m);
  const std::array<double, 3> cam_field = {
      root_pos[0] + cam_offset[0],
      root_pos[1] + cam_offset[1],
      root_pos[2] + cam_offset[2],
  };
  const std::array<double, 3> cam_fwd =
      RotateByRowMajor(root_mat, cam.fwd_robot);
  const std::array<double, 3> cam_left =
      RotateByRowMajor(root_mat, cam.left_robot);
  const std::array<double, 3> cam_up = RotateByRowMajor(root_mat, cam.up_robot);

  hardware::sim::SplitMix64 rng;
  rng.state = hardware::sim::SplitMix64::Mix(
      cfg.seed, hardware::sim::SplitMix64::Mix(
                    static_cast<uint64_t>(camera_index), tick));

  scratch_candidates.clear();
  for (std::size_t idx = 0; idx < targets.size(); ++idx) {
    const SyntheticTarget& target = targets[idx];
    const mjtNum* target_pos = nullptr;
    if (target.kind == SyntheticTarget::Kind::kObjective) {
      if (target.site_id < 0 || target.site_id >= m->nsite) continue;
      target_pos =
          d->site_xpos + static_cast<std::ptrdiff_t>(3) * target.site_id;
    } else {
      if (target.body_id <= 0 || target.body_id >= m->nbody) continue;
      if (target.kind == SyntheticTarget::Kind::kPiece) {
        if (game != nullptr && !game->InPlay(target.body_id)) continue;
        if (plant.IsBodyCarried(target.body_id)) continue;
      }
      target_pos = d->xpos + static_cast<std::ptrdiff_t>(3) * target.body_id;
    }
    if (!AllFinite(target_pos, 3)) continue;

    const std::array<double, 3> to_obj = {
        target_pos[0] - cam_field[0],
        target_pos[1] - cam_field[1],
        target_pos[2] - cam_field[2],
    };
    const double dist_sq_m2 = Dot3(to_obj, to_obj);
    const double r_true_m = std::sqrt(dist_sq_m2);
    if (!std::isfinite(r_true_m) || r_true_m <= kMinDetectionRangeM ||
        r_true_m > cam.max_range_m) {
      continue;
    }

    // Project into optical camera frame (+X forward, +Y left, +Z up).
    const double cam_x_m = Dot3(cam_fwd, to_obj);
    if (!(cam_x_m > kMinDetectionDepthM)) continue;
    const double cam_y_m = Dot3(cam_left, to_obj);
    const double cam_z_m = Dot3(cam_up, to_obj);
    if (std::fabs(cam_y_m) > cam_x_m * cam.tan_half_hfov ||
        std::fabs(cam_z_m) > cam_x_m * cam.tan_half_vfov) {
      continue;
    }

    const double u_true_px = cam.cx_px - cam.fx_px * (cam_y_m / cam_x_m);
    const double v_true_px = cam.cy_px - cam.fy_px * (cam_z_m / cam_x_m);
    if (!std::isfinite(u_true_px) || !std::isfinite(v_true_px) ||
        u_true_px < 0.0 || u_true_px > cam.width_px || v_true_px < 0.0 ||
        v_true_px > cam.height_px) {
      continue;
    }

    scratch_candidates.push_back(DetectionCandidate{
        .range_m = r_true_m,
        .cam_x_m = cam_x_m,
        .u_true_px = u_true_px,
        .v_true_px = v_true_px,
        .target_pos = {target_pos[0], target_pos[1], target_pos[2]},
        .order = idx,
    });
  }

  // Sort frustum-passing targets nearest-first BEFORE raycasting so dense
  // piles only cast rays until kMaxDetectionsPerFrame visible targets are
  // collected. Confidence decays monotonically with range_m, so (range_m,
  // order) preserves the exact nearest/highest-confidence ranking.
  std::sort(scratch_candidates.begin(), scratch_candidates.end(),
            [](const DetectionCandidate& a, const DetectionCandidate& b) {
              if (a.range_m != b.range_m) return a.range_m < b.range_m;
              return a.order < b.order;
            });

  auto* out_dets = out_frame.mutable_detections();
  std::size_t count = 0;
  for (const DetectionCandidate& cand : scratch_candidates) {
    if (count >= kMaxDetectionsPerFrame) break;
    const SyntheticTarget& target = targets[cand.order];

    ++rays_cast;
    if (!plant.IsRayClearIgnoringBody(cam_field.data(), cand.target_pos.data(),
                                      root, target.target_ignore_body_id,
                                      kBackingClearanceM)) {
      continue;
    }

    if (cfg.dropout_prob > 0.0 &&
        rng.NextUniformOpen0Closed1() <= cfg.dropout_prob) {
      continue;
    }

    const double u_noisy_px =
        cand.u_true_px + cfg.pixel_noise_std_px * rng.NextNormal();
    const double v_noisy_px =
        cand.v_true_px + cfg.pixel_noise_std_px * rng.NextNormal();
    const double bbox_w_px = std::max(
        kMinBboxPx, (2.0 * target.radius_m * cam.fx_px) / cand.cam_x_m);
    const double bbox_h_px = std::max(
        kMinBboxPx, (2.0 * target.radius_m * cam.fy_px) / cand.cam_x_m);
    const double y_ray = (cam.cx_px - u_noisy_px) / cam.fx_px;
    const double z_ray = (cam.cy_px - v_noisy_px) / cam.fy_px;
    const double bearing_yaw_rad = std::atan2(y_ray, 1.0);
    const double bearing_pitch_rad = std::atan2(z_ray, std::hypot(1.0, y_ray));

    double depth_m = 0.0;
    double depth_std_m = 0.0;
    if (cfg.simulate_monocular_depth) {
      const double sigma_m =
          cfg.depth_noise_std_m * (1.0 + kDepthRangeSlope * cand.range_m);
      depth_m = std::max(kMinDepthM, cand.range_m + sigma_m * rng.NextNormal());
      depth_std_m = std::max(kMinDepthStdM, sigma_m);
    }

    const double confidence =
        std::clamp(kBaseConfidence - kConfidenceRangeDecayPerM * cand.range_m,
                   kMinConfidence, kMaxConfidence);

    world::ObjectDetection det{};
    det.mutate_confidence_frac(static_cast<float>(confidence));
    det.mutate_u_center_px(static_cast<float>(u_noisy_px));
    det.mutate_v_center_px(static_cast<float>(v_noisy_px));
    det.mutate_bbox_width_px(static_cast<float>(bbox_w_px));
    det.mutate_bbox_height_px(static_cast<float>(bbox_h_px));
    det.mutate_bearing_yaw_rad(static_cast<float>(bearing_yaw_rad));
    det.mutate_bearing_pitch_rad(static_cast<float>(bearing_pitch_rad));
    det.mutate_depth_m(static_cast<float>(depth_m));
    det.mutate_depth_std_m(static_cast<float>(depth_std_m));
    det.mutate_class_id(target.class_id);
    det.mutate_object_class(target.object_class);
    det.mutate_has_depth(cfg.simulate_monocular_depth);
    det.mutate_has_bearing(true);
    det.mutate_valid(true);

    out_dets->Mutate(static_cast<flatbuffers::uoffset_t>(count), det);
    ++count;
  }

  out_frame.mutate_detection_count(static_cast<uint32_t>(count));
  out_frame.mutate_valid(true);
}

}  // namespace talos::simulation::mujoco
