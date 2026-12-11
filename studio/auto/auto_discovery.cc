#include "studio/auto/auto_discovery.h"

#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <initializer_list>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_actions_py_scan.h"
#include "studio/auto/auto_actions_scan.h"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_toml.h"
#include "talOS/configuration/config_parser.h"

namespace studio::auto_builder::internal {
namespace {

namespace fs = std::filesystem;
using frc::trajectory::ParseSpatialPathSpec;
using frc::trajectory::SerializeSpatialPathSpec;
using frc::trajectory::SpatialPathSpec;
using frc::trajectory::SwerveDynamicModel;
using nlohmann::json;

constexpr double kDefaultFieldLength_m = 16.5;
constexpr double kDefaultFieldWidth_m = 8.2;
constexpr double kDefaultWheelRadius_m = 0.0508;
constexpr double kDefaultBumperMargin_m = 0.14;
constexpr double kDefaultFootprintDim_m = 0.88;
constexpr double kMinQuatNorm = 1e-9;

constexpr double kDemoMass_kg = 58.5;
constexpr double kDemoMoi_kg_m2 = 6.2;
constexpr double kDemoTractionCoeff = 1.05;
constexpr double kDemoCgHeight_m = 0.28;
constexpr double kDemoDriveGearRatio = 6.12;
constexpr double kDemoStatorLimit_a = 80.0;
constexpr double kDemoSupplyLimit_a = 60.0;
constexpr double kDemoNominalVoltage_v = 12.2;
constexpr double kDemoInternalRes_ohm = 0.022;
constexpr double kDemoNonDriveCurrent_a = 18.0;
constexpr double kDemoArmTimeout_s = 0.6;
constexpr double kDemoLaunchTimeout_s = 1.2;

constexpr double kStarterSampleSpacing_m = 0.05;
constexpr double kStarterCorridor_m = 0.35;
constexpr double kStarterMaxSpeed_mps = 3.5;
constexpr double kStarterMaxAccel_mps2 = 3.5;
constexpr double kStarterStartX_m = 2.0;
constexpr double kStarterMidX_m = 5.5;
constexpr double kStarterEndX_m = 7.5;
constexpr double kStarterMidYOffset_m = 1.2;
constexpr double kStarterEdgeMarginY_m = 1.5;
constexpr double kStarterMidYaw_rad = 0.25;
constexpr double kStarterStartTangentStrength = 1.2;

constexpr std::size_t kMaxAprilTagFileBytes = std::size_t{4} << 20;
constexpr std::size_t kSha256HexLen = 64;
constexpr std::size_t kBundleStdoutCapBytes = 1024;
constexpr std::size_t kPipeReadBufBytes = 256;
constexpr int kExecFailedExitCode = 127;

SpatialPathSpec BuildDemoCycleSpec() {
  SpatialPathSpec spec;
  spec.name = "center_cycle";
  spec.sample_spacing_m = 0.1;
  spec.default_corridor_m = 0.42;
  spec.default_max_speed_mps = 3.2;
  spec.default_max_accel_mps2 = 3.0;
  spec.waypoints = {
      {1.8, 4.1, 0.0, std::nullopt, 0.55, 1.5, true, 0.35, std::nullopt},
      {4.8, 6.1, 0.15, std::nullopt, 0.18, 1.6, false, std::nullopt,
       std::nullopt},
      {8.6, 6.2, 0.0, std::nullopt, -0.35, 1.6, true, 0.45, std::nullopt},
      {11.4, 3.9, -1.8, std::nullopt, -1.85, 1.6, false, std::nullopt,
       std::nullopt},
      {7.4, 1.9, std::numbers::pi, std::nullopt, 2.95, 1.7, false, std::nullopt,
       std::nullopt},
      {2.1, 2.2, std::numbers::pi, std::nullopt, std::numbers::pi, 1.4, true,
       0.40, std::nullopt},
  };
  spec.zones = {
      {"pickup_approach", 5.5, 8.2, 2.2, std::nullopt, 0.28},
  };
  spec.obstacles = {
      {6.1, 4.1, 0.48, "center_pillar"},
      {9.0, 4.1, 0.42, "mid_barrier"},
  };
  spec.events = {
      {"intake_deploy", 2.2, "intake_on"},
      {"arm_stage", 7.4, "arm_ready"},
      {"score_release", 17.5, "launch_piece"},
  };
  return spec;
}

SpatialPathSpec BuildDemoSprintSpec() {
  SpatialPathSpec spec;
  spec.name = "side_sprint";
  spec.sample_spacing_m = 0.1;
  spec.default_corridor_m = 0.40;
  spec.default_max_speed_mps = 4.8;
  spec.default_max_accel_mps2 = 6.0;
  spec.waypoints = {
      {1.7, 6.6, 0.0, std::nullopt, 0.0, 1.3, true, 0.15, std::nullopt},
      {5.8, 6.8, 0.0, std::nullopt, -0.1, 1.2, false, std::nullopt,
       std::nullopt},
      {6.7, 5.2, -1.4, std::nullopt, -1.6, 0.85, false, std::nullopt,
       std::nullopt},
      {4.4, 4.7, std::numbers::pi, std::nullopt, std::numbers::pi, 1.1, true,
       0.30, std::nullopt},
  };
  spec.obstacles = {
      {5.6, 5.6, 0.42, "center_pillar"},
  };
  spec.events = {
      {"intake_open", 2.2, "intake_on"},
      {"launch_now", 7.4, "launch_piece"},
  };
  return spec;
}

fs::path DiscoverConfigPath(const fs::path& robot_dir,
                            const fs::path& explicit_config) {
  if (!explicit_config.empty()) return explicit_config;
  const fs::path candidates[] = {
      robot_dir / "main_processor" / "configuration" / "robot.toml",
      robot_dir / "configuration" / "robot.toml",
      robot_dir / "robot.toml",
  };
  std::error_code ec;
  for (const fs::path& candidate : candidates) {
    if (fs::is_regular_file(candidate, ec)) return candidate;
  }
  throw std::runtime_error("cannot find robot.toml under --robot-dir " +
                           robot_dir.string() +
                           " (checked main_processor/configuration/robot.toml, "
                           "configuration/robot.toml, robot.toml)");
}

std::string DefaultModuleName(std::size_t idx, double x_m, double y_m) {
  if (x_m >= 0.0 && y_m >= 0.0) return "front_left";
  if (x_m >= 0.0 && y_m < 0.0) return "front_right";
  if (x_m < 0.0 && y_m >= 0.0) return "rear_left";
  if (x_m < 0.0 && y_m < 0.0) return "rear_right";
  return "module_" + std::to_string(idx);
}

std::string CleanModuleNameFromDrive(std::string_view drive_name) {
  constexpr std::string_view kDriveSuffix = "_drive";
  if (drive_name.size() > kDriveSuffix.size() &&
      drive_name.ends_with(kDriveSuffix)) {
    return std::string(
        drive_name.substr(0, drive_name.size() - kDriveSuffix.size()));
  }
  return std::string(drive_name);
}

RobotFootprint ComputeRobotFootprint(
    const SwerveDynamicModel& dynamics,
    const std::vector<talos::config::SimulationSwerveModule>& sim_modules,
    const toml::table* chassis_tbl) {
  RobotFootprint fp;
  const std::size_t count =
      std::min(dynamics.module_count, SwerveDynamicModel::kMaxModules);
  double max_abs_x = 0.0;
  double max_abs_y = 0.0;
  fp.modules.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    const double mx = dynamics.modules[i].x_m;
    const double my = dynamics.modules[i].y_m;
    std::string mname =
        (i < sim_modules.size() && !sim_modules[i].drive.empty())
            ? CleanModuleNameFromDrive(sim_modules[i].drive)
            : DefaultModuleName(i, mx, my);
    fp.modules.push_back({std::move(mname), mx, my});
    max_abs_x = std::max(max_abs_x, std::abs(mx));
    max_abs_y = std::max(max_abs_y, std::abs(my));
  }
  if (count > 0) {
    fp.length_m = 2.0 * (max_abs_x + kDefaultBumperMargin_m);
    fp.width_m = 2.0 * (max_abs_y + kDefaultBumperMargin_m);
  } else {
    fp.length_m = kDefaultFootprintDim_m;
    fp.width_m = kDefaultFootprintDim_m;
  }
  if (chassis_tbl != nullptr) {
    if (const auto len = (*chassis_tbl)["length_m"].value<double>();
        len && std::isfinite(*len) && *len > 0.0) {
      fp.length_m = *len;
    }
    if (const auto wid = (*chassis_tbl)["width_m"].value<double>();
        wid && std::isfinite(*wid) && *wid > 0.0) {
      fp.width_m = *wid;
    }
  }
  return fp;
}

std::optional<double> JsonFiniteNumber(const json& obj, const char* key,
                                       const char* alt_key = nullptr) {
  auto it = obj.find(key);
  if (it == obj.end() && alt_key != nullptr) it = obj.find(alt_key);
  if (it == obj.end() || !it->is_number()) return std::nullopt;
  const double v = it->get<double>();
  return std::isfinite(v) ? std::optional<double>(v) : std::nullopt;
}

std::optional<fs::path> FindVisionLayoutPath(
    const talos::config::RobotConfig& cfg, const fs::path& config_dir,
    const std::map<std::string, fs::path>& subsystem_files) {
  if (cfg.simulation.mujoco && cfg.simulation.mujoco->vision &&
      !cfg.simulation.mujoco->vision->field_layout.empty()) {
    return fs::path(cfg.simulation.mujoco->vision->field_layout);
  }
  auto extract =
      [](const toml::table* tbl, const fs::path& base_dir,
         std::initializer_list<const char*> keys) -> std::optional<fs::path> {
    if (tbl == nullptr) return std::nullopt;
    for (const char* key : keys) {
      if (const auto val = (*tbl)[key].value<std::string>();
          val && !val->empty()) {
        fs::path p(*val);
        return p.is_absolute() ? p : (base_dir / p).lexically_normal();
      }
    }
    return std::nullopt;
  };
  auto base_for = [&](const std::string& sub) {
    const auto it = subsystem_files.find(sub);
    return it != subsystem_files.end() ? it->second.parent_path() : config_dir;
  };
  if (auto p = extract(cfg.toml_data["vision"].as_table(), config_dir,
                       {"field_layout", "apriltag_layout", "layout"})) {
    return p;
  }
  if (auto p = extract(cfg.GetSubsystemTable("vision"), base_for("vision"),
                       {"field_layout", "apriltag_layout", "layout"})) {
    return p;
  }
  if (const auto* subs_tbl = cfg.toml_data["subsystems"].as_table()) {
    for (const auto& [sname, sval] : *subs_tbl) {
      if (auto p = extract(sval.as_table(), base_for(std::string(sname.str())),
                           {"field_layout", "apriltag_layout"})) {
        return p;
      }
    }
  }
  return std::nullopt;
}

void PopulateDynamicsFromConfig(const talos::config::RobotConfig& cfg,
                                WorkspaceState& state) {
  auto apply_pos = [](const toml::table& tbl, const char* key, double& dst) {
    if (const auto v = tbl[key].value<double>();
        v && std::isfinite(*v) && *v > 0.0) {
      dst = *v;
    }
  };
  state.dynamics = SwerveDynamicModel{};
  state.motor_type = "kraken_x60";
  state.auto_max_linear_mps = std::nullopt;
  state.auto_max_angular_radps = std::nullopt;
  state.autonomous_period_s = kDefaultAutonomousPeriodS;
  if (const auto& ch = cfg.simulation.chassis) {
    if (ch->mass_kg > 0.0) state.dynamics.mass_kg = ch->mass_kg;
    if (ch->moment_of_inertia_kg_m2 && *ch->moment_of_inertia_kg_m2 > 0.0) {
      state.dynamics.moment_of_inertia_kg_m2 = *ch->moment_of_inertia_kg_m2;
    }
    if (ch->traction_coefficient && *ch->traction_coefficient > 0.0) {
      state.dynamics.traction_coefficient = *ch->traction_coefficient;
    }
    if (ch->cg_height_m >= 0.0) state.dynamics.cg_height_m = ch->cg_height_m;
  }
  if (const auto& bat = cfg.simulation.battery) {
    state.dynamics.battery.nominal_voltage_v = bat->nominal_voltage_v;
    state.dynamics.battery.internal_resistance_ohm =
        bat->internal_resistance_ohm;
    state.dynamics.battery.base_current_a = bat->base_current_a;
    state.dynamics.battery.brownout_voltage_v = bat->brownout_voltage_v;
  }
  const double wheel_r = cfg.simulation.wheel_radius_m > 0.0
                             ? cfg.simulation.wheel_radius_m
                             : kDefaultWheelRadius_m;
  if (!cfg.simulation.swerve_modules.empty() &&
      cfg.simulation.swerve_modules.size() <= SwerveDynamicModel::kMaxModules) {
    state.dynamics.module_count = cfg.simulation.swerve_modules.size();
    for (std::size_t i = 0; i < cfg.simulation.swerve_modules.size(); ++i) {
      state.dynamics.modules[i] = {cfg.simulation.swerve_modules[i].x_m,
                                   cfg.simulation.swerve_modules[i].y_m,
                                   wheel_r};
    }
  } else {
    for (auto& m : state.dynamics.modules) m.wheel_radius_m = wheel_r;
  }
  if (const auto* dt = cfg.GetSubsystemTable("drivetrain")) {
    apply_pos(*dt, "max_steer_radps", state.dynamics.max_steer_radps);
    if (const auto* motors = (*dt)["motors"].as_table()) {
      const toml::table* primary_drive = nullptr;
      std::optional<double> min_max_wheel_rps;
      for (const auto& [mname, mval] : *motors) {
        if (mname.str().find("drive") == std::string_view::npos) continue;
        const auto* mt = mval.as_table();
        if (mt == nullptr) continue;
        if (primary_drive == nullptr) primary_drive = mt;
        if (state.motor_type == "kraken_x60") {
          if (const auto mtype = (*mt)["motor_type"].value<std::string_view>();
              mtype && (*mtype == "kraken_x44" || *mtype == "falcon_500")) {
            state.motor_type = std::string(*mtype);
          }
        }
        if (const auto rps = (*mt)["max_velocity_rps"].value<double>();
            rps && std::isfinite(*rps) && *rps > 0.0) {
          min_max_wheel_rps =
              min_max_wheel_rps ? std::min(*min_max_wheel_rps, *rps) : *rps;
        }
      }
      if (state.motor_type == "kraken_x44") {
        state.dynamics.drive_motor =
            frc::trajectory::DriveMotorSpec::KrakenX44();
      } else if (state.motor_type == "falcon_500") {
        state.dynamics.drive_motor =
            frc::trajectory::DriveMotorSpec::Falcon500();
      } else {
        state.dynamics.drive_motor =
            frc::trajectory::DriveMotorSpec::KrakenX60();
      }
      if (primary_drive != nullptr) {
        apply_pos(*primary_drive, "sensor_to_mechanism_ratio",
                  state.dynamics.drive_motor.gear_ratio);
        apply_pos(*primary_drive, "stator_limit_a",
                  state.dynamics.drive_motor.stator_limit_a);
        apply_pos(*primary_drive, "supply_limit_a",
                  state.dynamics.drive_motor.supply_limit_a);
        apply_pos(*primary_drive, "max_voltage",
                  state.dynamics.drive_motor.max_voltage_v);
      }
      if (min_max_wheel_rps) {
        state.dynamics.drive_motor.max_wheel_rps = *min_max_wheel_rps;
      }
    }
  }
  if (const auto* auto_tbl = cfg.GetSubsystemTable("autonomous")) {
    if (const auto v = (*auto_tbl)["max_linear_mps"].value<double>();
        v && std::isfinite(*v) && *v > 0.0) {
      state.auto_max_linear_mps = v;
    }
    if (const auto w = (*auto_tbl)["max_angular_radps"].value<double>();
        w && std::isfinite(*w) && *w > 0.0) {
      state.auto_max_angular_radps = w;
    }
    if (const auto period_node = (*auto_tbl)["autonomous_period_us"]) {
      std::optional<double> period_us;
      if (const auto us_i = period_node.value<std::int64_t>()) {
        period_us = static_cast<double>(*us_i);
      } else if (const auto us_d = period_node.value<double>()) {
        period_us = us_d;
      }
      if (period_us) {
        const double period_s = *period_us / kUsPerS;
        if (std::isfinite(period_s) && period_s > 0.0 &&
            period_s <= kMaxAutonomousPeriodS) {
          state.autonomous_period_s = period_s;
        } else {
          state.load_warnings.push_back(
              "autonomous_period_us must be in (0, 120] s; using 15.00 s");
        }
      } else {
        state.load_warnings.push_back(
            "autonomous_period_us must be numeric; using 15.00 s");
      }
    }
  }
  state.non_drive_current_a =
      state.dynamics.battery.total_non_drive_current_a();
  state.dynamics.Validate();
}

}  // namespace

void RebuildKnownTrajectories(WorkspaceState& state) {
  state.known_trajectories = state.config_trajectories;
  for (const LoadedPath& lp : state.paths) {
    state.known_trajectories.insert(lp.name);
  }
}

fs::path ResolveTrajectoryEntryPath(const fs::path& abs_toml,
                                    std::string_view raw_path) {
  const fs::path base = abs_toml.parent_path();
  const fs::path rel{std::string(raw_path)};
  return (rel.is_absolute() || base.empty() ? rel : (base / rel))
      .lexically_normal();
}

bool SameNormalizedPath(const fs::path& a, const fs::path& b) {
  const fs::path norm_a = a.lexically_normal();
  const fs::path norm_b = b.lexically_normal();
  if (norm_a == norm_b) return true;
  std::error_code ec_a;
  std::error_code ec_b;
  const fs::path canon_a = fs::weakly_canonical(norm_a, ec_a);
  const fs::path canon_b = fs::weakly_canonical(norm_b, ec_b);
  return !ec_a && !ec_b && canon_a == canon_b;
}

std::string RelativePathFromToml(const fs::path& abs_toml,
                                 const fs::path& abs_target) {
  return abs_target.lexically_relative(abs_toml.parent_path()).generic_string();
}

void ApplyTrajectoriesPatchToState(WorkspaceState& state,
                                   const fs::path& abs_toml,
                                   const TrajectoriesPatch& patch) {
  std::vector<fs::path> old_paths;
  std::vector<fs::path> new_paths;

  for (const std::string& key : patch.remove_keys) {
    if (patch.set_entries.contains(key)) continue;
    if (const auto it = state.config_trajectory_files.find(key);
        it != state.config_trajectory_files.end()) {
      old_paths.push_back(it->second);
      state.config_trajectory_files.erase(it);
    }
    state.config_trajectories.erase(key);
  }

  for (const auto& [key, raw_rel] : patch.set_entries) {
    if (const auto it = state.config_trajectory_files.find(key);
        it != state.config_trajectory_files.end()) {
      old_paths.push_back(it->second);
    }
    const fs::path resolved = ResolveTrajectoryEntryPath(abs_toml, raw_rel);
    state.config_trajectories.insert(key);
    state.config_trajectory_files[key] = resolved;
    new_paths.push_back(resolved);
  }

  for (const fs::path& old_p : old_paths) {
    bool still_referenced = false;
    for (const auto& [_, active_p] : state.config_trajectory_files) {
      if (SameNormalizedPath(old_p, active_p)) {
        still_referenced = true;
        break;
      }
    }
    if (!still_referenced) {
      state.config_files.erase(
          std::remove_if(state.config_files.begin(), state.config_files.end(),
                         [&](const fs::path& cf) {
                           return SameNormalizedPath(cf, old_p);
                         }),
          state.config_files.end());
    }
  }

  std::error_code ec;
  for (const fs::path& new_p : new_paths) {
    const fs::path norm = fs::absolute(new_p, ec).lexically_normal();
    if (ec || !fs::is_regular_file(norm, ec)) continue;
    const bool already = std::any_of(
        state.config_files.begin(), state.config_files.end(),
        [&](const fs::path& cf) { return SameNormalizedPath(cf, norm); });
    if (!already) state.config_files.push_back(norm);
  }
  std::sort(state.config_files.begin(), state.config_files.end());
  RebuildKnownTrajectories(state);
}

void LoadAprilTagsFile(const fs::path& layout_path,
                       std::vector<LoadedAprilTag>& out_tags,
                       std::vector<std::string>& warnings) {
  std::string read_err;
  const auto text =
      ReadRegularFileBounded(layout_path, kMaxAprilTagFileBytes, read_err);
  if (!text) {
    warnings.push_back("AprilTag layout " + layout_path.filename().string() +
                       ": " + read_err);
    return;
  }
  const json doc = json::parse(text->begin(), text->end(), nullptr,
                               /*allow_exceptions=*/false);
  if (doc.is_discarded() || !doc.is_object()) {
    warnings.push_back("AprilTag layout " + layout_path.filename().string() +
                       ": invalid JSON");
    return;
  }
  const json* arr = nullptr;
  if (const auto it = doc.find("tags"); it != doc.end() && it->is_array()) {
    arr = &(*it);
  } else if (const auto fit = doc.find("field-tags");
             fit != doc.end() && fit->is_array()) {
    arr = &(*fit);
  }
  if (arr == nullptr) {
    warnings.push_back("AprilTag layout " + layout_path.filename().string() +
                       ": missing 'tags' array");
    return;
  }

  std::set<int> seen_ids;
  for (const json& item : *arr) {
    if (!item.is_object()) continue;
    auto id_it = item.find("ID");
    if (id_it == item.end()) id_it = item.find("id");
    if (id_it == item.end() || !id_it->is_number_integer()) continue;
    const int tag_id = id_it->get<int>();
    if (tag_id < 0 || !seen_ids.insert(tag_id).second) continue;

    if (const auto pose_it = item.find("pose");
        pose_it != item.end() && pose_it->is_object()) {
      const auto tr_it = pose_it->find("translation");
      const auto rot_it = pose_it->find("rotation");
      if (tr_it == pose_it->end() || !tr_it->is_object() ||
          rot_it == pose_it->end() || !rot_it->is_object()) {
        continue;
      }
      const auto q_it = rot_it->find("quaternion");
      if (q_it == rot_it->end() || !q_it->is_object()) continue;
      const auto tx = JsonFiniteNumber(*tr_it, "x");
      const auto ty = JsonFiniteNumber(*tr_it, "y");
      const auto tz = JsonFiniteNumber(*tr_it, "z");
      const auto qw = JsonFiniteNumber(*q_it, "W", "w");
      const auto qx = JsonFiniteNumber(*q_it, "X", "x");
      const auto qy = JsonFiniteNumber(*q_it, "Y", "y");
      const auto qz = JsonFiniteNumber(*q_it, "Z", "z");
      if (!tx || !ty || !tz || !qw || !qx || !qy || !qz) continue;
      const double norm = std::sqrt((*qw) * (*qw) + (*qx) * (*qx) +
                                    (*qy) * (*qy) + (*qz) * (*qz));
      if (!(std::isfinite(norm) && norm > kMinQuatNorm)) continue;
      const double w = *qw / norm;
      const double x = *qx / norm;
      const double y = *qy / norm;
      const double z = *qz / norm;
      const double yaw =
          std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
      if (!std::isfinite(yaw)) continue;
      out_tags.push_back({tag_id, *tx, *ty, *tz, yaw});
    } else {
      const auto tx = JsonFiniteNumber(item, "x_m", "x");
      const auto ty = JsonFiniteNumber(item, "y_m", "y");
      const auto tz = JsonFiniteNumber(item, "z_m", "z");
      const auto yaw = JsonFiniteNumber(item, "yaw_rad");
      if (!tx || !ty || !yaw) continue;
      out_tags.push_back({tag_id, *tx, *ty, tz.value_or(0.0), *yaw});
    }
  }
  std::sort(out_tags.begin(), out_tags.end(),
            [](const LoadedAprilTag& a, const LoadedAprilTag& b) {
              return a.id < b.id;
            });
}

void InitDemoWorkspace(WorkspaceState& state) {
  state.demo = true;
  state.robot_dir = "demo://offline-workspace";
  state.config_path = "demo://configuration/robot.toml";
  state.config_sha256.clear();
  state.field = {kDefaultFieldLength_m, kDefaultFieldWidth_m};

  state.dynamics = SwerveDynamicModel{};
  state.motor_type = "kraken_x60";
  state.auto_max_linear_mps = std::nullopt;
  state.auto_max_angular_radps = std::nullopt;
  state.autonomous_period_s = kDefaultAutonomousPeriodS;
  state.dynamics.mass_kg = kDemoMass_kg;
  state.dynamics.moment_of_inertia_kg_m2 = kDemoMoi_kg_m2;
  state.dynamics.traction_coefficient = kDemoTractionCoeff;
  state.dynamics.cg_height_m = kDemoCgHeight_m;
  state.dynamics.drive_motor.gear_ratio = kDemoDriveGearRatio;
  state.dynamics.drive_motor.stator_limit_a = kDemoStatorLimit_a;
  state.dynamics.drive_motor.supply_limit_a = kDemoSupplyLimit_a;
  state.dynamics.battery.nominal_voltage_v = kDemoNominalVoltage_v;
  state.dynamics.battery.internal_resistance_ohm = kDemoInternalRes_ohm;
  state.dynamics.battery.non_drive_current_a = kDemoNonDriveCurrent_a;
  state.non_drive_current_a = kDemoNonDriveCurrent_a;
  state.dynamics.Validate();
  state.robot_footprint = ComputeRobotFootprint(state.dynamics, {}, nullptr);
  state.subsystems = {"arm", "autonomous", "drivetrain", "intake", "launcher"};

  const SpatialPathSpec cycle = BuildDemoCycleSpec();
  const SpatialPathSpec sprint = BuildDemoSprintSpec();
  const std::string cycle_json = SerializeSpatialPathSpec(cycle);
  const std::string sprint_json = SerializeSpatialPathSpec(sprint);
  state.paths = {
      {cycle.name, "trajectories/center_cycle.path.json", Sha256Hex(cycle_json),
       cycle_json, cycle},
      {sprint.name, "trajectories/side_sprint.path.json",
       Sha256Hex(sprint_json), sprint_json, sprint},
  };
  state.config_trajectories = {cycle.name, sprint.name};
  RebuildKnownTrajectories(state);

  state.routines = {
      {"center_two_cycle",
       {"start intake_on", "mpcc center_cycle", "do launch_piece",
        "stop intake_on"},
       true,
       1.8,
       4.1,
       0.0},
      {"side_fast_lane",
       {"mpcc side_sprint", "wait 0.25", "do launch_piece"},
       true,
       1.7,
       6.6,
       0.0},
  };
  state.poses = {
      {"start_center", 1.8, 4.1, 0.0},
      {"start_north", 1.7, 6.6, 0.0},
      {"pickup_north", 8.6, 6.2, 0.0},
      {"score_south", 2.1, 2.2, std::numbers::pi},
  };
  state.actions = {
      {"intake_on",
       ActionKind::kToml,
       "intake",
       "auto",
       "Run intake roller at capture speed",
       std::nullopt,
       {},
       false,
       {},
       0},
      {"intake_off",
       ActionKind::kToml,
       "intake",
       "auto",
       "Coast intake roller to neutral",
       std::nullopt,
       {},
       false,
       {},
       0},
      {"arm_ready",
       ActionKind::kToml,
       "arm",
       "auto",
       "Move arm to launch elevation",
       kDemoArmTimeout_s,
       {},
       false,
       {},
       0},
      {"launch_piece",
       ActionKind::kCpp,
       "launcher",
       "auto",
       "Spin flywheel and feed piece",
       kDemoLaunchTimeout_s,
       {},
       false,
       {},
       0},
  };

  state.autonomous_toml_path = "subsystems/autonomous.toml";
  state.autonomous_toml_text =
      "# Demo autonomous routine table.\n"
      "# Comments are preserved verbatim in unified diffs.\n\n"
      "[subsystem]\n"
      "name = \"autonomous\"\n"
      "default_routine = \"center_two_cycle\"\n"
      "routines = [\"center_two_cycle\", \"side_fast_lane\"]\n\n"
      "[subsystem.routine.center_two_cycle]\n"
      "start_x_m = 1.800\n"
      "start_y_m = 4.100\n"
      "start_yaw_rad = 0.0000\n"
      "steps = [\n"
      "  \"start intake_on\",\n"
      "  \"mpcc center_cycle\",\n"
      "  \"do launch_piece\",\n"
      "  \"stop intake_on\",\n"
      "]\n\n"
      "[subsystem.routine.side_fast_lane]\n"
      "start_x_m = 1.700\n"
      "start_y_m = 6.600\n"
      "start_yaw_rad = 0.0000\n"
      "steps = [\n"
      "  \"mpcc side_sprint\",\n"
      "  \"wait 0.25\",\n"
      "  \"do launch_piece\",\n"
      "]\n";
  state.autonomous_toml_sha256 = Sha256Hex(state.autonomous_toml_text);
}

void LoadDiskWorkspace(WorkspaceState& state) {
  std::error_code ec;
  const fs::path abs_explicit_config =
      state.options.config_path.empty()
          ? fs::path{}
          : fs::absolute(state.options.config_path, ec).lexically_normal();
  state.robot_dir =
      state.options.robot_dir.empty()
          ? abs_explicit_config.parent_path()
          : fs::absolute(state.options.robot_dir, ec).lexically_normal();
  state.config_path =
      fs::absolute(DiscoverConfigPath(state.robot_dir, abs_explicit_config), ec)
          .lexically_normal();
  state.config_dir = state.config_path.parent_path();
  state.trajectories_dir = state.config_dir / "trajectories";

  std::set<fs::path> tracked_files;
  std::map<std::string, fs::path> subsystem_files;
  auto read_cb = [&](const std::string& path) {
    const fs::path norm = fs::absolute(path, ec).lexically_normal();
    if (!ec && norm != state.config_path) tracked_files.insert(norm);
    auto doc = talos::config::detail::ParseTomlFile(path);
    if (auto sub = doc["subsystem"]["name"].value<std::string>()) {
      subsystem_files.try_emplace(*sub, norm);
    }
    return doc;
  };
  auto data_cb = [&](const std::string& path, const std::string& /*label*/) {
    const fs::path norm = fs::absolute(path, ec).lexically_normal();
    if (!ec && fs::is_regular_file(norm, ec)) tracked_files.insert(norm);
  };

  toml::table resolved = talos::config::ResolveRobotConfig(
      state.config_path.string(), read_cb, data_cb);
  talos::config::RobotConfig cfg = talos::config::ParseRobotConfigTable(
      std::move(resolved), /*validate_hardware=*/false);
  state.config_files.assign(tracked_files.begin(), tracked_files.end());

  std::set<std::string> sub_names;
  for (const auto& [sname, _] : cfg.subsystems) sub_names.insert(sname);
  if (const auto* subs_tbl = cfg.toml_data["subsystems"].as_table()) {
    for (const auto& [sname, _] : *subs_tbl) {
      sub_names.insert(std::string(sname.str()));
    }
  }
  state.subsystems.assign(sub_names.begin(), sub_names.end());

  if (cfg.field) state.field = {cfg.field->length_m, cfg.field->width_m};
  PopulateDynamicsFromConfig(cfg, state);

  const toml::table* chassis_tbl = nullptr;
  if (const auto* sim_tbl = cfg.toml_data["simulation"].as_table()) {
    chassis_tbl = (*sim_tbl)["chassis"].as_table();
  }
  state.robot_footprint = ComputeRobotFootprint(
      state.dynamics, cfg.simulation.swerve_modules, chassis_tbl);

  if (const auto it = subsystem_files.find("autonomous");
      it != subsystem_files.end()) {
    const fs::path rel = it->second.lexically_relative(state.config_dir);
    state.autonomous_toml_path = rel.generic_string();
    state.autonomous_toml_text = ReadWholeFile(it->second);
    state.autonomous_toml_sha256 = Sha256Hex(state.autonomous_toml_text);
  }
  if (const auto it = cfg.trajectories.find("autonomous");
      it != cfg.trajectories.end()) {
    for (const auto& [tname, tpath] : it->second) {
      state.config_trajectories.insert(tname);
      state.config_trajectory_files.emplace(tname, fs::path(tpath));
    }
  }
  if (const auto* auto_tbl = cfg.GetSubsystemTable("autonomous")) {
    ParseAutonomousPoses(*auto_tbl, state.poses);
    ParseAutonomousActions(*auto_tbl, state.actions);
    ParseAutonomousRoutines(*auto_tbl, state.routines);
  }

  std::set<fs::path> manifest_seen;
  for (const fs::path& mp : {state.config_dir / "auto_actions.json",
                             state.robot_dir / "auto_actions.json"}) {
    const fs::path norm = mp.lexically_normal();
    if (manifest_seen.insert(norm).second) {
      DiscoverActionManifest(norm, state.actions, state.load_warnings);
    }
  }
  fs::path action_scan_root = state.robot_dir;
  if (state.options.robot_dir.empty() &&
      state.config_dir.filename() == "configuration") {
    const fs::path parent = state.config_dir.parent_path();
    if (parent.filename() == "main_processor") {
      action_scan_root = parent.parent_path();
    } else {
      action_scan_root = parent;
    }
  }
  DiscoverCppActions(action_scan_root, state.actions, state.load_warnings);
  std::vector<std::string> py_node_targets;
  if (const auto* subs_tbl = cfg.toml_data["subsystems"].as_table()) {
    for (const auto& [_, sval] : *subs_tbl) {
      if (const auto* stbl = sval.as_table()) {
        if (const auto node = (*stbl)["node"].value<std::string>();
            node && !node->empty()) {
          py_node_targets.push_back(*node);
        }
      }
    }
  }
  DiscoverPythonActions(action_scan_root, py_node_targets, state.actions,
                        state.load_warnings);

  if (const auto layout_path =
          FindVisionLayoutPath(cfg, state.config_dir, subsystem_files)) {
    LoadAprilTagsFile(*layout_path, state.apriltags, state.load_warnings);
  }

  if (fs::is_directory(state.trajectories_dir, ec)) {
    std::vector<fs::path> found;
    for (const auto& entry :
         fs::directory_iterator(state.trajectories_dir, ec)) {
      const std::string fname = entry.path().filename().string();
      if (!fname.ends_with(".path.json")) continue;
      if (entry.is_symlink(ec)) {
        state.load_warnings.push_back("trajectories/" + fname +
                                      ": skipped symlink");
        continue;
      }
      if (!entry.is_regular_file(ec)) continue;
      found.push_back(entry.path());
    }
    std::sort(found.begin(), found.end());
    for (const fs::path& p : found) {
      const std::string text = ReadWholeFile(p);
      const auto parsed = ParseSpatialPathSpec(text, p.filename().string());
      if (!parsed.ok()) {
        state.load_warnings.push_back(parsed.error);
        continue;
      }
      SpatialPathSpec spec = parsed.spec;
      if (spec.name.empty()) {
        std::string stem = p.filename().string();
        constexpr std::string_view kSuffix = ".path.json";
        if (stem.ends_with(kSuffix)) stem.erase(stem.size() - kSuffix.size());
        spec.name = stem;
      }
      const std::string rel =
          p.lexically_relative(state.config_dir).generic_string();
      const std::string canonical = SerializeSpatialPathSpec(spec);
      const std::string disk_sha = Sha256Hex(text);
      state.path_disk_sha256[rel] = disk_sha;
      state.paths.push_back(
          {spec.name, rel, disk_sha, canonical, std::move(spec)});
    }
  }

  if (state.paths.empty()) {
    SpatialPathSpec starter;
    starter.name = "auto_path";
    starter.sample_spacing_m = kStarterSampleSpacing_m;
    starter.default_corridor_m = kStarterCorridor_m;
    starter.default_max_speed_mps = kStarterMaxSpeed_mps;
    starter.default_max_accel_mps2 = kStarterMaxAccel_mps2;
    const double mid_y = state.field.width_m * 0.5;
    starter.waypoints = {
        {kStarterStartX_m, mid_y, 0.0, std::nullopt, 0.0,
         kStarterStartTangentStrength, true, 0.0, std::nullopt},
        {std::min(state.field.length_m - kStarterStartX_m, kStarterMidX_m),
         std::min(state.field.width_m - kStarterEdgeMarginY_m,
                  mid_y + kStarterMidYOffset_m),
         kStarterMidYaw_rad, std::nullopt, std::nullopt, std::nullopt, false,
         std::nullopt, std::nullopt},
        {std::min(state.field.length_m - kStarterStartX_m, kStarterEndX_m),
         mid_y, 0.0, std::nullopt, std::nullopt, std::nullopt, true, 0.0,
         std::nullopt},
    };
    const std::string canon = SerializeSpatialPathSpec(starter);
    state.paths.push_back({starter.name, "trajectories/auto_path.path.json",
                           Sha256Hex(canon), canon, std::move(starter)});
  }

  RebuildKnownTrajectories(state);
  if (state.routines.empty()) {
    state.routines.push_back({"default_auto",
                              {"mpcc " + state.paths.front().name},
                              false,
                              0.0,
                              0.0,
                              0.0});
  }
  state.config_sha256 = ComputeConfigSha256(state);
}

bool ReloadWorkspace(WorkspaceState& state, std::string& out_error) {
  WorkspaceState next;
  next.options = state.options;
  next.demo = state.demo;
  next.save_seq = state.save_seq;
  try {
    if (next.demo) {
      InitDemoWorkspace(next);
    } else {
      LoadDiskWorkspace(next);
    }
  } catch (const std::exception& e) {
    out_error = e.what();
    return false;
  }
  state = std::move(next);
  return true;
}

std::string ComputeConfigSha256(const WorkspaceState& state) {
  if (state.demo || state.config_path.empty() ||
      state.options.bundle_builder_path.empty()) {
    return {};
  }
  std::error_code ec;
  if (!fs::is_regular_file(state.options.bundle_builder_path, ec)) return {};

  std::vector<std::string> argv_storage;
  argv_storage.push_back(state.options.bundle_builder_path.string());
  argv_storage.push_back("--config-sha256");
  argv_storage.push_back("--config");
  argv_storage.push_back(state.config_path.string());
  for (const fs::path& cf : state.config_files) {
    if (fs::is_regular_file(cf, ec)) {
      argv_storage.push_back("--config-file");
      argv_storage.push_back(cf.string());
    }
  }
  std::vector<char*> argv;
  argv.reserve(argv_storage.size() + 1);
  for (std::string& s : argv_storage) argv.push_back(s.data());
  argv.push_back(nullptr);

  int pipefd[2];
  if (::pipe(pipefd) != 0) return {};
  ScopedFd rd(pipefd[0]);
  ScopedFd wr(pipefd[1]);

  const pid_t pid = ::fork();
  if (pid < 0) return {};
  if (pid == 0) {
    for (const auto& [k, v] : state.options.bundle_builder_env) {
      ::setenv(k.c_str(), v.c_str(), 1);
    }
    ::dup2(wr.get(), STDOUT_FILENO);
    rd.reset();
    wr.reset();
    ::execv(argv[0], argv.data());
    ::_exit(kExecFailedExitCode);
  }
  wr.reset();

  std::string out;
  char buf[kPipeReadBufBytes];
  while (true) {
    const ssize_t n = ::read(rd.get(), buf, sizeof(buf));
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break;
    out.append(buf, static_cast<std::size_t>(n));
    if (out.size() > kBundleStdoutCapBytes) break;
  }
  int status = 0;
  while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
  }
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) return {};
  std::string trimmed = TrimCopy(out);
  return trimmed.size() == kSha256HexLen ? trimmed : std::string{};
}

}  // namespace studio::auto_builder::internal
