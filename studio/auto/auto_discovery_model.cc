// Robot dynamics, chassis/module footprint, and AprilTag layout loaders for
// `//studio/auto:auto_api`.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <initializer_list>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/trajectory/mpcc_config_builder.h"
#include "frc/trajectory/mpcc_types.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_discovery.h"
#include "studio/auto/auto_discovery_internal.h"
#include "studio/auto/auto_http_util.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"

namespace studio::auto_builder::internal {
namespace {

namespace fs = std::filesystem;
using frc::trajectory::SwerveDynamicModel;
using nlohmann::json;

constexpr double kDefaultWheelRadius_m = 0.0508;
constexpr double kDefaultBumperMargin_m = 0.14;
constexpr double kDefaultFootprintDim_m = 0.88;
constexpr double kMinQuatNorm = 1e-9;
constexpr std::size_t kMaxAprilTagFileBytes = std::size_t{4} << 20;
constexpr std::size_t kMaxRobotParamsFileBytes = std::size_t{1} << 20;

struct OptionalFootprintDims {
  std::optional<double> length_m;
  std::optional<double> width_m;
};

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

std::optional<double> JsonFiniteNumber(const json& obj, const char* key,
                                       const char* alt_key = nullptr) {
  auto it = obj.find(key);
  if (it == obj.end() && alt_key != nullptr) it = obj.find(alt_key);
  if (it == obj.end() || !it->is_number()) return std::nullopt;
  const double v = it->get<double>();
  return std::isfinite(v) ? std::optional<double>(v) : std::nullopt;
}

std::string ResolveModuleName(
    std::size_t idx, double mx, double my,
    const std::vector<talos::config::SimulationSwerveModule>& sim_modules,
    const toml::array* dt_geom_modules) {
  if (idx < sim_modules.size() && !sim_modules[idx].drive.empty()) {
    return CleanModuleNameFromDrive(sim_modules[idx].drive);
  }
  if (sim_modules.empty() && dt_geom_modules != nullptr &&
      idx < dt_geom_modules->size()) {
    if (const auto* entry = (*dt_geom_modules)[idx].as_table()) {
      if (const auto name = (*entry)["name"].value<std::string_view>();
          name && !name->empty()) {
        return std::string(*name);
      }
      if (const auto drive = (*entry)["drive"].value<std::string_view>();
          drive && !drive->empty()) {
        return CleanModuleNameFromDrive(*drive);
      }
    }
  }
  return DefaultModuleName(idx, mx, my);
}

// Reads optional bumper-inclusive dimensions from `robot_params.toml` placed
// alongside `[simulation.mujoco].robot_model` (`[frame] length_m, width_m` +
// optional `[bumpers] thickness_m`). Refuses symlinks and malformed files.
OptionalFootprintDims ReadAdjacentRobotParamsFootprint(
    const fs::path& robot_model_path) {
  OptionalFootprintDims dims;
  if (robot_model_path.empty()) return dims;
  const fs::path params_path =
      robot_model_path.parent_path() / "robot_params.toml";
  std::error_code ec;
  if (fs::is_symlink(params_path, ec) ||
      !fs::is_regular_file(params_path, ec)) {
    return dims;
  }
  std::string read_err;
  const auto text =
      ReadRegularFileBounded(params_path, kMaxRobotParamsFileBytes, read_err);
  if (!text) return dims;
  try {
    const toml::table doc = toml::parse(*text);
    const auto* frame = doc["frame"].as_table();
    if (frame == nullptr) return dims;
    double bumper_thickness_m = 0.0;
    if (const auto* bumpers = doc["bumpers"].as_table()) {
      if (const auto t = (*bumpers)["thickness_m"].value<double>();
          t && std::isfinite(*t) && *t >= 0.0) {
        bumper_thickness_m = *t;
      }
    }
    if (const auto flen = (*frame)["length_m"].value<double>();
        flen && std::isfinite(*flen) && *flen > 0.0) {
      dims.length_m = *flen + 2.0 * bumper_thickness_m;
    }
    if (const auto fwid = (*frame)["width_m"].value<double>();
        fwid && std::isfinite(*fwid) && *fwid > 0.0) {
      dims.width_m = *fwid + 2.0 * bumper_thickness_m;
    }
  } catch (...) {
    return {};
  }
  return dims;
}

}  // namespace

// Precedence for overall bumper-to-bumper footprint dimensions:
//   1. Explicit `[simulation.chassis]` `length_m` / `width_m` in `robot.toml`
//   2. Adjacent `robot_params.toml` next to `[simulation.mujoco].robot_model`
//      (`[frame] length_m/width_m + 2 * [bumpers] thickness_m`)
//   3. Discovered swerve module extents + `2 * kDefaultBumperMargin_m`
//   4. Default fallback (`kDefaultFootprintDim_m`)
RobotFootprint ComputeRobotFootprint(
    const SwerveDynamicModel& dynamics,
    const std::vector<talos::config::SimulationSwerveModule>& sim_modules,
    const toml::table* chassis_tbl, const toml::table* drivetrain_geometry_tbl,
    const std::optional<fs::path>& mujoco_robot_model_path) {
  RobotFootprint fp;
  const toml::array* dt_geom_modules =
      drivetrain_geometry_tbl != nullptr
          ? (*drivetrain_geometry_tbl)["modules"].as_array()
          : nullptr;
  const std::size_t count =
      std::min(dynamics.module_count, SwerveDynamicModel::kMaxModules);
  double max_abs_x = 0.0;
  double max_abs_y = 0.0;
  fp.modules.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    const double mx = dynamics.modules[i].x_m;
    const double my = dynamics.modules[i].y_m;
    std::string mname =
        ResolveModuleName(i, mx, my, sim_modules, dt_geom_modules);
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
  if (mujoco_robot_model_path) {
    const OptionalFootprintDims params_dims =
        ReadAdjacentRobotParamsFootprint(*mujoco_robot_model_path);
    if (params_dims.length_m) fp.length_m = *params_dims.length_m;
    if (params_dims.width_m) fp.width_m = *params_dims.width_m;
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
  if (auto p =
          extract(talos::config::TomlData(cfg)["vision"].as_table(), config_dir,
                  {"field_layout", "apriltag_layout", "layout"})) {
    return p;
  }
  if (auto p = extract(talos::config::GetSubsystemTable(cfg, "vision"),
                       base_for("vision"),
                       {"field_layout", "apriltag_layout", "layout"})) {
    return p;
  }
  if (const auto* subs_tbl =
          talos::config::TomlData(cfg)["subsystems"].as_table()) {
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
  state.auto_drive_limits.reset();
  state.auto_max_angular_radps = std::nullopt;
  state.autonomous_period_s = kDefaultAutonomousPeriodS;
  state.default_routine.clear();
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
  const toml::table* dt = talos::config::GetSubsystemTable(cfg, "drivetrain");
  const toml::table* dt_geom =
      dt != nullptr ? (*dt)["geometry"].as_table() : nullptr;

  bool sim_has_wheel_radius = false;
  if (const auto* sim_tbl =
          talos::config::TomlData(cfg)["simulation"].as_table()) {
    sim_has_wheel_radius =
        (*sim_tbl)["wheel_radius_m"].value<double>().has_value();
  }
  double wheel_r = cfg.simulation.wheel_radius_m > 0.0
                       ? cfg.simulation.wheel_radius_m
                       : kDefaultWheelRadius_m;
  if (!sim_has_wheel_radius && dt_geom != nullptr) {
    apply_pos(*dt_geom, "wheel_radius_m", wheel_r);
  }
  if (!cfg.simulation.swerve_modules.empty() &&
      cfg.simulation.swerve_modules.size() <= SwerveDynamicModel::kMaxModules) {
    state.dynamics.module_count = cfg.simulation.swerve_modules.size();
    for (std::size_t i = 0; i < cfg.simulation.swerve_modules.size(); ++i) {
      state.dynamics.modules[i] = {cfg.simulation.swerve_modules[i].x_m,
                                   cfg.simulation.swerve_modules[i].y_m,
                                   wheel_r};
    }
  } else {
    bool applied_drivetrain_modules = false;
    if (dt_geom != nullptr) {
      if (const auto* geom_mods = (*dt_geom)["modules"].as_array();
          geom_mods != nullptr && !geom_mods->empty() &&
          geom_mods->size() <= SwerveDynamicModel::kMaxModules) {
        SwerveDynamicModel candidate = state.dynamics;
        candidate.module_count = geom_mods->size();
        bool all_valid = true;
        for (std::size_t i = 0; i < geom_mods->size(); ++i) {
          const auto* entry = (*geom_mods)[i].as_table();
          if (entry == nullptr) {
            all_valid = false;
            break;
          }
          const auto mx = (*entry)["x_m"].value<double>();
          const auto my = (*entry)["y_m"].value<double>();
          if (!(mx && my && std::isfinite(*mx) && std::isfinite(*my) &&
                (*mx != 0.0 || *my != 0.0))) {
            all_valid = false;
            break;
          }
          candidate.modules[i] = {*mx, *my, wheel_r};
        }
        if (all_valid) {
          try {
            candidate.Validate();
            state.dynamics.module_count = candidate.module_count;
            state.dynamics.modules = candidate.modules;
            applied_drivetrain_modules = true;
          } catch (...) {
            // Fall back to default layout if drivetrain geometry is singular.
          }
        }
      }
    }
    if (!applied_drivetrain_modules) {
      for (auto& m : state.dynamics.modules) m.wheel_radius_m = wheel_r;
    }
  }
  if (dt != nullptr) {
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
  if (const auto* auto_tbl =
          talos::config::GetSubsystemTable(cfg, "autonomous")) {
    auto& limits = state.auto_drive_limits.emplace();
    const auto read_limit = [auto_tbl](std::string_view key, double& limit) {
      const auto v = (*auto_tbl)[key].value<double>();
      if (v && std::isfinite(*v) && *v > 0.0) limit = *v;
    };
    read_limit("max_linear_mps", limits.max_linear_mps);
    read_limit("max_linear_accel_mps2", limits.max_linear_accel_mps2);
    limits.path_max_linear_accel_mps2 = limits.max_linear_accel_mps2;
    read_limit("path_max_linear_accel_mps2", limits.path_max_linear_accel_mps2);
    read_limit("max_angular_radps", limits.max_angular_radps);
    read_limit("max_angular_accel_radps2", limits.max_angular_accel_radps2);
    read_limit("position_tolerance_m", limits.position_tolerance_m);
    read_limit("yaw_tolerance_rad", limits.yaw_tolerance_rad);

    // Match Node::period(): [subsystems.autonomous] period_us, else [robot]
    // period_us.
    std::optional<double> control_period_us;
    if (const auto period_node = (*auto_tbl)["period_us"]) {
      if (const auto us_i = period_node.value<std::int64_t>();
          us_i && *us_i > 0) {
        control_period_us = static_cast<double>(*us_i);
      } else if (const auto us_d = period_node.value<double>();
                 us_d && std::isfinite(*us_d) && *us_d > 0.0) {
        control_period_us = *us_d;
      }
    } else if (cfg.hardware.period_us > 0) {
      control_period_us = static_cast<double>(cfg.hardware.period_us);
    }
    if (control_period_us) {
      const double period_s = *control_period_us / kUsPerS;
      if (std::isfinite(period_s) &&
          period_s >= frc::trajectory::kMinMpccMaxStepS &&
          period_s <= frc::trajectory::kMaxMpccMaxStepS) {
        limits.period_s = period_s;
      }
    }
    if (const auto v = (*auto_tbl)["delay_compensation_s"].value<double>();
        v && std::isfinite(*v) && *v >= 0.0 &&
        *v <= frc::trajectory::kMaxMpccDelayCompensationS) {
      limits.delay_compensation_s = *v;
    }
    if (const auto v =
            (*auto_tbl)["velocity_lag_compensation_s"].value<double>();
        v && std::isfinite(*v) && *v >= 0.0 &&
        *v <= frc::trajectory::kMaxMpccVelocityLagCompensationS) {
      limits.velocity_lag_compensation_s = *v;
    }
    if (const auto v = (*auto_tbl)["max_linear_mps"].value<double>();
        v && std::isfinite(*v) && *v > 0.0) {
      state.auto_max_linear_mps = v;
    }
    if (const auto w = (*auto_tbl)["max_angular_radps"].value<double>();
        w && std::isfinite(*w) && *w > 0.0) {
      state.auto_max_angular_radps = w;
    }
    if (const auto name = (*auto_tbl)["default_routine"].value<std::string>()) {
      state.default_routine = *name;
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

}  // namespace studio::auto_builder::internal
