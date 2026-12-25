#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_parser_internal.h"
#include "talOS/configuration/field_keepouts.h"
#include "talOS/introspection/names.h"

namespace talos::config::internal {

namespace {

bool HasParentTraversal(const std::filesystem::path& path) {
  for (const auto& component : path) {
    if (component == "..") return true;
  }
  return false;
}

constexpr std::array<std::string_view, 3> kStartPoseKeys = {"x_m", "y_m",
                                                            "yaw_rad"};

SimulationVisionRobotClass ParseVisionRobotClass(std::string_view cls,
                                                 std::string_view ctx) {
  if (cls == "robot_blue") return SimulationVisionRobotClass::kBlue;
  if (cls == "robot_red") return SimulationVisionRobotClass::kRed;
  throw std::invalid_argument(std::string(ctx) +
                              " class must be 'robot_blue' or 'robot_red'");
}

void CheckVisionRobotBodies(TableReader& vr, const std::string& vision_table) {
  const auto* bodies = vr.OptArray(
      "robot_bodies", vision_table + "robot_bodies must be an array of tables");
  if (bodies == nullptr) return;
  std::unordered_set<std::string> seen;
  for (std::size_t i = 0; i < bodies->size(); ++i) {
    const std::string ctx =
        vision_table + "robot_bodies[" + std::to_string(i) + "]";
    const auto* tbl = bodies->get(i)->as_table();
    if (tbl == nullptr) {
      throw std::invalid_argument(ctx + " must be a table");
    }
    TableReader br(*tbl, ctx);
    const std::string body = br.ReqNonEmpty("body");
    CheckNoNulByte(body, ctx + " body");
    if (!seen.insert(body).second) {
      throw std::invalid_argument(ctx + ": duplicate body '" + body + "'");
    }
    const std::string cls = br.ReqNonEmpty("class");
    (void)ParseVisionRobotClass(cls, ctx);
    (void)br.Positive("radius_m", SimulationVisionRobotBody::kDefaultRadiusM);
    if (br.Has("id")) {
      (void)br.BoundedInt("id", 0, std::numeric_limits<std::uint32_t>::max(),
                          ctx + " id");
    }
    br.Finish();
  }
}

void CheckVisionObjectiveSites(TableReader& vr,
                               const std::string& vision_table) {
  const auto* sites =
      vr.OptArray("objective_sites",
                  vision_table + "objective_sites must be an array of tables");
  if (sites == nullptr) return;
  std::unordered_set<std::string> seen;
  for (std::size_t i = 0; i < sites->size(); ++i) {
    const std::string ctx =
        vision_table + "objective_sites[" + std::to_string(i) + "]";
    const auto* tbl = sites->get(i)->as_table();
    if (tbl == nullptr) {
      throw std::invalid_argument(ctx + " must be a table");
    }
    TableReader sr(*tbl, ctx);
    const std::string site = sr.ReqNonEmpty("site");
    CheckNoNulByte(site, ctx + " site");
    if (!seen.insert(site).second) {
      throw std::invalid_argument(ctx + ": duplicate site '" + site + "'");
    }
    (void)sr.Positive("radius_m",
                      SimulationVisionObjectiveSite::kDefaultRadiusM);
    if (sr.Has("id")) {
      (void)sr.BoundedInt("id", 0, std::numeric_limits<std::uint32_t>::max(),
                          ctx + " id");
    }
    sr.Finish();
  }
}

SimulationManipulatorMode ParseManipulatorMode(std::string_view mode,
                                               std::string_view ctx) {
  if (mode == "hopper") return SimulationManipulatorMode::kHopper;
  if (mode == "grasp") return SimulationManipulatorMode::kGrasp;
  throw std::invalid_argument(std::string(ctx) +
                              " mode must be 'hopper' or 'grasp', not '" +
                              std::string(mode) + "'");
}

double ReadUnitSign(TableReader& r, const char* key, const std::string& ctx) {
  const double value = r.ReqFinite(key);
  if (value != 1.0 && value != -1.0) {
    throw std::invalid_argument(ctx + " " + key + " must be 1.0 or -1.0");
  }
  return value;
}

std::string ReadOptNonEmptyNoNul(TableReader& r, const char* key,
                                 const std::string& ctx) {
  if (!r.Has(key)) return {};
  const std::string value = r.ReqNonEmpty(key);
  CheckNoNulByte(value, ctx + " " + key);
  return value;
}

std::vector<SimulationManipulatorConfig> ParseManipulatorsArray(
    const toml::array& manipulators, const std::string& table) {
  std::vector<SimulationManipulatorConfig> out;
  out.reserve(manipulators.size());
  std::unordered_set<std::string> seen_names;
  for (std::size_t i = 0; i < manipulators.size(); ++i) {
    const std::string ctx = table + "manipulators[" + std::to_string(i) + "]";
    const auto* tbl = manipulators.get(i)->as_table();
    if (tbl == nullptr) {
      throw std::invalid_argument(ctx + " must be a table");
    }
    TableReader mr(*tbl, ctx);
    SimulationManipulatorConfig cfg;
    cfg.name = mr.ReqNonEmpty("name");
    CheckNoNulByte(cfg.name, ctx + " name");
    if (!seen_names.insert(cfg.name).second) {
      throw std::invalid_argument(ctx + ": duplicate manipulator name '" +
                                  cfg.name + "'");
    }
    cfg.mode = ParseManipulatorMode(mr.ReqNonEmpty("mode"), ctx);
    cfg.capture_site = mr.ReqNonEmpty("capture_site");
    CheckNoNulByte(cfg.capture_site, ctx + " capture_site");

    cfg.gate_joint = ReadOptNonEmptyNoNul(mr, "gate_joint", ctx);
    cfg.min_gate_position = mr.OptFinite("min_gate_position");
    cfg.max_gate_position = mr.OptFinite("max_gate_position");
    if ((cfg.min_gate_position.has_value() ||
         cfg.max_gate_position.has_value()) &&
        cfg.gate_joint.empty()) {
      throw std::invalid_argument(
          ctx + ": min_gate_position/max_gate_position requires gate_joint");
    }
    if (cfg.min_gate_position.has_value() &&
        cfg.max_gate_position.has_value() &&
        !(*cfg.min_gate_position <= *cfg.max_gate_position)) {
      throw std::invalid_argument(
          ctx + ": min_gate_position must be <= max_gate_position");
    }

    cfg.roller_joint = ReadOptNonEmptyNoNul(mr, "roller_joint", ctx);
    if (mr.Has("roller_sign")) {
      if (cfg.roller_joint.empty()) {
        throw std::invalid_argument(ctx +
                                    ": roller_sign requires roller_joint");
      }
      cfg.roller_sign = ReadUnitSign(mr, "roller_sign", ctx);
    }
    if (mr.Has("min_roller_speed_radps")) {
      if (cfg.roller_joint.empty()) {
        throw std::invalid_argument(
            ctx + ": min_roller_speed_radps requires roller_joint");
      }
      cfg.min_roller_speed_radps =
          mr.NonNegative("min_roller_speed_radps", 0.0);
    }
    cfg.max_capture_speed_mps = mr.OptPositive("max_capture_speed_mps");
    cfg.eject_speed_radps = mr.OptPositive("eject_speed_radps");
    cfg.eject_site = ReadOptNonEmptyNoNul(mr, "eject_site", ctx);
    const double default_eject_vel =
        cfg.mode == SimulationManipulatorMode::kHopper
            ? SimulationManipulatorConfig::kDefaultHopperEjectVelocityMps
            : SimulationManipulatorConfig::kDefaultGraspEjectVelocityMps;
    cfg.eject_velocity_mps =
        mr.NonNegative("eject_velocity_mps", default_eject_vel);
    cfg.recapture_cooldown_s =
        mr.NonNegative("recapture_cooldown_s",
                       SimulationManipulatorConfig::kDefaultRecaptureCooldownS);

    if (cfg.mode == SimulationManipulatorMode::kHopper) {
      const auto* slots = mr.OptArray(
          "slot_sites",
          ctx + " slot_sites must be a non-empty array of site names");
      if (slots == nullptr || slots->empty()) {
        throw std::invalid_argument(
            ctx + ": hopper mode requires a non-empty slot_sites array");
      }
      cfg.slot_sites.reserve(slots->size());
      std::unordered_set<std::string> seen_slots;
      for (std::size_t s = 0; s < slots->size(); ++s) {
        const auto slot = slots->get(s)->value_exact<std::string>();
        if (!slot || slot->empty()) {
          throw std::invalid_argument(ctx + " slot_sites[" + std::to_string(s) +
                                      "] must be a non-empty site name");
        }
        CheckNoNulByte(*slot, ctx + " slot_sites[" + std::to_string(s) + "]");
        if (!seen_slots.insert(*slot).second) {
          throw std::invalid_argument(ctx + " slot_sites lists '" + *slot +
                                      "' twice");
        }
        cfg.slot_sites.push_back(*slot);
      }
      if (mr.Has("capacity")) {
        cfg.capacity = static_cast<std::uint32_t>(mr.BoundedInt(
            "capacity", 1, static_cast<std::int64_t>(cfg.slot_sites.size()),
            ctx + " capacity"));
      } else {
        cfg.capacity = static_cast<std::uint32_t>(cfg.slot_sites.size());
      }
      cfg.capture_preloaded_in_slots =
          mr.Opt<bool>("capture_preloaded_in_slots", true);
      cfg.feed_joint = ReadOptNonEmptyNoNul(mr, "feed_joint", ctx);
      if (mr.Has("feed_sign")) {
        if (cfg.feed_joint.empty()) {
          throw std::invalid_argument(ctx + ": feed_sign requires feed_joint");
        }
        cfg.feed_sign = ReadUnitSign(mr, "feed_sign", ctx);
      }
      if (mr.Has("min_feed_speed_radps")) {
        if (cfg.feed_joint.empty()) {
          throw std::invalid_argument(
              ctx + ": min_feed_speed_radps requires feed_joint");
        }
        cfg.min_feed_speed_radps = mr.NonNegative("min_feed_speed_radps", 0.0);
      } else if (!cfg.feed_joint.empty()) {
        cfg.min_feed_speed_radps =
            SimulationManipulatorConfig::kDefaultMinFeedSpeedRadps;
      }
      cfg.feed_rate_hz = mr.Positive(
          "feed_rate_hz", SimulationManipulatorConfig::kDefaultFeedRateHz);
      cfg.release_site = ReadOptNonEmptyNoNul(mr, "release_site", ctx);
      if (!cfg.release_site.empty() && cfg.feed_joint.empty()) {
        throw std::invalid_argument(ctx + ": release_site requires feed_joint");
      }
      if (mr.Has("release_velocity_mps")) {
        if (cfg.release_site.empty()) {
          throw std::invalid_argument(
              ctx + ": release_velocity_mps requires release_site");
        }
        cfg.release_velocity_mps = mr.NonNegative("release_velocity_mps", 0.0);
      }
      if (cfg.eject_speed_radps.has_value() && cfg.roller_joint.empty() &&
          cfg.feed_joint.empty()) {
        throw std::invalid_argument(
            ctx + ": eject_speed_radps requires roller_joint or feed_joint");
      }
    } else {
      cfg.hold_site = mr.ReqNonEmpty("hold_site");
      CheckNoNulByte(cfg.hold_site, ctx + " hold_site");
      cfg.grasp_stiffness_n_per_m =
          mr.Positive("grasp_stiffness_n_per_m",
                      SimulationManipulatorConfig::kDefaultGraspStiffnessNPerM);
      cfg.grasp_damping_n_per_mps = mr.NonNegative(
          "grasp_damping_n_per_mps",
          SimulationManipulatorConfig::kDefaultGraspDampingNPerMps);
      cfg.grasp_rot_stiffness_nm_per_rad = mr.NonNegative(
          "grasp_rot_stiffness_nm_per_rad",
          SimulationManipulatorConfig::kDefaultGraspRotStiffnessNmPerRad);
      cfg.grasp_rot_damping_nm_per_radps = mr.NonNegative(
          "grasp_rot_damping_nm_per_radps",
          SimulationManipulatorConfig::kDefaultGraspRotDampingNmPerRadps);
      cfg.breakaway_force_n =
          mr.Positive("breakaway_force_n",
                      SimulationManipulatorConfig::kDefaultBreakawayForceN);
      cfg.breakaway_torque_nm = mr.OptPositive("breakaway_torque_nm");
      cfg.release_on_gate_open = mr.Opt<bool>("release_on_gate_open", true);
      if (cfg.eject_speed_radps.has_value() && cfg.roller_joint.empty()) {
        throw std::invalid_argument(
            ctx + ": eject_speed_radps requires roller_joint in grasp mode");
      }
    }
    mr.Finish();
    out.push_back(std::move(cfg));
  }
  return out;
}

void CheckModelFileArray(
    TableReader& r, const char* key, const std::string& table,
    const std::function<void(const toml::node&, const std::string&)>& check) {
  const auto* files =
      r.OptArray(key, table + key + " must be an array of string paths");
  if (files == nullptr) return;
  for (std::size_t i = 0; i < files->size(); ++i) {
    check(*files->get(i), std::string(key) + "[" + std::to_string(i) + "]");
  }
}

void RebaseModelFileArray(toml::table& mujoco, const char* key,
                          const std::filesystem::path& base) {
  const auto* files = mujoco[key].as_array();
  if (files == nullptr) return;
  toml::array rebased;
  for (auto&& entry : *files) {
    // CheckSimulationMujoco has refused an entry that is not a string.
    rebased.push_back(ResolveRelativePath(
        base, entry.value_exact<std::string>().value_or("")));
  }
  mujoco.insert_or_assign(key, std::move(rebased));
}

void RequireModelFileArray(const toml::table& mujoco, const char* key,
                           const std::string& source_file,
                           const DataFileCallback& data) {
  const auto* files = mujoco[key].as_array();
  if (files == nullptr) return;
  for (std::size_t i = 0; i < files->size(); ++i) {
    const std::string label = source_file + ": [simulation.mujoco] " + key +
                              "[" + std::to_string(i) + "]";
    const std::string path =
        files->get(i)->value_exact<std::string>().value_or("");
    data(path, label);
    RequireRegularFile(label, path);
  }
}

void CollectRequiredModelFiles(const toml::table& mujoco, const char* key,
                               std::vector<std::string>& out) {
  const auto* files = mujoco[key].as_array();
  if (files == nullptr) return;
  for (std::size_t i = 0; i < files->size(); ++i) {
    out.push_back(files->get(i)->value_exact<std::string>().value_or(""));
    RequireRegularFile(std::string("config: [simulation.mujoco] ") + key + "[" +
                           std::to_string(i) + "]",
                       out.back());
  }
}

// Validates [simulation.mujoco] keys, paths, seed, sleeping, and vision table.
void CheckSimulationMujoco(const toml::table& mujoco, const std::string& where,
                           bool check_relative) {
  const std::string ctx = where + ": [simulation.mujoco]";
  const std::string table = ctx + " ";
  TableReader r(mujoco, ctx);
  const auto check_rel_path = [&](const std::string& path,
                                  const std::string& key,
                                  const std::string& prefix) {
    CheckNoNulByte(path, prefix + key);
    if (check_relative) {
      const std::filesystem::path fs_path{path};
      if (fs_path.is_absolute()) {
        throw std::invalid_argument(
            prefix + key + " must be relative to the file that sets it, not '" +
            path + "'");
      }
      if (HasParentTraversal(fs_path)) {
        throw std::invalid_argument(prefix + key +
                                    " must not contain '..' path traversal: '" +
                                    path + "'");
      }
    }
  };
  const auto check_path = [&](const toml::node& node, const std::string& key) {
    const auto path = node.value_exact<std::string>();
    if (!path || path->empty()) {
      throw std::invalid_argument(table + key +
                                  " must be a non-empty string path");
    }
    check_rel_path(*path, key, table);
  };
  if (const auto* model = r.Get("robot_model")) {
    check_path(*model, "robot_model");
  }
  CheckModelFileArray(r, "robot_model_files", table, check_path);
  if (const auto* field = r.Get("field_model")) {
    const auto value = field->value_exact<std::string>();
    if (!value) {
      throw std::invalid_argument(table + "field_model must be a string path");
    }
    if (!value->empty()) {
      check_rel_path(*value, "field_model", table);
    }
  }
  CheckModelFileArray(r, "field_model_files", table, check_path);
  (void)r.OptSeed(table + "seed");
  if (const auto* sleeping = r.Get("sleeping");
      sleeping != nullptr && !sleeping->is_boolean()) {
    throw std::invalid_argument(table + "sleeping must be true or false");
  }
  if (r.Has("pieces_every_ticks")) {
    (void)r.BoundedInt("pieces_every_ticks", 0,
                       std::numeric_limits<std::uint32_t>::max(),
                       table + "pieces_every_ticks");
  }
  if (const auto* manipulators = r.OptArray(
          "manipulators", table + "manipulators must be an array of tables")) {
    (void)ParseManipulatorsArray(*manipulators, table);
  }
  const std::string vision_ctx = where + ": [simulation.mujoco.vision]";
  const auto* vision = r.OptTable("vision", vision_ctx);
  r.Finish();
  if (vision == nullptr) return;
  const std::string vision_table = vision_ctx + " ";
  TableReader vr(*vision, vision_ctx);
  if (const auto* layout_node = vr.Get("field_layout")) {
    const auto layout = layout_node->value_exact<std::string>();
    if (!layout || layout->empty()) {
      throw std::invalid_argument(
          vision_table + "field_layout must be a non-empty string path");
    }
    check_rel_path(*layout, "field_layout", vision_table);
    if (!layout->ends_with(".json")) {
      throw std::invalid_argument(vision_table +
                                  "field_layout must end in '.json', not '" +
                                  *layout + "'");
    }
  }
  if (const auto* tag_size = vr.Get("tag_size_m")) {
    const auto value = tag_size->value<double>();
    if (!value || !std::isfinite(*value) || !(*value > 0.0)) {
      throw std::invalid_argument(vision_table +
                                  "tag_size_m must be a finite number above 0");
    }
  }
  if (const auto* cameras = vr.OptArray(
          "cameras",
          vision_table + "cameras must be an array of subsystem names")) {
    std::unordered_set<std::string> seen;
    for (std::size_t i = 0; i < cameras->size(); ++i) {
      const auto name = cameras->get(i)->value_exact<std::string>();
      if (!name || name->empty()) {
        throw std::invalid_argument(vision_table + "cameras[" +
                                    std::to_string(i) +
                                    "] must be a non-empty subsystem name");
      }
      if (auto problem = introspect::naming::CheckNodeName(*name)) {
        throw std::invalid_argument(vision_table + "cameras[" +
                                    std::to_string(i) + "]: " + *problem);
      }
      if (!seen.insert(*name).second) {
        throw std::invalid_argument(vision_table + "cameras lists '" + *name +
                                    "' twice");
      }
    }
  }
  if (const auto* publish = vr.Get("publish_detections");
      publish != nullptr && !publish->is_boolean()) {
    throw std::invalid_argument(vision_table +
                                "publish_detections must be true or false");
  }
  (void)vr.OptPositive("detection_hz");
  if (const auto* mono_depth = vr.Get("simulate_monocular_depth");
      mono_depth != nullptr && !mono_depth->is_boolean()) {
    throw std::invalid_argument(
        vision_table + "simulate_monocular_depth must be true or false");
  }
  (void)vr.NonNegative("pixel_noise_std_px",
                       SimulationMujocoVisionConfig::kDefaultPixelNoiseStdPx);
  (void)vr.NonNegative("depth_noise_std_m",
                       SimulationMujocoVisionConfig::kDefaultDepthNoiseStdM);
  (void)vr.InRange("dropout_prob", 0.0, 1.0, /*min_inclusive=*/true,
                   /*max_inclusive=*/false,
                   SimulationMujocoVisionConfig::kDefaultDropoutProb, "[0, 1)");
  CheckVisionRobotBodies(vr, vision_table);
  CheckVisionObjectiveSites(vr, vision_table);
  vr.Finish();
}

}  // namespace

bool CheckSimulationStartPose(const toml::table& document,
                              const std::string& where) {
  const auto* sim = document["simulation"].as_table();
  if (sim == nullptr || !sim->contains("start_pose")) return false;
  const std::string ctx = where + ": [simulation.start_pose]";
  const auto* pose = (*sim)["start_pose"].as_table();
  if (pose == nullptr) {
    throw std::invalid_argument(ctx +
                                " must be a table of x_m, y_m and yaw_rad");
  }
  TableReader r(*pose, ctx);
  for (const std::string_view key : kStartPoseKeys) {
    const auto* node = r.Get(key);
    const auto value = node ? node->value<double>() : std::nullopt;
    if (!value || !std::isfinite(*value)) {
      throw std::invalid_argument(
          ctx + " " + std::string(key) + " must be a finite number" +
          (node != nullptr ? std::string()
                           : " (a file that sets the start pose "
                             "sets x_m, y_m and yaw_rad)"));
    }
  }
  r.Finish();
  return true;
}

std::optional<FieldConfig> CheckField(const toml::table& document,
                                      const std::string& where) {
  const auto* field = document["field"].as_table();
  if (field == nullptr) return std::nullopt;
  const std::string ctx = where + ": [field]";
  TableReader r(*field, ctx);
  const auto read = [&](std::string_view key) {
    const auto* node = r.Get(key);
    const auto value = node ? node->value<double>() : std::nullopt;
    if (!value || !std::isfinite(*value) || !(*value > 0.0)) {
      throw std::invalid_argument(
          ctx + " " + std::string(key) + " must be a finite number above 0" +
          (node != nullptr ? std::string()
                           : " (a file that sets [field] sets length_m "
                             "and width_m)"));
    }
    return *value;
  };
  FieldConfig out{.length_m = read("length_m"), .width_m = read("width_m")};
  if (const auto* keepouts = r.Get("keepouts")) {
    const auto path = keepouts->value_exact<std::string>();
    if (!path || path->empty()) {
      throw std::invalid_argument(ctx +
                                  " keepouts must be a non-empty string path");
    }
    CheckNoNulByte(*path, ctx + " keepouts");
    if (!path->ends_with(".toml")) {
      throw std::invalid_argument(ctx + " keepouts must end in '.toml', not '" +
                                  *path + "'");
    }
    out.keepouts_path = *path;
  }
  r.Finish();
  return out;
}

std::string RebaseFieldKeepouts(toml::table& document,
                                const std::string& file) {
  const std::optional<FieldConfig> checked = CheckField(document, file);
  if (!checked || checked->keepouts_path.empty()) return {};
  auto* field = document["field"].as_table();
  const std::filesystem::path base = std::filesystem::path(file).parent_path();
  field->insert_or_assign("keepouts",
                          ResolveRelativePath(base, checked->keepouts_path));
  return file;
}

std::optional<FieldConfig> ParseField(const toml::table& document,
                                      const std::string& where) {
  std::optional<FieldConfig> out = CheckField(document, where);
  if (!out || out->keepouts_path.empty()) return out;
  RequireRegularFile(where + ": [field] keepouts", out->keepouts_path);
  out->keepouts = ParseFieldKeepoutsFile(out->keepouts_path);
  return out;
}

void CheckStartPoseOnFloor(const toml::table& tbl, const std::string& where) {
  const auto* pose = tbl["simulation"]["start_pose"].as_table();
  const std::optional<FieldConfig> field = CheckField(tbl, where);
  if (pose == nullptr || !field) return;
  const auto check = [&](const char* key, const char* extent_key,
                         double extent_m) {
    const double value = (*pose)[key].value<double>().value_or(0.0);
    const double half_extent_m = 0.5 * extent_m;
    if (!(std::abs(value) <= half_extent_m)) {
      std::ostringstream message;
      message << where << ": [simulation.start_pose] " << key << " = " << value
              << " is off the [field] floor, which spans " << key << " "
              << -half_extent_m << " to " << half_extent_m
              << " (half of [field] " << extent_key
              << " either side of the field centre)";
      throw std::invalid_argument(message.str());
    }
  };
  check("x_m", "length_m", field->length_m);
  check("y_m", "width_m", field->width_m);
}

void RebaseSimulationMujoco(toml::table& document, const std::string& file,
                            MujocoSources& sources) {
  auto* sim = document["simulation"].as_table();
  if (sim == nullptr || !sim->contains("mujoco")) return;
  auto* mujoco = (*sim)["mujoco"].as_table();
  if (mujoco == nullptr) {
    throw std::invalid_argument(file + ": [simulation.mujoco] must be a table");
  }
  CheckSimulationMujoco(*mujoco, file, /*check_relative=*/true);
  const std::filesystem::path base = std::filesystem::path(file).parent_path();
  if (mujoco->contains("robot_model_files") &&
      !mujoco->contains("robot_model")) {
    throw std::invalid_argument(
        file +
        ": [simulation.mujoco] robot_model_files needs robot_model in the "
        "same file");
  }
  const auto field_model = (*mujoco)["field_model"].value_exact<std::string>();
  if (mujoco->contains("field_model_files") &&
      (!field_model || field_model->empty())) {
    throw std::invalid_argument(
        file +
        ": [simulation.mujoco] field_model_files needs a non-empty "
        "field_model in the same file");
  }
  sources.table = file;
  if (const auto model = (*mujoco)["robot_model"].value_exact<std::string>()) {
    mujoco->insert_or_assign("robot_model", ResolveRelativePath(base, *model));
    sources.robot_model = file;
  }
  RebaseModelFileArray(*mujoco, "robot_model_files", base);
  if (field_model) {
    sources.field_model = file;
    if (!field_model->empty()) {
      mujoco->insert_or_assign("field_model",
                               ResolveRelativePath(base, *field_model));
    }
  }
  RebaseModelFileArray(*mujoco, "field_model_files", base);
  if (auto* vision = (*mujoco)["vision"].as_table()) {
    sources.vision_table = file;
    if (const auto layout =
            (*vision)["field_layout"].value_exact<std::string>()) {
      vision->insert_or_assign("field_layout",
                               ResolveRelativePath(base, *layout));
      sources.vision_field_layout = file;
    }
  }
}

void RequireSimulationMujoco(const toml::table& tbl,
                             const MujocoSources& sources,
                             const DataFileCallback& data) {
  if (sources.table.empty()) return;
  const auto* mujoco = tbl["simulation"]["mujoco"].as_table();
  if (mujoco == nullptr) return;
  const auto model = (*mujoco)["robot_model"].value_exact<std::string>();
  if (!model) {
    throw std::invalid_argument(
        sources.table + ": [simulation.mujoco] robot_model is required");
  }
  const std::string model_label =
      sources.robot_model + ": [simulation.mujoco] robot_model";
  data(*model, model_label);
  RequireRegularFile(model_label, *model);
  RequireModelFileArray(*mujoco, "robot_model_files", sources.robot_model,
                        data);
  if (const auto field = (*mujoco)["field_model"].value_exact<std::string>();
      field && !field->empty()) {
    const std::string field_label =
        sources.field_model + ": [simulation.mujoco] field_model";
    data(*field, field_label);
    RequireRegularFile(field_label, *field);
    RequireModelFileArray(*mujoco, "field_model_files", sources.field_model,
                          data);
  }
  if (const auto* vision = (*mujoco)["vision"].as_table()) {
    const auto layout = (*vision)["field_layout"].value_exact<std::string>();
    if (!layout || layout->empty()) {
      throw std::invalid_argument(
          sources.vision_table +
          ": [simulation.mujoco.vision] field_layout is required");
    }
    const std::string layout_label =
        sources.vision_field_layout +
        ": [simulation.mujoco.vision] field_layout";
    data(*layout, layout_label);
    RequireRegularFile(layout_label, *layout);
  }
}

std::optional<SimulationStartPose> ParseSimulationStartPose(
    const toml::table& root) {
  if (!CheckSimulationStartPose(root, "config")) return std::nullopt;
  CheckStartPoseOnFloor(root, "config");
  const auto* pose = root["simulation"]["start_pose"].as_table();
  if (pose == nullptr) return std::nullopt;
  return SimulationStartPose{
      .x_m = (*pose)["x_m"].value<double>().value_or(0.0),
      .y_m = (*pose)["y_m"].value<double>().value_or(0.0),
      .yaw_rad = (*pose)["yaw_rad"].value<double>().value_or(0.0)};
}

std::optional<SimulationMujocoConfig> ParseSimulationMujoco(
    const toml::table& sim, bool paths_resolved) {
  const auto* mujoco = OptionalTable(sim, "mujoco", "[simulation.mujoco]");
  if (mujoco == nullptr) return std::nullopt;
  CheckSimulationMujoco(*mujoco, "config",
                        /*check_relative=*/!paths_resolved);
  if (!mujoco->contains("robot_model")) {
    throw std::invalid_argument(
        "config: [simulation.mujoco] robot_model is required");
  }
  SimulationMujocoConfig m{
      .robot_model = Read<std::string>(*mujoco, "robot_model", ""),
      .field_model = Read<std::string>(*mujoco, "field_model", "")};
  if (mujoco->contains("field_model_files") && m.field_model.empty()) {
    throw std::invalid_argument(
        "config: [simulation.mujoco] field_model_files needs a non-empty "
        "field_model");
  }
  if (const auto seed =
          ReadNonNegativeSeed(*mujoco, "config: [simulation.mujoco] seed")) {
    m.seed = *seed;
  }
  m.sleeping = Read<bool>(*mujoco, "sleeping", m.sleeping);
  m.pieces_every_ticks =
      Read<std::uint32_t>(*mujoco, "pieces_every_ticks", m.pieces_every_ticks);
  RequireRegularFile("config: [simulation.mujoco] robot_model", m.robot_model);
  CollectRequiredModelFiles(*mujoco, "robot_model_files", m.robot_model_files);
  if (!m.field_model.empty()) {
    RequireRegularFile("config: [simulation.mujoco] field_model",
                       m.field_model);
    CollectRequiredModelFiles(*mujoco, "field_model_files",
                              m.field_model_files);
  }
  if (const auto* manipulators = (*mujoco)["manipulators"].as_array()) {
    m.manipulators =
        ParseManipulatorsArray(*manipulators, "config: [simulation.mujoco] ");
  }
  if (const auto* vision = (*mujoco)["vision"].as_table()) {
    if (!vision->contains("field_layout")) {
      throw std::invalid_argument(
          "config: [simulation.mujoco.vision] field_layout is required");
    }
    SimulationMujocoVisionConfig v;
    v.field_layout = Read<std::string>(*vision, "field_layout", "");
    RequireRegularFile("config: [simulation.mujoco.vision] field_layout",
                       v.field_layout);
    v.tag_size_m = Read<double>(*vision, "tag_size_m", v.tag_size_m);
    if (const auto* cameras = (*vision)["cameras"].as_array()) {
      v.cameras.reserve(cameras->size());
      for (std::size_t i = 0; i < cameras->size(); ++i) {
        v.cameras.push_back(
            cameras->get(i)->value_exact<std::string>().value_or(""));
      }
    }
    v.publish_detections =
        Read<bool>(*vision, "publish_detections", v.publish_detections);
    v.detection_hz = ReadOptionalPositive(*vision, "detection_hz",
                                          "config: [simulation.mujoco.vision]");
    v.simulate_monocular_depth = Read<bool>(*vision, "simulate_monocular_depth",
                                            v.simulate_monocular_depth);
    v.pixel_noise_std_px =
        Read<double>(*vision, "pixel_noise_std_px", v.pixel_noise_std_px);
    v.depth_noise_std_m =
        Read<double>(*vision, "depth_noise_std_m", v.depth_noise_std_m);
    v.dropout_prob = Read<double>(*vision, "dropout_prob", v.dropout_prob);
    if (const auto* bodies = (*vision)["robot_bodies"].as_array()) {
      v.robot_bodies.reserve(bodies->size());
      for (std::size_t i = 0; i < bodies->size(); ++i) {
        const auto* tbl = bodies->get(i)->as_table();
        if (tbl == nullptr) continue;
        SimulationVisionRobotBody entry;
        entry.body = Read<std::string>(*tbl, "body", "");
        entry.object_class = ParseVisionRobotClass(
            Read<std::string>(*tbl, "class", ""),
            "config: [simulation.mujoco.vision] robot_bodies");
        entry.radius_m = Read<double>(*tbl, "radius_m", entry.radius_m);
        if (tbl->contains("id")) {
          entry.id = static_cast<std::uint32_t>(
              (*tbl)["id"].value_exact<std::int64_t>().value_or(
                  SimulationVisionRobotBody::kDefaultId));
        }
        v.robot_bodies.push_back(std::move(entry));
      }
    }
    if (const auto* sites = (*vision)["objective_sites"].as_array()) {
      v.objective_sites.reserve(sites->size());
      for (std::size_t i = 0; i < sites->size(); ++i) {
        const auto* tbl = sites->get(i)->as_table();
        if (tbl == nullptr) continue;
        SimulationVisionObjectiveSite entry;
        entry.site = Read<std::string>(*tbl, "site", "");
        entry.radius_m = Read<double>(*tbl, "radius_m", entry.radius_m);
        if (tbl->contains("id")) {
          entry.id = static_cast<std::uint32_t>(
              (*tbl)["id"].value_exact<std::int64_t>().value_or(
                  SimulationVisionObjectiveSite::kDefaultId));
        }
        v.objective_sites.push_back(std::move(entry));
      }
    }
    m.vision = std::move(v);
  }
  return m;
}

}  // namespace talos::config::internal
