#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_parser_internal.h"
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
constexpr std::array<std::string_view, 2> kFieldKeys = {"length_m", "width_m"};

// [simulation.mujoco] as set in `where` (the file that sets it, or "config"
// for a parsed table): refuses an unknown key, a robot_model,
// robot_model_files, or field_model_files entry that is not a non-empty string
// (or has a NUL byte), a robot_model_files or field_model_files that is not an
// array, a field_model that is not a string (or, when non-empty, has a NUL
// byte), a seed that is not a non-negative integer, a sleeping that is not a
// boolean, and, when `check_relative` (paths as written before rebasing), an
// absolute path or `..` parent traversal.
void CheckSimulationMujoco(const toml::table& mujoco, const std::string& where,
                           bool check_relative) {
  const std::string table = where + ": [simulation.mujoco] ";
  for (auto&& [k, v] : mujoco) {
    if (k.str() != "robot_model" && k.str() != "robot_model_files" &&
        k.str() != "field_model" && k.str() != "field_model_files" &&
        k.str() != "seed" && k.str() != "sleeping" && k.str() != "vision") {
      throw std::invalid_argument(table + "unknown key '" +
                                  std::string(k.str()) + "'");
    }
  }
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
  if (const auto* model = mujoco.get("robot_model")) {
    check_path(*model, "robot_model");
  }
  if (const auto* files = mujoco.get("robot_model_files")) {
    const auto* array = files->as_array();
    if (array == nullptr) {
      throw std::invalid_argument(
          table + "robot_model_files must be an array of string paths");
    }
    for (std::size_t i = 0; i < array->size(); ++i) {
      check_path(*array->get(i),
                 "robot_model_files[" + std::to_string(i) + "]");
    }
  }
  if (const auto* field = mujoco.get("field_model")) {
    const auto value = field->value_exact<std::string>();
    if (!value) {
      throw std::invalid_argument(table + "field_model must be a string path");
    }
    if (!value->empty()) {
      check_rel_path(*value, "field_model", table);
    }
  }
  if (const auto* files = mujoco.get("field_model_files")) {
    const auto* array = files->as_array();
    if (array == nullptr) {
      throw std::invalid_argument(
          table + "field_model_files must be an array of string paths");
    }
    for (std::size_t i = 0; i < array->size(); ++i) {
      check_path(*array->get(i),
                 "field_model_files[" + std::to_string(i) + "]");
    }
  }
  if (const auto* seed = mujoco.get("seed")) {
    const auto value = seed->value_exact<std::int64_t>();
    if (!value || *value < 0) {
      throw std::invalid_argument(
          table + "seed must be an integer from 0 to 9223372036854775807");
    }
  }
  if (const auto* sleeping = mujoco.get("sleeping");
      sleeping != nullptr && !sleeping->is_boolean()) {
    throw std::invalid_argument(table + "sleeping must be true or false");
  }
  if (const auto* vision_node = mujoco.get("vision")) {
    const std::string vision_table = where + ": [simulation.mujoco.vision] ";
    const auto* vision = vision_node->as_table();
    if (vision == nullptr) {
      throw std::invalid_argument(where +
                                  ": [simulation.mujoco.vision] must be a "
                                  "table");
    }
    for (auto&& [k, v] : *vision) {
      if (k.str() != "field_layout" && k.str() != "tag_size_m" &&
          k.str() != "cameras") {
        throw std::invalid_argument(vision_table + "unknown key '" +
                                    std::string(k.str()) + "'");
      }
    }
    if (const auto* layout_node = vision->get("field_layout")) {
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
    if (const auto* tag_size = vision->get("tag_size_m")) {
      const auto value = tag_size->value<double>();
      if (!value || !std::isfinite(*value) || !(*value > 0.0)) {
        throw std::invalid_argument(
            vision_table + "tag_size_m must be a finite number above 0");
      }
    }
    if (const auto* cameras_node = vision->get("cameras")) {
      const auto* cameras = cameras_node->as_array();
      if (cameras == nullptr) {
        throw std::invalid_argument(
            vision_table + "cameras must be an array of subsystem names");
      }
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
  }
}

}  // namespace

// [simulation.start_pose] in `document`, as set in `where` (the file that
// sets it, or "config" for a parsed table): refuses a section that is not a
// table, an unknown key, and a missing or non-finite x_m, y_m or yaw_rad (a
// file that sets the pose sets all of it, so a pose never mixes two files'
// keys), naming the key and `where`. Returns whether `document` sets it.
bool CheckSimulationStartPose(const toml::table& document,
                              const std::string& where) {
  const auto* sim = document["simulation"].as_table();
  if (sim == nullptr || !sim->contains("start_pose")) return false;
  const std::string table = where + ": [simulation.start_pose] ";
  const auto* pose = (*sim)["start_pose"].as_table();
  if (pose == nullptr) {
    throw std::invalid_argument(where +
                                ": [simulation.start_pose] must be a table "
                                "of x_m, y_m and yaw_rad");
  }
  for (auto&& [k, v] : *pose) {
    if (std::ranges::find(kStartPoseKeys, k.str()) == kStartPoseKeys.end()) {
      throw std::invalid_argument(table + "unknown key '" +
                                  std::string(k.str()) + "'");
    }
  }
  for (const std::string_view key : kStartPoseKeys) {
    const auto value = (*pose)[key].value<double>();
    if (!value || !std::isfinite(*value)) {
      throw std::invalid_argument(
          table + std::string(key) + " must be a finite number" +
          (pose->contains(key) ? std::string()
                               : " (a file that sets the start pose "
                                 "sets x_m, y_m and yaw_rad)"));
    }
  }
  return true;
}

// [field] in `document`, as set in `where` (the file that sets it, or
// "config" for a parsed table): refuses an unknown key and a missing length_m
// or width_m or one that is not a finite number above 0 (a file that sets the
// floor sets all of it, so a floor never mixes two files' keys), naming the
// key and `where`. CheckTopLevelKeys has refused a [field] that is not a
// table. Returns the floor `document` sets, if any.
std::optional<FieldConfig> CheckField(const toml::table& document,
                                      const std::string& where) {
  const auto* field = document["field"].as_table();
  if (field == nullptr) return std::nullopt;
  const std::string table = where + ": [field] ";
  for (auto&& [k, v] : *field) {
    if (std::ranges::find(kFieldKeys, k.str()) == kFieldKeys.end()) {
      throw std::invalid_argument(table + "unknown key '" +
                                  std::string(k.str()) + "'");
    }
  }
  const auto read = [&](std::string_view key) {
    const auto value = (*field)[key].value<double>();
    if (!value || !std::isfinite(*value) || !(*value > 0.0)) {
      throw std::invalid_argument(
          table + std::string(key) + " must be a finite number above 0" +
          (field->contains(key) ? std::string()
                                : " (a file that sets [field] sets length_m "
                                  "and width_m)"));
    }
    return *value;
  };
  return FieldConfig{.length_m = read("length_m"), .width_m = read("width_m")};
}

// The effective [simulation.start_pose] of `tbl` (checked) against its
// effective [field] (checked): (x_m, y_m) lies on the floor, edges included.
// `where` names the file that set the pose.
void CheckStartPoseOnFloor(const toml::table& tbl, const std::string& where) {
  const auto* pose = tbl["simulation"]["start_pose"].as_table();
  const std::optional<FieldConfig> field = CheckField(tbl, where);
  if (pose == nullptr || !field) return;
  const auto check = [&](const char* key, const char* extent_key,
                         double extent_m) {
    const double value = (*pose)[key].value<double>().value_or(0.0);
    if (!(value >= 0.0 && value <= extent_m)) {
      std::ostringstream message;
      message << where << ": [simulation.start_pose] " << key << " = " << value
              << " is off the [field] floor, which spans " << key << " 0 to "
              << extent_m << " ([field] " << extent_key << ")";
      throw std::invalid_argument(message.str());
    }
  };
  check("x_m", "length_m", field->length_m);
  check("y_m", "width_m", field->width_m);
}

// Checks `document`'s [simulation.mujoco] (read from `file`) and rewrites its
// paths against `file`'s directory; records in `sources` what `file` sets.
// The file that sets robot_model (or a non-empty field_model) sets the whole
// model, so robot_model_files / field_model_files without it in the same file
// is refused (an include's list would otherwise travel with another file's
// model).
void RebaseSimulationMujoco(toml::table& document, const std::string& file,
                            MujocoSources& sources) {
  namespace fs = std::filesystem;
  auto* sim = document["simulation"].as_table();
  if (sim == nullptr || !sim->contains("mujoco")) return;
  auto* mujoco = (*sim)["mujoco"].as_table();
  if (mujoco == nullptr) {
    throw std::invalid_argument(file + ": [simulation.mujoco] must be a table");
  }
  CheckSimulationMujoco(*mujoco, file, /*check_relative=*/true);
  const fs::path base = fs::path(file).parent_path();
  const auto rebase = [&](const std::string& path) {
    return (base.empty() ? fs::path(path) : base / path)
        .lexically_normal()
        .string();
  };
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
    mujoco->insert_or_assign("robot_model", rebase(*model));
    sources.robot_model = file;
  }
  if (const auto* files = (*mujoco)["robot_model_files"].as_array()) {
    toml::array rebased;
    for (auto&& entry : *files) {
      // CheckSimulationMujoco has refused an entry that is not a string.
      rebased.push_back(rebase(entry.value_exact<std::string>().value_or("")));
    }
    mujoco->insert_or_assign("robot_model_files", std::move(rebased));
  }
  if (field_model) {
    sources.field_model = file;
    if (!field_model->empty()) {
      mujoco->insert_or_assign("field_model", rebase(*field_model));
    }
  }
  if (const auto* files = (*mujoco)["field_model_files"].as_array()) {
    toml::array rebased;
    for (auto&& entry : *files) {
      rebased.push_back(rebase(entry.value_exact<std::string>().value_or("")));
    }
    mujoco->insert_or_assign("field_model_files", std::move(rebased));
  }
  if (auto* vision = (*mujoco)["vision"].as_table()) {
    sources.vision_table = file;
    if (const auto layout =
            (*vision)["field_layout"].value_exact<std::string>()) {
      vision->insert_or_assign("field_layout", rebase(*layout));
      sources.vision_field_layout = file;
    }
  }
}

// The effective [simulation.mujoco] of the merged `tbl` (already rebased):
// robot_model is required, and `data` sees the models and every listed file
// with its label (the file that set it and the key), so a build tool lists
// each (resolve.cc) before its absence is an error.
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
  if (const auto* files = (*mujoco)["robot_model_files"].as_array()) {
    for (std::size_t i = 0; i < files->size(); ++i) {
      const std::string label = sources.robot_model +
                                ": [simulation.mujoco] robot_model_files[" +
                                std::to_string(i) + "]";
      const std::string path =
          files->get(i)->value_exact<std::string>().value_or("");
      data(path, label);
      RequireRegularFile(label, path);
    }
  }
  if (const auto field = (*mujoco)["field_model"].value_exact<std::string>();
      field && !field->empty()) {
    const std::string field_label =
        sources.field_model + ": [simulation.mujoco] field_model";
    data(*field, field_label);
    RequireRegularFile(field_label, *field);
    if (const auto* files = (*mujoco)["field_model_files"].as_array()) {
      for (std::size_t i = 0; i < files->size(); ++i) {
        const std::string label = sources.field_model +
                                  ": [simulation.mujoco] field_model_files[" +
                                  std::to_string(i) + "]";
        const std::string path =
            files->get(i)->value_exact<std::string>().value_or("");
        data(path, label);
        RequireRegularFile(label, path);
      }
    }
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
  if (!sim.contains("mujoco")) return std::nullopt;
  const auto* mujoco = sim["mujoco"].as_table();
  if (mujoco == nullptr) {
    throw std::invalid_argument("[simulation.mujoco] must be a table");
  }
  // ResolveRobotConfig has refused absolute and '..' traversal paths and
  // resolved the rest (which may then be absolute); a parsed string keeps
  // paths relative to the working directory and is checked here.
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
  // CheckSimulationMujoco has refused a seed that is not a non-negative
  // integer.
  if (const auto seed = (*mujoco)["seed"].value_exact<std::int64_t>()) {
    m.seed = static_cast<std::uint64_t>(*seed);
  }
  m.sleeping = Read<bool>(*mujoco, "sleeping", m.sleeping);
  RequireRegularFile("config: [simulation.mujoco] robot_model", m.robot_model);
  if (const auto* files = (*mujoco)["robot_model_files"].as_array()) {
    for (std::size_t i = 0; i < files->size(); ++i) {
      m.robot_model_files.push_back(
          files->get(i)->value_exact<std::string>().value_or(""));
      RequireRegularFile("config: [simulation.mujoco] robot_model_files[" +
                             std::to_string(i) + "]",
                         m.robot_model_files.back());
    }
  }
  if (!m.field_model.empty()) {
    RequireRegularFile("config: [simulation.mujoco] field_model",
                       m.field_model);
    if (const auto* files = (*mujoco)["field_model_files"].as_array()) {
      for (std::size_t i = 0; i < files->size(); ++i) {
        m.field_model_files.push_back(
            files->get(i)->value_exact<std::string>().value_or(""));
        RequireRegularFile("config: [simulation.mujoco] field_model_files[" +
                               std::to_string(i) + "]",
                           m.field_model_files.back());
      }
    }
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
    m.vision = std::move(v);
  }
  return m;
}

}  // namespace talos::config::internal
