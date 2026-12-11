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
#include <vector>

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

void CheckModelFileArray(
    const toml::table& mujoco, const char* key, const std::string& table,
    const std::function<void(const toml::node&, const std::string&)>& check) {
  const auto* files = OptionalArray(
      mujoco, key, table + key + " must be an array of string paths");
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
  CheckAllowedKeys(mujoco, ctx,
                   {"robot_model", "robot_model_files", "field_model",
                    "field_model_files", "seed", "sleeping", "vision"});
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
  CheckModelFileArray(mujoco, "robot_model_files", table, check_path);
  if (const auto* field = mujoco.get("field_model")) {
    const auto value = field->value_exact<std::string>();
    if (!value) {
      throw std::invalid_argument(table + "field_model must be a string path");
    }
    if (!value->empty()) {
      check_rel_path(*value, "field_model", table);
    }
  }
  CheckModelFileArray(mujoco, "field_model_files", table, check_path);
  (void)ReadNonNegativeSeed(mujoco, table + "seed");
  if (const auto* sleeping = mujoco.get("sleeping");
      sleeping != nullptr && !sleeping->is_boolean()) {
    throw std::invalid_argument(table + "sleeping must be true or false");
  }
  const std::string vision_ctx = where + ": [simulation.mujoco.vision]";
  const auto* vision = OptionalTable(mujoco, "vision", vision_ctx);
  if (vision == nullptr) return;
  const std::string vision_table = vision_ctx + " ";
  CheckAllowedKeys(*vision, vision_ctx,
                   {"field_layout", "tag_size_m", "cameras"});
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
      throw std::invalid_argument(vision_table +
                                  "tag_size_m must be a finite number above 0");
    }
  }
  if (const auto* cameras = OptionalArray(
          *vision, "cameras",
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
  CheckAllowedKeys(*pose, ctx, {"x_m", "y_m", "yaw_rad"});
  for (const std::string_view key : kStartPoseKeys) {
    const auto value = (*pose)[key].value<double>();
    if (!value || !std::isfinite(*value)) {
      throw std::invalid_argument(
          ctx + " " + std::string(key) + " must be a finite number" +
          (pose->contains(key) ? std::string()
                               : " (a file that sets the start pose "
                                 "sets x_m, y_m and yaw_rad)"));
    }
  }
  return true;
}

std::optional<FieldConfig> CheckField(const toml::table& document,
                                      const std::string& where) {
  const auto* field = document["field"].as_table();
  if (field == nullptr) return std::nullopt;
  const std::string ctx = where + ": [field]";
  CheckAllowedKeys(*field, ctx, {"length_m", "width_m"});
  const auto read = [&](std::string_view key) {
    const auto value = (*field)[key].value<double>();
    if (!value || !std::isfinite(*value) || !(*value > 0.0)) {
      throw std::invalid_argument(
          ctx + " " + std::string(key) + " must be a finite number above 0" +
          (field->contains(key) ? std::string()
                                : " (a file that sets [field] sets length_m "
                                  "and width_m)"));
    }
    return *value;
  };
  return FieldConfig{.length_m = read("length_m"), .width_m = read("width_m")};
}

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
  RequireRegularFile("config: [simulation.mujoco] robot_model", m.robot_model);
  CollectRequiredModelFiles(*mujoco, "robot_model_files", m.robot_model_files);
  if (!m.field_model.empty()) {
    RequireRegularFile("config: [simulation.mujoco] field_model",
                       m.field_model);
    CollectRequiredModelFiles(*mujoco, "field_model_files",
                              m.field_model_files);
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
