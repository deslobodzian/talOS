#include "talOS/configuration/config_parser.h"

#include <algorithm>
#include <array>
#include <exception>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser_internal.h"

namespace talos::config {

namespace {

using ReaderCallback = std::function<toml::table(const std::string&)>;

// Where each [trajectories] entry (by name) was set, for the errors of the
// check that runs once files are merged.
using TrajectorySources = std::map<std::string, std::string>;

// A subsystem file (or its defaults file) before merging, so the error names
// the file that holds the key: its top level and its [subsystem] header both
// land in the subsystem's table.
void CheckSubsystemFileKeys(const toml::table& file, const std::string& path) {
  internal::CheckSubsystemKeys(file, path);
  if (const auto* header = file["subsystem"].as_table()) {
    internal::CheckSubsystemKeys(*header, path + " [subsystem]");
  }
}

// Framework section tables belong at a subsystem file's top level, not under
// [subsystem], and no key may be set in both [subsystem] and the top level:
// otherwise ExpandManifest's top-level pass would silently overwrite the
// [subsystem] value.
void CheckSubsystemFileHeader(const toml::table& document,
                              const std::string& file) {
  if (!document.contains("subsystem")) return;
  const auto* header = document["subsystem"].as_table();
  if (header == nullptr) {
    throw std::invalid_argument(file + ": [subsystem] must be a table");
  }
  static constexpr std::array<std::string_view, 11> kTopLevelOnlySections = {
      "targets",     "teleop",         "motors",          "sensors",
      "encoders",    "digital_inputs", "digital_outputs", "analog_inputs",
      "pwm_outputs", "leds",           "trajectories",
  };
  for (const std::string_view section : kTopLevelOnlySections) {
    if (header->contains(section)) {
      throw std::invalid_argument(
          file + ": [subsystem." + std::string(section) +
          "] is not read; put the entries in a top-level [" +
          std::string(section) + "] table");
    }
  }
  for (auto&& [k, v] : *header) {
    const std::string_view key = k.str();
    if (key == "name" || key == "defaults") continue;
    if (document.contains(key)) {
      throw std::invalid_argument(file + ": duplicate key '" +
                                  std::string(key) +
                                  "' set in both [subsystem] and top level");
    }
  }
}

void MergeTrajectorySources(
    std::map<std::string, TrajectorySources>& target,
    std::map<std::string, TrajectorySources>& overrides) {
  for (auto& [subsystem, entries] : overrides) {
    for (auto& [entry, where] : entries) {
      target[subsystem].insert_or_assign(entry, std::move(where));
    }
  }
}

// Rewrites `holder`'s [trajectories] paths relative to `file`'s directory,
// validating each entry, and records into `sources` where each was set
// (`where`). Existence is checked later, on the merged result, so an entry a
// later file overrides is never required or listed.
void RebaseTrajectories(toml::table& holder, const std::string& file,
                        const std::string& where, TrajectorySources& sources) {
  const std::filesystem::path base = std::filesystem::path(file).parent_path();
  auto entries = internal::ReadTrajectories(holder, where);
  auto* section = holder["trajectories"].as_table();
  if (section == nullptr) return;
  for (auto& [name, path] : entries) {
    section->insert_or_assign(name, internal::ResolveRelativePath(base, path));
    sources.insert_or_assign(name, where);
  }
}

// The effective entries of `holder`'s [trajectories] (already rebased):
// `data` sees each path with its label (where it was set and
// trajectories.<name>), so a build tool can list it (resolve.cc) before its
// absence is an error; then the file must exist.
void RequireTrajectories(const toml::table& holder,
                         const TrajectorySources& sources,
                         const std::string& fallback,
                         const internal::DataFileCallback& data) {
  for (const auto& [name, path] :
       internal::ReadTrajectories(holder, fallback)) {
    const auto source = sources.find(name);
    const std::string& where =
        source == sources.end() ? fallback : source->second;
    data(path, where + ": trajectories." + name);
    internal::RequireTrajectoryFile(where, name, path);
  }
}

// The [subsystems.<name>] tables of one robot file: rebased, with where each
// entry was set recorded per subsystem (a later call overrides).
void RebaseSubsystemTablesTrajectories(
    toml::table& document, const std::string& file,
    std::map<std::string, TrajectorySources>& sources) {
  if (auto* subs = document["subsystems"].as_table()) {
    for (auto&& [name, value] : *subs) {
      if (auto* sub = value.as_table()) {
        const std::string subsystem{name.str()};
        RebaseTrajectories(*sub, file, file + " [subsystems." + subsystem + "]",
                           sources[subsystem]);
      }
    }
  }
}

// [studio] file fields (`dashboard`, `field_glb`, `robot_glb`) name paths
// relative to the file that sets them: rewrites `key` in `document` (read
// from `file`) against `file`'s directory and returns `file`, or "" when unset.
std::string RebaseStudioFileField(toml::table& document,
                                  const std::string& file,
                                  std::string_view key) {
  auto* studio = document["studio"].as_table();
  if (studio == nullptr || !studio->contains(key)) return {};
  const auto value = (*studio)[key].value_exact<std::string>();
  if (!value || value->empty()) {
    throw std::invalid_argument(file + ": [studio] " + std::string{key} +
                                " must be a non-empty string path");
  }
  internal::CheckNoNulByte(*value, file + ": [studio] " + std::string{key});
  const std::filesystem::path base = std::filesystem::path(file).parent_path();
  studio->insert_or_assign(key, internal::ResolveRelativePath(base, *value));
  return file;
}

constexpr int kMaxMergeDepth = 512;

void MergeTables(toml::table& base, const toml::table& over, int depth = 0) {
  if (depth > kMaxMergeDepth) {
    throw std::invalid_argument("configuration table nesting exceeds limit");
  }
  for (auto&& [k, v] : over) {
    if (const auto* over_sub = v.as_table()) {
      if (auto* base_sub = base[k.str()].as_table()) {
        MergeTables(*base_sub, *over_sub, depth + 1);
        continue;
      }
    }
    base.insert_or_assign(std::string(k.str()), v);
  }
}

// Replaces a [[subsystems]] manifest with the canonical [subsystems.<name>]
// view: each listed file's [subsystem] scalars (minus the name) plus its
// other top-level tables, then the entry's optional `node` over the file's.
// Validation then runs once over the merged view, so splitting files cannot
// weaken a check.
void NormalizeManifestPaths(toml::array& manifest,
                            const std::string& file_path) {
  namespace fs = std::filesystem;
  const fs::path base = fs::path(file_path).parent_path();
  if (base.empty()) return;
  for (auto&& entry_node : manifest) {
    auto* entry = entry_node.as_table();
    if (!entry) continue;
    for (const char* key : {"path", "defaults"}) {
      if (auto val = (*entry)[key].value<std::string_view>();
          val && !val->empty()) {
        const fs::path rel{std::string(*val)};
        if (!rel.is_absolute()) {
          entry->insert_or_assign(key, (base / rel).string());
        }
      }
    }
  }
}

void MergeManifests(toml::array& base_arr, const toml::array& child_arr,
                    const std::string& child_path) {
  toml::table seen_in_child;
  for (auto&& child_node : child_arr) {
    const auto* child_entry = child_node.as_table();
    auto name_view = child_entry
                         ? (*child_entry)["name"].value<std::string_view>()
                         : std::nullopt;
    if (!name_view || name_view->empty()) {
      throw std::invalid_argument("invalid [[subsystems]] entry in " +
                                  child_path + ": needs 'name'");
    }
    const std::string name(*name_view);
    if (seen_in_child.contains(name)) {
      throw std::invalid_argument("duplicate [[subsystems]] entry in " +
                                  child_path + ": '" + name + "'");
    }
    seen_in_child.insert_or_assign(name, true);

    toml::table* matched = nullptr;
    for (auto&& base_node : base_arr) {
      auto* base_entry = base_node.as_table();
      if (base_entry &&
          (*base_entry)["name"].value<std::string_view>() == name) {
        matched = base_entry;
        break;
      }
    }
    if (matched) {
      for (auto&& [k, v] : *child_entry) {
        matched->insert_or_assign(std::string(k.str()), v);
      }
    } else {
      base_arr.push_back(*child_entry);
    }
  }
}

toml::table ExpandManifest(
    const toml::array& manifest, const std::string& path, bool paths_normalized,
    const ReaderCallback& read, const internal::DataFileCallback& data,
    std::map<std::string, TrajectorySources>* deferred_sources = nullptr) {
  namespace fs = std::filesystem;
  const fs::path base = fs::path(path).parent_path();
  auto resolve_entry_path = [&](std::string_view p) {
    const fs::path rel{std::string(p)};
    if (paths_normalized || rel.is_absolute() || base.empty()) {
      return rel.string();
    }
    return (base / rel).string();
  };
  toml::table subs_view;
  for (auto&& entry_node : manifest) {
    const auto* entry = entry_node.as_table();
    auto name_view =
        entry ? (*entry)["name"].value<std::string_view>() : std::nullopt;
    auto rel_view =
        entry ? (*entry)["path"].value<std::string_view>() : std::nullopt;
    if (!name_view || !rel_view || name_view->empty() || rel_view->empty()) {
      throw std::invalid_argument("invalid [[subsystems]] entry in " + path +
                                  ": needs 'name' and 'path'");
    }
    const std::string name(*name_view);
    for (auto&& [k, v] : *entry) {
      if (k.str() != "name" && k.str() != "path" && k.str() != "node" &&
          k.str() != "defaults") {
        throw std::invalid_argument("unknown key '" + std::string(k.str()) +
                                    "' in [[subsystems]] entry '" + name +
                                    "' in " + path +
                                    " (expected name, path, node, defaults)");
      }
    }
    std::string node;
    if (entry->contains("node")) {
      node = internal::ReadNonEmpty(*entry, "node", "", "[[subsystems]] entry");
    }
    std::optional<std::string> entry_defaults;
    if (entry->contains("defaults")) {
      const std::string raw_defaults = internal::ReadNonEmpty(
          *entry, "defaults", "", "[[subsystems]] entry");
      internal::CheckNoNulByte(raw_defaults, path + ": [[subsystems]] entry '" +
                                                 name + "' defaults");
      entry_defaults = resolve_entry_path(raw_defaults);
    }
    internal::CheckNoNulByte(
        *rel_view, path + ": [[subsystems]] entry '" + name + "' path");
    const std::string file = resolve_entry_path(*rel_view);
    toml::table sub_file = read(file);
    CheckSubsystemFileKeys(sub_file, file);
    CheckSubsystemFileHeader(sub_file, file);
    TrajectorySources sources;
    RebaseTrajectories(sub_file, file, file, sources);

    const auto* header = sub_file["subsystem"].as_table();
    if (!header || (*header)["name"].value<std::string_view>() != name) {
      throw std::invalid_argument(
          file + ": [subsystem].name must match manifest entry '" + name + "'");
    }
    if (subs_view.contains(name)) {
      throw std::invalid_argument("duplicate [[subsystems]] entry in " + path +
                                  ": '" + name + "'");
    }
    std::optional<std::string> defaults_file;
    if (header->contains("defaults")) {
      const std::string raw_def =
          internal::ReadNonEmpty(*header, "defaults", "", "[subsystem]");
      internal::CheckNoNulByte(raw_def, file + ": [subsystem] defaults");
      defaults_file = internal::ResolveRelativePath(
          fs::path(file).parent_path(), raw_def, /*normalize=*/false);
    }
    if (entry_defaults) {
      defaults_file = *entry_defaults;
    }
    if (defaults_file) {
      toml::table merged = read(*defaults_file);
      CheckSubsystemFileKeys(merged, *defaults_file);
      CheckSubsystemFileHeader(merged, *defaults_file);
      if (const auto* def_header = merged["subsystem"].as_table();
          def_header != nullptr && def_header->contains("defaults")) {
        throw std::invalid_argument(
            *defaults_file + ": nested [subsystem] defaults is not supported");
      }
      TrajectorySources defaults_sources;
      RebaseTrajectories(merged, *defaults_file, *defaults_file,
                         defaults_sources);
      // The subsystem file's entries override its defaults' entries.
      for (auto& [entry_key, where] : sources) {
        defaults_sources.insert_or_assign(entry_key, std::move(where));
      }
      sources = std::move(defaults_sources);
      MergeTables(merged, sub_file);
      sub_file = std::move(merged);
      CheckSubsystemFileHeader(sub_file, file);
      header = sub_file["subsystem"].as_table();
    }
    // Only the effective entries, after any defaults or overlay merge, are
    // listed and required.
    if (deferred_sources != nullptr) {
      (*deferred_sources)[name] = std::move(sources);
    } else {
      RequireTrajectories(sub_file, sources, file, data);
    }
    toml::table view;
    if (header != nullptr) {
      for (auto&& [k, v] : *header) {
        if (k.str() != "name" && k.str() != "defaults") {
          view.insert_or_assign(std::string(k.str()), v);
        }
      }
    }
    for (auto&& [k, v] : sub_file) {
      if (k.str() != "subsystem")
        view.insert_or_assign(std::string(k.str()), v);
    }
    if (!node.empty()) view.insert_or_assign("node", node);
    subs_view.insert_or_assign(name, std::move(view));
  }
  return subs_view;
}

RobotConfig ParseRobotConfigTableImpl(toml::table tbl, bool validate_hardware,
                                      bool paths_resolved) {
  internal::CheckDocumentStructure(tbl);
  if (tbl.contains("include")) {
    throw std::invalid_argument(
        "top-level 'include' requires file resolution (ParseRobotConfig)");
  }
  RobotConfig result;
  MutableTomlData(result) = std::move(tbl);
  const toml::table& root = TomlData(result);

  internal::ParseRobotSection(root, result);
  internal::ParseStudioSection(root, result);

  const auto* subsystems_tbl = root["subsystems"].as_table();
  if (!subsystems_tbl) {
    throw std::invalid_argument("missing [subsystems] table");
  }

  std::vector<internal::RawDevice> raw_devices;
  internal::ParseSubsystemsSection(*subsystems_tbl, result, raw_devices);
  const internal::MotorMasters motor_masters =
      internal::ResolveHardwareDevices(raw_devices, *subsystems_tbl);

  // ResolveRobotConfig has checked each file's [field], naming the file; a
  // parsed table's is checked and its optional keepouts file loaded here.
  result.field = internal::ParseField(root, "config");
  internal::ParseSimulationSection(root, paths_resolved, motor_masters,
                                   result.simulation);

  internal::FinalizeHardwareConfig(raw_devices, validate_hardware, result);
  return result;
}

}  // namespace

RobotConfig ParseRobotConfigTable(toml::table tbl, bool validate_hardware) {
  return ParseRobotConfigTableImpl(std::move(tbl), validate_hardware,
                                   /*paths_resolved=*/true);
}

RobotConfig ParseRobotConfigString(std::string_view toml_content) {
  try {
    return ParseRobotConfigTableImpl(toml::parse(toml_content),
                                     /*validate_hardware=*/true,
                                     /*paths_resolved=*/false);
  } catch (const toml::parse_error& err) {
    throw std::invalid_argument(std::string("TOML parse error: ") + err.what());
  }
}

toml::table ResolveRobotConfig(const std::string& path,
                               const ReaderCallback& read_any,
                               const internal::DataFileCallback& data) {
  namespace fs = std::filesystem;
  // tools/check_commissioning.py finds robot configs by the `.toml` suffix,
  // so a config file of any other name is never read.
  const ReaderCallback read = [&read_any](const std::string& file) {
    if (!file.ends_with(".toml")) {
      throw std::invalid_argument(
          file +
          ": a robot config, include, subsystem or defaults file's name must "
          "end in .toml (tools/check_commissioning.py judges commits to "
          "*.toml configs only)");
    }
    return read_any(file);
  };
  toml::table tbl = read(path);
  internal::CheckDocumentStructure(tbl, path);
  // [subsystems.<name>.trajectories] in this file and its include: rebased
  // now, required once the include is merged, so an entry this file
  // overrides is never required.
  std::map<std::string, TrajectorySources> table_sources;
  RebaseSubsystemTablesTrajectories(tbl, path, table_sources);
  // Where the effective [studio] file paths were set: this file's keys win
  // over its include's.
  std::string dashboard_source = RebaseStudioFileField(tbl, path, "dashboard");
  std::string field_glb_source = RebaseStudioFileField(tbl, path, "field_glb");
  std::string robot_glb_source = RebaseStudioFileField(tbl, path, "robot_glb");
  // [simulation.mujoco]'s paths: this file's keys win over its include's.
  internal::MujocoSources mujoco_sources;
  internal::RebaseSimulationMujoco(tbl, path, mujoco_sources);
  // [simulation.start_pose]: this file's whole pose wins over its include's.
  std::string start_pose_source =
      internal::CheckSimulationStartPose(tbl, path) ? path : std::string();
  // [field]: this file's whole floor (including optional keepouts) wins over
  // its include's; each file's is checked and rebased here, naming it.
  const bool has_child_field = tbl.contains("field");
  std::string field_keepouts_source = internal::RebaseFieldKeepouts(tbl, path);
  if (auto* manifest = tbl["subsystems"].as_array()) {
    NormalizeManifestPaths(*manifest, path);
  }
  if (tbl.contains("include")) {
    const std::string inc_str =
        internal::ReadNonEmpty(tbl, "include", "", "top-level");
    const std::string inc_file = internal::ResolveRelativePath(
        fs::path(path).parent_path(), inc_str, /*normalize=*/false);
    toml::table base = read(inc_file);
    internal::CheckDocumentStructure(base, inc_file);
    const std::string base_dashboard =
        RebaseStudioFileField(base, inc_file, "dashboard");
    if (dashboard_source.empty()) dashboard_source = base_dashboard;
    const std::string base_field_glb =
        RebaseStudioFileField(base, inc_file, "field_glb");
    if (field_glb_source.empty()) field_glb_source = base_field_glb;
    const std::string base_robot_glb =
        RebaseStudioFileField(base, inc_file, "robot_glb");
    if (robot_glb_source.empty()) robot_glb_source = base_robot_glb;
    internal::MujocoSources base_mujoco;
    internal::RebaseSimulationMujoco(base, inc_file, base_mujoco);
    if (internal::CheckSimulationStartPose(base, inc_file) &&
        start_pose_source.empty()) {
      start_pose_source = inc_file;
    }
    const std::string base_field_keepouts =
        internal::RebaseFieldKeepouts(base, inc_file);
    if (has_child_field) {
      // This file's [field] replaces the include's whole floor and keepouts.
      base.erase("field");
    } else {
      field_keepouts_source = base_field_keepouts;
    }
    if (mujoco_sources.table.empty()) mujoco_sources.table = base_mujoco.table;
    if (mujoco_sources.robot_model.empty()) {
      mujoco_sources.robot_model = base_mujoco.robot_model;
    } else if (auto* base_model = base["simulation"]["mujoco"].as_table()) {
      // This file's model replaces the include's whole model, its files too.
      base_model->erase("robot_model_files");
    }
    if (mujoco_sources.field_model.empty()) {
      mujoco_sources.field_model = base_mujoco.field_model;
    } else if (auto* base_model = base["simulation"]["mujoco"].as_table()) {
      // This file's field_model (even "") replaces the include's field model
      // and its files.
      base_model->erase("field_model_files");
    }
    if (mujoco_sources.vision_table.empty()) {
      mujoco_sources.vision_table = base_mujoco.vision_table;
    }
    if (mujoco_sources.vision_field_layout.empty()) {
      mujoco_sources.vision_field_layout = base_mujoco.vision_field_layout;
    }
    std::map<std::string, TrajectorySources> base_sources;
    RebaseSubsystemTablesTrajectories(base, inc_file, base_sources);
    MergeTrajectorySources(base_sources, table_sources);
    table_sources = std::move(base_sources);
    if (base.contains("include")) {
      throw std::invalid_argument("nested 'include' is not supported in " +
                                  inc_file);
    }
    // A simulation-only config stays one in every config that includes it:
    // an override back to false would make simulation settings drivable.
    if (base["robot"]["simulation_only"].value_exact<bool>().value_or(false) &&
        !tbl["robot"]["simulation_only"].value_exact<bool>().value_or(true)) {
      throw std::invalid_argument(
          path +
          " sets [robot] simulation_only = false, but the file it "
          "includes, " +
          inc_file +
          ", sets it true; a simulation-only config cannot be included as "
          "a deployable one");
    }
    if (auto* base_manifest = base["subsystems"].as_array()) {
      NormalizeManifestPaths(*base_manifest, inc_file);
    }
    tbl.erase("include");
    if (auto* base_subs = base["subsystems"].as_array()) {
      if (auto* child_subs = tbl["subsystems"].as_array()) {
        MergeManifests(*base_subs, *child_subs, path);
        tbl.erase("subsystems");
      } else if (tbl["subsystems"].is_table()) {
        std::map<std::string, TrajectorySources> manifest_sources;
        base.insert_or_assign(
            "subsystems",
            ExpandManifest(*base_subs, inc_file, /*paths_normalized=*/true,
                           read, data, &manifest_sources));
        MergeTrajectorySources(manifest_sources, table_sources);
        table_sources = std::move(manifest_sources);
      }
    } else if (auto* base_tables = base["subsystems"].as_table()) {
      // The include's [subsystems.<name>] tables under this file's
      // [[subsystems]] entries: expand the entries beside them, which the
      // merge below would otherwise let replace every table. An entry over a
      // table has no defined winner, so it is refused.
      if (auto* child_subs = tbl["subsystems"].as_array()) {
        std::map<std::string, TrajectorySources> manifest_sources;
        toml::table expanded =
            ExpandManifest(*child_subs, path, /*paths_normalized=*/true, read,
                           data, &manifest_sources);
        for (auto&& [name, sub] : expanded) {
          if (base_tables->contains(name.str())) {
            throw std::invalid_argument(
                path + ": [[subsystems]] entry '" + std::string(name.str()) +
                "' names a subsystem " + inc_file + " defines as [subsystems." +
                std::string(name.str()) + "]; define it in one form");
          }
        }
        tbl.insert_or_assign("subsystems", std::move(expanded));
        for (auto& [subsystem, entries] : manifest_sources) {
          table_sources[subsystem] = std::move(entries);
        }
      }
    }
    MergeTables(base, tbl);
    tbl = std::move(base);
  }
  const auto require_studio_file = [&](const std::string& source,
                                       std::string_view key) {
    if (source.empty()) return;
    const std::string value = tbl["studio"][key].value_or(std::string{});
    const std::string context = source + ": [studio] " + std::string{key};
    data(value, context);
    internal::RequireRegularFile(context, value);
  };
  require_studio_file(dashboard_source, "dashboard");
  require_studio_file(field_glb_source, "field_glb");
  require_studio_file(robot_glb_source, "robot_glb");
  if (!field_keepouts_source.empty()) {
    const std::string keepouts_path =
        tbl["field"]["keepouts"].value_or(std::string{});
    const std::string context = field_keepouts_source + ": [field] keepouts";
    data(keepouts_path, context);
    internal::RequireRegularFile(context, keepouts_path);
  }
  internal::RequireSimulationMujoco(tbl, mujoco_sources, data);
  if (!start_pose_source.empty()) {
    internal::CheckStartPoseOnFloor(tbl, start_pose_source);
  }
  if (auto* subs = tbl["subsystems"].as_table()) {
    for (const auto& [subsystem, entries] : table_sources) {
      if (const auto* sub = (*subs)[subsystem].as_table()) {
        RequireTrajectories(*sub, entries,
                            path + " [subsystems." + subsystem + "]", data);
      }
    }
  }
  if (auto* manifest = tbl["subsystems"].as_array()) {
    tbl.insert_or_assign(
        "subsystems",
        ExpandManifest(*manifest, path, /*paths_normalized=*/true, read, data));
  }
  return tbl;
}

RobotConfig ParseRobotConfig(const std::string& path) {
  return ParseRobotConfigTable(ResolveRobotConfig(path));
}

std::vector<std::string> SubsystemKeyFiles(const std::string& path,
                                           std::string_view subsystem,
                                           std::string_view key) {
  std::vector<std::string> out;
  const auto read = [&](const std::string& file) {
    toml::table document = detail::ParseTomlFile(file);
    bool sets = false;
    if (const auto* tables = document["subsystems"].as_table()) {
      if (const auto* table = (*tables)[subsystem].as_table()) {
        sets = static_cast<bool>(table->at_path(key));
      }
    } else if (const auto* header = document["subsystem"].as_table()) {
      const auto name = (*header)["name"].value<std::string_view>();
      sets = (!name || *name == subsystem) &&
             (document.at_path(key) || header->at_path(key));
    }
    if (sets && std::ranges::find(out, file) == out.end()) out.push_back(file);
    return document;
  };
  try {
    ResolveRobotConfig(path, read);
  } catch (const std::exception&) {
    return {};
  }
  return out;
}

struct RawTomlTable {
  toml::table table;
};

TomlTableHandle::TomlTableHandle()
    : storage_(std::make_unique<RawTomlTable>()) {}

TomlTableHandle::~TomlTableHandle() = default;

TomlTableHandle::TomlTableHandle(const TomlTableHandle& other)
    : storage_(std::make_unique<RawTomlTable>(
          other.storage_ ? *other.storage_ : RawTomlTable{})) {}

TomlTableHandle& TomlTableHandle::operator=(const TomlTableHandle& other) {
  if (this != &other) {
    storage_ = std::make_unique<RawTomlTable>(other.storage_ ? *other.storage_
                                                             : RawTomlTable{});
  }
  return *this;
}

TomlTableHandle::TomlTableHandle(TomlTableHandle&& other) noexcept = default;

TomlTableHandle& TomlTableHandle::operator=(TomlTableHandle&& other) noexcept =
    default;

const toml::table& TomlData(const RobotConfig& config) {
  static const toml::table kEmpty;
  return config.raw_toml.raw() ? config.raw_toml.raw()->table : kEmpty;
}

toml::table& MutableTomlData(RobotConfig& config) {
  if (!config.raw_toml.raw()) {
    config.raw_toml = TomlTableHandle{};
  }
  return config.raw_toml.raw()->table;
}

const hardware::Devices* RobotConfig::GetDevices(
    const std::string& subsystem) const {
  const auto it = subsystems.find(subsystem);
  if (it != subsystems.end()) return &it->second;
  return nullptr;
}

const toml::table* GetSubsystemTable(const RobotConfig& config,
                                     const std::string& subsystem,
                                     const std::string& section) {
  if (const auto* subs = TomlData(config)["subsystems"].as_table()) {
    if (const auto* sub = (*subs)[subsystem].as_table()) {
      if (section.empty()) return sub;
      return (*sub)[section].as_table();
    }
  }
  return nullptr;
}

const TargetPolicy& RobotConfig::TargetsFor(std::string_view subsystem) const {
  const auto it = subsystem_targets.find(subsystem);
  return it != subsystem_targets.end() ? it->second : targets;
}

}  // namespace talos::config
