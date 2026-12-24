#pragma once

// Raw toml++ accessors and TOML-level resolution/parsing APIs for RobotConfig.
//
// Split from talOS/configuration/config_parser.h so the ~90 translation units
// that only read typed RobotConfig fields do not parse toml.hpp (~88k lines).
// Include this header only when inspecting raw TOML tables or resolving files.

#include <functional>
#include <string>

#include "talOS/configuration/config_parser.h"
#include "toml.hpp"

namespace talos::config {

namespace detail {

// Read and parse one TOML file; every error names the file.
toml::table ParseTomlFile(const std::string& path);

}  // namespace detail

// Read-only view of the resolved TOML document backing `config`.
const toml::table& TomlData(const RobotConfig& config);

// Mutable access to the resolved TOML document backing `config` (tests and
// parser internals).
toml::table& MutableTomlData(RobotConfig& config);

// Returns [subsystems.<subsystem>] (or its nested `section` table when
// non-empty), or nullptr if absent.
const toml::table* GetSubsystemTable(const RobotConfig& config,
                                     const std::string& subsystem,
                                     const std::string& section = "");

// Parses the canonical single-file view. raw_toml keeps the table, which is
// what GetSubsystemTable answers from. Build-time resolution can parse an
// incomplete hardware inventory; only runtime requires a deployable inventory.
RobotConfig ParseRobotConfigTable(toml::table tbl,
                                  bool validate_hardware = true);

// Resolve once for runtime and build tools. Readers may track dependencies or
// supply pending file contents without changing include/manifest semantics.
// A config file (`path`, its include, subsystem and defaults files) whose
// name does not end in `.toml` is refused before `read` sees it.
// `data(path, label)` sees every non-config data file the config names (the
// effective [trajectories] entries, [studio] dashboard, field_glb, robot_glb,
// [field] keepouts, [simulation.mujoco] robot_model, robot_model_files,
// field_model, field_model_files, and [simulation.mujoco.vision] field_layout),
// resolved against the file that names it, with a label naming that file and
// the key, before config load requires it to exist.
toml::table ResolveRobotConfig(
    const std::string& path,
    const std::function<toml::table(const std::string&)>& read =
        detail::ParseTomlFile,
    const std::function<void(const std::string&, const std::string&)>& data =
        detail::IgnoreDataFile);

}  // namespace talos::config
