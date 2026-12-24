#pragma once

// Package-private helpers shared across auto_discovery.cc,
// auto_discovery_demo.cc, and auto_discovery_model.cc.

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "frc/trajectory/swerve_dynamics.h"
#include "studio/auto/auto_discovery.h"
#include "talOS/configuration/config_parser.h"

namespace studio::auto_builder::internal {

RobotFootprint ComputeRobotFootprint(
    const frc::trajectory::SwerveDynamicModel& dynamics,
    const std::vector<talos::config::SimulationSwerveModule>& sim_modules,
    const toml::table* chassis_tbl,
    const toml::table* drivetrain_geometry_tbl = nullptr,
    const std::optional<std::filesystem::path>& mujoco_robot_model_path =
        std::nullopt);

std::optional<std::filesystem::path> FindVisionLayoutPath(
    const talos::config::RobotConfig& cfg,
    const std::filesystem::path& config_dir,
    const std::map<std::string, std::filesystem::path>& subsystem_files);

void PopulateDynamicsFromConfig(const talos::config::RobotConfig& cfg,
                                WorkspaceState& state);

}  // namespace studio::auto_builder::internal
