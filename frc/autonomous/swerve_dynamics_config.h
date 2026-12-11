#pragma once

// Authoritative robot.toml -> SwerveDynamicModel loader shared by autonomous
// control nodes and offline tooling (such as Studio's auto builder) without
// pulling in talOS/node, RTMS, or IPC dependencies.

#include <optional>

#include "frc/trajectory/swerve_dynamics.h"

namespace talos::config {
struct RobotConfig;
}  // namespace talos::config

namespace frc::autonomous {

// Builds a validated SwerveDynamicModel from `[simulation]` and
// `[subsystems.drivetrain]` in `config` when chassis mass, 3..4 swerve module
// coordinates, wheel radius, and drive motor specs are present; returns
// std::nullopt when any required section is absent (e.g. minimal configs).
// Throws std::invalid_argument if present dynamics parameters are invalid.
std::optional<frc::trajectory::SwerveDynamicModel> LoadSwerveDynamicsFromConfig(
    const talos::config::RobotConfig& config);

}  // namespace frc::autonomous
