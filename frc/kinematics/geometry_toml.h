#pragma once

// Raw TOML overload of BuildSwerveGeometry, kept separate from geometry.h so
// drivetrain and robot callers do not pull toml.hpp into their translation
// units.

#include <string_view>

#include "frc/kinematics/geometry.h"
#include "talOS/configuration/config_toml.h"

namespace drivetrain {

SwerveGeometry BuildSwerveGeometry(const talos::config::RobotConfig& config,
                                   std::string_view subsystem,
                                   const toml::table& geometry);

}  // namespace drivetrain
