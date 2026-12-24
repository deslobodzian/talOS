#pragma once

// Builds SwerveGeometry from [subsystems.<name>.geometry] in the robot
// configuration. Modules name their devices, and every name is checked
// against this subsystem's devices here, so a typo or a crossed encoder fails
// at startup rather than as one module chasing another's azimuth.
//
// Include frc/kinematics/geometry_toml.h for the raw toml::table overload.

#include <string_view>

#include "frc/kinematics/swerve.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"

namespace drivetrain {
namespace detail {

// A drive-steer couple ratio (CTRE's CoupleRatio): drive-rotor rotations per
// module rotation with the wheel held, signed. Published coaxial modules are
// about 3 to 4; one beyond kMaxCoupleRatio is a typo (in wheel rotations it
// would be several per module rotation).
inline constexpr double kMaxCoupleRatio = 10.0;

}  // namespace detail

// `subsystem`'s motor `name`; throws when it owns none by that name.
const talos::hardware::MotorConfig& SubsystemMotor(
    const talos::config::RobotConfig& config, std::string_view subsystem,
    std::string_view name);

// `subsystem`'s CANcoder `name`; throws when it owns none by that name.
const talos::hardware::SensorConfig& SubsystemCANcoder(
    const talos::config::RobotConfig& config, std::string_view subsystem,
    std::string_view name);

SwerveGeometry BuildSwerveGeometry(const talos::config::RobotConfig& config,
                                   std::string_view subsystem);

// Declares to `node`'s --describe every [geometry] key BuildSwerveGeometry
// reads, by reading it with Node::param (the launcher refuses a subsystem
// key no node reads). Called only after BuildSwerveGeometry accepted the
// table, so every present key already has the type read here, and the one
// parser stays BuildSwerveGeometry's. A key it reads but this does not
// declare fails the launch, not silently.
void DeclareSwerveGeometry(const talos::Node& node);

// The geometry of the subsystem `node` runs as, from its config, with its
// keys declared (DeclareSwerveGeometry).
SwerveGeometry LoadSwerveGeometry(talos::Node& node);

}  // namespace drivetrain
