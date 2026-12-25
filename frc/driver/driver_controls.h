#pragma once

// Config-driven joystick port, axis, inversion, and button mappings for
// driver::TeleopDrive. Reads validated subsystem TOML parameters (supporting
// both numeric IDs and case-insensitive symbolic Xbox names) and converts a
// talos::DriverStation snapshot into a fail-closed TeleopDriveInput.

#include <optional>

#include "frc/driver/teleop_drive.h"
#include "talOS/configuration/xbox_symbols.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"

namespace driver {

inline constexpr int kDefaultDriverPort = 0;
inline constexpr int kDefaultForwardAxisIndex = talos::config::kXboxAxisLeftY;
inline constexpr int kDefaultStrafeAxisIndex = talos::config::kXboxAxisLeftX;
inline constexpr int kDefaultTurnAxisIndex = 2;
inline constexpr int kDefaultRezeroButtonId = talos::config::kXboxButtonY;
inline constexpr int kDisabledButtonId = 0;
inline constexpr double kDefaultSlowModeLinearScale = 0.35;
inline constexpr double kDefaultSlowModeAngularScale = 0.35;

struct DriverControls {
  int port{kDefaultDriverPort};
  int forward_axis_index{kDefaultForwardAxisIndex};
  int strafe_axis_index{kDefaultStrafeAxisIndex};
  int turn_axis_index{kDefaultTurnAxisIndex};
  bool invert_forward{true};
  bool invert_strafe{true};
  bool invert_turn{true};
  int rezero_button_id{kDefaultRezeroButtonId};
  int slow_mode_button_id{kDisabledButtonId};
  double slow_mode_linear_scale{kDefaultSlowModeLinearScale};
  double slow_mode_angular_scale{kDefaultSlowModeAngularScale};
  int robot_relative_button_id{kDisabledButtonId};

  bool operator==(const DriverControls&) const = default;
};

struct TeleopDriveOverrides {
  std::optional<bool> field_oriented_override;
  std::optional<double> omega_override_radps;
  std::optional<double> heading_override_rad;
  // False drives from the Blue Alliance station's view on either alliance.
  bool alliance_flip{true};
};

// Reads and validates optional joystick mapping parameters from `node`'s
// subsystem table. Axis and button keys accept either numeric indices/IDs or
// case-insensitive symbolic Xbox names. Throws std::invalid_argument naming
// the offending key on any invalid or out-of-range setting.
DriverControls ReadDriverControls(const talos::Node& node);

// Builds a complete TeleopDriveInput from the latest Driver Station packet and
// configured DriverControls. Fails closed on e-stop (!ds.estop()) or an
// out-of-range port, applies slow-mode scaling while slow_mode_button_id is
// held, and forces robot-relative driving while robot_relative_button_id is
// held.
TeleopDriveInput BuildTeleopDriveInput(
    const talos::DriverStation& ds, const DriverControls& controls,
    const TeleopDriveOverrides& overrides = {});

}  // namespace driver
