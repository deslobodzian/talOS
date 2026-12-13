#include "frc/driver/driver_controls.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

#include "talOS/configuration/xbox_symbols.h"
#include "talOS/driver_station/driver_station.h"

namespace driver {
namespace {

[[noreturn]] void BadControlParam(const talos::Node& node, const char* key,
                                  const std::string& problem) {
  const std::string name{node.name()};
  throw std::invalid_argument(name + ": parameter '" + key + "' " + problem +
                              " in [subsystems." + name + "]");
}

int ReadPortParam(const talos::Node& node) {
  constexpr auto kMaxPort =
      static_cast<std::int64_t>(talos::driver_station::kMaxJoysticks - 1);
  const std::int64_t port =
      node.param<std::int64_t>("port", kDefaultDriverPort);
  if (port < 0 || port > kMaxPort) {
    BadControlParam(node, "port",
                    "must be in [0, " + std::to_string(kMaxPort) + "]");
  }
  return static_cast<int>(port);
}

int ReadAxisParam(const talos::Node& node, const char* key, int fallback) {
  constexpr auto kMaxAxis =
      static_cast<std::int64_t>(talos::driver_station::kMaxAxes - 1);
  std::optional<std::int64_t> int_value;
  bool int_type_mismatch = false;
  try {
    int_value = node.optional_param<std::int64_t>(key);
  } catch (const std::invalid_argument&) {
    int_type_mismatch = true;
  }
  if (!int_type_mismatch) {
    if (!int_value) return fallback;
    if (*int_value < 0 || *int_value > kMaxAxis) {
      BadControlParam(node, key,
                      "must be in [0, " + std::to_string(kMaxAxis) + "]");
    }
    return static_cast<int>(*int_value);
  }
  std::optional<std::string> symbol;
  try {
    symbol = node.optional_param<std::string>(key);
  } catch (const std::invalid_argument&) {
    BadControlParam(node, key,
                    "must be an integer in [0, " + std::to_string(kMaxAxis) +
                        "] or an Xbox axis name (" +
                        std::string{talos::config::kXboxAxisNamesList} + ")");
  }
  if (!symbol) return fallback;
  if (const auto index = talos::config::ParseXboxAxisName(*symbol)) {
    return *index;
  }
  BadControlParam(node, key,
                  "has unknown Xbox axis '" + *symbol + "' (valid: " +
                      std::string{talos::config::kXboxAxisNamesList} + ")");
}

double ReadSlowModeScaleParam(const talos::Node& node, const char* key,
                              double fallback) {
  const double value = node.param(key, fallback);
  if (!std::isfinite(value) || value <= 0.0 || value > 1.0) {
    BadControlParam(node, key, "must be finite and in (0, 1]");
  }
  return value;
}

}  // namespace

DriverControls ReadDriverControls(const talos::Node& node) {
  DriverControls controls{};
  controls.port = ReadPortParam(node);
  controls.forward_axis_index =
      ReadAxisParam(node, "forward_axis_index", kDefaultForwardAxisIndex);
  controls.strafe_axis_index =
      ReadAxisParam(node, "strafe_axis_index", kDefaultStrafeAxisIndex);
  controls.turn_axis_index =
      ReadAxisParam(node, "turn_axis_index", kDefaultTurnAxisIndex);
  controls.invert_forward = node.param("invert_forward", true);
  controls.invert_strafe = node.param("invert_strafe", true);
  controls.invert_turn = node.param("invert_turn", true);
  controls.rezero_button_id = ValidateJoystickButtonParam(
      node, "rezero_button_id", kDefaultRezeroButtonId);
  controls.slow_mode_button_id = ValidateJoystickButtonParam(
      node, "slow_mode_button_id", kDisabledButtonId);
  controls.slow_mode_linear_scale = ReadSlowModeScaleParam(
      node, "slow_mode_linear_scale", kDefaultSlowModeLinearScale);
  controls.slow_mode_angular_scale = ReadSlowModeScaleParam(
      node, "slow_mode_angular_scale", kDefaultSlowModeAngularScale);
  controls.robot_relative_button_id = ValidateJoystickButtonParam(
      node, "robot_relative_button_id", kDisabledButtonId);
  return controls;
}

TeleopDriveInput BuildTeleopDriveInput(const talos::DriverStation& ds,
                                       const DriverControls& controls,
                                       const TeleopDriveOverrides& overrides) {
  TeleopDriveInput input{};
  input.ds_enabled = ds.enabled() && !ds.estop();
  input.ds_teleop = ds.teleop();
  input.omega_override_radps = overrides.omega_override_radps;
  input.heading_override_rad = overrides.heading_override_rad;
  input.alliance_red =
      overrides.alliance_flip &&
      ds.alliance() == talos::driver_station::Alliance::kRed;

  if (controls.port < 0 ||
      controls.port >= static_cast<int>(talos::driver_station::kMaxJoysticks)) {
    input.stick_connected = false;
    input.field_oriented_override = overrides.field_oriented_override;
    return input;
  }

  const talos::Joystick stick =
      ds.joystick(static_cast<std::size_t>(controls.port));
  input.stick_connected = stick.connected();
  const double raw_forward = stick.axis(controls.forward_axis_index);
  const double raw_strafe = stick.axis(controls.strafe_axis_index);
  const double raw_turn = stick.axis(controls.turn_axis_index);
  input.stick = StickInput{
      .x_norm = controls.invert_forward ? -raw_forward : raw_forward,
      .y_norm = controls.invert_strafe ? -raw_strafe : raw_strafe,
      .rotation_norm = controls.invert_turn ? -raw_turn : raw_turn,
  };
  input.rezero_pressed = controls.rezero_button_id > 0 &&
                         stick.button(controls.rezero_button_id);

  const bool slow_mode = controls.slow_mode_button_id > 0 &&
                         stick.button(controls.slow_mode_button_id);
  input.linear_scale = slow_mode ? controls.slow_mode_linear_scale : 1.0;
  input.angular_scale = slow_mode ? controls.slow_mode_angular_scale : 1.0;

  const bool robot_relative = controls.robot_relative_button_id > 0 &&
                              stick.button(controls.robot_relative_button_id);
  input.field_oriented_override = robot_relative
                                      ? std::optional<bool>{false}
                                      : overrides.field_oriented_override;
  return input;
}

}  // namespace driver
