#pragma once

// Subsystem target-lane arbitration policies and declarative teleop binding
// descriptions. Zero TOML or hardware dependencies so teleop and driver
// libraries can include this header without pulling toml.hpp or
// hardware/config.h into their compile sandboxes.

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace talos::config {

// Which target lanes (/<sub>/target/<source>) drive a subsystem in each
// Driver Station mode, highest priority first. [robot.targets] sets the
// default for every subsystem; a subsystem's own [targets] table (in a
// single-file config, [subsystems.<name>.targets]) replaces the modes it
// lists.
struct TargetPolicy {
  std::vector<std::string> teleop{"teleop"};
  std::vector<std::string> autonomous{"auto"};
  std::vector<std::string> test{};  // pit tests opt in: test = ["test"]

  // Every source named by any mode, once, in the order teleop, autonomous,
  // test list them.
  std::vector<std::string> Sources() const;

  bool operator==(const TargetPolicy&) const = default;
};

using TeleopValue = std::variant<bool, int64_t, double, std::string>;

// The narrowest teleop axis deadband config load accepts, and the default of
// a binding that states none, as a fraction of full stick. A binding's one
// deadband is both its output dead zone and the band it must return to
// before teleop arms (talOS/teleop/deadband.h): a real stick rests a few
// counts off zero, so a narrower band could keep teleop from ever arming.
inline constexpr double kTeleopMinDeadbandFrac = 0.05;

struct TeleopBinding {
  int port{0};
  std::optional<int> button;
  std::optional<int> axis;
  std::optional<int> pov;
  int pov_index{0};
  // Optional finite non-zero threshold in [-1.0, 1.0] turning an axis binding
  // into a digital trigger (active when axis >= threshold for positive, or
  // axis <= threshold for negative).
  std::optional<double> threshold;
  // Optional 1-based joystick button (1..kMaxButtons, 0 = none) that must be
  // held on `port` for a button, POV, or thresholded-axis binding to activate.
  int modifier_button{0};
  // Optional mutually exclusive group name for `on_toggle` bindings within the
  // same subsystem: toggling one ON clears all other bindings in the group.
  std::string radio_group;
  std::vector<std::pair<std::string, TeleopValue>> on_toggle;
  std::vector<std::pair<std::string, TeleopValue>> while_held;
  std::vector<std::pair<std::string, TeleopValue>> on_press;
  std::string field;
  double scale{1.0};
  double deadband_frac{kTeleopMinDeadbandFrac};

  bool operator==(const TeleopBinding&) const = default;
};

}  // namespace talos::config
