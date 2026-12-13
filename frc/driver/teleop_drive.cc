#include "frc/driver/teleop_drive.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <format>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

#include "drivetrain/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/xbox_symbols.h"

namespace driver {

namespace {

constexpr double kDefaultMaxLinearMps = 4.0;
constexpr double kDefaultMaxAngularRadps = 6.0;
constexpr double kDefaultHeadingTimeoutS = 0.1;
constexpr double kMicrosecondsPerSecond = 1e6;

}  // namespace

[[noreturn]] void TeleopDrive::BadParameter(const talos::Node& node,
                                            const char* key,
                                            const char* problem) {
  const std::string name{node.name()};
  throw std::invalid_argument(name + ": parameter '" + key + "' " + problem +
                              " in [subsystems." + name + "]");
}

int ValidateJoystickButtonParam(const talos::Node& node, const char* key,
                                int fallback) {
  const std::string name{node.name()};
  std::optional<std::int64_t> int_value;
  bool int_type_mismatch = false;
  try {
    int_value = node.optional_param<std::int64_t>(key);
  } catch (const std::invalid_argument&) {
    int_type_mismatch = true;
  }
  if (!int_type_mismatch) {
    if (!int_value) return fallback;
    if (*int_value < std::numeric_limits<int>::min() ||
        *int_value >
            static_cast<std::int64_t>(talos::driver_station::kMaxButtons)) {
      throw std::invalid_argument(
          name + ": parameter '" + key + "' must be at most " +
          std::to_string(talos::driver_station::kMaxButtons) +
          " (non-positive disables binding) in [subsystems." + name + "]");
    }
    return static_cast<int>(*int_value);
  }
  std::optional<std::string> symbol;
  try {
    symbol = node.optional_param<std::string>(key);
  } catch (const std::invalid_argument&) {
    throw std::invalid_argument(
        name + ": parameter '" + key + "' must be an integer <= " +
        std::to_string(talos::driver_station::kMaxButtons) +
        " or an Xbox button name (" +
        std::string{talos::config::kXboxButtonNamesList} +
        ") in [subsystems." + name + "]");
  }
  if (!symbol) return fallback;
  if (const auto id = talos::config::ParseXboxButtonName(*symbol)) {
    return *id;
  }
  throw std::invalid_argument(
      name + ": parameter '" + key + "' has unknown Xbox button '" + *symbol +
      "' (valid: " + std::string{talos::config::kXboxButtonNamesList} +
      ") in [subsystems." + name + "]");
}

double TeleopDrive::PositiveParam(const talos::Node& node, const char* key,
                                  double fallback) {
  const double value = node.param(key, fallback);
  if (!std::isfinite(value) || value <= 0.0) {
    BadParameter(node, key, "must be finite and positive");
  }
  return value;
}

double TeleopDrive::ExponentParam(const talos::Node& node, const char* key,
                                  double fallback) {
  const double value = node.param(key, fallback);
  if (!std::isfinite(value) || value < 1.0) {
    BadParameter(node, key, "must be finite and >= 1.0");
  }
  return value;
}

double TeleopDrive::DeadbandParam(const talos::Node& node) {
  constexpr double kFloor = talos::config::kTeleopMinDeadbandFrac;
  const double value = node.param("deadband_frac", kFloor);
  // Negated comparison so NaN is refused too.
  if (!(value >= kFloor && value < 1.0)) {
    const std::string problem = std::format(
        "= {} must be in [{}, 1): the sticks count as neutral "
        "for arming only inside the deadband, at least {} of "
        "full stick",
        value, kFloor, kFloor);
    BadParameter(node, "deadband_frac", problem.c_str());
  }
  return value;
}

double TeleopDrive::HeadingHoldGainParam(const talos::Node& node) {
  const double value = node.param("heading_hold_radps", 0.0);
  if (!std::isfinite(value) || value < 0.0) {
    BadParameter(node, "heading_hold_radps", "must be finite and >= 0");
  }
  return value;
}

talos::Duration TeleopDrive::HeadingTimeoutParam(const talos::Node& node) {
  const auto limit_us = std::chrono::duration_cast<std::chrono::microseconds>(
                            node.command_timeout())
                            .count();
  const double limit_s = static_cast<double>(limit_us) / kMicrosecondsPerSecond;
  const double s = node.param("heading_timeout_s",
                              std::min(kDefaultHeadingTimeoutS, limit_s));
  if (!std::isfinite(s) || s <= 0.0 || s > limit_s) {
    BadParameter(node, "heading_timeout_s",
                 ("must be > 0 and at most [robot] command_timeout_us (" +
                  std::to_string(limit_us) + " us)")
                     .c_str());
  }
  return std::chrono::duration_cast<talos::Duration>(
      std::chrono::duration<double>{s});
}

TeleopDrive::TeleopDrive(talos::Node& node, const TeleopDriveOptions& options)
    : node_{node},
      max_linear_mps_{
          PositiveParam(node, "max_linear_mps", kDefaultMaxLinearMps)},
      max_angular_radps_{
          PositiveParam(node, "max_angular_radps", kDefaultMaxAngularRadps)},
      shaper_{.deadband_frac = DeadbandParam(node),
              .translation_exponent = ExponentParam(
                  node, "translation_exponent", options.translation_exponent),
              .rotation_exponent = ExponentParam(node, "rotation_exponent",
                                                 options.rotation_exponent)},
      heading_timeout_{HeadingTimeoutParam(node)},
      frame_{node.param("field_oriented", true)},
      heading_hold_{HeadingHoldGainParam(node),
                    PositiveParam(node, "turn_stopped_radps",
                                  options.turn_stopped_radps)},
      state_{node.subscribe<drivetrain::DrivetrainState>(
          drivetrain::topics::kState,
          [this](const drivetrain::DrivetrainState& s) { OnState(s); },
          talos::Wake::kAtDrain)},
      arming_{node} {}

void TeleopDrive::OnState(const drivetrain::DrivetrainState& state) {
  if (!state.yaw_valid() || !std::isfinite(state.yaw_rad())) return;
  yaw_rad_ = state.yaw_rad();
  measured_omega_radps_ = state.omega_radps();
  heading_at_ = node_.now() - state_.age();
  have_heading_ = true;
  frame_.OnFreshHeading(arming_.armed(), fresh_heading());
}

bool TeleopDrive::fresh_heading() const {
  const talos::Time now = node_.now();
  const bool state_fresh =
      have_heading_ && now - heading_at_ < heading_timeout_;
  const bool override_fresh =
      have_heading_override_ && now - heading_override_at_ < heading_timeout_;
  return state_fresh || override_fresh;
}

TeleopDriveCommand TeleopDrive::OnTick(bool ds_connected) {
  TeleopDriveCommand out{};
  if (!ds_connected) out = Stop();
  frame_.CheckStaleHeading(fresh_heading());
  return out;
}

void TeleopDrive::SyncFieldFrame(double field_yaw_offset_rad) {
  frame_.SyncFieldFrame(field_yaw_offset_rad);
  heading_hold_.Rezero();
}

TeleopDriveCommand TeleopDrive::Stop() {
  have_heading_override_ = false;
  using_heading_override_ = false;
  arming_.disarm();
  return ResetUnarmed();
}

TeleopDriveCommand TeleopDrive::ResetUnarmed() {
  frame_.Reset();
  heading_hold_.Reset();
  if (!commanding_) return {};
  commanding_ = false;
  return {.action = TeleopDriveCommand::Action::kRelease};
}

TeleopDriveCommand TeleopDrive::Step(const TeleopDriveInput& input) {
  if (!input.ds_enabled || !input.ds_teleop || !input.stick_connected) {
    return Stop();
  }
  const ShapedStick shaped =
      ShapeStick(input.stick, shaper_, max_linear_mps_, max_angular_radps_,
                 input.linear_scale, input.angular_scale);
  if (!shaped.finite) {
    return Stop();
  }
  if (input.omega_override_radps &&
      !std::isfinite(*input.omega_override_radps)) {
    return Stop();
  }
  if (input.heading_override_rad &&
      !std::isfinite(*input.heading_override_rad)) {
    return Stop();
  }

  const bool has_override = input.heading_override_rad.has_value();
  if (has_override) {
    heading_override_rad_ = *input.heading_override_rad;
    heading_override_at_ = node_.now();
    have_heading_override_ = true;
  } else {
    have_heading_override_ = false;
  }
  const bool state_fresh =
      have_heading_ && node_.now() - heading_at_ < heading_timeout_;
  const bool heading_fresh = has_override || state_fresh;
  const double active_yaw_rad =
      has_override ? *input.heading_override_rad : yaw_rad_;

  const bool neutral = shaped.translation_neutral && shaped.rotation_neutral &&
                       !input.rezero_pressed;
  if (!arming_.evaluate(neutral)) {
    const TeleopDriveCommand release = ResetUnarmed();
    frame_.OnUnarmedStep(arming_.armed(), heading_fresh,
                         shaped.translation_neutral);
    using_heading_override_ = has_override;
    // Seed edge history from the snapshot; a held button is not a press.
    rezero_was_pressed_ = input.rezero_pressed;
    return release;
  }

  // Never silently switch between pose-estimator heading and gyro heading
  // while the stick is held in field-oriented mode.
  if (has_override != using_heading_override_) {
    if (frame_.frame() == DriveFrame::kField && !shaped.translation_neutral) {
      frame_.SetFrame(DriveFrame::kWaitingForNeutral);
    }
    using_heading_override_ = has_override;
  }

  if (input.rezero_pressed && !rezero_was_pressed_ && heading_fresh) {
    frame_.Rezero(active_yaw_rad);
    heading_hold_.Rezero();
  }
  rezero_was_pressed_ = input.rezero_pressed;

  double omega = shaped.omega_radps;
  if (input.omega_override_radps) {
    omega = std::clamp(*input.omega_override_radps, -max_angular_radps_,
                       max_angular_radps_);
    heading_hold_.Rezero();
  } else {
    omega = heading_hold_.Apply(omega, heading_fresh, active_yaw_rad,
                                measured_omega_radps_, max_angular_radps_);
  }

  const bool use_field =
      input.field_oriented_override.value_or(frame_.enabled());
  const bool field_aligned =
      (has_override && !frame_.rezeroed()) || frame_.field_aligned();
  const bool flip_for_red = input.alliance_red && field_aligned;
  const auto [vx, vy] =
      frame_.Resolve(shaped.vx_mps, shaped.vy_mps, shaped.translation_neutral,
                     heading_fresh, active_yaw_rad, use_field, flip_for_red);

  commanding_ = true;
  return {.action = TeleopDriveCommand::Action::kSend,
          .target = drivetrain::ChassisTarget{vx, vy, omega}};
}

}  // namespace driver
