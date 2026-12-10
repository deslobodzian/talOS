#include "frc/driver/teleop_drive.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <stdexcept>
#include <string>

#include "drivetrain/topics.h"
#include "talOS/configuration/config_parser.h"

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
  const int value = node.param(key, fallback);
  if (value > static_cast<int>(talos::driver_station::kMaxButtons)) {
    const std::string name{node.name()};
    throw std::invalid_argument(
        name + ": parameter '" + key + "' must be at most " +
        std::to_string(talos::driver_station::kMaxButtons) +
        " (non-positive disables binding) in [subsystems." + name + "]");
  }
  return value;
}

double TeleopDrive::PositiveParam(const talos::Node& node, const char* key,
                                  double fallback) {
  const double value = node.param(key, fallback);
  if (!std::isfinite(value) || value <= 0.0) {
    BadParameter(node, key, "must be finite and positive");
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
              .translation_exponent = options.translation_exponent,
              .rotation_exponent = options.rotation_exponent},
      heading_timeout_{HeadingTimeoutParam(node)},
      frame_{node.param("field_oriented", true)},
      heading_hold_{HeadingHoldGainParam(node), options.turn_stopped_radps},
      state_{node.subscribe<drivetrain::DrivetrainState>(
          drivetrain::topics::kState,
          [this](const drivetrain::DrivetrainState& s) { OnState(s); },
          talos::Wake::kAtDrain)},
      arming_{node} {
  if (!std::isfinite(shaper_.translation_exponent) ||
      shaper_.translation_exponent <= 0.0) {
    throw std::invalid_argument(
        "TeleopDrive translation_exponent must be finite and positive");
  }
  if (!std::isfinite(shaper_.rotation_exponent) ||
      shaper_.rotation_exponent <= 0.0) {
    throw std::invalid_argument(
        "TeleopDrive rotation_exponent must be finite and positive");
  }
}

void TeleopDrive::OnState(const drivetrain::DrivetrainState& state) {
  if (!state.yaw_valid() || !std::isfinite(state.yaw_rad())) return;
  yaw_rad_ = state.yaw_rad();
  measured_omega_radps_ = state.omega_radps();
  heading_at_ = node_.now() - state_.age();
  have_heading_ = true;
  frame_.OnFreshHeading(arming_.armed(), fresh_heading());
}

bool TeleopDrive::fresh_heading() const {
  return have_heading_ && node_.now() - heading_at_ < heading_timeout_;
}

TeleopDriveCommand TeleopDrive::OnTick(bool ds_connected) {
  TeleopDriveCommand out{};
  if (!ds_connected) out = Stop();
  frame_.CheckStaleHeading(fresh_heading());
  return out;
}

TeleopDriveCommand TeleopDrive::Stop() {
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

  const bool neutral = shaped.translation_neutral && shaped.rotation_neutral &&
                       !input.rezero_pressed;
  if (!arming_.evaluate(neutral)) {
    const TeleopDriveCommand release = ResetUnarmed();
    frame_.OnUnarmedStep(arming_.armed(), fresh_heading(),
                         shaped.translation_neutral);
    // Seed edge history from the snapshot; a held button is not a press.
    rezero_was_pressed_ = input.rezero_pressed;
    return release;
  }

  const bool heading_fresh = fresh_heading();
  if (input.rezero_pressed && !rezero_was_pressed_ && heading_fresh) {
    frame_.Rezero(yaw_rad_);
    heading_hold_.Rezero();
  }
  rezero_was_pressed_ = input.rezero_pressed;

  double omega = shaped.omega_radps;
  if (input.omega_override_radps) {
    omega = std::clamp(*input.omega_override_radps, -max_angular_radps_,
                       max_angular_radps_);
    heading_hold_.Rezero();
  } else {
    omega = heading_hold_.Apply(omega, heading_fresh, yaw_rad_,
                                measured_omega_radps_, max_angular_radps_);
  }

  const bool use_field =
      input.field_oriented_override.value_or(frame_.enabled());
  const auto [vx, vy] =
      frame_.Resolve(shaped.vx_mps, shaped.vy_mps, shaped.translation_neutral,
                     heading_fresh, yaw_rad_, use_field);

  commanding_ = true;
  return {.action = TeleopDriveCommand::Action::kSend,
          .target = drivetrain::ChassisTarget{vx, vy, omega}};
}

}  // namespace driver
