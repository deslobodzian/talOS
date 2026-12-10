#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <stdexcept>
#include <string>

#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/devices.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/geometry/so2.h"
#include "talOS/node/node.h"
#include "talOS/teleop/deadband.h"

namespace driver {

// Maps each Driver Station packet (/hw/state/driver_station, through
// talos::DriverStation) to teleop requests as it arrives: stick scaling,
// deadband and field-oriented rotation for the chassis, by the newest valid
// /drivetrain/state heading (every state, delivered at the node's drains:
// the drivetrain's ticks wake nothing). It writes only the drivetrain teleop
// lane (/drivetrain/target/teleop); the drivetrain's talos::Target decides
// from the match mode whether that lane is the one it follows.
class Driver {
 public:
  explicit Driver(talos::Node& node)
      : node_{node},
        max_linear_mps_{Positive(node, "max_linear_mps", 4.0)},
        max_angular_radps_{Positive(node, "max_angular_radps", 6.0)},
        deadband_frac_{DeadbandFrac(node)},
        field_oriented_{node.param("field_oriented", true)},
        heading_timeout_{HeadingTimeout(node)},
        rezero_button_id_{RezeroButton(node)},
        heading_hold_radps_{HeadingHoldGain(node)},
        // Every state, in sequence, so no invalid one hides a valid one, but
        // at the node's next drain (a packet's wake or update()): waking on
        // each drivetrain tick would only store a value. Opened before the
        // Driver Station link (arming_ opens it), so a drain delivers the
        // states it holds before the packet it runs OnDriver for.
        state_{node.subscribe<drivetrain::DrivetrainState>(
            drivetrain::topics::kState,
            [this](const drivetrain::DrivetrainState& s) { OnState(s); },
            talos::Wake::kAtDrain)},
        arming_{node},
        chassis_{node, "drivetrain", "teleop", arming_},
        ds_{node, [this] { OnDriver(); }} {}

  // A Driver Station that stops talking gets the same one release per lane
  // as a disable, instead of the last request aging out downstream.
  void update() {
    if (!ds_.connected()) Stop();
    if (field_oriented_ && !FreshHeading() && frame_ == Frame::kField)
      SetFrame(Frame::kWaitingForNeutral);
  }

 private:
  enum class Frame { kWaitingForNeutral, kRobot, kField };

  // Measured rotation below which a turn has stopped and the heading hold
  // latches: the slew-limited coast left from there is negligible.
  static constexpr double kTurnStoppedRadps = 0.1;

  void SetFrame(Frame next) {
    if (!field_oriented_) next = Frame::kRobot;
    frame_ = next;
  }

  // Parameter checks run once, here in the constructor; the message names
  // the key the way talos::Node::param does for a wrong type.
  [[noreturn]] static void BadParameter(const talos::Node& node,
                                        const char* key, const char* problem) {
    const std::string name{node.name()};
    throw std::invalid_argument(name + ": parameter '" + key + "' " + problem +
                                " in [subsystems." + name + "]");
  }

  // Stick full scale: a negative one inverts the stick, zero ignores it.
  static double Positive(const talos::Node& node, const char* key,
                         double fallback) {
    const double value = node.param(key, fallback);
    if (!std::isfinite(value) || value <= 0)
      BadParameter(node, key, "must be finite and positive");
    return value;
  }

  // A fraction of full stick, [kTeleopMinDeadbandFrac, 1): the deadband is
  // also the band the sticks must return to before the driver arms, and a
  // real stick rests a few counts off zero (the floor talOS's teleop holds,
  // talOS/configuration/config_parser.h); at 1 no deflection leaves it.
  static double DeadbandFrac(const talos::Node& node) {
    constexpr double kFloor = talos::config::kTeleopMinDeadbandFrac;
    const double value = node.param("deadband_frac", kFloor);
    // Negated, so NaN is refused too.
    if (!(value >= kFloor && value < 1)) {
      const std::string problem = std::format(
          "= {} must be in [{}, 1): the sticks count as neutral "
          "for arming only inside the deadband, at least {} of "
          "full stick",
          value, kFloor, kFloor);
      BadParameter(node, "deadband_frac", problem.c_str());
    }
    return value;
  }

  // Zero turns the hold off; a negative gain drives away from the heading.
  static double HeadingHoldGain(const talos::Node& node) {
    const double value = node.param("heading_hold_radps", 0.0);
    if (!std::isfinite(value) || value < 0)
      BadParameter(node, "heading_hold_radps", "must be finite and >= 0");
    return value;
  }

  // A Driver Station joystick has at most kMaxButtons (32) buttons, numbered
  // from 1; a non-positive id turns re-zero off.
  static int RezeroButton(const talos::Node& node) {
    const int value = node.param("rezero_button_id", 1);
    if (value > static_cast<int>(talos::driver_station::kMaxButtons))
      BadParameter(node, "rezero_button_id",
                   "must be at most 32 (non-positive disables re-zero)");
    return value;
  }

  // At most [robot] command_timeout_us: the heading turns the stick into a
  // direction, and no other input that drives the robot is trusted for
  // longer (the bound also keeps the nanosecond count in range). By default
  // five 20 ms periods, so one or two dropped packets do not flap the frame,
  // or the command timeout if that is shorter.
  static talos::Duration HeadingTimeout(const talos::Node& node) {
    const auto limit_us = std::chrono::duration_cast<std::chrono::microseconds>(
                              node.command_timeout())
                              .count();
    const double limit_s = static_cast<double>(limit_us) / 1e6;
    const double s = node.param("heading_timeout_s", std::min(0.1, limit_s));
    if (!std::isfinite(s) || s <= 0 || s > limit_s)
      BadParameter(node, "heading_timeout_s",
                   ("must be > 0 and at most [robot] command_timeout_us (" +
                    std::to_string(limit_us) + " us)")
                       .c_str());
    return std::chrono::duration_cast<talos::Duration>(
        std::chrono::duration<double>{s});
  }

  // The drivetrain owns the heading. A state it marks invalid (no gyro) or a
  // non-finite one carries no direction, so it is dropped and the previous
  // heading keeps aging toward stale. A valid one ages from its publication
  // (state_.age() is this message's), not from the later drain that
  // delivered it, so the drain's wait never stretches heading_timeout_.
  void OnState(const drivetrain::DrivetrainState& s) {
    if (!s.yaw_valid() || !std::isfinite(s.yaw_rad())) return;
    yaw_rad_ = s.yaw_rad();
    measured_omega_radps_ = s.omega_radps();
    heading_at_ = node_.now() - state_.age();
    have_heading_ = true;
    if (arming_.armed() && translation_neutral_ && FreshHeading())
      SetFrame(Frame::kField);
  }

  bool FreshHeading() const {
    return have_heading_ && node_.now() - heading_at_ < heading_timeout_;
  }

  // One release on the falling edge, so the drivetrain drops teleop at once
  // rather than timing the last request out.
  void Stop() {
    arming_.disarm();
    Reset();
  }

  // Everything an unarmed driver holds, short of disarming.
  void Reset() {
    SetFrame(Frame::kWaitingForNeutral);
    translation_neutral_ = false;
    holding_heading_ = false;
    if (!commanding_) return;
    commanding_ = false;
    chassis_.release();
  }

  void OnDriver() {
    const talos::Joystick stick = ds_.joystick(0);
    // Each Target also gates on mode, but a producer that keeps talking while
    // disabled would still be publishing live requests onto its lanes.
    // enabled() and teleop() already read false for a stale or detached DS.
    if (!ds_.enabled() || !ds_.teleop() || !stick.connected()) {
      Stop();
      return;
    }
    const bool rezero =
        rezero_button_id_ > 0 && stick.button(rezero_button_id_);
    const double raw_x = -stick.axis(1);
    const double raw_y = -stick.axis(0);
    const double raw_rotation = -stick.axis(2);
    const double magnitude = std::hypot(raw_x, raw_y);
    const bool translation_neutral =
        std::isfinite(magnitude) && magnitude <= deadband_frac_;
    const bool neutral = translation_neutral && std::isfinite(raw_rotation) &&
                         std::abs(raw_rotation) <= deadband_frac_ && !rezero;
    if (!std::isfinite(magnitude) || !std::isfinite(raw_rotation)) {
      Stop();
      return;
    }
    // The arming also disarms in every new mode generation or gateway boot
    // (a packet lost between two others can be the only disabled one), after
    // a stale link and after an evaluation gap of command_timeout_us.
    if (!arming_.evaluate(neutral)) {
      Reset();
      translation_neutral_ = translation_neutral;
      // Seed edge history from the snapshot; a held button is not a press.
      rezero_pressed_ = rezero;
      if (arming_.armed()) {
        SetFrame(FreshHeading() ? Frame::kField : Frame::kRobot);
      }
      return;
    }
    translation_neutral_ = translation_neutral;
    if (rezero && !rezero_pressed_ && FreshHeading()) {
      yaw_offset_rad_ = yaw_rad_;
      hold_settling_ = true;
    }
    rezero_pressed_ = rezero;
    const bool fresh_heading = FreshHeading();
    if (!fresh_heading && frame_ == Frame::kField)
      SetFrame(Frame::kWaitingForNeutral);
    if (translation_neutral)
      SetFrame(fresh_heading ? Frame::kField : Frame::kRobot);
    const double linear_scale =
        magnitude > 0 ? talos::teleop::Deadband(std::min(magnitude, 1.0),
                                                deadband_frac_) *
                            max_linear_mps_ / magnitude
                      : 0.0;
    double vx = raw_x * linear_scale;
    double vy = raw_y * linear_scale;
    double omega = talos::teleop::Deadband(raw_rotation, deadband_frac_) *
                   max_angular_radps_;
    if (fresh_heading) {
      // The hold follows the heading while the driver turns and, after a
      // release, a re-zero or a stale heading, until the drivetrain measures
      // that the robot has stopped turning: its slew limit carries the robot
      // on after a release, and that coast is where the driver turned to, not
      // an error to drive back. A non-finite measurement reads as stopped.
      // Once latched, the hold's own correction never moves its target.
      if (omega != 0 || !holding_heading_) hold_settling_ = true;
      if (hold_settling_) {
        hold_yaw_rad_ = yaw_rad_;
        hold_settling_ =
            omega != 0 || std::abs(measured_omega_radps_) >= kTurnStoppedRadps;
      } else {
        const double error =
            talos::geometry::WrapAngle(hold_yaw_rad_ - yaw_rad_);
        omega = std::clamp(heading_hold_radps_ * error, -max_angular_radps_,
                           max_angular_radps_);
      }
      holding_heading_ = true;
    } else {
      holding_heading_ = false;
    }
    // Frame changes require neutral translation: never reinterpret a held
    // stick. Rotation remains available while translation waits to re-arm.
    if (field_oriented_ && frame_ == Frame::kWaitingForNeutral) {
      vx = 0;
      vy = 0;
    } else if (field_oriented_ && frame_ == Frame::kField) {
      // Gyro yaw is boot/rezero-relative, not field-absolute. Both alliances
      // use the latched driver-forward direction without an alliance flip.
      // The drivetrain's heading re-anchors a restarted Pigeon count, so a
      // gyro reset does not move the frame; no talos::Gyro zero is involved.
      const double yaw = yaw_rad_ - yaw_offset_rad_;
      const double robot_vx = vx * std::cos(yaw) + vy * std::sin(yaw);
      vy = -vx * std::sin(yaw) + vy * std::cos(yaw);
      vx = robot_vx;
    }
    commanding_ = true;
    chassis_.send(drivetrain::ChassisTarget{vx, vy, omega});
  }

  talos::Node& node_;
  double max_linear_mps_;
  double max_angular_radps_;
  double deadband_frac_;
  bool field_oriented_;
  talos::Duration heading_timeout_;
  int rezero_button_id_;
  double heading_hold_radps_;
  talos::Subscription<drivetrain::DrivetrainState> state_;
  talos::OperatorArming arming_;
  talos::TargetLane<drivetrain::ChassisTarget> chassis_;
  talos::DriverStation ds_;
  double yaw_rad_ = 0;
  double measured_omega_radps_ = 0;
  double yaw_offset_rad_ = 0;
  double hold_yaw_rad_ = 0;
  bool holding_heading_ = false;
  bool hold_settling_ = false;
  bool rezero_pressed_ = false;
  talos::Time heading_at_{};
  bool have_heading_ = false;
  bool commanding_ = true;
  Frame frame_ = Frame::kWaitingForNeutral;
  bool translation_neutral_ = false;
};

}  // namespace driver
