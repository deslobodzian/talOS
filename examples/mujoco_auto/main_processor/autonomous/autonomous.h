#pragma once

// Autonomous coordinator node for mujoco_auto.
// Wraps frc::autonomous::AutoCoordinator, registers the five C++ mechanism
// actions exported in auto_actions.json, and publishes chassis + shooter_intake
// auto target lanes alongside /autonomous/state and /autonomous/status.

#include <string>
#include <string_view>

#include "autonomous/autonomous_message_generated.h"
#include "drivetrain/drive_message_generated.h"
#include "frc/autonomous/auto_coordinator.h"
#include "geometry/geometry_generated.h"
#include "shooter_intake/shooter_intake_message_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"

namespace mujoco_auto {

inline constexpr std::string_view kAutoPoseTopic = "/drivetrain/state/pose";

class Autonomous {
 public:
  explicit Autonomous(talos::Node& node, std::string progress_object = "");

  // Steps AutoCoordinator and flushes /drivetrain/target/auto and
  // /shooter_intake/target/auto only when the routine is active; otherwise
  // releases both lanes. Performs zero heap allocations (REQ-RT-06).
  void update();

  const frc::autonomous::AutoCoordinator& coordinator() const noexcept {
    return coordinator_;
  }

 private:
  struct ActionParams {
    double flywheel_shoot_rps = 0.0;
    double feeder_feed_rps = 0.0;
    double intake_roller_rps = 0.0;
    double intake_hold_rps = 0.0;
    double feed_duration_s = 0.0;
  };

  static ActionParams ParseActionParams(const talos::Node& node);
  frc::autonomous::AutoCoordinatorOptions BuildOptions(
      std::string progress_object);

  talos::Node& node_;
  ActionParams params_{};
  talos::Duration command_timeout_{0};
  talos::DriverStation ds_;
  talos::Subscription<geometry::PoseEstimate> pose_sub_;
  talos::Subscription<shooter_intake::ShooterIntakeState> shooter_intake_sub_;
  talos::TargetLane<::drivetrain::ChassisTarget> chassis_lane_;
  talos::TargetLane<shooter_intake::ShooterIntakeTarget> shooter_intake_lane_;
  talos::Publisher<::autonomous::AutonomousState> state_pub_;
  talos::Publisher<::autonomous::AutonomousStatus> status_pub_;

  double staged_roller_rps_ = 0.0;
  double staged_feeder_rps_ = 0.0;
  double staged_flywheel_rps_ = 0.0;

  frc::autonomous::AutoCoordinator coordinator_;
};

}  // namespace mujoco_auto
