#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "autonomous/topics.h"
#include "examples/mujoco_auto/main_processor/autonomous/autonomous.h"
#include "frc/autonomous/action.h"
#include "shooter_intake/topics.h"

namespace mujoco_auto {
namespace {

using frc::autonomous::ActionContext;
using frc::autonomous::ActionId;
using frc::autonomous::ActionRegistry;
using frc::autonomous::ActionStatus;
using frc::autonomous::AutoCoordinatorOptions;
using frc::autonomous::AutoStepResult;

constexpr double kDefaultFlywheelShootRps = 42.0;
constexpr double kDefaultFeederFeedRps = 30.0;
constexpr double kDefaultIntakeRollerRps = 20.0;
constexpr double kDefaultIntakeHoldRps = 8.0;
constexpr double kDefaultFeedDurationS = 3.5;

constexpr double kFeedActionTimeoutS = 6.0;
constexpr double kIntakeActionTimeoutS = 6.0;
constexpr double kSpinWaitActionTimeoutS = 4.0;
constexpr double kNoActionTimeoutS = 0.0;

double PositiveParam(const talos::Node& node, std::string_view key,
                     double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("autonomous: parameter '" + std::string{key} +
                                "' must be positive and finite");
  }
  return value;
}

}  // namespace

Autonomous::ActionParams Autonomous::ParseActionParams(
    const talos::Node& node) {
  return ActionParams{
      .flywheel_shoot_rps =
          PositiveParam(node, "flywheel_shoot_rps", kDefaultFlywheelShootRps),
      .feeder_feed_rps =
          PositiveParam(node, "feeder_feed_rps", kDefaultFeederFeedRps),
      .intake_roller_rps =
          PositiveParam(node, "intake_roller_rps", kDefaultIntakeRollerRps),
      .intake_hold_rps =
          PositiveParam(node, "intake_hold_rps", kDefaultIntakeHoldRps),
      .feed_duration_s =
          PositiveParam(node, "feed_duration_s", kDefaultFeedDurationS),
  };
}

Autonomous::Autonomous(talos::Node& node, std::string progress_object)
    : node_{node},
      params_{ParseActionParams(node)},
      command_timeout_{node.command_timeout()},
      ds_{node},
      pose_sub_{node.subscribe<geometry::PoseEstimate>(kAutoPoseTopic)},
      shooter_intake_sub_{node.subscribe<shooter_intake::ShooterIntakeState>(
          shooter_intake::topics::kState, {.optional = true})},
      chassis_lane_{node, "drivetrain", "auto"},
      shooter_intake_lane_{node, "shooter_intake", "auto"},
      state_pub_{node.publish<::autonomous::AutonomousState>(
          ::autonomous::topics::kState)},
      status_pub_{node.publish<::autonomous::AutonomousStatus>(
          ::autonomous::topics::kStatus)},
      coordinator_{node, BuildOptions(std::move(progress_object))} {}

AutoCoordinatorOptions Autonomous::BuildOptions(std::string progress_object) {
  AutoCoordinatorOptions opts{};
  opts.progress_object = std::move(progress_object);
  opts.subsystems = {"drivetrain", "shooter_intake", "flywheel", "feeder",
                     "intake"};
  opts.alliance_flip = frc::trajectory::AllianceFlip::kRotate;

  opts.register_actions = [this](ActionRegistry& reg) {
    const ActionId spin_flywheel = reg.RegisterFn(
        "spin_flywheel", "Spin the flywheel to shooting speed until stopped",
        [this](const ActionContext&) noexcept {
          staged_flywheel_rps_ = params_.flywheel_shoot_rps;
        },
        [this](const ActionContext&) noexcept {
          staged_flywheel_rps_ = params_.flywheel_shoot_rps;
          return ActionStatus::kRunning;
        },
        [this](const ActionContext&) noexcept { staged_flywheel_rps_ = 0.0; },
        "flywheel", kNoActionTimeoutS);
    reg.SetRequirements(spin_flywheel, {"flywheel"});
    reg.SetPhaseTag(spin_flywheel,
                    static_cast<std::uint8_t>(::autonomous::Phase::SPINUP));

    const ActionId spin_wait = reg.RegisterFn(
        "spin_wait",
        "Spin the flywheel and wait until measured speed reaches target",
        [this](const ActionContext&) noexcept {
          staged_flywheel_rps_ = params_.flywheel_shoot_rps;
        },
        [this](const ActionContext&) noexcept {
          staged_flywheel_rps_ = params_.flywheel_shoot_rps;
          if (shooter_intake_sub_.fresh(command_timeout_) &&
              shooter_intake_sub_.value().flywheel_at_speed()) {
            return ActionStatus::kSucceeded;
          }
          return ActionStatus::kRunning;
        },
        [this](const ActionContext&) noexcept { staged_flywheel_rps_ = 0.0; },
        "flywheel", kSpinWaitActionTimeoutS);
    reg.SetRequirements(spin_wait, {"flywheel"});
    reg.SetPhaseTag(spin_wait,
                    static_cast<std::uint8_t>(::autonomous::Phase::SPINUP));

    const ActionId feed_shots = reg.RegisterFn(
        "feed_shots",
        "Feed preloaded game pieces from the hopper into the spinning flywheel",
        [this](const ActionContext&) noexcept {
          staged_feeder_rps_ = params_.feeder_feed_rps;
        },
        [this](const ActionContext& ctx) noexcept {
          if (ctx.elapsed_s() >= params_.feed_duration_s) {
            staged_feeder_rps_ = 0.0;
            return ActionStatus::kSucceeded;
          }
          staged_feeder_rps_ = params_.feeder_feed_rps;
          return ActionStatus::kRunning;
        },
        [this](const ActionContext&) noexcept { staged_feeder_rps_ = 0.0; },
        "feeder", kFeedActionTimeoutS);
    reg.SetRequirements(feed_shots, {"feeder"});
    reg.SetPhaseTag(feed_shots,
                    static_cast<std::uint8_t>(::autonomous::Phase::FEED));

    const ActionId intake_on = reg.RegisterFn(
        "intake_on", "Run the intake roller at full ingest velocity",
        [this](const ActionContext&) noexcept {
          staged_roller_rps_ = params_.intake_roller_rps;
        },
        [this](const ActionContext&) noexcept {
          staged_roller_rps_ = params_.intake_roller_rps;
          return ActionStatus::kRunning;
        },
        [this](const ActionContext&) noexcept { staged_roller_rps_ = 0.0; },
        "intake", kIntakeActionTimeoutS);
    reg.SetRequirements(intake_on, {"intake"});

    const ActionId hold_intake = reg.RegisterFn(
        "hold_intake",
        "Run the intake roller gently to retain game pieces in the hopper",
        [this](const ActionContext&) noexcept {
          staged_roller_rps_ = params_.intake_hold_rps;
        },
        [this](const ActionContext&) noexcept {
          staged_roller_rps_ = params_.intake_hold_rps;
          return ActionStatus::kRunning;
        },
        [this](const ActionContext&) noexcept { staged_roller_rps_ = 0.0; },
        "intake", kNoActionTimeoutS);
    reg.SetRequirements(hold_intake, {"intake"});
  };

  opts.on_before_step_runner = [this]() noexcept {
    staged_roller_rps_ = 0.0;
    staged_feeder_rps_ = 0.0;
    staged_flywheel_rps_ = 0.0;
  };

  opts.on_stop_subsystem = [this](std::string_view subsystem,
                                  std::string_view /*source*/) noexcept {
    if (subsystem == "flywheel") {
      staged_flywheel_rps_ = 0.0;
    } else if (subsystem == "feeder") {
      staged_feeder_rps_ = 0.0;
    } else if (subsystem == "intake") {
      staged_roller_rps_ = 0.0;
    } else if (subsystem == "shooter_intake") {
      staged_roller_rps_ = 0.0;
      staged_feeder_rps_ = 0.0;
      staged_flywheel_rps_ = 0.0;
    }
  };

  opts.on_reset_routine = [this]() noexcept {
    staged_roller_rps_ = 0.0;
    staged_feeder_rps_ = 0.0;
    staged_flywheel_rps_ = 0.0;
  };

  return opts;
}

void Autonomous::update() {
  const AutoStepResult res = coordinator_.Step(ds_, pose_sub_, node_.now());

  if (res.active) {
    if (res.drive.active) {
      chassis_lane_.send(::drivetrain::ChassisTarget{
          res.drive.vx_mps, res.drive.vy_mps, res.drive.omega_radps});
    } else {
      chassis_lane_.release();
    }

    if (staged_roller_rps_ != 0.0 || staged_feeder_rps_ != 0.0 ||
        staged_flywheel_rps_ != 0.0) {
      shooter_intake_lane_.send(shooter_intake::ShooterIntakeTarget{
          staged_roller_rps_, staged_feeder_rps_, staged_flywheel_rps_});
    } else {
      shooter_intake_lane_.release();
    }
  } else {
    chassis_lane_.release();
    shooter_intake_lane_.release();
  }

  state_pub_.send(::autonomous::AutonomousState{res.phase, res.routine_index,
                                                res.step_index});
  status_pub_.send(::autonomous::AutonomousStatus{res.start_pose_mismatch});
}

}  // namespace mujoco_auto
