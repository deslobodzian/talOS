#pragma once

// Reusable, zero-allocation (REQ-RT-06) autonomous match coordinator library.
//
// Wires DriveController, MatchSession, ActionRegistry, RoutineRunner, and
// TOML routine/pose/trajectory loading into one fail-closed component so
// seasonal robot autonomous nodes stay small and focused purely on
// robot-specific actions, parameters, and mechanism lanes.
//
// Library, not node: AutoCoordinator owns no talos::Publisher, talos::Target,
// talos::TargetLane, talos::Subscription, or talos::DriverStation. The robot's
// autonomous node owns its topics and lanes, calls Step(ds, pose, now) each
// tick, and flushes lanes only when AutoStepResult::active is true.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "autonomous/autonomous_message_generated.h"
#include "frc/autonomous/action.h"
#include "frc/autonomous/drive_controller.h"
#include "frc/autonomous/match_session.h"
#include "frc/autonomous/routine_runner.h"
#include "frc/trajectory/alliance_flip.h"
#include "geometry/geometry_generated.h"
#include "talOS/configuration/field_config.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/dynamic_action.h"
#include "talOS/node/node.h"

namespace talos::config {
struct RobotConfig;
}  // namespace talos::config

namespace frc::autonomous {

inline constexpr double kDefaultDriveTimeoutS = 10.0;

// Startup view passed to AutoCoordinatorOptions::on_load_routine so seasonal
// nodes can load and validate per-routine parameters without including TOML
// headers or re-parsing robot.toml.
struct RoutineLoadContext {
  std::size_t routine_index = 0;
  std::string_view name;
  std::span<const std::string> steps;
  const talos::config::RobotConfig& config;
  talos::Node& node;
  const DriveController& drive;

  bool HasSubsystemParam(std::string_view key) const;
  bool HasRoutineParam(std::string_view key) const;
};

struct AutoCoordinatorOptions {
  // Fallback routine list when `[subsystems.<name>] routines` is omitted.
  // When empty, `routines` is a required TOML parameter.
  std::vector<std::string> default_routines;
  // Fallback for `default_routine`; when empty, defaults to the first entry in
  // the effective routine list.
  std::string default_routine_name;
  // Extra subsystem names accepted by `stop <subsystem>` routine steps.
  std::vector<std::string> subsystems;
  // Alliance symmetry used for RoutineRunner assets and start-pose checks.
  frc::trajectory::AllianceFlip alliance_flip =
      frc::trajectory::AllianceFlip::kRotate;
  // Optional fallback field floor dimensions when neither `[field]` nor
  // `field_length_m` / `field_width_m` is configured.
  std::optional<talos::config::FieldConfig> default_field;
  // Fallback per-routine drive deadline in seconds.
  double default_drive_timeout_s = kDefaultDriveTimeoutS;
  // Phase tag assigned by RoutineRunner to steps containing a motion branch.
  std::uint8_t motion_phase_tag =
      static_cast<std::uint8_t>(::autonomous::Phase::DRIVE);
  // Optional phase tag assigned by RoutineRunner to pure wait steps.
  std::optional<std::uint8_t> wait_phase_tag =
      static_cast<std::uint8_t>(::autonomous::Phase::WAIT);
  // When true and `[subsystems.<name>.action.*]` defines TOML actions, open
  // `talos::DynamicActions` on `node` and register them into `actions()`.
  bool auto_register_dynamic_actions = true;
  // Shared-memory object path for match progress (empty uses kProgressObject).
  std::string progress_object;

  // Startup hooks (invoked during construction only).
  std::function<bool(std::string_view)> is_built_in_routine;
  std::function<std::vector<std::string>(
      std::string_view name, talos::Node& node, const DriveController& drive,
      RoutineAssets& assets)>
      synthesize_legacy_steps;
  std::function<void(const RoutineLoadContext&)> on_load_routine;
  std::function<void(ActionRegistry&)> register_actions;

  // Runtime hooks (invoked inside Step(); must perform zero heap allocations).
  std::function<void(std::size_t routine_index)> on_apply_routine;
  std::function<bool(::autonomous::Phase phase, talos::Time now,
                     talos::Time action_started, std::size_t routine_index)>
      extra_deadline_expired;
  std::function<void(std::string_view subsystem, std::string_view source)>
      on_stop_subsystem;
  std::function<void()> on_before_step_runner;
  std::function<void()> on_reset_routine;
};

struct AutoStepResult {
  // True iff the routine is actively running this tick and the caller should
  // flush its drive and staged mechanism target lanes; false means release all
  // target lanes.
  bool active = false;
  DriveCommand drive{};
  ::autonomous::Phase phase = ::autonomous::Phase::INHIBITED;
  std::uint8_t routine_index = 0;
  // AutonomousState::step_index.
  std::uint16_t step_index = 0;
  bool start_pose_mismatch = false;
};

class AutoCoordinator {
 public:
  explicit AutoCoordinator(talos::Node& node,
                           AutoCoordinatorOptions options = {});
  ~AutoCoordinator();

  AutoCoordinator(const AutoCoordinator&) = delete;
  AutoCoordinator& operator=(const AutoCoordinator&) = delete;
  AutoCoordinator(AutoCoordinator&&) = delete;
  AutoCoordinator& operator=(AutoCoordinator&&) = delete;

  // Steps the autonomous match-safety state machine and RoutineRunner.
  // Performs zero heap allocations (REQ-RT-06) and persists updated match
  // progress write-ahead before returning `active == true`. `path_accel_mps2`
  // is RunnerInput::max_linear_accel_mps2.
  AutoStepResult Step(const talos::DriverStation& ds,
                      const talos::Subscription<geometry::PoseEstimate>& pose,
                      talos::Time now,
                      std::optional<double> supply_voltage_v = std::nullopt,
                      std::optional<double> path_accel_mps2 = std::nullopt);

  ActionRegistry& actions() noexcept { return actions_; }
  const ActionRegistry& actions() const noexcept { return actions_; }
  ActiveTimer& active_timer() noexcept { return active_timer_; }
  const ActiveTimer& active_timer() const noexcept { return active_timer_; }
  const DriveController& drive_controller() const noexcept {
    return drive_controller_;
  }
  const talos::config::RobotConfig& robot_config() const noexcept {
    return *robot_config_;
  }
  std::size_t routine_count() const noexcept { return routines_.size(); }
  std::string_view routine_name(std::size_t index) const noexcept;
  std::optional<StartPose> start_pose(std::size_t index) const noexcept;
  // Disabled-only routine selection (REQ-SAFE-49). Returns true iff updated.
  bool SelectRoutine(std::uint8_t index,
                     const talos::DriverStation& ds) noexcept;
  ::autonomous::Phase phase() const noexcept { return phase_; }
  std::uint8_t selected_routine() const noexcept {
    return session_.selected_routine();
  }
  std::uint8_t latched_routine() const noexcept {
    return session_.latched_routine();
  }
  bool armed() const noexcept { return Armed(); }

 private:
  struct RoutineEntry {
    std::string name;
    std::size_t step_count = 0;
    double drive_timeout_s = kDefaultDriveTimeoutS;
    StartPoseCheck start_pose_check{};
  };

  struct LoadedConfig;

  AutoCoordinator(talos::Node& node, LoadedConfig&& loaded,
                  AutoCoordinatorOptions& options);
  static LoadedConfig LoadConfig(talos::Node& node,
                                 const AutoCoordinatorOptions& options);
  static ::autonomous::Phase PhaseFromTag(
      std::optional<std::uint8_t> tag) noexcept;

  bool Armed() const noexcept;
  void HandleRestore(const talos::DriverStation& ds, talos::Time now);
  void ResetRoutine();
  void Resume(const talos::DriverStation& ds) noexcept;
  void ApplyRoutine();
  void EnterPhase(::autonomous::Phase next, talos::Time now,
                  bool step_changed = false) noexcept;
  void CheckDeadline(talos::Time now);
  AutoStepResult StepRoutine(
      const talos::Subscription<geometry::PoseEstimate>& pose, talos::Time now,
      std::optional<double> supply_voltage_v,
      std::optional<double> path_accel_mps2);
  void Persist() noexcept;
  AutoStepResult StopResult() noexcept;

  std::unique_ptr<talos::config::RobotConfig> robot_config_;
  DriveController drive_controller_;
  std::vector<RoutineEntry> routines_;
  std::vector<std::size_t> routine_step_counts_;
  MatchSession session_;

  std::function<void(std::size_t)> on_apply_routine_;
  std::function<bool(::autonomous::Phase, talos::Time, talos::Time,
                     std::size_t)>
      extra_deadline_expired_;
  std::function<void()> on_before_step_runner_;
  std::function<void()> on_reset_routine_;

  ::autonomous::Phase phase_ = ::autonomous::Phase::INHIBITED;
  std::size_t action_ = 0;
  talos::Time action_started_{};
  talos::Time drive_started_{};
  ActiveTimer active_timer_{};
  bool start_pose_mismatch_ = false;

  // Declared before `actions_` and `runner_` so DynamicActionAdapter pointers
  // remain valid through teardown.
  std::optional<talos::DynamicActions> dynamic_actions_;
  ActionRegistry actions_;
  std::optional<RoutineRunner> runner_;
};

}  // namespace frc::autonomous
