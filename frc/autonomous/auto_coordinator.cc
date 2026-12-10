#include "frc/autonomous/auto_coordinator.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/autonomous/params.h"
#include "frc/trajectory/choreo.h"
#include "frc/trajectory/spatial_path.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/geometry/se2.h"

namespace frc::autonomous {
namespace {

constexpr std::size_t kMaxRoutineCount = 256;

struct StartPosePresence {
  bool x = false;
  bool y = false;
  bool yaw = false;
};

struct RawSubsystemHints {
  talos::Duration command_timeout{};
  std::map<std::string, StartPosePresence, std::less<>> routine_start_poses;
  std::vector<std::string> scripted_routine_names;
  std::vector<std::string> named_pose_keys;
  std::map<std::string, std::string, std::less<>> trajectories;
};

RawSubsystemHints InspectRobotConfig(const talos::config::RobotConfig& config,
                                     std::string_view node_name) {
  RawSubsystemHints hints{};
  hints.command_timeout =
      std::chrono::microseconds{config.hardware.command_timeout_us};
  if (const auto it = config.trajectories.find(node_name);
      it != config.trajectories.end()) {
    hints.trajectories = it->second;
  }
  const toml::table* sub = config.GetSubsystemTable(std::string{node_name});
  if (sub == nullptr) return hints;

  if (const toml::table* routine_tbl = (*sub)["routine"].as_table()) {
    for (const auto& [rname, entry] : *routine_tbl) {
      const toml::table* rtable = entry.as_table();
      if (rtable == nullptr) continue;
      const std::string name{rname.str()};
      if (rtable->contains("steps")) {
        hints.scripted_routine_names.push_back(name);
      }
      const StartPosePresence presence{
          .x = rtable->contains("start_x_m"),
          .y = rtable->contains("start_y_m"),
          .yaw = rtable->contains("start_yaw_rad"),
      };
      if (presence.x || presence.y || presence.yaw) {
        hints.routine_start_poses.emplace(name, presence);
      }
    }
  }
  if (const toml::table* pose_tbl = (*sub)["pose"].as_table()) {
    for (const auto& [pname, entry] : *pose_tbl) {
      if (entry.is_table()) {
        hints.named_pose_keys.emplace_back(pname.str());
      }
    }
  }
  return hints;
}

}  // namespace

bool RoutineLoadContext::HasSubsystemParam(std::string_view key) const {
  return frc::autonomous::HasSubsystemParam(config, node.name(), key);
}

bool RoutineLoadContext::HasRoutineParam(std::string_view key) const {
  return frc::autonomous::HasRoutineParam(config, node.name(), name, key);
}

struct AutoCoordinator::LoadedConfig {
  std::unique_ptr<talos::config::RobotConfig> robot_config;
  DriveConfig drive_config{};
  std::vector<RoutineEntry> routines;
  std::vector<std::size_t> routine_step_counts;
  MatchSessionConfig session_config{};
  std::vector<RoutineSpec> runner_specs;
  RoutineAssets runner_assets{};
};

AutoCoordinator::LoadedConfig AutoCoordinator::LoadConfig(
    talos::Node& node, const AutoCoordinatorOptions& options) {
  LoadedConfig out{};
  out.robot_config = std::make_unique<talos::config::RobotConfig>(
      talos::config::ParseRobotConfig(node.config_path()));
  const RawSubsystemHints hints =
      InspectRobotConfig(*out.robot_config, node.name());

  out.drive_config = DriveController::LoadConfig(node, hints.command_timeout,
                                                 options.default_field);
  const DriveController drive_preview{out.drive_config};
  const double field_length_m = out.drive_config.field_length_m;
  const double field_width_m = out.drive_config.field_width_m;

  // Validate common drive timeout unconditionally before per-routine overrides.
  (void)PositiveParam(node, "drive_timeout_s", options.default_drive_timeout_s);

  // Named poses for `drive_to <pose>` steps: [subsystems.<name>.pose.<id>].
  for (const std::string& pname : hints.named_pose_keys) {
    const std::string x_key = "pose." + pname + ".x_m";
    const std::string y_key = "pose." + pname + ".y_m";
    const std::string yaw_key = "pose." + pname + ".yaw_rad";
    const double x_m = node.param<double>(x_key);
    const double y_m = node.param<double>(y_key);
    const double yaw_rad = node.param<double>(yaw_key);
    CheckUsableBox(node, x_key, x_m, field_length_m);
    CheckUsableBox(node, y_key, y_m, field_width_m);
    if (!std::isfinite(yaw_rad)) {
      BadParameter(node, yaw_key, "must be finite");
    }
    out.runner_assets.poses.emplace(
        pname, talos::geometry::SE2<double>{
                   yaw_rad, talos::geometry::SE2<double>::Vector2{x_m, y_m}});
  }

  const auto names = options.default_routines.empty()
                         ? node.param<std::vector<std::string>>("routines")
                         : node.param<std::vector<std::string>>(
                               "routines", options.default_routines);
  if (names.empty() || names.size() > kMaxRoutineCount) {
    BadParameter(node, "routines", "must list 1..256 names");
  }

  out.routines.reserve(names.size());
  out.routine_step_counts.reserve(names.size());
  out.runner_specs.reserve(names.size());

  for (std::size_t routine_idx = 0; routine_idx < names.size(); ++routine_idx) {
    const std::string& name = names[routine_idx];
    const bool has_steps =
        std::ranges::find(hints.scripted_routine_names, name) !=
        hints.scripted_routine_names.end();
    const bool built_in =
        options.is_built_in_routine && options.is_built_in_routine(name);
    if (!built_in && !has_steps) {
      BadParameter(node, "routines",
                   "names unknown routine '" + name + "' (declare routine." +
                       name + ".steps)");
    }
    if (std::ranges::any_of(out.routines, [&](const RoutineEntry& r) {
          return r.name == name;
        })) {
      BadParameter(node, "routines", "names '" + name + "' twice");
    }

    std::vector<std::string> steps;
    if (has_steps) {
      steps = node.param<std::vector<std::string>>("routine." + name + ".steps",
                                                   {});
    } else if (options.synthesize_legacy_steps) {
      steps = options.synthesize_legacy_steps(name, node, drive_preview,
                                              out.runner_assets);
    }

    RoutineEntry entry{};
    entry.name = name;
    entry.step_count = steps.size();
    entry.drive_timeout_s =
        RoutineParam(node, name, "drive_timeout_s",
                     options.default_drive_timeout_s, /*positive=*/true);
    entry.start_pose_check.pose_tolerance_m =
        RoutineParam(node, name, "start_pose_tolerance_m",
                     kDefaultStartPoseToleranceM, /*positive=*/true);
    entry.start_pose_check.heading_tolerance_rad =
        RoutineParam(node, name, "start_heading_tolerance_rad",
                     kDefaultStartHeadingToleranceRad, /*positive=*/true);

    if (const auto sp = hints.routine_start_poses.find(name);
        sp != hints.routine_start_poses.end()) {
      const StartPosePresence& p = sp->second;
      if (!p.x || !p.y || !p.yaw) {
        const char* missing = !p.x   ? "start_x_m"
                              : !p.y ? "start_y_m"
                                     : "start_yaw_rad";
        BadParameter(node, "routine." + name + "." + missing,
                     "must be set alongside start_x_m, start_y_m and "
                     "start_yaw_rad");
      }
      const std::string sx_key = "routine." + name + ".start_x_m";
      const std::string sy_key = "routine." + name + ".start_y_m";
      const std::string syaw_key = "routine." + name + ".start_yaw_rad";
      const double sx = node.param<double>(sx_key);
      const double sy = node.param<double>(sy_key);
      const double syaw = node.param<double>(syaw_key);
      CheckUsableBox(node, sx_key, sx, field_length_m);
      CheckUsableBox(node, sy_key, sy, field_width_m);
      if (!std::isfinite(syaw)) {
        BadParameter(node, syaw_key, "must be finite");
      }
      entry.start_pose_check.pose = StartPose{sx, sy, syaw};
    }

    if (options.on_load_routine) {
      options.on_load_routine(RoutineLoadContext{
          .routine_index = routine_idx,
          .name = name,
          .steps = steps,
          .config = *out.robot_config,
          .node = node,
          .drive = drive_preview,
      });
    }

    out.runner_specs.push_back(
        RoutineSpec{.name = name, .steps = std::move(steps)});
    out.routine_step_counts.push_back(entry.step_count + 1);
    out.routines.push_back(std::move(entry));
  }

  // Load declared [subsystems.<name>.trajectories] assets (.path.json/.traj).
  for (const auto& [tname, tpath] : hints.trajectories) {
    if (std::string_view{tpath}.ends_with(".path.json")) {
      auto loaded_path = frc::trajectory::LoadSpatialPathFile(tpath);
      if (!loaded_path.ok()) {
        BadParameter(node, "trajectories." + tname, loaded_path.error);
      }
      out.runner_assets.paths.emplace(tname, std::move(loaded_path.path));
    } else {
      auto loaded_traj = frc::trajectory::LoadChoreoFile(tpath);
      if (!loaded_traj.ok()) {
        BadParameter(node, "trajectories." + tname, loaded_traj.error);
      }
      out.runner_assets.trajectories.emplace(tname,
                                             std::move(loaded_traj.trajectory));
    }
  }

  const std::string fallback_default = options.default_routine_name.empty()
                                           ? names.front()
                                           : options.default_routine_name;
  const std::string default_name =
      node.param<std::string>("default_routine", fallback_default);
  std::optional<std::uint8_t> default_index;
  for (std::size_t i = 0; i < out.routines.size(); ++i) {
    if (out.routines[i].name == default_name) {
      default_index = static_cast<std::uint8_t>(i);
      break;
    }
  }
  if (!default_index) {
    BadParameter(node, "default_routine",
                 "names '" + default_name + "', which routines does not list");
  }

  const std::uint64_t signature = MatchSession::ComputeRoutineSignature(names);
  out.session_config =
      MatchSession::LoadConfig(node, signature, out.routines.size(),
                               *default_index, hints.command_timeout);
  out.session_config.alliance_flip = options.alliance_flip;
  if (!options.progress_object.empty()) {
    out.session_config.progress_object = options.progress_object;
  }
  return out;
}

AutoCoordinator::AutoCoordinator(talos::Node& node,
                                 AutoCoordinatorOptions options)
    : AutoCoordinator(node, LoadConfig(node, options), options) {}

AutoCoordinator::AutoCoordinator(talos::Node& node, LoadedConfig&& loaded,
                                 AutoCoordinatorOptions& options)
    : robot_config_(std::move(loaded.robot_config)),
      drive_controller_(loaded.drive_config),
      routines_(std::move(loaded.routines)),
      routine_step_counts_(std::move(loaded.routine_step_counts)),
      session_(node.session_dir(), loaded.session_config,
               drive_controller_.field_mirror()),
      on_apply_routine_(std::move(options.on_apply_routine)),
      extra_deadline_expired_(std::move(options.extra_deadline_expired)),
      on_before_step_runner_(std::move(options.on_before_step_runner)),
      on_reset_routine_(std::move(options.on_reset_routine)) {
  if (options.register_actions) {
    options.register_actions(actions_);
  }

  loaded.runner_assets.field_mirror = drive_controller_.field_mirror();
  loaded.runner_assets.alliance_flip = options.alliance_flip;
  loaded.runner_assets.subsystems = std::move(options.subsystems);
  loaded.runner_assets.actions = &actions_;

  std::string error;
  runner_ = RoutineRunner::Create(
      loaded.runner_specs, loaded.runner_assets,
      drive_controller_.BuildRoutineMotionConfig(
          std::move(options.on_stop_subsystem), options.motion_phase_tag),
      &error);
  if (!runner_) {
    BadParameter(node, "routines", "failed to compile routine steps: " + error);
  }
}

AutoCoordinator::~AutoCoordinator() = default;

std::string_view AutoCoordinator::routine_name(
    std::size_t index) const noexcept {
  if (index >= routines_.size()) return {};
  return routines_[index].name;
}

::autonomous::Phase AutoCoordinator::PhaseFromTag(
    std::optional<std::uint8_t> tag) noexcept {
  if (!tag.has_value()) {
    return ::autonomous::Phase::DRIVE;
  }
  switch (static_cast<::autonomous::Phase>(*tag)) {
    case ::autonomous::Phase::SPINUP:
      return ::autonomous::Phase::SPINUP;
    case ::autonomous::Phase::FEED:
      return ::autonomous::Phase::FEED;
    case ::autonomous::Phase::DRIVE:
      return ::autonomous::Phase::DRIVE;
    default:
      return ::autonomous::Phase::ABORTED;
  }
}

AutoStepResult AutoCoordinator::Step(
    const talos::DriverStation& ds,
    const talos::Subscription<geometry::PoseEstimate>& pose, talos::Time now) {
  start_pose_mismatch_ = false;
  active_timer_.BeginTick(now);

  // Silence is not a mode transition: preserve progress and wall deadlines,
  // but never keep commanding lanes or advance the active timer.
  if (!ds.connected()) {
    session_.OnDriverStationDisconnected();
    if (runner_) {
      runner_->ResetMotionContinuity();
    }
    CheckDeadline(now);
    return StopResult();
  }

  HandleRestore(ds, now);
  session_.AdoptFmsMatchIfMissing(ds, Armed());
  session_.UpdateSelection(ds);

  if (!ds.enabled() || !ds.autonomous()) {
    if (!Armed() || session_.IsNewMatch(ds, now)) {
      ResetRoutine();
    } else if (runner_) {
      runner_->ResetMotionContinuity();
    }
    if (!ds.enabled() && phase_ == ::autonomous::Phase::IDLE) {
      const auto& selected = routines_[session_.selected_routine()];
      const bool usable = drive_controller_.HasUsableLocalizedPose(pose, now);
      const geometry::Pose2d* pose_ptr = usable ? &pose->pose() : nullptr;
      start_pose_mismatch_ = session_.ShouldWarnStartPoseMismatch(
          ds, selected.start_pose_check, usable, pose_ptr);
    }
    CheckDeadline(now);
    return StopResult();
  }

  if (phase_ == ::autonomous::Phase::INHIBITED) {
    return StopResult();
  }

  if (session_.HasGenerationChanged(ds) && Armed()) {
    if (session_.IsNewMatch(ds, now)) {
      ResetRoutine();
    } else {
      Resume(ds);
    }
  }

  if (phase_ == ::autonomous::Phase::IDLE) {
    const auto& selected = routines_[session_.selected_routine()];
    const bool usable = drive_controller_.HasUsableLocalizedPose(pose, now);
    const geometry::Pose2d* pose_ptr = usable ? &pose->pose() : nullptr;
    if (!session_.CanArmAtStartPose(ds, selected.start_pose_check, usable,
                                    pose_ptr)) {
      start_pose_mismatch_ = true;
      return StopResult();
    }
    session_.Arm(ds, now);
    ApplyRoutine();
    action_ = 0;
    action_started_ = now;
    drive_started_ = {};
    const std::size_t routine_idx = session_.latched_routine();
    if (!runner_.has_value()) {
      phase_ = ::autonomous::Phase::ABORTED;
    } else {
      runner_->Start(routine_idx, now, session_.red());
      if (runner_->phase() == RunnerPhase::kAborted) {
        phase_ = ::autonomous::Phase::ABORTED;
      } else if (routines_[routine_idx].step_count == 0) {
        phase_ = ::autonomous::Phase::HOLD;
      } else {
        EnterPhase(PhaseFromTag(runner_->StepPhaseTag(routine_idx, 0)), now);
      }
    }
  }

  CheckDeadline(now);
  if (phase_ == ::autonomous::Phase::ABORTED ||
      phase_ == ::autonomous::Phase::HOLD) {
    return StopResult();
  }

  return StepRoutine(pose, now);
}

bool AutoCoordinator::Armed() const noexcept {
  return phase_ != ::autonomous::Phase::IDLE &&
         phase_ != ::autonomous::Phase::INHIBITED;
}

void AutoCoordinator::HandleRestore(const talos::DriverStation& ds,
                                    talos::Time now) {
  const RestoreDecision decision =
      session_.CheckRestore(ds, now, routine_step_counts_);
  if (decision.outcome == RestoreDecision::Outcome::kNone) return;

  ApplyRoutine();
  const std::size_t routine_idx = session_.latched_routine();
  if (decision.outcome == RestoreDecision::Outcome::kHoldForMatch) {
    action_ = routines_[routine_idx].step_count;
    phase_ = ::autonomous::Phase::HOLD;
    if (runner_) {
      runner_->Reset();
    }
    return;
  }

  const MatchProgress& p = decision.progress;
  action_ = p.action;
  action_started_ = talos::Time::from_nanos(p.action_started_ns);
  drive_started_ = talos::Time::from_nanos(p.drive_started_ns);
  active_timer_.RestoreElapsed(talos::Duration{p.user_elapsed_ns});
  if (p.aborted) {
    phase_ = ::autonomous::Phase::ABORTED;
    if (runner_) {
      runner_->Reset();
    }
    return;
  }
  if (action_ >= routines_[routine_idx].step_count) {
    phase_ = ::autonomous::Phase::HOLD;
    if (runner_) {
      runner_->Reset();
    }
    return;
  }
  if (!runner_) {
    phase_ = ::autonomous::Phase::ABORTED;
    return;
  }
  runner_->ResumeAt(routine_idx, action_, now, session_.red());
  runner_->ResetMotionContinuity();
  if (runner_->phase() == RunnerPhase::kAborted) {
    phase_ = ::autonomous::Phase::ABORTED;
    return;
  }
  phase_ = PhaseFromTag(runner_->StepPhaseTag(routine_idx, action_));
}

void AutoCoordinator::ResetRoutine() {
  phase_ = ::autonomous::Phase::IDLE;
  session_.Reset();
  active_timer_.Reset();
  if (runner_) {
    runner_->Reset();
  }
  if (on_reset_routine_) {
    on_reset_routine_();
  }
}

void AutoCoordinator::Resume(const talos::DriverStation& ds) noexcept {
  session_.ResumeGeneration(ds);
  if (runner_) {
    runner_->ResetMotionContinuity();
  }
}

void AutoCoordinator::ApplyRoutine() {
  if (on_apply_routine_) {
    on_apply_routine_(session_.latched_routine());
  }
}

void AutoCoordinator::EnterPhase(::autonomous::Phase next,
                                 talos::Time now) noexcept {
  const bool entering_drive = next == ::autonomous::Phase::DRIVE &&
                              phase_ != ::autonomous::Phase::DRIVE;
  phase_ = next;
  if (entering_drive) {
    drive_started_ = now;
  }
}

void AutoCoordinator::CheckDeadline(talos::Time now) {
  if (!Armed() || phase_ == ::autonomous::Phase::HOLD ||
      phase_ == ::autonomous::Phase::ABORTED) {
    return;
  }
  const std::size_t routine_idx = session_.latched_routine();
  const bool drive_expired =
      phase_ == ::autonomous::Phase::DRIVE &&
      std::chrono::duration<double>(now - drive_started_).count() >=
          routines_[routine_idx].drive_timeout_s;
  const bool extra_expired =
      extra_deadline_expired_ &&
      extra_deadline_expired_(phase_, now, action_started_, routine_idx);
  if (drive_expired || extra_expired) {
    phase_ = ::autonomous::Phase::ABORTED;
    if (runner_) {
      runner_->Cancel(now);
    }
  }
}

AutoStepResult AutoCoordinator::StepRoutine(
    const talos::Subscription<geometry::PoseEstimate>& pose, talos::Time now) {
  if (!runner_.has_value()) {
    phase_ = ::autonomous::Phase::ABORTED;
    return StopResult();
  }

  const bool pose_valid = drive_controller_.HasUsableLocalizedPose(pose, now);
  RunnerInput in{.now = now, .pose_valid = pose_valid};
  if (pose_valid) {
    const auto& est = *pose;
    in.pose = talos::geometry::SE2<double>{
        est.pose().yaw_rad(), talos::geometry::SE2<double>::Vector2{
                                  est.pose().x_m(), est.pose().y_m()}};
    in.vx_mps = est.velocity().vx_mps();
    in.vy_mps = est.velocity().vy_mps();
    in.omega_radps = est.velocity().omega_radps();
    in.pose_sample_time_ns = est.sample_time_ns();
  }

  if (on_before_step_runner_) {
    on_before_step_runner_();
  }
  const RunnerOutput out = runner_->Step(in);
  action_ = out.step_index;

  if (out.phase == RunnerPhase::kFinished) {
    phase_ = ::autonomous::Phase::HOLD;
    return StopResult();
  }
  if (out.phase == RunnerPhase::kAborted) {
    phase_ = ::autonomous::Phase::ABORTED;
    return StopResult();
  }

  EnterPhase(PhaseFromTag(out.phase_tag), now);
  if (phase_ == ::autonomous::Phase::ABORTED) {
    runner_->Cancel(now);
    return StopResult();
  }

  // Write-ahead: record updated progress before returning active commands for
  // the caller to flush to target lanes.
  Persist();
  return AutoStepResult{
      .active = true,
      .drive = out.drive,
      .phase = phase_,
      .routine_index = session_.reported_routine(Armed()),
      .start_pose_mismatch = start_pose_mismatch_,
  };
}

void AutoCoordinator::Persist() noexcept {
  session_.Persist(phase_ == ::autonomous::Phase::INHIBITED, Armed(),
                   phase_ == ::autonomous::Phase::ABORTED, action_,
                   action_started_, drive_started_, active_timer_.elapsed(),
                   active_timer_.active());
}

AutoStepResult AutoCoordinator::StopResult() noexcept {
  Persist();
  return AutoStepResult{
      .active = false,
      .drive = {},
      .phase = phase_,
      .routine_index = session_.reported_routine(Armed()),
      .start_pose_mismatch = start_pose_mismatch_,
  };
}

}  // namespace frc::autonomous
