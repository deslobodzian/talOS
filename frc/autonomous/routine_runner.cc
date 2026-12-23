#include "frc/autonomous/routine_runner.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/autonomous/action.h"
#include "frc/autonomous/routine_runner_internal.h"
#include "frc/trajectory/routine_grammar.h"
#include "frc/trajectory/straight_line.h"
#include "talOS/node/handles.h"

namespace frc::autonomous {
namespace {

using frc::trajectory::RoutineStepKind;
using frc::trajectory::StraightLineLimits;

constexpr std::string_view kDrivetrainSubsystem = "drivetrain";

bool ActionsShareRequirement(const ActionRegistry& actions, ActionId a,
                             ActionId b) noexcept {
  const auto descriptors = actions.Descriptors();
  if (a >= descriptors.size() || b >= descriptors.size()) {
    return false;
  }
  for (const std::string& req_a : descriptors[a].requirements) {
    for (const std::string& req_b : descriptors[b].requirements) {
      if (req_a == req_b) {
        return true;
      }
    }
  }
  return false;
}

bool ActionRequiresSubsystem(const ActionRegistry& actions, ActionId id,
                             std::string_view subsystem) noexcept {
  const auto descriptors = actions.Descriptors();
  if (id >= descriptors.size()) {
    return false;
  }
  for (const std::string& req : descriptors[id].requirements) {
    if (req == subsystem) {
      return true;
    }
  }
  return false;
}

bool IsValidStraightLineLimits(const StraightLineLimits& limits) noexcept {
  return std::isfinite(limits.max_linear_mps) && limits.max_linear_mps > 0.0 &&
         std::isfinite(limits.max_linear_accel_mps2) &&
         limits.max_linear_accel_mps2 > 0.0 &&
         std::isfinite(limits.max_angular_radps) &&
         limits.max_angular_radps > 0.0 &&
         std::isfinite(limits.max_angular_accel_radps2) &&
         limits.max_angular_accel_radps2 > 0.0;
}

talos::Duration ClampNonNegativeDuration(talos::Duration d) noexcept {
  return d.count() > 0 ? d : talos::Duration{0};
}

ActionContext MakeActionContext(
    talos::Time now, talos::Time start_time, talos::Time last_step_time,
    bool alliance_red, bool motion_paused = false,
    std::optional<std::uint8_t>* phase_tag_out = nullptr) noexcept {
  return ActionContext{
      .now = now,
      .elapsed = ClampNonNegativeDuration(now - start_time),
      .dt = ClampNonNegativeDuration(now - last_step_time),
      .alliance_red = alliance_red,
      .motion_paused = motion_paused,
      .phase_tag_out = phase_tag_out,
  };
}

}  // namespace

RoutineRunner::RoutineRunner(std::vector<CompiledRoutine> routines,
                             ActionRegistry* actions,
                             RoutineMotionConfig config)
    : routines_(std::move(routines)),
      actions_(actions),
      config_(std::move(config)),
      mpcc_(config_.mpcc),
      follower_(config_.follower) {
  if (actions_ == nullptr) {
    throw std::invalid_argument(
        "RoutineRunner: actions pointer must not be null");
  }
  if (!IsValidStraightLineLimits(config_.straight_line)) {
    throw std::invalid_argument(
        "RoutineRunner: straight_line limits must all be finite and positive");
  }
  if (!std::isfinite(config_.drive_to_replan_step_m) ||
      config_.drive_to_replan_step_m < 0.0) {
    throw std::invalid_argument(
        "RoutineRunner: drive_to_replan_step_m must be finite and >= 0");
  }
  if (!std::isfinite(config_.drive_to_replan_step_rad) ||
      config_.drive_to_replan_step_rad < 0.0) {
    throw std::invalid_argument(
        "RoutineRunner: drive_to_replan_step_rad must be finite and >= 0");
  }
  if (config_.follower.max_step_s > 0.0 &&
      !detail::ConvertDurationToNanos(config_.follower.max_step_s,
                                      max_path_step_ns_)) {
    throw std::invalid_argument(
        "RoutineRunner: follower.max_step_s exceeds representable duration");
  }
  for (const CompiledRoutine& routine : routines_) {
    detail::ValidateCompiledRoutine(routine.steps_, routine.paths_,
                                    routine.trajectories_, routine.poses_,
                                    routine.stop_targets_, actions_->size());
  }
  // Pre-reserve straight-line buffer once at startup (REQ-RT-06).
  straight_line_traj_.reserve(frc::trajectory::kStraightLineSamples);
}

std::string_view RoutineRunner::routine_name(
    std::size_t routine_index) const noexcept {
  if (routine_index >= routines_.size()) {
    return "";
  }
  return routines_[routine_index].name();
}

void RoutineRunner::Start(std::size_t routine_index, talos::Time now,
                          bool alliance_red) {
  ResumeAt(routine_index, 0, now, alliance_red);
}

void RoutineRunner::ResumeAt(std::size_t routine_index, std::size_t step_index,
                             talos::Time now, bool alliance_red) noexcept {
  if (phase_ == RunnerPhase::kRunning) {
    CancelActiveStep(now);
  }
  CancelAllBackground(now);
  ResetStepRuntime();
  has_last_tick_time_ = true;
  last_tick_time_ = now;
  alliance_red_ = alliance_red;
  step_index_ = 0;

  if (routine_index >= routines_.size()) {
    phase_ = RunnerPhase::kAborted;
    return;
  }
  const CompiledRoutine& routine = routines_[routine_index];
  if (step_index > routine.steps_.size()) {
    phase_ = RunnerPhase::kAborted;
    return;
  }
  if (alliance_red && routine.requires_motion() && !routine.has_red_assets()) {
    phase_ = RunnerPhase::kAborted;
    return;
  }

  active_routine_index_ = routine_index;
  step_index_ = step_index;
  phase_ = RunnerPhase::kRunning;
}

void RoutineRunner::ResetMotionContinuity() noexcept {
  motion_.prev_valid = false;
}

std::optional<std::uint8_t> RoutineRunner::StepPhaseTag(
    std::size_t routine_index, std::size_t step_index) const noexcept {
  if (routine_index >= routines_.size()) {
    return std::nullopt;
  }
  const CompiledRoutine& routine = routines_[routine_index];
  if (step_index >= routine.steps_.size()) {
    return std::nullopt;
  }
  const detail::CompiledStep& step = routine.steps_[step_index];
  const auto descriptors = actions_->Descriptors();
  std::optional<std::uint8_t> first_do_tag;
  bool found_do = false;
  bool found_wait = false;
  for (std::size_t i = 0; i < step.branch_count; ++i) {
    const detail::CompiledLeafStep& branch = step.branches[i];
    if (detail::IsMotionKind(branch.kind)) {
      return config_.motion_phase_tag;
    }
    if (!found_do && branch.kind == RoutineStepKind::kDo) {
      found_do = true;
      if (branch.action_id < descriptors.size()) {
        first_do_tag = descriptors[branch.action_id].phase_tag;
      }
    } else if (branch.kind == RoutineStepKind::kWait) {
      found_wait = true;
    }
  }
  if (found_do) {
    return first_do_tag;
  }
  return found_wait ? config_.wait_phase_tag : std::nullopt;
}

RunnerOutput RoutineRunner::Step(const RunnerInput& in) {
  if (phase_ != RunnerPhase::kRunning) {
    return MakeOutput({});
  }

  const std::int64_t raw_dt_ns =
      has_last_tick_time_ ? (in.now - last_tick_time_).count() : 0;
  const std::int64_t dt_ns = raw_dt_ns > 0 ? raw_dt_ns : 0;
  last_tick_time_ = in.now;
  has_last_tick_time_ = true;

  // Advance pre-existing background actions before the active step so newly
  // started actions on this tick are not double-stepped.
  if (!StepBackgroundActions(in.now)) {
    Abort(in.now);
    return MakeOutput({});
  }

  const CompiledRoutine& routine = routines_[active_routine_index_];
  while (phase_ == RunnerPhase::kRunning) {
    if (step_index_ >= routine.steps_.size()) {
      CancelAllBackground(in.now);
      phase_ = RunnerPhase::kFinished;
      return MakeOutput({});
    }

    DriveCommand drive{};
    std::optional<std::uint8_t> step_phase_tag =
        StepPhaseTag(active_routine_index_, step_index_);
    const BranchStatus status =
        StepCurrentStep(routine, in, dt_ns, drive, &step_phase_tag);
    if (status == BranchStatus::kFailed) {
      Abort(in.now);
      return MakeOutput({});
    }
    if (status == BranchStatus::kRunning) {
      return MakeOutput(drive, step_phase_tag);
    }

    ResetStepRuntime();
    ++step_index_;
  }

  return MakeOutput({});
}

void RoutineRunner::Cancel(talos::Time now) {
  if (phase_ == RunnerPhase::kRunning) {
    CancelActiveStep(now);
  }
  CancelAllBackground(now);
  ResetStepRuntime();
  has_last_tick_time_ = false;
  last_tick_time_ = talos::Time{};
  step_index_ = 0;
  phase_ = RunnerPhase::kIdle;
}

void RoutineRunner::Reset() {
  Cancel(has_last_tick_time_ ? last_tick_time_ : talos::Time{});
}

bool RoutineRunner::StepBackgroundActions(talos::Time now) {
  for (BackgroundSlot& slot : background_slots_) {
    if (!slot.active) {
      continue;
    }
    const ActionContext ctx = MakeActionContext(
        now, slot.start_time, slot.last_step_time, alliance_red_);
    slot.last_step_time = now;

    if (slot.timeout_ns > 0 && ctx.elapsed.count() >= slot.timeout_ns) {
      const ActionId id = slot.action_id;
      const bool abort_on_fail = slot.abort_on_failure;
      slot = BackgroundSlot{};
      --active_background_count_;
      actions_->Action(id).Cancel(ctx);
      if (abort_on_fail) {
        return false;
      }
      continue;
    }

    const ActionStatus status = actions_->Action(slot.action_id).Step(ctx);
    switch (status) {
      case ActionStatus::kRunning:
        break;
      case ActionStatus::kSucceeded:
        slot = BackgroundSlot{};
        --active_background_count_;
        break;
      case ActionStatus::kFailed: {
        const bool abort_on_fail = slot.abort_on_failure;
        slot = BackgroundSlot{};
        --active_background_count_;
        if (abort_on_fail) {
          return false;
        }
        break;
      }
      default:
        // Unknown ActionStatus enum value: fail closed.
        slot = BackgroundSlot{};
        --active_background_count_;
        return false;
    }
  }
  return true;
}

bool RoutineRunner::LaunchBackgroundAction(ActionId action_id,
                                           std::int64_t timeout_ns,
                                           bool abort_on_failure,
                                           talos::Time now) {
  BackgroundSlot* target = nullptr;
  for (BackgroundSlot& slot : background_slots_) {
    if (!slot.active) {
      continue;
    }
    if (slot.action_id == action_id ||
        ActionsShareRequirement(*actions_, slot.action_id, action_id)) {
      const ActionId prev_id = slot.action_id;
      const ActionContext cancel_ctx = MakeActionContext(
          now, slot.start_time, slot.last_step_time, alliance_red_);
      slot = BackgroundSlot{};
      --active_background_count_;
      actions_->Action(prev_id).Cancel(cancel_ctx);
      if (target == nullptr) {
        target = &slot;
      }
    }
  }
  if (target == nullptr) {
    for (BackgroundSlot& slot : background_slots_) {
      if (!slot.active) {
        target = &slot;
        break;
      }
    }
  }
  if (target == nullptr) {
    // Fixed background table full: fail closed rather than allocating or
    // silently dropping the action (REQ-RT-06).
    return false;
  }

  *target = BackgroundSlot{
      .active = true,
      .action_id = action_id,
      .start_time = now,
      .last_step_time = now,
      .timeout_ns = timeout_ns,
      .abort_on_failure = abort_on_failure,
  };
  ++active_background_count_;

  const ActionContext ctx = MakeActionContext(now, now, now, alliance_red_);
  AutoAction& action = actions_->Action(action_id);
  action.Start(ctx);
  const ActionStatus status = action.Step(ctx);
  switch (status) {
    case ActionStatus::kRunning:
      return true;
    case ActionStatus::kSucceeded:
      *target = BackgroundSlot{};
      --active_background_count_;
      return true;
    case ActionStatus::kFailed:
      *target = BackgroundSlot{};
      --active_background_count_;
      return !abort_on_failure;
    default:
      *target = BackgroundSlot{};
      --active_background_count_;
      return false;
  }
}

void RoutineRunner::CancelBackgroundAction(ActionId action_id,
                                           talos::Time now) {
  for (BackgroundSlot& slot : background_slots_) {
    if (slot.active && slot.action_id == action_id) {
      const ActionContext ctx = MakeActionContext(
          now, slot.start_time, slot.last_step_time, alliance_red_);
      slot = BackgroundSlot{};
      --active_background_count_;
      actions_->Action(action_id).Cancel(ctx);
      return;
    }
  }
}

void RoutineRunner::CancelBackgroundConflicts(ActionId action_id,
                                              talos::Time now) {
  for (BackgroundSlot& slot : background_slots_) {
    if (!slot.active) {
      continue;
    }
    if (slot.action_id == action_id ||
        ActionsShareRequirement(*actions_, slot.action_id, action_id)) {
      const ActionId prev_id = slot.action_id;
      const ActionContext ctx = MakeActionContext(
          now, slot.start_time, slot.last_step_time, alliance_red_);
      slot = BackgroundSlot{};
      --active_background_count_;
      actions_->Action(prev_id).Cancel(ctx);
    }
  }
}

void RoutineRunner::CancelBackgroundBySubsystem(std::string_view subsystem,
                                                talos::Time now) {
  for (BackgroundSlot& slot : background_slots_) {
    if (!slot.active) {
      continue;
    }
    if (ActionRequiresSubsystem(*actions_, slot.action_id, subsystem)) {
      const ActionId prev_id = slot.action_id;
      const ActionContext ctx = MakeActionContext(
          now, slot.start_time, slot.last_step_time, alliance_red_);
      slot = BackgroundSlot{};
      --active_background_count_;
      actions_->Action(prev_id).Cancel(ctx);
    }
  }
}

void RoutineRunner::CancelAllBackground(talos::Time now) {
  for (BackgroundSlot& slot : background_slots_) {
    if (!slot.active) {
      continue;
    }
    const ActionId id = slot.action_id;
    const ActionContext ctx = MakeActionContext(
        now, slot.start_time, slot.last_step_time, alliance_red_);
    slot = BackgroundSlot{};
    --active_background_count_;
    actions_->Action(id).Cancel(ctx);
  }
  active_background_count_ = 0;
}

void RoutineRunner::InvokeStopSubsystem(const CompiledRoutine& routine,
                                        std::size_t stop_target_index) const {
  if (!config_.on_stop_subsystem ||
      stop_target_index >= routine.stop_targets_.size()) {
    return;
  }
  const detail::SubsystemStopTarget& target =
      routine.stop_targets_[stop_target_index];
  config_.on_stop_subsystem(target.subsystem, target.source);
}

RoutineRunner::BranchStatus RoutineRunner::StepCurrentStep(
    const CompiledRoutine& routine, const RunnerInput& in, std::int64_t dt_ns,
    DriveCommand& drive_out, std::optional<std::uint8_t>* step_phase_tag) {
  const detail::CompiledStep& step = routine.steps_[step_index_];
  if (!detail::IsCompoundKind(step.kind)) {
    return StepLeaf(routine, step.branches[0], branch_states_[0], in, dt_ns,
                    /*motion_paused=*/false, step_phase_tag, drive_out);
  }

  std::size_t motion_idx = step.branch_count;
  for (std::size_t i = 0; i < step.branch_count; ++i) {
    if (detail::IsMotionKind(step.branches[i].kind)) {
      motion_idx = i;
      break;
    }
  }
  const bool has_motion_branch = motion_idx < step.branch_count;
  bool motion_branch_ran = false;
  bool all_finished = true;

  auto finish_compound_early = [&](std::size_t winner_idx) {
    for (std::size_t j = 0; j < step.branch_count; ++j) {
      if (j != winner_idx && branch_states_[j].initialized &&
          !branch_states_[j].finished) {
        CancelBranch(step.branches[j], branch_states_[j], in.now);
      }
    }
    drive_out = {};
    return BranchStatus::kSucceeded;
  };

  // Run any active motion branch first so sibling action branches observe this
  // tick's exact `drive_out.active` through `ActionContext::motion_paused`.
  if (has_motion_branch && !branch_states_[motion_idx].finished) {
    DriveCommand branch_drive{};
    const BranchStatus st = StepLeaf(
        routine, step.branches[motion_idx], branch_states_[motion_idx], in,
        dt_ns, /*motion_paused=*/false, step_phase_tag, branch_drive);
    drive_out = branch_drive;
    if (st == BranchStatus::kFailed) {
      return BranchStatus::kFailed;
    }
    if (st == BranchStatus::kSucceeded) {
      branch_states_[motion_idx].finished = true;
      if (step.kind == RoutineStepKind::kRace ||
          (step.kind == RoutineStepKind::kDeadline && motion_idx == 0)) {
        return finish_compound_early(motion_idx);
      }
    } else {
      motion_branch_ran = true;
      all_finished = false;
    }
  }

  const bool motion_paused =
      has_motion_branch &&
      (motion_branch_ran ? !drive_out.active : !in.pose_valid);

  for (std::size_t i = 0; i < step.branch_count; ++i) {
    if (i == motion_idx || branch_states_[i].finished) {
      continue;
    }
    DriveCommand unused_drive{};
    const BranchStatus st =
        StepLeaf(routine, step.branches[i], branch_states_[i], in, dt_ns,
                 motion_paused, step_phase_tag, unused_drive);
    if (st == BranchStatus::kFailed) {
      return BranchStatus::kFailed;
    }
    if (st == BranchStatus::kSucceeded) {
      branch_states_[i].finished = true;
      if (step.kind == RoutineStepKind::kRace ||
          (step.kind == RoutineStepKind::kDeadline && i == 0)) {
        return finish_compound_early(i);
      }
    } else {
      all_finished = false;
    }
  }
  if (all_finished) {
    drive_out = {};
    return BranchStatus::kSucceeded;
  }
  return BranchStatus::kRunning;
}

RoutineRunner::BranchStatus RoutineRunner::StepLeaf(
    const CompiledRoutine& routine, const detail::CompiledLeafStep& leaf,
    BranchState& state, const RunnerInput& in, std::int64_t dt_ns,
    bool motion_paused, std::optional<std::uint8_t>* step_phase_tag,
    DriveCommand& drive_out) {
  switch (leaf.kind) {
    case RoutineStepKind::kMpcc:
      if (!state.initialized) {
        CancelBackgroundBySubsystem(kDrivetrainSubsystem, in.now);
      }
      state.initialized = true;
      return StepMpcc(routine, leaf, in, dt_ns, drive_out);
    case RoutineStepKind::kFollow:
      if (!state.initialized) {
        CancelBackgroundBySubsystem(kDrivetrainSubsystem, in.now);
      }
      state.initialized = true;
      return StepFollow(routine, leaf, in, drive_out);
    case RoutineStepKind::kDriveTo:
      if (!state.initialized) {
        CancelBackgroundBySubsystem(kDrivetrainSubsystem, in.now);
      }
      state.initialized = true;
      return StepDriveTo(routine, leaf, in, drive_out);
    case RoutineStepKind::kWait: {
      if (!state.initialized) {
        state.initialized = true;
        state.start_time = in.now;
        state.last_step_time = in.now;
        return BranchStatus::kRunning;
      }
      state.last_step_time = in.now;
      const talos::Duration elapsed =
          ClampNonNegativeDuration(in.now - state.start_time);
      return elapsed.count() >= leaf.duration_ns ? BranchStatus::kSucceeded
                                                 : BranchStatus::kRunning;
    }
    case RoutineStepKind::kDo: {
      AutoAction& action = actions_->Action(leaf.action_id);
      if (!state.initialized) {
        CancelBackgroundConflicts(leaf.action_id, in.now);
        state.initialized = true;
        state.start_time = in.now;
        state.last_step_time = in.now;
        const ActionContext ctx =
            MakeActionContext(in.now, in.now, in.now, alliance_red_,
                              motion_paused, step_phase_tag);
        action.Start(ctx);
        const ActionStatus st = action.Step(ctx);
        if (st == ActionStatus::kRunning) {
          return BranchStatus::kRunning;
        }
        state.finished = true;
        return st == ActionStatus::kSucceeded ? BranchStatus::kSucceeded
                                              : BranchStatus::kFailed;
      }
      const talos::Time prev_step_time = state.last_step_time;
      state.last_step_time = in.now;
      const ActionContext ctx =
          MakeActionContext(in.now, state.start_time, prev_step_time,
                            alliance_red_, motion_paused, step_phase_tag);
      if (leaf.duration_ns > 0 && ctx.elapsed.count() >= leaf.duration_ns) {
        state.finished = true;
        const ActionContext cancel_ctx = MakeActionContext(
            in.now, state.start_time, prev_step_time, alliance_red_);
        action.Cancel(cancel_ctx);
        return BranchStatus::kFailed;
      }
      const ActionStatus st = action.Step(ctx);
      if (st == ActionStatus::kRunning) {
        return BranchStatus::kRunning;
      }
      state.finished = true;
      return st == ActionStatus::kSucceeded ? BranchStatus::kSucceeded
                                            : BranchStatus::kFailed;
    }
    case RoutineStepKind::kStart:
      state.initialized = true;
      state.finished = true;
      return LaunchBackgroundAction(leaf.action_id, /*timeout_ns=*/0,
                                    /*abort_on_failure=*/false, in.now)
                 ? BranchStatus::kSucceeded
                 : BranchStatus::kFailed;
    case RoutineStepKind::kStop:
      state.initialized = true;
      state.finished = true;
      if (leaf.action_id != kInvalidActionId) {
        CancelBackgroundAction(leaf.action_id, in.now);
      } else {
        if (leaf.stop_target_index < routine.stop_targets_.size()) {
          CancelBackgroundBySubsystem(
              routine.stop_targets_[leaf.stop_target_index].subsystem, in.now);
        }
        InvokeStopSubsystem(routine, leaf.stop_target_index);
      }
      return BranchStatus::kSucceeded;
    default:
      return BranchStatus::kFailed;
  }
}

void RoutineRunner::CancelBranch(const detail::CompiledLeafStep& leaf,
                                 BranchState& state, talos::Time now) {
  if (!state.initialized || state.finished) {
    return;
  }
  state.finished = true;
  switch (leaf.kind) {
    case RoutineStepKind::kDo: {
      const ActionContext ctx = MakeActionContext(
          now, state.start_time, state.last_step_time, alliance_red_);
      actions_->Action(leaf.action_id).Cancel(ctx);
      break;
    }
    case RoutineStepKind::kMpcc:
      mpcc_.reset();
      motion_ = MotionState{};
      break;
    case RoutineStepKind::kFollow:
      follower_.reset();
      event_cursor_.reset();
      motion_ = MotionState{};
      break;
    case RoutineStepKind::kDriveTo:
      follower_.reset();
      straight_line_traj_.clear();
      motion_ = MotionState{};
      break;
    case RoutineStepKind::kWait:
    case RoutineStepKind::kStart:
    case RoutineStepKind::kStop:
    default:
      break;
  }
}

void RoutineRunner::CancelActiveStep(talos::Time now) {
  if (active_routine_index_ >= routines_.size()) {
    return;
  }
  const CompiledRoutine& routine = routines_[active_routine_index_];
  if (step_index_ >= routine.steps_.size()) {
    return;
  }
  const detail::CompiledStep& step = routine.steps_[step_index_];
  for (std::size_t i = 0; i < step.branch_count; ++i) {
    CancelBranch(step.branches[i], branch_states_[i], now);
  }
}

void RoutineRunner::ResetStepRuntime() noexcept {
  for (BranchState& st : branch_states_) {
    st = BranchState{};
  }
  motion_ = MotionState{};
  mpcc_.reset();
  follower_.reset();
  event_cursor_.reset();
  straight_line_traj_.clear();
}

void RoutineRunner::Abort(talos::Time now) {
  CancelActiveStep(now);
  CancelAllBackground(now);
  ResetStepRuntime();
  phase_ = RunnerPhase::kAborted;
}

RunnerOutput RoutineRunner::MakeOutput(
    const DriveCommand& drive,
    std::optional<std::uint8_t> phase_tag) const noexcept {
  return RunnerOutput{
      .phase = phase_,
      .step_index = step_index_,
      .drive = drive,
      .active_background_actions = active_background_count_,
      .phase_tag = phase_tag,
  };
}

}  // namespace frc::autonomous
