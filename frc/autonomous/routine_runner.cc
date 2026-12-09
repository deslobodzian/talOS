#include "frc/autonomous/routine_runner.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/autonomous/action.h"
#include "frc/autonomous/routine_runner_internal.h"
#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/routine_grammar.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/straight_line.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/geometry/se2.h"
#include "talOS/node/handles.h"

namespace frc::autonomous {
namespace {

using frc::trajectory::EventMarker;
using frc::trajectory::FollowerOutput;
using frc::trajectory::MakeStraightLine;
using frc::trajectory::MpccOutput;
using frc::trajectory::RoutineStepKind;
using frc::trajectory::SpatialEventMarker;
using frc::trajectory::SpatialPath;
using frc::trajectory::SpatialSample;
using frc::trajectory::SpatialStop;
using frc::trajectory::SpeedsFrame;
using frc::trajectory::StraightLineLimits;
using frc::trajectory::Trajectory;

// Matches MpccController's interior stop capture thresholds (mpcc_controller.cc
// kStopReleaseRadius_m = 0.06 m, kStopReleaseSpeed_mps = 0.35 m/s) so stop
// dwells intercept interior stops before MPCC releases them.
constexpr double kStopDwellRadiusM = 0.06;
constexpr double kStopDwellSpeedMps = 0.35;
constexpr double kStopPosMatchEpsM = 1e-3;

bool IsFiniteInputKinematics(const RunnerInput& in) noexcept {
  return detail::IsFinitePose(in.pose) && std::isfinite(in.vx_mps) &&
         std::isfinite(in.vy_mps) && std::isfinite(in.omega_radps);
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

ActionContext MakeActionContext(talos::Time now, talos::Time start_time,
                                talos::Time last_step_time,
                                bool alliance_red) noexcept {
  return ActionContext{
      .now = now,
      .elapsed = ClampNonNegativeDuration(now - start_time),
      .dt = ClampNonNegativeDuration(now - last_step_time),
      .alliance_red = alliance_red,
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
  if (alliance_red && routine.requires_motion() && !routine.has_red_assets()) {
    phase_ = RunnerPhase::kAborted;
    return;
  }

  active_routine_index_ = routine_index;
  phase_ = RunnerPhase::kRunning;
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
    const BranchStatus status = StepCurrentStep(routine, in, dt_ns, drive);
    if (status == BranchStatus::kFailed) {
      Abort(in.now);
      return MakeOutput({});
    }
    if (status == BranchStatus::kRunning) {
      return MakeOutput(drive);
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
    if (slot.active && slot.action_id == action_id) {
      const ActionContext cancel_ctx = MakeActionContext(
          now, slot.start_time, slot.last_step_time, alliance_red_);
      slot = BackgroundSlot{};
      --active_background_count_;
      actions_->Action(action_id).Cancel(cancel_ctx);
      target = &slot;
      break;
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
    DriveCommand& drive_out) {
  const detail::CompiledStep& step = routine.steps_[step_index_];
  if (!detail::IsCompoundKind(step.kind)) {
    return StepLeaf(routine, step.branches[0], branch_states_[0], in, dt_ns,
                    drive_out);
  }

  bool all_finished = true;
  for (std::size_t i = 0; i < step.branch_count; ++i) {
    if (branch_states_[i].finished) {
      continue;
    }
    DriveCommand branch_drive{};
    const BranchStatus st = StepLeaf(
        routine, step.branches[i], branch_states_[i], in, dt_ns, branch_drive);
    if (detail::IsMotionKind(step.branches[i].kind)) {
      drive_out = branch_drive;
    }
    if (st == BranchStatus::kFailed) {
      return BranchStatus::kFailed;
    }
    if (st == BranchStatus::kSucceeded) {
      branch_states_[i].finished = true;
      if (step.kind == RoutineStepKind::kRace ||
          (step.kind == RoutineStepKind::kDeadline && i == 0)) {
        for (std::size_t j = 0; j < step.branch_count; ++j) {
          if (j != i && branch_states_[j].initialized &&
              !branch_states_[j].finished) {
            CancelBranch(step.branches[j], branch_states_[j], in.now);
          }
        }
        drive_out = {};
        return BranchStatus::kSucceeded;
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
    DriveCommand& drive_out) {
  switch (leaf.kind) {
    case RoutineStepKind::kMpcc:
      state.initialized = true;
      return StepMpcc(routine, leaf, in, dt_ns, drive_out);
    case RoutineStepKind::kFollow:
      state.initialized = true;
      return StepFollow(routine, leaf, in, dt_ns, drive_out);
    case RoutineStepKind::kDriveTo:
      state.initialized = true;
      return StepDriveTo(routine, leaf, in, dt_ns, drive_out);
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
        CancelBackgroundAction(leaf.action_id, in.now);
        state.initialized = true;
        state.start_time = in.now;
        state.last_step_time = in.now;
        const ActionContext ctx =
            MakeActionContext(in.now, in.now, in.now, alliance_red_);
        action.Start(ctx);
        const ActionStatus st = action.Step(ctx);
        if (st == ActionStatus::kRunning) {
          return BranchStatus::kRunning;
        }
        state.finished = true;
        return st == ActionStatus::kSucceeded ? BranchStatus::kSucceeded
                                              : BranchStatus::kFailed;
      }
      const ActionContext ctx = MakeActionContext(
          in.now, state.start_time, state.last_step_time, alliance_red_);
      state.last_step_time = in.now;
      if (leaf.duration_ns > 0 && ctx.elapsed.count() >= leaf.duration_ns) {
        state.finished = true;
        action.Cancel(ctx);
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
        InvokeStopSubsystem(routine, leaf.stop_target_index);
      }
      return BranchStatus::kSucceeded;
    default:
      return BranchStatus::kFailed;
  }
}

RoutineRunner::BranchStatus RoutineRunner::StepMpcc(
    const CompiledRoutine& routine, const detail::CompiledLeafStep& leaf,
    const RunnerInput& in, std::int64_t dt_ns, DriveCommand& drive_out) {
  drive_out = {};
  if (!in.pose_valid || !IsFiniteInputKinematics(in)) {
    motion_.prev_valid = false;
    return BranchStatus::kRunning;
  }

  const detail::CompiledSpatialPath& compiled_path =
      routine.paths_[leaf.asset_index];
  if (alliance_red_ && !compiled_path.red.has_value()) {
    return BranchStatus::kFailed;
  }
  const SpatialPath& path =
      alliance_red_ ? *compiled_path.red : compiled_path.blue;
  const std::span<const SpatialStop> stops = path.stops();

  auto skip_zero_dwells = [&]() noexcept {
    while (motion_.mpcc_next_stop_idx < stops.size() &&
           !(stops[motion_.mpcc_next_stop_idx].dwell_s > 0.0)) {
      ++motion_.mpcc_next_stop_idx;
    }
  };
  auto enter_dwell = [&](double dwell_s, bool is_end_dwell) noexcept {
    std::int64_t target_ns = 0;
    (void)detail::ConvertDurationToNanos(dwell_s, target_ns);
    ++motion_.mpcc_next_stop_idx;
    motion_.mpcc_dwelling = true;
    motion_.mpcc_end_dwell_pending = is_end_dwell;
    motion_.mpcc_dwell_elapsed_ns = 0;
    motion_.mpcc_dwell_target_ns = target_ns;
    drive_out = DriveCommand{.active = true};
  };

  const bool had_prev_valid = motion_.prev_valid;
  if (!motion_.initialized) {
    mpcc_.reset();
    spatial_event_cursor_.reset(path);
    motion_ = MotionState{.initialized = true, .prev_valid = true};
    skip_zero_dwells();
    if (motion_.mpcc_next_stop_idx < stops.size() &&
        stops[motion_.mpcc_next_stop_idx].s_m <= kStopPosMatchEpsM) {
      if (!FireSpatialMarkers(routine, compiled_path, path, 0.0, in.now)) {
        return BranchStatus::kFailed;
      }
      enter_dwell(stops[motion_.mpcc_next_stop_idx].dwell_s,
                  /*is_end_dwell=*/false);
      return BranchStatus::kRunning;
    }
  } else {
    motion_.prev_valid = true;
  }

  if (motion_.mpcc_dwelling) {
    if (had_prev_valid) {
      motion_.mpcc_dwell_elapsed_ns += dt_ns;
    }
    if (motion_.mpcc_dwell_elapsed_ns < motion_.mpcc_dwell_target_ns) {
      drive_out = DriveCommand{.active = true};
      return BranchStatus::kRunning;
    }
    motion_.mpcc_dwelling = false;
    if (motion_.mpcc_end_dwell_pending) {
      motion_.mpcc_end_dwell_pending = false;
      drive_out = {};
      return BranchStatus::kSucceeded;
    }
  }

  // Intercept interior stop waypoints with positive dwell_s before
  // MpccController releases its internal stop latch.
  skip_zero_dwells();
  const double total_len_m = path.total_length_m();
  if (motion_.mpcc_next_stop_idx < stops.size()) {
    const SpatialStop& stop = stops[motion_.mpcc_next_stop_idx];
    if (stop.s_m < total_len_m - kStopPosMatchEpsM) {
      const double mx_m = in.pose.translation().x();
      const double my_m = in.pose.translation().y();
      const double s_proj_m =
          path.project(mx_m, my_m, motion_.mpcc_progress_s_m);
      const SpatialSample stop_ref = path.sample(stop.s_m);
      const double dist_m =
          std::hypot(mx_m - stop_ref.x_m, my_m - stop_ref.y_m);
      const double speed_mps = std::hypot(in.vx_mps, in.vy_mps);
      if (s_proj_m >= stop.s_m - kStopDwellRadiusM &&
          dist_m <= kStopDwellRadiusM && speed_mps <= kStopDwellSpeedMps) {
        motion_.mpcc_progress_s_m =
            std::max(motion_.mpcc_progress_s_m, stop.s_m);
        if (!FireSpatialMarkers(routine, compiled_path, path,
                                motion_.mpcc_progress_s_m, in.now)) {
          return BranchStatus::kFailed;
        }
        enter_dwell(stop.dwell_s, /*is_end_dwell=*/false);
        return BranchStatus::kRunning;
      }
    }
  }

  const double dt_s = static_cast<double>(dt_ns) * detail::kSecondsPerNano;
  // MpccController requires strictly positive cmd_dt_s; fall back to nominal
  // configured dt on the first tick or duplicate timestamps.
  const double cmd_dt_s =
      dt_s > 0.0 ? dt_s
                 : std::min(mpcc_.config().dt_s, mpcc_.config().max_step_s);
  const MpccOutput mpcc_out =
      mpcc_.step(path, in.pose, in.vx_mps, in.vy_mps, in.omega_radps, cmd_dt_s,
                 SpeedsFrame::kRobot, in.velocity_frame);

  motion_.mpcc_progress_s_m =
      std::max(motion_.mpcc_progress_s_m, mpcc_out.progress_s_m);
  if (mpcc_out.finished) {
    motion_.mpcc_progress_s_m = total_len_m;
  }
  if (!FireSpatialMarkers(routine, compiled_path, path,
                          motion_.mpcc_progress_s_m, in.now)) {
    return BranchStatus::kFailed;
  }

  if (mpcc_out.finished) {
    // Advance past any unreached interior stops or zero-dwell stops so an
    // earlier interior stop can never masquerade as a final-waypoint dwell.
    while (motion_.mpcc_next_stop_idx < stops.size() &&
           (stops[motion_.mpcc_next_stop_idx].s_m <
                total_len_m - kStopPosMatchEpsM ||
            !(stops[motion_.mpcc_next_stop_idx].dwell_s > 0.0))) {
      ++motion_.mpcc_next_stop_idx;
    }
    if (motion_.mpcc_next_stop_idx < stops.size() &&
        stops[motion_.mpcc_next_stop_idx].s_m >=
            total_len_m - kStopPosMatchEpsM) {
      enter_dwell(stops[motion_.mpcc_next_stop_idx].dwell_s,
                  /*is_end_dwell=*/true);
      return BranchStatus::kRunning;
    }
    drive_out = {};
    return BranchStatus::kSucceeded;
  }

  if (!std::isfinite(mpcc_out.vx_mps) || !std::isfinite(mpcc_out.vy_mps) ||
      !std::isfinite(mpcc_out.omega_radps)) {
    drive_out = {};
    return BranchStatus::kRunning;
  }
  drive_out = DriveCommand{
      .active = true,
      .vx_mps = mpcc_out.vx_mps,
      .vy_mps = mpcc_out.vy_mps,
      .omega_radps = mpcc_out.omega_radps,
  };
  return BranchStatus::kRunning;
}

RoutineRunner::BranchStatus RoutineRunner::StepFollow(
    const CompiledRoutine& routine, const detail::CompiledLeafStep& leaf,
    const RunnerInput& in, std::int64_t dt_ns, DriveCommand& drive_out) {
  drive_out = {};
  if (!in.pose_valid || !IsFiniteInputKinematics(in)) {
    motion_.prev_valid = false;
    return BranchStatus::kRunning;
  }

  const detail::CompiledTrajectory& compiled_traj =
      routine.trajectories_[leaf.asset_index];
  if (alliance_red_ && !compiled_traj.red.has_value()) {
    return BranchStatus::kFailed;
  }
  const Trajectory& traj =
      alliance_red_ ? *compiled_traj.red : compiled_traj.blue;

  const bool first_tick = !motion_.initialized;
  const bool advance_time = !first_tick && motion_.prev_valid;
  if (first_tick) {
    follower_.reset();
    event_cursor_.reset();
    motion_ = MotionState{.initialized = true, .prev_valid = true};
  } else {
    motion_.prev_valid = true;
    if (advance_time) {
      motion_.elapsed_ns += dt_ns;
    }
  }

  const double t_s =
      static_cast<double>(motion_.elapsed_ns) * detail::kSecondsPerNano;
  const std::span<const EventMarker> all_events = traj.events();
  const std::span<const EventMarker> fired = event_cursor_.advance(traj, t_s);
  for (const EventMarker& marker : fired) {
    const auto idx = static_cast<std::size_t>(&marker - all_events.data());
    const ActionId action_id = compiled_traj.event_actions[idx];
    if (action_id != kInvalidActionId) {
      if (!LaunchBackgroundAction(action_id, /*timeout_ns=*/0,
                                  /*abort_on_failure=*/false, in.now)) {
        return BranchStatus::kFailed;
      }
    }
  }

  const double step_dt_s =
      advance_time ? static_cast<double>(dt_ns) * detail::kSecondsPerNano : 0.0;
  const FollowerOutput out =
      follower_.step(traj, t_s, in.pose, step_dt_s, SpeedsFrame::kRobot);
  if (!out.valid) {
    drive_out = {};
    return BranchStatus::kRunning;
  }
  if (out.finished) {
    drive_out = {};
    return BranchStatus::kSucceeded;
  }
  drive_out = DriveCommand{
      .active = true,
      .vx_mps = out.speeds.vx_mps,
      .vy_mps = out.speeds.vy_mps,
      .omega_radps = out.speeds.omega_radps,
  };
  return BranchStatus::kRunning;
}

RoutineRunner::BranchStatus RoutineRunner::StepDriveTo(
    const CompiledRoutine& routine, const detail::CompiledLeafStep& leaf,
    const RunnerInput& in, std::int64_t dt_ns, DriveCommand& drive_out) {
  drive_out = {};
  if (!in.pose_valid || !IsFiniteInputKinematics(in)) {
    motion_.prev_valid = false;
    return BranchStatus::kRunning;
  }

  const detail::CompiledPose& compiled_pose = routine.poses_[leaf.asset_index];
  if (alliance_red_ && !compiled_pose.red.has_value()) {
    return BranchStatus::kFailed;
  }
  const talos::geometry::SE2<double>& target =
      alliance_red_ ? *compiled_pose.red : compiled_pose.blue;

  const bool first_tick = !motion_.initialized;
  const bool advance_time = !first_tick && motion_.prev_valid;
  if (first_tick) {
    follower_.reset();
    const auto res = MakeStraightLine(in.pose, target, config_.straight_line,
                                      straight_line_traj_);
    if (!res) {
      straight_line_traj_.clear();
      return BranchStatus::kFailed;
    }
    motion_ = MotionState{.initialized = true, .prev_valid = true};
  } else {
    motion_.prev_valid = true;
    if (advance_time) {
      motion_.elapsed_ns += dt_ns;
    }
  }

  const double t_s =
      static_cast<double>(motion_.elapsed_ns) * detail::kSecondsPerNano;
  const double step_dt_s =
      advance_time ? static_cast<double>(dt_ns) * detail::kSecondsPerNano : 0.0;
  const FollowerOutput out = follower_.step(straight_line_traj_, t_s, in.pose,
                                            step_dt_s, SpeedsFrame::kRobot);
  if (!out.valid) {
    drive_out = {};
    return BranchStatus::kRunning;
  }
  if (out.finished) {
    drive_out = {};
    return BranchStatus::kSucceeded;
  }
  drive_out = DriveCommand{
      .active = true,
      .vx_mps = out.speeds.vx_mps,
      .vy_mps = out.speeds.vy_mps,
      .omega_radps = out.speeds.omega_radps,
  };
  return BranchStatus::kRunning;
}

bool RoutineRunner::FireSpatialMarkers(
    const CompiledRoutine& routine,
    const detail::CompiledSpatialPath& compiled_path, const SpatialPath& path,
    double progress_s_m, talos::Time now) {
  const std::span<const SpatialEventMarker> all_events = path.events();
  bool ok = true;
  spatial_event_cursor_.advance(progress_s_m, [&](const SpatialEventMarker& m) {
    if (!ok) {
      return;
    }
    const auto idx = static_cast<std::size_t>(&m - all_events.data());
    const detail::CompiledMarkerAction& action =
        compiled_path.marker_actions[idx];
    switch (action.kind) {
      case detail::MarkerActionKind::kNone:
        break;
      case detail::MarkerActionKind::kStartAction:
        if (!LaunchBackgroundAction(action.action_id, /*timeout_ns=*/0,
                                    /*abort_on_failure=*/false, now)) {
          ok = false;
        }
        break;
      case detail::MarkerActionKind::kDoAction:
        if (!LaunchBackgroundAction(action.action_id, action.timeout_ns,
                                    /*abort_on_failure=*/true, now)) {
          ok = false;
        }
        break;
      case detail::MarkerActionKind::kStopAction:
        CancelBackgroundAction(action.action_id, now);
        break;
      case detail::MarkerActionKind::kStopSubsystem:
        InvokeStopSubsystem(routine, action.stop_target_index);
        break;
    }
  });
  return ok;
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
    const DriveCommand& drive) const noexcept {
  return RunnerOutput{
      .phase = phase_,
      .step_index = step_index_,
      .drive = drive,
      .active_background_actions = active_background_count_,
  };
}

}  // namespace frc::autonomous
