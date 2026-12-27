#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

#include "frc/autonomous/action.h"
#include "frc/autonomous/routine_runner.h"
#include "frc/autonomous/routine_runner_internal.h"
#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/straight_line.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/geometry/se2.h"
#include "talOS/geometry/so2.h"
#include "talOS/node/handles.h"

namespace frc::autonomous {
namespace {

using frc::trajectory::EventMarker;
using frc::trajectory::FollowerOutput;
using frc::trajectory::MakeStraightLine;
using frc::trajectory::MpccController;
using frc::trajectory::MpccOutput;
using frc::trajectory::SpatialEventMarker;
using frc::trajectory::SpatialPath;
using frc::trajectory::SpatialSample;
using frc::trajectory::SpatialStop;
using frc::trajectory::SpeedsFrame;
using frc::trajectory::Trajectory;

constexpr double kStopPosMatchEpsM = 1e-3;

struct FieldVelocity {
  double vx_mps = 0.0;
  double vy_mps = 0.0;
};

bool IsValidSpeedsFrame(SpeedsFrame frame) noexcept {
  return frame == SpeedsFrame::kField || frame == SpeedsFrame::kRobot;
}

bool IsFiniteInputKinematics(const RunnerInput& in) noexcept {
  return IsValidSpeedsFrame(in.velocity_frame) &&
         detail::IsFinitePose(in.pose) && std::isfinite(in.vx_mps) &&
         std::isfinite(in.vy_mps) && std::isfinite(in.omega_radps);
}

FieldVelocity ProjectToFieldVelocity(const RunnerInput& in) noexcept {
  if (in.velocity_frame == SpeedsFrame::kField) {
    return FieldVelocity{.vx_mps = in.vx_mps, .vy_mps = in.vy_mps};
  }
  const double yaw = in.pose.angle();
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  return FieldVelocity{
      .vx_mps = c * in.vx_mps - s * in.vy_mps,
      .vy_mps = s * in.vx_mps + c * in.vy_mps,
  };
}

std::int64_t SaturatingAddNs(std::int64_t base_ns,
                             std::int64_t delta_ns) noexcept {
  if (delta_ns <= 0) {
    return base_ns;
  }
  if (base_ns > std::numeric_limits<std::int64_t>::max() - delta_ns) {
    return std::numeric_limits<std::int64_t>::max();
  }
  return base_ns + delta_ns;
}

}  // namespace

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
      motion_.mpcc_dwell_elapsed_ns =
          SaturatingAddNs(motion_.mpcc_dwell_elapsed_ns, dt_ns);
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
      if (s_proj_m >= stop.s_m - MpccController::kStopReleaseRadius_m &&
          dist_m <= MpccController::kStopReleaseRadius_m &&
          speed_mps <= MpccController::kStopReleaseSpeed_mps) {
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
  const double supply_voltage_v =
      (in.supply_voltage_v.has_value() && std::isfinite(*in.supply_voltage_v) &&
       *in.supply_voltage_v > 0.0)
          ? *in.supply_voltage_v
          : 0.0;
  const MpccOutput mpcc_out =
      mpcc_.step(path, in.pose, in.vx_mps, in.vy_mps, in.omega_radps, cmd_dt_s,
                 SpeedsFrame::kRobot, in.velocity_frame, supply_voltage_v,
                 in.max_linear_accel_mps2.value_or(0.0));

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
    const RunnerInput& in, DriveCommand& drive_out) {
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
  const std::int64_t step_ns =
      advance_time ? std::max<std::int64_t>(
                         0, (in.now - motion_.last_follow_time).count())
                   : 0;
  if (first_tick) {
    follower_.reset();
    event_cursor_.reset();
    motion_ = MotionState{
        .initialized = true,
        .prev_valid = true,
        .last_follow_time = in.now,
    };
  } else {
    motion_.prev_valid = true;
    motion_.last_follow_time = in.now;
    if (advance_time) {
      const std::int64_t path_step_ns =
          max_path_step_ns_ > 0 ? std::min(step_ns, max_path_step_ns_)
                                : step_ns;
      motion_.elapsed_ns = SaturatingAddNs(motion_.elapsed_ns, path_step_ns);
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

  // Pass uncapped step_dt_s so HolonomicFollower triggers its own stall reset
  // (FF + P only) whenever step_dt_s > config_.follower.max_step_s.
  const double step_dt_s =
      advance_time ? static_cast<double>(step_ns) * detail::kSecondsPerNano
                   : 0.0;
  const FollowerOutput out =
      follower_.step(traj, t_s, in.pose, step_dt_s, SpeedsFrame::kRobot);
  if (!out.valid) {
    motion_.prev_valid = false;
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

bool RoutineRunner::HasEstimateStepped(const RunnerInput& in,
                                       double curr_field_vx_mps,
                                       double curr_field_vy_mps,
                                       std::int64_t step_ns) const noexcept {
  if (config_.drive_to_replan_step_m <= 0.0 &&
      config_.drive_to_replan_step_rad <= 0.0) {
    return false;
  }

  double dt_s = 0.0;
  if (in.pose_sample_time_ns != 0 && motion_.prev_sample_time_ns != 0) {
    if (in.pose_sample_time_ns > motion_.prev_sample_time_ns) {
      dt_s = static_cast<double>(in.pose_sample_time_ns -
                                 motion_.prev_sample_time_ns) *
             detail::kSecondsPerNano;
    }
  } else if (in.pose_sample_time_ns == 0 && motion_.prev_sample_time_ns == 0) {
    dt_s = static_cast<double>(step_ns) * detail::kSecondsPerNano;
  }

  const double vx_mps = (motion_.prev_field_vx_mps + curr_field_vx_mps) / 2.0;
  const double vy_mps = (motion_.prev_field_vy_mps + curr_field_vy_mps) / 2.0;
  const double omega_radps = (motion_.prev_omega_radps + in.omega_radps) / 2.0;

  if (config_.drive_to_replan_step_m > 0.0) {
    const double dx_m =
        (in.pose.translation().x() - motion_.prev_pose.translation().x()) -
        vx_mps * dt_s;
    const double dy_m =
        (in.pose.translation().y() - motion_.prev_pose.translation().y()) -
        vy_mps * dt_s;
    // Negated <= fails closed on NaN (e.g., Inf * 0.0) and +Inf.
    if (!(std::hypot(dx_m, dy_m) <= config_.drive_to_replan_step_m)) {
      return true;
    }
  }

  if (config_.drive_to_replan_step_rad > 0.0) {
    const double raw_dyaw_rad =
        talos::geometry::WrapAngle(in.pose.angle() - motion_.prev_pose.angle());
    const double dyaw_rad =
        talos::geometry::WrapAngle(raw_dyaw_rad - omega_radps * dt_s);
    // Negated <= fails closed on NaN from non-finite angular velocity.
    if (!(std::abs(dyaw_rad) <= config_.drive_to_replan_step_rad)) {
      return true;
    }
  }

  return false;
}

RoutineRunner::BranchStatus RoutineRunner::StepDriveTo(
    const CompiledRoutine& routine, const detail::CompiledLeafStep& leaf,
    const RunnerInput& in, DriveCommand& drive_out) {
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

  const FieldVelocity curr_vel = ProjectToFieldVelocity(in);
  const bool had_continuity = motion_.initialized && motion_.prev_valid;
  const std::int64_t step_ns =
      had_continuity ? std::max<std::int64_t>(
                           0, (in.now - motion_.last_follow_time).count())
                     : 0;
  const bool need_replan =
      !had_continuity ||
      HasEstimateStepped(in, curr_vel.vx_mps, curr_vel.vy_mps, step_ns);

  std::int64_t next_elapsed_ns = 0;
  double step_dt_s = 0.0;
  if (need_replan) {
    follower_.reset();
    frc::trajectory::StraightLineLimits limits = config_.straight_line;
    if (compiled_pose.max_linear_mps.has_value()) {
      limits.max_linear_mps =
          std::min(limits.max_linear_mps, *compiled_pose.max_linear_mps);
    }
    const auto res =
        MakeStraightLine(in.pose, target, limits, straight_line_traj_);
    if (!res) {
      straight_line_traj_.clear();
      motion_.initialized = false;
      motion_.prev_valid = false;
      drive_out = {};
      return BranchStatus::kRunning;
    }
    next_elapsed_ns = 0;
    step_dt_s = 0.0;
  } else {
    const std::int64_t path_step_ns =
        max_path_step_ns_ > 0 ? std::min(step_ns, max_path_step_ns_) : step_ns;
    next_elapsed_ns = SaturatingAddNs(motion_.elapsed_ns, path_step_ns);
    // Pass uncapped step_dt_s so HolonomicFollower triggers its own stall reset
    // (FF + P only) whenever step_dt_s > config_.follower.max_step_s.
    step_dt_s = static_cast<double>(step_ns) * detail::kSecondsPerNano;
  }

  const double t_s =
      static_cast<double>(next_elapsed_ns) * detail::kSecondsPerNano;
  const FollowerOutput out = follower_.step(straight_line_traj_, t_s, in.pose,
                                            step_dt_s, SpeedsFrame::kRobot);
  if (!out.valid) {
    motion_.prev_valid = false;
    drive_out = {};
    return BranchStatus::kRunning;
  }
  if (out.finished && (!compiled_pose.position_tolerance_m.has_value() ||
                       std::hypot(out.x_error_m, out.y_error_m) <=
                           *compiled_pose.position_tolerance_m)) {
    drive_out = {};
    return BranchStatus::kSucceeded;
  }

  motion_.initialized = true;
  motion_.prev_valid = true;
  motion_.elapsed_ns = next_elapsed_ns;
  motion_.last_follow_time = in.now;
  motion_.prev_pose = in.pose;
  motion_.prev_sample_time_ns = in.pose_sample_time_ns;
  motion_.prev_field_vx_mps = curr_vel.vx_mps;
  motion_.prev_field_vy_mps = curr_vel.vy_mps;
  motion_.prev_omega_radps = in.omega_radps;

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

}  // namespace frc::autonomous
