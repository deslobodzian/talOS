#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/autonomous/action.h"
#include "frc/autonomous/field_mirror.h"
#include "frc/autonomous/routine_runner.h"
#include "frc/autonomous/routine_runner_internal.h"
#include "frc/trajectory/routine_grammar.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/geometry/se2.h"

namespace frc::autonomous {
namespace {

using frc::trajectory::AllianceFlip;
using frc::trajectory::EventMarker;
using frc::trajectory::FieldDimensions;
using frc::trajectory::IsValidAllianceFlip;
using frc::trajectory::ParseRoutineStep;
using frc::trajectory::RoutineStep;
using frc::trajectory::RoutineStepKind;
using frc::trajectory::RoutineStepParseResult;
using frc::trajectory::SpatialEventMarker;
using frc::trajectory::SpatialPath;
using frc::trajectory::Trajectory;
using frc::trajectory::TryFlipPose;

constexpr std::size_t kMinCompoundBranches = 2;
constexpr std::string_view kDrivetrainSubsystem = "drivetrain";

std::optional<std::string_view> FindSharedRequirement(
    const ActionMetadata& a, const ActionMetadata& b) noexcept {
  for (const std::string& req_a : a.requirements) {
    for (const std::string& req_b : b.requirements) {
      if (req_a == req_b) {
        return req_a;
      }
    }
  }
  return std::nullopt;
}

bool RequiresSubsystem(const ActionMetadata& meta,
                       std::string_view subsystem) noexcept {
  for (const std::string& req : meta.requirements) {
    if (req == subsystem) {
      return true;
    }
  }
  return false;
}

void SetError(std::string* error, std::string message) {
  if (error != nullptr) {
    *error = std::move(message);
  }
}

bool IsKnownSubsystem(std::string_view name,
                      const RoutineAssets& assets) noexcept {
  if (name.empty()) {
    return false;
  }
  for (const std::string& sub : assets.subsystems) {
    if (sub == name) {
      return true;
    }
  }
  if (assets.actions != nullptr) {
    for (const ActionMetadata& meta : assets.actions->Descriptors()) {
      if ((!meta.subsystem.empty() && meta.subsystem == name) ||
          RequiresSubsystem(meta, name)) {
        return true;
      }
    }
  }
  return false;
}

std::size_t InternStopTarget(std::vector<detail::SubsystemStopTarget>& targets,
                             std::string_view subsystem,
                             std::string_view source) {
  for (std::size_t i = 0; i < targets.size(); ++i) {
    if (targets[i].subsystem == subsystem && targets[i].source == source) {
      return i;
    }
  }
  const std::size_t idx = targets.size();
  targets.push_back(detail::SubsystemStopTarget{
      .subsystem = std::string{subsystem},
      .source = std::string{source},
  });
  return idx;
}

bool ResolveStopTarget(const RoutineStep& step, const RoutineAssets& assets,
                       std::vector<detail::SubsystemStopTarget>& stop_targets,
                       ActionId& out_action_id, std::size_t& out_stop_idx,
                       std::string_view context, std::string* error) {
  out_action_id = kInvalidActionId;
  out_stop_idx = kInvalidAssetIndex;

  if (step.source.has_value()) {
    out_stop_idx = InternStopTarget(stop_targets, step.target, *step.source);
    return true;
  }
  if (const auto id = assets.actions->Find(step.target); id.has_value()) {
    out_action_id = *id;
    return true;
  }
  if (IsKnownSubsystem(step.target, assets)) {
    out_stop_idx = InternStopTarget(stop_targets, step.target, "");
    return true;
  }
  SetError(error, std::string{context} + ": unknown stop target '" +
                      step.target + "'");
  return false;
}

bool ResolveSpatialMarkerAction(
    const SpatialEventMarker& marker, std::string_view path_name,
    const RoutineAssets& assets,
    std::vector<detail::SubsystemStopTarget>& stop_targets,
    detail::CompiledMarkerAction& out_action, std::string_view context,
    std::string* error) {
  out_action = {};
  if (marker.action.empty()) {
    return true;
  }
  const std::string marker_ctx = std::string{context} + ": path '" +
                                 std::string{path_name} + "' event marker '" +
                                 marker.name + "'";
  if (frc::trajectory::IsValidRoutineIdentifier(marker.action)) {
    const auto id = assets.actions->Find(marker.action);
    if (!id.has_value()) {
      SetError(error, marker_ctx + " references unknown action '" +
                          marker.action + "'");
      return false;
    }
    out_action.kind = detail::MarkerActionKind::kStartAction;
    out_action.action_id = *id;
    return true;
  }

  const RoutineStepParseResult parsed = ParseRoutineStep(marker.action);
  if (!parsed.ok() || !parsed.step.has_value()) {
    SetError(error, marker_ctx + " has invalid action '" + marker.action +
                        "' (" + parsed.error + ")");
    return false;
  }
  const RoutineStep& sub = *parsed.step;
  switch (sub.kind) {
    case RoutineStepKind::kStart: {
      const auto id = assets.actions->Find(sub.target);
      if (!id.has_value()) {
        SetError(error, marker_ctx + ": unknown action '" + sub.target + "'");
        return false;
      }
      out_action.kind = detail::MarkerActionKind::kStartAction;
      out_action.action_id = *id;
      return true;
    }
    case RoutineStepKind::kDo: {
      const auto id = assets.actions->Find(sub.target);
      if (!id.has_value()) {
        SetError(error, marker_ctx + ": unknown action '" + sub.target + "'");
        return false;
      }
      const double timeout_s = sub.timeout_s.value_or(
          assets.actions->Metadata(*id).default_timeout_s);
      std::int64_t timeout_ns = 0;
      if (!detail::ConvertDurationToNanos(timeout_s, timeout_ns)) {
        SetError(error, marker_ctx + ": invalid timeout for action '" +
                            sub.target + "'");
        return false;
      }
      out_action.kind = detail::MarkerActionKind::kDoAction;
      out_action.action_id = *id;
      out_action.timeout_ns = timeout_ns;
      return true;
    }
    case RoutineStepKind::kStop: {
      ActionId stop_id = kInvalidActionId;
      std::size_t stop_idx = kInvalidAssetIndex;
      if (!ResolveStopTarget(sub, assets, stop_targets, stop_id, stop_idx,
                             marker_ctx, error)) {
        return false;
      }
      if (stop_id != kInvalidActionId) {
        out_action.kind = detail::MarkerActionKind::kStopAction;
        out_action.action_id = stop_id;
      } else {
        out_action.kind = detail::MarkerActionKind::kStopSubsystem;
        out_action.stop_target_index = stop_idx;
      }
      return true;
    }
    default:
      SetError(error, marker_ctx + ": unsupported marker action '" +
                          marker.action + "'");
      return false;
  }
}

struct CompileScratch {
  std::map<std::string, std::size_t, std::less<>> path_indices;
  std::map<std::pair<std::string, std::optional<std::size_t>>, std::size_t>
      traj_indices;
  std::map<std::string, std::size_t, std::less<>> pose_indices;
  std::vector<detail::CompiledSpatialPath> paths;
  std::vector<detail::CompiledTrajectory> trajectories;
  std::vector<detail::CompiledPose> poses;
  std::vector<detail::SubsystemStopTarget> stop_targets;
  bool requires_motion = false;
};

bool CompileLeafStep(const RoutineStep& step, const RoutineAssets& assets,
                     const std::optional<FieldDimensions>& field_dims,
                     CompileScratch& scratch, detail::CompiledLeafStep& out,
                     std::string_view context, std::string* error) {
  out = {};
  out.kind = step.kind;

  switch (step.kind) {
    case RoutineStepKind::kMpcc: {
      scratch.requires_motion = true;
      if (const auto cached = scratch.path_indices.find(step.target);
          cached != scratch.path_indices.end()) {
        out.asset_index = cached->second;
        return true;
      }
      const auto it = assets.paths.find(step.target);
      if (it == assets.paths.end()) {
        SetError(error, std::string{context} + ": unknown spatial path '" +
                            step.target + "'");
        return false;
      }
      const SpatialPath& path = it->second;
      if (path.empty()) {
        SetError(error, std::string{context} + ": spatial path '" +
                            step.target + "' is empty");
        return false;
      }
      detail::CompiledSpatialPath compiled_path;
      compiled_path.blue = path;
      compiled_path.marker_actions.reserve(path.events().size());
      for (const SpatialEventMarker& marker : path.events()) {
        detail::CompiledMarkerAction resolved;
        if (!ResolveSpatialMarkerAction(marker, step.target, assets,
                                        scratch.stop_targets, resolved, context,
                                        error)) {
          return false;
        }
        compiled_path.marker_actions.push_back(resolved);
      }
      if (field_dims.has_value()) {
        try {
          compiled_path.red = path.flipped(assets.alliance_flip, *field_dims);
        } catch (const std::exception& ex) {
          SetError(error, std::string{context} + ": failed to flip path '" +
                              step.target + "': " + ex.what());
          return false;
        }
      }
      const std::size_t idx = scratch.paths.size();
      scratch.paths.push_back(std::move(compiled_path));
      scratch.path_indices.emplace(step.target, idx);
      out.asset_index = idx;
      return true;
    }

    case RoutineStepKind::kFollow: {
      scratch.requires_motion = true;
      const auto key = std::make_pair(step.target, step.split_index);
      if (const auto cached = scratch.traj_indices.find(key);
          cached != scratch.traj_indices.end()) {
        out.asset_index = cached->second;
        return true;
      }
      const auto it = assets.trajectories.find(step.target);
      if (it == assets.trajectories.end()) {
        SetError(error, std::string{context} + ": unknown trajectory '" +
                            step.target + "'");
        return false;
      }
      const Trajectory& full_traj = it->second;
      if (full_traj.empty()) {
        SetError(error, std::string{context} + ": trajectory '" + step.target +
                            "' is empty");
        return false;
      }
      Trajectory blue_traj;
      if (step.split_index.has_value()) {
        if (*step.split_index >= full_traj.split_count()) {
          SetError(error, std::string{context} + ": trajectory '" +
                              step.target + "' split index " +
                              std::to_string(*step.split_index) +
                              " out of range (split_count=" +
                              std::to_string(full_traj.split_count()) + ")");
          return false;
        }
        blue_traj = full_traj.split(*step.split_index);
      } else {
        blue_traj = full_traj;
      }
      detail::CompiledTrajectory compiled_traj;
      compiled_traj.event_actions.reserve(blue_traj.events().size());
      for (const EventMarker& marker : blue_traj.events()) {
        const auto id = assets.actions->Find(marker.name);
        compiled_traj.event_actions.push_back(id.value_or(kInvalidActionId));
      }
      if (field_dims.has_value()) {
        try {
          compiled_traj.red =
              blue_traj.flipped(assets.alliance_flip, *field_dims);
        } catch (const std::exception& ex) {
          SetError(error, std::string{context} +
                              ": failed to flip trajectory '" + step.target +
                              "': " + ex.what());
          return false;
        }
      }
      compiled_traj.blue = std::move(blue_traj);
      const std::size_t idx = scratch.trajectories.size();
      scratch.trajectories.push_back(std::move(compiled_traj));
      scratch.traj_indices.emplace(key, idx);
      out.asset_index = idx;
      return true;
    }

    case RoutineStepKind::kDriveTo: {
      scratch.requires_motion = true;
      if (const auto cached = scratch.pose_indices.find(step.target);
          cached != scratch.pose_indices.end()) {
        out.asset_index = cached->second;
        return true;
      }
      const auto it = assets.poses.find(step.target);
      if (it == assets.poses.end()) {
        SetError(error,
                 std::string{context} + ": unknown pose '" + step.target + "'");
        return false;
      }
      const talos::geometry::SE2<double>& blue_pose = it->second;
      if (!detail::IsFinitePose(blue_pose)) {
        SetError(error, std::string{context} + ": pose '" + step.target +
                            "' contains non-finite values");
        return false;
      }
      detail::CompiledPose compiled_pose;
      compiled_pose.blue = blue_pose;
      if (const auto cap = assets.pose_max_linear_mps.find(step.target);
          cap != assets.pose_max_linear_mps.end()) {
        if (!std::isfinite(cap->second) || cap->second <= 0.0) {
          SetError(error, std::string{context} + ": pose '" + step.target +
                              "' max_linear_mps must be finite and > 0");
          return false;
        }
        compiled_pose.max_linear_mps = cap->second;
      }
      if (const auto tolerance =
              assets.pose_position_tolerance_m.find(step.target);
          tolerance != assets.pose_position_tolerance_m.end()) {
        if (!std::isfinite(tolerance->second) || tolerance->second <= 0.0) {
          SetError(error, std::string{context} + ": pose '" + step.target +
                              "' position_tolerance_m must be finite and > 0");
          return false;
        }
        compiled_pose.position_tolerance_m = tolerance->second;
      }
      if (field_dims.has_value()) {
        const std::optional<talos::geometry::SE2<double>> red_pose =
            TryFlipPose(blue_pose, assets.alliance_flip, *field_dims);
        if (!red_pose.has_value() || !detail::IsFinitePose(*red_pose)) {
          SetError(error, std::string{context} + ": failed to flip pose '" +
                              step.target + "'");
          return false;
        }
        compiled_pose.red = *red_pose;
      }
      const std::size_t idx = scratch.poses.size();
      scratch.poses.push_back(compiled_pose);
      scratch.pose_indices.emplace(step.target, idx);
      out.asset_index = idx;
      return true;
    }

    case RoutineStepKind::kWait: {
      if (!detail::ConvertDurationToNanos(step.wait_s, out.duration_ns) ||
          out.duration_ns <= 0) {
        SetError(error, std::string{context} + ": invalid wait duration");
        return false;
      }
      return true;
    }

    case RoutineStepKind::kDo: {
      const auto id = assets.actions->Find(step.target);
      if (!id.has_value()) {
        SetError(error, std::string{context} + ": unknown action '" +
                            step.target + "'");
        return false;
      }
      const double timeout_s = step.timeout_s.value_or(
          assets.actions->Metadata(*id).default_timeout_s);
      if (!detail::ConvertDurationToNanos(timeout_s, out.duration_ns)) {
        SetError(error, std::string{context} +
                            ": invalid timeout for action '" + step.target +
                            "'");
        return false;
      }
      out.action_id = *id;
      return true;
    }

    case RoutineStepKind::kStart: {
      const auto id = assets.actions->Find(step.target);
      if (!id.has_value()) {
        SetError(error, std::string{context} + ": unknown action '" +
                            step.target + "'");
        return false;
      }
      out.action_id = *id;
      return true;
    }

    case RoutineStepKind::kStop:
      return ResolveStopTarget(step, assets, scratch.stop_targets,
                               out.action_id, out.stop_target_index, context,
                               error);

    case RoutineStepKind::kParallel:
    case RoutineStepKind::kDeadline:
    case RoutineStepKind::kRace:
      SetError(error,
               std::string{context} + ": nested compound step is not allowed");
      return false;
  }
  SetError(error, std::string{context} + ": unknown routine step kind");
  return false;
}

void ValidateActionIdInBounds(ActionId id, std::size_t registry_size,
                              std::string_view context) {
  if (id >= registry_size) {
    throw std::invalid_argument("RoutineRunner: ActionId " +
                                std::to_string(id) + " out of range in " +
                                std::string{context});
  }
}

bool CheckCompoundActionConflicts(const detail::CompiledStep& step,
                                  const CompileScratch& scratch,
                                  const ActionRegistry& actions,
                                  std::string_view step_ctx,
                                  std::string* error) {
  bool has_motion = false;
  for (std::size_t i = 0; i < step.branch_count; ++i) {
    if (detail::IsMotionKind(step.branches[i].kind)) {
      has_motion = true;
      break;
    }
  }

  for (std::size_t i = 0; i < step.branch_count; ++i) {
    const detail::CompiledLeafStep& a = step.branches[i];
    if (a.kind != RoutineStepKind::kDo && a.kind != RoutineStepKind::kStart) {
      continue;
    }
    const ActionMetadata& meta_a = actions.Metadata(a.action_id);
    if (has_motion && RequiresSubsystem(meta_a, kDrivetrainSubsystem)) {
      SetError(error, std::string{step_ctx} + ": motion branch and action '" +
                          meta_a.name +
                          "' conflict on required subsystem 'drivetrain'");
      return false;
    }
    for (std::size_t j = i + 1; j < step.branch_count; ++j) {
      const detail::CompiledLeafStep& b = step.branches[j];
      if (b.kind != RoutineStepKind::kDo && b.kind != RoutineStepKind::kStart) {
        continue;
      }
      if (a.action_id == b.action_id) {
        SetError(error, std::string{step_ctx} + ": duplicate action '" +
                            meta_a.name + "' in compound step");
        return false;
      }
      const ActionMetadata& meta_b = actions.Metadata(b.action_id);
      if (const auto shared = FindSharedRequirement(meta_a, meta_b);
          shared.has_value()) {
        SetError(error, std::string{step_ctx} + ": actions '" + meta_a.name +
                            "' and '" + meta_b.name +
                            "' conflict on required subsystem '" +
                            std::string{*shared} + "'");
        return false;
      }
    }
    // Reject a motion branch whose event markers launch the same AutoAction
    // or require a subsystem already owned by a sibling do/start branch.
    for (std::size_t j = 0; j < step.branch_count; ++j) {
      if (j == i) {
        continue;
      }
      const detail::CompiledLeafStep& b = step.branches[j];
      if (b.kind == RoutineStepKind::kMpcc) {
        for (const detail::CompiledMarkerAction& mk :
             scratch.paths[b.asset_index].marker_actions) {
          if (mk.kind != detail::MarkerActionKind::kStartAction &&
              mk.kind != detail::MarkerActionKind::kDoAction) {
            continue;
          }
          if (mk.action_id == a.action_id) {
            SetError(error, std::string{step_ctx} + ": path marker action '" +
                                meta_a.name + "' collides with sibling branch");
            return false;
          }
          const ActionMetadata& meta_mk = actions.Metadata(mk.action_id);
          if (const auto shared = FindSharedRequirement(meta_a, meta_mk);
              shared.has_value()) {
            SetError(error, std::string{step_ctx} + ": path marker action '" +
                                meta_mk.name + "' and sibling action '" +
                                meta_a.name +
                                "' conflict on required subsystem '" +
                                std::string{*shared} + "'");
            return false;
          }
        }
      } else if (b.kind == RoutineStepKind::kFollow) {
        for (const ActionId mk_id :
             scratch.trajectories[b.asset_index].event_actions) {
          if (mk_id == kInvalidActionId) {
            continue;
          }
          if (mk_id == a.action_id) {
            SetError(error, std::string{step_ctx} +
                                ": trajectory marker action '" + meta_a.name +
                                "' collides with sibling branch");
            return false;
          }
          const ActionMetadata& meta_mk = actions.Metadata(mk_id);
          if (const auto shared = FindSharedRequirement(meta_a, meta_mk);
              shared.has_value()) {
            SetError(error, std::string{step_ctx} +
                                ": trajectory marker action '" + meta_mk.name +
                                "' and sibling action '" + meta_a.name +
                                "' conflict on required subsystem '" +
                                std::string{*shared} + "'");
            return false;
          }
        }
      }
    }
  }
  return true;
}

}  // namespace

namespace detail {

bool IsMotionKind(RoutineStepKind kind) noexcept {
  return kind == RoutineStepKind::kMpcc || kind == RoutineStepKind::kFollow ||
         kind == RoutineStepKind::kDriveTo;
}

bool IsCompoundKind(RoutineStepKind kind) noexcept {
  return kind == RoutineStepKind::kParallel ||
         kind == RoutineStepKind::kDeadline || kind == RoutineStepKind::kRace;
}

bool IsFinitePose(const talos::geometry::SE2<double>& pose) noexcept {
  return std::isfinite(pose.translation().x()) &&
         std::isfinite(pose.translation().y()) && std::isfinite(pose.angle());
}

bool ConvertDurationToNanos(double seconds_s, std::int64_t& out_ns) noexcept {
  if (!std::isfinite(seconds_s) || seconds_s < 0.0 ||
      seconds_s > kMaxDurationS) {
    return false;
  }
  if (seconds_s == 0.0) {
    out_ns = 0;
    return true;
  }
  const double scaled = std::round(seconds_s * kNanosPerSecond);
  if (!std::isfinite(scaled)) {
    return false;
  }
  out_ns = std::max<std::int64_t>(1, static_cast<std::int64_t>(scaled));
  return true;
}

void ValidateCompiledRoutine(const std::vector<CompiledStep>& steps,
                             const std::vector<CompiledSpatialPath>& paths,
                             const std::vector<CompiledTrajectory>& trajs,
                             const std::vector<CompiledPose>& poses,
                             const std::vector<SubsystemStopTarget>& stops,
                             std::size_t action_count) {
  for (std::size_t si = 0; si < steps.size(); ++si) {
    const CompiledStep& step = steps[si];
    if (step.branch_count == 0 || step.branch_count > kMaxCompoundBranches) {
      throw std::invalid_argument("RoutineRunner: step " + std::to_string(si) +
                                  " has invalid branch_count");
    }
    std::size_t motion_branches = 0;
    for (std::size_t bi = 0; bi < step.branch_count; ++bi) {
      const CompiledLeafStep& leaf = step.branches[bi];
      if (IsMotionKind(leaf.kind)) {
        ++motion_branches;
      }
      switch (leaf.kind) {
        case RoutineStepKind::kMpcc:
          if (leaf.asset_index >= paths.size()) {
            throw std::invalid_argument(
                "RoutineRunner: path index out of range");
          }
          break;
        case RoutineStepKind::kFollow:
          if (leaf.asset_index >= trajs.size()) {
            throw std::invalid_argument(
                "RoutineRunner: trajectory index out of range");
          }
          break;
        case RoutineStepKind::kDriveTo:
          if (leaf.asset_index >= poses.size()) {
            throw std::invalid_argument(
                "RoutineRunner: pose index out of range");
          }
          break;
        case RoutineStepKind::kDo:
        case RoutineStepKind::kStart:
          ValidateActionIdInBounds(leaf.action_id, action_count, "step");
          break;
        case RoutineStepKind::kStop:
          if (leaf.action_id != kInvalidActionId) {
            ValidateActionIdInBounds(leaf.action_id, action_count, "stop");
          } else if (leaf.stop_target_index >= stops.size()) {
            throw std::invalid_argument(
                "RoutineRunner: stop target index out of range");
          }
          break;
        case RoutineStepKind::kWait:
          if (leaf.duration_ns <= 0) {
            throw std::invalid_argument(
                "RoutineRunner: wait duration must be positive");
          }
          break;
        default:
          throw std::invalid_argument("RoutineRunner: invalid leaf step kind");
      }
    }
    if (motion_branches > 1) {
      throw std::invalid_argument(
          "RoutineRunner: step has multiple simultaneous motion branches");
    }
  }

  for (const CompiledSpatialPath& path : paths) {
    if (path.marker_actions.size() != path.blue.events().size()) {
      throw std::invalid_argument(
          "RoutineRunner: spatial marker table size mismatch");
    }
    for (const CompiledMarkerAction& mk : path.marker_actions) {
      switch (mk.kind) {
        case MarkerActionKind::kNone:
          break;
        case MarkerActionKind::kStartAction:
        case MarkerActionKind::kDoAction:
        case MarkerActionKind::kStopAction:
          ValidateActionIdInBounds(mk.action_id, action_count,
                                   "spatial marker");
          break;
        case MarkerActionKind::kStopSubsystem:
          if (mk.stop_target_index >= stops.size()) {
            throw std::invalid_argument(
                "RoutineRunner: marker stop target index out of range");
          }
          break;
      }
    }
  }

  for (const CompiledTrajectory& traj : trajs) {
    if (traj.event_actions.size() != traj.blue.events().size()) {
      throw std::invalid_argument(
          "RoutineRunner: trajectory marker table size mismatch");
    }
    for (const ActionId id : traj.event_actions) {
      if (id != kInvalidActionId) {
        ValidateActionIdInBounds(id, action_count, "trajectory marker");
      }
    }
  }
}

}  // namespace detail

std::optional<CompiledRoutine> RoutineRunner::Compile(
    const RoutineSpec& spec, const RoutineAssets& assets, std::string* error) {
  if (error != nullptr) {
    error->clear();
  }
  if (assets.actions == nullptr) {
    SetError(error, "RoutineRunner::Compile: assets.actions must not be null");
    return std::nullopt;
  }
  if (!IsValidAllianceFlip(assets.alliance_flip)) {
    SetError(error, "RoutineRunner::Compile: invalid alliance_flip");
    return std::nullopt;
  }

  std::optional<FieldDimensions> field_dims;
  if (assets.field_mirror.has_value()) {
    if (!assets.field_mirror->valid()) {
      SetError(error, "RoutineRunner::Compile: invalid FieldMirror dimensions");
      return std::nullopt;
    }
    field_dims = assets.field_mirror->dimensions();
  }

  CompileScratch scratch;
  std::vector<detail::CompiledStep> compiled_steps;
  compiled_steps.reserve(spec.steps.size());

  for (std::size_t step_idx = 0; step_idx < spec.steps.size(); ++step_idx) {
    const std::string step_ctx = "step " + std::to_string(step_idx);
    const RoutineStepParseResult parsed =
        ParseRoutineStep(spec.steps[step_idx]);
    if (!parsed.ok() || !parsed.step.has_value()) {
      SetError(error, step_ctx + ": " + parsed.error);
      return std::nullopt;
    }
    const RoutineStep& step = *parsed.step;
    detail::CompiledStep compiled_step;
    compiled_step.kind = step.kind;

    if (detail::IsCompoundKind(step.kind)) {
      if (step.branches.size() < kMinCompoundBranches ||
          step.branches.size() > kMaxCompoundBranches) {
        SetError(error, step_ctx + ": compound step requires 2.." +
                            std::to_string(kMaxCompoundBranches) + " branches");
        return std::nullopt;
      }
      std::size_t motion_count = 0;
      compiled_step.branch_count = step.branches.size();
      for (std::size_t bi = 0; bi < step.branches.size(); ++bi) {
        const RoutineStep& branch = step.branches[bi];
        if (detail::IsMotionKind(branch.kind)) {
          ++motion_count;
        }
        const std::string branch_ctx =
            step_ctx + " branch " + std::to_string(bi);
        if (!CompileLeafStep(branch, assets, field_dims, scratch,
                             compiled_step.branches[bi], branch_ctx, error)) {
          return std::nullopt;
        }
      }
      if (motion_count > 1) {
        SetError(error,
                 step_ctx +
                     ": compound step cannot combine multiple motion branches");
        return std::nullopt;
      }
      if (!CheckCompoundActionConflicts(compiled_step, scratch, *assets.actions,
                                        step_ctx, error)) {
        return std::nullopt;
      }
    } else {
      compiled_step.branch_count = 1;
      if (!CompileLeafStep(step, assets, field_dims, scratch,
                           compiled_step.branches[0], step_ctx, error)) {
        return std::nullopt;
      }
    }
    compiled_steps.push_back(compiled_step);
  }

  CompiledRoutine out;
  out.name_ = spec.name;
  out.steps_ = std::move(compiled_steps);
  out.paths_ = std::move(scratch.paths);
  out.trajectories_ = std::move(scratch.trajectories);
  out.poses_ = std::move(scratch.poses);
  out.stop_targets_ = std::move(scratch.stop_targets);
  out.has_red_assets_ = field_dims.has_value();
  out.requires_motion_ = scratch.requires_motion;
  return out;
}

std::optional<RoutineRunner> RoutineRunner::Create(
    std::span<const RoutineSpec> specs, const RoutineAssets& assets,
    RoutineMotionConfig config, std::string* error) {
  if (error != nullptr) {
    error->clear();
  }
  std::vector<CompiledRoutine> compiled;
  compiled.reserve(specs.size());
  for (std::size_t i = 0; i < specs.size(); ++i) {
    std::string local_err;
    auto routine = Compile(specs[i], assets, &local_err);
    if (!routine.has_value()) {
      const std::string label = specs[i].name.empty()
                                    ? ("routine[" + std::to_string(i) + "]")
                                    : ("routine '" + specs[i].name + "'");
      SetError(error, label + ": " + local_err);
      return std::nullopt;
    }
    compiled.push_back(std::move(*routine));
  }
  try {
    return RoutineRunner(std::move(compiled), assets.actions,
                         std::move(config));
  } catch (const std::exception& ex) {
    SetError(error, ex.what());
    return std::nullopt;
  }
}

}  // namespace frc::autonomous
