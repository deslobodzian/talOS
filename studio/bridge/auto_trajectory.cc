#include "studio/bridge/auto_trajectory.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/trajectory/choreo.h"
#include "frc/trajectory/routine_grammar.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/straight_line.h"
#include "frc/trajectory/trajectory.h"
#include "studio/bridge/disabled_writes_internal.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/geometry/se2.h"

namespace studio {
namespace {

using frc::trajectory::CapSpatialPathSpec;
using frc::trajectory::EventMarker;
using frc::trajectory::kDefaultAutoDriveLimits;
using frc::trajectory::kStraightLineSamples;
using frc::trajectory::LoadChoreoFile;
using frc::trajectory::MakeStraightLine;
using frc::trajectory::ParseRoutineStep;
using frc::trajectory::ParseSpatialPathSpec;
using frc::trajectory::RoutineStep;
using frc::trajectory::RoutineStepKind;
using frc::trajectory::SpatialEventMarker;
using frc::trajectory::SpatialPath;
using frc::trajectory::SpatialSample;
using frc::trajectory::SpatialStop;
using frc::trajectory::StraightLineLimits;
using frc::trajectory::Trajectory;
using frc::trajectory::TrajectorySample;
using talos::geometry::SE2;

// Match frc::trajectory::detail::kDurationMinSpeed_mps so spatial path sample
// timestamps agree with SpatialPath::estimated_duration_s().
constexpr double kSpatialDurationMinSpeedMps = 0.25;
constexpr double kTrajectorySampleDtS = 0.05;
constexpr std::size_t kMaxSamplesPerSegment = 200;
constexpr double kPointDedupeEps = 1e-9;
// Bumper margin added outside outer swerve module centers when
// [simulation.chassis] omits length_m or width_m (matches
// studio/auto/auto_discovery_model.cc).
constexpr double kDefaultBumperMarginM = 0.14;

struct DenseTrajectoryPoint {
  AutoTrajectoryPoint point;
  bool anchor{false};
};

struct AutonomousAssets {
  std::map<std::string, AutoStartPose, std::less<>> poses;
  std::map<std::string, double, std::less<>> action_timeouts_s;
  std::map<std::string, SpatialPath, std::less<>> spatial_paths;
  std::map<std::string, Trajectory, std::less<>> choreo_trajs;
  StraightLineLimits straight_limits;
};

struct LeafEvaluation {
  std::string kind{"other"};
  std::string label;
  std::optional<std::string> target_name;
  std::optional<AutoStartPose> target_pose;
  std::optional<double> duration_s;
  std::optional<AutoStartPose> end_pose;
  bool is_motion{false};
};

bool IsFinitePose(const AutoStartPose& p) noexcept {
  return std::isfinite(p.x_m) && std::isfinite(p.y_m) &&
         std::isfinite(p.yaw_rad);
}

bool IsFinitePoint(const AutoTrajectoryPoint& p) noexcept {
  return std::isfinite(p.x_m) && std::isfinite(p.y_m) &&
         std::isfinite(p.yaw_rad) && std::isfinite(p.t_s);
}

AutoStartPose ToAutoPose(const SE2<double>& se2) noexcept {
  return AutoStartPose{
      .x_m = se2.translation().x(),
      .y_m = se2.translation().y(),
      .yaw_rad = se2.angle(),
  };
}

SE2<double> ToSe2(const AutoStartPose& p) noexcept {
  return SE2<double>{p.yaw_rad, SE2<double>::Vector2{p.x_m, p.y_m}};
}

double ReadPositiveFiniteDouble(const toml::table& tbl, std::string_view key,
                                double fallback) {
  const auto val = tbl[key].value<double>();
  if (val && std::isfinite(*val) && *val > 0.0) {
    return *val;
  }
  return fallback;
}

std::optional<AutoStartPose> ReadPoseFields(const toml::table& tbl,
                                            std::string_view x_key,
                                            std::string_view y_key,
                                            std::string_view yaw_key) {
  const auto x = tbl[x_key].value<double>();
  const auto y = tbl[y_key].value<double>();
  const auto yaw = tbl[yaw_key].value<double>();
  if (!x || !y || !yaw) return std::nullopt;
  const AutoStartPose pose{*x, *y, *yaw};
  if (!IsFinitePose(pose)) return std::nullopt;
  return pose;
}

std::optional<std::string> ReadValidAllianceFlip(const toml::table* tbl) {
  if (tbl == nullptr) return std::nullopt;
  const auto flip = (*tbl)["alliance_flip"].value<std::string>();
  if (!flip) return std::nullopt;
  if (*flip == "rotate" || *flip == "mirror") return *flip;
  return std::nullopt;
}

std::optional<RobotFootprint> DiscoverRobotFootprint(
    const talos::config::RobotConfig& robot) {
  std::optional<double> length_m;
  std::optional<double> width_m;
  const auto take_pos = [](const std::optional<double>& v,
                           std::optional<double>& dst) {
    if (!dst && v && std::isfinite(*v) && *v > 0.0) dst = *v;
  };

  // Prefer explicit bumper-inclusive [simulation.chassis] length_m (+X) and
  // width_m (+Y).
  if (const auto& ch = robot.simulation.chassis) {
    take_pos(ch->length_m, length_m);
    take_pos(ch->width_m, width_m);
  }
  if (!length_m || !width_m) {
    if (const auto* sim = TomlData(robot)["simulation"].as_table()) {
      if (const auto* ch = (*sim)["chassis"].as_table()) {
        take_pos((*ch)["length_m"].value<double>(), length_m);
        take_pos((*ch)["width_m"].value<double>(), width_m);
      }
    }
  }

  // Fallback: derive from [subsystems.drivetrain.geometry].modules (or
  // [simulation].swerve_modules) as 2*(max|x|+margin) x 2*(max|y|+margin).
  if (!length_m || !width_m) {
    double max_abs_x = 0.0;
    double max_abs_y = 0.0;
    bool has_modules = false;
    const auto accum = [&](double mx, double my) {
      if (!std::isfinite(mx) || !std::isfinite(my)) return;
      if (mx == 0.0 && my == 0.0) return;
      max_abs_x = std::max(max_abs_x, std::abs(mx));
      max_abs_y = std::max(max_abs_y, std::abs(my));
      has_modules = true;
    };
    if (const auto* dt_geom =
            GetSubsystemTable(robot, "drivetrain", "geometry")) {
      if (const auto* mods = (*dt_geom)["modules"].as_array()) {
        for (const auto& elem : *mods) {
          const auto* m = elem.as_table();
          if (m == nullptr) continue;
          const auto mx = (*m)["x_m"].value<double>();
          const auto my = (*m)["y_m"].value<double>();
          if (mx && my) accum(*mx, *my);
        }
      }
    }
    if (!has_modules) {
      for (const auto& m : robot.simulation.swerve_modules) {
        accum(m.x_m, m.y_m);
      }
    }
    if (has_modules) {
      if (!length_m) length_m = 2.0 * (max_abs_x + kDefaultBumperMarginM);
      if (!width_m) width_m = 2.0 * (max_abs_y + kDefaultBumperMarginM);
    }
  }

  if (length_m && width_m && std::isfinite(*length_m) &&
      std::isfinite(*width_m) && *length_m > 0.0 && *width_m > 0.0) {
    return RobotFootprint{.length_m = *length_m, .width_m = *width_m};
  }
  return std::nullopt;
}

std::string TrimAscii(std::string_view text) {
  std::size_t start = 0;
  while (start < text.size() && (text[start] == ' ' || text[start] == '\t' ||
                                 text[start] == '\r' || text[start] == '\n')) {
    ++start;
  }
  std::size_t end = text.size();
  while (end > start && (text[end - 1] == ' ' || text[end - 1] == '\t' ||
                         text[end - 1] == '\r' || text[end - 1] == '\n')) {
    --end;
  }
  return std::string{text.substr(start, end - start)};
}

std::string FormatLeafLabel(const RoutineStep& step) {
  switch (step.kind) {
    case RoutineStepKind::kDriveTo:
      return "Drive to " + step.target;
    case RoutineStepKind::kMpcc:
      return "Path " + step.target;
    case RoutineStepKind::kFollow:
      if (step.split_index) {
        return "Follow " + step.target + " (split " +
               std::to_string(*step.split_index) + ")";
      }
      return "Follow " + step.target;
    case RoutineStepKind::kWait:
      return std::format("Wait {:.2f} s", step.wait_s);
    case RoutineStepKind::kDo:
      return "Do " + step.target;
    case RoutineStepKind::kStart:
      return "Start " + step.target;
    case RoutineStepKind::kStop:
      if (step.source && !step.source->empty()) {
        return "Stop " + step.target + ":" + *step.source;
      }
      return "Stop " + step.target;
    case RoutineStepKind::kParallel:
    case RoutineStepKind::kDeadline:
    case RoutineStepKind::kRace:
      break;
  }
  return step.target;
}

std::string_view LeafKindString(RoutineStepKind kind) noexcept {
  switch (kind) {
    case RoutineStepKind::kDriveTo:
      return "drive";
    case RoutineStepKind::kMpcc:
    case RoutineStepKind::kFollow:
      return "path";
    case RoutineStepKind::kWait:
      return "wait";
    case RoutineStepKind::kDo:
    case RoutineStepKind::kStart:
    case RoutineStepKind::kStop:
      return "action";
    case RoutineStepKind::kParallel:
    case RoutineStepKind::kDeadline:
    case RoutineStepKind::kRace:
      return "other";
  }
  return "other";
}

bool SameTrajectoryPoint(const AutoTrajectoryPoint& a,
                         const AutoTrajectoryPoint& b) noexcept {
  return std::abs(a.x_m - b.x_m) <= kPointDedupeEps &&
         std::abs(a.y_m - b.y_m) <= kPointDedupeEps &&
         std::abs(a.yaw_rad - b.yaw_rad) <= kPointDedupeEps &&
         std::abs(a.t_s - b.t_s) <= kPointDedupeEps;
}

void AppendDensePoint(std::vector<DenseTrajectoryPoint>& out,
                      const AutoTrajectoryPoint& pt, bool anchor) {
  if (!IsFinitePoint(pt)) return;
  if (!out.empty() && SameTrajectoryPoint(out.back().point, pt)) {
    out.back().anchor = out.back().anchor || anchor;
    return;
  }
  out.push_back(DenseTrajectoryPoint{.point = pt, .anchor = anchor});
}

void AppendWaypointIfFinite(std::vector<AutoWaypointEntry>& out, double x_m,
                            double y_m, double yaw_rad, std::string label,
                            std::string kind, int step_index) {
  if (!std::isfinite(x_m) || !std::isfinite(y_m) || !std::isfinite(yaw_rad)) {
    return;
  }
  out.push_back(AutoWaypointEntry{
      .x_m = x_m,
      .y_m = y_m,
      .yaw_rad = yaw_rad,
      .label = std::move(label),
      .kind = std::move(kind),
      .step_index = step_index,
  });
}

void SampleTrajectoryInto(const Trajectory& traj, double t_start_s,
                          std::vector<DenseTrajectoryPoint>& dense) {
  if (traj.empty()) return;
  const double dur_s = traj.total_time_s();
  if (!std::isfinite(dur_s) || dur_s < 0.0) return;

  const std::size_t steps =
      dur_s > 0.0 ? std::clamp<std::size_t>(static_cast<std::size_t>(std::ceil(
                                                dur_s / kTrajectorySampleDtS)),
                                            1, kMaxSamplesPerSegment)
                  : 0;
  for (std::size_t i = 0; i <= steps; ++i) {
    const double local_t =
        (steps == 0)
            ? 0.0
            : (dur_s * static_cast<double>(i) / static_cast<double>(steps));
    const TrajectorySample s = traj.sample(local_t);
    AppendDensePoint(dense,
                     AutoTrajectoryPoint{
                         .x_m = s.x_m,
                         .y_m = s.y_m,
                         .yaw_rad = s.heading_rad,
                         .t_s = t_start_s + local_t,
                     },
                     /*anchor=*/(i == 0 || i == steps));
  }
}

double SampleSpatialPathInto(const SpatialPath& path, double t_start_s,
                             std::vector<DenseTrajectoryPoint>& dense) {
  const std::span<const SpatialSample> raw = path.samples();
  const std::size_t n = raw.size();
  if (n == 0) return 0.0;

  const double total_len_m = path.total_length_m();
  const double step_m =
      (n > 1 && std::isfinite(total_len_m) && total_len_m > 0.0)
          ? (total_len_m / static_cast<double>(n - 1))
          : 0.0;

  std::vector<double> dwell_s(n, 0.0);
  std::vector<bool> stop_anchor(n, false);
  for (const SpatialStop& stop : path.stops()) {
    std::size_t idx = 0;
    if (step_m > 0.0 && std::isfinite(stop.s_m) && stop.s_m >= 0.0) {
      idx = std::min<std::size_t>(
          static_cast<std::size_t>(std::llround(stop.s_m / step_m)), n - 1);
    }
    stop_anchor[idx] = true;
    if (std::isfinite(stop.dwell_s) && stop.dwell_s > 0.0) {
      dwell_s[idx] += stop.dwell_s;
    }
  }

  double local_t = 0.0;
  for (std::size_t k = 0; k < n; ++k) {
    if (k > 0) {
      const double ds = std::max(0.0, raw[k].s_m - raw[k - 1].s_m);
      const double v_mid =
          0.5 * (raw[k - 1].speed_hint_mps + raw[k].speed_hint_mps);
      local_t += ds / std::max(v_mid, kSpatialDurationMinSpeedMps);
      local_t += dwell_s[k];
    } else if (n == 1) {
      local_t += dwell_s[0];
    }

    AppendDensePoint(dense,
                     AutoTrajectoryPoint{
                         .x_m = raw[k].x_m,
                         .y_m = raw[k].y_m,
                         .yaw_rad = raw[k].heading_rad,
                         .t_s = t_start_s + local_t,
                     },
                     /*anchor=*/(k == 0 || k + 1 == n || stop_anchor[k]));

    if (k == 0 && n > 1 && dwell_s[0] > 0.0) {
      local_t += dwell_s[0];
    }
  }
  return std::isfinite(local_t) && local_t >= 0.0 ? local_t : 0.0;
}

std::vector<AutoTrajectoryPoint> BoundTrajectoryPoints(
    const std::vector<DenseTrajectoryPoint>& dense, std::size_t max_points) {
  std::vector<AutoTrajectoryPoint> out;
  if (dense.empty() || max_points == 0) return out;
  if (dense.size() <= max_points) {
    out.reserve(dense.size());
    for (const DenseTrajectoryPoint& d : dense) out.push_back(d.point);
    return out;
  }

  std::vector<std::size_t> anchors;
  anchors.reserve(dense.size());
  for (std::size_t i = 0; i < dense.size(); ++i) {
    if (i == 0 || i + 1 == dense.size() || dense[i].anchor) {
      anchors.push_back(i);
    }
  }

  if (anchors.size() >= max_points) {
    out.reserve(max_points);
    if (max_points == 1) {
      out.push_back(dense.front().point);
      return out;
    }
    const std::size_t last_slot = max_points - 1;
    std::size_t prev_idx = dense.size();
    for (std::size_t k = 0; k < max_points; ++k) {
      const std::size_t a_pos =
          (k * (anchors.size() - 1) + last_slot / 2) / last_slot;
      const std::size_t idx = anchors[std::min(a_pos, anchors.size() - 1)];
      if (idx != prev_idx) {
        out.push_back(dense[idx].point);
        prev_idx = idx;
      }
    }
    return out;
  }

  const std::size_t span_count = anchors.size() - 1;
  std::vector<std::size_t> span_interior(span_count, 0);
  std::size_t total_interior = 0;
  for (std::size_t s = 0; s < span_count; ++s) {
    const std::size_t interior =
        anchors[s + 1] > anchors[s] + 1 ? (anchors[s + 1] - anchors[s] - 1) : 0;
    span_interior[s] = interior;
    total_interior += interior;
  }

  const std::size_t extra_budget = max_points - anchors.size();
  std::vector<std::size_t> span_take(span_count, 0);
  std::size_t allocated = 0;
  if (total_interior > 0 && extra_budget > 0) {
    for (std::size_t s = 0; s < span_count; ++s) {
      const std::size_t share =
          (span_interior[s] * extra_budget) / total_interior;
      span_take[s] = std::min(share, span_interior[s]);
      allocated += span_take[s];
    }
    // Distribute rounding remainder across spans that still have capacity.
    std::size_t remaining =
        extra_budget > allocated ? (extra_budget - allocated) : 0;
    while (remaining > 0) {
      bool progressed = false;
      for (std::size_t s = 0; s < span_count && remaining > 0; ++s) {
        if (span_take[s] < span_interior[s]) {
          ++span_take[s];
          --remaining;
          progressed = true;
        }
      }
      if (!progressed) break;
    }
  }

  out.reserve(max_points);
  for (std::size_t s = 0; s < span_count; ++s) {
    const std::size_t a = anchors[s];
    const std::size_t b = anchors[s + 1];
    out.push_back(dense[a].point);
    const std::size_t take = span_take[s];
    std::size_t last_picked = a;
    for (std::size_t j = 0; j < take; ++j) {
      const double frac =
          static_cast<double>(j + 1) / static_cast<double>(take + 1);
      std::size_t idx =
          a + static_cast<std::size_t>(std::llround(frac * (b - a)));
      idx = std::clamp(idx, last_picked + 1, b - (take - j));
      out.push_back(dense[idx].point);
      last_picked = idx;
    }
  }
  out.push_back(dense[anchors.back()].point);
  return out;
}

LeafEvaluation EvaluateSpatialPathLeaf(
    const SpatialPath& path, const std::string& target_name, int step_index,
    double t_start_s, const std::optional<AutoStartPose>& current_pose,
    std::vector<AutoWaypointEntry>& waypoints,
    std::vector<DenseTrajectoryPoint>& dense,
    int& last_motion_goal_waypoint_idx) {
  LeafEvaluation out;
  out.kind = "path";
  out.target_name = target_name;
  out.is_motion = true;
  if (path.empty()) return out;

  const AutoStartPose init_pose = ToAutoPose(path.initial_pose());
  const AutoStartPose end_pose = ToAutoPose(path.final_pose());
  if (!current_pose.has_value() && waypoints.empty() &&
      IsFinitePose(init_pose)) {
    AppendWaypointIfFinite(waypoints, init_pose.x_m, init_pose.y_m,
                           init_pose.yaw_rad, "Start", "start", step_index);
  }

  const double dur_s = SampleSpatialPathInto(path, t_start_s, dense);
  for (const SpatialEventMarker& ev : path.events()) {
    const SpatialSample sp = path.sample(ev.s_m);
    const std::string ev_label = !ev.name.empty() ? ev.name : ev.action;
    AppendWaypointIfFinite(waypoints, sp.x_m, sp.y_m, sp.heading_rad,
                           ev_label.empty() ? "Event" : ev_label, "event",
                           step_index);
  }
  if (IsFinitePose(end_pose)) {
    last_motion_goal_waypoint_idx = static_cast<int>(waypoints.size());
    AppendWaypointIfFinite(waypoints, end_pose.x_m, end_pose.y_m,
                           end_pose.yaw_rad, target_name, "waypoint",
                           step_index);
    out.target_pose = end_pose;
    out.end_pose = end_pose;
  }
  out.duration_s = dur_s;
  return out;
}

LeafEvaluation EvaluateLeaf(const RoutineStep& step, int step_index,
                            double t_start_s,
                            const std::optional<AutoStartPose>& current_pose,
                            const AutonomousAssets& assets,
                            std::vector<AutoWaypointEntry>& waypoints,
                            std::vector<DenseTrajectoryPoint>& dense,
                            int& last_motion_goal_waypoint_idx) {
  LeafEvaluation out;
  out.kind = std::string{LeafKindString(step.kind)};
  out.label = FormatLeafLabel(step);
  if (!step.target.empty()) {
    out.target_name = step.target;
  }

  switch (step.kind) {
    case RoutineStepKind::kDriveTo: {
      out.is_motion = true;
      const auto it = assets.poses.find(step.target);
      if (it == assets.poses.end()) return out;
      const AutoStartPose& dest = it->second;
      out.target_pose = dest;
      out.end_pose = dest;
      if (current_pose.has_value()) {
        Trajectory line;
        line.reserve(kStraightLineSamples);
        const auto sl_res = MakeStraightLine(ToSe2(*current_pose), ToSe2(dest),
                                             assets.straight_limits, line);
        if (sl_res && !line.empty()) {
          const double dur_s = line.total_time_s();
          SampleTrajectoryInto(line, t_start_s, dense);
          if (std::isfinite(dur_s) && dur_s >= 0.0) {
            out.duration_s = dur_s;
          }
        }
      }
      last_motion_goal_waypoint_idx = static_cast<int>(waypoints.size());
      AppendWaypointIfFinite(waypoints, dest.x_m, dest.y_m, dest.yaw_rad,
                             step.target, "waypoint", step_index);
      return out;
    }

    case RoutineStepKind::kMpcc: {
      out.is_motion = true;
      const auto it = assets.spatial_paths.find(step.target);
      if (it == assets.spatial_paths.end()) return out;
      LeafEvaluation eval = EvaluateSpatialPathLeaf(
          it->second, step.target, step_index, t_start_s, current_pose,
          waypoints, dense, last_motion_goal_waypoint_idx);
      eval.label = out.label;
      return eval;
    }

    case RoutineStepKind::kFollow: {
      out.is_motion = true;
      if (const auto it = assets.choreo_trajs.find(step.target);
          it != assets.choreo_trajs.end()) {
        const Trajectory& full = it->second;
        if (full.empty()) return out;
        Trajectory active;
        if (step.split_index) {
          if (*step.split_index >= full.split_count()) return out;
          active = full.split(*step.split_index);
        } else {
          active = full;
        }
        if (active.empty()) return out;
        const AutoStartPose init_pose = ToAutoPose(active.initial_pose());
        const AutoStartPose end_pose = ToAutoPose(active.final_pose());
        if (!current_pose.has_value() && waypoints.empty() &&
            IsFinitePose(init_pose)) {
          AppendWaypointIfFinite(waypoints, init_pose.x_m, init_pose.y_m,
                                 init_pose.yaw_rad, "Start", "start",
                                 step_index);
        }
        SampleTrajectoryInto(active, t_start_s, dense);
        for (const EventMarker& ev : active.events()) {
          const TrajectorySample s = active.sample(ev.t_s);
          AppendWaypointIfFinite(waypoints, s.x_m, s.y_m, s.heading_rad,
                                 ev.name.empty() ? "Event" : ev.name, "event",
                                 step_index);
        }
        if (IsFinitePose(end_pose)) {
          last_motion_goal_waypoint_idx = static_cast<int>(waypoints.size());
          AppendWaypointIfFinite(waypoints, end_pose.x_m, end_pose.y_m,
                                 end_pose.yaw_rad, step.target, "waypoint",
                                 step_index);
          out.target_pose = end_pose;
          out.end_pose = end_pose;
        }
        const double dur_s = active.total_time_s();
        if (std::isfinite(dur_s) && dur_s >= 0.0) {
          out.duration_s = dur_s;
        }
        return out;
      }
      if (!step.split_index) {
        if (const auto pit = assets.spatial_paths.find(step.target);
            pit != assets.spatial_paths.end()) {
          LeafEvaluation eval = EvaluateSpatialPathLeaf(
              pit->second, step.target, step_index, t_start_s, current_pose,
              waypoints, dense, last_motion_goal_waypoint_idx);
          eval.label = out.label;
          return eval;
        }
      }
      return out;
    }

    case RoutineStepKind::kWait: {
      out.target_name.reset();
      if (std::isfinite(step.wait_s) && step.wait_s >= 0.0) {
        out.duration_s = step.wait_s;
      }
      return out;
    }

    case RoutineStepKind::kDo: {
      if (step.timeout_s && std::isfinite(*step.timeout_s) &&
          *step.timeout_s > 0.0) {
        out.duration_s = *step.timeout_s;
      } else if (const auto it = assets.action_timeouts_s.find(step.target);
                 it != assets.action_timeouts_s.end()) {
        out.duration_s = it->second;
      }
      if (current_pose.has_value()) {
        AppendWaypointIfFinite(waypoints, current_pose->x_m, current_pose->y_m,
                               current_pose->yaw_rad, step.target, "event",
                               step_index);
      }
      return out;
    }

    case RoutineStepKind::kStart: {
      out.duration_s = 0.0;
      if (current_pose.has_value()) {
        AppendWaypointIfFinite(waypoints, current_pose->x_m, current_pose->y_m,
                               current_pose->yaw_rad, step.target, "event",
                               step_index);
      }
      return out;
    }

    case RoutineStepKind::kStop: {
      out.duration_s = 0.0;
      return out;
    }

    case RoutineStepKind::kParallel:
    case RoutineStepKind::kDeadline:
    case RoutineStepKind::kRace:
      break;
  }
  return out;
}

std::optional<SpatialPath> LoadCappedPath(const std::string& file,
                                          const StraightLineLimits& limits) {
  std::ifstream in(file, std::ios::binary);
  if (!in) return std::nullopt;
  const std::string text{std::istreambuf_iterator<char>(in), {}};
  auto parsed = ParseSpatialPathSpec(text, file);
  if (!parsed.ok()) return std::nullopt;
  try {
    return SpatialPath::FromSpec(
        CapSpatialPathSpec(std::move(parsed.spec), limits.max_linear_mps,
                           limits.max_linear_accel_mps2));
  } catch (const std::exception&) {
    return std::nullopt;  // the runtime refuses this path too
  }
}

AutonomousAssets LoadAutonomousAssets(const talos::config::RobotConfig& robot,
                                      const toml::table* auto_tbl) {
  AutonomousAssets assets;
  assets.straight_limits = kDefaultAutoDriveLimits;
  if (auto_tbl != nullptr) {
    const auto read = [auto_tbl](std::string_view key, double& limit) {
      limit = ReadPositiveFiniteDouble(*auto_tbl, key, limit);
    };
    StraightLineLimits& limits = assets.straight_limits;
    read("max_linear_mps", limits.max_linear_mps);
    read("max_linear_accel_mps2", limits.max_linear_accel_mps2);
    read("max_angular_radps", limits.max_angular_radps);
    read("max_angular_accel_radps2", limits.max_angular_accel_radps2);

    if (const auto* pose_tbl = (*auto_tbl)["pose"].as_table()) {
      for (const auto& [pname, entry] : *pose_tbl) {
        const auto* ptbl = entry.as_table();
        if (ptbl == nullptr) continue;
        if (const auto pose = ReadPoseFields(*ptbl, "x_m", "y_m", "yaw_rad")) {
          assets.poses.emplace(std::string{pname.str()}, *pose);
        }
      }
    }
    if (const auto* action_tbl = (*auto_tbl)["action"].as_table()) {
      for (const auto& [aname, entry] : *action_tbl) {
        const auto* atbl = entry.as_table();
        if (atbl == nullptr) continue;
        const auto timeout = (*atbl)["default_timeout_s"].value<double>();
        if (timeout && std::isfinite(*timeout) && *timeout > 0.0) {
          assets.action_timeouts_s.emplace(std::string{aname.str()}, *timeout);
        }
      }
    }
  }

  if (const auto it = robot.trajectories.find("autonomous");
      it != robot.trajectories.end()) {
    for (const auto& [tname, tpath] : it->second) {
      if (std::string_view{tpath}.ends_with(".path.json")) {
        // The follower holds a path to autonomous.toml's limits as well.
        auto path = LoadCappedPath(tpath, assets.straight_limits);
        if (path && !path->empty()) {
          assets.spatial_paths.emplace(tname, *std::move(path));
        }
      } else if (robot.field) {
        auto loaded = LoadChoreoFile(tpath, {.length_m = robot.field->length_m,
                                             .width_m = robot.field->width_m});
        if (loaded.ok() && !loaded.trajectory.empty()) {
          assets.choreo_trajs.emplace(tname, std::move(loaded.trajectory));
        }
      }
    }
  }
  return assets;
}

void PopulateRoutinePlan(const toml::table* rtbl,
                         const AutonomousAssets& assets,
                         AutoRoutineEntry& entry) {
  std::optional<AutoStartPose> current_pose = entry.start_pose;
  std::vector<DenseTrajectoryPoint> dense;
  int last_motion_goal_waypoint_idx = -1;
  double t_cursor_s = 0.0;

  if (entry.start_pose) {
    AppendWaypointIfFinite(entry.waypoints, entry.start_pose->x_m,
                           entry.start_pose->y_m, entry.start_pose->yaw_rad,
                           "Start", "start", /*step_index=*/-1);
  }

  const toml::array* steps_arr =
      rtbl != nullptr ? (*rtbl)["steps"].as_array() : nullptr;
  if (steps_arr == nullptr) {
    return;
  }

  int step_index = 0;
  for (const auto& raw_elem : *steps_arr) {
    const auto raw_str = raw_elem.value<std::string>();
    if (!raw_str) continue;

    AutoStepEntry step_entry;
    step_entry.index = step_index;
    step_entry.raw = *raw_str;

    const auto parsed = ParseRoutineStep(*raw_str);
    if (!parsed.ok() || !parsed.step.has_value()) {
      step_entry.kind = "other";
      step_entry.label = TrimAscii(*raw_str);
      entry.steps.push_back(std::move(step_entry));
      ++step_index;
      continue;
    }

    const RoutineStep& st = *parsed.step;
    if (st.kind == RoutineStepKind::kParallel ||
        st.kind == RoutineStepKind::kDeadline ||
        st.kind == RoutineStepKind::kRace) {
      std::string prefix =
          (st.kind == RoutineStepKind::kParallel)
              ? "Parallel: "
              : (st.kind == RoutineStepKind::kDeadline ? "Deadline: "
                                                       : "Race: ");
      std::string joined_labels;
      std::vector<LeafEvaluation> branch_evals;
      branch_evals.reserve(st.branches.size());
      std::optional<AutoStartPose> next_pose;

      for (std::size_t bi = 0; bi < st.branches.size(); ++bi) {
        LeafEvaluation br_eval = EvaluateLeaf(
            st.branches[bi], step_index, t_cursor_s, current_pose, assets,
            entry.waypoints, dense, last_motion_goal_waypoint_idx);
        if (bi > 0) joined_labels += " & ";
        joined_labels += br_eval.label;
        if (br_eval.end_pose) next_pose = br_eval.end_pose;
        branch_evals.push_back(std::move(br_eval));
      }

      // Classify compound step by its primary motion branch when present,
      // otherwise by its first action or wait branch.
      std::string chosen_kind = "other";
      std::optional<std::string> chosen_target;
      std::optional<AutoStartPose> chosen_pose;
      for (const LeafEvaluation& b : branch_evals) {
        if (b.kind == "path" || b.kind == "drive") {
          chosen_kind = b.kind;
          chosen_target = b.target_name;
          chosen_pose = b.target_pose;
          break;
        }
      }
      if (chosen_kind == "other") {
        for (const LeafEvaluation& b : branch_evals) {
          if (b.kind == "action") {
            chosen_kind = "action";
            chosen_target = b.target_name;
            break;
          }
        }
      }
      if (chosen_kind == "other") {
        for (const LeafEvaluation& b : branch_evals) {
          if (b.kind == "wait") {
            chosen_kind = "wait";
            break;
          }
        }
      }

      std::optional<double> step_dur;
      if (st.kind == RoutineStepKind::kParallel) {
        for (const LeafEvaluation& b : branch_evals) {
          if (b.duration_s) {
            step_dur =
                step_dur ? std::max(*step_dur, *b.duration_s) : *b.duration_s;
          }
        }
      } else if (st.kind == RoutineStepKind::kDeadline) {
        if (!branch_evals.empty()) step_dur = branch_evals.front().duration_s;
      } else {
        for (const LeafEvaluation& b : branch_evals) {
          if (b.duration_s) {
            step_dur =
                step_dur ? std::min(*step_dur, *b.duration_s) : *b.duration_s;
          }
        }
      }

      step_entry.kind = std::move(chosen_kind);
      step_entry.label = prefix + joined_labels;
      step_entry.target_name = std::move(chosen_target);
      step_entry.target_pose = chosen_pose;
      step_entry.estimated_duration_s = step_dur;
      if (step_dur && std::isfinite(*step_dur) && *step_dur > 0.0) {
        t_cursor_s += *step_dur;
      }
      if (next_pose) current_pose = next_pose;
    } else {
      LeafEvaluation eval =
          EvaluateLeaf(st, step_index, t_cursor_s, current_pose, assets,
                       entry.waypoints, dense, last_motion_goal_waypoint_idx);
      step_entry.kind = std::move(eval.kind);
      step_entry.label = std::move(eval.label);
      step_entry.target_name = std::move(eval.target_name);
      step_entry.target_pose = eval.target_pose;
      step_entry.estimated_duration_s = eval.duration_s;
      if (eval.duration_s && std::isfinite(*eval.duration_s) &&
          *eval.duration_s > 0.0) {
        t_cursor_s += *eval.duration_s;
      }
      if (eval.end_pose) current_pose = eval.end_pose;
    }

    entry.steps.push_back(std::move(step_entry));
    ++step_index;
  }

  if (last_motion_goal_waypoint_idx >= 0 &&
      static_cast<std::size_t>(last_motion_goal_waypoint_idx) <
          entry.waypoints.size()) {
    entry.waypoints[static_cast<std::size_t>(last_motion_goal_waypoint_idx)]
        .kind = "goal";
  }

  entry.estimated_duration_s =
      (std::isfinite(t_cursor_s) && t_cursor_s >= 0.0) ? t_cursor_s : 0.0;
  entry.trajectory = BoundTrajectoryPoints(dense, kMaxAutoTrajectoryPoints);
}

}  // namespace

AutoDiscoveryMetadata DiscoverAutoMetadata(
    const talos::config::RobotConfig& robot) {
  AutoDiscoveryMetadata out;
  const toml::table* auto_tbl = GetSubsystemTable(robot, "autonomous");

  // Field dimensions: [subsystems.autonomous] field_* overrides [field] in
  // robot.toml, falling back to DriveController year-agnostic defaults.
  double field_length_m = kDefaultAutoFieldLengthM;
  double field_width_m = kDefaultAutoFieldWidthM;
  if (robot.field) {
    if (std::isfinite(robot.field->length_m) && robot.field->length_m > 0.0) {
      field_length_m = robot.field->length_m;
    }
    if (std::isfinite(robot.field->width_m) && robot.field->width_m > 0.0) {
      field_width_m = robot.field->width_m;
    }
  }
  if (auto_tbl != nullptr) {
    field_length_m =
        ReadPositiveFiniteDouble(*auto_tbl, "field_length_m", field_length_m);
    field_width_m =
        ReadPositiveFiniteDouble(*auto_tbl, "field_width_m", field_width_m);
  }
  out.field.length_m = field_length_m;
  out.field.width_m = field_width_m;

  // Alliance flip: prefer autonomous, then pose_estimator, then [field],
  // defaulting to "rotate".
  if (const auto f = ReadValidAllianceFlip(auto_tbl)) {
    out.field.alliance_flip = *f;
  } else if (const auto pf = ReadValidAllianceFlip(
                 GetSubsystemTable(robot, "pose_estimator"))) {
    out.field.alliance_flip = *pf;
  } else if (const auto ff =
                 ReadValidAllianceFlip(TomlData(robot)["field"].as_table())) {
    out.field.alliance_flip = *ff;
  }

  out.robot_footprint = DiscoverRobotFootprint(robot);

  if (auto_tbl == nullptr) {
    return out;
  }

  out.start_pose_tolerance_m = ReadPositiveFiniteDouble(
      *auto_tbl, "start_pose_tolerance_m", kDefaultStartPoseToleranceM);
  out.start_heading_tolerance_rad =
      ReadPositiveFiniteDouble(*auto_tbl, "start_heading_tolerance_rad",
                               kDefaultStartHeadingToleranceRad);

  const auto* arr = (*auto_tbl)["routines"].as_array();
  if (arr == nullptr) {
    return out;
  }

  const AutonomousAssets assets = LoadAutonomousAssets(robot, auto_tbl);
  const auto* routine_tables = (*auto_tbl)["routine"].as_table();

  for (const auto& elem : *arr) {
    const auto name = elem.value<std::string>();
    if (!name ||
        out.routines.size() > disabled_writes_internal::kMaxRoutineIndex) {
      continue;
    }
    AutoRoutineEntry entry;
    entry.index = static_cast<int>(out.routines.size());
    entry.name = *name;
    entry.start_pose_tolerance_m = out.start_pose_tolerance_m;
    entry.start_heading_tolerance_rad = out.start_heading_tolerance_rad;

    const toml::table* rtbl = routine_tables != nullptr
                                  ? (*routine_tables)[*name].as_table()
                                  : nullptr;
    if (rtbl != nullptr) {
      entry.start_pose =
          ReadPoseFields(*rtbl, "start_x_m", "start_y_m", "start_yaw_rad");
      entry.start_pose_tolerance_m = ReadPositiveFiniteDouble(
          *rtbl, "start_pose_tolerance_m", out.start_pose_tolerance_m);
      entry.start_heading_tolerance_rad =
          ReadPositiveFiniteDouble(*rtbl, "start_heading_tolerance_rad",
                                   out.start_heading_tolerance_rad);
    }
    PopulateRoutinePlan(rtbl, assets, entry);
    out.routines.push_back(std::move(entry));
  }

  if (const auto def = (*auto_tbl)["default_routine"].value<std::string>()) {
    const std::string& def_name = *def;
    for (const auto& r : out.routines) {
      if (r.name == def_name) {
        out.default_routine_index = r.index;
        break;
      }
    }
  }
  return out;
}

}  // namespace studio
