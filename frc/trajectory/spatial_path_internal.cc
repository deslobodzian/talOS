#include "frc/trajectory/spatial_path_internal.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>

#include "frc/trajectory/choreo.h"
#include "frc/trajectory/trajectory.h"

namespace frc::trajectory::detail {

TrajectoryArcLengthTable SampleTrajectoryArcLength(const Trajectory& trajectory,
                                                   double dist_step_m,
                                                   std::string_view caller) {
  if (!(std::isfinite(dist_step_m) && dist_step_m > 0.0)) {
    throw std::invalid_argument(std::string(caller) +
                                ": dist_step_m must be finite and positive");
  }
  const std::span<const TrajectorySample> raw = trajectory.samples();
  if (raw.size() < 2) {
    throw std::invalid_argument(std::string(caller) +
                                ": trajectory has zero arc length");
  }

  const auto validate_sample = [&](const TrajectorySample& s) {
    if (!(std::isfinite(s.x_m) && std::isfinite(s.y_m) &&
          std::isfinite(s.heading_rad) && std::abs(s.x_m) <= kMaxCoordinate_m &&
          std::abs(s.y_m) <= kMaxCoordinate_m)) {
      throw std::invalid_argument(std::string(caller) +
                                  ": trajectory sample out of bounds");
    }
  };

  TrajectoryArcLengthTable table;
  table.points.reserve(raw.size() * kDenseReserveFactor);
  table.raw_to_dense.assign(raw.size(), 0U);

  TrajectorySample prev = trajectory.sample(raw.front().t_s);
  validate_sample(prev);
  const double v0 = std::hypot(prev.vx_mps, prev.vy_mps);
  table.peak_speed_mps = std::max(table.peak_speed_mps, v0);
  table.peak_accel_mps2 =
      std::max(table.peak_accel_mps2, std::hypot(prev.ax_mps2, prev.ay_mps2));
  table.points.push_back(
      {prev.t_s, 0.0, prev.x_m, prev.y_m, prev.heading_rad, v0});
  table.raw_to_dense[0] = 0U;

  for (std::size_t i = 0; i + 1 < raw.size(); ++i) {
    const double t0 = raw[i].t_s;
    const double t1 = raw[i + 1].t_s;
    const double dt_seg = t1 - t0;
    const double chord =
        std::hypot(raw[i + 1].x_m - raw[i].x_m, raw[i + 1].y_m - raw[i].y_m);
    const double v_est =
        std::max(std::hypot(raw[i].vx_mps, raw[i].vy_mps),
                 std::hypot(raw[i + 1].vx_mps, raw[i + 1].vy_mps)) *
        dt_seg;
    const double dist_est = std::max(chord, v_est);
    const double sub_by_dist = std::ceil(dist_est / dist_step_m);
    const double sub_by_time = std::ceil(dt_seg / kDenseTimeStep_s);
    const auto sub = static_cast<std::size_t>(std::clamp(
        std::max(sub_by_dist, sub_by_time), 1.0, kMaxSubStepsPerInterval));

    for (std::size_t j = 1; j <= sub; ++j) {
      const double t = (j == sub) ? t1
                                  : t0 + dt_seg * (static_cast<double>(j) /
                                                   static_cast<double>(sub));
      const TrajectorySample cur = trajectory.sample(t);
      validate_sample(cur);
      const double ds = std::hypot(cur.x_m - prev.x_m, cur.y_m - prev.y_m);
      const double dt = t - prev.t_s;
      const double v_cur = std::hypot(cur.vx_mps, cur.vy_mps);
      table.peak_speed_mps = std::max(table.peak_speed_mps, v_cur);
      table.peak_accel_mps2 =
          std::max(table.peak_accel_mps2, std::hypot(cur.ax_mps2, cur.ay_mps2));
      if (dt > kMinDtEps_s) {
        if (v_cur <= kMinPositiveSpecValue) {
          table.peak_speed_mps = std::max(table.peak_speed_mps, ds / dt);
        }
        if (trajectory.interpolation() == Interpolation::kHermite) {
          const double dv =
              std::hypot(cur.vx_mps - prev.vx_mps, cur.vy_mps - prev.vy_mps);
          table.peak_accel_mps2 = std::max(table.peak_accel_mps2, dv / dt);
        }
      }
      table.points.push_back({t, table.points.back().s_m + ds, cur.x_m, cur.y_m,
                              cur.heading_rad, v_cur});
      prev = cur;
    }
    table.raw_to_dense[i + 1] = table.points.size() - 1;
  }

  table.total_length_m = table.points.back().s_m;
  if (!(std::isfinite(table.total_length_m) &&
        table.total_length_m >= kMinChord_m)) {
    throw std::invalid_argument(std::string(caller) +
                                ": trajectory has zero arc length");
  }
  return table;
}

double LookupArcLengthAtTime(std::span<const TrajectoryArcPoint> points,
                             double t_s) noexcept {
  if (points.empty() || !std::isfinite(t_s) || t_s <= points.front().t_s) {
    return 0.0;
  }
  const double total_length_m = points.back().s_m;
  if (t_s >= points.back().t_s) {
    return total_length_m;
  }
  const auto it = std::upper_bound(
      points.begin(), points.end(), t_s,
      [](double t, const TrajectoryArcPoint& pt) { return t < pt.t_s; });
  const auto hi = static_cast<std::size_t>(it - points.begin());
  if (hi == 0) return 0.0;
  if (hi >= points.size()) return total_length_m;
  const std::size_t lo = hi - 1;
  const double dt_s = points[hi].t_s - points[lo].t_s;
  const double alpha =
      dt_s > 0.0 ? std::clamp((t_s - points[lo].t_s) / dt_s, 0.0, 1.0) : 0.0;
  return points[lo].s_m + alpha * (points[hi].s_m - points[lo].s_m);
}

}  // namespace frc::trajectory::detail
