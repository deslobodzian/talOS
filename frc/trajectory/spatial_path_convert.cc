#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/trajectory/choreo.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/spatial_path_internal.h"
#include "frc/trajectory/trajectory.h"

namespace frc::trajectory {
namespace {

constexpr std::size_t kDenseReserveFactor = 8U;
constexpr double kDefaultSampleSpacing_m = 0.02;
constexpr double kDenseSampleStep_m = 0.01;
constexpr double kDenseTimeStep_s = 0.01;
constexpr double kMaxSubStepsPerInterval = 200.0;
constexpr double kMinDtEps_s = 1e-6;

constexpr double kMinConvertedSpeed_mps = 0.25;
constexpr double kMaxConvertedSpeed_mps = 15.0;
constexpr double kFallbackMaxSpeed_mps = 4.0;
constexpr double kMinConvertedAccel_mps2 = 0.25;
constexpr double kMaxConvertedAccel_mps2 = 20.0;
constexpr double kFallbackMaxAccel_mps2 = 4.0;

constexpr double kStopSpeedThreshold_mps = 0.05;
constexpr double kStopCuspAngle_rad = 0.15;
constexpr double kTangentWindow_m = 0.05;
constexpr double kMaxTangentWindowSpanFrac = 0.25;
constexpr double kPosTolerance_m = 0.04;
constexpr double kYawTolerance_rad = 0.20;
constexpr double kMaxSegmentTurn_rad = 0.5 * std::numbers::pi;
constexpr double kMaxSegmentYaw_rad = 0.75 * std::numbers::pi;
constexpr double kMinWaypointSeparation_m = 0.01;
constexpr double kMinAdaptiveSpan_m = 0.20;
constexpr double kMinAdaptiveSpacingFrac = 0.25;
constexpr int kMaxSubdivisionDepth = 8;

struct DensePoint {
  double t_s = 0.0;
  double s_m = 0.0;
  double x_m = 0.0;
  double y_m = 0.0;
  double heading_rad = 0.0;
  double speed_mps = 0.0;
};

struct SpanAnchor {
  std::size_t dense_idx = 0;
  bool is_stop = false;
};

detail::Vec2 EvalDensePositionAtS(std::span<const DensePoint> dense,
                                  std::size_t lo, std::size_t hi,
                                  double target_s) noexcept {
  if (target_s <= dense[lo].s_m) return {dense[lo].x_m, dense[lo].y_m};
  if (target_s >= dense[hi].s_m) return {dense[hi].x_m, dense[hi].y_m};
  const auto begin = dense.begin() + static_cast<std::ptrdiff_t>(lo);
  const auto end = dense.begin() + static_cast<std::ptrdiff_t>(hi + 1);
  const auto it = std::upper_bound(
      begin, end, target_s,
      [](double s, const DensePoint& pt) { return s < pt.s_m; });
  const auto idx_hi = static_cast<std::size_t>(it - dense.begin());
  if (idx_hi <= lo) return {dense[lo].x_m, dense[lo].y_m};
  if (idx_hi > hi) return {dense[hi].x_m, dense[hi].y_m};
  const std::size_t idx_lo = idx_hi - 1;
  const double ds = dense[idx_hi].s_m - dense[idx_lo].s_m;
  const double alpha =
      ds > 0.0 ? std::clamp((target_s - dense[idx_lo].s_m) / ds, 0.0, 1.0)
               : 0.0;
  return {
      dense[idx_lo].x_m + alpha * (dense[idx_hi].x_m - dense[idx_lo].x_m),
      dense[idx_lo].y_m + alpha * (dense[idx_hi].y_m - dense[idx_lo].y_m),
  };
}

// Estimates the unit tangent angle at `idx` within the smooth span
// `[span_lo, span_hi]` using O(h^2) 3-point one-sided finite-difference
// stencils (-3 p0 + 4 p1 - p2) at span endpoints and centered differences in
// the interior. Returns std::nullopt if the local displacement is degenerate
// (e.g. an unsplit 180-degree reversal apex).
std::optional<double> EstimateSpanTangent(std::span<const DensePoint> dense,
                                          std::size_t span_lo,
                                          std::size_t span_hi,
                                          std::size_t idx) noexcept {
  const double s_lo = dense[span_lo].s_m;
  const double s_hi = dense[span_hi].s_m;
  const double span_len = s_hi - s_lo;
  const double h =
      std::min(kTangentWindow_m, kMaxTangentWindowSpanFrac * span_len);
  const double s_cur = dense[idx].s_m;

  double dx = 0.0;
  double dy = 0.0;
  if (idx == span_lo) {
    const detail::Vec2 p0{dense[span_lo].x_m, dense[span_lo].y_m};
    const detail::Vec2 p1 =
        EvalDensePositionAtS(dense, span_lo, span_hi, s_lo + h);
    const detail::Vec2 p2 =
        EvalDensePositionAtS(dense, span_lo, span_hi, s_lo + 2.0 * h);
    dx = -3.0 * p0.x + 4.0 * p1.x - p2.x;
    dy = -3.0 * p0.y + 4.0 * p1.y - p2.y;
    if (std::hypot(dx, dy) < detail::kMinChord_m) {
      dx = p1.x - p0.x;
      dy = p1.y - p0.y;
    }
  } else if (idx == span_hi) {
    const detail::Vec2 p0{dense[span_hi].x_m, dense[span_hi].y_m};
    const detail::Vec2 p1 =
        EvalDensePositionAtS(dense, span_lo, span_hi, s_hi - h);
    const detail::Vec2 p2 =
        EvalDensePositionAtS(dense, span_lo, span_hi, s_hi - 2.0 * h);
    dx = 3.0 * p0.x - 4.0 * p1.x + p2.x;
    dy = 3.0 * p0.y - 4.0 * p1.y + p2.y;
    if (std::hypot(dx, dy) < detail::kMinChord_m) {
      dx = p0.x - p1.x;
      dy = p0.y - p1.y;
    }
  } else {
    const double h_back = std::min(h, s_cur - s_lo);
    const double h_fwd = std::min(h, s_hi - s_cur);
    const double h_sym = std::min(h_back, h_fwd);
    const detail::Vec2 pm = EvalDensePositionAtS(
        dense, span_lo, span_hi, s_cur - (h_sym > 0.0 ? h_sym : h_back));
    const detail::Vec2 pp = EvalDensePositionAtS(
        dense, span_lo, span_hi, s_cur + (h_sym > 0.0 ? h_sym : h_fwd));
    dx = pp.x - pm.x;
    dy = pp.y - pm.y;
  }

  if (std::hypot(dx, dy) < detail::kMinChord_m) {
    return std::nullopt;
  }
  return WrapAngle(std::atan2(dy, dx));
}

std::size_t FindIndexAtArcLength(std::span<const DensePoint> dense,
                                 std::size_t lo, std::size_t hi,
                                 double target_s) noexcept {
  const auto begin = dense.begin() + static_cast<std::ptrdiff_t>(lo);
  const auto end = dense.begin() + static_cast<std::ptrdiff_t>(hi + 1);
  const auto it = std::lower_bound(
      begin, end, target_s,
      [](const DensePoint& pt, double s) { return pt.s_m < s; });
  if (it == end) return hi;
  auto idx = static_cast<std::size_t>(it - dense.begin());
  if (idx > lo && std::abs(dense[idx - 1].s_m - target_s) <
                      std::abs(dense[idx].s_m - target_s)) {
    --idx;
  }
  return idx;
}

detail::Vec2 EvalCubicHermite(detail::Vec2 p0, detail::Vec2 p1, detail::Vec2 m0,
                              detail::Vec2 m1, double u) noexcept {
  const double u2 = u * u;
  const double u3 = u2 * u;
  const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
  const double h10 = u3 - 2.0 * u2 + u;
  const double h01 = -2.0 * u3 + 3.0 * u2;
  const double h11 = u3 - u2;
  return {h00 * p0.x + h10 * m0.x + h01 * p1.x + h11 * m1.x,
          h00 * p0.y + h10 * m0.y + h01 * p1.y + h11 * m1.y};
}

void SubdivideSmoothSpan(std::span<const DensePoint> dense, std::size_t span_lo,
                         std::size_t span_hi, std::size_t ia, std::size_t ib,
                         double max_spacing_m, int depth,
                         std::vector<std::size_t>& out_indices) {
  if (depth >= kMaxSubdivisionDepth || ib <= ia + 1) return;

  const double s_a = dense[ia].s_m;
  const double s_b = dense[ib].s_m;
  const double ds = s_b - s_a;
  const double chord =
      std::hypot(dense[ib].x_m - dense[ia].x_m, dense[ib].y_m - dense[ia].y_m);
  const double min_sub_m = std::max(
      kMinWaypointSeparation_m,
      std::min(kMinAdaptiveSpan_m, kMinAdaptiveSpacingFrac * max_spacing_m));
  if (ds < 2.0 * min_sub_m && chord >= kMinWaypointSeparation_m) return;

  const double chord_angle = chord >= detail::kMinChord_m
                                 ? std::atan2(dense[ib].y_m - dense[ia].y_m,
                                              dense[ib].x_m - dense[ia].x_m)
                                 : 0.0;
  const double tan_a =
      EstimateSpanTangent(dense, span_lo, span_hi, ia).value_or(chord_angle);
  const double tan_b =
      EstimateSpanTangent(dense, span_lo, span_hi, ib).value_or(chord_angle);
  const detail::Vec2 p0{dense[ia].x_m, dense[ia].y_m};
  const detail::Vec2 p1{dense[ib].x_m, dense[ib].y_m};
  const detail::Vec2 m0{chord * std::cos(tan_a), chord * std::sin(tan_a)};
  const detail::Vec2 m1{chord * std::cos(tan_b), chord * std::sin(tan_b)};

  double max_pos_err = 0.0;
  double max_yaw_err = 0.0;
  double worst_score = -1.0;
  std::size_t worst_k = ia;

  for (std::size_t k = ia + 1; k < ib; ++k) {
    const double u = ds > 0.0 ? (dense[k].s_m - s_a) / ds : 0.5;
    const detail::Vec2 p_est = EvalCubicHermite(p0, p1, m0, m1, u);
    const double pos_err =
        std::hypot(dense[k].x_m - p_est.x, dense[k].y_m - p_est.y);
    const double yaw_est = dense[ia].heading_rad +
                           u * (dense[ib].heading_rad - dense[ia].heading_rad);
    const double yaw_err = std::abs(dense[k].heading_rad - yaw_est);
    max_pos_err = std::max(max_pos_err, pos_err);
    max_yaw_err = std::max(max_yaw_err, yaw_err);

    const bool ok_margin =
        (dense[k].s_m - s_a >= min_sub_m) && (s_b - dense[k].s_m >= min_sub_m);
    const bool ok_chord =
        std::hypot(dense[k].x_m - p0.x, dense[k].y_m - p0.y) >=
            kMinWaypointSeparation_m &&
        std::hypot(dense[k].x_m - p1.x, dense[k].y_m - p1.y) >=
            kMinWaypointSeparation_m;
    if (ok_margin && ok_chord) {
      const double score =
          std::max(pos_err / kPosTolerance_m, yaw_err / kYawTolerance_rad);
      if (score > worst_score) {
        worst_score = score;
        worst_k = k;
      }
    }
  }

  const double delta_tan = std::abs(WrapAngle(tan_b - tan_a));
  const double delta_yaw =
      std::abs(dense[ib].heading_rad - dense[ia].heading_rad);
  const bool need_spacing = ds > max_spacing_m;
  const bool need_curve_err =
      (max_pos_err > kPosTolerance_m) || (max_yaw_err > kYawTolerance_rad);
  const bool need_turn = (chord < kMinWaypointSeparation_m) ||
                         (delta_tan > kMaxSegmentTurn_rad) ||
                         (delta_yaw > kMaxSegmentYaw_rad);
  if (!need_spacing && !need_curve_err && !need_turn) return;

  std::size_t mid = ia;
  if (need_curve_err && worst_k > ia && worst_k < ib) {
    mid = worst_k;
  } else {
    // Split on an even integer grid of ceil(ds / max_spacing_m) segments when
    // spacing-driven so non-power-of-two lengths (e.g. 3 m, 6 m, 12 m) divide
    // evenly without over-subdividing.
    double split_frac = 0.5;
    if (need_spacing) {
      const auto n_segs = std::max<std::size_t>(
          2U, static_cast<std::size_t>(std::ceil(ds / max_spacing_m)));
      const std::size_t half_segs = n_segs / 2U;
      split_frac = static_cast<double>(half_segs) / static_cast<double>(n_segs);
    }
    mid = FindIndexAtArcLength(dense, ia + 1, ib - 1, s_a + split_frac * ds);
  }

  if (mid <= ia || mid >= ib) return;
  const double chord_left =
      std::hypot(dense[mid].x_m - p0.x, dense[mid].y_m - p0.y);
  const double chord_right =
      std::hypot(dense[mid].x_m - p1.x, dense[mid].y_m - p1.y);
  if (chord_left < kMinWaypointSeparation_m ||
      chord_right < kMinWaypointSeparation_m) {
    return;
  }

  SubdivideSmoothSpan(dense, span_lo, span_hi, ia, mid, max_spacing_m,
                      depth + 1, out_indices);
  out_indices.push_back(mid);
  SubdivideSmoothSpan(dense, span_lo, span_hi, mid, ib, max_spacing_m,
                      depth + 1, out_indices);
}

}  // namespace

SpatialPathSpec SpatialPathSpecFromTrajectory(const Trajectory& trajectory,
                                              std::string_view name,
                                              double max_waypoint_spacing_m,
                                              double corridor_m) {
  if (trajectory.empty() || trajectory.samples().size() < 2) {
    throw std::invalid_argument(
        "SpatialPathSpecFromTrajectory: trajectory must have >= 2 samples");
  }
  if (!(std::isfinite(max_waypoint_spacing_m) &&
        max_waypoint_spacing_m > 0.0)) {
    throw std::invalid_argument(
        "SpatialPathSpecFromTrajectory: max_waypoint_spacing_m must be finite "
        "and positive");
  }
  if (!(std::isfinite(corridor_m) &&
        corridor_m >= detail::kMinPositiveSpecValue &&
        corridor_m <= detail::kMaxSpecScalarValue)) {
    throw std::invalid_argument(
        "SpatialPathSpecFromTrajectory: corridor_m must be finite in "
        "[1e-5, 1e6]");
  }

  const std::span<const TrajectorySample> raw = trajectory.samples();
  std::vector<DensePoint> dense;
  dense.reserve(raw.size() * kDenseReserveFactor);
  std::vector<std::size_t> raw_to_dense(raw.size(), 0U);

  double peak_speed_mps = 0.0;
  double peak_accel_mps2 = 0.0;

  TrajectorySample prev = trajectory.sample(raw.front().t_s);
  if (!(std::isfinite(prev.x_m) && std::isfinite(prev.y_m) &&
        std::isfinite(prev.heading_rad) &&
        std::abs(prev.x_m) <= kMaxCoordinate_m &&
        std::abs(prev.y_m) <= kMaxCoordinate_m)) {
    throw std::invalid_argument(
        "SpatialPathSpecFromTrajectory: trajectory sample out of bounds");
  }
  const double v0 = std::hypot(prev.vx_mps, prev.vy_mps);
  peak_speed_mps = std::max(peak_speed_mps, v0);
  peak_accel_mps2 =
      std::max(peak_accel_mps2, std::hypot(prev.ax_mps2, prev.ay_mps2));
  dense.push_back({prev.t_s, 0.0, prev.x_m, prev.y_m, prev.heading_rad, v0});
  raw_to_dense[0] = 0U;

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
    const double sub_by_dist = std::ceil(dist_est / kDenseSampleStep_m);
    const double sub_by_time = std::ceil(dt_seg / kDenseTimeStep_s);
    const auto sub = static_cast<std::size_t>(std::clamp(
        std::max(sub_by_dist, sub_by_time), 1.0, kMaxSubStepsPerInterval));

    for (std::size_t j = 1; j <= sub; ++j) {
      const double t = (j == sub) ? t1
                                  : t0 + dt_seg * (static_cast<double>(j) /
                                                   static_cast<double>(sub));
      const TrajectorySample cur = trajectory.sample(t);
      if (!(std::isfinite(cur.x_m) && std::isfinite(cur.y_m) &&
            std::isfinite(cur.heading_rad) &&
            std::abs(cur.x_m) <= kMaxCoordinate_m &&
            std::abs(cur.y_m) <= kMaxCoordinate_m)) {
        throw std::invalid_argument(
            "SpatialPathSpecFromTrajectory: trajectory sample out of bounds");
      }
      const double ds = std::hypot(cur.x_m - prev.x_m, cur.y_m - prev.y_m);
      const double dt = t - prev.t_s;
      const double v_cur = std::hypot(cur.vx_mps, cur.vy_mps);
      peak_speed_mps = std::max(peak_speed_mps, v_cur);
      peak_accel_mps2 =
          std::max(peak_accel_mps2, std::hypot(cur.ax_mps2, cur.ay_mps2));
      if (dt > kMinDtEps_s) {
        if (v_cur <= detail::kMinPositiveSpecValue) {
          peak_speed_mps = std::max(peak_speed_mps, ds / dt);
        }
        if (trajectory.interpolation() == Interpolation::kHermite) {
          const double dv =
              std::hypot(cur.vx_mps - prev.vx_mps, cur.vy_mps - prev.vy_mps);
          peak_accel_mps2 = std::max(peak_accel_mps2, dv / dt);
        }
      }
      dense.push_back(
          {t, dense.back().s_m + ds, cur.x_m, cur.y_m, cur.heading_rad, v_cur});
      prev = cur;
    }
    raw_to_dense[i + 1] = dense.size() - 1;
  }

  const double total_length_m = dense.back().s_m;
  if (!(std::isfinite(total_length_m) &&
        total_length_m >= detail::kMinChord_m)) {
    throw std::invalid_argument(
        "SpatialPathSpecFromTrajectory: trajectory has zero arc length");
  }

  // Assemble mandatory anchors: start, interior Choreo splits (stop = true),
  // and end, collapsing any split coincident with an existing anchor.
  std::vector<SpanAnchor> anchors;
  anchors.push_back({0U, dense.front().speed_mps <= kStopSpeedThreshold_mps});
  bool end_is_stop = dense.back().speed_mps <= kStopSpeedThreshold_mps;

  for (const std::size_t split_raw_idx : trajectory.split_starts()) {
    if (split_raw_idx == 0U || split_raw_idx + 1 >= raw.size()) continue;
    const std::size_t d_idx = raw_to_dense[split_raw_idx];
    const DensePoint& sp = dense[d_idx];
    const DensePoint& prev_a = dense[anchors.back().dense_idx];
    const double sep_prev =
        std::hypot(sp.x_m - prev_a.x_m, sp.y_m - prev_a.y_m);
    if (sp.s_m - prev_a.s_m < kMinWaypointSeparation_m ||
        sep_prev < kMinWaypointSeparation_m) {
      anchors.back().is_stop = true;
      continue;
    }
    const DensePoint& last_pt = dense.back();
    const double sep_end =
        std::hypot(sp.x_m - last_pt.x_m, sp.y_m - last_pt.y_m);
    if (total_length_m - sp.s_m < kMinWaypointSeparation_m ||
        sep_end < kMinWaypointSeparation_m) {
      end_is_stop = true;
      continue;
    }
    anchors.push_back({d_idx, /*is_stop=*/true});
  }
  anchors.push_back({dense.size() - 1, end_is_stop});

  // Adaptively downsample each smooth span between consecutive anchors and
  // build editable SpatialWaypointSpec entries with explicit tangents (leaving
  // cusp stops without an explicit tangent so FitSpline decouples their legs).
  SpatialPathSpec spec;
  spec.name = std::string(name);
  spec.sample_spacing_m = kDefaultSampleSpacing_m;
  spec.default_corridor_m = corridor_m;
  spec.default_max_speed_mps =
      peak_speed_mps > detail::kMinPositiveSpecValue
          ? std::clamp(peak_speed_mps, kMinConvertedSpeed_mps,
                       kMaxConvertedSpeed_mps)
          : kFallbackMaxSpeed_mps;
  spec.default_max_accel_mps2 =
      peak_accel_mps2 > detail::kMinPositiveSpecValue
          ? std::clamp(peak_accel_mps2, kMinConvertedAccel_mps2,
                       kMaxConvertedAccel_mps2)
          : kFallbackMaxAccel_mps2;

  std::vector<double> wp_s_traj;
  std::vector<SpatialWaypoint> geom_waypoints;

  auto append_waypoint = [&](std::size_t d_idx, bool is_stop,
                             std::optional<double> tangent_rad) {
    const DensePoint& pt = dense[d_idx];
    SpatialWaypointSpec ws;
    ws.x_m = pt.x_m;
    ws.y_m = pt.y_m;
    ws.yaw_rad = WrapAngle(pt.heading_rad);
    ws.tangent_rad = tangent_rad;
    ws.stop = is_stop;
    spec.waypoints.push_back(ws);

    SpatialWaypoint gw;
    gw.x_m = ws.x_m;
    gw.y_m = ws.y_m;
    gw.yaw_rad = ws.yaw_rad;
    gw.corridor_m = corridor_m;
    gw.tangent_rad = ws.tangent_rad;
    gw.stop = ws.stop;
    geom_waypoints.push_back(gw);
    wp_s_traj.push_back(pt.s_m);
  };

  for (std::size_t ai = 0; ai + 1 < anchors.size(); ++ai) {
    const std::size_t span_lo = anchors[ai].dense_idx;
    const std::size_t span_hi = anchors[ai + 1].dense_idx;

    if (ai == 0U) {
      const std::optional<double> start_tan =
          EstimateSpanTangent(dense, span_lo, span_hi, span_lo);
      append_waypoint(span_lo, anchors[ai].is_stop, start_tan);
    }

    std::vector<std::size_t> interior;
    SubdivideSmoothSpan(dense, span_lo, span_hi, span_lo, span_hi,
                        max_waypoint_spacing_m, /*depth=*/0, interior);
    for (const std::size_t d_idx : interior) {
      const std::optional<double> tan =
          EstimateSpanTangent(dense, span_lo, span_hi, d_idx);
      append_waypoint(d_idx, /*is_stop=*/false, tan);
    }

    std::optional<double> end_tan;
    if (ai + 2 == anchors.size()) {
      end_tan = EstimateSpanTangent(dense, span_lo, span_hi, span_hi);
    } else {
      // Interior split anchor: keep explicit tangent only when incoming and
      // outgoing directions are smooth; omit on corners/reversals so FitSpline
      // decouples the legs cleanly without overshoot loops.
      const std::optional<double> tan_in =
          EstimateSpanTangent(dense, span_lo, span_hi, span_hi);
      const std::optional<double> tan_out = EstimateSpanTangent(
          dense, span_hi, anchors[ai + 2].dense_idx, span_hi);
      if (tan_in && tan_out) {
        const double turn = WrapAngle(*tan_out - *tan_in);
        if (std::abs(turn) <= kStopCuspAngle_rad) {
          end_tan = WrapAngle(*tan_in + 0.5 * turn);
        }
      }
    }
    append_waypoint(span_hi, anchors[ai + 1].is_stop, end_tan);
  }

  // Fit the resulting spline once so timed EventMarkers map onto exact
  // post-spline arc lengths in [0, built.total_length_m].
  detail::ValidateWaypoints(geom_waypoints);
  const detail::BuiltSpline built = detail::FitSpline(geom_waypoints);

  spec.events.reserve(trajectory.events().size());
  for (const EventMarker& ev : trajectory.events()) {
    if (ev.name.empty() || !std::isfinite(ev.t_s)) continue;
    double s_traj = 0.0;
    if (ev.t_s <= dense.front().t_s) {
      s_traj = 0.0;
    } else if (ev.t_s >= dense.back().t_s) {
      s_traj = total_length_m;
    } else {
      const auto it = std::upper_bound(
          dense.begin(), dense.end(), ev.t_s,
          [](double t, const DensePoint& pt) { return t < pt.t_s; });
      const auto hi = static_cast<std::size_t>(it - dense.begin());
      const std::size_t lo = hi - 1;
      const double dt = dense[hi].t_s - dense[lo].t_s;
      const double alpha =
          dt > 0.0 ? std::clamp((ev.t_s - dense[lo].t_s) / dt, 0.0, 1.0) : 0.0;
      s_traj = dense[lo].s_m + alpha * (dense[hi].s_m - dense[lo].s_m);
    }

    // Map `s_traj` piecewise-linearly onto the corresponding fitted spline
    // segment so start, splits, and end markers land at exact spline lengths.
    double s_spline = 0.0;
    if (s_traj <= wp_s_traj.front()) {
      s_spline = 0.0;
    } else if (s_traj >= wp_s_traj.back()) {
      s_spline = built.total_length_m;
    } else {
      const auto it =
          std::upper_bound(wp_s_traj.begin(), wp_s_traj.end(), s_traj);
      const auto hi = static_cast<std::size_t>(it - wp_s_traj.begin());
      const std::size_t lo = hi - 1;
      const double span_traj = wp_s_traj[hi] - wp_s_traj[lo];
      const double frac =
          span_traj > 0.0
              ? std::clamp((s_traj - wp_s_traj[lo]) / span_traj, 0.0, 1.0)
              : 0.0;
      s_spline = built.wp_s[lo] + frac * (built.wp_s[hi] - built.wp_s[lo]);
    }
    s_spline = std::clamp(s_spline, 0.0, built.total_length_m);
    std::string action =
        detail::IsValidSpatialEventAction(ev.name) ? ev.name : std::string{};
    spec.events.push_back({ev.name, s_spline, std::move(action)});
  }
  std::stable_sort(spec.events.begin(), spec.events.end(),
                   [](const SpatialEventSpec& a, const SpatialEventSpec& b) {
                     return a.s_m < b.s_m;
                   });

  return spec;
}

}  // namespace frc::trajectory
