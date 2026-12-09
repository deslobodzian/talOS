#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "frc/trajectory/routine_grammar.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/spatial_path_internal.h"
#include "frc/trajectory/trajectory.h"

namespace frc::trajectory::detail {
namespace {

// Minimum speed floor used in `estimated_duration_s()` so a path with zero
// endpoint/stop speed produces a finite, meaningful time estimate.
constexpr double kDurationMinSpeed_mps = 0.25;

// 5-point Gauss-Legendre quadrature of ||p'(u)|| over [ua, ub].
double IntegrateSpeed(const HermiteSegment& seg, double ua, double ub) {
  // Nodes and weights on [-1, 1].
  static constexpr std::array<double, 5> kNodes = {
      -0.90617984593866399280, -0.53846931010568309104, 0.0,
      0.53846931010568309104, 0.90617984593866399280};
  static constexpr std::array<double, 5> kWeights = {
      0.23692688505618908751, 0.47862867049936646804, 0.56888888888888888889,
      0.47862867049936646804, 0.23692688505618908751};
  const double mid = 0.5 * (ua + ub);
  const double half = 0.5 * (ub - ua);
  double sum = 0.0;
  for (std::size_t i = 0; i < kNodes.size(); ++i) {
    const Vec2 d = EvalDeriv1(seg, mid + half * kNodes[i]);
    sum += kWeights[i] * std::hypot(d.x, d.y);
  }
  return half * sum;
}

double ArcLengthAt(const HermiteSegment& seg, double u) {
  const std::size_t n = seg.cum_s.size() - 1;
  if (u <= 0.0) return 0.0;
  if (u >= 1.0) return seg.length_m;
  const double scaled = u * static_cast<double>(n);
  const auto idx =
      std::min<std::size_t>(static_cast<std::size_t>(scaled), n - 1);
  const double ua = static_cast<double>(idx) / static_cast<double>(n);
  return seg.cum_s[idx] + IntegrateSpeed(seg, ua, u);
}

}  // namespace

Vec2 EvalPos(const HermiteSegment& seg, double u) {
  const double u2 = u * u;
  const double u3 = u2 * u;
  const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
  const double h10 = u3 - 2.0 * u2 + u;
  const double h01 = -2.0 * u3 + 3.0 * u2;
  const double h11 = u3 - u2;
  return {h00 * seg.p0.x + h10 * seg.m0.x + h01 * seg.p1.x + h11 * seg.m1.x,
          h00 * seg.p0.y + h10 * seg.m0.y + h01 * seg.p1.y + h11 * seg.m1.y};
}

Vec2 EvalDeriv1(const HermiteSegment& seg, double u) {
  const double u2 = u * u;
  const double dh00 = 6.0 * u2 - 6.0 * u;
  const double dh10 = 3.0 * u2 - 4.0 * u + 1.0;
  const double dh01 = -6.0 * u2 + 6.0 * u;
  const double dh11 = 3.0 * u2 - 2.0 * u;
  return {
      dh00 * seg.p0.x + dh10 * seg.m0.x + dh01 * seg.p1.x + dh11 * seg.m1.x,
      dh00 * seg.p0.y + dh10 * seg.m0.y + dh01 * seg.p1.y + dh11 * seg.m1.y};
}

Vec2 EvalDeriv2(const HermiteSegment& seg, double u) {
  const double d2h00 = 12.0 * u - 6.0;
  const double d2h10 = 6.0 * u - 4.0;
  const double d2h01 = -12.0 * u + 6.0;
  const double d2h11 = 6.0 * u - 2.0;
  return {
      d2h00 * seg.p0.x + d2h10 * seg.m0.x + d2h01 * seg.p1.x + d2h11 * seg.m1.x,
      d2h00 * seg.p0.y + d2h10 * seg.m0.y + d2h01 * seg.p1.y +
          d2h11 * seg.m1.y};
}

double InvertArcLength(const HermiteSegment& seg, double target_s) {
  if (target_s <= 0.0) return 0.0;
  if (target_s >= seg.length_m) return 1.0;
  const std::size_t n = seg.cum_s.size() - 1;
  const auto it =
      std::upper_bound(seg.cum_s.begin(), seg.cum_s.end(), target_s);
  std::size_t hi_idx = static_cast<std::size_t>(it - seg.cum_s.begin());
  if (hi_idx == 0) return 0.0;
  if (hi_idx > n) return 1.0;
  const std::size_t lo_idx = hi_idx - 1;
  double u_lo = static_cast<double>(lo_idx) / static_cast<double>(n);
  double u_hi = static_cast<double>(hi_idx) / static_cast<double>(n);
  const double s_lo = seg.cum_s[lo_idx];
  const double s_hi = seg.cum_s[hi_idx];
  double u = (s_hi > s_lo)
                 ? u_lo + (u_hi - u_lo) * (target_s - s_lo) / (s_hi - s_lo)
                 : 0.5 * (u_lo + u_hi);
  for (int iter = 0; iter < 12; ++iter) {
    const double s_cur = ArcLengthAt(seg, u);
    const double err = s_cur - target_s;
    if (std::abs(err) <= 1e-12) break;
    if (err < 0.0) {
      u_lo = u;
    } else {
      u_hi = u;
    }
    const Vec2 d = EvalDeriv1(seg, u);
    const double speed = std::hypot(d.x, d.y);
    double u_next = 0.5 * (u_lo + u_hi);
    if (speed > 1e-9) {
      const double cand = u - err / speed;
      if (cand > u_lo && cand < u_hi) u_next = cand;
    }
    u = u_next;
  }
  return std::clamp(u, 0.0, 1.0);
}

void ValidateWaypoints(std::span<const SpatialWaypoint> waypoints) {
  if (waypoints.size() < 2) {
    throw std::invalid_argument("SpatialPath: at least 2 waypoints required");
  }
  for (std::size_t i = 0; i < waypoints.size(); ++i) {
    const SpatialWaypoint& wp = waypoints[i];
    if (!(std::isfinite(wp.x_m) && std::isfinite(wp.y_m) &&
          std::isfinite(wp.yaw_rad) && std::isfinite(wp.corridor_m))) {
      throw std::invalid_argument("SpatialPath: waypoint " + std::to_string(i) +
                                  " has a non-finite field");
    }
    if (std::abs(wp.x_m) > kMaxCoordinate_m ||
        std::abs(wp.y_m) > kMaxCoordinate_m) {
      throw std::invalid_argument("SpatialPath: waypoint " + std::to_string(i) +
                                  " coordinate exceeds kMaxCoordinate_m");
    }
    if (!(wp.corridor_m > 0.0)) {
      throw std::invalid_argument("SpatialPath: waypoint " + std::to_string(i) +
                                  " corridor_m must be positive");
    }
    if (wp.tangent_rad && !std::isfinite(*wp.tangent_rad)) {
      throw std::invalid_argument("SpatialPath: waypoint " + std::to_string(i) +
                                  " tangent_rad must be finite");
    }
    if (wp.tangent_strength &&
        !(std::isfinite(*wp.tangent_strength) && *wp.tangent_strength > 0.0)) {
      throw std::invalid_argument("SpatialPath: waypoint " + std::to_string(i) +
                                  " tangent_strength must be finite positive");
    }
    if (!(std::isfinite(wp.stop_dwell_s) && wp.stop_dwell_s >= 0.0)) {
      throw std::invalid_argument(
          "SpatialPath: waypoint " + std::to_string(i) +
          " stop_dwell_s must be finite and non-negative");
    }
    if (!wp.stop && wp.stop_dwell_s > 0.0) {
      throw std::invalid_argument("SpatialPath: waypoint " + std::to_string(i) +
                                  " stop_dwell_s requires stop = true");
    }
    if (i > 0) {
      const double dist = std::hypot(wp.x_m - waypoints[i - 1].x_m,
                                     wp.y_m - waypoints[i - 1].y_m);
      if (!(dist >= kMinChord_m)) {
        throw std::invalid_argument("SpatialPath: consecutive waypoints " +
                                    std::to_string(i - 1) + " and " +
                                    std::to_string(i) + " are coincident");
      }
    }
  }
}

bool IsValidSpatialEventAction(std::string_view action) {
  if (action.empty()) return true;
  if (IsValidRoutineIdentifier(action)) return true;
  const RoutineStepParseResult parsed = ParseRoutineStep(action);
  if (!parsed.ok() || !parsed.step.has_value()) return false;
  const RoutineStepKind kind = parsed.step->kind;
  return kind == RoutineStepKind::kStart || kind == RoutineStepKind::kStop ||
         kind == RoutineStepKind::kDo;
}

BuiltSpline FitSpline(std::span<const SpatialWaypoint> waypoints) {
  const std::size_t m = waypoints.size();
  std::vector<Vec2> unit_chord(m - 1);
  std::vector<double> chord_len(m - 1);
  for (std::size_t i = 0; i + 1 < m; ++i) {
    const double dx = waypoints[i + 1].x_m - waypoints[i].x_m;
    const double dy = waypoints[i + 1].y_m - waypoints[i].y_m;
    const double d = std::hypot(dx, dy);
    chord_len[i] = d;
    unit_chord[i] = {dx / d, dy / d};
  }

  std::vector<Vec2> t_in(m);
  std::vector<Vec2> t_out(m);
  for (std::size_t i = 0; i < m; ++i) {
    if (waypoints[i].tangent_rad) {
      const Vec2 explicit_dir{std::cos(*waypoints[i].tangent_rad),
                              std::sin(*waypoints[i].tangent_rad)};
      t_in[i] = explicit_dir;
      t_out[i] = explicit_dir;
      continue;
    }
    if (i == 0) {
      t_out[0] = unit_chord[0];
      t_in[0] = unit_chord[0];
    } else if (i + 1 == m) {
      t_in[i] = unit_chord[i - 1];
      t_out[i] = unit_chord[i - 1];
    } else if (waypoints[i].stop) {
      // Stop waypoint without explicit tangent: decouple incoming and outgoing
      // legs so reversals (e.g. out-and-back) produce no artificial loops.
      t_in[i] = unit_chord[i - 1];
      t_out[i] = unit_chord[i];
    } else {
      // Centripetal Catmull-Rom direction is the angle bisector of unit chords.
      const double bx = unit_chord[i - 1].x + unit_chord[i].x;
      const double by = unit_chord[i - 1].y + unit_chord[i].y;
      const double bnorm = std::hypot(bx, by);
      if (bnorm < 1e-6) {
        // Exact 180-degree reversal without stop flag: split cusp cleanly.
        t_in[i] = unit_chord[i - 1];
        t_out[i] = unit_chord[i];
      } else {
        const Vec2 dir{bx / bnorm, by / bnorm};
        t_in[i] = dir;
        t_out[i] = dir;
      }
    }
  }

  BuiltSpline built;
  built.segments.resize(m - 1);
  built.wp_s.resize(m, 0.0);
  double accum = 0.0;
  for (std::size_t i = 0; i + 1 < m; ++i) {
    HermiteSegment& seg = built.segments[i];
    seg.p0 = {waypoints[i].x_m, waypoints[i].y_m};
    seg.p1 = {waypoints[i + 1].x_m, waypoints[i + 1].y_m};
    seg.chord_m = chord_len[i];
    const double s0 = waypoints[i].tangent_strength.value_or(1.0);
    const double s1 = waypoints[i + 1].tangent_strength.value_or(1.0);
    seg.m0 = {s0 * chord_len[i] * t_out[i].x, s0 * chord_len[i] * t_out[i].y};
    seg.m1 = {s1 * chord_len[i] * t_in[i + 1].x,
              s1 * chord_len[i] * t_in[i + 1].y};

    constexpr std::size_t kSubSteps = 64;
    seg.cum_s.resize(kSubSteps + 1, 0.0);
    for (std::size_t j = 0; j < kSubSteps; ++j) {
      const double ua = static_cast<double>(j) / static_cast<double>(kSubSteps);
      const double ub =
          static_cast<double>(j + 1) / static_cast<double>(kSubSteps);
      seg.cum_s[j + 1] = seg.cum_s[j] + IntegrateSpeed(seg, ua, ub);
    }
    seg.length_m = seg.cum_s.back();
    if (!(seg.length_m >= kMinChord_m && std::isfinite(seg.length_m))) {
      throw std::invalid_argument("SpatialPath: spline segment " +
                                  std::to_string(i) + " has zero arc length");
    }
    accum += seg.length_m;
    built.wp_s[i + 1] = accum;
  }
  built.total_length_m = accum;
  return built;
}

void ComputeSpeedHintsAndDuration(std::vector<SpatialSample>& samples,
                                  double step_m,
                                  const SpatialSpeedLimits& limits,
                                  bool start_stop,
                                  std::span<const double> interior_stops,
                                  double& out_duration_s) {
  const std::size_t n = samples.size();
  if (n == 0) {
    out_duration_s = 0.0;
    return;
  }

  // Initial pass: zone linear limit and centripetal curvature limit.
  for (SpatialSample& s : samples) {
    double v = s.max_linear_mps;
    const double abs_k = std::abs(s.curvature_radpm);
    if (abs_k > 1e-9) {
      const double v_curv =
          std::sqrt(limits.max_centripetal_accel_mps2 / abs_k);
      v = std::min(v, v_curv);
    }
    s.speed_hint_mps = v;
  }

  // Stop waypoints: always stop at the final waypoint; optionally at start and
  // interior stop waypoints.
  if (start_stop) samples.front().speed_hint_mps = 0.0;
  samples.back().speed_hint_mps = 0.0;
  for (const double s_stop : interior_stops) {
    const auto idx = std::min<std::size_t>(
        static_cast<std::size_t>(std::llround(s_stop / step_m)), n - 1);
    samples[idx].speed_hint_mps = 0.0;
  }

  // Forward acceleration pass.
  for (std::size_t i = 1; i < n; ++i) {
    const double a = std::min(samples[i - 1].max_linear_accel_mps2,
                              samples[i].max_linear_accel_mps2);
    const double v_prev = samples[i - 1].speed_hint_mps;
    const double v_max = std::sqrt(v_prev * v_prev + 2.0 * a * step_m);
    samples[i].speed_hint_mps = std::min(samples[i].speed_hint_mps, v_max);
  }

  // Backward deceleration pass.
  for (std::size_t i = n - 1; i > 0; --i) {
    const double a = std::min(samples[i - 1].max_linear_accel_mps2,
                              samples[i].max_linear_accel_mps2);
    const double v_next = samples[i].speed_hint_mps;
    const double v_max = std::sqrt(v_next * v_next + 2.0 * a * step_m);
    samples[i - 1].speed_hint_mps =
        std::min(samples[i - 1].speed_hint_mps, v_max);
  }

  // Integrate ds / max(v_hint, v_min) using midpoint speeds.
  double duration = 0.0;
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const double v_mid =
        0.5 * (samples[i].speed_hint_mps + samples[i + 1].speed_hint_mps);
    duration += step_m / std::max(v_mid, kDurationMinSpeed_mps);
  }
  out_duration_s = duration;
}

}  // namespace frc::trajectory::detail
