#include "frc/trajectory/spatial_path.h"

#include <Eigen/Core>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "frc/trajectory/alliance_flip.h"
#include "frc/trajectory/spatial_path_internal.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/geometry/se2.h"

namespace frc::trajectory {
namespace {

// Guard against absurdly fine sample steps exhausting memory.
constexpr std::size_t kMaxSampleCount = 500000;
// Dense s(t) sampling subdivision fraction of the requested output spacing.
constexpr double kFromTrajectoryDistStepFrac = 0.25;

std::uint64_t NextSpatialPathId() noexcept {
  static std::atomic<std::uint64_t> next_id{1};
  return next_id.fetch_add(1, std::memory_order_relaxed);
}

void ValidateLimitsAndStep(const SpatialSpeedLimits& limits,
                           double sample_step_m) {
  if (!(std::isfinite(limits.max_linear_mps) && limits.max_linear_mps > 0.0)) {
    throw std::invalid_argument(
        "SpatialPath: hint_limits.max_linear_mps must be finite and positive");
  }
  if (!(std::isfinite(limits.max_linear_accel_mps2) &&
        limits.max_linear_accel_mps2 > 0.0)) {
    throw std::invalid_argument(
        "SpatialPath: hint_limits.max_linear_accel_mps2 must be finite and "
        "positive");
  }
  if (!(std::isfinite(limits.max_centripetal_accel_mps2) &&
        limits.max_centripetal_accel_mps2 > 0.0)) {
    throw std::invalid_argument(
        "SpatialPath: hint_limits.max_centripetal_accel_mps2 must be finite "
        "and positive");
  }
  if (!(std::isfinite(sample_step_m) && sample_step_m >= kMinSampleSpacing_m)) {
    throw std::invalid_argument(
        "SpatialPath: sample_step_m must be finite and >= 0.005 m");
  }
}

// Evaluates squared Euclidean distance from (x_m, y_m) to the path at `s_m`
// using the uniform sample grid, plus a tiny progress-proximity tie-breaker
// so overlapping legs (e.g. out-and-back) stay on the active branch.
double SquaredDistWithTieBreak(const SpatialPath& path, double s_m, double x_m,
                               double y_m, double s_hint_m,
                               double tie_eps) noexcept {
  const SpatialSample sp = path.sample(s_m);
  const double dx = sp.x_m - x_m;
  const double dy = sp.y_m - y_m;
  const double delta = s_m - s_hint_m;
  // Slightly prefer forward progress over backward on exact ties (e.g. at a
  // 180-degree turnaround apex once s_hint reaches the turnaround).
  const double dir_weight = (delta < 0.0) ? 2.0 : 1.0;
  return dx * dx + dy * dy + tie_eps * dir_weight * delta * delta;
}

}  // namespace

talos::geometry::SE2<double> SpatialSample::pose() const noexcept {
  return talos::geometry::SE2<double>(WrapAngle(heading_rad),
                                      Eigen::Vector2d(x_m, y_m));
}

SpatialPath::SpatialPath(std::vector<SpatialSample> samples,
                         std::vector<SpatialEventMarker> events,
                         std::vector<SpatialObstacle> obstacles,
                         std::vector<SpatialGate> gates,
                         std::vector<SpatialGateTraversal> gate_traversals,
                         std::vector<double> stop_arc_lengths,
                         std::vector<SpatialStop> stops, double total_length_m,
                         double step_m, double estimated_duration_s)
    : samples_(std::move(samples)),
      events_(std::move(events)),
      obstacles_(std::move(obstacles)),
      gates_(std::move(gates)),
      gate_traversals_(std::move(gate_traversals)),
      stop_arc_lengths_(std::move(stop_arc_lengths)),
      stops_(std::move(stops)),
      total_length_m_(total_length_m),
      step_m_(step_m),
      estimated_duration_s_(estimated_duration_s),
      id_(samples_.empty() ? 0U : NextSpatialPathId()) {}

SpatialPath SpatialPath::FromWaypoints(
    std::span<const SpatialWaypoint> waypoints,
    std::span<const SpatialZone> zones,
    std::span<const SpatialObstacle> obstacles,
    std::span<const SpatialEventMarker> markers, SpatialSpeedLimits hint_limits,
    double sample_step_m, std::span<const SpatialGate> gates) {
  ValidateLimitsAndStep(hint_limits, sample_step_m);
  detail::ValidateWaypoints(waypoints);
  detail::ValidateSpatialGates(gates);
  const detail::BuiltSpline built = detail::FitSpline(waypoints);
  const double total_length_m = built.total_length_m;

  for (std::size_t i = 0; i < zones.size(); ++i) {
    const SpatialZone& z = zones[i];
    if (!(std::isfinite(z.s_start_m) && std::isfinite(z.s_end_m))) {
      throw std::invalid_argument("SpatialPath: zone " + std::to_string(i) +
                                  " has non-finite bounds");
    }
    if (z.s_start_m < -detail::kLengthEps_m ||
        z.s_end_m > total_length_m + detail::kLengthEps_m ||
        !(z.s_start_m < z.s_end_m)) {
      throw std::invalid_argument("SpatialPath: zone " + std::to_string(i) +
                                  " bounds outside [0, total_length_m]");
    }
    if (z.max_linear_mps &&
        !(std::isfinite(*z.max_linear_mps) && *z.max_linear_mps > 0.0)) {
      throw std::invalid_argument(
          "SpatialPath: zone " + std::to_string(i) +
          " max_linear_mps must be finite and positive");
    }
    if (z.max_linear_accel_mps2 && !(std::isfinite(*z.max_linear_accel_mps2) &&
                                     *z.max_linear_accel_mps2 > 0.0)) {
      throw std::invalid_argument(
          "SpatialPath: zone " + std::to_string(i) +
          " max_linear_accel_mps2 must be finite and positive");
    }
    if (z.corridor_m &&
        !(std::isfinite(*z.corridor_m) && *z.corridor_m > 0.0)) {
      throw std::invalid_argument("SpatialPath: zone " + std::to_string(i) +
                                  " corridor_m must be finite and positive");
    }
  }

  for (std::size_t i = 0; i < obstacles.size(); ++i) {
    const SpatialObstacle& obs = obstacles[i];
    if (!(std::isfinite(obs.x_m) && std::isfinite(obs.y_m) &&
          std::isfinite(obs.radius_m))) {
      throw std::invalid_argument("SpatialPath: obstacle " + std::to_string(i) +
                                  " has non-finite fields");
    }
    if (std::abs(obs.x_m) > kMaxCoordinate_m ||
        std::abs(obs.y_m) > kMaxCoordinate_m) {
      throw std::invalid_argument("SpatialPath: obstacle " + std::to_string(i) +
                                  " coordinate exceeds kMaxCoordinate_m");
    }
    if (!(obs.radius_m > 0.0)) {
      throw std::invalid_argument("SpatialPath: obstacle " + std::to_string(i) +
                                  " radius_m must be positive");
    }
  }

  std::vector<SpatialEventMarker> sorted_markers;
  sorted_markers.reserve(markers.size());
  for (std::size_t i = 0; i < markers.size(); ++i) {
    const SpatialEventMarker& mk = markers[i];
    if (mk.name.empty()) {
      throw std::invalid_argument("SpatialPath: marker " + std::to_string(i) +
                                  " name must be non-empty");
    }
    if (!std::isfinite(mk.s_m) || mk.s_m < -detail::kLengthEps_m ||
        mk.s_m > total_length_m + detail::kLengthEps_m) {
      throw std::invalid_argument("SpatialPath: marker '" + mk.name +
                                  "' s_m is outside [0, total_length_m]");
    }
    if (!detail::IsValidSpatialEventAction(mk.action)) {
      throw std::invalid_argument(
          "SpatialPath: marker '" + mk.name +
          "' action must be a valid routine identifier or start/stop/do step");
    }
    sorted_markers.push_back(
        {mk.name, std::clamp(mk.s_m, 0.0, total_length_m), mk.action});
  }
  std::stable_sort(sorted_markers.begin(), sorted_markers.end(),
                   [](const SpatialEventMarker& a,
                      const SpatialEventMarker& b) { return a.s_m < b.s_m; });

  const double raw_steps = std::ceil(total_length_m / sample_step_m);
  if (!(std::isfinite(raw_steps) && raw_steps >= 1.0 &&
        raw_steps < static_cast<double>(kMaxSampleCount))) {
    throw std::invalid_argument(
        "SpatialPath: sample count exceeds supported bounds");
  }
  const auto num_steps = static_cast<std::size_t>(raw_steps);
  const double step_m = total_length_m / static_cast<double>(num_steps);

  const std::size_t m = waypoints.size();
  std::vector<double> unwrapped_yaw(m, 0.0);
  unwrapped_yaw[0] = waypoints[0].yaw_rad;
  for (std::size_t i = 1; i < m; ++i) {
    unwrapped_yaw[i] = unwrapped_yaw[i - 1] +
                       WrapAngle(waypoints[i].yaw_rad - unwrapped_yaw[i - 1]);
  }
  // Monotone cubic Hermite slopes (Fritsch-Carlson / PCHIP) prevent heading
  // overshoot into constant-heading segments or across heading reversals.
  constexpr double kMinYawSlopeEpsRadpm = 1e-12;
  std::vector<double> yaw_slope(m, 0.0);
  for (std::size_t i = 1; i + 1 < m; ++i) {
    if (waypoints[i].stop) {
      yaw_slope[i] = 0.0;
    } else {
      const double ds_prev = built.wp_s[i] - built.wp_s[i - 1];
      const double ds_next = built.wp_s[i + 1] - built.wp_s[i];
      const double sl_prev =
          (unwrapped_yaw[i] - unwrapped_yaw[i - 1]) / ds_prev;
      const double sl_next =
          (unwrapped_yaw[i + 1] - unwrapped_yaw[i]) / ds_next;
      if (sl_prev * sl_next > 0.0 && std::abs(sl_prev) > kMinYawSlopeEpsRadpm &&
          std::abs(sl_next) > kMinYawSlopeEpsRadpm) {
        const double w1 = 2.0 * ds_next + ds_prev;
        const double w2 = ds_next + 2.0 * ds_prev;
        yaw_slope[i] = (w1 + w2) / (w1 / sl_prev + w2 / sl_next);
      }
    }
  }

  std::vector<SpatialSample> samples(num_steps + 1);
  std::size_t seg_idx = 0;
  for (std::size_t k = 0; k <= num_steps; ++k) {
    const double s_m =
        (k == num_steps) ? total_length_m : static_cast<double>(k) * step_m;
    while (seg_idx + 1 < built.segments.size() &&
           s_m >= built.wp_s[seg_idx + 1] - 1e-12) {
      ++seg_idx;
    }
    const detail::HermiteSegment& seg = built.segments[seg_idx];
    const double local_s =
        std::clamp(s_m - built.wp_s[seg_idx], 0.0, seg.length_m);
    const double u = detail::InvertArcLength(seg, local_s);
    const detail::Vec2 pos = detail::EvalPos(seg, u);
    const detail::Vec2 d1 = detail::EvalDeriv1(seg, u);
    const detail::Vec2 d2 = detail::EvalDeriv2(seg, u);
    const double speed = std::hypot(d1.x, d1.y);

    double tangent_rad = 0.0;
    double curvature_radpm = 0.0;
    if (speed > 1e-9) {
      tangent_rad = std::atan2(d1.y, d1.x);
      curvature_radpm = (d1.x * d2.y - d1.y * d2.x) / (speed * speed * speed);
    } else {
      tangent_rad = std::atan2(seg.p1.y - seg.p0.y, seg.p1.x - seg.p0.x);
      curvature_radpm = 0.0;
    }

    const double seg_len = seg.length_m;
    const double sigma = std::clamp(local_s / seg_len, 0.0, 1.0);
    const double s2 = sigma * sigma;
    const double s3 = s2 * sigma;
    const double h00 = 2.0 * s3 - 3.0 * s2 + 1.0;
    const double h10 = s3 - 2.0 * s2 + sigma;
    const double h01 = -2.0 * s3 + 3.0 * s2;
    const double h11 = s3 - s2;
    const double dh00 = 6.0 * s2 - 6.0 * sigma;
    const double dh10 = 3.0 * s2 - 4.0 * sigma + 1.0;
    const double dh01 = -6.0 * s2 + 6.0 * sigma;
    const double dh11 = 3.0 * s2 - 2.0 * sigma;

    const double psi0 = unwrapped_yaw[seg_idx];
    const double psi1 = unwrapped_yaw[seg_idx + 1];
    const double hm0 = yaw_slope[seg_idx] * seg_len;
    const double hm1 = yaw_slope[seg_idx + 1] * seg_len;
    const double heading_rad = h00 * psi0 + h10 * hm0 + h01 * psi1 + h11 * hm1;
    const double dheading_ds =
        (dh00 * psi0 + dh10 * hm0 + dh01 * psi1 + dh11 * hm1) / seg_len;

    double corridor_m = (1.0 - sigma) * waypoints[seg_idx].corridor_m +
                        sigma * waypoints[seg_idx + 1].corridor_m;
    double max_v = hint_limits.max_linear_mps;
    double max_a = hint_limits.max_linear_accel_mps2;
    for (const SpatialZone& z : zones) {
      if (s_m >= z.s_start_m - detail::kLengthEps_m &&
          s_m <= z.s_end_m + detail::kLengthEps_m) {
        if (z.corridor_m) corridor_m = std::min(corridor_m, *z.corridor_m);
        if (z.max_linear_mps) max_v = std::min(max_v, *z.max_linear_mps);
        if (z.max_linear_accel_mps2) {
          max_a = std::min(max_a, *z.max_linear_accel_mps2);
        }
      }
    }

    SpatialSample& out = samples[k];
    out.s_m = s_m;
    out.x_m = pos.x;
    out.y_m = pos.y;
    out.heading_rad = heading_rad;
    out.dheading_ds = dheading_ds;
    out.tangent_rad = WrapAngle(tangent_rad);
    out.curvature_radpm = curvature_radpm;
    out.corridor_m = corridor_m;
    out.corridor_left_m = corridor_m;
    out.corridor_right_m = corridor_m;
    out.heading_weight_scale = 1.0;
    out.max_linear_mps = max_v;
    out.max_linear_accel_mps2 = max_a;
  }

  std::vector<SpatialGateTraversal> gate_traversals =
      detail::ApplySpatialGates(samples, gates);

  std::vector<double> interior_stops;
  std::vector<SpatialStop> stops;
  for (std::size_t i = 0; i < m; ++i) {
    if (!waypoints[i].stop) continue;
    stops.push_back({built.wp_s[i], waypoints[i].stop_dwell_s});
    if (i > 0 && i + 1 < m) {
      interior_stops.push_back(built.wp_s[i]);
    }
  }

  double duration_s = 0.0;
  detail::ComputeSpeedHintsAndDuration(samples, step_m, hint_limits,
                                       waypoints.front().stop, interior_stops,
                                       duration_s);
  for (const SpatialStop& stop : stops) {
    duration_s += stop.dwell_s;
  }

  return SpatialPath{
      std::move(samples),
      std::move(sorted_markers),
      std::vector<SpatialObstacle>(obstacles.begin(), obstacles.end()),
      std::vector<SpatialGate>(gates.begin(), gates.end()),
      std::move(gate_traversals),
      std::move(interior_stops),
      std::move(stops),
      total_length_m,
      step_m,
      duration_s};
}

SpatialPathSpec CapSpatialPathSpec(SpatialPathSpec spec, double max_linear_mps,
                                   double max_linear_accel_mps2) {
  spec.default_max_speed_mps =
      std::min(spec.default_max_speed_mps, max_linear_mps);
  spec.default_max_accel_mps2 =
      std::min(spec.default_max_accel_mps2, max_linear_accel_mps2);
  for (SpatialZoneSpec& zone : spec.zones) {
    if (zone.max_linear_mps) {
      zone.max_linear_mps = std::min(*zone.max_linear_mps, max_linear_mps);
    }
    if (zone.max_linear_accel_mps2) {
      zone.max_linear_accel_mps2 =
          std::min(*zone.max_linear_accel_mps2, max_linear_accel_mps2);
    }
  }
  for (SpatialGateSpec& gate : spec.gates) {
    if (gate.max_linear_mps) {
      gate.max_linear_mps = std::min(*gate.max_linear_mps, max_linear_mps);
    }
  }
  return spec;
}

SpatialPath SpatialPath::FromSpec(const SpatialPathSpec& spec) {
  if (!(std::isfinite(spec.default_corridor_m) &&
        spec.default_corridor_m > 0.0)) {
    throw std::invalid_argument(
        "SpatialPath::FromSpec: default_corridor_m must be finite and "
        "positive");
  }
  if (!(std::isfinite(spec.default_max_speed_mps) &&
        spec.default_max_speed_mps > 0.0)) {
    throw std::invalid_argument(
        "SpatialPath::FromSpec: default_max_speed_mps must be finite and "
        "positive");
  }
  if (!(std::isfinite(spec.default_max_accel_mps2) &&
        spec.default_max_accel_mps2 > 0.0)) {
    throw std::invalid_argument(
        "SpatialPath::FromSpec: default_max_accel_mps2 must be finite and "
        "positive");
  }

  std::vector<SpatialWaypoint> wps;
  wps.reserve(spec.waypoints.size());
  for (const SpatialWaypointSpec& ws : spec.waypoints) {
    SpatialWaypoint wp;
    wp.x_m = ws.x_m;
    wp.y_m = ws.y_m;
    wp.yaw_rad = ws.yaw_rad;
    wp.corridor_m = ws.corridor_m.value_or(spec.default_corridor_m);
    wp.tangent_rad = ws.tangent_rad;
    wp.stop = ws.stop;
    wp.tangent_strength = ws.tangent_strength;
    wp.stop_dwell_s = ws.stop_dwell_s.value_or(0.0);
    wps.push_back(wp);
  }

  std::vector<SpatialZone> zones;
  zones.reserve(spec.zones.size());
  for (const SpatialZoneSpec& zs : spec.zones) {
    zones.push_back({zs.s_start_m, zs.s_end_m, zs.max_linear_mps,
                     zs.max_linear_accel_mps2, zs.corridor_m});
  }

  std::vector<SpatialEventMarker> markers;
  markers.reserve(spec.events.size());
  for (const SpatialEventSpec& ev : spec.events) {
    markers.push_back({ev.name, ev.s_m, ev.action});
  }

  SpatialSpeedLimits limits;
  limits.max_linear_mps = spec.default_max_speed_mps;
  limits.max_linear_accel_mps2 = spec.default_max_accel_mps2;
  limits.max_centripetal_accel_mps2 = spec.default_max_accel_mps2;
  return SpatialPath::FromWaypoints(wps, zones, spec.obstacles, markers, limits,
                                    spec.sample_spacing_m, spec.gates);
}

SpatialPath SpatialPath::FromTrajectory(const Trajectory& trajectory,
                                        double corridor_m,
                                        SpatialSpeedLimits hint_limits,
                                        double sample_step_m) {
  if (trajectory.empty()) {
    throw std::invalid_argument(
        "SpatialPath::FromTrajectory: empty trajectory");
  }
  if (!(std::isfinite(corridor_m) && corridor_m > 0.0)) {
    throw std::invalid_argument(
        "SpatialPath::FromTrajectory: corridor_m must be finite and positive");
  }
  ValidateLimitsAndStep(hint_limits, sample_step_m);

  // Build dense cumulative arc-length table s(t) from the trajectory's exact
  // sample() interpolation.
  const detail::TrajectoryArcLengthTable table =
      detail::SampleTrajectoryArcLength(
          trajectory, kFromTrajectoryDistStepFrac * sample_step_m,
          "SpatialPath::FromTrajectory");
  const std::span<const detail::TrajectoryArcPoint> pts = table.points;
  const double total_length_m = table.total_length_m;

  const double raw_steps = std::ceil(total_length_m / sample_step_m);
  if (!(std::isfinite(raw_steps) && raw_steps >= 1.0 &&
        raw_steps < static_cast<double>(kMaxSampleCount))) {
    throw std::invalid_argument(
        "SpatialPath::FromTrajectory: sample count exceeds supported bounds");
  }
  const auto num_steps = static_cast<std::size_t>(raw_steps);
  const double step_m = total_length_m / static_cast<double>(num_steps);

  // Resample uniformly in arc length s.
  std::vector<SpatialSample> samples(num_steps + 1);
  std::size_t cursor = 0;
  for (std::size_t k = 0; k <= num_steps; ++k) {
    const double s_m =
        (k == num_steps) ? total_length_m : static_cast<double>(k) * step_m;
    while (cursor + 2 < pts.size() && pts[cursor + 1].s_m < s_m) {
      ++cursor;
    }
    const double s0 = pts[cursor].s_m;
    const double s1 = pts[cursor + 1].s_m;
    double t = pts[cursor].t_s;
    if (s1 > s0) {
      const double alpha = std::clamp((s_m - s0) / (s1 - s0), 0.0, 1.0);
      t = pts[cursor].t_s + alpha * (pts[cursor + 1].t_s - pts[cursor].t_s);
    } else if (k == num_steps) {
      t = pts.back().t_s;
    }
    const TrajectorySample ts = trajectory.sample(t);
    SpatialSample& out = samples[k];
    out.s_m = s_m;
    out.x_m = ts.x_m;
    out.y_m = ts.y_m;
    out.heading_rad = ts.heading_rad;
    out.corridor_m = corridor_m;
    out.corridor_left_m = corridor_m;
    out.corridor_right_m = corridor_m;
    out.heading_weight_scale = 1.0;
    out.max_linear_mps = hint_limits.max_linear_mps;
    out.max_linear_accel_mps2 = hint_limits.max_linear_accel_mps2;
  }

  // Compute geometric tangents, Menger curvature, and continuous dheading/ds.
  const std::size_t n = samples.size();
  for (std::size_t k = 1; k + 1 < n; ++k) {
    const double dx = samples[k + 1].x_m - samples[k - 1].x_m;
    const double dy = samples[k + 1].y_m - samples[k - 1].y_m;
    if (std::hypot(dx, dy) > 1e-12) {
      samples[k].tangent_rad = WrapAngle(std::atan2(dy, dx));
    }
    const double ax = samples[k].x_m - samples[k - 1].x_m;
    const double ay = samples[k].y_m - samples[k - 1].y_m;
    const double bx = samples[k + 1].x_m - samples[k].x_m;
    const double by = samples[k + 1].y_m - samples[k].y_m;
    const double la = std::hypot(ax, ay);
    const double lb = std::hypot(bx, by);
    const double lc = std::hypot(dx, dy);
    const double denom = la * lb * lc;
    if (denom > 1e-15) {
      samples[k].curvature_radpm = 2.0 * (ax * by - ay * bx) / denom;
    }
    samples[k].dheading_ds =
        (samples[k + 1].heading_rad - samples[k - 1].heading_rad) /
        (2.0 * step_m);
  }
  if (n >= 2) {
    samples.front().curvature_radpm =
        (n >= 3) ? samples[1].curvature_radpm : 0.0;
    samples.back().curvature_radpm =
        (n >= 3) ? samples[n - 2].curvature_radpm : 0.0;
    const double dx0 = samples[1].x_m - samples[0].x_m;
    const double dy0 = samples[1].y_m - samples[0].y_m;
    samples.front().tangent_rad = WrapAngle(
        std::atan2(dy0, dx0) - 0.5 * samples.front().curvature_radpm * step_m);
    const double dxn = samples[n - 1].x_m - samples[n - 2].x_m;
    const double dyn = samples[n - 1].y_m - samples[n - 2].y_m;
    samples.back().tangent_rad = WrapAngle(
        std::atan2(dyn, dxn) + 0.5 * samples.back().curvature_radpm * step_m);
    samples.front().dheading_ds =
        (samples[1].heading_rad - samples[0].heading_rad) / step_m;
    samples.back().dheading_ds =
        (samples[n - 1].heading_rad - samples[n - 2].heading_rad) / step_m;
  }

  // Map timed EventMarkers to exact arc length s(t_marker).
  std::vector<SpatialEventMarker> spatial_events;
  spatial_events.reserve(trajectory.events().size());
  for (const EventMarker& ev : trajectory.events()) {
    if (ev.name.empty() || !std::isfinite(ev.t_s)) continue;
    const double s_ev = detail::LookupArcLengthAtTime(pts, ev.t_s);
    spatial_events.push_back(
        {ev.name, std::clamp(s_ev, 0.0, total_length_m), /*action=*/{}});
  }
  std::stable_sort(spatial_events.begin(), spatial_events.end(),
                   [](const SpatialEventMarker& a,
                      const SpatialEventMarker& b) { return a.s_m < b.s_m; });

  double duration_s = 0.0;
  detail::ComputeSpeedHintsAndDuration(samples, step_m, hint_limits,
                                       /*start_stop=*/false,
                                       /*interior_stops=*/{}, duration_s);

  return SpatialPath{std::move(samples),
                     std::move(spatial_events),
                     /*obstacles=*/{},
                     /*gates=*/{},
                     /*gate_traversals=*/{},
                     /*stop_arc_lengths=*/{},
                     /*stops=*/{},
                     total_length_m,
                     step_m,
                     duration_s};
}

talos::geometry::SE2<double> SpatialPath::initial_pose() const noexcept {
  return samples_.empty() ? talos::geometry::SE2<double>::Identity()
                          : samples_.front().pose();
}

talos::geometry::SE2<double> SpatialPath::final_pose() const noexcept {
  return samples_.empty() ? talos::geometry::SE2<double>::Identity()
                          : samples_.back().pose();
}

SpatialSample SpatialPath::sample(double s_m) const noexcept {
  if (samples_.empty()) return {};
  if (!(s_m > 0.0)) return samples_.front();
  if (s_m >= total_length_m_) return samples_.back();
  const double scaled = s_m / step_m_;
  const auto idx = std::min<std::size_t>(static_cast<std::size_t>(scaled),
                                         samples_.size() - 2);
  const SpatialSample& a = samples_[idx];
  const SpatialSample& b = samples_[idx + 1];
  const double alpha = std::clamp((s_m - a.s_m) / step_m_, 0.0, 1.0);
  const double one_minus = 1.0 - alpha;

  SpatialSample out;
  out.s_m = s_m;
  out.x_m = one_minus * a.x_m + alpha * b.x_m;
  out.y_m = one_minus * a.y_m + alpha * b.y_m;
  out.heading_rad = one_minus * a.heading_rad + alpha * b.heading_rad;
  out.dheading_ds = one_minus * a.dheading_ds + alpha * b.dheading_ds;
  out.tangent_rad = WrapAngle(a.tangent_rad +
                              alpha * WrapAngle(b.tangent_rad - a.tangent_rad));
  out.curvature_radpm =
      one_minus * a.curvature_radpm + alpha * b.curvature_radpm;
  out.corridor_m = one_minus * a.corridor_m + alpha * b.corridor_m;
  out.corridor_left_m =
      one_minus * a.corridor_left_m + alpha * b.corridor_left_m;
  out.corridor_right_m =
      one_minus * a.corridor_right_m + alpha * b.corridor_right_m;
  out.heading_weight_scale =
      one_minus * a.heading_weight_scale + alpha * b.heading_weight_scale;
  out.max_linear_mps = one_minus * a.max_linear_mps + alpha * b.max_linear_mps;
  out.max_linear_accel_mps2 =
      one_minus * a.max_linear_accel_mps2 + alpha * b.max_linear_accel_mps2;
  out.speed_hint_mps = one_minus * a.speed_hint_mps + alpha * b.speed_hint_mps;
  return out;
}

double SpatialPath::project(double x_m, double y_m, double s_hint_m,
                            double backward_window_m,
                            double forward_window_m) const noexcept {
  if (samples_.empty()) return 0.0;
  const double hint = std::isfinite(s_hint_m)
                          ? std::clamp(s_hint_m, 0.0, total_length_m_)
                          : 0.0;
  if (!(std::isfinite(x_m) && std::isfinite(y_m))) return hint;

  const double back =
      std::isfinite(backward_window_m) ? std::max(0.0, backward_window_m) : 0.0;
  const double fwd =
      std::isfinite(forward_window_m) ? std::max(0.0, forward_window_m) : 0.0;
  const double s_lo = std::max(0.0, hint - back);
  const double s_hi = std::min(total_length_m_, hint + fwd);
  if (!(s_hi > s_lo)) return s_lo;

  const auto i_lo = static_cast<std::size_t>(std::floor(s_lo / step_m_));
  const auto i_hi = std::min<std::size_t>(
      samples_.size() - 1, static_cast<std::size_t>(std::ceil(s_hi / step_m_)));

  // Continuous piecewise-segment coarse search inside [s_lo, s_hi] with a
  // minuscule progress-proximity tie-breaker. Projecting onto each continuous
  // segment [samples_[i], samples_[i+1]] eliminates discrete grid-rounding
  // bias so overlapping legs of self-intersecting paths (out-and-back,
  // figure-8) have identical distance to machine precision and never jump
  // across branches.
  constexpr double kCoarseTieEps = 1e-6;
  double best_s = std::clamp(samples_[i_lo].s_m, s_lo, s_hi);
  double best_cost =
      SquaredDistWithTieBreak(*this, best_s, x_m, y_m, hint, kCoarseTieEps);
  const std::size_t seg_end =
      (i_hi < samples_.size() - 1) ? i_hi : (samples_.size() - 1);
  for (std::size_t i = i_lo; i < seg_end; ++i) {
    const SpatialSample& sa = samples_[i];
    const SpatialSample& sb = samples_[i + 1];
    const double seg_dx = sb.x_m - sa.x_m;
    const double seg_dy = sb.y_m - sa.y_m;
    const double seg_len2 = seg_dx * seg_dx + seg_dy * seg_dy;
    double frac = 0.0;
    if (seg_len2 > 1e-18) {
      frac = std::clamp(
          ((x_m - sa.x_m) * seg_dx + (y_m - sa.y_m) * seg_dy) / seg_len2, 0.0,
          1.0);
    }
    const double s_cand = std::clamp(sa.s_m + frac * step_m_, s_lo, s_hi);
    const double cost =
        SquaredDistWithTieBreak(*this, s_cand, x_m, y_m, hint, kCoarseTieEps);
    if (cost < best_cost) {
      best_cost = cost;
      best_s = s_cand;
    }
  }
  {
    const double s_last = std::clamp(samples_[i_hi].s_m, s_lo, s_hi);
    const double cost =
        SquaredDistWithTieBreak(*this, s_last, x_m, y_m, hint, kCoarseTieEps);
    if (cost < best_cost) {
      best_s = s_last;
    }
  }

  // Golden-section refinement on [best_s - step_m_, best_s + step_m_] clamped
  // to [s_lo, s_hi]. 20 iterations shrink 2*step_m_ by ~6.6e-5 (sub-0.01 mm).
  constexpr double kInvPhi = 0.6180339887498948482;
  constexpr double kFineTieEps = 1e-11;
  double a = std::max(s_lo, best_s - step_m_);
  double b = std::min(s_hi, best_s + step_m_);
  double c = b - kInvPhi * (b - a);
  double d = a + kInvPhi * (b - a);
  double fc = SquaredDistWithTieBreak(*this, c, x_m, y_m, hint, kFineTieEps);
  double fd = SquaredDistWithTieBreak(*this, d, x_m, y_m, hint, kFineTieEps);
  for (int iter = 0; iter < 20; ++iter) {
    if (fc < fd) {
      b = d;
      d = c;
      fd = fc;
      c = b - kInvPhi * (b - a);
      fc = SquaredDistWithTieBreak(*this, c, x_m, y_m, hint, kFineTieEps);
    } else {
      a = c;
      c = d;
      fc = fd;
      d = a + kInvPhi * (b - a);
      fd = SquaredDistWithTieBreak(*this, d, x_m, y_m, hint, kFineTieEps);
    }
  }
  const double s_mid = 0.5 * (a + b);
  const double fm =
      SquaredDistWithTieBreak(*this, s_mid, x_m, y_m, hint, kFineTieEps);
  // Also check bracket endpoints a and b in case the optimum sits on a bound.
  const double fa =
      SquaredDistWithTieBreak(*this, a, x_m, y_m, hint, kFineTieEps);
  const double fb =
      SquaredDistWithTieBreak(*this, b, x_m, y_m, hint, kFineTieEps);
  double result = s_mid;
  double best_f = fm;
  if (fa < best_f) {
    best_f = fa;
    result = a;
  }
  if (fb < best_f) {
    result = b;
  }
  return std::clamp(result, s_lo, s_hi);
}

SpatialPath SpatialPath::flipped(AllianceFlip flip,
                                 const FieldDimensions& field) const {
  if (!IsValidFieldDimensions(field)) {
    throw std::invalid_argument(
        "SpatialPath::flipped: field dimensions must be finite and positive");
  }
  if (!IsValidAllianceFlip(flip)) {
    throw std::invalid_argument(
        "SpatialPath::flipped: invalid AllianceFlip value");
  }
  if (samples_.empty()) return {};

  std::vector<SpatialSample> out_samples = samples_;
  for (SpatialSample& s : out_samples) {
    FlipPointUnchecked(s.x_m, s.y_m, flip, field);
    s.heading_rad = FlipHeadingUnwrapped(s.heading_rad, flip);
    s.tangent_rad = WrapAngle(FlipHeadingUnwrapped(s.tangent_rad, flip));
    if (flip == AllianceFlip::kMirror) {
      s.dheading_ds = -s.dheading_ds;
      s.curvature_radpm = -s.curvature_radpm;
      std::swap(s.corridor_left_m, s.corridor_right_m);
    }
  }

  std::vector<SpatialObstacle> out_obstacles = obstacles_;
  for (SpatialObstacle& obs : out_obstacles) {
    FlipPointUnchecked(obs.x_m, obs.y_m, flip, field);
  }

  std::vector<SpatialGate> out_gates = gates_;
  for (SpatialGate& gate : out_gates) {
    FlipPointUnchecked(gate.entry_x_m, gate.entry_y_m, flip, field);
    FlipPointUnchecked(gate.exit_x_m, gate.exit_y_m, flip, field);
    if (flip == AllianceFlip::kMirror) {
      std::swap(gate.corridor_left_m, gate.corridor_right_m);
    }
    for (double& heading_rad : gate.allowed_headings_rad) {
      heading_rad = WrapAngle(FlipHeadingUnwrapped(heading_rad, flip));
    }
  }

  std::vector<SpatialGateTraversal> out_traversals = gate_traversals_;
  for (SpatialGateTraversal& tr : out_traversals) {
    tr.selected_heading_rad =
        FlipHeadingUnwrapped(tr.selected_heading_rad, flip);
  }

  return SpatialPath{std::move(out_samples),
                     events_,
                     std::move(out_obstacles),
                     std::move(out_gates),
                     std::move(out_traversals),
                     stop_arc_lengths_,
                     stops_,
                     total_length_m_,
                     step_m_,
                     estimated_duration_s_};
}

}  // namespace frc::trajectory
