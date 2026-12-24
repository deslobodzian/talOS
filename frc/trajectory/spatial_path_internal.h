#pragma once

// Internal spline-fitting, trajectory arc-length sampling, and speed-hint
// helpers shared between `spatial_path.cc`, `spatial_path_spline.cc`,
// `spatial_path_convert.cc`, and `spatial_path_json.cc`. Not part of the
// public `//frc/trajectory` header surface.

#include <cstddef>
#include <span>
#include <string_view>
#include <vector>

#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/trajectory.h"

namespace frc::trajectory::detail {

// Tolerance when validating zone/marker arc lengths against total length.
// Accommodates 6-decimal waypoint rounding during canonical JSON round-trips.
inline constexpr double kLengthEps_m = 1e-4;

// Minimum non-zero chord or tangent length.
inline constexpr double kMinChord_m = 1e-6;

// Schema scalar bounds shared between JSON parsing and trajectory conversion
// so serialized specs never underflow trimmed `%.6f` formatting or overflow.
inline constexpr double kMinPositiveSpecValue = 1e-5;
inline constexpr double kMaxSpecScalarValue = 1e6;

// Adaptive trajectory arc-length sampling bounds shared by
// `SpatialPath::FromTrajectory` and `SpatialPathSpecFromTrajectory`.
inline constexpr std::size_t kDenseReserveFactor = 8U;
inline constexpr double kDenseTimeStep_s = 0.01;
inline constexpr double kMaxSubStepsPerInterval = 200.0;
inline constexpr double kMinDtEps_s = 1e-6;

struct Vec2 {
  double x = 0;
  double y = 0;
};

struct TrajectoryArcPoint {
  double t_s = 0.0;
  double s_m = 0.0;
  double x_m = 0.0;
  double y_m = 0.0;
  double heading_rad = 0.0;
  double speed_mps = 0.0;
};

struct TrajectoryArcLengthTable {
  std::vector<TrajectoryArcPoint> points;
  // Index in `points` matching each raw sample in `trajectory.samples()`.
  std::vector<std::size_t> raw_to_dense;
  double total_length_m = 0.0;
  double peak_speed_mps = 0.0;
  double peak_accel_mps2 = 0.0;
};

// Adaptively samples `trajectory` into a dense cumulative arc-length table
// `s(t)` with distance spacing <= `dist_step_m` and time spacing <=
// `kDenseTimeStep_s` (bounded by `kMaxSubStepsPerInterval` per raw interval).
// Enforces finiteness, `|x|, |y| <= kMaxCoordinate_m`, and total arc length >=
// `kMinChord_m`, throwing `std::invalid_argument` prefixed with `caller`.
TrajectoryArcLengthTable SampleTrajectoryArcLength(const Trajectory& trajectory,
                                                   double dist_step_m,
                                                   std::string_view caller);

// Linearly interpolates cumulative arc length `s(t_s)` from `points`
// (sorted by non-decreasing `t_s`), clamping outside
// `[points.front().t_s, points.back().t_s]` to `[0, points.back().s_m]`.
double LookupArcLengthAtTime(std::span<const TrajectoryArcPoint> points,
                             double t_s) noexcept;

struct HermiteSegment {
  Vec2 p0;
  Vec2 p1;
  Vec2 m0;
  Vec2 m1;
  double chord_m = 0;
  double length_m = 0;
  std::vector<double> cum_s;  // size = sub_steps + 1, cum_s[0] = 0, back = len
};

struct BuiltSpline {
  std::vector<HermiteSegment> segments;
  std::vector<double> wp_s;  // cumulative arc length at each waypoint
  double total_length_m = 0;
};

Vec2 EvalPos(const HermiteSegment& seg, double u);
Vec2 EvalDeriv1(const HermiteSegment& seg, double u);
Vec2 EvalDeriv2(const HermiteSegment& seg, double u);

// Inverts s(u) = target_s on `seg` to < 1e-12 m.
double InvertArcLength(const HermiteSegment& seg, double target_s);

void ValidateWaypoints(std::span<const SpatialWaypoint> waypoints);

// Returns true iff `action` is empty, a valid routine identifier, or a valid
// `start`, `stop`, or `do` routine step string.
bool IsValidSpatialEventAction(std::string_view action);

// Fits cubic Hermite segments using centripetal Catmull-Rom unit tangents
// (angle bisector of unit chords), honoring explicit `tangent_rad` and
// splitting tangents cleanly at `stop = true` waypoints without an explicit
// tangent or 180-degree hairpin reversals.
BuiltSpline FitSpline(std::span<const SpatialWaypoint> waypoints);

void ComputeSpeedHintsAndDuration(std::vector<SpatialSample>& samples,
                                  double step_m,
                                  const SpatialSpeedLimits& limits,
                                  bool start_stop,
                                  std::span<const double> interior_stops,
                                  double& out_duration_s);

void ValidateSpatialGates(std::span<const SpatialGate> gates);

std::vector<SpatialGateTraversal> ApplySpatialGates(
    std::vector<SpatialSample>& samples, std::span<const SpatialGate> gates);

}  // namespace frc::trajectory::detail
