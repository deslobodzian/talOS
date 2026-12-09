#pragma once

// Internal spline-fitting and speed-hint helpers shared between
// `spatial_path.cc`, `spatial_path_spline.cc`, and `spatial_path_json.cc`.
// Not part of the public `//frc/trajectory` header surface.

#include <span>
#include <string_view>
#include <vector>

#include "frc/trajectory/spatial_path.h"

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

struct Vec2 {
  double x = 0;
  double y = 0;
};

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

}  // namespace frc::trajectory::detail
