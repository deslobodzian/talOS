#pragma once

// Position-based (arc-length s) holonomic spatial paths (README.md).
// Field frame: x toward the Blue wall, y left, headings CCW+ in radians, all
// SI. Construction (FromWaypoints, FromSpec, FromTrajectory, ParseSpatialPath,
// ParseSpatialPathSpec, LoadSpatialPathFile, flipped) allocates and belongs in
// a node's constructor or mode transition; per-tick calls (sample, project,
// SpatialEventCursor::advance) are bounded O(1) and allocate nothing.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "frc/trajectory/choreo.h"
#include "frc/trajectory/spatial_gate.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/geometry/se2.h"

namespace frc::trajectory {

// Supported `.path.json` schema version.
// Version 2 is version 1 in WPILib's centre-origin field frame (+X toward the
// Blue wall). Version 1 drew from the Blue corner and is
// refused: read as version 2 it would drive half a field away.
inline constexpr int kSpatialPathSchemaVersion = 2;

// Minimum arc-length sample spacing (m): 5 mm bounds SpatialPath::project()'s
// default 2.0 m local window to at most 400 segments, enforcing true O(1)
// per-tick runtime (REQ-RT-07).
inline constexpr double kMinSampleSpacing_m = 0.005;

// One control point of a spatial path, in the field frame.
struct SpatialWaypoint {
  double x_m = 0;
  double y_m = 0;
  double yaw_rad = 0;
  double corridor_m = 0.25;
  std::optional<double> tangent_rad;
  bool stop = false;
  // Optional positive Hermite handle scale (default 1.0 when unset).
  std::optional<double> tangent_strength;
  // Optional dwell duration (s) while stopped; finite, >= 0, and must be 0
  // when `stop` is false.
  double stop_dwell_s = 0.0;
};

// Arc-length interval tightening speed, acceleration, or corridor bounds.
struct SpatialZone {
  double s_start_m = 0;
  double s_end_m = 0;
  std::optional<double> max_linear_mps;
  std::optional<double> max_linear_accel_mps2;
  std::optional<double> corridor_m;
};

// Circular keep-out obstacle in the field frame.
struct SpatialObstacle {
  double x_m = 0;
  double y_m = 0;
  double radius_m = 0;
  std::string name;
};

// Named trigger along a spatial path, at arc length `s_m` from the start.
struct SpatialEventMarker {
  std::string name;
  double s_m = 0;
  // Optional routine identifier or `start`/`stop`/`do` step string (empty when
  // no action is bound).
  std::string action;
};

// Stop waypoint along a spatial path, at arc length `s_m` with optional dwell.
struct SpatialStop {
  double s_m = 0.0;
  double dwell_s = 0.0;
};

// Optional live-stamp provenance recorded when authoring a waypoint from robot
// pose telemetry.
struct WaypointProvenance {
  std::string source;
  std::string timestamp_iso;
  double pose_std_m = 0.0;
};

// Authored waypoint inside a canonical v1 `.path.json` specification.
struct SpatialWaypointSpec {
  double x_m = 0.0;
  double y_m = 0.0;
  double yaw_rad = 0.0;
  std::optional<double> corridor_m;
  std::optional<double> tangent_rad;
  std::optional<double> tangent_strength;
  bool stop = false;
  std::optional<double> stop_dwell_s;
  std::optional<WaypointProvenance> provenance;
};

// Authored speed/corridor zone inside a canonical v1 `.path.json` spec.
struct SpatialZoneSpec {
  std::string name;
  double s_start_m = 0.0;
  double s_end_m = 0.0;
  std::optional<double> max_linear_mps;
  std::optional<double> max_linear_accel_mps2;
  std::optional<double> corridor_m;
};

// Authored spatial event marker inside a canonical v1 `.path.json` spec.
struct SpatialEventSpec {
  std::string name;
  double s_m = 0.0;
  std::string action;
};

// Editable, canonical v1 `.path.json` specification.
struct SpatialPathSpec {
  std::string name;
  double sample_spacing_m = 0.02;
  double default_corridor_m = 0.25;
  double default_max_speed_mps = 4.0;
  double default_max_accel_mps2 = 4.0;
  std::vector<SpatialWaypointSpec> waypoints;
  std::vector<SpatialZoneSpec> zones;
  std::vector<SpatialObstacle> obstacles;
  std::vector<SpatialEventSpec> events;
  std::vector<SpatialGateSpec> gates;
};

// Lowers every speed and acceleration limit in `spec` to at most these, the
// robot's own limits. A path followed under them takes at least the capped
// spec's time, so previews must time the capped spec, not the authored one.
SpatialPathSpec CapSpatialPathSpec(SpatialPathSpec spec, double max_linear_mps,
                                   double max_linear_accel_mps2);

// Geometry, local constraints, and warm-start speed hint at arc length `s_m`.
struct SpatialSample {
  double s_m = 0;
  double x_m = 0;
  double y_m = 0;
  double heading_rad = 0;
  double dheading_ds = 0;
  double tangent_rad = 0;
  double curvature_radpm = 0;
  double corridor_m = 0.25;
  double corridor_left_m = 0.25;
  double corridor_right_m = 0.25;
  double heading_weight_scale = 1.0;
  double max_linear_mps = 0;
  double max_linear_accel_mps2 = 0;
  double speed_hint_mps = 0;

  talos::geometry::SE2<double> pose() const noexcept;
};

// Limits used by the 1D forward-backward pass that populates `speed_hint_mps`
// (and the default per-sample speed/accel caps before zones tighten them).
struct SpatialSpeedLimits {
  double max_linear_mps = 4.0;
  double max_linear_accel_mps2 = 4.0;
  double max_centripetal_accel_mps2 = 4.0;
};

class SpatialPath {
 public:
  // Empty path: empty() is true, total_length_m() is 0, sample() returns {}.
  SpatialPath() = default;

  // Fits a smooth cubic Hermite / centripetal Catmull-Rom spline through
  // `waypoints` (respecting explicit `tangent_rad`, `tangent_strength`, and
  // splitting tangent continuity at `stop = true` waypoints without an
  // explicit tangent), resamples uniformly in arc length at <=
  // `sample_step_m`, unwraps headings smoothly, applies `zones`, and computes
  // `speed_hint_mps` via a 1D forward-backward curvature/acceleration pass
  // stopping at `stop = true` waypoints and always at the final waypoint.
  // Throws std::invalid_argument on invalid inputs.
  static SpatialPath FromWaypoints(
      std::span<const SpatialWaypoint> waypoints,
      std::span<const SpatialZone> zones = {},
      std::span<const SpatialObstacle> obstacles = {},
      std::span<const SpatialEventMarker> markers = {},
      SpatialSpeedLimits hint_limits = {}, double sample_step_m = 0.02,
      std::span<const SpatialGate> gates = {});

  // Builds a SpatialPath directly from a validated `SpatialPathSpec`.
  // Throws std::invalid_argument on invalid fields.
  static SpatialPath FromSpec(const SpatialPathSpec& spec);

  // Extracts arc-length geometry (x(s), y(s), heading(s)) from a time-indexed
  // `Trajectory` and maps its timed `EventMarker`s to exact arc lengths.
  // Throws std::invalid_argument if `trajectory` is empty, has zero arc
  // length, or any limit/parameter is invalid.
  static SpatialPath FromTrajectory(const Trajectory& trajectory,
                                    double corridor_m = 0.25,
                                    SpatialSpeedLimits hint_limits = {},
                                    double sample_step_m = 0.02);

  bool empty() const noexcept { return samples_.empty(); }
  // Monotonic non-zero generation identifier assigned on every non-empty
  // construction (FromWaypoints, FromSpec, FromTrajectory, flipped); 0 for an
  // empty path. Allows controllers to detect in-place path replacement or
  // alliance flips regardless of buffer address reuse.
  std::uint64_t id() const noexcept { return id_; }
  double total_length_m() const noexcept { return total_length_m_; }

  // Integral of ds / max(speed_hint_mps, v_min) over [0, total_length_m()] plus
  // configured stop dwells. Finite and positive for any non-empty path; 0 for
  // an empty path.
  double estimated_duration_s() const noexcept { return estimated_duration_s_; }

  talos::geometry::SE2<double> initial_pose() const noexcept;
  talos::geometry::SE2<double> final_pose() const noexcept;

  // Uniform-grid O(1) lookup + interpolation clamped to [0, total_length_m()].
  // Returns default SpatialSample if empty; NaN clamps to s = 0. 0 allocations.
  SpatialSample sample(double s_m) const noexcept;

  // Monotone local projection onto the path within
  // [max(0, s_hint_m - backward_window_m), min(L, s_hint_m + forward_window_m)]
  // followed by golden-section refinement (< 0.5 mm). Bounded O(1),
  // 0 allocations. Never jumps across branches of self-intersecting paths.
  double project(double x_m, double y_m, double s_hint_m,
                 double backward_window_m = 0.5,
                 double forward_window_m = 1.5) const noexcept;

  // Spatial event markers sorted in non-decreasing `s_m` order.
  std::span<const SpatialEventMarker> events() const noexcept {
    return events_;
  }
  std::span<const SpatialObstacle> obstacles() const noexcept {
    return obstacles_;
  }
  std::span<const SpatialGate> gates() const noexcept { return gates_; }
  std::span<const SpatialGateTraversal> gate_traversals() const noexcept {
    return gate_traversals_;
  }
  std::span<const SpatialSample> samples() const noexcept { return samples_; }
  // Arc lengths of interior `stop = true` waypoints (strictly inside (0, L)),
  // sorted ascending.
  std::span<const double> stop_arc_lengths() const noexcept {
    return stop_arc_lengths_;
  }
  // All `stop = true` waypoints (including start/end when marked `stop`),
  // sorted ascending by `s_m`, preserving each waypoint's `stop_dwell_s`.
  std::span<const SpatialStop> stops() const noexcept { return stops_; }

  // Returns the path transformed for the opposite alliance under `flip` and
  // `field` (poses, tangents, headings, curvatures, and obstacles flipped; arc
  // lengths and spatial markers preserved). `kMirror` negates curvature and
  // dheading_ds; `kRotate` preserves both. Allocates; throws
  // std::invalid_argument on non-positive or non-finite field dimensions.
  SpatialPath flipped(AllianceFlip flip, const FieldDimensions& field) const;

 private:
  SpatialPath(std::vector<SpatialSample> samples,
              std::vector<SpatialEventMarker> events,
              std::vector<SpatialObstacle> obstacles,
              std::vector<SpatialGate> gates,
              std::vector<SpatialGateTraversal> gate_traversals,
              std::vector<double> stop_arc_lengths,
              std::vector<SpatialStop> stops, double total_length_m,
              double step_m, double estimated_duration_s);

  std::vector<SpatialSample> samples_;
  std::vector<SpatialEventMarker> events_;
  std::vector<SpatialObstacle> obstacles_;
  std::vector<SpatialGate> gates_;
  std::vector<SpatialGateTraversal> gate_traversals_;
  std::vector<double> stop_arc_lengths_;
  std::vector<SpatialStop> stops_;
  double total_length_m_ = 0;
  double step_m_ = 0;
  double estimated_duration_s_ = 0;
  std::uint64_t id_ = 0;
};

// Fires each SpatialEventMarker of a SpatialPath at most once, in s_m order,
// as arc-length progress `s_m` advances (including markers at s_m == 0.0 on
// the first tick). Holds a non-owning span into the SpatialPath passed to the
// constructor or reset(), so that path must outlive the cursor's use.
// 0 allocations.
class SpatialEventCursor {
 public:
  SpatialEventCursor() = default;
  explicit SpatialEventCursor(const SpatialPath& path) noexcept
      : events_(path.events()) {}

  void reset(const SpatialPath& path) noexcept {
    events_ = path.events();
    next_ = 0;
  }

  template <class Fn>
  void advance(double s_m, Fn&& on_event) {
    if (std::isnan(s_m)) return;
    while (next_ < events_.size() && events_[next_].s_m <= s_m) {
      on_event(events_[next_]);
      ++next_;
    }
  }

 private:
  std::span<const SpatialEventMarker> events_;
  std::size_t next_ = 0;
};

// Result of ParseSpatialPath / LoadSpatialPathFile: a valid SpatialPath on
// success, or an empty path and bounded error message on failure.
struct SpatialPathLoadResult {
  SpatialPath path;
  std::string error;

  bool ok() const { return error.empty(); }
  explicit operator bool() const { return ok(); }
};

// Result of ParseSpatialPathSpec: a validated SpatialPathSpec on success, or
// an error message on failure.
struct SpatialPathSpecLoadResult {
  SpatialPathSpec spec;
  std::string error;

  bool ok() const { return error.empty(); }
  explicit operator bool() const { return ok(); }
};

// Parses a version-1 spatial path JSON document into a validated
// `SpatialPathSpec`. `source` names it in errors. Never throws; error length
// after "<source>: " is capped at 200 bytes.
SpatialPathSpecLoadResult ParseSpatialPathSpec(
    std::string_view json, std::string_view source = "<memory>");

// Serializes a `SpatialPathSpec` into deterministic, canonical v1 `.path.json`
// with fixed key ordering, trimmed `%.6f` numeric formatting, and one item per
// line so single-waypoint edits produce minimal 1-line git diffs. Throws
// std::invalid_argument on non-finite values.
std::string SerializeSpatialPathSpec(const SpatialPathSpec& spec);

// Parses a version-1 spatial path JSON document directly into a `SpatialPath`.
// Never throws; error length after "<source>: " is capped at 200 bytes.
SpatialPathLoadResult ParseSpatialPath(std::string_view json,
                                       std::string_view source);

// Reads and parses a `.path.json` file. Never throws.
SpatialPathLoadResult LoadSpatialPathFile(const std::filesystem::path& path);

// Converts a time-indexed `Trajectory` (e.g. from Choreo `.traj`) into an
// editable canonical v1 `SpatialPathSpec`, preserving start, end, splits as
// `stop = true`, high-curvature/heading turns, bounded spacing, peak
// speed/accel defaults, and timed `EventMarker`s mapped to arc length. Throws
// std::invalid_argument if `trajectory` is empty, has zero arc length, or any
// parameter is invalid.
SpatialPathSpec SpatialPathSpecFromTrajectory(
    const Trajectory& trajectory, std::string_view name,
    double max_waypoint_spacing_m = 1.0, double corridor_m = 0.25);

}  // namespace frc::trajectory
