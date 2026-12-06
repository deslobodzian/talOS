#include "talOS/trajectory/spatial_path.h"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <nlohmann/json.hpp>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

#include "talOS/geometry/se2.h"
#include "talOS/trajectory/choreo.h"
#include "talOS/trajectory/trajectory.h"

namespace talos::trajectory {
namespace {

using Json = nlohmann::json;

// Minimum speed floor used in `estimated_duration_s()` so a path with zero
// endpoint/stop speed produces a finite, meaningful time estimate.
constexpr double kDurationMinSpeed_mps = 0.25;

// Guard against absurdly fine sample steps exhausting memory.
constexpr std::size_t kMaxSampleCount = 500000;

// Tolerance when validating zone/marker arc lengths against total length.
// Accommodates 6-decimal waypoint rounding during canonical JSON round-trips.
constexpr double kLengthEps_m = 1e-4;

// Bounds enforced by ParseSpatialPathSpec so every parsed spec serializes
// cleanly with trimmed `%.6f` formatting without underflowing positive fields
// to 0 or overflowing the formatting buffer.
constexpr double kMinPositiveSpecValue = 1e-5;
constexpr double kMaxSpecScalarValue = 1e6;

// Maximum JSON container nesting depth accepted by DuplicateKeyChecker.
constexpr std::size_t kMaxJsonNestingDepth = 64;

// Minimum non-zero chord or tangent length.
constexpr double kMinChord_m = 1e-6;

std::uint64_t NextSpatialPathId() noexcept {
  static std::atomic<std::uint64_t> next_id{1};
  return next_id.fetch_add(1, std::memory_order_relaxed);
}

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

// Inverts s(u) = target_s on seg to < 1e-12 m.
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

struct BuiltSpline {
  std::vector<HermiteSegment> segments;
  std::vector<double> wp_s;  // cumulative arc length at each waypoint
  double total_length_m = 0;
};

// Fits cubic Hermite segments using centripetal Catmull-Rom unit tangents
// (angle bisector of unit chords), honoring explicit `tangent_rad` and
// splitting tangents cleanly at `stop = true` waypoints without an explicit
// tangent or 180-degree hairpin reversals.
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

// ---- JSON parsing helpers (matching choreo.cc safety practices) ----

class FormatError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

FormatError FieldError(std::string_view where, const char* key,
                       std::string_view problem) {
  std::string message{where};
  message.append(".").append(key).append(": ").append(problem);
  return FormatError(message);
}

const Json& Member(const Json& object, const char* key,
                   std::string_view where) {
  const auto it = object.find(key);
  if (it == object.end()) {
    std::string message{where};
    message.append(": missing \"").append(key).append("\"");
    throw FormatError(message);
  }
  return *it;
}

const Json& Array(const Json& object, const char* key, std::string_view where) {
  const Json& value = Member(object, key, where);
  if (!value.is_array()) throw FieldError(where, key, "expected an array");
  return value;
}

double FiniteNumber(const Json& object, const char* key,
                    std::string_view where) {
  const Json& value = Member(object, key, where);
  if (!value.is_number()) throw FieldError(where, key, "expected a number");
  const double v = value.get<double>();
  if (!std::isfinite(v)) throw FieldError(where, key, "must be finite");
  return v;
}

std::optional<double> OptionalFiniteNumber(const Json& object, const char* key,
                                           std::string_view where) {
  const auto it = object.find(key);
  if (it == object.end()) return std::nullopt;
  if (!it->is_number()) throw FieldError(where, key, "expected a number");
  const double v = it->get<double>();
  if (!std::isfinite(v)) throw FieldError(where, key, "must be finite");
  return v;
}

void RejectUnknownKeys(const Json& object,
                       std::initializer_list<std::string_view> allowed,
                       std::string_view where) {
  for (auto it = object.begin(); it != object.end(); ++it) {
    bool found = false;
    for (const std::string_view key : allowed) {
      if (it.key() == key) {
        found = true;
        break;
      }
    }
    if (!found) {
      constexpr std::size_t kMaxEcho = 64;
      const std::string& k = it.key();
      std::string msg{where};
      msg.append(": unknown key \"").append(k.substr(0, kMaxEcho));
      if (k.size() > kMaxEcho) msg.append("...");
      msg.append("\"");
      throw FormatError(msg);
    }
  }
}

void CheckSpatialVersion(const Json& root) {
  const Json& version = Member(root, "version", "file");
  if (!version.is_number_integer()) {
    throw FormatError(
        std::string("\"version\" must be an integer, not ") +
        (version.is_number() ? "a fraction" : version.type_name()) +
        " (supported: " + std::to_string(kSpatialPathSchemaVersion) + ")");
  }
  if (version.is_number_unsigned()) {
    const auto v = version.get<std::uint64_t>();
    if (v != static_cast<std::uint64_t>(kSpatialPathSchemaVersion)) {
      throw FormatError(
          "unsupported spatial path version " + std::to_string(v) +
          " (supported: " + std::to_string(kSpatialPathSchemaVersion) + ")");
    }
    return;
  }
  const auto v = version.get<std::int64_t>();
  if (v != kSpatialPathSchemaVersion) {
    throw FormatError(
        "unsupported spatial path version " + std::to_string(v) +
        " (supported: " + std::to_string(kSpatialPathSchemaVersion) + ")");
  }
}

constexpr std::size_t kMaxProblemBytes = 200;

void ValidateSpecPositive(double v, std::string_view where, const char* key) {
  if (!(v >= kMinPositiveSpecValue && v <= kMaxSpecScalarValue)) {
    throw FieldError(where, key, "must be in [1e-5, 1e6]");
  }
}

void ValidateSpecNonNegative(double v, std::string_view where,
                             const char* key) {
  if (!(v >= 0.0 && v <= kMaxSpecScalarValue)) {
    throw FieldError(where, key, "must be in [0, 1e6]");
  }
}

void ValidateSpecAngle(double v, std::string_view where, const char* key) {
  if (!(std::abs(v) <= kMaxSpecScalarValue)) {
    throw FieldError(where, key, "must be in [-1e6, 1e6]");
  }
}

std::string FormatFixed6Trimmed(double v, const char* what) {
  if (!std::isfinite(v)) {
    throw std::invalid_argument(std::string("SerializeSpatialPathSpec: ") +
                                what + " must be finite");
  }
  if (std::abs(v) < 5e-7) v = 0.0;
  char buf[64];
  const int n = std::snprintf(buf, sizeof(buf), "%.6f", v);
  if (n <= 0 || static_cast<std::size_t>(n) >= sizeof(buf)) {
    throw std::invalid_argument(std::string("SerializeSpatialPathSpec: ") +
                                what + " formatting overflow");
  }
  std::string s(buf, static_cast<std::size_t>(n));
  if (const auto dot = s.find('.'); dot != std::string::npos) {
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
  }
  if (s == "-0") s = "0";
  return s;
}

std::string QuoteJsonString(const std::string& s) { return Json(s).dump(); }

SpatialPathSpecLoadResult FailSpec(std::string_view source,
                                   std::string_view problem) {
  constexpr std::string_view kCut = "...";
  SpatialPathSpecLoadResult result;
  result.error.append(source).append(": ");
  if (problem.size() <= kMaxProblemBytes) {
    result.error.append(problem);
  } else {
    result.error.append(problem.substr(0, kMaxProblemBytes - kCut.size()))
        .append(kCut);
  }
  return result;
}

SpatialPathLoadResult Fail(std::string_view source, std::string_view problem) {
  constexpr std::string_view kCut = "...";
  SpatialPathLoadResult result;
  result.error.append(source).append(": ");
  if (problem.size() <= kMaxProblemBytes) {
    result.error.append(problem);
  } else {
    result.error.append(problem.substr(0, kMaxProblemBytes - kCut.size()))
        .append(kCut);
  }
  return result;
}

std::string ParseReason(const Json::exception& ex) {
  constexpr int kNumberOverflow = 406;
  if (ex.id == kNumberOverflow) return "number overflow";
  std::string_view what = ex.what();
  if (const auto end = what.find("] "); end != std::string_view::npos) {
    what.remove_prefix(end + 2);
  }
  if (what.starts_with("parse error")) {
    if (const auto end = what.find(": "); end != std::string_view::npos) {
      what.remove_prefix(end + 2);
    }
  }
  return std::string{what.substr(0, what.find("; last read"))};
}

class ErrorLocator final : public nlohmann::json_sax<Json> {
 public:
  bool null() override { return true; }
  bool boolean(bool /*val*/) override { return true; }
  bool number_integer(number_integer_t /*val*/) override { return true; }
  bool number_unsigned(number_unsigned_t /*val*/) override { return true; }
  bool number_float(number_float_t /*val*/, const string_t& /*s*/) override {
    return true;
  }
  bool string(string_t& /*val*/) override { return true; }
  bool binary(binary_t& /*val*/) override { return true; }
  bool start_object(std::size_t /*elements*/) override { return true; }
  bool key(string_t& /*val*/) override { return true; }
  bool end_object() override { return true; }
  bool start_array(std::size_t /*elements*/) override { return true; }
  bool end_array() override { return true; }
  bool parse_error(std::size_t position, const std::string& /*last_token*/,
                   const Json::exception& ex) override {
    byte_ = position;
    reason_ = ParseReason(ex);
    return false;
  }

  std::size_t byte() const { return byte_; }
  const std::string& reason() const { return reason_; }

 private:
  std::size_t byte_ = 0;
  std::string reason_ = "unknown parse error";
};

class DuplicateKeyChecker final : public nlohmann::json_sax<Json> {
 public:
  bool null() override { return true; }
  bool boolean(bool /*val*/) override { return true; }
  bool number_integer(number_integer_t /*val*/) override { return true; }
  bool number_unsigned(number_unsigned_t /*val*/) override { return true; }
  bool number_float(number_float_t /*val*/, const string_t& /*s*/) override {
    return true;
  }
  bool string(string_t& /*val*/) override { return true; }
  bool binary(binary_t& /*val*/) override { return true; }
  bool start_object(std::size_t /*elements*/) override {
    if (++depth_ > kMaxJsonNestingDepth) {
      error_ = "JSON nesting depth exceeds limit";
      return false;
    }
    object_keys_.emplace_back();
    return true;
  }
  bool key(string_t& val) override {
    if (object_keys_.empty()) return true;
    auto [it, inserted] = object_keys_.back().insert(val);
    if (!inserted) {
      constexpr std::size_t kMaxEcho = 64;
      error_ = "duplicate JSON key \"" + val.substr(0, kMaxEcho);
      if (val.size() > kMaxEcho) error_.append("...");
      error_.append("\"");
      return false;
    }
    return true;
  }
  bool end_object() override {
    if (!object_keys_.empty()) object_keys_.pop_back();
    if (depth_ > 0) --depth_;
    return true;
  }
  bool start_array(std::size_t /*elements*/) override {
    if (++depth_ > kMaxJsonNestingDepth) {
      error_ = "JSON nesting depth exceeds limit";
      return false;
    }
    return true;
  }
  bool end_array() override {
    if (depth_ > 0) --depth_;
    return true;
  }
  bool parse_error(std::size_t /*position*/, const std::string& /*last_token*/,
                   const Json::exception& /*ex*/) override {
    return false;
  }

  const std::string& error() const { return error_; }

 private:
  std::size_t depth_ = 0;
  std::vector<std::unordered_set<std::string>> object_keys_;
  std::string error_;
};

std::string DescribeParseError(std::string_view json) {
  ErrorLocator locator;
  Json::sax_parse(json.begin(), json.end(), &locator);
  const std::size_t before =
      std::min(locator.byte() == 0 ? 0 : locator.byte() - 1, json.size());
  const std::string_view read = json.substr(0, before);
  const auto line = 1 + std::count(read.begin(), read.end(), '\n');
  const std::size_t newline = read.rfind('\n');
  const std::size_t column =
      newline == std::string_view::npos ? before + 1 : before - newline;
  return "invalid JSON at line " + std::to_string(line) + ", column " +
         std::to_string(column) + ": " + locator.reason();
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

geometry::SE2<double> SpatialSample::pose() const noexcept {
  return geometry::SE2<double>(WrapAngle(heading_rad),
                               Eigen::Vector2d(x_m, y_m));
}

SpatialPath::SpatialPath(std::vector<SpatialSample> samples,
                         std::vector<SpatialEventMarker> events,
                         std::vector<SpatialObstacle> obstacles,
                         std::vector<double> stop_arc_lengths,
                         double total_length_m, double step_m,
                         double estimated_duration_s)
    : samples_(std::move(samples)),
      events_(std::move(events)),
      obstacles_(std::move(obstacles)),
      stop_arc_lengths_(std::move(stop_arc_lengths)),
      total_length_m_(total_length_m),
      step_m_(step_m),
      estimated_duration_s_(estimated_duration_s),
      id_(samples_.empty() ? 0U : NextSpatialPathId()) {}

SpatialPath SpatialPath::FromWaypoints(
    std::span<const SpatialWaypoint> waypoints,
    std::span<const SpatialZone> zones,
    std::span<const SpatialObstacle> obstacles,
    std::span<const SpatialEventMarker> markers, SpatialSpeedLimits hint_limits,
    double sample_step_m) {
  ValidateLimitsAndStep(hint_limits, sample_step_m);
  ValidateWaypoints(waypoints);
  const BuiltSpline built = FitSpline(waypoints);
  const double total_length_m = built.total_length_m;

  for (std::size_t i = 0; i < zones.size(); ++i) {
    const SpatialZone& z = zones[i];
    if (!(std::isfinite(z.s_start_m) && std::isfinite(z.s_end_m))) {
      throw std::invalid_argument("SpatialPath: zone " + std::to_string(i) +
                                  " has non-finite bounds");
    }
    if (z.s_start_m < -kLengthEps_m ||
        z.s_end_m > total_length_m + kLengthEps_m ||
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
    if (!std::isfinite(mk.s_m) || mk.s_m < -kLengthEps_m ||
        mk.s_m > total_length_m + kLengthEps_m) {
      throw std::invalid_argument("SpatialPath: marker '" + mk.name +
                                  "' s_m is outside [0, total_length_m]");
    }
    sorted_markers.push_back(
        {mk.name, std::clamp(mk.s_m, 0.0, total_length_m)});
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
      yaw_slope[i] = 0.5 * (sl_prev + sl_next);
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
    const HermiteSegment& seg = built.segments[seg_idx];
    const double local_s =
        std::clamp(s_m - built.wp_s[seg_idx], 0.0, seg.length_m);
    const double u = InvertArcLength(seg, local_s);
    const Vec2 pos = EvalPos(seg, u);
    const Vec2 d1 = EvalDeriv1(seg, u);
    const Vec2 d2 = EvalDeriv2(seg, u);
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
      if (s_m >= z.s_start_m - kLengthEps_m &&
          s_m <= z.s_end_m + kLengthEps_m) {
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
    out.max_linear_mps = max_v;
    out.max_linear_accel_mps2 = max_a;
  }

  std::vector<double> interior_stops;
  for (std::size_t i = 1; i + 1 < m; ++i) {
    if (waypoints[i].stop) interior_stops.push_back(built.wp_s[i]);
  }

  double duration_s = 0.0;
  ComputeSpeedHintsAndDuration(samples, step_m, hint_limits,
                               waypoints.front().stop, interior_stops,
                               duration_s);

  return SpatialPath{
      std::move(samples),
      std::move(sorted_markers),
      std::vector<SpatialObstacle>(obstacles.begin(), obstacles.end()),
      std::move(interior_stops),
      total_length_m,
      step_m,
      duration_s};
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
    markers.push_back({ev.name, ev.s_m});
  }

  SpatialSpeedLimits limits;
  limits.max_linear_mps = spec.default_max_speed_mps;
  limits.max_linear_accel_mps2 = spec.default_max_accel_mps2;
  limits.max_centripetal_accel_mps2 = spec.default_max_accel_mps2;
  return SpatialPath::FromWaypoints(wps, zones, spec.obstacles, markers, limits,
                                    spec.sample_spacing_m);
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

  const std::span<const TrajectorySample> raw = trajectory.samples();
  if (raw.size() < 2) {
    throw std::invalid_argument(
        "SpatialPath::FromTrajectory: trajectory has zero arc length");
  }

  // Build dense cumulative arc-length table s(t) from the trajectory's exact
  // sample() interpolation.
  std::vector<double> t_table;
  std::vector<double> s_table;
  t_table.reserve(raw.size() * 8);
  s_table.reserve(raw.size() * 8);

  TrajectorySample prev = trajectory.sample(raw.front().t_s);
  t_table.push_back(prev.t_s);
  s_table.push_back(0.0);

  for (std::size_t i = 0; i + 1 < raw.size(); ++i) {
    const double t0 = raw[i].t_s;
    const double t1 = raw[i + 1].t_s;
    const double dt = t1 - t0;
    const double chord =
        std::hypot(raw[i + 1].x_m - raw[i].x_m, raw[i + 1].y_m - raw[i].y_m);
    const double v_est =
        std::max(std::hypot(raw[i].vx_mps, raw[i].vy_mps),
                 std::hypot(raw[i + 1].vx_mps, raw[i + 1].vy_mps)) *
        dt;
    const double dist_est = std::max(chord, v_est);
    const double sub_by_dist = std::ceil(dist_est / (0.25 * sample_step_m));
    const double sub_by_time = std::ceil(dt / 0.01);
    const auto sub = static_cast<std::size_t>(
        std::clamp(std::max(sub_by_dist, sub_by_time), 1.0, 200.0));
    for (std::size_t j = 1; j <= sub; ++j) {
      const double t =
          (j == sub)
              ? t1
              : t0 + dt * (static_cast<double>(j) / static_cast<double>(sub));
      const TrajectorySample cur = trajectory.sample(t);
      const double ds = std::hypot(cur.x_m - prev.x_m, cur.y_m - prev.y_m);
      t_table.push_back(t);
      s_table.push_back(s_table.back() + ds);
      prev = cur;
    }
  }

  const double total_length_m = s_table.back();
  if (!(std::isfinite(total_length_m) && total_length_m >= kMinChord_m)) {
    throw std::invalid_argument(
        "SpatialPath::FromTrajectory: trajectory has zero arc length");
  }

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
    while (cursor + 2 < s_table.size() && s_table[cursor + 1] < s_m) {
      ++cursor;
    }
    const double s0 = s_table[cursor];
    const double s1 = s_table[cursor + 1];
    double t = t_table[cursor];
    if (s1 > s0) {
      const double alpha = std::clamp((s_m - s0) / (s1 - s0), 0.0, 1.0);
      t = t_table[cursor] + alpha * (t_table[cursor + 1] - t_table[cursor]);
    } else if (k == num_steps) {
      t = t_table.back();
    }
    const TrajectorySample ts = trajectory.sample(t);
    SpatialSample& out = samples[k];
    out.s_m = s_m;
    out.x_m = ts.x_m;
    out.y_m = ts.y_m;
    out.heading_rad = ts.heading_rad;
    out.corridor_m = corridor_m;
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
    double s_ev = 0.0;
    if (ev.t_s <= t_table.front()) {
      s_ev = 0.0;
    } else if (ev.t_s >= t_table.back()) {
      s_ev = total_length_m;
    } else {
      const auto it = std::upper_bound(t_table.begin(), t_table.end(), ev.t_s);
      const auto hi = static_cast<std::size_t>(it - t_table.begin());
      const std::size_t lo = hi - 1;
      const double dt = t_table[hi] - t_table[lo];
      const double alpha =
          dt > 0.0 ? std::clamp((ev.t_s - t_table[lo]) / dt, 0.0, 1.0) : 0.0;
      s_ev = s_table[lo] + alpha * (s_table[hi] - s_table[lo]);
    }
    spatial_events.push_back({ev.name, std::clamp(s_ev, 0.0, total_length_m)});
  }
  std::stable_sort(spatial_events.begin(), spatial_events.end(),
                   [](const SpatialEventMarker& a,
                      const SpatialEventMarker& b) { return a.s_m < b.s_m; });

  double duration_s = 0.0;
  ComputeSpeedHintsAndDuration(samples, step_m, hint_limits,
                               /*start_stop=*/false, /*interior_stops=*/{},
                               duration_s);

  return SpatialPath{std::move(samples), std::move(spatial_events),
                     /*obstacles=*/{},   /*stop_arc_lengths=*/{},
                     total_length_m,     step_m,
                     duration_s};
}

geometry::SE2<double> SpatialPath::initial_pose() const noexcept {
  return samples_.empty() ? geometry::SE2<double>::Identity()
                          : samples_.front().pose();
}

geometry::SE2<double> SpatialPath::final_pose() const noexcept {
  return samples_.empty() ? geometry::SE2<double>::Identity()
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
  if (!(std::isfinite(field.length_m) && field.length_m > 0.0 &&
        std::isfinite(field.width_m) && field.width_m > 0.0)) {
    throw std::invalid_argument(
        "SpatialPath::flipped: field dimensions must be finite and positive");
  }
  if (samples_.empty()) return {};

  std::vector<SpatialSample> out_samples = samples_;
  for (SpatialSample& s : out_samples) {
    s.x_m = field.length_m - s.x_m;
    switch (flip) {
      case AllianceFlip::kRotate:
        s.y_m = field.width_m - s.y_m;
        s.heading_rad = std::numbers::pi + s.heading_rad;
        s.tangent_rad = WrapAngle(s.tangent_rad + std::numbers::pi);
        break;
      case AllianceFlip::kMirror:
        s.heading_rad = std::numbers::pi - s.heading_rad;
        s.dheading_ds = -s.dheading_ds;
        s.tangent_rad = WrapAngle(std::numbers::pi - s.tangent_rad);
        s.curvature_radpm = -s.curvature_radpm;
        break;
    }
  }

  std::vector<SpatialObstacle> out_obstacles = obstacles_;
  for (SpatialObstacle& obs : out_obstacles) {
    obs.x_m = field.length_m - obs.x_m;
    if (flip == AllianceFlip::kRotate) {
      obs.y_m = field.width_m - obs.y_m;
    }
  }

  return SpatialPath{std::move(out_samples),   events_,
                     std::move(out_obstacles), stop_arc_lengths_,
                     total_length_m_,          step_m_,
                     estimated_duration_s_};
}

SpatialPathSpecLoadResult ParseSpatialPathSpec(std::string_view json,
                                               std::string_view source) {
  try {
    DuplicateKeyChecker dup_checker;
    if (!Json::sax_parse(json.begin(), json.end(), &dup_checker)) {
      if (!dup_checker.error().empty()) {
        return FailSpec(source, dup_checker.error());
      }
      return FailSpec(source, DescribeParseError(json));
    }
    const Json root = Json::parse(json.begin(), json.end(), nullptr,
                                  /*allow_exceptions=*/false);
    if (root.is_discarded()) return FailSpec(source, DescribeParseError(json));
    if (!root.is_object()) throw FormatError("expected a JSON object");

    RejectUnknownKeys(
        root,
        {"version", "name", "sample_spacing_m", "default_corridor_m",
         "default_max_speed_mps", "default_max_accel_mps2", "waypoints",
         "zones", "obstacles", "markers", "events"},
        "file");
    CheckSpatialVersion(root);

    SpatialPathSpec spec;
    if (const auto it = root.find("name"); it != root.end()) {
      if (!it->is_string()) {
        throw FieldError("file", "name", "expected a string");
      }
      spec.name = it->get<std::string>();
    }
    if (const auto v = OptionalFiniteNumber(root, "sample_spacing_m", "file")) {
      if (!(*v >= kMinSampleSpacing_m && *v <= kMaxSpecScalarValue)) {
        throw FieldError("file", "sample_spacing_m", "must be in [0.005, 1e6]");
      }
      spec.sample_spacing_m = *v;
    }
    if (const auto v =
            OptionalFiniteNumber(root, "default_corridor_m", "file")) {
      ValidateSpecPositive(*v, "file", "default_corridor_m");
      spec.default_corridor_m = *v;
    }
    if (const auto v =
            OptionalFiniteNumber(root, "default_max_speed_mps", "file")) {
      ValidateSpecPositive(*v, "file", "default_max_speed_mps");
      spec.default_max_speed_mps = *v;
    }
    if (const auto v =
            OptionalFiniteNumber(root, "default_max_accel_mps2", "file")) {
      ValidateSpecPositive(*v, "file", "default_max_accel_mps2");
      spec.default_max_accel_mps2 = *v;
    }

    const Json& wp_array = Array(root, "waypoints", "file");
    if (wp_array.size() < 2) {
      throw FormatError("waypoints: at least 2 waypoints required");
    }
    spec.waypoints.reserve(wp_array.size());
    std::vector<SpatialWaypoint> geom_waypoints;
    geom_waypoints.reserve(wp_array.size());

    for (std::size_t i = 0; i < wp_array.size(); ++i) {
      const std::string where = "waypoints[" + std::to_string(i) + "]";
      const Json& w = wp_array[i];
      if (!w.is_object()) throw FormatError(where + ": expected an object");
      RejectUnknownKeys(
          w,
          {"x_m", "y_m", "yaw_rad", "heading_rad", "corridor_m", "tangent_rad",
           "tangent_strength", "stop", "stop_dwell_s", "provenance"},
          where);
      SpatialWaypointSpec wp;
      wp.x_m = FiniteNumber(w, "x_m", where);
      wp.y_m = FiniteNumber(w, "y_m", where);
      if (std::abs(wp.x_m) > kMaxCoordinate_m ||
          std::abs(wp.y_m) > kMaxCoordinate_m) {
        throw FormatError(where + ": x_m or y_m beyond " +
                          std::to_string(kMaxCoordinate_m) + " m");
      }
      const auto yaw_opt = OptionalFiniteNumber(w, "yaw_rad", where);
      const auto hdg_opt = OptionalFiniteNumber(w, "heading_rad", where);
      if (yaw_opt.has_value() == hdg_opt.has_value()) {
        if (yaw_opt.has_value()) {
          throw FormatError(
              where + ": specify only one of \"yaw_rad\" or \"heading_rad\"");
        }
        throw FormatError(where + ": missing \"yaw_rad\"");
      }
      wp.yaw_rad = yaw_opt.has_value() ? *yaw_opt : *hdg_opt;
      ValidateSpecAngle(wp.yaw_rad, where,
                        yaw_opt.has_value() ? "yaw_rad" : "heading_rad");

      if (const auto corr = OptionalFiniteNumber(w, "corridor_m", where)) {
        ValidateSpecPositive(*corr, where, "corridor_m");
        wp.corridor_m = corr;
      }
      if (const auto tr = OptionalFiniteNumber(w, "tangent_rad", where)) {
        ValidateSpecAngle(*tr, where, "tangent_rad");
        wp.tangent_rad = tr;
      }
      if (const auto ts = OptionalFiniteNumber(w, "tangent_strength", where)) {
        ValidateSpecPositive(*ts, where, "tangent_strength");
        wp.tangent_strength = ts;
      }
      if (const auto stop_it = w.find("stop"); stop_it != w.end()) {
        if (!stop_it->is_boolean()) {
          throw FieldError(where, "stop", "expected a boolean");
        }
        wp.stop = stop_it->get<bool>();
      }
      if (const auto dwell = OptionalFiniteNumber(w, "stop_dwell_s", where)) {
        ValidateSpecNonNegative(*dwell, where, "stop_dwell_s");
        wp.stop_dwell_s = dwell;
      }
      if (const auto prov_it = w.find("provenance"); prov_it != w.end()) {
        const std::string pwhere = where + ".provenance";
        if (!prov_it->is_object()) {
          throw FormatError(pwhere + ": expected an object");
        }
        RejectUnknownKeys(*prov_it, {"source", "timestamp_iso", "pose_std_m"},
                          pwhere);
        WaypointProvenance prov;
        const Json& src = Member(*prov_it, "source", pwhere);
        if (!src.is_string() || src.get_ref<const std::string&>().empty()) {
          throw FieldError(pwhere, "source", "expected a non-empty string");
        }
        prov.source = src.get<std::string>();
        const Json& ts_iso = Member(*prov_it, "timestamp_iso", pwhere);
        if (!ts_iso.is_string()) {
          throw FieldError(pwhere, "timestamp_iso", "expected a string");
        }
        prov.timestamp_iso = ts_iso.get<std::string>();
        prov.pose_std_m = FiniteNumber(*prov_it, "pose_std_m", pwhere);
        ValidateSpecNonNegative(prov.pose_std_m, pwhere, "pose_std_m");
        wp.provenance = std::move(prov);
      }

      SpatialWaypoint gw;
      gw.x_m = wp.x_m;
      gw.y_m = wp.y_m;
      gw.yaw_rad = wp.yaw_rad;
      gw.corridor_m = wp.corridor_m.value_or(spec.default_corridor_m);
      gw.tangent_rad = wp.tangent_rad;
      gw.stop = wp.stop;
      gw.tangent_strength = wp.tangent_strength;
      geom_waypoints.push_back(gw);
      spec.waypoints.push_back(std::move(wp));
    }

    // Fit spline first to know exact total_length_m for fractional zones and
    // relative markers.
    ValidateWaypoints(geom_waypoints);
    const BuiltSpline built = FitSpline(geom_waypoints);
    const double total_length_m = built.total_length_m;

    if (const auto zones_it = root.find("zones"); zones_it != root.end()) {
      if (!zones_it->is_array()) {
        throw FieldError("file", "zones", "expected an array");
      }
      spec.zones.reserve(zones_it->size());
      for (std::size_t i = 0; i < zones_it->size(); ++i) {
        const std::string where = "zones[" + std::to_string(i) + "]";
        const Json& z = (*zones_it)[i];
        if (!z.is_object()) throw FormatError(where + ": expected an object");
        RejectUnknownKeys(
            z,
            {"name", "s_start_m", "s_start_frac", "s_end_m", "s_end_frac",
             "max_linear_mps", "max_speed_mps", "max_linear_accel_mps2",
             "max_accel_mps2", "corridor_m"},
            where);
        SpatialZoneSpec zone;
        if (const auto nit = z.find("name"); nit != z.end()) {
          if (!nit->is_string()) {
            throw FieldError(where, "name", "expected a string");
          }
          zone.name = nit->get<std::string>();
        }
        const auto s_start_m = OptionalFiniteNumber(z, "s_start_m", where);
        const auto s_start_frac =
            OptionalFiniteNumber(z, "s_start_frac", where);
        if (s_start_m.has_value() == s_start_frac.has_value()) {
          throw FormatError(where +
                            ": specify exactly one of \"s_start_m\" or "
                            "\"s_start_frac\"");
        }
        const auto s_end_m = OptionalFiniteNumber(z, "s_end_m", where);
        const auto s_end_frac = OptionalFiniteNumber(z, "s_end_frac", where);
        if (s_end_m.has_value() == s_end_frac.has_value()) {
          throw FormatError(where +
                            ": specify exactly one of \"s_end_m\" or "
                            "\"s_end_frac\"");
        }
        if (s_start_m) {
          if (!(*s_start_m >= 0.0)) {
            throw FieldError(where, "s_start_m", "must be non-negative");
          }
          zone.s_start_m = *s_start_m;
        } else {
          if (!(*s_start_frac >= 0.0 && *s_start_frac <= 1.0)) {
            throw FieldError(where, "s_start_frac", "must be in [0, 1]");
          }
          zone.s_start_m = *s_start_frac * total_length_m;
        }
        if (s_end_m) {
          if (!(*s_end_m >= 0.0)) {
            throw FieldError(where, "s_end_m", "must be non-negative");
          }
          zone.s_end_m = *s_end_m;
        } else {
          if (!(*s_end_frac >= 0.0 && *s_end_frac <= 1.0)) {
            throw FieldError(where, "s_end_frac", "must be in [0, 1]");
          }
          zone.s_end_m = *s_end_frac * total_length_m;
        }
        if (!(zone.s_end_m - zone.s_start_m >= kMinPositiveSpecValue)) {
          throw FormatError(where + ": zone span must be at least 1e-5 m");
        }
        const auto max_lin = OptionalFiniteNumber(z, "max_linear_mps", where);
        const auto max_spd = OptionalFiniteNumber(z, "max_speed_mps", where);
        if (max_lin && max_spd) {
          throw FormatError(where +
                            ": specify at most one of \"max_linear_mps\" or "
                            "\"max_speed_mps\"");
        }
        if (max_lin) {
          ValidateSpecPositive(*max_lin, where, "max_linear_mps");
          zone.max_linear_mps = max_lin;
        } else if (max_spd) {
          ValidateSpecPositive(*max_spd, where, "max_speed_mps");
          zone.max_linear_mps = max_spd;
        }

        const auto max_la =
            OptionalFiniteNumber(z, "max_linear_accel_mps2", where);
        const auto max_ac = OptionalFiniteNumber(z, "max_accel_mps2", where);
        if (max_la && max_ac) {
          throw FormatError(where +
                            ": specify at most one of "
                            "\"max_linear_accel_mps2\" or \"max_accel_mps2\"");
        }
        if (max_la) {
          ValidateSpecPositive(*max_la, where, "max_linear_accel_mps2");
          zone.max_linear_accel_mps2 = max_la;
        } else if (max_ac) {
          ValidateSpecPositive(*max_ac, where, "max_accel_mps2");
          zone.max_linear_accel_mps2 = max_ac;
        }
        if (const auto zcorr = OptionalFiniteNumber(z, "corridor_m", where)) {
          ValidateSpecPositive(*zcorr, where, "corridor_m");
          zone.corridor_m = zcorr;
        }
        spec.zones.push_back(std::move(zone));
      }
    }

    if (const auto obs_it = root.find("obstacles"); obs_it != root.end()) {
      if (!obs_it->is_array()) {
        throw FieldError("file", "obstacles", "expected an array");
      }
      spec.obstacles.reserve(obs_it->size());
      for (std::size_t i = 0; i < obs_it->size(); ++i) {
        const std::string where = "obstacles[" + std::to_string(i) + "]";
        const Json& o = (*obs_it)[i];
        if (!o.is_object()) throw FormatError(where + ": expected an object");
        RejectUnknownKeys(o, {"name", "x_m", "y_m", "radius_m"}, where);
        SpatialObstacle obs;
        if (const auto nit = o.find("name"); nit != o.end()) {
          if (!nit->is_string()) {
            throw FieldError(where, "name", "expected a string");
          }
          obs.name = nit->get<std::string>();
        }
        obs.x_m = FiniteNumber(o, "x_m", where);
        obs.y_m = FiniteNumber(o, "y_m", where);
        obs.radius_m = FiniteNumber(o, "radius_m", where);
        if (std::abs(obs.x_m) > kMaxCoordinate_m ||
            std::abs(obs.y_m) > kMaxCoordinate_m) {
          throw FormatError(where + ": x_m or y_m beyond " +
                            std::to_string(kMaxCoordinate_m) + " m");
        }
        ValidateSpecPositive(obs.radius_m, where, "radius_m");
        spec.obstacles.push_back(std::move(obs));
      }
    }

    const auto mk_it = root.find("markers");
    const auto ev_it = root.find("events");
    if (mk_it != root.end() && ev_it != root.end()) {
      throw FormatError(
          "file: specify at most one of \"markers\" or \"events\"");
    }
    const auto list_it = (mk_it != root.end()) ? mk_it : ev_it;
    const char* list_key = (mk_it != root.end()) ? "markers" : "events";
    if (list_it != root.end()) {
      if (!list_it->is_array()) {
        throw FieldError("file", list_key, "expected an array");
      }
      spec.events.reserve(list_it->size());
      for (std::size_t i = 0; i < list_it->size(); ++i) {
        const std::string where =
            std::string(list_key) + "[" + std::to_string(i) + "]";
        const Json& mk = (*list_it)[i];
        if (!mk.is_object()) throw FormatError(where + ": expected an object");
        RejectUnknownKeys(mk,
                          {"name", "s_m", "at_s_m", "at_frac",
                           "at_distance_before_end_m", "action"},
                          where);
        const Json& name_val = Member(mk, "name", where);
        if (!name_val.is_string() ||
            name_val.get_ref<const std::string&>().empty()) {
          throw FieldError(where, "name", "expected a non-empty string");
        }
        std::string action;
        if (const auto act_it = mk.find("action"); act_it != mk.end()) {
          if (!act_it->is_string()) {
            throw FieldError(where, "action", "expected a string");
          }
          action = act_it->get<std::string>();
        }
        const auto s_m_key = OptionalFiniteNumber(mk, "s_m", where);
        const auto at_s_m = OptionalFiniteNumber(mk, "at_s_m", where);
        const auto at_frac = OptionalFiniteNumber(mk, "at_frac", where);
        const auto at_before_end =
            OptionalFiniteNumber(mk, "at_distance_before_end_m", where);
        const int pos_keys = static_cast<int>(s_m_key.has_value()) +
                             static_cast<int>(at_s_m.has_value()) +
                             static_cast<int>(at_frac.has_value()) +
                             static_cast<int>(at_before_end.has_value());
        if (pos_keys != 1) {
          throw FormatError(
              where +
              ": specify exactly one of \"s_m\", \"at_s_m\", \"at_frac\", or "
              "\"at_distance_before_end_m\"");
        }
        double s_m = 0.0;
        if (s_m_key) {
          if (!(*s_m_key >= 0.0)) {
            throw FieldError(where, "s_m", "must be non-negative");
          }
          s_m = *s_m_key;
        } else if (at_s_m) {
          if (!(*at_s_m >= 0.0)) {
            throw FieldError(where, "at_s_m", "must be non-negative");
          }
          s_m = *at_s_m;
        } else if (at_frac) {
          if (!(*at_frac >= 0.0 && *at_frac <= 1.0)) {
            throw FieldError(where, "at_frac", "must be in [0, 1]");
          }
          s_m = *at_frac * total_length_m;
        } else if (at_before_end) {
          if (!(*at_before_end >= 0.0 && *at_before_end <= total_length_m)) {
            throw FieldError(where, "at_distance_before_end_m",
                             "outside [0, total_length_m]");
          }
          s_m = total_length_m - *at_before_end;
        }
        spec.events.push_back(
            {name_val.get<std::string>(), s_m, std::move(action)});
      }
    }

    // Validate complete spec by constructing the SpatialPath once so invalid
    // zone/event bounds are caught at parse time.
    (void)SpatialPath::FromSpec(spec);

    SpatialPathSpecLoadResult result;
    result.spec = std::move(spec);
    return result;
  } catch (const std::exception& e) {
    return FailSpec(source, e.what());
  }
}

std::string SerializeSpatialPathSpec(const SpatialPathSpec& spec) {
  std::string out;
  out.reserve(512 + spec.waypoints.size() * 128);
  out += "{\n";
  out += "  \"version\": " + std::to_string(kSpatialPathSchemaVersion) + ",\n";
  out += "  \"name\": " + QuoteJsonString(spec.name) + ",\n";
  out += "  \"sample_spacing_m\": " +
         FormatFixed6Trimmed(spec.sample_spacing_m, "sample_spacing_m") + ",\n";
  out += "  \"default_corridor_m\": " +
         FormatFixed6Trimmed(spec.default_corridor_m, "default_corridor_m") +
         ",\n";
  out +=
      "  \"default_max_speed_mps\": " +
      FormatFixed6Trimmed(spec.default_max_speed_mps, "default_max_speed_mps") +
      ",\n";
  out += "  \"default_max_accel_mps2\": " +
         FormatFixed6Trimmed(spec.default_max_accel_mps2,
                             "default_max_accel_mps2") +
         ",\n";

  // Waypoints: one compact object per line so a 1-waypoint edit = 1-line diff.
  out += "  \"waypoints\": [";
  if (!spec.waypoints.empty()) out += "\n";
  for (std::size_t i = 0; i < spec.waypoints.size(); ++i) {
    const SpatialWaypointSpec& wp = spec.waypoints[i];
    out += "    {\"x_m\": " + FormatFixed6Trimmed(wp.x_m, "waypoints.x_m") +
           ", \"y_m\": " + FormatFixed6Trimmed(wp.y_m, "waypoints.y_m") +
           ", \"yaw_rad\": " +
           FormatFixed6Trimmed(wp.yaw_rad, "waypoints.yaw_rad");
    if (wp.corridor_m) {
      out += ", \"corridor_m\": " +
             FormatFixed6Trimmed(*wp.corridor_m, "waypoints.corridor_m");
    }
    if (wp.tangent_rad) {
      out += ", \"tangent_rad\": " +
             FormatFixed6Trimmed(*wp.tangent_rad, "waypoints.tangent_rad");
    }
    if (wp.tangent_strength) {
      out += ", \"tangent_strength\": " +
             FormatFixed6Trimmed(*wp.tangent_strength,
                                 "waypoints.tangent_strength");
    }
    if (wp.stop) {
      out += ", \"stop\": true";
    }
    if (wp.stop_dwell_s) {
      out += ", \"stop_dwell_s\": " +
             FormatFixed6Trimmed(*wp.stop_dwell_s, "waypoints.stop_dwell_s");
    }
    if (wp.provenance) {
      out += ", \"provenance\": {\"source\": " +
             QuoteJsonString(wp.provenance->source) + ", \"timestamp_iso\": " +
             QuoteJsonString(wp.provenance->timestamp_iso) +
             ", \"pose_std_m\": " +
             FormatFixed6Trimmed(wp.provenance->pose_std_m,
                                 "waypoints.provenance.pose_std_m") +
             "}";
    }
    out += "}";
    if (i + 1 < spec.waypoints.size()) out += ",";
    out += "\n";
  }
  out += spec.waypoints.empty() ? "],\n" : "  ],\n";

  // Zones: one compact object per line.
  out += "  \"zones\": [";
  if (!spec.zones.empty()) out += "\n";
  for (std::size_t i = 0; i < spec.zones.size(); ++i) {
    const SpatialZoneSpec& z = spec.zones[i];
    out += "    {";
    bool first = true;
    auto sep = [&]() {
      if (!first) out += ", ";
      first = false;
    };
    if (!z.name.empty()) {
      sep();
      out += "\"name\": " + QuoteJsonString(z.name);
    }
    sep();
    out +=
        "\"s_start_m\": " + FormatFixed6Trimmed(z.s_start_m, "zones.s_start_m");
    sep();
    out += "\"s_end_m\": " + FormatFixed6Trimmed(z.s_end_m, "zones.s_end_m");
    if (z.max_linear_mps) {
      sep();
      out += "\"max_linear_mps\": " +
             FormatFixed6Trimmed(*z.max_linear_mps, "zones.max_linear_mps");
    }
    if (z.max_linear_accel_mps2) {
      sep();
      out += "\"max_linear_accel_mps2\": " +
             FormatFixed6Trimmed(*z.max_linear_accel_mps2,
                                 "zones.max_linear_accel_mps2");
    }
    if (z.corridor_m) {
      sep();
      out += "\"corridor_m\": " +
             FormatFixed6Trimmed(*z.corridor_m, "zones.corridor_m");
    }
    out += "}";
    if (i + 1 < spec.zones.size()) out += ",";
    out += "\n";
  }
  out += spec.zones.empty() ? "],\n" : "  ],\n";

  // Obstacles: one compact object per line.
  out += "  \"obstacles\": [";
  if (!spec.obstacles.empty()) out += "\n";
  for (std::size_t i = 0; i < spec.obstacles.size(); ++i) {
    const SpatialObstacle& o = spec.obstacles[i];
    out += "    {";
    if (!o.name.empty()) {
      out += "\"name\": " + QuoteJsonString(o.name) + ", ";
    }
    out += "\"x_m\": " + FormatFixed6Trimmed(o.x_m, "obstacles.x_m") +
           ", \"y_m\": " + FormatFixed6Trimmed(o.y_m, "obstacles.y_m") +
           ", \"radius_m\": " +
           FormatFixed6Trimmed(o.radius_m, "obstacles.radius_m") + "}";
    if (i + 1 < spec.obstacles.size()) out += ",";
    out += "\n";
  }
  out += spec.obstacles.empty() ? "],\n" : "  ],\n";

  // Events: one compact object per line.
  out += "  \"events\": [";
  if (!spec.events.empty()) out += "\n";
  for (std::size_t i = 0; i < spec.events.size(); ++i) {
    const SpatialEventSpec& ev = spec.events[i];
    out += "    {\"name\": " + QuoteJsonString(ev.name) +
           ", \"s_m\": " + FormatFixed6Trimmed(ev.s_m, "events.s_m");
    if (!ev.action.empty()) {
      out += ", \"action\": " + QuoteJsonString(ev.action);
    }
    out += "}";
    if (i + 1 < spec.events.size()) out += ",";
    out += "\n";
  }
  out += spec.events.empty() ? "]\n" : "  ]\n";
  out += "}\n";
  return out;
}

SpatialPathLoadResult ParseSpatialPath(std::string_view json,
                                       std::string_view source) {
  SpatialPathSpecLoadResult parsed = ParseSpatialPathSpec(json, source);
  if (!parsed) {
    SpatialPathLoadResult failed;
    failed.error = std::move(parsed.error);
    return failed;
  }
  try {
    SpatialPathLoadResult result;
    result.path = SpatialPath::FromSpec(parsed.spec);
    return result;
  } catch (const std::exception& e) {
    return Fail(source, e.what());
  }
}

SpatialPathLoadResult LoadSpatialPathFile(const std::filesystem::path& path) {
  const std::string source = path.string();
  try {
    std::ifstream in(path, std::ios::binary);
    if (!in) return Fail(source, "cannot open file");
    const std::string text{std::istreambuf_iterator<char>(in),
                           std::istreambuf_iterator<char>()};
    if (in.bad()) return Fail(source, "read failed");
    return ParseSpatialPath(text, source);
  } catch (const std::exception& e) {
    return Fail(source, e.what());
  }
}

}  // namespace talos::trajectory
