#include "talOS/configuration/field_config.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>

namespace talos::config {

namespace {

constexpr double kMinEdgeLengthSqM2 =
    kMinFieldKeepoutEdgeLengthM * kMinFieldKeepoutEdgeLengthM;
// Distance threshold for treating a non-adjacent vertex as touching an edge
// (self-touching / pinched polygon).
constexpr double kTouchEpsM = 1e-12;
constexpr double kTouchEpsSqM2 = kTouchEpsM * kTouchEpsM;
// Sine-squared threshold for detecting a 180-degree collinear fold-back spike
// between consecutive polygon edges.
constexpr double kCollinearSinEps = 1e-12;

double Cross2d(double ax_m, double ay_m, double bx_m, double by_m) {
  return ax_m * by_m - ay_m * bx_m;
}

double Dot2d(double ax_m, double ay_m, double bx_m, double by_m) {
  return ax_m * bx_m + ay_m * by_m;
}

double PointToSegmentDistSqM2(const FieldPoint2d& p, const FieldPoint2d& a,
                              const FieldPoint2d& b) {
  const double abx = b.x_m - a.x_m;
  const double aby = b.y_m - a.y_m;
  const double apx = p.x_m - a.x_m;
  const double apy = p.y_m - a.y_m;
  const double len_sq = abx * abx + aby * aby;
  if (!(len_sq > 0.0) || !std::isfinite(len_sq)) {
    return apx * apx + apy * apy;
  }
  const double t = std::clamp((apx * abx + apy * aby) / len_sq, 0.0, 1.0);
  const double dx = apx - t * abx;
  const double dy = apy - t * aby;
  return dx * dx + dy * dy;
}

// Returns true iff closed segments [a, b] and [c, d] intersect or touch within
// `kTouchEpsM`.
bool SegmentsIntersectOrTouch(const FieldPoint2d& a, const FieldPoint2d& b,
                              const FieldPoint2d& c, const FieldPoint2d& d) {
  const double abx = b.x_m - a.x_m;
  const double aby = b.y_m - a.y_m;
  const double cdx = d.x_m - c.x_m;
  const double cdy = d.y_m - c.y_m;

  const double o1 = Cross2d(abx, aby, c.x_m - a.x_m, c.y_m - a.y_m);
  const double o2 = Cross2d(abx, aby, d.x_m - a.x_m, d.y_m - a.y_m);
  const double o3 = Cross2d(cdx, cdy, a.x_m - c.x_m, a.y_m - c.y_m);
  const double o4 = Cross2d(cdx, cdy, b.x_m - c.x_m, b.y_m - c.y_m);

  if (((o1 > 0.0 && o2 < 0.0) || (o1 < 0.0 && o2 > 0.0)) &&
      ((o3 > 0.0 && o4 < 0.0) || (o3 < 0.0 && o4 > 0.0))) {
    return true;
  }
  return PointToSegmentDistSqM2(c, a, b) <= kTouchEpsSqM2 ||
         PointToSegmentDistSqM2(d, a, b) <= kTouchEpsSqM2 ||
         PointToSegmentDistSqM2(a, c, d) <= kTouchEpsSqM2 ||
         PointToSegmentDistSqM2(b, c, d) <= kTouchEpsSqM2;
}

void ValidateBoxKeepout(const FieldKeepout& keepout, std::string_view context) {
  if (!keepout.vertices.empty()) {
    throw std::invalid_argument(std::string(context) +
                                ": box keepout must not carry polygon "
                                "vertices");
  }
  if (!std::isfinite(keepout.x_m)) {
    throw std::invalid_argument(std::string(context) +
                                ": field 'x_m' must be finite");
  }
  if (!std::isfinite(keepout.y_m)) {
    throw std::invalid_argument(std::string(context) +
                                ": field 'y_m' must be finite");
  }
  if (!std::isfinite(keepout.length_m) || !(keepout.length_m > 0.0)) {
    throw std::invalid_argument(
        std::string(context) +
        ": field 'length_m' must be a finite number above 0");
  }
  if (!std::isfinite(keepout.width_m) || !(keepout.width_m > 0.0)) {
    throw std::invalid_argument(
        std::string(context) +
        ": field 'width_m' must be a finite number above 0");
  }
  if (!std::isfinite(keepout.yaw_rad)) {
    throw std::invalid_argument(std::string(context) +
                                ": field 'yaw_rad' must be finite");
  }
  const double half_l = keepout.length_m / 2.0;
  const double half_w = keepout.width_m / 2.0;
  const double c = std::cos(keepout.yaw_rad);
  const double s = std::sin(keepout.yaw_rad);
  const double reach_x = half_l * std::abs(c) + half_w * std::abs(s);
  const double reach_y = half_l * std::abs(s) + half_w * std::abs(c);
  if (!std::isfinite(reach_x) || !std::isfinite(reach_y) ||
      !std::isfinite(keepout.x_m + reach_x) ||
      !std::isfinite(keepout.x_m - reach_x) ||
      !std::isfinite(keepout.y_m + reach_y) ||
      !std::isfinite(keepout.y_m - reach_y)) {
    throw std::invalid_argument(std::string(context) +
                                ": box corners overflow finite range");
  }
}

void ValidatePolygonKeepout(const FieldKeepout& keepout,
                            std::string_view context) {
  const auto& v = keepout.vertices;
  const std::size_t n = v.size();
  if (n < kMinFieldKeepoutPolygonVertices) {
    throw std::invalid_argument(std::string(context) +
                                ": field 'vertices' must contain at least 3 "
                                "vertices");
  }
  for (std::size_t i = 0; i < n; ++i) {
    if (!std::isfinite(v[i].x_m) || !std::isfinite(v[i].y_m)) {
      throw std::invalid_argument(std::string(context) + ": vertices[" +
                                  std::to_string(i) +
                                  "] coordinates must be finite");
    }
  }
  double double_signed_area_m2 = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t next = (i + 1) % n;
    const double dx = v[next].x_m - v[i].x_m;
    const double dy = v[next].y_m - v[i].y_m;
    const double len_sq = dx * dx + dy * dy;
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(len_sq)) {
      throw std::invalid_argument(std::string(context) + ": polygon edge " +
                                  std::to_string(i) +
                                  " overflows finite range");
    }
    if (!(len_sq > kMinEdgeLengthSqM2)) {
      throw std::invalid_argument(std::string(context) + ": degenerate " +
                                  "zero-length edge between vertices[" +
                                  std::to_string(i) + "] and vertices[" +
                                  std::to_string(next) + "]");
    }
    // Shift origin to v[0] before accumulating signed area so polygons far
    // from (0, 0) keep full precision.
    const double rx0 = v[i].x_m - v[0].x_m;
    const double ry0 = v[i].y_m - v[0].y_m;
    const double rx1 = v[next].x_m - v[0].x_m;
    const double ry1 = v[next].y_m - v[0].y_m;
    double_signed_area_m2 += Cross2d(rx0, ry0, rx1, ry1);
  }

  // Reject self-intersecting or self-touching non-adjacent edges before the
  // net-area check so symmetric bowties report self-intersection directly.
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t i_next = (i + 1) % n;
    for (std::size_t j = i + 2; j < n; ++j) {
      if (i == 0 && j == n - 1) continue;
      const std::size_t j_next = (j + 1) % n;
      if (SegmentsIntersectOrTouch(v[i], v[i_next], v[j], v[j_next])) {
        throw std::invalid_argument(std::string(context) +
                                    ": polygon boundary self-intersects "
                                    "between edges " +
                                    std::to_string(i) + " and " +
                                    std::to_string(j));
      }
    }
  }

  const double area_m2 = std::abs(double_signed_area_m2) / 2.0;
  if (!std::isfinite(area_m2) || !(area_m2 > kMinFieldKeepoutPolygonAreaM2)) {
    throw std::invalid_argument(std::string(context) +
                                ": polygon is degenerate (zero or near-zero "
                                "area)");
  }

  // Reject 180-degree spike fold-backs between consecutive edges.
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t prev = (i + n - 1) % n;
    const std::size_t next = (i + 1) % n;
    const double e1x = v[i].x_m - v[prev].x_m;
    const double e1y = v[i].y_m - v[prev].y_m;
    const double e2x = v[next].x_m - v[i].x_m;
    const double e2y = v[next].y_m - v[i].y_m;
    const double len1 = std::hypot(e1x, e1y);
    const double len2 = std::hypot(e2x, e2y);
    const double u1x = e1x / len1;
    const double u1y = e1y / len1;
    const double u2x = e2x / len2;
    const double u2y = e2y / len2;
    const double cross_sin = std::abs(Cross2d(u1x, u1y, u2x, u2y));
    const double dot_cos = Dot2d(u1x, u1y, u2x, u2y);
    if (cross_sin <= kCollinearSinEps && dot_cos < 0.0) {
      throw std::invalid_argument(std::string(context) +
                                  ": polygon folds back on itself at "
                                  "vertices[" +
                                  std::to_string(i) + "]");
    }
  }
}

}  // namespace

void ValidateFieldKeepout(const FieldKeepout& keepout,
                          std::string_view context) {
  if (keepout.name.empty()) {
    throw std::invalid_argument(std::string(context) +
                                ": field 'name' must be a non-empty string");
  }
  if (keepout.name.find('\0') != std::string::npos) {
    throw std::invalid_argument(std::string(context) +
                                ": field 'name' must not contain a NUL byte");
  }
  const std::string labeled = std::string(context) + " '" + keepout.name + "'";
  switch (keepout.kind) {
    case FieldKeepoutKind::kBox:
      ValidateBoxKeepout(keepout, labeled);
      return;
    case FieldKeepoutKind::kPolygon:
      ValidatePolygonKeepout(keepout, labeled);
      return;
  }
  throw std::invalid_argument(labeled + ": unknown FieldKeepoutKind");
}

void ValidateFieldConfig(const FieldConfig& field, std::string_view context) {
  if (!std::isfinite(field.length_m) || !(field.length_m > 0.0)) {
    throw std::invalid_argument(std::string(context) +
                                " length_m must be a finite number above 0");
  }
  if (!std::isfinite(field.width_m) || !(field.width_m > 0.0)) {
    throw std::invalid_argument(std::string(context) +
                                " width_m must be a finite number above 0");
  }
  std::unordered_set<std::string_view> seen_names;
  seen_names.reserve(field.keepouts.size());
  for (std::size_t i = 0; i < field.keepouts.size(); ++i) {
    const std::string entry_ctx =
        std::string(context) + " keepouts[" + std::to_string(i) + "]";
    ValidateFieldKeepout(field.keepouts[i], entry_ctx);
    if (!seen_names.insert(field.keepouts[i].name).second) {
      throw std::invalid_argument(entry_ctx + ": duplicate keepout name '" +
                                  field.keepouts[i].name + "'");
    }
  }
}

}  // namespace talos::config
