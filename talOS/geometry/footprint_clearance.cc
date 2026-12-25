#include "talOS/geometry/footprint_clearance.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/field_config.h"

namespace talos::geometry {

namespace {

using talos::config::FieldConfig;
using talos::config::FieldKeepout;
using talos::config::FieldKeepoutKind;
using talos::config::FieldPoint2d;

constexpr std::size_t kBoxCornerCount = 4;
constexpr std::size_t kBoxSatAxisCount = 2;
constexpr double kCollinearSinEps = 1e-12;
constexpr double kConvexCrossEpsM2 = 1e-12;
constexpr double kEarAreaEpsM2 = 1e-12;
constexpr double kPointInTriEpsScale = 1e-12;
// Floating-point tangency tolerance (1 picometre) so exact boundary contact
// under trigonometric rotation never flips sign to -1e-15 false collision.
constexpr double kTouchToleranceM = 1e-12;

struct Aabb2d {
  double min_x_m{0.0};
  double max_x_m{0.0};
  double min_y_m{0.0};
  double max_y_m{0.0};
};

struct PreparedConvex {
  std::vector<FieldPoint2d> vertices;
  // Unit separating-axis directions for SAT (2 orthogonal axes for boxes,
  // outward unit edge normals for general convex polygons/triangles).
  std::vector<FieldPoint2d> sat_axes;
  Aabb2d aabb;
};

struct PreparedKeepout {
  std::string name;
  std::vector<PreparedConvex> parts;
  Aabb2d aabb;
};

double Cross2d(double ax_m, double ay_m, double bx_m, double by_m) {
  return ax_m * by_m - ay_m * bx_m;
}

double Dot2d(double ax_m, double ay_m, double bx_m, double by_m) {
  return ax_m * bx_m + ay_m * by_m;
}

Aabb2d ComputeAabb(std::span<const FieldPoint2d> vertices) {
  Aabb2d box{
      .min_x_m = std::numeric_limits<double>::infinity(),
      .max_x_m = -std::numeric_limits<double>::infinity(),
      .min_y_m = std::numeric_limits<double>::infinity(),
      .max_y_m = -std::numeric_limits<double>::infinity(),
  };
  for (const FieldPoint2d& p : vertices) {
    box.min_x_m = std::min(box.min_x_m, p.x_m);
    box.max_x_m = std::max(box.max_x_m, p.x_m);
    box.min_y_m = std::min(box.min_y_m, p.y_m);
    box.max_y_m = std::max(box.max_y_m, p.y_m);
  }
  return box;
}

// Exact lower bound on squared Euclidean distance between two AABBs (0 when
// touching or overlapping). Used only as a mathematically exact pruning bound
// when a strictly closer positive clearance is already known.
double AabbDistanceSqM2(const Aabb2d& a, const Aabb2d& b) {
  const double dx =
      std::max({0.0, b.min_x_m - a.max_x_m, a.min_x_m - b.max_x_m});
  const double dy =
      std::max({0.0, b.min_y_m - a.max_y_m, a.min_y_m - b.max_y_m});
  return dx * dx + dy * dy;
}

double PointToSegmentDistSqM2(const FieldPoint2d& p, const FieldPoint2d& a,
                              const FieldPoint2d& b) {
  const double abx = b.x_m - a.x_m;
  const double aby = b.y_m - a.y_m;
  const double apx = p.x_m - a.x_m;
  const double apy = p.y_m - a.y_m;
  const double len_sq = abx * abx + aby * aby;
  if (!(len_sq > 0.0)) {
    return apx * apx + apy * apy;
  }
  const double t = std::clamp((apx * abx + apy * aby) / len_sq, 0.0, 1.0);
  const double dx = apx - t * abx;
  const double dy = apy - t * aby;
  return dx * dx + dy * dy;
}

void ValidateFootprintDimensions(const RectangularFootprint& footprint) {
  if (!std::isfinite(footprint.length_m) || !(footprint.length_m > 0.0)) {
    throw std::invalid_argument(
        "footprint.length_m must be a finite number above 0");
  }
  if (!std::isfinite(footprint.width_m) || !(footprint.width_m > 0.0)) {
    throw std::invalid_argument(
        "footprint.width_m must be a finite number above 0");
  }
}

void ValidateMarginM(double margin_m) {
  if (!std::isfinite(margin_m) || margin_m < 0.0) {
    throw std::invalid_argument(
        "margin_m must be a finite non-negative number");
  }
}

void ValidatePose(const FootprintPose2d& pose, std::string_view context) {
  if (!std::isfinite(pose.x_m) || !std::isfinite(pose.y_m) ||
      !std::isfinite(pose.yaw_rad)) {
    throw std::invalid_argument(std::string(context) +
                                ": pose coordinates and yaw_rad must be "
                                "finite");
  }
}

double SignedAreaM2(std::span<const FieldPoint2d> vertices) {
  if (vertices.size() < talos::config::kMinFieldKeepoutPolygonVertices) {
    return 0.0;
  }
  double twice_area = 0.0;
  const FieldPoint2d& origin = vertices[0];
  const std::size_t n = vertices.size();
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t next = (i + 1) % n;
    twice_area += Cross2d(
        vertices[i].x_m - origin.x_m, vertices[i].y_m - origin.y_m,
        vertices[next].x_m - origin.x_m, vertices[next].y_m - origin.y_m);
  }
  return twice_area / 2.0;
}

std::vector<FieldPoint2d> StripCollinearVertices(
    std::vector<FieldPoint2d> verts) {
  bool removed = true;
  while (removed &&
         verts.size() > talos::config::kMinFieldKeepoutPolygonVertices) {
    removed = false;
    const std::size_t n = verts.size();
    for (std::size_t i = 0; i < n; ++i) {
      const std::size_t prev = (i + n - 1) % n;
      const std::size_t next = (i + 1) % n;
      const double e1x = verts[i].x_m - verts[prev].x_m;
      const double e1y = verts[i].y_m - verts[prev].y_m;
      const double e2x = verts[next].x_m - verts[i].x_m;
      const double e2y = verts[next].y_m - verts[i].y_m;
      const double len1 = std::hypot(e1x, e1y);
      const double len2 = std::hypot(e2x, e2y);
      if (!(len1 > 0.0) || !(len2 > 0.0)) continue;
      const double u1x = e1x / len1;
      const double u1y = e1y / len1;
      const double u2x = e2x / len2;
      const double u2y = e2y / len2;
      if (std::abs(Cross2d(u1x, u1y, u2x, u2y)) <= kCollinearSinEps &&
          Dot2d(u1x, u1y, u2x, u2y) > 0.0) {
        verts.erase(verts.begin() + static_cast<std::ptrdiff_t>(i));
        removed = true;
        break;
      }
    }
  }
  return verts;
}

bool IsConvexCcw(std::span<const FieldPoint2d> verts) {
  const std::size_t n = verts.size();
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t prev = (i + n - 1) % n;
    const std::size_t next = (i + 1) % n;
    const double cross =
        Cross2d(verts[i].x_m - verts[prev].x_m, verts[i].y_m - verts[prev].y_m,
                verts[next].x_m - verts[i].x_m, verts[next].y_m - verts[i].y_m);
    if (cross < -kConvexCrossEpsM2) return false;
  }
  return true;
}

PreparedConvex MakePreparedConvexFromCcw(std::vector<FieldPoint2d> verts) {
  PreparedConvex part;
  part.aabb = ComputeAabb(verts);
  const std::size_t n = verts.size();
  part.sat_axes.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t next = (i + 1) % n;
    const double ex = verts[next].x_m - verts[i].x_m;
    const double ey = verts[next].y_m - verts[i].y_m;
    const double len = std::hypot(ex, ey);
    if (len > 0.0) {
      // Outward unit normal for CCW edge (ex, ey) is (ey, -ex) / len.
      part.sat_axes.push_back(FieldPoint2d{.x_m = ey / len, .y_m = -ex / len});
    }
  }
  part.vertices = std::move(verts);
  return part;
}

bool PointInOrOnCcwTriangle(const FieldPoint2d& p, const FieldPoint2d& a,
                            const FieldPoint2d& b, const FieldPoint2d& c,
                            double eps_m2) {
  const double c1 =
      Cross2d(b.x_m - a.x_m, b.y_m - a.y_m, p.x_m - a.x_m, p.y_m - a.y_m);
  const double c2 =
      Cross2d(c.x_m - b.x_m, c.y_m - b.y_m, p.x_m - b.x_m, p.y_m - b.y_m);
  const double c3 =
      Cross2d(a.x_m - c.x_m, a.y_m - c.y_m, p.x_m - c.x_m, p.y_m - c.y_m);
  return c1 >= -eps_m2 && c2 >= -eps_m2 && c3 >= -eps_m2;
}

// Deterministic ear-clipping triangulation of a validated CCW simple polygon.
std::vector<PreparedConvex> TriangulateSimpleCcwPolygon(
    std::span<const FieldPoint2d> verts, std::string_view name) {
  std::vector<std::size_t> idx(verts.size());
  for (std::size_t i = 0; i < verts.size(); ++i) idx[i] = i;

  std::vector<PreparedConvex> triangles;
  triangles.reserve(verts.size() - 2);

  while (idx.size() > talos::config::kMinFieldKeepoutPolygonVertices) {
    bool clipped = false;
    for (int pass = 0; pass < 2 && !clipped; ++pass) {
      const double min_cross = (pass == 0) ? kEarAreaEpsM2 : -kEarAreaEpsM2;
      const std::size_t m = idx.size();
      for (std::size_t i = 0; i < m; ++i) {
        const std::size_t p = idx[(i + m - 1) % m];
        const std::size_t c = idx[i];
        const std::size_t q = idx[(i + 1) % m];
        const double twice_area =
            Cross2d(verts[c].x_m - verts[p].x_m, verts[c].y_m - verts[p].y_m,
                    verts[q].x_m - verts[c].x_m, verts[q].y_m - verts[c].y_m);
        if (twice_area <= min_cross) continue;
        const double eps =
            kPointInTriEpsScale * std::max(1.0, std::abs(twice_area));
        bool contains_other = false;
        for (std::size_t j = 0; j < m; ++j) {
          const std::size_t k = idx[j];
          if (k == p || k == c || k == q) continue;
          if (PointInOrOnCcwTriangle(verts[k], verts[p], verts[c], verts[q],
                                     eps)) {
            contains_other = true;
            break;
          }
        }
        if (contains_other) continue;
        if (twice_area > 2.0 * talos::config::kMinFieldKeepoutPolygonAreaM2) {
          triangles.push_back(
              MakePreparedConvexFromCcw({verts[p], verts[c], verts[q]}));
        }
        idx.erase(idx.begin() + static_cast<std::ptrdiff_t>(i));
        clipped = true;
        break;
      }
    }
    if (!clipped) {
      throw std::invalid_argument("keepout '" + std::string(name) +
                                  "': failed to triangulate polygon");
    }
  }
  const FieldPoint2d& a = verts[idx[0]];
  const FieldPoint2d& b = verts[idx[1]];
  const FieldPoint2d& c = verts[idx[2]];
  const double twice_area =
      Cross2d(b.x_m - a.x_m, b.y_m - a.y_m, c.x_m - b.x_m, c.y_m - b.y_m);
  if (twice_area > 2.0 * talos::config::kMinFieldKeepoutPolygonAreaM2) {
    triangles.push_back(MakePreparedConvexFromCcw({a, b, c}));
  }
  if (triangles.empty()) {
    throw std::invalid_argument("keepout '" + std::string(name) +
                                "': polygon triangulated to zero area");
  }
  return triangles;
}

PreparedKeepout PrepareKeepout(const FieldKeepout& keepout) {
  PreparedKeepout prepared;
  prepared.name = keepout.name;
  if (keepout.kind == FieldKeepoutKind::kBox) {
    const double half_l = keepout.length_m / 2.0;
    const double half_w = keepout.width_m / 2.0;
    const double c = std::cos(keepout.yaw_rad);
    const double s = std::sin(keepout.yaw_rad);
    const double fx = half_l * c;
    const double fy = half_l * s;
    const double lx = -half_w * s;
    const double ly = half_w * c;
    PreparedConvex box;
    box.vertices = {
        FieldPoint2d{.x_m = keepout.x_m + fx + lx,
                     .y_m = keepout.y_m + fy + ly},
        FieldPoint2d{.x_m = keepout.x_m - fx + lx,
                     .y_m = keepout.y_m - fy + ly},
        FieldPoint2d{.x_m = keepout.x_m - fx - lx,
                     .y_m = keepout.y_m - fy - ly},
        FieldPoint2d{.x_m = keepout.x_m + fx - lx,
                     .y_m = keepout.y_m + fy - ly},
    };
    // Opposite edges of a rectangle are parallel, so 2 orthogonal unit axes
    // cover all 4 edge normals for SAT projections.
    box.sat_axes = {
        FieldPoint2d{.x_m = c, .y_m = s},
        FieldPoint2d{.x_m = -s, .y_m = c},
    };
    box.aabb = ComputeAabb(box.vertices);
    prepared.aabb = box.aabb;
    prepared.parts.push_back(std::move(box));
    return prepared;
  }

  std::vector<FieldPoint2d> verts = keepout.vertices;
  if (SignedAreaM2(verts) < 0.0) {
    std::reverse(verts.begin(), verts.end());
  }
  verts = StripCollinearVertices(std::move(verts));
  prepared.aabb = ComputeAabb(verts);
  if (IsConvexCcw(verts)) {
    prepared.parts.push_back(MakePreparedConvexFromCcw(std::move(verts)));
  } else {
    prepared.parts = TriangulateSimpleCcwPolygon(verts, keepout.name);
  }
  return prepared;
}

std::vector<PreparedKeepout> PrepareAllKeepouts(const FieldConfig& field) {
  talos::config::ValidateFieldConfig(field, "[field]");
  std::vector<PreparedKeepout> prepared;
  prepared.reserve(field.keepouts.size());
  for (const FieldKeepout& keepout : field.keepouts) {
    prepared.push_back(PrepareKeepout(keepout));
  }
  return prepared;
}

std::pair<double, double> ProjectOntoAxis(std::span<const FieldPoint2d> verts,
                                          const FieldPoint2d& axis) {
  double min_proj = std::numeric_limits<double>::infinity();
  double max_proj = -std::numeric_limits<double>::infinity();
  for (const FieldPoint2d& p : verts) {
    const double proj = Dot2d(p.x_m, p.y_m, axis.x_m, axis.y_m);
    min_proj = std::min(min_proj, proj);
    max_proj = std::max(max_proj, proj);
  }
  return {min_proj, max_proj};
}

// Exact signed distance between the rotated bumper rectangle `bumper_corners`
// (with orthogonal unit axes `bumper_axes`) and a non-degenerate convex
// polygon `part`:
// - Overlapping (SAT finds no separating axis): returns exact negative minimum
//   translation depth (< 0).
// - Touching or disjoint: returns exact Euclidean distance (>= 0) computed
//   over all vertex-to-edge pairs (covers face-to-face, vertex-to-edge, and
//   corner-to-corner cases without approximation).
double SignedDistanceBoxToConvexM(
    const std::array<FieldPoint2d, kBoxCornerCount>& bumper_corners,
    const std::array<FieldPoint2d, kBoxSatAxisCount>& bumper_axes,
    const PreparedConvex& part) {
  double max_sep_m = -std::numeric_limits<double>::infinity();
  const auto test_axis = [&](const FieldPoint2d& axis) {
    const auto [min_a, max_a] = ProjectOntoAxis(bumper_corners, axis);
    const auto [min_b, max_b] = ProjectOntoAxis(part.vertices, axis);
    const double sep = std::max(min_b - max_a, min_a - max_b);
    max_sep_m = std::max(max_sep_m, sep);
  };
  for (const FieldPoint2d& axis : bumper_axes) test_axis(axis);
  for (const FieldPoint2d& axis : part.sat_axes) test_axis(axis);

  if (max_sep_m < -kTouchToleranceM) {
    return max_sep_m;
  }
  if (max_sep_m <= 0.0) {
    return 0.0;
  }

  double min_dist_sq_m2 = std::numeric_limits<double>::infinity();
  const std::size_t m = part.vertices.size();
  for (const FieldPoint2d& a : bumper_corners) {
    for (std::size_t j = 0; j < m; ++j) {
      const std::size_t j_next = (j + 1) % m;
      min_dist_sq_m2 = std::min(
          min_dist_sq_m2,
          PointToSegmentDistSqM2(a, part.vertices[j], part.vertices[j_next]));
    }
  }
  for (const FieldPoint2d& b : part.vertices) {
    for (std::size_t i = 0; i < kBoxCornerCount; ++i) {
      const std::size_t i_next = (i + 1) % kBoxCornerCount;
      min_dist_sq_m2 = std::min(
          min_dist_sq_m2,
          PointToSegmentDistSqM2(b, bumper_corners[i], bumper_corners[i_next]));
    }
  }
  return std::sqrt(min_dist_sq_m2);
}

FootprintClearanceResult ComputePoseClearancePrepared(
    const FootprintPose2d& pose, const RectangularFootprint& footprint,
    double field_length_m, double field_width_m,
    std::span<const PreparedKeepout> keepouts, double margin_m) {
  const std::array<FieldPoint2d, kBoxCornerCount> corners =
      ComputeFootprintCorners(pose, footprint);
  const Aabb2d bumper_aabb = ComputeAabb(corners);
  const double c = std::cos(pose.yaw_rad);
  const double s = std::sin(pose.yaw_rad);
  const std::array<FieldPoint2d, kBoxSatAxisCount> bumper_axes = {
      FieldPoint2d{.x_m = c, .y_m = s},
      FieldPoint2d{.x_m = -s, .y_m = c},
  };

  // Exact signed distance from the 4 rotated bumper corners to the 4 floor
  // perimeter walls, half a field dimension either side of the origin.
  const double half_length_m = 0.5 * field_length_m;
  const double half_width_m = 0.5 * field_width_m;
  const auto snap_touch = [](double d_m) {
    return std::abs(d_m) <= kTouchToleranceM ? 0.0 : d_m;
  };
  double best_clearance_m = snap_touch(half_length_m + bumper_aabb.min_x_m);
  std::string_view best_structure = kFieldPerimeterXMinName;

  const auto update_best = [&](double clearance_m, std::string_view name) {
    if (clearance_m < best_clearance_m) {
      best_clearance_m = clearance_m;
      best_structure = name;
    }
  };
  update_best(snap_touch(half_length_m - bumper_aabb.max_x_m),
              kFieldPerimeterXMaxName);
  update_best(snap_touch(half_width_m + bumper_aabb.min_y_m),
              kFieldPerimeterYMinName);
  update_best(snap_touch(half_width_m - bumper_aabb.max_y_m),
              kFieldPerimeterYMaxName);

  for (const PreparedKeepout& keepout : keepouts) {
    if (best_clearance_m >= 0.0) {
      const double aabb_dist_sq = AabbDistanceSqM2(bumper_aabb, keepout.aabb);
      if (aabb_dist_sq > best_clearance_m * best_clearance_m) continue;
    }
    double keepout_clearance_m = std::numeric_limits<double>::infinity();
    for (const PreparedConvex& part : keepout.parts) {
      if (best_clearance_m >= 0.0 && keepout_clearance_m >= 0.0) {
        const double part_aabb_dist_sq =
            AabbDistanceSqM2(bumper_aabb, part.aabb);
        const double prune_bound_m =
            std::min(best_clearance_m, keepout_clearance_m);
        if (part_aabb_dist_sq > prune_bound_m * prune_bound_m) continue;
      }
      const double dist_m =
          SignedDistanceBoxToConvexM(corners, bumper_axes, part);
      keepout_clearance_m = std::min(keepout_clearance_m, dist_m);
    }
    update_best(keepout_clearance_m, keepout.name);
  }

  return FootprintClearanceResult{
      .min_clearance_m = best_clearance_m,
      .collided = best_clearance_m < 0.0,
      .below_margin = best_clearance_m < margin_m,
      .structure_name = std::string(best_structure),
      .pose = pose,
  };
}

}  // namespace

std::array<FieldPoint2d, 4> ComputeFootprintCorners(
    const FootprintPose2d& pose, const RectangularFootprint& footprint) {
  ValidatePose(pose, "ComputeFootprintCorners");
  ValidateFootprintDimensions(footprint);
  const double half_l = footprint.length_m / 2.0;
  const double half_w = footprint.width_m / 2.0;
  const double c = std::cos(pose.yaw_rad);
  const double s = std::sin(pose.yaw_rad);
  const double fx = half_l * c;
  const double fy = half_l * s;
  const double lx = -half_w * s;
  const double ly = half_w * c;
  const std::array<FieldPoint2d, kBoxCornerCount> corners = {
      FieldPoint2d{.x_m = pose.x_m + fx + lx, .y_m = pose.y_m + fy + ly},
      FieldPoint2d{.x_m = pose.x_m - fx + lx, .y_m = pose.y_m - fy + ly},
      FieldPoint2d{.x_m = pose.x_m - fx - lx, .y_m = pose.y_m - fy - ly},
      FieldPoint2d{.x_m = pose.x_m + fx - lx, .y_m = pose.y_m + fy - ly},
  };
  for (const FieldPoint2d& corner : corners) {
    if (!std::isfinite(corner.x_m) || !std::isfinite(corner.y_m)) {
      throw std::invalid_argument(
          "ComputeFootprintCorners: rotated bumper corners overflow finite "
          "range");
    }
  }
  return corners;
}

FootprintClearanceResult ComputeFootprintClearance(
    const FootprintPose2d& pose, const RectangularFootprint& footprint,
    const FieldConfig& field, double margin_m) {
  ValidatePose(pose, "ComputeFootprintClearance");
  ValidateFootprintDimensions(footprint);
  ValidateMarginM(margin_m);
  const std::vector<PreparedKeepout> keepouts = PrepareAllKeepouts(field);
  return ComputePoseClearancePrepared(pose, footprint, field.length_m,
                                      field.width_m, keepouts, margin_m);
}

FootprintClearanceEvaluation EvaluateFootprintClearance(
    std::span<const FootprintPose2d> poses,
    const RectangularFootprint& footprint, const FieldConfig& field,
    double margin_m) {
  if (poses.empty()) {
    throw std::invalid_argument(
        "EvaluateFootprintClearance: poses must be non-empty");
  }
  ValidateFootprintDimensions(footprint);
  ValidateMarginM(margin_m);
  const std::vector<PreparedKeepout> keepouts = PrepareAllKeepouts(field);

  FootprintClearanceEvaluation eval;
  eval.min_clearance_m = std::numeric_limits<double>::infinity();
  eval.samples.reserve(poses.size());

  bool in_span = false;
  FootprintClearanceSpan active_span;

  for (std::size_t i = 0; i < poses.size(); ++i) {
    ValidatePose(poses[i],
                 "EvaluateFootprintClearance poses[" + std::to_string(i) + "]");
    const FootprintClearanceResult res = ComputePoseClearancePrepared(
        poses[i], footprint, field.length_m, field.width_m, keepouts, margin_m);

    if (res.min_clearance_m < eval.min_clearance_m) {
      eval.min_clearance_m = res.min_clearance_m;
      eval.collided = res.collided;
      eval.below_margin = res.below_margin;
      eval.structure_name = res.structure_name;
      eval.worst_sample_index = i;
      eval.worst_pose = poses[i];
    }

    if (res.below_margin) {
      if (!in_span) {
        in_span = true;
        active_span = FootprintClearanceSpan{
            .start_index = i,
            .end_index = i,
            .min_clearance_m = res.min_clearance_m,
            .collided = res.collided,
            .worst_sample_index = i,
            .structure_name = res.structure_name,
        };
      } else {
        active_span.end_index = i;
        if (res.min_clearance_m < active_span.min_clearance_m) {
          active_span.min_clearance_m = res.min_clearance_m;
          active_span.collided = res.collided;
          active_span.worst_sample_index = i;
          active_span.structure_name = res.structure_name;
        }
      }
    } else if (in_span) {
      eval.low_clearance_spans.push_back(std::move(active_span));
      in_span = false;
    }

    eval.samples.push_back(FootprintClearanceSample{
        .sample_index = i,
        .pose = poses[i],
        .clearance_m = res.min_clearance_m,
        .collided = res.collided,
        .below_margin = res.below_margin,
        .structure_name = res.structure_name,
    });
  }

  if (in_span) {
    eval.low_clearance_spans.push_back(std::move(active_span));
  }
  return eval;
}

}  // namespace talos::geometry
