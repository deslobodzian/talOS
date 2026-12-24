#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "frc/trajectory/spatial_gate.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/spatial_path_internal.h"
#include "frc/trajectory/trajectory.h"

namespace frc::trajectory::detail {
namespace {

constexpr double kGateBoundaryEpsM = 1e-4;
constexpr double kGateDirectionEpsM = 1e-6;
constexpr double kMinGateCorridorM = 0.01;
constexpr double kMaxGatePostExitBlendM = 0.50;
constexpr double kGateEntrySettleFrac = 0.25;
constexpr double kMaxGateEntrySettleM = 0.20;
constexpr double kGateExitHoldFrac = 0.50;
constexpr double kMaxGateExitHoldM = 0.25;
constexpr double kGateWeightScaleNumeratorRad = 0.8;
constexpr double kGateWeightScaleMinTolRad = 0.05;
constexpr double kMinGateHeadingWeightScale = 5.0;
constexpr double kMaxGateHeadingWeightScale = 16.0;
constexpr double kSegmentClipEps = 1e-12;

struct RawGateTraversal {
  std::size_t gate_index = 0;
  std::size_t idx_enter = 0;
  std::size_t idx_exit = 0;
  bool forward = true;
  double selected_heading_rad = 0.0;
};

// Liang-Barsky test: returns true iff segment (a0, b0)->(a1, b1) intersects
// axis-aligned box [a_min, a_max] x [b_min, b_max].
bool SegmentIntersectsBox(double a0, double b0, double a1, double b1,
                          double a_min, double a_max, double b_min,
                          double b_max) noexcept {
  double t0 = 0.0;
  double t1 = 1.0;
  const double da = a1 - a0;
  const double db = b1 - b0;
  const auto clip = [&](double p, double q) noexcept {
    if (std::abs(p) <= kSegmentClipEps) return q >= 0.0;
    const double r = q / p;
    if (p < 0.0) {
      if (r > t1) return false;
      if (r > t0) t0 = r;
    } else {
      if (r < t0) return false;
      if (r < t1) t1 = r;
    }
    return true;
  };
  return clip(-da, a0 - a_min) && clip(da, a_max - a0) &&
         clip(-db, b0 - b_min) && clip(db, b_max - b0) && t0 <= t1;
}

double SmoothStep(double u) noexcept {
  const double c = std::clamp(u, 0.0, 1.0);
  return c * c * (3.0 - 2.0 * c);
}

double GateHeadingWeightScale(double heading_tolerance_rad) noexcept {
  const double denom =
      std::max(heading_tolerance_rad, kGateWeightScaleMinTolRad);
  return std::clamp(kGateWeightScaleNumeratorRad / denom,
                    kMinGateHeadingWeightScale, kMaxGateHeadingWeightScale);
}

double SelectNearestHeadingUnwrapped(
    double reference_unwrapped_rad,
    std::span<const double> allowed_headings_rad) noexcept {
  double best_diff = std::numeric_limits<double>::infinity();
  for (const double allowed : allowed_headings_rad) {
    const double diff = WrapAngle(allowed - reference_unwrapped_rad);
    if (std::abs(diff) < std::abs(best_diff)) {
      best_diff = diff;
    }
  }
  return reference_unwrapped_rad + best_diff;
}

}  // namespace

void ValidateSpatialGates(std::span<const SpatialGate> gates) {
  for (std::size_t i = 0; i < gates.size(); ++i) {
    const SpatialGate& g = gates[i];
    const std::string prefix = "SpatialPath: gate " + std::to_string(i);
    if (!(std::isfinite(g.entry_x_m) && std::isfinite(g.entry_y_m) &&
          std::isfinite(g.exit_x_m) && std::isfinite(g.exit_y_m))) {
      throw std::invalid_argument(prefix + " has non-finite endpoint");
    }
    if (std::abs(g.entry_x_m) > kMaxCoordinate_m ||
        std::abs(g.entry_y_m) > kMaxCoordinate_m ||
        std::abs(g.exit_x_m) > kMaxCoordinate_m ||
        std::abs(g.exit_y_m) > kMaxCoordinate_m) {
      throw std::invalid_argument(prefix +
                                  " endpoint exceeds kMaxCoordinate_m");
    }
    const double len_m =
        std::hypot(g.exit_x_m - g.entry_x_m, g.exit_y_m - g.entry_y_m);
    if (!(std::isfinite(len_m) && len_m >= kMinChord_m)) {
      throw std::invalid_argument(prefix +
                                  " entry and exit points are coincident");
    }
    if (!(std::isfinite(g.corridor_left_m) && g.corridor_left_m > 0.0)) {
      throw std::invalid_argument(prefix +
                                  " corridor_left_m must be finite positive");
    }
    if (!(std::isfinite(g.corridor_right_m) && g.corridor_right_m > 0.0)) {
      throw std::invalid_argument(prefix +
                                  " corridor_right_m must be finite positive");
    }
    if (g.allowed_headings_rad.empty()) {
      throw std::invalid_argument(prefix +
                                  " allowed_headings_rad must be non-empty");
    }
    for (const double h : g.allowed_headings_rad) {
      if (!std::isfinite(h)) {
        throw std::invalid_argument(prefix +
                                    " allowed_headings_rad must be finite");
      }
    }
    if (!(std::isfinite(g.heading_tolerance_rad) &&
          g.heading_tolerance_rad >= 0.0 &&
          g.heading_tolerance_rad <= std::numbers::pi)) {
      throw std::invalid_argument(
          prefix + " heading_tolerance_rad must be finite in [0, pi]");
    }
    if (g.max_linear_mps &&
        !(std::isfinite(*g.max_linear_mps) && *g.max_linear_mps > 0.0)) {
      throw std::invalid_argument(prefix +
                                  " max_linear_mps must be finite positive");
    }
    if (g.pre_entry_align_m &&
        !(std::isfinite(*g.pre_entry_align_m) && *g.pre_entry_align_m >= 0.0)) {
      throw std::invalid_argument(
          prefix + " pre_entry_align_m must be finite and non-negative");
    }
  }
}

std::vector<SpatialGateTraversal> ApplySpatialGates(
    std::vector<SpatialSample>& samples, std::span<const SpatialGate> gates) {
  std::vector<SpatialGateTraversal> resolved;
  if (samples.empty() || gates.empty()) return resolved;

  const std::size_t n = samples.size();
  std::vector<double> orig_heading(n, 0.0);
  for (std::size_t k = 0; k < n; ++k) {
    orig_heading[k] = samples[k].heading_rad;
  }

  std::vector<RawGateTraversal> raw_traversals;
  std::vector<bool> inside(n, false);
  std::vector<double> local_a(n, 0.0);
  std::vector<double> local_b(n, 0.0);

  for (std::size_t gi = 0; gi < gates.size(); ++gi) {
    const SpatialGate& g = gates[gi];
    const double dx_g = g.exit_x_m - g.entry_x_m;
    const double dy_g = g.exit_y_m - g.entry_y_m;
    const double len_m = std::hypot(dx_g, dy_g);
    const double ux = dx_g / len_m;
    const double uy = dy_g / len_m;
    const double nx = -uy;
    const double ny = ux;
    const double a_min = -kGateBoundaryEpsM;
    const double a_max = len_m + kGateBoundaryEpsM;
    const double b_min = -g.corridor_right_m - kGateBoundaryEpsM;
    const double b_max = g.corridor_left_m + kGateBoundaryEpsM;

    for (std::size_t k = 0; k < n; ++k) {
      const double rx = samples[k].x_m - g.entry_x_m;
      const double ry = samples[k].y_m - g.entry_y_m;
      local_a[k] = rx * ux + ry * uy;
      local_b[k] = rx * nx + ry * ny;
      inside[k] = (local_a[k] >= a_min && local_a[k] <= a_max &&
                   local_b[k] >= b_min && local_b[k] <= b_max);
    }
    for (std::size_t k = 0; k + 1 < n; ++k) {
      if (!inside[k] && !inside[k + 1] &&
          SegmentIntersectsBox(local_a[k], local_b[k], local_a[k + 1],
                               local_b[k + 1], a_min, a_max, b_min, b_max)) {
        inside[k] = true;
        inside[k + 1] = true;
      }
    }

    std::size_t k = 0;
    while (k < n) {
      if (!inside[k]) {
        ++k;
        continue;
      }
      const std::size_t idx_enter = k;
      while (k + 1 < n && inside[k + 1]) {
        ++k;
      }
      const std::size_t idx_exit = k;
      ++k;

      bool forward = true;
      const double da = local_a[idx_exit] - local_a[idx_enter];
      if (std::abs(da) > kGateDirectionEpsM) {
        forward = da >= 0.0;
      } else {
        double tangent_dot = 0.0;
        for (std::size_t j = idx_enter; j <= idx_exit; ++j) {
          tangent_dot += std::cos(samples[j].tangent_rad) * ux +
                         std::sin(samples[j].tangent_rad) * uy;
        }
        forward = tangent_dot >= 0.0;
      }

      double heading_sum = 0.0;
      for (std::size_t j = idx_enter; j <= idx_exit; ++j) {
        heading_sum += orig_heading[j];
      }
      const double mean_psi =
          heading_sum / static_cast<double>(idx_exit - idx_enter + 1U);
      const double selected_psi =
          SelectNearestHeadingUnwrapped(mean_psi, g.allowed_headings_rad);

      raw_traversals.push_back(RawGateTraversal{
          .gate_index = gi,
          .idx_enter = idx_enter,
          .idx_exit = idx_exit,
          .forward = forward,
          .selected_heading_rad = selected_psi,
      });
    }
  }

  if (raw_traversals.empty()) return resolved;

  std::stable_sort(raw_traversals.begin(), raw_traversals.end(),
                   [](const RawGateTraversal& a, const RawGateTraversal& b) {
                     if (a.idx_enter != b.idx_enter) {
                       return a.idx_enter < b.idx_enter;
                     }
                     if (a.idx_exit != b.idx_exit) {
                       return a.idx_exit < b.idx_exit;
                     }
                     return a.gate_index < b.gate_index;
                   });

  std::vector<bool> in_gate(n, false);
  std::vector<bool> heading_modified(n, false);
  resolved.reserve(raw_traversals.size());

  for (std::size_t ti = 0; ti < raw_traversals.size(); ++ti) {
    const RawGateTraversal& tr = raw_traversals[ti];
    const SpatialGate& g = gates[tr.gate_index];
    const double dx_g = g.exit_x_m - g.entry_x_m;
    const double dy_g = g.exit_y_m - g.entry_y_m;
    const double len_m = std::hypot(dx_g, dy_g);
    const double nx = -dy_g / len_m;
    const double ny = dx_g / len_m;

    const double weight_scale = GateHeadingWeightScale(g.heading_tolerance_rad);
    const double align_m =
        g.pre_entry_align_m.value_or(kDefaultGatePreEntryAlignM);
    const double release_m = std::min(align_m, kMaxGatePostExitBlendM);

    // 1. Apply asymmetric corridors and optional speed cap on [enter, exit].
    for (std::size_t k = tr.idx_enter; k <= tr.idx_exit; ++k) {
      const double b = (samples[k].x_m - g.entry_x_m) * nx +
                       (samples[k].y_m - g.entry_y_m) * ny;
      const double d_plus = std::max(kMinGateCorridorM, g.corridor_left_m - b);
      const double d_minus =
          std::max(kMinGateCorridorM, g.corridor_right_m + b);
      if (tr.forward) {
        samples[k].corridor_left_m =
            std::min(samples[k].corridor_left_m, d_plus);
        samples[k].corridor_right_m =
            std::min(samples[k].corridor_right_m, d_minus);
      } else {
        samples[k].corridor_left_m =
            std::min(samples[k].corridor_left_m, d_minus);
        samples[k].corridor_right_m =
            std::min(samples[k].corridor_right_m, d_plus);
      }
      samples[k].corridor_m =
          std::min(samples[k].corridor_left_m, samples[k].corridor_right_m);
      if (g.max_linear_mps) {
        samples[k].max_linear_mps =
            std::min(samples[k].max_linear_mps, *g.max_linear_mps);
      }
    }

    // 2. Pre-entry heading alignment ramp and elevated heading weight.
    if (align_m > 0.0 && tr.idx_enter > 0) {
      double s_min_bound = 0.0;
      std::size_t idx_min_bound = 0;
      if (ti > 0) {
        const std::size_t prev_exit = raw_traversals[ti - 1].idx_exit;
        if (prev_exit < tr.idx_enter) {
          const double prev_align =
              gates[raw_traversals[ti - 1].gate_index]
                  .pre_entry_align_m.value_or(kDefaultGatePreEntryAlignM);
          const double prev_release =
              std::min(prev_align, kMaxGatePostExitBlendM);
          const double gap_m =
              samples[tr.idx_enter].s_m - samples[prev_exit].s_m;
          if (gap_m < align_m + prev_release) {
            s_min_bound = samples[prev_exit].s_m +
                          gap_m * (prev_release / (align_m + prev_release));
          } else {
            s_min_bound = samples[prev_exit].s_m;
          }
          idx_min_bound = prev_exit;
        } else {
          s_min_bound = samples[tr.idx_enter].s_m;
          idx_min_bound = tr.idx_enter;
        }
      }
      const double s_enter = samples[tr.idx_enter].s_m;
      const double s_align_start = std::max(s_min_bound, s_enter - align_m);
      std::size_t idx_align = tr.idx_enter;
      while (idx_align > idx_min_bound &&
             samples[idx_align - 1].s_m >= s_align_start) {
        --idx_align;
      }
      if (idx_align > idx_min_bound && samples[idx_align].s_m > s_align_start &&
          samples[idx_align - 1].s_m >= s_min_bound) {
        --idx_align;
      }
      const double span_m = s_enter - samples[idx_align].s_m;
      if (span_m > kMinChord_m) {
        // Complete the heading transition slightly ahead of `s_enter` so
        // closed-loop tracking settles cleanly within `heading_tolerance_rad`
        // before the robot enters the physical gate.
        const double settle_m =
            std::min(kGateEntrySettleFrac * span_m, kMaxGateEntrySettleM);
        const double ramp_span_m = std::max(kMinChord_m, span_m - settle_m);
        const double s_ramp_end = s_enter - settle_m;
        for (std::size_t k = idx_align; k < tr.idx_enter; ++k) {
          if (in_gate[k]) continue;
          const double s_k = samples[k].s_m;
          if (s_k >= s_ramp_end) {
            samples[k].heading_rad = tr.selected_heading_rad;
            samples[k].heading_weight_scale =
                std::max(samples[k].heading_weight_scale, weight_scale);
          } else {
            const double u = (s_k - samples[idx_align].s_m) / ramp_span_m;
            const double smooth = SmoothStep(u);
            samples[k].heading_rad = (1.0 - smooth) * samples[k].heading_rad +
                                     smooth * tr.selected_heading_rad;
            samples[k].heading_weight_scale =
                std::max(samples[k].heading_weight_scale,
                         1.0 + smooth * (weight_scale - 1.0));
          }
          heading_modified[k] = true;
        }
      }
    }

    // 3. Hold selected heading and elevated weight strictly inside the gate.
    for (std::size_t k = tr.idx_enter; k <= tr.idx_exit; ++k) {
      samples[k].heading_rad = tr.selected_heading_rad;
      samples[k].heading_weight_scale =
          std::max(samples[k].heading_weight_scale, weight_scale);
      in_gate[k] = true;
      heading_modified[k] = true;
    }

    // 4. Smooth post-exit heading release back to the spline heading.
    if (release_m > 0.0 && tr.idx_exit + 1 < n) {
      double s_max_bound = samples.back().s_m;
      std::size_t idx_max_bound = n - 1;
      if (ti + 1 < raw_traversals.size()) {
        const std::size_t next_enter = raw_traversals[ti + 1].idx_enter;
        if (next_enter > tr.idx_exit) {
          const double next_align =
              gates[raw_traversals[ti + 1].gate_index]
                  .pre_entry_align_m.value_or(kDefaultGatePreEntryAlignM);
          const double gap_m =
              samples[next_enter].s_m - samples[tr.idx_exit].s_m;
          if (gap_m < release_m + next_align) {
            s_max_bound = samples[tr.idx_exit].s_m +
                          gap_m * (release_m / (release_m + next_align));
          } else {
            s_max_bound = samples[next_enter].s_m;
          }
          idx_max_bound = next_enter;
        } else {
          s_max_bound = samples[tr.idx_exit].s_m;
          idx_max_bound = tr.idx_exit;
        }
      }
      const double s_exit = samples[tr.idx_exit].s_m;
      const double s_rel_end = std::min(s_max_bound, s_exit + release_m);
      std::size_t idx_rel = tr.idx_exit;
      while (idx_rel < idx_max_bound && samples[idx_rel + 1].s_m <= s_rel_end) {
        ++idx_rel;
      }
      const double span_m = samples[idx_rel].s_m - s_exit;
      if (span_m > kMinChord_m) {
        // Hold locked heading briefly past `s_exit` so MPCC's lookahead
        // horizon does not pre-rotate the robot before clearing the gate exit.
        const double hold_m =
            std::min(kGateExitHoldFrac * span_m, kMaxGateExitHoldM);
        const double s_hold_end = s_exit + hold_m;
        const double blend_span_m = std::max(kMinChord_m, span_m - hold_m);
        for (std::size_t k = tr.idx_exit + 1; k <= idx_rel; ++k) {
          if (in_gate[k]) continue;
          const double s_k = samples[k].s_m;
          if (s_k <= s_hold_end) {
            samples[k].heading_rad = tr.selected_heading_rad;
            samples[k].heading_weight_scale =
                std::max(samples[k].heading_weight_scale, weight_scale);
          } else {
            const double u = (s_k - s_hold_end) / blend_span_m;
            const double smooth = SmoothStep(u);
            samples[k].heading_rad = (1.0 - smooth) * tr.selected_heading_rad +
                                     smooth * orig_heading[k];
            samples[k].heading_weight_scale =
                std::max(samples[k].heading_weight_scale,
                         1.0 + (1.0 - smooth) * (weight_scale - 1.0));
          }
          heading_modified[k] = true;
        }
      }
    }

    resolved.push_back(SpatialGateTraversal{
        .gate_index = tr.gate_index,
        .name = g.name,
        .s_enter_m = samples[tr.idx_enter].s_m,
        .s_exit_m = samples[tr.idx_exit].s_m,
        .forward = tr.forward,
        .selected_heading_rad = tr.selected_heading_rad,
    });
  }

  // Recompute dheading_ds across gate interiors (exact 0) and modified ramps.
  for (std::size_t k = 0; k < n; ++k) {
    if (in_gate[k]) {
      samples[k].dheading_ds = 0.0;
      continue;
    }
    const bool touches_modified = heading_modified[k] ||
                                  (k > 0 && heading_modified[k - 1]) ||
                                  (k + 1 < n && heading_modified[k + 1]);
    if (!touches_modified) continue;
    const std::size_t k_lo = (k > 0) ? (k - 1) : 0;
    const std::size_t k_hi = (k + 1 < n) ? (k + 1) : (n - 1);
    const double ds = samples[k_hi].s_m - samples[k_lo].s_m;
    samples[k].dheading_ds =
        (ds > kMinChord_m)
            ? (samples[k_hi].heading_rad - samples[k_lo].heading_rad) / ds
            : 0.0;
  }

  return resolved;
}

}  // namespace frc::trajectory::detail
