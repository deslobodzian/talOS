#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <variant>

#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/mpcc_controller_admm_internal.h"
#include "frc/trajectory/mpcc_controller_internal.h"

namespace frc::trajectory {
namespace {

struct HalfSpace2D {
  double ax = 0.0;
  double ay = 0.0;
  double rhs = 0.0;  // feasible region: ax * x + ay * y >= rhs
  double weight = 0.0;
};

double ProxObjective2D(double x, double y, double px, double py, double rho,
                       const std::array<HalfSpace2D, 4>& hs,
                       int count) noexcept {
  const double dx = x - px;
  const double dy = y - py;
  double val = 0.5 * rho * (dx * dx + dy * dy);
  for (int i = 0; i < count; ++i) {
    const double viol = hs[i].rhs - (hs[i].ax * x + hs[i].ay * y);
    if (viol > 0.0) val += hs[i].weight * viol;
  }
  return val;
}

void ProjectOntoLine(double qx, double qy, const HalfSpace2D& line, double& ox,
                     double& oy) noexcept {
  const double delta = line.rhs - (line.ax * qx + line.ay * qy);
  ox = qx + delta * line.ax;
  oy = qy + delta * line.ay;
}

// Exact closed-form 2D proximal operator for soft corridor band + up to 2 soft
// obstacle half-spaces. Strictly convex, unconditionally feasible, 0 heap
// allocations.
void ProjectPositionSoft2D(double px, double py, double rho, double ref_x,
                           double ref_y, double nx, double ny,
                           double corridor_left_m, double corridor_right_m,
                           double w_corr, const std::array<double, 2>& obs_ax,
                           const std::array<double, 2>& obs_ay,
                           const std::array<double, 2>& obs_rhs, int obs_count,
                           double w_obs, double& out_x,
                           double& out_y) noexcept {
  if (obs_count == 0) {
    const double e = nx * (px - ref_x) + ny * (py - ref_y);
    const double tau = w_corr / rho;
    double e_star = e;
    if (e > corridor_left_m) {
      e_star = std::max(corridor_left_m, e - tau);
    } else if (e < -corridor_right_m) {
      e_star = std::min(-corridor_right_m, e + tau);
    }
    const double shift = e_star - e;
    out_x = px + shift * nx;
    out_y = py + shift * ny;
    return;
  }

  const double n_dot_ref = nx * ref_x + ny * ref_y;
  std::array<HalfSpace2D, 4> hs{};
  hs[0] = {-nx, -ny, -(n_dot_ref + corridor_left_m), w_corr};
  hs[1] = {nx, ny, n_dot_ref - corridor_right_m, w_corr};
  for (int j = 0; j < obs_count; ++j) {
    hs[2 + j] = {obs_ax[j], obs_ay[j], obs_rhs[j], w_obs};
  }
  const int total_hs = 2 + obs_count;

  double best_x = px;
  double best_y = py;
  double best_val = ProxObjective2D(px, py, px, py, rho, hs, total_hs);

  auto try_point = [&](double cx, double cy) noexcept {
    const double v = ProxObjective2D(cx, cy, px, py, rho, hs, total_hs);
    if (v < best_val) {
      best_val = v;
      best_x = cx;
      best_y = cy;
    }
  };

  const double inv_rho = 1.0 / rho;
  const std::array<double, 3> corr_sg = {-w_corr, 0.0, w_corr};
  const int obs_combos = (obs_count == 1) ? 2 : 4;

  // 1. Interior smooth candidates (0 active kink lines).
  for (const double sc : corr_sg) {
    for (int mask = 0; mask < obs_combos; ++mask) {
      double gx = sc * nx;
      double gy = sc * ny;
      for (int j = 0; j < obs_count; ++j) {
        if ((mask & (1 << j)) != 0) {
          gx += w_obs * obs_ax[j];
          gy += w_obs * obs_ay[j];
        }
      }
      try_point(px + inv_rho * gx, py + inv_rho * gy);
    }
  }

  // 2. Single active kink line: corridor walls.
  for (int ci = 0; ci < 2; ++ci) {
    for (int mask = 0; mask < obs_combos; ++mask) {
      double gx = 0.0;
      double gy = 0.0;
      for (int j = 0; j < obs_count; ++j) {
        if ((mask & (1 << j)) != 0) {
          gx += w_obs * obs_ax[j];
          gy += w_obs * obs_ay[j];
        }
      }
      double cx = 0.0;
      double cy = 0.0;
      ProjectOntoLine(px + inv_rho * gx, py + inv_rho * gy, hs[ci], cx, cy);
      try_point(cx, cy);
    }
  }

  // 3. Single active kink line: obstacle lines.
  for (int j = 0; j < obs_count; ++j) {
    const int other_obs = 1 - j;
    const int other_combos = (obs_count == 2) ? 2 : 1;
    for (const double sc : corr_sg) {
      for (int om = 0; om < other_combos; ++om) {
        double gx = sc * nx;
        double gy = sc * ny;
        if (obs_count == 2 && om == 1) {
          gx += w_obs * obs_ax[other_obs];
          gy += w_obs * obs_ay[other_obs];
        }
        double cx = 0.0;
        double cy = 0.0;
        ProjectOntoLine(px + inv_rho * gx, py + inv_rho * gy, hs[2 + j], cx,
                        cy);
        try_point(cx, cy);
      }
    }
  }

  // 4. Pairwise intersections of non-parallel lines.
  for (int i = 0; i < total_hs; ++i) {
    for (int j = i + 1; j < total_hs; ++j) {
      if (i == 0 && j == 1) continue;
      const double det = hs[i].ax * hs[j].ay - hs[i].ay * hs[j].ax;
      if (std::abs(det) <= 1e-9) continue;
      const double ix = (hs[i].rhs * hs[j].ay - hs[i].ay * hs[j].rhs) / det;
      const double iy = (hs[i].ax * hs[j].rhs - hs[i].rhs * hs[j].ax) / det;
      try_point(ix, iy);
    }
  }

  out_x = best_x;
  out_y = best_y;
}

}  // namespace

MpccController::StateMat MpccController::StageRhoXMat(int k) const noexcept {
  const detail::AdmmRhoWeights rho =
      detail::MakeAdmmRhoWeights(config_.admm_rho);
  StateMat m = StateMat::Zero();
  const StageConstraint& st = ws_.stage[k];
  if (st.obs_count == 0) {
    m(0, 0) = rho.rho_p * st.nx * st.nx;
    m(0, 1) = rho.rho_p * st.nx * st.ny;
    m(1, 0) = m(0, 1);
    m(1, 1) = rho.rho_p * st.ny * st.ny;
  } else {
    m(0, 0) = rho.rho_p;
    m(1, 1) = rho.rho_p;
  }
  m(3, 3) = rho.rho_v;
  m(4, 4) = rho.rho_v;
  m(5, 5) = rho.rho_w;
  m(6, 6) = rho.rho_s;
  return m;
}

MpccController::StateVec MpccController::ApplyStageRhoX(
    int k, const StateVec& v) const noexcept {
  const detail::AdmmRhoWeights rho =
      detail::MakeAdmmRhoWeights(config_.admm_rho);
  StateVec out = StateVec::Zero();
  const StageConstraint& st = ws_.stage[k];
  if (st.obs_count == 0) {
    const double vn = st.nx * v(0) + st.ny * v(1);
    out(0) = rho.rho_p * vn * st.nx;
    out(1) = rho.rho_p * vn * st.ny;
  } else {
    out(0) = rho.rho_p * v(0);
    out(1) = rho.rho_p * v(1);
  }
  out(3) = rho.rho_v * v(3);
  out(4) = rho.rho_v * v(4);
  out(5) = rho.rho_w * v(5);
  out(6) = rho.rho_s * v(6);
  return out;
}

void MpccController::ProjectStates(const StateVec& x0, double s0,
                                   double active_end_s, double w_max_global,
                                   double& r_prim, double& r_dual,
                                   double& norm_prim, double& norm_dual,
                                   bool& nonfinite) noexcept {
  const double rho_p = detail::MakeAdmmRhoWeights(config_.admm_rho).rho_p;
  ws_.z_x[0] = x0;
  ws_.y_x[0].setZero();
  for (int k = 1; k <= kN && !nonfinite; ++k) {
    ws_.z_x_prev[k] = ws_.z_x[k];
    const StateVec x_hat = detail::kAdmmRelax * ws_.x[k] +
                           (1.0 - detail::kAdmmRelax) * ws_.z_x_prev[k];
    const StateVec x_tilde = x_hat + ws_.y_x[k];
    if (!x_tilde.allFinite()) {
      nonfinite = true;
      break;
    }
    const StageConstraint& st = ws_.stage[k];

    double zx = x_tilde(0);
    double zy = x_tilde(1);
    double yx_new = 0.0;
    double yy_new = 0.0;
    if (st.obs_count == 0) {
      const double x_n = st.nx * ws_.x[k](0) + st.ny * ws_.x[k](1);
      const double z_prev_n =
          st.nx * ws_.z_x_prev[k](0) + st.ny * ws_.z_x_prev[k](1);
      const double y_prev_n = st.nx * ws_.y_x[k](0) + st.ny * ws_.y_x[k](1);
      const double x_hat_n =
          detail::kAdmmRelax * x_n + (1.0 - detail::kAdmmRelax) * z_prev_n;
      const double ref_n = st.nx * st.ref_x + st.ny * st.ref_y;
      const double e = (x_hat_n + y_prev_n) - ref_n;
      const double tau = config_.corridor_slack_weight / rho_p;
      double e_star = e;
      if (e > st.corridor_left_m) {
        e_star = std::max(st.corridor_left_m, e - tau);
      } else if (e < -st.corridor_right_m) {
        e_star = std::min(-st.corridor_right_m, e + tau);
      }
      const double z_n = ref_n + e_star;
      const double y_n_new = y_prev_n + (x_hat_n - z_n);
      zx = ws_.x[k](0) + (z_n - x_n) * st.nx;
      zy = ws_.x[k](1) + (z_n - x_n) * st.ny;
      yx_new = y_n_new * st.nx;
      yy_new = y_n_new * st.ny;
    } else {
      std::array<double, 2> obs_ax{};
      std::array<double, 2> obs_ay{};
      std::array<double, 2> obs_rhs{};
      for (int j = 0; j < st.obs_count; ++j) {
        obs_ax[j] = st.obs[j].ax;
        obs_ay[j] = st.obs[j].ay;
        obs_rhs[j] = st.obs[j].rhs;
      }
      ProjectPositionSoft2D(x_tilde(0), x_tilde(1), rho_p, st.ref_x, st.ref_y,
                            st.nx, st.ny, st.corridor_left_m,
                            st.corridor_right_m, config_.corridor_slack_weight,
                            obs_ax, obs_ay, obs_rhs, st.obs_count,
                            config_.obstacle_slack_weight, zx, zy);
      yx_new = ws_.y_x[k](0) + x_hat(0) - zx;
      yy_new = ws_.y_x[k](1) + x_hat(1) - zy;
    }

    double zvx = x_tilde(3);
    double zvy = x_tilde(4);
    detail::ClampDisk2D(zvx, zvy, st.v_max);
    const double zomega = std::clamp(x_tilde(5), -w_max_global, w_max_global);
    const double zs = std::clamp(x_tilde(6), 0.0, active_end_s);
    ws_.z_x[k] << zx, zy, ws_.x[k](2), zvx, zvy, zomega, zs;

    ws_.y_x[k] += x_hat - ws_.z_x[k];
    ws_.y_x[k](0) = yx_new;
    ws_.y_x[k](1) = yy_new;
    ws_.y_x[k](2) = 0.0;

    StateVec x_diff = ws_.x[k] - ws_.z_x[k];
    x_diff(2) = 0.0;
    StateVec x_loc = ws_.x[k];
    x_loc(0) -= st.ref_x;
    x_loc(1) -= st.ref_y;
    x_loc(2) = 0.0;
    x_loc(6) -= s0;
    StateVec z_loc = ws_.z_x[k];
    z_loc(0) -= st.ref_x;
    z_loc(1) -= st.ref_y;
    z_loc(2) = 0.0;
    z_loc(6) -= s0;
    detail::AccumulateInfNormResidual(r_prim, x_diff, 1.0, nonfinite);
    detail::AccumulateInfNormResidual(norm_prim, x_loc, 1.0, nonfinite);
    detail::AccumulateInfNormResidual(norm_prim, z_loc, 1.0, nonfinite);
    detail::AccumulateInfNormResidual(
        r_dual, ApplyStageRhoX(k, ws_.z_x[k] - ws_.z_x_prev[k]), 1.0,
        nonfinite);
    detail::AccumulateInfNormResidual(norm_dual, ApplyStageRhoX(k, ws_.y_x[k]),
                                      1.0, nonfinite);
    StateVec grad_x = ws_.q_mat[k] * ws_.x[k] + ws_.q_vec[k];
    grad_x(2) = 0.0;
    detail::AccumulateInfNormResidual(norm_dual, grad_x, 1.0, nonfinite);
  }
}

bool MpccController::SolveScalarAdmm(const StateVec& x0, double s0,
                                     double active_end_s, double w_max_global,
                                     detail::AdmmSolveStats& stats) noexcept {
  // Fast Scalar 4-Input Single-Factorization Riccati-ADMM.
  auto* ctrl = std::get_if<ControlBuffers<kNu>>(&ws_.ctrl);
  if (ctrl == nullptr) return false;
  const detail::AdmmRhoWeights rho =
      detail::MakeAdmmRhoWeights(config_.admm_rho);
  ControlVec rho_scal_u_vec;
  rho_scal_u_vec << rho.rho_a, rho.rho_a, rho.rho_a, rho.rho_vs;

  return RunRiccatiAdmm<kNu>(
      x0, s0, active_end_s, w_max_global, scalar_r_mat_, rho_scal_u_vec, *ctrl,
      [this](int /*k*/) noexcept -> const InputMat& { return b_dyn_; },
      [this](int k, const ControlVec& u_tilde) noexcept {
        double ax = u_tilde(0);
        double ay = u_tilde(1);
        detail::ClampDisk2D(ax, ay, ws_.stage[k].a_max);
        const double alpha =
            std::clamp(u_tilde(2), -config_.max_angular_accel_radps2,
                       config_.max_angular_accel_radps2);
        const double vs = std::clamp(u_tilde(3), 0.0, ws_.stage[k].v_max);
        ControlVec z_new;
        z_new << ax, ay, alpha, vs;
        return z_new;
      },
      stats);
}

}  // namespace frc::trajectory
