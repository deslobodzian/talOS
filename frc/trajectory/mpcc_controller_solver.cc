#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <variant>

#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/mpcc_controller_internal.h"
#include "frc/trajectory/swerve_dynamics.h"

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
                           double corridor_m, double w_corr,
                           const std::array<double, 2>& obs_ax,
                           const std::array<double, 2>& obs_ay,
                           const std::array<double, 2>& obs_rhs, int obs_count,
                           double w_obs, double& out_x,
                           double& out_y) noexcept {
  if (obs_count == 0) {
    const double e = nx * (px - ref_x) + ny * (py - ref_y);
    const double tau = w_corr / rho;
    double e_star = e;
    if (e > corridor_m) {
      e_star = std::max(corridor_m, e - tau);
    } else if (e < -corridor_m) {
      e_star = std::min(-corridor_m, e + tau);
    }
    const double shift = e_star - e;
    out_x = px + shift * nx;
    out_y = py + shift * ny;
    return;
  }

  const double n_dot_ref = nx * ref_x + ny * ref_y;
  std::array<HalfSpace2D, 4> hs{};
  hs[0] = {-nx, -ny, -(n_dot_ref + corridor_m), w_corr};
  hs[1] = {nx, ny, n_dot_ref - corridor_m, w_corr};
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
      if (e > st.corridor_m) {
        e_star = std::max(st.corridor_m, e - tau);
      } else if (e < -st.corridor_m) {
        e_star = std::min(-st.corridor_m, e + tau);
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
      ProjectPositionSoft2D(
          x_tilde(0), x_tilde(1), rho_p, st.ref_x, st.ref_y, st.nx, st.ny,
          st.corridor_m, config_.corridor_slack_weight, obs_ax, obs_ay, obs_rhs,
          st.obs_count, config_.obstacle_slack_weight, zx, zy);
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

template <int Nu, typename GetBMat, typename ProjectControl>
bool MpccController::RunRiccatiAdmm(
    const StateVec& x0, double s0, double active_end_s, double w_max_global,
    const Eigen::Matrix<double, Nu, Nu>& r_mat,
    const Eigen::Matrix<double, Nu, 1>& rho_u_vec, ControlBuffers<Nu>& ctrl,
    const GetBMat& b_mat, const ProjectControl& project_control,
    detail::AdmmSolveStats& stats) noexcept {
  using Vec = Eigen::Matrix<double, Nu, 1>;
  using Gain = Eigen::Matrix<double, Nu, kNx>;
  using Mat = Eigen::Matrix<double, Nu, Nu>;
  using BMat = Eigen::Matrix<double, kNx, Nu>;

  const Mat r_tilde = r_mat + Mat(rho_u_vec.asDiagonal());

  // Single Riccati matrix backward factorization (ONCE per tick).
  bool solve_ok = true;
  StateMat P = ws_.q_mat[kN] + StageRhoXMat(kN);
  for (int k = kN - 1; k >= 0; --k) {
    const StateMat Q_tilde =
        (k == 0) ? ws_.q_mat[0] : (ws_.q_mat[k] + StageRhoXMat(k));
    const BMat& bk = b_mat(k);
    const Eigen::Matrix<double, Nu, kNx> BtP = bk.transpose() * P;
    Mat H = r_tilde + BtP * bk;
    H = 0.5 * (H + H.transpose());

    const Eigen::LLT<Mat> llt(H);
    if (llt.info() != Eigen::Success) {
      solve_ok = false;
      break;
    }
    const Mat H_inv = llt.solve(Mat::Identity());
    const Gain K = H_inv * (BtP * a_dyn_);
    const StateMat A_cl = a_dyn_ - bk * K;

    ctrl.h_inv[k] = H_inv;
    ctrl.k_gain[k] = K;
    ws_.a_cl_t[k] = A_cl.transpose();

    P = Q_tilde + A_cl.transpose() * P * A_cl + K.transpose() * r_tilde * K;
    P = 0.5 * (P + P.transpose());
  }

  // Bounded-iteration ADMM loop reusing pre-factored Riccati gains.
  if (solve_ok) {
    for (int iter = 0; iter < config_.max_iterations; ++iter) {
      stats.iterations = iter + 1;

      // Backward vector sweep.
      StateVec p =
          ws_.q_vec[kN] - ApplyStageRhoX(kN, ws_.z_x[kN] - ws_.y_x[kN]);
      for (int k = kN - 1; k >= 0; --k) {
        const Vec r_tilde_k =
            ctrl.r_vec[k] - rho_u_vec.cwiseProduct(ctrl.z_u[k] - ctrl.y_u[k]);
        const Vec g = r_tilde_k + b_mat(k).transpose() * p;
        ctrl.d_ff[k].noalias() = ctrl.h_inv[k] * g;
        if (k > 0) {
          const StateVec q_tilde =
              ws_.q_vec[k] - ApplyStageRhoX(k, ws_.z_x[k] - ws_.y_x[k]);
          const StateVec p_next = p;
          p = q_tilde + ws_.a_cl_t[k] * p_next -
              ctrl.k_gain[k].transpose() * r_tilde_k;
        }
      }

      // Forward rollout.
      ws_.x[0] = x0;
      for (int k = 0; k < kN; ++k) {
        ctrl.u[k].noalias() = -ctrl.k_gain[k] * ws_.x[k] - ctrl.d_ff[k];
        ws_.x[k + 1].noalias() = a_dyn_ * ws_.x[k] + b_mat(k) * ctrl.u[k];
      }

      double r_prim = 0.0;
      double r_dual = 0.0;
      double norm_prim = 0.0;
      double norm_dual = 0.0;
      bool nonfinite = false;

      // Control consensus projection.
      for (int k = 0; k < kN; ++k) {
        ctrl.z_u_prev[k] = ctrl.z_u[k];
        const Vec u_hat = detail::kAdmmRelax * ctrl.u[k] +
                          (1.0 - detail::kAdmmRelax) * ctrl.z_u_prev[k];
        const Vec u_tilde = u_hat + ctrl.y_u[k];
        if (!u_tilde.allFinite()) {
          nonfinite = true;
          break;
        }
        const Vec z_new = project_control(k, u_tilde);
        ctrl.z_u[k] = z_new;
        ctrl.y_u[k] += u_hat - z_new;

        detail::AccumulateInfNormResidual(r_prim, ctrl.u[k] - z_new, 1.0,
                                          nonfinite);
        detail::AccumulateInfNormResidual(norm_prim, ctrl.u[k], 1.0, nonfinite);
        detail::AccumulateInfNormResidual(norm_prim, z_new, 1.0, nonfinite);
        detail::AccumulateInfNormResidual(
            r_dual, rho_u_vec.cwiseProduct(z_new - ctrl.z_u_prev[k]), 1.0,
            nonfinite);
        detail::AccumulateInfNormResidual(
            norm_dual, rho_u_vec.cwiseProduct(ctrl.y_u[k]), 1.0, nonfinite);
        detail::AccumulateInfNormResidual(
            norm_dual, r_mat * ctrl.u[k] + ctrl.r_vec[k], 1.0, nonfinite);
      }

      // State consensus projection (corridor, obstacles, velocity, progress).
      ProjectStates(x0, s0, active_end_s, w_max_global, r_prim, r_dual,
                    norm_prim, norm_dual, nonfinite);

      const double r_prim_norm = r_prim / (1.0 + norm_prim);
      const double r_dual_norm = r_dual / (1.0 + norm_dual);
      if (nonfinite || !std::isfinite(r_prim_norm) ||
          !std::isfinite(r_dual_norm)) {
        stats.primal_residual = std::numeric_limits<double>::infinity();
        stats.dual_residual = std::numeric_limits<double>::infinity();
        solve_ok = false;
        break;
      }
      stats.primal_residual = r_prim_norm;
      stats.dual_residual = r_dual_norm;
      if (r_prim_norm <= config_.primal_tolerance &&
          r_dual_norm <= config_.dual_tolerance) {
        stats.converged = true;
        break;
      }
    }
  }

  if (solve_ok) {
    for (int k = 0; k <= kN && solve_ok; ++k) {
      if (!ws_.x[k].allFinite() || !ws_.z_x[k].allFinite() ||
          !ws_.y_x[k].allFinite()) {
        solve_ok = false;
      }
    }
    for (int k = 0; k < kN && solve_ok; ++k) {
      if (!ctrl.z_u[k].allFinite() || !ctrl.y_u[k].allFinite()) {
        solve_ok = false;
      }
    }
  }
  return solve_ok;
}

void MpccController::LimitChassisAccel(double a_max_mps2,
                                       WheelForceVec& u) const noexcept {
  const Eigen::Vector3d accel = w_body_scaled_ * u;
  Eigen::Vector3d limited = accel;
  detail::ClampDisk2D(limited(0), limited(1), a_max_mps2);
  limited(2) = std::clamp(accel(2), -config_.max_angular_accel_radps2,
                          config_.max_angular_accel_radps2);
  if (limited != accel) u += accel_to_wheels_ * (limited - accel);
}

bool MpccController::SolveDynamicAdmm(
    const StateVec& x0, double s0, double active_end_s, double myaw,
    double vx_f, double vy_f, double measured_omega_radps, double w_max_global,
    double supply_voltage_v, detail::AdmmSolveStats& stats) noexcept {
  // Bounded-Iteration Convex Per-Wheel-Force RTI-ADMM (`Disk ∩ Strip`) in
  // normalized O(1) wheel-force coordinates (`u_scaled = f / f_scale`).
  auto* ctrl = std::get_if<ControlBuffers<kDynNu>>(&ws_.ctrl);
  if (ctrl == nullptr || !config_.dynamics.has_value()) return false;
  const SwerveDynamicModel& dyn = *config_.dynamics;
  const std::size_t n_mod =
      std::min(dyn.module_count, SwerveDynamicModel::kMaxModules);
  const double dt = config_.dt_s;
  const double half_dt2 = 0.5 * dt * dt;
  const double inv_f_scale = 1.0 / force_scale_n_;
  const detail::AdmmRhoWeights rho =
      detail::MakeAdmmRhoWeights(config_.admm_rho);

  DynControlVec rho_dyn_u_vec;
  rho_dyn_u_vec.head<kDynNu - 1>().setConstant(rho.rho_f);
  rho_dyn_u_vec(kDynNu - 1) = rho.rho_vs;

  const auto apply_wheel_bounds = [&](WheelStageBound& wb, std::size_t i,
                                      double r_tire, double supply_v) noexcept {
    wb.r_tire_n = r_tire;
    const WheelForceBounds bounds =
        dyn.WheelLongitudinalForceBounds(i, wb.v_long_mps, supply_v);
    if (wb.is_omni) {
      // Near rest: swerve module can point in any direction -> exact
      // omnidirectional disk capped by tire friction and stall force.
      const double f_stall = std::max(
          0.0, std::min(std::abs(bounds.min_n), std::abs(bounds.max_n)));
      const double r_omni =
          std::isfinite(r_tire) ? std::min(r_tire, f_stall) : f_stall;
      wb.max_radius_n = r_omni;
      wb.min_long_n = -r_omni;
      wb.max_long_n = r_omni;
    } else {
      wb.max_radius_n = r_tire;
      wb.min_long_n = bounds.min_n;
      wb.max_long_n = bounds.max_n;
    }
  };

  // Freeze per-stage kinematics, time-varying B_k(yaw_k) (scaled by
  // force_scale_n_), sagged bus voltage, and per-wheel Disk ∩ Strip sets ONCE
  // per tick.
  for (int k = 0; k < kN; ++k) {
    DynStageConstraint& ds = ws_.dyn_stage[k];
    const double yaw_k = (k == 0) ? myaw : ws_.z_x[k](2);
    const double vx_k = (k == 0) ? vx_f : ws_.z_x[k](3);
    const double vy_k = (k == 0) ? vy_f : ws_.z_x[k](4);
    const double omega_k = (k == 0) ? measured_omega_radps : ws_.z_x[k](5);
    ds.yaw_rad = yaw_k;

    // Build time-varying B_k(yaw_k) in R^(7x9) for normalized controls.
    const double c = std::cos(yaw_k);
    const double s = std::sin(yaw_k);
    WrenchToAccelMat w_field;
    w_field.row(0) = c * w_body_scaled_.row(0) - s * w_body_scaled_.row(1);
    w_field.row(1) = s * w_body_scaled_.row(0) + c * w_body_scaled_.row(1);
    w_field.row(2) = w_body_scaled_.row(2);

    DynInputMat& bk = ws_.dyn_b[k];
    bk.setZero();
    bk.block<3, kDynNu - 1>(0, 0) = half_dt2 * w_field;
    bk.block<3, kDynNu - 1>(3, 0) = dt * w_field;
    bk(6, kDynNu - 1) = dt;

    // Wheel patch velocities and rolling directions in body frame.
    double vx_b = 0.0;
    double vy_b = 0.0;
    detail::RotateToRobot(vx_k, vy_k, yaw_k, vx_b, vy_b);

    std::array<double, SwerveDynamicModel::kMaxModules> v_long{};
    std::array<double, SwerveDynamicModel::kMaxModules> warm_f_long{};
    std::array<bool, SwerveDynamicModel::kMaxModules> is_omni{};
    for (std::size_t i = 0; i < n_mod; ++i) {
      const SwerveModuleLayout& mod = dyn.modules[i];
      const double v_px = vx_b - omega_k * mod.y_m;
      const double v_py = vy_b + omega_k * mod.x_m;
      const double v_p = std::hypot(v_px, v_py);
      const double fx_w =
          ctrl->z_u[k](static_cast<int>(2 * i)) * force_scale_n_;
      const double fy_w =
          ctrl->z_u[k](static_cast<int>(2 * i + 1)) * force_scale_n_;
      if (v_p >= detail::kOmniPatchSpeedThresholdMps) {
        ds.wheels[i].ux = v_px / v_p;
        ds.wheels[i].uy = v_py / v_p;
        v_long[i] = v_p;
        warm_f_long[i] = ds.wheels[i].ux * fx_w + ds.wheels[i].uy * fy_w;
        is_omni[i] = false;
      } else {
        ds.wheels[i].ux = 1.0;
        ds.wheels[i].uy = 0.0;
        v_long[i] = 0.0;
        warm_f_long[i] = std::hypot(fx_w, fy_w);
        is_omni[i] = true;
      }
    }

    // Stage bus voltage (sagged by warm-start drive + non-drive current,
    // capped by measured supply voltage if supplied).
    ds.supply_v = dyn.PredictSupplyVoltageFromWheelForces(warm_f_long, v_long,
                                                          supply_voltage_v);
    const std::array<double, SwerveDynamicModel::kMaxModules> r_tires =
        dyn.max_tire_forces_n(ds.ax_b_lin, ds.ay_b_lin,
                              config_.dynamics_margin);

    for (std::size_t i = 0; i < SwerveDynamicModel::kMaxModules; ++i) {
      if (i >= n_mod) {
        ds.wheels[i] = {1.0, 0.0, 0.0, 0.0, false, 0.0, 0.0, 0.0};
        continue;
      }
      ds.wheels[i].v_long_mps = v_long[i];
      ds.wheels[i].is_omni = is_omni[i];
      apply_wheel_bounds(ds.wheels[i], i, r_tires[i], ds.supply_v);
    }
  }

  bool solve_ok = RunRiccatiAdmm<kDynNu>(
      x0, s0, active_end_s, w_max_global, dyn_r_mat_, rho_dyn_u_vec, *ctrl,
      [this](int k) noexcept -> const DynInputMat& { return ws_.dyn_b[k]; },
      [&](int k, const DynControlVec& u_tilde) noexcept {
        const DynStageConstraint& ds = ws_.dyn_stage[k];
        DynControlVec z_new = DynControlVec::Zero();
        WheelForceVec forces = u_tilde.head<kDynNu - 1>();
        LimitChassisAccel(ws_.stage[k].a_max, forces);
        for (std::size_t i = 0; i < n_mod; ++i) {
          const WheelStageBound& wb = ds.wheels[i];
          const double r_scaled = std::isfinite(wb.max_radius_n)
                                      ? wb.max_radius_n * inv_f_scale
                                      : wb.max_radius_n;
          const WheelForce2D proj = ProjectDiskIntersectStrip(
              forces(static_cast<int>(2 * i)),
              forces(static_cast<int>(2 * i + 1)), wb.ux, wb.uy, r_scaled,
              wb.min_long_n * inv_f_scale, wb.max_long_n * inv_f_scale);
          z_new(static_cast<int>(2 * i)) = proj.fx_n;
          z_new(static_cast<int>(2 * i + 1)) = proj.fy_n;
        }
        z_new(kDynNu - 1) =
            std::clamp(u_tilde(kDynNu - 1), 0.0, ws_.stage[k].v_max);
        return z_new;
      },
      stats);

  if (solve_ok) {
    // Self-consistent quasi-static load-transfer and battery-sag tightening:
    // if achieved body acceleration under cg_height_m > 0 unloads a wheel
    // further than the warm-start linearization assumed, or solved wheel
    // forces draw more current than the warm-start voltage assumed, tighten
    // `ctrl->z_u[k]` onto the true sagged / load-transferred Disk ∩ Strip set.
    constexpr int kLoadTransferMaxIters = 4;
    constexpr int kSagBisectIters = 8;
    constexpr double kTightenForceTolN = 1e-4;
    constexpr double kTightenVoltageTolV = 1e-4;

    for (int k = 0; k < kN; ++k) {
      DynStageConstraint& ds = ws_.dyn_stage[k];
      auto tighten_load_transfer = [&]() noexcept {
        if (!(dyn.cg_height_m > 0.0 && dyn.traction_coefficient > 0.0)) {
          return;
        }
        for (int lt_it = 0; lt_it < kLoadTransferMaxIters; ++lt_it) {
          const Eigen::Vector3d acc_b =
              w_body_scaled_ * ctrl->z_u[k].head<kDynNu - 1>();
          const std::array<double, SwerveDynamicModel::kMaxModules> r_act =
              dyn.max_tire_forces_n(acc_b(0), acc_b(1),
                                    config_.dynamics_margin);
          bool needs_tighten = false;
          for (std::size_t i = 0; i < n_mod; ++i) {
            const double fx =
                ctrl->z_u[k](static_cast<int>(2 * i)) * force_scale_n_;
            const double fy =
                ctrl->z_u[k](static_cast<int>(2 * i + 1)) * force_scale_n_;
            if (std::isfinite(r_act[i]) &&
                std::hypot(fx, fy) > r_act[i] + kTightenForceTolN) {
              needs_tighten = true;
              break;
            }
          }
          if (!needs_tighten) break;
          for (std::size_t i = 0; i < n_mod; ++i) {
            WheelStageBound& wb = ds.wheels[i];
            if (wb.is_omni) {
              apply_wheel_bounds(wb, i, r_act[i], ds.supply_v);
            } else {
              wb.r_tire_n = r_act[i];
              wb.max_radius_n = r_act[i];
            }
            const double fx =
                ctrl->z_u[k](static_cast<int>(2 * i)) * force_scale_n_;
            const double fy =
                ctrl->z_u[k](static_cast<int>(2 * i + 1)) * force_scale_n_;
            const WheelForce2D p =
                ProjectDiskIntersectStrip(fx, fy, wb.ux, wb.uy, wb.max_radius_n,
                                          wb.min_long_n, wb.max_long_n);
            ctrl->z_u[k](static_cast<int>(2 * i)) = p.fx_n * inv_f_scale;
            ctrl->z_u[k](static_cast<int>(2 * i + 1)) = p.fy_n * inv_f_scale;
          }
        }
      };
      tighten_load_transfer();

      std::array<double, SwerveDynamicModel::kMaxModules> v_long{};
      std::array<double, SwerveDynamicModel::kMaxModules> f_long{};
      const auto eval_sag = [&](const DynControlVec& z_cand) noexcept {
        for (std::size_t i = 0;
             i < n_mod && i < SwerveDynamicModel::kMaxModules; ++i) {
          const WheelStageBound& wb = ds.wheels[i];
          v_long[i] = wb.v_long_mps;
          const double fx = z_cand(static_cast<int>(2 * i)) * force_scale_n_;
          const double fy =
              z_cand(static_cast<int>(2 * i + 1)) * force_scale_n_;
          f_long[i] =
              wb.is_omni ? std::hypot(fx, fy) : (wb.ux * fx + wb.uy * fy);
        }
        return dyn.PredictSupplyVoltageFromWheelForces(f_long, v_long,
                                                       supply_voltage_v);
      };
      const double v_act0 = eval_sag(ctrl->z_u[k]);
      if (v_act0 < ds.supply_v - kTightenVoltageTolV) {
        const DynControlVec z_orig = ctrl->z_u[k];
        double lo = v_act0;
        double hi = ds.supply_v;
        auto project_at_v = [&](double v_bus, DynControlVec& z_out) noexcept {
          z_out = z_orig;
          for (std::size_t i = 0; i < n_mod; ++i) {
            WheelStageBound& wb = ds.wheels[i];
            apply_wheel_bounds(wb, i, wb.r_tire_n, v_bus);
            const WheelForce2D p = ProjectDiskIntersectStrip(
                z_orig(static_cast<int>(2 * i)) * force_scale_n_,
                z_orig(static_cast<int>(2 * i + 1)) * force_scale_n_, wb.ux,
                wb.uy, wb.max_radius_n, wb.min_long_n, wb.max_long_n);
            z_out(static_cast<int>(2 * i)) = p.fx_n * inv_f_scale;
            z_out(static_cast<int>(2 * i + 1)) = p.fy_n * inv_f_scale;
          }
        };
        DynControlVec z_mid = z_orig;
        for (int b_it = 0; b_it < kSagBisectIters; ++b_it) {
          const double mid = 0.5 * (lo + hi);
          project_at_v(mid, z_mid);
          const double v_mid = eval_sag(z_mid);
          if (v_mid >= mid) {
            lo = mid;
          } else {
            hi = mid;
          }
        }
        project_at_v(lo, ctrl->z_u[k]);
        ds.supply_v = lo;
        // Re-check load transfer after sag clamping: shrinking wheel forces
        // only lowers current (never re-violating sag) while keeping unloaded
        // wheels strictly within the post-sag normal-force friction circle.
        tighten_load_transfer();
      }
      // The wheel projections above can push an unequally loaded chassis back
      // over its acceleration limits. Scaling every force toward zero restores
      // them and keeps each wheel inside its own bounds, which contain zero
      // unless the wheel is above free speed; re-projecting covers that case.
      const Eigen::Vector3d accel =
          w_body_scaled_ * ctrl->z_u[k].head<kDynNu - 1>();
      const double over =
          std::max(std::hypot(accel(0), accel(1)) / ws_.stage[k].a_max,
                   std::abs(accel(2)) / config_.max_angular_accel_radps2);
      if (over > 1.0) {
        for (std::size_t i = 0; i < n_mod; ++i) {
          const WheelStageBound& wb = ds.wheels[i];
          const int c0 = static_cast<int>(2 * i);
          const WheelForce2D p = ProjectDiskIntersectStrip(
              ctrl->z_u[k](c0) / over * force_scale_n_,
              ctrl->z_u[k](c0 + 1) / over * force_scale_n_, wb.ux, wb.uy,
              wb.max_radius_n, wb.min_long_n, wb.max_long_n);
          ctrl->z_u[k](c0) = p.fx_n * inv_f_scale;
          ctrl->z_u[k](c0 + 1) = p.fy_n * inv_f_scale;
        }
      }
      if (!ctrl->z_u[k].allFinite()) {
        solve_ok = false;
        break;
      }
    }
  }
  return solve_ok;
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
