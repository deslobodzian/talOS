#pragma once

// Internal Riccati-ADMM template definition shared solely between
// `mpcc_controller_solver.cc` (Nu = 4 scalar mode) and
// `mpcc_controller_solver_dynamic.cc` (Nu = 9 per-wheel dynamic mode) so the
// two heavy Eigen instantiations compile in parallel.

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <cmath>
#include <limits>

#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/mpcc_controller_internal.h"

namespace frc::trajectory {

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

    const StateMat PA = P * A_cl;
    const Gain rK = r_tilde * K;
    P = Q_tilde + A_cl.transpose() * PA + K.transpose() * rK;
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

}  // namespace frc::trajectory
