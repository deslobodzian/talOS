#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <variant>

#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/mpcc_controller_admm_internal.h"
#include "frc/trajectory/mpcc_controller_internal.h"
#include "frc/trajectory/swerve_dynamics.h"

namespace frc::trajectory {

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

}  // namespace frc::trajectory
