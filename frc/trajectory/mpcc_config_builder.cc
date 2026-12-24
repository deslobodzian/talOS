#include "frc/trajectory/mpcc_config_builder.h"

#include <algorithm>
#include <cmath>

namespace frc::trajectory {

MpccConfig BuildMpccConfig(const MpccDriveParams& params) noexcept {
  MpccConfig cfg{};
  // Keep MpccConfig's nominal prediction step (0.05 s -> 1.0 s horizon over
  // kMpccHorizon = 20) decoupled from the control period; runtime command
  // integration uses measured cmd_dt_s bounded by max_step_s (REQ-CONTRACT-29).
  cfg.dt_s = MpccConfig{}.dt_s;
  cfg.max_linear_mps = params.max_linear_mps;
  cfg.max_linear_accel_mps2 = params.max_linear_accel_mps2;
  cfg.max_angular_radps = params.max_angular_radps;
  cfg.max_angular_accel_radps2 = params.max_angular_accel_radps2;
  cfg.position_tolerance_m = params.position_tolerance_m;
  cfg.yaw_tolerance_rad = params.yaw_tolerance_rad;
  cfg.delay_compensation_s = params.delay_compensation_s;
  cfg.velocity_lag_compensation_s = params.velocity_lag_compensation_s;
  const double raw_step_s = std::isfinite(params.control_period_s)
                                ? (2.0 * params.control_period_s)
                                : kMinMpccMaxStepS;
  cfg.max_step_s = std::clamp(raw_step_s, kMinMpccMaxStepS, kMaxMpccMaxStepS);
  if (params.dynamics.has_value()) {
    cfg.dynamics = *params.dynamics;
  }
  return cfg;
}

}  // namespace frc::trajectory
