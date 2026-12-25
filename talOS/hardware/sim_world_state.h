#pragma once

// Explicit simulation clock, rotor axis state, and field-frame ground truth.

#include <cstdint>

namespace talos::hardware::sim {

// Explicit sim clock. Tests advance this instead of sleeping.
struct SimClock {
  uint64_t now_us{0};
  void Advance(uint64_t dt_us) { now_us += dt_us; }
};

struct AxisState {
  double rotor_position_rot{0.0};
  double rotor_velocity_rps{0.0};
};

// Field frame: origin at the centre, +x toward the Blue wall, y left, yaw CCW+.
// Velocity is in that same field frame, not the rotating robot frame.
struct WorldState {
  double x_m{};
  double y_m{};
  double yaw_rad{};
  double vx_mps{};
  double vy_mps{};
  double omega_radps{};
  // 3D pose & twist (0 on 2D analytic sim; populated from 6-DoF ExternalPlant).
  double z_m{};
  double roll_rad{};
  double pitch_rad{};
  double vz_mps{};
  double wx_radps{};
  double wy_radps{};
  double wz_radps{};
};

}  // namespace talos::hardware::sim
