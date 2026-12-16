#pragma once

// Package-private exit-clearance geometry queries for :scripted_shooter.

#include <mujoco/mujoco.h>

namespace talos::simulation::mujoco::internal {

inline constexpr int kNoOverlap = -2;
inline constexpr int kNotFinite = -1;

// Const-mjModel check whether placing `body` at `exit` or sweeping it along
// `travel` overlaps any non-robot geom it collides with under effective
// per-mjData contact masks. Returns the overlapping geom id, kNoOverlap, or
// kNotFinite. Mutates only mjData::geom_xpos temporarily and restores it
// bit-for-bit; never writes to mjModel.
int ExitOverlapsWorld(const mjModel& m, mjData& d, int robot_root, int body,
                      const mjtNum* exit, const mjtNum* travel);

}  // namespace talos::simulation::mujoco::internal
