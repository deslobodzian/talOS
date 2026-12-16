#pragma once

// Package-private interfaces shared across the translation units of
// //talOS/simulation/mujoco:plant and :gateway_extension. Not part of the
// public API (plant.h).

#include <mujoco/mujoco.h>

#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/hardware/sim_plant.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco::internal {

inline constexpr double kTwoPi = 2.0 * std::numbers::pi;

// Solver arena budget written into the assembled spec's memory option and
// reported when mj_makeData fails.
inline constexpr mjtSize kArenaBytes = static_cast<mjtSize>(kDefaultArenaBytes);

inline constexpr double kAxisNormEpsilon = 1e-9;
inline constexpr double kVerticalAxisCosMin = 0.9;
inline constexpr double kHorizontalAxisCosMax = 0.1;

// The `index`th group of `stride` entries of a MuJoCo array.
template <typename T>
inline T* At(T* array, int stride, int index) {
  return array + static_cast<std::ptrdiff_t>(stride) * index;
}

// Heading of a body quaternion (w, x, y, z): intrinsic ZYX yaw.
inline double Yaw(const mjtNum* q) {
  return std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]),
                    1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
}

inline bool IsUnitZAxis(const double axis[3]) {
  const double norm =
      std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  return std::isfinite(norm) && norm > kAxisNormEpsilon &&
         std::fabs(axis[2]) / norm > kVerticalAxisCosMin;
}

inline bool IsHorizontalAxis(const double axis[3]) {
  const double norm =
      std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  return std::isfinite(norm) && norm > kAxisNormEpsilon &&
         std::fabs(axis[2]) / norm < kHorizontalAxisCosMax;
}

[[noreturn]] inline void Refuse(const std::string& message) {
  throw std::invalid_argument(message);
}

// RAII reentrancy guard for MuJoCo hook and world-rule callbacks.
struct ScopedHook {
  explicit ScopedHook(bool& active) : active_(active) { active_ = true; }
  ~ScopedHook() { active_ = false; }
  ScopedHook(const ScopedHook&) = delete;
  ScopedHook& operator=(const ScopedHook&) = delete;
  bool& active_;
};

// Pre-compile actuator parameters recorded while rewriting actuators onto the
// assembled spec before mj_compile.
struct CompiledActuatorSpec {
  std::string motor;
  double gear{1.0};
  double no_load_damping_nm_per_radps{0.0};
  int bemf_id{-1};
};

// Result of MJCF spec validation, perturbation, attachment, option-table
// override, and mj_compile.
struct CompiledWorld {
  std::unique_ptr<mjModel_, MujocoPlant::ModelDeleter> model;
  int root_body{-1};
  std::vector<CompiledActuatorSpec> actuators;
};

CompiledWorld CompileWorld(const PlantModel& model,
                           std::span<const hardware::sim::PlantMotor> motors);

struct AdaptiveStepResult {
  bool ok{false};
  int active_iterations{0};
  bool used_cg_fallback{false};
};

// POD-only setjmp/longjmp wrappers around MuJoCo C entry points so an engine
// mjLOG_ERROR inside stepping or mj_forward fails only the active MujocoPlant
// instead of calling std::exit(1) across a multi-env process.
// StepSubstepWithAdaptiveFallback split-steps Newton models via mj_step1 ->
// per-island threshold check -> RAII-guarded CG fallback during mj_step2.
bool RunGuardedMjStep(const mjModel* m, mjData* d, char* err_buf,
                      std::size_t err_cap) noexcept;
AdaptiveStepResult StepSubstepWithAdaptiveFallback(
    mjModel* m, mjData* d, char* err_buf, std::size_t err_cap) noexcept;
bool RunGuardedMjForward(const mjModel* m, mjData* d, char* err_buf,
                         std::size_t err_cap) noexcept;

// Formats a MuJoCo warning with element/joint/actuator context for fail-closed
// diagnostics in both MakePlant startup checks and Step runtime checks.
std::string FormatWarningMessage(const mjModel* m, const mjData* d, int warning,
                                 int info, bool include_time);

}  // namespace talos::simulation::mujoco::internal
