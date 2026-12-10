#pragma once

// Internal startup/runtime helpers shared between `routine_runner_compile.cc`,
// `routine_runner.cc`, and `routine_runner_motion.cc`. Not part of the public
// `//frc/autonomous` header surface.

#include <cstddef>
#include <cstdint>
#include <vector>

#include "frc/autonomous/routine_runner.h"
#include "frc/trajectory/routine_grammar.h"
#include "talOS/geometry/se2.h"

namespace frc::autonomous::detail {

inline constexpr double kNanosPerSecond = 1e9;
inline constexpr double kSecondsPerNano = 1e-9;
// Upper bound (~3 years in seconds) preventing int64_t overflow when
// converting durations/timeouts to nanoseconds.
inline constexpr double kMaxDurationS = 1e8;

bool IsMotionKind(frc::trajectory::RoutineStepKind kind) noexcept;
bool IsCompoundKind(frc::trajectory::RoutineStepKind kind) noexcept;
bool IsFinitePose(const talos::geometry::SE2<double>& pose) noexcept;
bool ConvertDurationToNanos(double seconds_s, std::int64_t& out_ns) noexcept;

// Throws std::invalid_argument if any step, asset index, or ActionId in a
// CompiledRoutine is invalid or out of bounds for `action_count`.
void ValidateCompiledRoutine(const std::vector<CompiledStep>& steps,
                             const std::vector<CompiledSpatialPath>& paths,
                             const std::vector<CompiledTrajectory>& trajs,
                             const std::vector<CompiledPose>& poses,
                             const std::vector<SubsystemStopTarget>& stops,
                             std::size_t action_count);

}  // namespace frc::autonomous::detail
