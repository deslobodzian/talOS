#pragma once

// Canonical parser and formatter for talOS autonomous routine step strings
// shared between autonomous runtime nodes and the Studio autonomous builder.
// Pure C++20 standard library (no floating-point std::from_chars for macOS
// 13.4+ portability).
//
// Supported step grammar:
//   mpcc <path>
//   follow <traj> [split <index>]
//   drive_to <pose>
//   wait <seconds>
//   do <action> [timeout <seconds>]
//   start <action>
//   stop <target> | <subsystem>:<source>
//   parallel <branch1> & <branch2> [& ...]
//   deadline <leader> & <branch2> [& ...]
//   race <branch1> & <branch2> [& ...]

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace frc::trajectory {

// Minimum wait/timeout duration (s) accepted by ParseRoutineStep and formatted
// by FormatRoutineStep; matches FormatRoutineStep's `%.6f` rounding floor so
// `FormatRoutineStep(*ParseRoutineStep(s).step)` is total on every accepted
// step.
inline constexpr double kMinRoutineWait_s = 1e-5;

// Maximum number of concurrent leaf branches permitted in a compound routine
// step (`parallel`, `deadline`, `race`).
inline constexpr std::size_t kMaxCompoundBranches = 4;

enum class RoutineStepKind {
  kMpcc,
  kFollow,
  kDriveTo,
  kWait,
  kDo,
  kStart,
  kStop,
  kParallel,
  kDeadline,
  kRace,
};

struct RoutineStep {
  RoutineStepKind kind = RoutineStepKind::kWait;
  // Primary identifier: path (kMpcc), trajectory (kFollow), pose (kDriveTo),
  // action (kDo / kStart), or action/subsystem (kStop).
  std::string target;
  // Optional zero-based split index for `follow <traj> split <index>`.
  std::optional<std::size_t> split_index;
  // Optional target source for `stop <subsystem>:<source>`.
  std::optional<std::string> source;
  // Wait duration in seconds for `wait <seconds>` (finite, in
  // [kMinRoutineWait_s, kMaxTime_s]).
  double wait_s = 0.0;
  // Optional timeout duration in seconds for `do <action> timeout <seconds>`
  // (finite, in [kMinRoutineWait_s, kMaxTime_s]).
  std::optional<double> timeout_s;
  // Concurrent non-compound leaf branches for `parallel`, `deadline`, and
  // `race` (2..kMaxCompoundBranches entries).
  std::vector<RoutineStep> branches;

  bool operator==(const RoutineStep& other) const = default;
};

struct RoutineStepParseResult {
  std::optional<RoutineStep> step;
  std::string error;

  bool ok() const { return step.has_value() && error.empty(); }
  explicit operator bool() const { return ok(); }
};

// Returns true iff `token` is a non-empty valid routine identifier
// (starts with ASCII letter, digit, or `_`; remaining characters in
// `[A-Za-z0-9_.-]`).
bool IsValidRoutineIdentifier(std::string_view token) noexcept;

// Returns true iff `token` satisfies talOS NAMING.md segment rules for
// `stop <subsystem>[:<source>]`: 1..24 bytes, starts with lowercase `[a-z]`,
// contains only `[a-z0-9_]`, with no doubled `__` or trailing `_`.
bool IsValidRoutineSegment(std::string_view token) noexcept;

// Parses one single-line autonomous routine step (trimming leading/trailing
// ASCII spaces/tabs; rejects newlines and ASCII control characters). Never
// throws; returns a descriptive error string on failure.
RoutineStepParseResult ParseRoutineStep(std::string_view text);

// Formats `step` into its canonical single-line string representation.
// Throws std::invalid_argument if any field of `step` is invalid.
std::string FormatRoutineStep(const RoutineStep& step);

}  // namespace frc::trajectory
