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
//   do <action>
//   start <action>
//   stop <subsystem>[:<source>]

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>

namespace talos::trajectory {

// Minimum wait duration (s) accepted by ParseRoutineStep and formatted by
// FormatRoutineStep; matches FormatRoutineStep's `%.6f` rounding floor so
// `FormatRoutineStep(*ParseRoutineStep(s).step)` is total on every accepted
// wait step.
inline constexpr double kMinRoutineWait_s = 1e-5;

enum class RoutineStepKind {
  kMpcc,
  kFollow,
  kDriveTo,
  kWait,
  kDo,
  kStart,
  kStop,
};

struct RoutineStep {
  RoutineStepKind kind = RoutineStepKind::kWait;
  // Primary identifier: path (kMpcc), trajectory (kFollow), pose (kDriveTo),
  // action (kDo / kStart), or subsystem (kStop).
  std::string target;
  // Optional zero-based split index for `follow <traj> split <index>`.
  std::optional<std::size_t> split_index;
  // Optional target source for `stop <subsystem>:<source>`.
  std::optional<std::string> source;
  // Wait duration in seconds for `wait <seconds>` (finite, in
  // [kMinRoutineWait_s, kMaxTime_s]).
  double wait_s = 0.0;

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

// Parses one autonomous routine step line (trimming leading/trailing ASCII
// whitespace). Never throws; returns a descriptive error string on failure.
RoutineStepParseResult ParseRoutineStep(std::string_view text);

// Formats `step` into its canonical single-line string representation.
// Throws std::invalid_argument if any field of `step` is invalid.
std::string FormatRoutineStep(const RoutineStep& step);

}  // namespace talos::trajectory
