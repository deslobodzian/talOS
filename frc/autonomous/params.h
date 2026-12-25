#pragma once

// Validated startup parameter helpers for FRC autonomous nodes.
//
// Centralizes fail-closed parameter parsing (REQ-CONTRACT-18), field usable-box
// coordinate checks via FieldMirror, common + per-routine override validation,
// and bounded motor-velocity lookups against RobotConfig without requiring
// robot nodes to include TOML headers or call ParseRobotConfig directly.

#include <optional>
#include <string_view>

#include "talOS/node/node.h"

namespace talos::config {
struct RobotConfig;
}  // namespace talos::config

namespace frc::autonomous {

// Throws std::invalid_argument with the canonical subsystem parameter format:
//   "<name>: parameter '<key>' <problem> in [subsystems.<name>]"
[[noreturn]] void BadParameter(const talos::Node& node, std::string_view key,
                               std::string_view problem);

// Reads a double parameter with fallback and requires std::isfinite.
double FiniteParam(const talos::Node& node, std::string_view key,
                   double fallback);

// Reads a double parameter with fallback and requires finite and > 0.
double PositiveParam(const talos::Node& node, std::string_view key,
                     double fallback);

// Reads a field dimension (length_m / width_m) and requires finite, > 0, and
// finite `2.0 * value` so the usable-pose box [-1.5 * span, 1.5 * span] never
// overflows.
double PositiveFieldDimension(const talos::Node& node, std::string_view key,
                              double fallback);

// Reads an int parameter with fallback and requires > 0.
int PositiveIntParam(const talos::Node& node, std::string_view key,
                     int fallback);

// Validates `value` against FieldMirror::IsUsableCoordinate(value, span_m),
// throwing BadParameter naming `key` on violation.
void CheckUsableBox(const talos::Node& node, std::string_view key, double value,
                    double span_m);

// Validates both common `<key>` and per-routine `routine.<routine_name>.<key>`
// (throwing on either if invalid, naming the exact offending key) and returns
// the effective routine value.
double RoutineParam(const talos::Node& node, std::string_view routine_name,
                    std::string_view key, double fallback,
                    bool positive = false);

// Validates both common `<key>` (> 0) and `routine.<routine_name>.<key>` (> 0)
// and returns the effective routine integer value.
int RoutinePositiveIntParam(const talos::Node& node,
                            std::string_view routine_name, std::string_view key,
                            int fallback);

// Validates both common `<key>` and `routine.<routine_name>.<key>` against the
// field usable-pose box [-1.5 * span_m, 1.5 * span_m] and returns the effective
// value.
double RoutineUsableCoordinate(const talos::Node& node,
                               std::string_view routine_name,
                               std::string_view key, double fallback,
                               double span_m);

// Returns true iff `key` (supporting dotted paths) is explicitly present in
// `[subsystems.<subsystem>]` of `config`.
bool HasSubsystemParam(const talos::config::RobotConfig& config,
                       std::string_view subsystem, std::string_view key);

// Returns true iff `routine.<routine_name>.<key>` is explicitly present in
// `[subsystems.<subsystem>]` of `config`.
bool HasRoutineParam(const talos::config::RobotConfig& config,
                     std::string_view subsystem, std::string_view routine_name,
                     std::string_view key);

// Looks up `[subsystems.<subsystem>.motors.<motor_name>] max_velocity_rps`.
// Returns std::nullopt if `[subsystems.<subsystem>]` is not configured at all.
// Throws std::invalid_argument naming `node_name`, `subsystem`, and
// `motor_name` if the subsystem IS configured without that motor (fail-closed
// on motor rename).
std::optional<double> FindSubsystemMotorMaxVelocityRps(
    const talos::config::RobotConfig& config, std::string_view subsystem,
    std::string_view motor_name, std::string_view node_name);

// Loads and bounds a routine velocity parameter against an optional motor
// velocity limit `max_rps`. Explicit common or per-routine values exceeding
// `max_rps` throw BadParameter naming the exact key, value, `limit_label`, and
// limit; only an implicit fallback above `max_rps` clamps to `[-*max_rps,
// *max_rps]` and sets `*out_clamped_default = true` when non-null.
double LoadBoundedRoutineVelocity(const talos::Node& node,
                                  std::string_view routine_name,
                                  std::string_view key, double fallback,
                                  std::optional<double> max_rps,
                                  bool explicit_common, bool explicit_routine,
                                  std::string_view limit_label,
                                  bool* out_clamped_default = nullptr);

// Convenience overload that derives `explicit_common` and `explicit_routine`
// directly from `config` for `node.name()`.
double LoadBoundedRoutineVelocity(const talos::Node& node,
                                  const talos::config::RobotConfig& config,
                                  std::string_view routine_name,
                                  std::string_view key, double fallback,
                                  std::optional<double> max_rps,
                                  std::string_view limit_label,
                                  bool* out_clamped_default = nullptr);

}  // namespace frc::autonomous
