#pragma once

// Validated parameter-reading helpers for talOS nodes.
//
// Built strictly on `talos::Node::param` / `optional_param` so every call
// registers its key with `--describe` (REQ-DEV-03), formats errors consistently
// with `talOS/node` ("<node>: parameter '<key>' <problem> in
// [subsystems.<node>]"), and keeps `toml.hpp` out of robot subsystem
// translation units.
//
// Two styles are provided:
//   - Free functions for flat keys:
//       const double kp = talos::ReadPositive(node, "k_p", 1.0);
//       const int slot = talos::ReadSlot(node, "pid_slot", 0);
//   - Scoped `talos::Params` for root or nested subtable reads:
//       const talos::Params shoulder(node, "shoulder");
//       const double ratio = shoulder.positive("gear_ratio", 10.0);
//       const int slot = shoulder.slot("pid_slot", 0);

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>

#include "talOS/node/node.h"

namespace talos {

// Phoenix 6 TalonFX / TalonFXS motor controllers expose three closed-loop gain
// slots (0, 1, 2), matching `hardware::MotorConfig::slots` in
// `talOS/hardware/config.h`.
inline constexpr int kMaxSlotIndex = 2;

// Throws std::invalid_argument in the canonical talOS parameter format:
//   "<node>: parameter '<key>' <problem> in [subsystems.<node>]"
[[noreturn]] inline void ParamError(const Node& node, std::string_view key,
                                    std::string_view problem) {
  detail::NodeDetail::param_error(node, key, problem);
}

namespace detail {

inline double RequireFinite(const Node& node, std::string_view key,
                            double value) {
  if (!std::isfinite(value)) ParamError(node, key, "must be finite");
  return value;
}

inline double RequirePositive(const Node& node, std::string_view key,
                              double value) {
  RequireFinite(node, key, value);
  if (!(value > 0.0)) ParamError(node, key, "must be > 0");
  return value;
}

inline double RequireNonNegative(const Node& node, std::string_view key,
                                 double value) {
  RequireFinite(node, key, value);
  if (!(value >= 0.0)) ParamError(node, key, "must be >= 0");
  return value;
}

inline double RequireNonZero(const Node& node, std::string_view key,
                             double value) {
  RequireFinite(node, key, value);
  if (value == 0.0) ParamError(node, key, "must be nonzero");
  return value;
}

inline double RequireInRange(const Node& node, std::string_view key,
                             double min_value, double max_value, double value) {
  if (!std::isfinite(min_value) || !std::isfinite(max_value) ||
      min_value > max_value) {
    ParamError(node, key, "has invalid range bounds");
  }
  RequireFinite(node, key, value);
  if (value < min_value || value > max_value) {
    std::ostringstream oss;
    oss << "must be within [" << min_value << ", " << max_value << "]";
    ParamError(node, key, oss.str());
  }
  return value;
}

inline int RequirePositiveInt(const Node& node, std::string_view key,
                              int value) {
  if (value <= 0) ParamError(node, key, "must be > 0");
  return value;
}

inline int RequireNonNegativeInt(const Node& node, std::string_view key,
                                 int value) {
  if (value < 0) ParamError(node, key, "must be >= 0");
  return value;
}

inline int RequireBoundedInt(const Node& node, std::string_view key,
                             int min_value, int max_value, int value) {
  if (min_value > max_value) {
    ParamError(node, key, "has invalid range bounds");
  }
  if (value < min_value || value > max_value) {
    ParamError(node, key,
               "must be within [" + std::to_string(min_value) + ", " +
                   std::to_string(max_value) + "]");
  }
  return value;
}

inline int RequireSlot(const Node& node, std::string_view key, int value) {
  if (value < 0 || value > kMaxSlotIndex) {
    ParamError(node, key, "must be 0, 1, or 2");
  }
  return value;
}

inline std::string RequireNonEmptyString(const Node& node, std::string_view key,
                                         std::string value) {
  if (value.empty()) ParamError(node, key, "must not be empty");
  return value;
}

inline Duration RequireMicros(const Node& node, std::string_view key,
                              std::int64_t us) {
  constexpr std::int64_t kMaxUs =
      std::chrono::duration_cast<std::chrono::microseconds>(Duration::max())
          .count();
  if (us < 0) ParamError(node, key, "must be >= 0");
  if (us > kMaxUs) ParamError(node, key, "is out of range");
  return std::chrono::microseconds{us};
}

}  // namespace detail

// --- Floating-point parameter readers ----------------------------------------

inline double ReadFinite(const Node& node, std::string_view key) {
  return detail::RequireFinite(node, key, node.param<double>(key));
}

inline double ReadFinite(const Node& node, std::string_view key,
                         double fallback) {
  return detail::RequireFinite(node, key, node.param<double>(key, fallback));
}

inline double ReadPositive(const Node& node, std::string_view key) {
  return detail::RequirePositive(node, key, node.param<double>(key));
}

inline double ReadPositive(const Node& node, std::string_view key,
                           double fallback) {
  return detail::RequirePositive(node, key, node.param<double>(key, fallback));
}

inline double ReadNonNegative(const Node& node, std::string_view key) {
  return detail::RequireNonNegative(node, key, node.param<double>(key));
}

inline double ReadNonNegative(const Node& node, std::string_view key,
                              double fallback) {
  return detail::RequireNonNegative(node, key,
                                    node.param<double>(key, fallback));
}

inline double ReadNonZero(const Node& node, std::string_view key) {
  return detail::RequireNonZero(node, key, node.param<double>(key));
}

inline double ReadNonZero(const Node& node, std::string_view key,
                          double fallback) {
  return detail::RequireNonZero(node, key, node.param<double>(key, fallback));
}

inline double ReadInRange(const Node& node, std::string_view key,
                          double min_value, double max_value) {
  return detail::RequireInRange(node, key, min_value, max_value,
                                node.param<double>(key));
}

inline double ReadInRange(const Node& node, std::string_view key,
                          double min_value, double max_value, double fallback) {
  return detail::RequireInRange(node, key, min_value, max_value,
                                node.param<double>(key, fallback));
}

inline std::optional<double> ReadOptionalFinite(const Node& node,
                                                std::string_view key) {
  const std::optional<double> value = node.optional_param<double>(key);
  if (!value) return std::nullopt;
  return detail::RequireFinite(node, key, *value);
}

inline std::optional<double> ReadOptionalPositive(const Node& node,
                                                  std::string_view key) {
  const std::optional<double> value = node.optional_param<double>(key);
  if (!value) return std::nullopt;
  return detail::RequirePositive(node, key, *value);
}

// --- Integer, slot, string, and duration parameter readers -------------------

inline int ReadPositiveInt(const Node& node, std::string_view key) {
  return detail::RequirePositiveInt(node, key, node.param<int>(key));
}

inline int ReadPositiveInt(const Node& node, std::string_view key,
                           int fallback) {
  return detail::RequirePositiveInt(node, key, node.param<int>(key, fallback));
}

inline int ReadNonNegativeInt(const Node& node, std::string_view key) {
  return detail::RequireNonNegativeInt(node, key, node.param<int>(key));
}

inline int ReadNonNegativeInt(const Node& node, std::string_view key,
                              int fallback) {
  return detail::RequireNonNegativeInt(node, key,
                                       node.param<int>(key, fallback));
}

inline int ReadBoundedInt(const Node& node, std::string_view key, int min_value,
                          int max_value) {
  return detail::RequireBoundedInt(node, key, min_value, max_value,
                                   node.param<int>(key));
}

inline int ReadBoundedInt(const Node& node, std::string_view key, int min_value,
                          int max_value, int fallback) {
  return detail::RequireBoundedInt(node, key, min_value, max_value,
                                   node.param<int>(key, fallback));
}

inline int ReadSlot(const Node& node, std::string_view key) {
  return detail::RequireSlot(node, key, node.param<int>(key));
}

inline int ReadSlot(const Node& node, std::string_view key, int fallback) {
  return detail::RequireSlot(node, key, node.param<int>(key, fallback));
}

inline std::string ReadNonEmptyString(const Node& node, std::string_view key) {
  return detail::RequireNonEmptyString(node, key, node.param<std::string>(key));
}

inline std::string ReadNonEmptyString(const Node& node, std::string_view key,
                                      std::string fallback) {
  return detail::RequireNonEmptyString(
      node, key, node.param<std::string>(key, std::move(fallback)));
}

inline Duration ReadMicros(const Node& node, std::string_view key) {
  return detail::RequireMicros(node, key, node.param<std::int64_t>(key));
}

inline Duration ReadMicros(const Node& node, std::string_view key,
                           std::int64_t fallback_us) {
  return detail::RequireMicros(node, key,
                               node.param<std::int64_t>(key, fallback_us));
}

// --- Scoped parameter reader -------------------------------------------------

// Reads validated parameters from a node's subsystem table, optionally scoped
// to a dotted subtable prefix (e.g. `Params(node, "shoulder")` reads
// `shoulder.<key>`).
class Params {
 public:
  explicit Params(const Node& node) : node_{&node} {}

  Params(const Node& node, std::string_view prefix)
      : node_{&node}, prefix_{NormalizePrefix(prefix)} {}

  Params section(std::string_view sub) const {
    return Params{*node_, key(sub)};
  }

  std::string key(std::string_view k) const {
    if (prefix_.empty()) return std::string{k};
    if (k.empty()) return prefix_;
    std::string full;
    full.reserve(prefix_.size() + 1 + k.size());
    full += prefix_;
    full += '.';
    full += k;
    return full;
  }

  template <class T>
  T get(std::string_view k) const {
    return node_->param<T>(key(k));
  }

  template <class T>
  T get(std::string_view k, T fallback) const {
    return node_->param<T>(key(k), std::move(fallback));
  }

  template <class T>
  std::optional<T> optional(std::string_view k) const {
    return node_->optional_param<T>(key(k));
  }

  double finite(std::string_view k) const { return ReadFinite(*node_, key(k)); }
  double finite(std::string_view k, double fallback) const {
    return ReadFinite(*node_, key(k), fallback);
  }

  double positive(std::string_view k) const {
    return ReadPositive(*node_, key(k));
  }
  double positive(std::string_view k, double fallback) const {
    return ReadPositive(*node_, key(k), fallback);
  }

  double non_negative(std::string_view k) const {
    return ReadNonNegative(*node_, key(k));
  }
  double non_negative(std::string_view k, double fallback) const {
    return ReadNonNegative(*node_, key(k), fallback);
  }

  double non_zero(std::string_view k) const {
    return ReadNonZero(*node_, key(k));
  }
  double non_zero(std::string_view k, double fallback) const {
    return ReadNonZero(*node_, key(k), fallback);
  }

  double in_range(std::string_view k, double min_value,
                  double max_value) const {
    return ReadInRange(*node_, key(k), min_value, max_value);
  }
  double in_range(std::string_view k, double min_value, double max_value,
                  double fallback) const {
    return ReadInRange(*node_, key(k), min_value, max_value, fallback);
  }

  std::optional<double> optional_finite(std::string_view k) const {
    return ReadOptionalFinite(*node_, key(k));
  }
  std::optional<double> optional_positive(std::string_view k) const {
    return ReadOptionalPositive(*node_, key(k));
  }

  int positive_int(std::string_view k) const {
    return ReadPositiveInt(*node_, key(k));
  }
  int positive_int(std::string_view k, int fallback) const {
    return ReadPositiveInt(*node_, key(k), fallback);
  }

  int non_negative_int(std::string_view k) const {
    return ReadNonNegativeInt(*node_, key(k));
  }
  int non_negative_int(std::string_view k, int fallback) const {
    return ReadNonNegativeInt(*node_, key(k), fallback);
  }

  int bounded_int(std::string_view k, int min_value, int max_value) const {
    return ReadBoundedInt(*node_, key(k), min_value, max_value);
  }
  int bounded_int(std::string_view k, int min_value, int max_value,
                  int fallback) const {
    return ReadBoundedInt(*node_, key(k), min_value, max_value, fallback);
  }

  int slot(std::string_view k) const { return ReadSlot(*node_, key(k)); }
  int slot(std::string_view k, int fallback) const {
    return ReadSlot(*node_, key(k), fallback);
  }

  std::string non_empty_string(std::string_view k) const {
    return ReadNonEmptyString(*node_, key(k));
  }
  std::string non_empty_string(std::string_view k, std::string fallback) const {
    return ReadNonEmptyString(*node_, key(k), std::move(fallback));
  }

  Duration micros(std::string_view k) const {
    return ReadMicros(*node_, key(k));
  }
  Duration micros(std::string_view k, std::int64_t fallback_us) const {
    return ReadMicros(*node_, key(k), fallback_us);
  }

  [[noreturn]] void fail(std::string_view k, std::string_view problem) const {
    ParamError(*node_, key(k), problem);
  }

 private:
  static std::string NormalizePrefix(std::string_view prefix) {
    while (!prefix.empty() && prefix.back() == '.') {
      prefix.remove_suffix(1);
    }
    return std::string{prefix};
  }

  const Node* node_;
  std::string prefix_;
};

}  // namespace talos
