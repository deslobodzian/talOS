#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "talOS/node/node.h"

namespace talos {

namespace detail {
class TuningLink;
}  // namespace detail

// Canonical 64-bit FNV-1a key hash matching studio_bridge's
// /talos/command/param payloads ("<subsystem>.<key>").
std::uint64_t TuningParamHash(std::string_view subsystem,
                              std::string_view key) noexcept;

// Disabled-only live-tunable scalar parameter backed by a subsystem's TOML key
// (REQ-SAFE-49). Reads its initial value from TOML at construction (declaring
// the key for --describe), optionally accepts finite in-range updates on
// /talos/command/param strictly while HardwareLink reports fresh & disabled,
// and performs zero heap allocations during update().
class TunableDouble {
 public:
  TunableDouble() = default;
  TunableDouble(Node& node, std::string_view key, double min_value,
                double max_value);
  TunableDouble(Node& node, std::string_view key, double fallback,
                double min_value, double max_value);

  double value() const;
  double saved_value() const;
  double min_value() const;
  double max_value() const;
  bool modified() const;
  std::uint64_t key_hash() const;

 private:
  detail::TuningLink* link_{nullptr};
  std::size_t index_{0};
};

}  // namespace talos
