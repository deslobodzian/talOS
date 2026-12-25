#pragma once

#include <string_view>

namespace talos::hardware {

// SystemCore's native CAN ports are "can_s0" to "can_s4"; any other bus name
// is a CANivore. A device that names no bus is on kDefaultCanBus.
inline constexpr std::string_view kDefaultCanBus = "can_s2";
inline constexpr std::string_view kSystemCoreCanBusPrefix = "can_s";
inline constexpr char kLastSystemCoreCanBusDigit = '4';
inline constexpr bool IsSystemCoreCanBus(std::string_view bus) noexcept {
  return bus.size() == kSystemCoreCanBusPrefix.size() + 1 &&
         bus.starts_with(kSystemCoreCanBusPrefix) && bus.back() >= '0' &&
         bus.back() <= kLastSystemCoreCanBusDigit;
}

}  // namespace talos::hardware
