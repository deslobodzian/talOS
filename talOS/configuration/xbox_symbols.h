#pragma once

// WPILib standard Xbox controller symbolic button (1-based) and axis (0-based)
// names shared by teleop configuration parsing and driver controls.

#include <array>
#include <cstddef>
#include <optional>
#include <string_view>
#include <utility>

namespace talos::config {

// WPILib XboxController 1-based button IDs.
inline constexpr int kXboxButtonA = 1;
inline constexpr int kXboxButtonB = 2;
inline constexpr int kXboxButtonX = 3;
inline constexpr int kXboxButtonY = 4;
inline constexpr int kXboxButtonLeftBumper = 5;
inline constexpr int kXboxButtonRightBumper = 6;
inline constexpr int kXboxButtonBack = 7;
inline constexpr int kXboxButtonStart = 8;
inline constexpr int kXboxButtonLeftStick = 9;
inline constexpr int kXboxButtonRightStick = 10;

// WPILib XboxController 0-based axis indices.
inline constexpr int kXboxAxisLeftX = 0;
inline constexpr int kXboxAxisLeftY = 1;
inline constexpr int kXboxAxisLeftTrigger = 2;
inline constexpr int kXboxAxisRightTrigger = 3;
inline constexpr int kXboxAxisRightX = 4;
inline constexpr int kXboxAxisRightY = 5;

inline constexpr std::string_view kXboxButtonNamesList =
    "A, B, X, Y, LB, LEFT_BUMPER, RB, RIGHT_BUMPER, BACK, START, "
    "LEFT_STICK, RIGHT_STICK";

inline constexpr std::string_view kXboxAxisNamesList =
    "LEFT_X, LEFT_Y, LEFT_TRIGGER, RIGHT_TRIGGER, RIGHT_X, RIGHT_Y";

namespace detail {

constexpr char AsciiToUpper(char c) noexcept {
  return (c >= 'a' && c <= 'z') ? static_cast<char>(c - ('a' - 'A')) : c;
}

constexpr bool AsciiEqualsIgnoreCase(std::string_view lhs,
                                     std::string_view rhs) noexcept {
  if (lhs.size() != rhs.size()) return false;
  for (std::size_t i = 0; i < lhs.size(); ++i) {
    if (AsciiToUpper(lhs[i]) != AsciiToUpper(rhs[i])) return false;
  }
  return true;
}

inline constexpr std::array<std::pair<std::string_view, int>, 12>
    kXboxButtons{{
        {"A", kXboxButtonA},
        {"B", kXboxButtonB},
        {"X", kXboxButtonX},
        {"Y", kXboxButtonY},
        {"LB", kXboxButtonLeftBumper},
        {"LEFT_BUMPER", kXboxButtonLeftBumper},
        {"RB", kXboxButtonRightBumper},
        {"RIGHT_BUMPER", kXboxButtonRightBumper},
        {"BACK", kXboxButtonBack},
        {"START", kXboxButtonStart},
        {"LEFT_STICK", kXboxButtonLeftStick},
        {"RIGHT_STICK", kXboxButtonRightStick},
    }};

inline constexpr std::array<std::pair<std::string_view, int>, 6> kXboxAxes{{
    {"LEFT_X", kXboxAxisLeftX},
    {"LEFT_Y", kXboxAxisLeftY},
    {"LEFT_TRIGGER", kXboxAxisLeftTrigger},
    {"RIGHT_TRIGGER", kXboxAxisRightTrigger},
    {"RIGHT_X", kXboxAxisRightX},
    {"RIGHT_Y", kXboxAxisRightY},
}};

}  // namespace detail

// Case-insensitively maps a symbolic Xbox button name to its 1-based Driver
// Station button ID, or nullopt if unrecognized.
constexpr std::optional<int> ParseXboxButtonName(
    std::string_view name) noexcept {
  for (const auto& [symbol, id] : detail::kXboxButtons) {
    if (detail::AsciiEqualsIgnoreCase(name, symbol)) return id;
  }
  return std::nullopt;
}

// Case-insensitively maps a symbolic Xbox axis name to its 0-based Driver
// Station axis index, or nullopt if unrecognized.
constexpr std::optional<int> ParseXboxAxisName(std::string_view name) noexcept {
  for (const auto& [symbol, index] : detail::kXboxAxes) {
    if (detail::AsciiEqualsIgnoreCase(name, symbol)) return index;
  }
  return std::nullopt;
}

}  // namespace talos::config
