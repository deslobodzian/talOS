#pragma once

// Non-blocking native USB gamepad reader for sim_gateway (REQ-DEV-05).
//
// Zero external dependencies: on Linux, reads <linux/joystick.h> js_event
// records via non-blocking O_RDONLY | O_NONBLOCK | O_CLOEXEC descriptors; on
// other platforms, compiles a stub that logs once when enabled and remains
// disconnected. Default mode is kNone so tests stay 100% hermetic.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

#include "talOS/driver_station/driver_station.h"

namespace talos::simulation {

// Matches <linux/joystick.h> JS_EVENT_* constants so ApplyLinuxJsEvent can be
// compiled and unit-tested on every host OS.
inline constexpr uint8_t kJsEventButton = 0x01;
inline constexpr uint8_t kJsEventAxis = 0x02;
inline constexpr uint8_t kJsEventInit = 0x80;
inline constexpr std::size_t kLinuxJsEventBytes = 8;

// Full-scale positive 16-bit signed axis reading in Linux joystick events.
inline constexpr float kJsAxisMaxCount = 32767.0F;

// Reprobe interval for disconnected gamepad device slots (500 ms).
inline constexpr uint64_t kGamepadProbePeriodUs = 500'000;

// Auto-scan covers /dev/input/js0 .. /dev/input/js3 -> joystick ports 0..3.
inline constexpr std::size_t kAutoGamepadSlots = 4;
static_assert(kAutoGamepadSlots <= driver_station::kMaxJoysticks);

// Per-slot, per-tick event drain cap so a flooded fd cannot starve the loop.
inline constexpr std::size_t kMaxGamepadEventsPerTick = 128;

enum class GamepadMode : uint8_t {
  kNone = 0,
  kAuto = 1,
  kDevicePath = 2,
};

struct GamepadConfig {
  GamepadMode mode{GamepadMode::kNone};
  std::string device_path;

  bool operator==(const GamepadConfig&) const = default;
};

// Parses --gamepad SPEC: "none", "auto", or an explicit device/FIFO path
// containing '/'. Throws std::invalid_argument naming "--gamepad" otherwise.
inline GamepadConfig ParseGamepadSpec(std::string_view spec) {
  if (spec.empty()) {
    throw std::invalid_argument("--gamepad must not be empty");
  }
  if (spec.find('\0') != std::string_view::npos) {
    throw std::invalid_argument("--gamepad must not contain NUL bytes");
  }
  if (spec == "none") {
    return GamepadConfig{.mode = GamepadMode::kNone, .device_path = {}};
  }
  if (spec == "auto") {
    return GamepadConfig{.mode = GamepadMode::kAuto, .device_path = {}};
  }
  if (spec.find('/') != std::string_view::npos) {
    return GamepadConfig{.mode = GamepadMode::kDevicePath,
                         .device_path = std::string{spec}};
  }
  throw std::invalid_argument(
      "--gamepad must be 'none', 'auto', or a device path: " +
      std::string{spec});
}

// Applies one decoded Linux <linux/joystick.h> js_event to `state`.
// Normalizes int16_t axes (-32768..32767) into finite [-1.0f, 1.0f], maps
// buttons 0..31 into `state.buttons`, tracks `axis_count`/`button_count`, and
// marks `state.connected = true`. Unknown event kinds or out-of-range indices
// are ignored without modifying `state` and return false.
inline bool ApplyLinuxJsEvent(uint8_t type, uint8_t number, int16_t value,
                              driver_station::JoystickData& state) noexcept {
  const uint8_t kind = static_cast<uint8_t>(type & ~kJsEventInit);
  if (kind == kJsEventAxis) {
    if (number >= driver_station::kMaxAxes) return false;
    const float raw = static_cast<float>(value) / kJsAxisMaxCount;
    const float normalized =
        std::isfinite(raw) ? std::clamp(raw, -1.0F, 1.0F) : 0.0F;
    state.axes[number] = normalized;
    state.axis_count =
        std::max<uint8_t>(state.axis_count, static_cast<uint8_t>(number + 1));
    state.connected = true;
    return true;
  }
  if (kind == kJsEventButton) {
    if (number >= driver_station::kMaxButtons) return false;
    const uint32_t bit = uint32_t{1} << number;
    if (value != 0) {
      state.buttons |= bit;
    } else {
      state.buttons &= ~bit;
    }
    state.button_count =
        std::max<uint8_t>(state.button_count, static_cast<uint8_t>(number + 1));
    state.connected = true;
    return true;
  }
  return false;
}

class GamepadReader {
 public:
  explicit GamepadReader(GamepadConfig config = {});
  ~GamepadReader();

  GamepadReader(const GamepadReader&) = delete;
  GamepadReader& operator=(const GamepadReader&) = delete;

  // Non-blocking per-tick update: probes disconnected slots at most once per
  // kGamepadProbePeriodUs and drains up to kMaxGamepadEventsPerTick events per
  // open device. Handles EAGAIN/EWOULDBLOCK cleanly and closes/disconnects on
  // ENODEV/EIO/EOF.
  void Poll(uint64_t now_us) noexcept;

  // Writes every currently connected native gamepad slot into `joysticks` and
  // returns a bitmask (bit p == 1 << p) of ports owned by native gamepads.
  uint8_t ApplyTo(
      std::array<driver_station::JoystickData, driver_station::kMaxJoysticks>&
          joysticks) const noexcept;

  // Bitmask of currently connected native gamepad ports.
  uint8_t connected_mask() const noexcept;

  // Read-only view of port `port` (empty disconnected state if out of range).
  const driver_station::JoystickData& slot(std::size_t port) const noexcept;

 private:
  struct Slot {
    int fd{-1};
    driver_station::JoystickData data{};
    std::array<uint8_t, kLinuxJsEventBytes> partial{};
    std::size_t partial_len{0};
  };

  void CloseSlot(std::size_t port, bool log_disconnect) noexcept;
  void ProbeDisconnectedSlots(uint64_t now_us) noexcept;
  void TryOpenSlot(std::size_t port, const std::string& path) noexcept;
  void DrainSlot(std::size_t port) noexcept;

  GamepadConfig config_;
#if defined(__linux__)
  std::array<Slot, driver_station::kMaxJoysticks> slots_{};
  bool probed_once_{false};
  uint64_t last_probe_us_{0};
#else
  bool unsupported_logged_{false};
#endif
};

}  // namespace talos::simulation
