#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>

#include "talOS/simulation/gamepad.h"

namespace talos::simulation {

GamepadReader::GamepadReader(GamepadConfig config)
    : config_{std::move(config)} {}

GamepadReader::~GamepadReader() = default;

void GamepadReader::CloseSlot(std::size_t /*port*/,
                              bool /*log_disconnect*/) noexcept {}

void GamepadReader::TryOpenSlot(std::size_t /*port*/,
                                const std::string& /*path*/) noexcept {}

void GamepadReader::ProbeDisconnectedSlots(uint64_t /*now_us*/) noexcept {}

void GamepadReader::DrainSlot(std::size_t /*port*/) noexcept {}

void GamepadReader::Poll(uint64_t /*now_us*/) noexcept {
  if (config_.mode != GamepadMode::kNone && !unsupported_logged_) {
    unsupported_logged_ = true;
    std::fprintf(stderr,
                 "sim_gateway: native --gamepad is only supported on Linux; "
                 "use Studio's Sim DS browser gamepad on this OS\n");
  }
}

uint8_t GamepadReader::ApplyTo(
    std::array<driver_station::JoystickData, driver_station::kMaxJoysticks>&
    /*joysticks*/) const noexcept {
  return 0;
}

uint8_t GamepadReader::connected_mask() const noexcept { return 0; }

const driver_station::JoystickData& GamepadReader::slot(
    std::size_t /*port*/) const noexcept {
  static const driver_station::JoystickData kEmpty{};
  return kEmpty;
}

}  // namespace talos::simulation
