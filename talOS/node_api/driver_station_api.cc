// Driver Station & FMS section of node_api.h: wraps talos::DriverStation.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "talOS/devices/devices.h"
#include "talOS/node_api/internal.h"
#include "talOS/node_api/node_api.h"

namespace {

using namespace talos::node_api;

TalosJoystick JoystickOf(const talos::Joystick& joystick) {
  TalosJoystick out{};
  out.connected = joystick.connected();
  out.axis_count = joystick.axis_count();
  out.button_count = joystick.button_count();
  out.pov_count = joystick.pov_count();
  for (int n = 1; n <= 32; ++n) {
    if (joystick.button(n)) out.buttons |= 1u << (n - 1);
  }
  for (int i = 0; i < TALOS_DS_MAX_AXES; ++i) {
    out.axes[i] = static_cast<float>(joystick.axis(i));
  }
  for (int i = 0; i < TALOS_DS_MAX_POVS; ++i) out.povs[i] = joystick.pov(i);
  const std::string_view name = joystick.name();
  if (!name.empty()) {
    std::memcpy(out.name, name.data(), std::min(name.size(), sizeof out.name));
  }
  return out;
}

void CopyBoundedString(std::string_view src, char* dst, std::size_t cap) {
  if (cap == 0) return;
  const std::size_t n = std::min(src.size(), cap - 1);
  if (n > 0) std::memcpy(dst, src.data(), n);
  dst[n] = '\0';
}

}  // namespace

extern "C" {

int32_t talos_driver_station(TalosNode* node, TalosCallback on_packet,
                             void* user) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    std::function<void()> callback;
    if (on_packet != nullptr) {
      callback = Callback(on_packet, user, "Driver Station callback");
    }
    // The handle is a view; the subscription and the callback live on the
    // node.
    talos::DriverStation{AsNode(node), std::move(callback)};
    return TALOS_OK;
  });
}

int32_t talos_driver_station_read(TalosNode* node, TalosDriverStation* out) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out == nullptr) throw std::invalid_argument("null TalosDriverStation");
    const talos::DriverStation ds{AsNode(node)};
    *out = TalosDriverStation{
        .connected = ds.connected(),
        .enabled = ds.enabled(),
        .autonomous = ds.autonomous(),
        .teleop = ds.teleop(),
        .test = ds.test(),
        .estop = ds.estop(),
        .fms_attached = ds.fms_attached(),
        .alliance = static_cast<int32_t>(ds.alliance()),
        .station = ds.station(),
        .match_time_s = ds.match_time(),
    };
    for (std::size_t port = 0; port < TALOS_DS_MAX_JOYSTICKS; ++port) {
      out->joysticks[port] = JoystickOf(ds.joystick(port));
    }
    return TALOS_OK;
  });
}

int32_t talos_driver_station_fms(TalosNode* node, TalosFmsData* out) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out == nullptr) throw std::invalid_argument("null TalosFmsData");
    const talos::DriverStation ds{AsNode(node)};
    *out = TalosFmsData{
        .match_type = static_cast<int32_t>(ds.match_type()),
        .match_number = static_cast<int32_t>(ds.match_number()),
        .replay_number = static_cast<int32_t>(ds.replay_number()),
        .match_time_s = ds.match_time_s(),
    };
    CopyBoundedString(ds.game_specific_message(), out->game_specific_message,
                      sizeof out->game_specific_message);
    CopyBoundedString(ds.event_name(), out->event_name, sizeof out->event_name);
    return TALOS_OK;
  });
}

}  // extern "C"
