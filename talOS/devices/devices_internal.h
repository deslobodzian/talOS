#pragma once

// Package-private HardwareLink::Impl definition and helpers shared across
// //talOS/devices' implementation units (devices.cc, handles.cc). Listed only
// in `srcs`; never exported to callers.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/access.h"
#include "talOS/devices/devices.h"
#include "talOS/hardware/boot_history.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/messages.h"

namespace talos {

namespace detail {

// The sample for `id`, trying the slot it was found in last time first, so a
// state that keeps its devices in the same order from frame to frame costs one
// comparison per read instead of a scan.
template <class Sample, std::size_t N>
Sample FindSample(const std::array<Sample, N>& samples, std::size_t count,
                  std::uint16_t id, std::size_t& cached) {
  const std::size_t valid = std::min(count, N);
  if (cached < valid && samples[cached].id == id) return samples[cached];
  for (std::size_t i = 0; i < valid; ++i) {
    if (samples[i].id == id) {
      cached = i;
      return samples[i];
    }
  }
  return Sample{};
}

// Refuses post-start registration without mutating node state:
// Node::after_update checks `started` (throwing std::logic_error) before
// rejecting an empty callback (throwing std::invalid_argument).
void RequireConstruction(Node& node, std::string_view what);

}  // namespace detail

struct HardwareLink::Impl {
  struct Device {
    detail::DeviceKind kind;
    std::uint16_t id;
    std::string name;  // the config key the first handle named
    // NodeAccess::next_update of the update() that last commanded it (0:
    // never); commanded this tick only while it is the flushed update()'s,
    // so a command from an update() that threw never reaches a later flush.
    std::uint64_t set_update = 0;
    hardware::MotorRequest motor{};
    const hardware::MotorConfig* motor_config = nullptr;
    std::uint8_t hardware_index = 0;  // index in config.hardware.motors
    std::uint64_t clamped_count = 0;
    double position_offset = 0;  // Motor/Gyro software zero
    bool zeroed = false;         // position_offset was set by rezero
    // The position (yaw) of the last accepted State whose sample was valid,
    // in the hardware frame; 0 before one. A position read returns it while
    // the latched sample is invalid (HeldPosition).
    double held_position = 0;
    bool digital = false;
    hardware::PwmRequest pwm{};  // off: no pulse
    hardware::LedRequest led{};  // off
    const hardware::LedConfig* led_config = nullptr;
    // Where this device's sample was in the state arrays last time it was
    // read; a hint only, checked against the id on every read.
    mutable std::size_t sample_index = 0;
  };

  Node& node;
  config::RobotConfig config;
  std::uint64_t config_id = 0;
  Duration timeout{};

  std::vector<Device> devices;
  // Held while add_device grows `devices` and while an off-loop-thread
  // setter reads a device's kind and name for its error (OffThreadLabel):
  // the only access to `devices` from another thread. The loop thread's own
  // reads take no lock, since only it writes.
  mutable std::mutex devices_growth;
  std::vector<std::uint16_t> motor_ids;    // flush order
  std::vector<std::size_t> motor_devices;  // devices[] index, same order
  bool has_outputs = false;
  std::size_t request = 0;  // publisher index on node
  // NodeAccess::next_update of the update() in which a talos::Target of this
  // node last returned a target (note_live_target; 0: never). The flush
  // drives only when it is the update() that just ran.
  std::uint64_t live_target_update = 0;
  // The stderr line a flush prints when it holds outputs neutral for want
  // of a live target, built with the first output so the tick allocates
  // nothing; printed once per enabled spell.
  std::string withheld_line;
  bool withheld_reported = false;

  hardware::State state{};
  bool have_state = false;
  // The earliest sample time, on the accepted state's gateway clock, a
  // Driver Station packet may carry for a Target to select: where the states
  // accepted bound the start of the enable spell that state shows
  // (MarkSpell); 0 before any state.
  std::uint64_t spell_from_us = 0;
  hardware::BootHistory boots;
  Time state_published{};
  std::size_t state_subscription = 0;
  // The bridge's gateway-to-node clock mapping. The state is the gateway's
  // canonical wire bytes, which the bridge relays untouched (its
  // sample_time_us is what every request echoes, on the gateway clock), so
  // the mapping travels beside it on the bridge's own /hw/status, stamped
  // with the gateway boot it describes. The offset moves only with clock
  // drift and the filter's window, so the newest status (at most 20 ms old)
  // maps the newest state.
  Subscription<::bridge::BridgeStatus> bridge_status;

  // output_interruptions(): the bridge's owner timeout for this node, the
  // gateway boot and epoch the last request the flush sent echoed and the
  // node.now() of the update() that built it (valid once `flushed`), and
  // the request pairs counted up to that request.
  Duration owner_timeout{};
  bool flushed = false;
  std::uint64_t flushed_boot_id = 0;
  std::uint64_t flushed_epoch = 0;
  Time flushed_at{};
  std::uint64_t interruptions = 0;

  explicit Impl(Node& n) : node{n} {}

  bool InterruptedSinceFlush() const;
  std::uint64_t Interruptions() const;
  bool Fresh() const;
  Duration Age() const;
  bool Enabled() const;
  std::optional<Time> SampleTime() const;

  Device& At(std::size_t index, detail::DeviceKind kind);
  const Device& At(std::size_t index, detail::DeviceKind kind) const;
  Device& Output(std::size_t index, detail::DeviceKind kind,
                 std::string_view setter);
  std::string OffThreadLabel(std::size_t index, detail::DeviceKind kind) const;
  const Device& SensorAt(std::size_t index) const;

  void OnState(const void* data);
  void MarkSpell(const hardware::State& next);
  void ForgetZeros(const hardware::State& next);
  void HoldPositions();
  template <class Sample, std::size_t N>
  static void Hold(Device& device, const std::array<Sample, N>& samples,
                   std::size_t count) {
    const Sample sample =
        detail::FindSample(samples, count, device.id, device.sample_index);
    if (sample.valid) device.held_position = sample.position_rot;
  }
  static bool AbsoluteFrame(const Device& device);
  static bool Valid(const hardware::State& in, Device& device);
  void Commanded(Device& device) const;
  bool SetNonNeutral(std::uint64_t tick) const;
  void Flush();
};

}  // namespace talos
