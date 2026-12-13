#pragma once

// The hardware packet topics (/hw/state, /hw/command, /hw/request/<node>)
// as channels: each packet is decoded directly with this build's wire codecs
// and flattened from the decoded C++ struct into one sample per scalar,
// matching `launcher::HardwareRecordJson` channel-for-channel without a JSON
// serialize/reparse round-trip.
//
//   name   `<topic without its leading slash>/<member path>`: nested structs
//          as path segments, a device array element by its logical `id`
//          (a joystick by its `port`), a number array element by its index
//          ("hw/state/motors/1/velocity_rps", "hw/state/health/battery_v")
//   kind   bool for a boolean field, double for every numeric field
//   unit   from the member name's suffix (talOS/schema/unit_suffix.h)
//
// Strings (device names, the 64-bit ids, which are decimal strings, the
// gateway program) are not channels, except a motor, PWM, or LED request's
// mode: it is the double channel `.../motors/<id>/mode`,
// `.../pwm_outputs/<id>/mode`, or `.../leds/<id>/mode`, its wire value
// (`hardware::Mode`, `hardware::PwmMode`, `hardware::LedMode`), since a
// neutral motor and a 0 V demand, or off and a centre pulse, all have a
// demand of 0. A non-finite float/double sets `null = true` with NaN raw bits.
// `/hw/state/driver_station` is not flattened on the review read path: its
// channels are the ones live telemetry names
// (`telemetry::DriverStationChannels`).

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/launcher/hardware_record.h"
#include "talOS/telemetry/frames.h"

namespace studio::review {

struct HardwareSample {
  std::string name;
  talos::telemetry::ChannelKind kind{Talos::Telemetry::ChannelKind_Double};
  std::uint64_t raw{0};  // telemetry raw sample (RawFromDouble for a double)
  bool null{false};      // non-finite numeric reading: kind is unknown, raw NaN
};

// Every scalar of an already-decoded hardware packet, appended to `out`
// (cleared first). Produces nothing for `HardwareRecord::kNone`.
void FlattenHardwarePacket(std::string_view topic,
                           talos::launcher::HardwareRecord kind,
                           const talos::launcher::HardwarePacket& packet,
                           std::vector<HardwareSample>& out);

// Decodes `payload` directly with the wire codec for `kind` and flattens every
// scalar into `out` (cleared first). Produces nothing when `payload` does not
// decode.
void FlattenHardware(std::string_view topic,
                     talos::launcher::HardwareRecord kind,
                     std::span<const std::byte> payload,
                     std::vector<HardwareSample>& out);

}  // namespace studio::review
