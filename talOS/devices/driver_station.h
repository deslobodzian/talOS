#pragma once

// Driver Station and joystick handles for talos::Node (included by
// talOS/devices/devices.h): Joystick and DriverStation.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string_view>

#include "talOS/driver_station/driver_station.h"

namespace talos {

class Node;
namespace detail {
class DriverStationLink;  // driver_station.cc
struct DriverStationAccess;
}  // namespace detail

// One Driver Station joystick as a DriverStation handle saw it. A value: it
// does not change after it is read.
class Joystick {
 public:
  Joystick() = default;  // disconnected

  bool connected() const { return data_.connected; }
  int axis_count() const { return data_.axis_count; }
  int button_count() const { return data_.button_count; }
  int pov_count() const { return data_.pov_count; }
  // [-1, 1], whatever the packet carried (clamped; non-finite reads 0); 0
  // past axis_count.
  double axis(int index) const;
  bool button(int number) const;  // 1-based, as the DS numbers them
  // Degrees clockwise from up, in [0, 360); -1 centred, past pov_count, or
  // any other value the packet carried.
  int pov(int index = 0) const;
  std::string_view name() const;

 private:
  friend class DriverStation;
  explicit Joystick(const driver_station::JoystickData& data) : data_{data} {}
  driver_station::JoystickData data_{};
};

// The Driver Station packet the bridge forwards on /hw/state/driver_station
// (talos::hardware::kDriverStationTopic), decoded and latched. Take it in the
// constructor; every handle on a node shares one subscription.
//
//   explicit Shooter(talos::Node& n) : ds{n} {}
//   void update() { if (ds.teleop() && ds.joystick(0).button(1)) ... }
//
// Mode getters are false unless connected(), and joystick() is disconnected,
// so a silent Driver Station reads as disabled rather than as its last word.
class DriverStation {
 public:
  DriverStation() = default;
  explicit DriverStation(Node& node);
  // on_packet runs as each packet arrives, once it is latched (corrupt
  // packets are dropped and run nothing).
  DriverStation(Node& node, std::function<void()> on_packet);

  // A packet younger than [robot] command_timeout_us says the DS is
  // attached.
  bool connected() const;
  bool enabled() const;
  bool autonomous() const;
  bool teleop() const;
  bool test() const;
  bool estop() const;
  bool fms_attached() const;

  // kUnknown until the first packet, and for a byte outside the enum
  // (data() keeps the byte as sent).
  driver_station::Alliance alliance() const;
  // 1-3; 0 until the first packet, and for a byte outside 1-3 (data() keeps
  // the byte as sent).
  int station() const;
  double match_time() const;  // seconds, as the DS counts

  // FMS match metadata convenience getters (safe zero/empty defaults if
  // unbound; string views are bounded by strnlen to their fixed buffer size).
  std::string_view game_specific_message() const noexcept;
  std::uint16_t match_number() const noexcept;
  driver_station::MatchType match_type() const noexcept;
  std::string_view event_name() const noexcept;
  std::uint8_t replay_number() const noexcept;
  float match_time_s() const noexcept;

  Joystick joystick(std::size_t port) const;  // port < kMaxJoysticks

  // The latest decoded packet, as sent; zeros until the first.
  const driver_station::DriverStationData& data() const;

 private:
  friend struct detail::DriverStationAccess;  // the targets' side: access.h
  explicit DriverStation(detail::DriverStationLink* link) : link_{link} {}
  bool flag(driver_station::DsFlags flag) const;
  detail::DriverStationLink* link_{nullptr};
};

}  // namespace talos
