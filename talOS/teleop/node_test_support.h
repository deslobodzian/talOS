#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <string>
#include <string_view>

#include "control/control_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "talOS/teleop/node.h"
#include "teleop/status_generated.h"

namespace talos::teleop::test_support {

inline constexpr std::uint32_t kTeleopEnabled = driver_station::kEnabled |
                                                driver_station::kTeleop |
                                                driver_station::kDsAttached;

inline constexpr std::string_view kMixedDefaults =
    "flag = false, position_m = 0.0, level = 'NONE', sample_count = 0, "
    "speed_frac = 0.0, 'inner/mode' = 'OFF', 'inner/offset_m' = 0.0";

template <class M>
struct ConsumerNode {
  explicit ConsumerNode(talos::Node& node)
      : node_{node}, target_{node}, ds_{node} {}
  void update() {
    const M* t = target_.get();
    seen = t != nullptr ? std::optional<M>{*t} : std::nullopt;
    source = std::string{target_.source()};
  }
  talos::Node& node_;
  talos::Target<M> target_;
  talos::DriverStation ds_;
  std::optional<M> seen;
  std::string source;
};

struct PausableTeleop {
  explicit PausableTeleop(talos::Node& node) : teleop{node} {}
  void update() {
    if (!paused) teleop.update();
  }
  Teleop teleop;
  bool paused{false};
};

driver_station::JoystickData MakeStick(float axis0 = 0.0f, float axis1 = 0.0f,
                                       float axis2 = 0.0f,
                                       std::uint32_t buttons = 0,
                                       bool connected = true);

driver_station::DriverStationData DsPacket(
    std::uint32_t flags, const driver_station::JoystickData& stick,
    std::size_t port = 0);

talos::testing::Sim MakeSim(std::string_view toml);

void Push(talos::testing::SimHardware& hw, talos::testing::Sim& sim,
          const driver_station::DriverStationData& data,
          talos::Duration d = std::chrono::milliseconds{60});

driver_station::JoystickData NeutralPovStick();

std::optional<::teleop::TeleopStatus> LatestStatus(
    const talos::testing::Sim& sim);

void ExpectStatus(const talos::testing::Sim& sim, bool armed,
                  bool disarmed_alert, ::teleop::BlockingInputKind kind,
                  int joy = -1, int input = -1);

std::string SubTeleop(std::string_view sub, std::string_view defaults,
                      std::initializer_list<std::string_view> bindings,
                      std::string_view extra = "");

std::string TeleopToml(std::string_view subsystems_toml);

const std::string& RollerToml();
const std::string& AxisToml();
const std::string& MultiInputToml();

// The roller's teleop lane as the producer last wrote it.
std::optional<talos::TargetEnvelope<control::VelocityTarget>> RollerLane(
    const talos::testing::Sim& sim);

}  // namespace talos::teleop::test_support
