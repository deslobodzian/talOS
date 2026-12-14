#include "talOS/teleop/node_test_support.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <string>
#include <string_view>

#include "control/control_generated.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "teleop/status_generated.h"
#include "teleop/topics.h"

namespace talos::teleop::test_support {

namespace ds = talos::driver_station;
using talos::testing::Sim;
using talos::testing::SimHardware;

ds::JoystickData MakeStick(float axis0, float axis1, float axis2,
                           std::uint32_t buttons, bool connected) {
  ds::JoystickData stick{};
  stick.connected = connected;
  stick.axis_count = 4;
  stick.button_count = 12;
  stick.buttons = buttons;
  stick.axes[0] = axis0;
  stick.axes[1] = axis1;
  stick.axes[2] = axis2;
  return stick;
}

ds::DriverStationData DsPacket(std::uint32_t flags,
                               const ds::JoystickData& stick,
                               std::size_t port) {
  ds::DriverStationData data{};
  data.fms.flags = flags;
  data.joysticks[port] = stick;
  return data;
}

Sim MakeSim(std::string_view toml) {
  constexpr const char* kDummyMotor = R"(
[subsystems.dummy.motors.unused]
can_id = 1
)";
  return Sim::FromToml(std::string{kDummyMotor} + std::string{toml});
}

void Push(SimHardware& hw, Sim& sim, const ds::DriverStationData& data,
          talos::Duration d) {
  hw.set_driver_station(data);
  sim.step(d);
}

ds::JoystickData NeutralPovStick() {
  auto s = MakeStick();
  s.pov_count = 2;
  s.povs[0] = -1;
  s.povs[1] = -1;
  return s;
}

std::optional<::teleop::TeleopStatus> LatestStatus(const Sim& sim) {
  return sim.latest<::teleop::TeleopStatus>(::teleop::topics::kStatus);
}

void ExpectStatus(const Sim& sim, bool armed, bool disarmed_alert,
                  ::teleop::BlockingInputKind kind, int joy, int input) {
  const auto st = LatestStatus(sim);
  ASSERT_TRUE(st.has_value());
  EXPECT_EQ(st->armed(), armed);
  EXPECT_EQ(st->alert_warning_disarmed(), disarmed_alert);
  EXPECT_EQ(st->blocking_kind(), kind);
  EXPECT_EQ(st->blocking_joystick_index(), joy);
  EXPECT_EQ(st->blocking_input_index(), input);
}

std::string SubTeleop(std::string_view sub, std::string_view defaults,
                      std::initializer_list<std::string_view> bindings,
                      std::string_view extra) {
  std::string out =
      "[subsystems." + std::string{sub} + "]\nperiod_us = 20000\n";
  out += extra;
  if (!defaults.empty()) {
    out += "[subsystems." + std::string{sub} + ".teleop]\ndefaults = { " +
           std::string{defaults} + " }\n";
  }
  for (const std::string_view b : bindings) {
    out += "[[subsystems." + std::string{sub} + ".teleop.bindings]]\n" +
           std::string{b} + "\n";
  }
  return out;
}

std::string TeleopToml(std::string_view subsystems_toml) {
  return "[robot]\nperiod_us = 20000\ncommand_timeout_us = 100000\n" +
         std::string{subsystems_toml} +
         "[subsystems.teleop]\nperiod_us = 20000\n";
}

const std::string& RollerToml() {
  static const std::string kToml = TeleopToml(
      SubTeleop("roller", "feedforward_v = 0.0",
                {"button = 1\nwhile_held = { velocity_rps = 60.0 }"}));
  return kToml;
}

const std::string& AxisToml() {
  static const std::string kToml =
      TeleopToml(SubTeleop("arm", "feedforward_v = 0.0",
                           {"axis = 0\nfield = \"velocity_rps\"\nscale = 10.0\n"
                            "deadband_frac = 0.125"}));
  return kToml;
}

const std::string& MultiInputToml() {
  static const std::string kToml = TeleopToml(SubTeleop(
      "roller", "velocity_rps = 0.0, feedforward_v = 0.0",
      {"port = 0\naxis = 1\nfield = \"velocity_rps\"\nscale = 10.0\n"
       "deadband_frac = 0.1",
       "port = 1\nbutton = 3\nwhile_held = { velocity_rps = 20.0 }",
       "port = 0\npov = 90\npov_index = 1\nwhile_held = { velocity_rps "
       "= 30.0 }"}));
  return kToml;
}

std::optional<talos::TargetEnvelope<control::VelocityTarget>> RollerLane(
    const Sim& sim) {
  return talos::testing::LatestTarget<control::VelocityTarget>(sim, "roller",
                                                               "teleop");
}

}  // namespace talos::teleop::test_support
