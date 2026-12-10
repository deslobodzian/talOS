#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "control/control_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "talOS/teleop/node.h"
#include "teleop/status_generated.h"
#include "teleop/topics.h"

// matrix: n/a 1, 2, 6, 9, 11 (binding-mode unit tests; node matrix in
// node_test.cc)

namespace talos::teleop {
namespace {

using namespace std::chrono_literals;
using talos::testing::LatestTarget;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

constexpr std::uint32_t kTeleopEnabled =
    ds::kEnabled | ds::kTeleop | ds::kDsAttached;
constexpr std::uint32_t kTeleopDisabled = ds::kTeleop | ds::kDsAttached;

template <class M>
struct ConsumerNode {
  explicit ConsumerNode(talos::Node& node) : target_{node}, ds_{node} {}
  void update() {
    const M* t = target_.get();
    seen = t != nullptr ? std::optional<M>{*t} : std::nullopt;
  }
  talos::Target<M> target_;
  talos::DriverStation ds_;
  std::optional<M> seen;
};

ds::JoystickData MakeStick(float axis0 = 0.0f, float axis1 = 0.0f,
                           float axis2 = 0.0f, float axis3 = 0.0f,
                           std::uint32_t buttons = 0, bool connected = true) {
  ds::JoystickData stick{};
  stick.connected = connected;
  stick.axis_count = 4;
  stick.button_count = 12;
  stick.pov_count = 1;
  stick.povs[0] = -1;
  stick.buttons = buttons;
  stick.axes[0] = axis0;
  stick.axes[1] = axis1;
  stick.axes[2] = axis2;
  stick.axes[3] = axis3;
  return stick;
}

ds::DriverStationData DsPacket(std::uint32_t flags,
                               const ds::JoystickData& stick,
                               std::size_t port = 0) {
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
          talos::Duration step = 60ms) {
  hw.set_driver_station(data);
  sim.step(step);
}

std::optional<control::VelocityTarget> ActiveVelocity(const Sim& sim,
                                                      std::string_view sub) {
  const auto env = LatestTarget<control::VelocityTarget>(sim, sub, "teleop");
  if (!env || env->active == 0) return std::nullopt;
  return env->message;
}

// REQ-SAFE-14, REQ-OPS-55: thresholded analog triggers activate at/past
// threshold (both positive and negative thresholds), work with controllers
// resting at -1.0 for positive thresholds, and block OperatorArming until
// released below threshold.
TEST(TeleopBindings, AnalogTriggerThresholdsAndOperatorArming) {
  constexpr const char* kToml = R"(
[robot]
period_us = 20000
command_timeout_us = 100000

[subsystems.roller]
period_us = 20000

[subsystems.roller.teleop]
defaults = { feedforward_v = 0.0 }

[[subsystems.roller.teleop.bindings]]
axis = 2
threshold = 0.25
while_held = { velocity_rps = 50.0 }

[[subsystems.roller.teleop.bindings]]
axis = 3
threshold = -0.5
while_held = { velocity_rps = -30.0 }

[subsystems.teleop]
period_us = 20000
)";
  Sim sim = MakeSim(kToml);
  sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();

  // Trigger held past positive threshold at enable blocks arming as AXIS 2.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0.0f, 0.5f, 0.0f)));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());
  {
    const auto st =
        sim.latest<::teleop::TeleopStatus>(::teleop::topics::kStatus);
    ASSERT_TRUE(st.has_value());
    EXPECT_FALSE(st->armed());
    EXPECT_TRUE(st->alert_warning_disarmed());
    EXPECT_EQ(st->blocking_kind(), ::teleop::BlockingInputKind::AXIS);
    EXPECT_EQ(st->blocking_joystick_index(), 0);
    EXPECT_EQ(st->blocking_input_index(), 2);
  }

  // Trigger resting at -1.0 (below +0.25) and axis 3 at 0.0 (above -0.5)
  // arms cleanly without sending.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0.0f, -1.0f, 0.0f)));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());
  {
    const auto st =
        sim.latest<::teleop::TeleopStatus>(::teleop::topics::kStatus);
    ASSERT_TRUE(st.has_value());
    EXPECT_TRUE(st->armed());
  }

  // Just below +0.25 stays inactive; at/above +0.25 activates while_held.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0.0f, 0.24f, 0.0f)));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0.0f, 0.25f, 0.0f)));
  ASSERT_TRUE(ActiveVelocity(sim, "roller").has_value());
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->velocity_rps(), 50.0);

  // Release axis 2, pull axis 3 past negative threshold (-0.5).
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0.0f, 0.0f, -0.49f)));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0.0f, 0.0f, -0.5f)));
  ASSERT_TRUE(ActiveVelocity(sim, "roller").has_value());
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->velocity_rps(), -30.0);

  // Disable and re-enable while negative trigger is held -> blocks as AXIS 3.
  Push(hw, sim, DsPacket(kTeleopDisabled, MakeStick(0.0f, 0.0f, 0.0f, -0.8f)));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0.0f, 0.0f, -0.8f)));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());
  {
    const auto st =
        sim.latest<::teleop::TeleopStatus>(::teleop::topics::kStatus);
    ASSERT_TRUE(st.has_value());
    EXPECT_FALSE(st->armed());
    EXPECT_EQ(st->blocking_kind(), ::teleop::BlockingInputKind::AXIS);
    EXPECT_EQ(st->blocking_input_index(), 3);
  }
}

// REQ-SAFE-14: radio_group clears every other on_toggle binding in the same
// group immediately on the tick a new preset toggles ON, regardless of binding
// order, while leaving independent radio groups unaffected.
TEST(TeleopBindings, RadioGroupMutuallyExcludesPresets) {
  constexpr const char* kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.roller]
period_us = 20000

[subsystems.roller.teleop]
defaults = { velocity_rps = 0.0, feedforward_v = 0.0 }

[[subsystems.roller.teleop.bindings]]
button = 1
on_toggle = { velocity_rps = 10.0 }
radio_group = "speed"

[[subsystems.roller.teleop.bindings]]
button = 2
on_toggle = { velocity_rps = 25.0 }
radio_group = "speed"

[[subsystems.roller.teleop.bindings]]
axis = 2
threshold = 0.5
on_toggle = { velocity_rps = 40.0 }
radio_group = "speed"

[[subsystems.roller.teleop.bindings]]
button = 3
on_toggle = { feedforward_v = 1.5 }
radio_group = "boost"

[subsystems.teleop]
period_us = 20000
)";
  Sim sim = MakeSim(kToml);
  sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();

  // Arm at neutral.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());

  // Toggle preset 1 (button 1) ON, then release button 1.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, 1u << 0)));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  ASSERT_TRUE(ActiveVelocity(sim, "roller").has_value());
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->velocity_rps(), 10.0);
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->feedforward_v(), 0.0);

  // Toggle independent radio group "boost" (button 3) ON: both stay live.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, 1u << 2)));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  ASSERT_TRUE(ActiveVelocity(sim, "roller").has_value());
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->velocity_rps(), 10.0);
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->feedforward_v(), 1.5);

  // Toggle preset 2 (button 2, later in config order) ON: clears preset 1 on
  // the exact same tick while keeping "boost" ON.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, 1u << 1)), 20ms);
  ASSERT_TRUE(ActiveVelocity(sim, "roller").has_value());
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->velocity_rps(), 25.0);
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->feedforward_v(), 1.5);

  // Release button 2, then toggle trigger preset 3 (axis 2 >= 0.5) ON:
  // clears preset 2.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0.8f, 0)));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  ASSERT_TRUE(ActiveVelocity(sim, "roller").has_value());
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->velocity_rps(), 40.0);
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->feedforward_v(), 1.5);

  // Toggling trigger preset 3 again turns it OFF (boost remains at default
  // velocity_rps = 0.0); toggling boost OFF releases the lane completely.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0.8f, 0)));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  ASSERT_TRUE(ActiveVelocity(sim, "roller").has_value());
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->velocity_rps(), 0.0);
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->feedforward_v(), 1.5);

  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, 1u << 2)));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());
}

// REQ-SAFE-14: modifier_button chords require the modifier held to activate,
// release while_held cleanly when the modifier is released, and block arming
// if the modifier is held on enable.
TEST(TeleopBindings, ModifierButtonChordsAndArming) {
  constexpr const char* kToml = R"(
[robot]
period_us = 20000
command_timeout_us = 100000

[subsystems.roller]
period_us = 20000

[subsystems.roller.teleop]
defaults = { feedforward_v = 0.0 }

[[subsystems.roller.teleop.bindings]]
button = 1
modifier_button = 5
while_held = { velocity_rps = 75.0 }

[subsystems.teleop]
period_us = 20000
)";
  Sim sim = MakeSim(kToml);
  sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();

  constexpr std::uint32_t kBtn1 = 1u << 0;
  constexpr std::uint32_t kMod5 = 1u << 4;

  // Modifier held on enable blocks arming as BUTTON 5.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, kMod5)));
  {
    const auto st =
        sim.latest<::teleop::TeleopStatus>(::teleop::topics::kStatus);
    ASSERT_TRUE(st.has_value());
    EXPECT_FALSE(st->armed());
    EXPECT_EQ(st->blocking_kind(), ::teleop::BlockingInputKind::BUTTON);
    EXPECT_EQ(st->blocking_input_index(), 5);
  }

  // Release to arm.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());

  // Primary button alone does not activate.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, kBtn1)));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());

  // Modifier alone does not activate.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, kMod5)));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());

  // Modifier + primary activates.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, kMod5 | kBtn1)));
  ASSERT_TRUE(ActiveVelocity(sim, "roller").has_value());
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->velocity_rps(), 75.0);

  // Releasing the modifier while keeping primary held releases cleanly.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, kBtn1)));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());
}

// REQ-SAFE-14: on_press fires on the rising-edge tick only, releases on the
// next tick even while held, and does not synthesize a press across rearm.
TEST(TeleopBindings, OnPressOneShotAndRearmSuppression) {
  constexpr const char* kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.roller]
period_us = 20000

[subsystems.roller.teleop]
defaults = { feedforward_v = 0.0 }

[[subsystems.roller.teleop.bindings]]
button = 1
on_press = { velocity_rps = 33.0 }

[subsystems.teleop]
period_us = 20000
)";
  Sim sim = MakeSim(kToml);
  sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();

  constexpr std::uint32_t kBtn1 = 1u << 0;

  // Held on enable: disarmed, never synthesizes a press on rearm.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, kBtn1)));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());

  // Release arms without firing.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());

  // Rising edge: active on that single Teleop tick (20 ms period).
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, kBtn1)), 20ms);
  ASSERT_TRUE(ActiveVelocity(sim, "roller").has_value());
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->velocity_rps(), 33.0);

  // Next tick while still held: lane releases immediately.
  sim.step(20ms);
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());

  // Release and press again: fires once again.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()), 20ms);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, kBtn1)), 20ms);
  ASSERT_TRUE(ActiveVelocity(sim, "roller").has_value());
  EXPECT_DOUBLE_EQ(ActiveVelocity(sim, "roller")->velocity_rps(), 33.0);
  sim.step(20ms);
  EXPECT_FALSE(ActiveVelocity(sim, "roller").has_value());
}

// REQ-RT-06: Teleop::update() allocates nothing in steady state across
// thresholded triggers, radio-group switching, modifier chords, and on_press.
TEST(TeleopBindings, UpdateDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  constexpr const char* kToml = R"(
[robot]
period_us = 20000
command_timeout_us = 100000

[subsystems.roller]
period_us = 20000

[subsystems.roller.teleop]
defaults = { velocity_rps = 0.0, feedforward_v = 0.0 }

[[subsystems.roller.teleop.bindings]]
axis = 2
threshold = 0.3
while_held = { velocity_rps = 15.0 }
modifier_button = 5

[[subsystems.roller.teleop.bindings]]
button = 1
on_toggle = { velocity_rps = 30.0 }
radio_group = "preset"

[[subsystems.roller.teleop.bindings]]
button = 2
on_toggle = { velocity_rps = 45.0 }
radio_group = "preset"

[[subsystems.roller.teleop.bindings]]
button = 3
on_press = { feedforward_v = 2.0 }

[subsystems.teleop]
period_us = 20000
)";
  Sim sim = MakeSim(kToml);
  sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();

  // Warm up arming and one active target cycle so Sim/Target one-time init is
  // complete before measuring steady-state allocations.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, 1u << 0)), 40ms);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()), 40ms);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, 1u << 0)), 40ms);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()), 40ms);

  talos::testing::AllocationProbe probe;
  probe.start();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, 1u << 0)), 40ms);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0, 1u << 1)), 40ms);
  Push(
      hw, sim,
      DsPacket(kTeleopEnabled, MakeStick(0, 0, 0.8f, 0, (1u << 4) | (1u << 2))),
      40ms);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()), 40ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
}

}  // namespace
}  // namespace talos::teleop
