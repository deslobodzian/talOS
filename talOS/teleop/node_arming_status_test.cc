#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>

#include "control/control_generated.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "talOS/teleop/node.h"
#include "talOS/teleop/node_test_support.h"
#include "teleop/status_generated.h"
#include "teleop/topics.h"

// matrix: n/a 1, 2, 6, 9, 11, 12 (arming and status tests; node matrix in
// node_test.cc)

namespace talos::teleop {
namespace {

using namespace std::chrono_literals;
using talos::testing::Sim;
using talos::testing::SimHardware;
using test_support::AxisToml;
using test_support::ConsumerNode;
using test_support::DsPacket;
using test_support::ExpectStatus;
using test_support::kTeleopEnabled;
using test_support::LatestStatus;
using test_support::MakeSim;
using test_support::MakeStick;
using test_support::MultiInputToml;
using test_support::NeutralPovStick;
using test_support::PausableTeleop;
using test_support::Push;
using test_support::RollerLane;
using test_support::RollerToml;
using test_support::SubTeleop;
using test_support::TeleopToml;
namespace ds = talos::driver_station;

// AxisToml with its axis binding's deadband_frac set to `frac`, or left out
// when `frac` is empty.
std::string AxisTomlWithDeadband(std::string_view frac) {
  std::string config{AxisToml()};
  const std::string old_line{"deadband_frac = 0.125\n"};
  config.replace(config.find(old_line), old_line.size(),
                 frac.empty() ? std::string{}
                              : "deadband_frac = " + std::string{frac} + "\n");
  return config;
}

TEST(TeleopNode, StickDisconnectedReleasesLaneOnce) {
  Sim sim = MakeSim(RollerToml());
  auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));

  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
  ASSERT_TRUE(roller.seen.has_value());
  const auto lane_count = [&] {
    return talos::detail::SimAccess::message_count(
        sim, "/roller/target/teleop",
        sizeof(talos::TargetEnvelope<control::VelocityTarget>));
  };

  // Stick disconnected
  hw.set_driver_station(
      DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1, /*connected=*/false)));
  sim.step(60ms);
  EXPECT_FALSE(roller.seen.has_value());
  const std::uint64_t count_after_release = lane_count();

  // Subsequent steps with disconnected stick send nothing
  sim.step(40ms);
  sim.step(40ms);
  EXPECT_EQ(lane_count(), count_after_release);

  // Reconnecting with the button already held is not fresh input.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
  EXPECT_FALSE(roller.seen.has_value());
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
  EXPECT_TRUE(roller.seen.has_value());
}

TEST(TeleopNode, AbsentSpareControllerDoesNotBlockRearm) {
  std::string config{RollerToml()};
  const std::string marker{"[subsystems.teleop]"};
  config.insert(config.find(marker),
                "[[subsystems.roller.teleop.bindings]]\nport = 1\nbutton = 2\n"
                "while_held = { velocity_rps = 5.0 }\n\n");
  Sim sim = MakeSim(config);
  auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
  ASSERT_TRUE(roller.seen.has_value());
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 60.0);
}

// REQ-SAFE-31: started with a trigger held, teleop sends no target until it
// is released
TEST(TeleopNode, StartupHeldTriggerDoesNotCommandOrSynthesizeToggle) {
  for (const std::string action : {"while_held", "on_toggle"}) {
    std::string config{RollerToml()};
    config.replace(config.find("while_held"), std::string{"while_held"}.size(),
                   action);
    Sim sim = MakeSim(config);
    auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
    sim.add<Teleop>("teleop");
    SimHardware hw{sim};
    hw.enable();
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
    EXPECT_FALSE(roller.seen);
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
    EXPECT_FALSE(roller.seen);
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
    ASSERT_TRUE(roller.seen);
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
    EXPECT_EQ(roller.seen.has_value(), action == "on_toggle");
  }
}

TEST(TeleopNode, BoundPovMustBeReleasedBeforeArmingEvenFromAnotherDirection) {
  for (const std::string action : {"while_held", "on_toggle"}) {
    std::string config{RollerToml()};
    config.replace(config.find("button = 1"), std::string{"button = 1"}.size(),
                   "pov = 90");
    config.replace(config.find("while_held"), std::string{"while_held"}.size(),
                   action);
    Sim sim = MakeSim(config);
    auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
    sim.add<Teleop>("teleop");
    SimHardware hw{sim};
    hw.enable();
    const auto packet = [&](int angle) {
      auto stick = MakeStick();
      stick.pov_count = 1;
      stick.povs[0] = static_cast<std::int16_t>(angle);
      Push(hw, sim, DsPacket(kTeleopEnabled, stick));
    };
    packet(0);  // A different direction is still not a released POV.
    EXPECT_FALSE(roller.seen);
    packet(90);
    EXPECT_FALSE(roller.seen);
    packet(-1);
    EXPECT_FALSE(roller.seen);
    packet(90);
    ASSERT_TRUE(roller.seen);
    EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 60.0);
  }
}

// REQ-SAFE-14
TEST(TeleopNode, HeldAxisMustReturnToNeutralAfterDsLossOrDisable) {
  Sim sim = MakeSim(AxisToml());
  auto& arm = sim.add<ConsumerNode<control::VelocityTarget>>("arm");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1)));
  EXPECT_FALSE(arm.seen);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1)));
  ASSERT_TRUE(arm.seen);
  for (const bool stale : {false, true}) {
    if (stale) {
      hw.stop_driver_station();
      sim.step(150ms);
    } else {
      Push(hw, sim, DsPacket(ds::kTeleop | ds::kDsAttached, MakeStick(1)));
    }
    EXPECT_FALSE(arm.seen);
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1)));
    EXPECT_FALSE(arm.seen);
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
    EXPECT_FALSE(arm.seen);
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1)));
    ASSERT_TRUE(arm.seen);
  }
}

// REQ-CONTRACT-24, REQ-SAFE-14: after a disable with the axis held, the lane
// rearms only once the axis returns inside its deadband_frac (0.05 when the
// binding states none; inclusive), and an axis resting inside the band that
// armed it commands nothing on the armed ticks that follow, since the
// arming-neutral band is the output dead zone. The arming evaluation itself
// never sends (talos::OperatorArming arms for the evaluations after it), so
// the judged window must hold the first armed ticks and the consumer's view
// of them.
TEST(TeleopNode, HeldAxisRearmsInsideItsDeadbandAndSendsNothingThere) {
  struct Row {
    const char* deadband;
    float rest;
    bool arms;
  };
  constexpr std::uint32_t kTeleopDisabled = ds::kTeleop | ds::kDsAttached;
  // The window the resting stick is held and judged for, in 20 ms periods
  // after the rest reading is set at R. Teleop runs after the consumer and
  // before SimHardware at each instant, so: R+20 teleop still reads the held
  // stick, then the rest reading is published; R+40 the arming evaluation
  // reads it and arms, sending nothing; R+60 the first armed tick, R+80 the
  // second; the consumer sees them at R+80 and R+100. The window runs to
  // R+200, so it holds all of that whatever the same-instant order.
  constexpr int kWindowPeriods = 10;
  // The upper edge: Driver Station axes are floats, compared as doubles.
  // 0.0625f is exact, so it pins the inclusive edge; 0.05f is
  // 0.0500000007450580596923828125, about 7.5e-10 above the double 0.05, so
  // a reading of exactly 0.05f lies outside a 0.05 deadband and never arms.
  for (const Row& row :
       {Row{"", 0.04f, true}, Row{"", 0.06f, false}, Row{"0.05", 0.0499f, true},
        Row{"0.05", 0.05f, false}, Row{"0.05", 0.0501f, false},
        Row{"0.0625", 0.0625f, true}, Row{"0.2", 0.15f, true},
        Row{"0.2", 0.25f, false}}) {
    SCOPED_TRACE(std::string{"deadband_frac '"} + row.deadband +
                 "', axis returns to " + std::to_string(row.rest));
    Sim sim = MakeSim(AxisTomlWithDeadband(row.deadband));
    auto& arm = sim.add<ConsumerNode<control::VelocityTarget>>("arm");
    sim.add<Teleop>("teleop");
    SimHardware hw{sim};
    hw.enable();
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.5f)));
    ASSERT_TRUE(arm.seen);
    Push(hw, sim, DsPacket(kTeleopDisabled, MakeStick(0.5f)));
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.5f)));
    EXPECT_FALSE(arm.seen) << "held at 0.5 through a disable";
    hw.set_driver_station(DsPacket(kTeleopEnabled, MakeStick(row.rest)));
    // The first period of the window (0: none) in which the lane went
    // active, and in which the consumer got a target, with what each carried.
    int lane_active_period = 0;
    double lane_rps = 0.0;
    int consumer_period = 0;
    double consumer_rps = 0.0;
    for (int period = 1; period <= kWindowPeriods; ++period) {
      sim.step(20ms);
      const auto lane = talos::testing::LatestTarget<control::VelocityTarget>(
          sim, "arm", "teleop");
      if (lane_active_period == 0 && lane && lane->active != 0) {
        lane_active_period = period;
        lane_rps = lane->message.velocity_rps();
      }
      if (consumer_period == 0 && arm.seen) {
        consumer_period = period;
        consumer_rps = arm.seen->velocity_rps();
      }
    }
    EXPECT_EQ(lane_active_period, 0)
        << "resting at " << row.rest << ", the lane went active at R+"
        << 20 * lane_active_period << " ms with " << lane_rps << " rps";
    EXPECT_EQ(consumer_period, 0)
        << "resting at " << row.rest << ", the consumer got " << consumer_rps
        << " rps at R+" << 20 * consumer_period << " ms";
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.5f)));
    EXPECT_EQ(arm.seen.has_value(), row.arms);
  }
}

// REQ-SAFE-14
TEST(TeleopNode, OwnEvaluationGapRequiresNeutralEvenWithFreshDs) {
  Sim sim = MakeSim(AxisToml());
  auto& arm = sim.add<ConsumerNode<control::VelocityTarget>>("arm");
  auto& teleop = sim.add<PausableTeleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1)));
  ASSERT_TRUE(arm.seen);
  teleop.paused = true;
  sim.step(150ms);
  teleop.paused = false;
  sim.step(60ms);
  EXPECT_FALSE(arm.seen);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1)));
  ASSERT_TRUE(arm.seen);
}

// REQ-SAFE-14: gateway reboot (boot_id change), Driver Station dropout, and
// producer evaluation stall each disarm teleop and keep every lane inactive
// until the held axis, button (while_held / on_toggle), or POV input returns
// to neutral.
TEST(TeleopNode, HeldInputsWaitForNeutralAcrossRebootDsDropoutAndStall) {
  struct InputSpec {
    const char* name;
    const char* binding_toml;
    bool is_toggle;
    bool is_pov;
    ds::JoystickData held;
    ds::JoystickData alt_non_neutral;
  };
  auto held_axis = NeutralPovStick();
  held_axis.axes[0] = 1.0f;
  auto held_button = NeutralPovStick();
  held_button.buttons = 1u;
  auto held_pov = NeutralPovStick();
  held_pov.povs[1] = 90;
  auto alt_pov = NeutralPovStick();
  alt_pov.povs[1] = 180;

  const InputSpec inputs[] = {
      {"axis",
       "axis = 0\nfield = \"velocity_rps\"\nscale = 10.0\n"
       "deadband_frac = 0.125",
       false, false, held_axis, NeutralPovStick()},
      {"button while_held", "button = 1\nwhile_held = { velocity_rps = 60.0 }",
       false, false, held_button, NeutralPovStick()},
      {"button on_toggle", "button = 1\non_toggle = { velocity_rps = 60.0 }",
       true, false, held_button, NeutralPovStick()},
      {"pov while_held",
       "pov = 90\npov_index = 1\nwhile_held = { velocity_rps = 60.0 }", false,
       true, held_pov, alt_pov},
      {"pov on_toggle",
       "pov = 90\npov_index = 1\non_toggle = { velocity_rps = 60.0 }", true,
       true, held_pov, alt_pov},
  };
  enum class Transition { kGatewayReboot, kDsDropout, kProducerStall };
  const std::pair<const char*, Transition> transitions[] = {
      {"gateway reboot", Transition::kGatewayReboot},
      {"ds dropout", Transition::kDsDropout},
      {"producer stall", Transition::kProducerStall},
  };

  for (const InputSpec& input : inputs) {
    for (const auto& [transition_name, transition] : transitions) {
      SCOPED_TRACE(std::string{input.name} + " across " + transition_name);
      Sim sim = MakeSim(TeleopToml(
          SubTeleop("roller", "feedforward_v = 0.0", {input.binding_toml})));
      auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
      auto& teleop = sim.add<PausableTeleop>("teleop");
      SimHardware hw{sim};
      hw.enable();

      // Arm at neutral, then hold the input and confirm the lane is active.
      Push(hw, sim, DsPacket(kTeleopEnabled, NeutralPovStick()));
      Push(hw, sim, DsPacket(kTeleopEnabled, input.held));
      ASSERT_TRUE(roller.seen.has_value());
      ASSERT_TRUE(RollerLane(sim).has_value());
      EXPECT_EQ(RollerLane(sim)->active, 1);
      ASSERT_TRUE(LatestStatus(sim).has_value());
      EXPECT_TRUE(LatestStatus(sim)->armed());

      switch (transition) {
        case Transition::kGatewayReboot:
          hw.reboot();
          sim.step(60ms);
          break;
        case Transition::kDsDropout:
          hw.stop_driver_station();
          sim.step(150ms);
          EXPECT_FALSE(roller.seen.has_value());
          ASSERT_TRUE(RollerLane(sim).has_value());
          EXPECT_EQ(RollerLane(sim)->active, 0);
          Push(hw, sim, DsPacket(kTeleopEnabled, input.held));
          break;
        case Transition::kProducerStall:
          teleop.paused = true;
          sim.step(150ms);
          teleop.paused = false;
          sim.step(60ms);
          break;
      }

      // Still held: teleop must stay disarmed and keep the target lane
      // inactive.
      EXPECT_FALSE(roller.seen.has_value());
      ASSERT_TRUE(RollerLane(sim).has_value());
      EXPECT_EQ(RollerLane(sim)->active, 0);
      ASSERT_TRUE(LatestStatus(sim).has_value());
      EXPECT_FALSE(LatestStatus(sim)->armed());
      EXPECT_TRUE(LatestStatus(sim)->alert_warning_disarmed());

      // Continuing to hold the input never rearms.
      Push(hw, sim, DsPacket(kTeleopEnabled, input.held));
      EXPECT_FALSE(roller.seen.has_value());
      EXPECT_EQ(RollerLane(sim)->active, 0);
      EXPECT_FALSE(LatestStatus(sim)->armed());

      // For POVs, moving to a different non-neutral angle does not rearm.
      if (input.is_pov) {
        for (const auto& stick : {input.alt_non_neutral, input.held}) {
          Push(hw, sim, DsPacket(kTeleopEnabled, stick));
          EXPECT_FALSE(roller.seen.has_value());
          EXPECT_EQ(RollerLane(sim)->active, 0);
          EXPECT_FALSE(LatestStatus(sim)->armed());
        }
      }

      // Returning to neutral rearms without commanding or synthesizing a
      // toggle.
      Push(hw, sim, DsPacket(kTeleopEnabled, NeutralPovStick()));
      EXPECT_FALSE(roller.seen.has_value());
      EXPECT_EQ(RollerLane(sim)->active, 0);
      ASSERT_TRUE(LatestStatus(sim).has_value());
      EXPECT_TRUE(LatestStatus(sim)->armed());
      EXPECT_FALSE(LatestStatus(sim)->alert_warning_disarmed());

      // Fresh input after neutral drives the lane again.
      Push(hw, sim, DsPacket(kTeleopEnabled, input.held));
      ASSERT_TRUE(roller.seen.has_value());
      EXPECT_EQ(RollerLane(sim)->active, 1);

      // For on_toggle, releasing after the fresh press keeps it latched.
      if (input.is_toggle) {
        Push(hw, sim, DsPacket(kTeleopEnabled, NeutralPovStick()));
        EXPECT_TRUE(roller.seen.has_value());
        EXPECT_EQ(RollerLane(sim)->active, 1);
      }
    }
  }
}

// REQ-SAFE-14: an on_toggle binding latched on and then released must clear its
// latch and release the target lane across gateway reboot, DS dropout, and
// producer stall, staying inactive until freshly pressed again.
TEST(TeleopNode, LatchedToggleClearsAcrossRebootDsDropoutAndStallWhenReleased) {
  auto pressed_button = NeutralPovStick();
  pressed_button.buttons = 1u;
  auto pressed_pov = NeutralPovStick();
  pressed_pov.povs[1] = 90;

  struct TriggerSpec {
    const char* name;
    const char* binding_toml;
    ds::JoystickData pressed;
  };
  const TriggerSpec triggers[] = {
      {"button", "button = 1\non_toggle = { velocity_rps = 60.0 }",
       pressed_button},
      {"pov", "pov = 90\npov_index = 1\non_toggle = { velocity_rps = 60.0 }",
       pressed_pov},
  };
  enum class Transition { kGatewayReboot, kDsDropout, kProducerStall };
  const std::pair<const char*, Transition> transitions[] = {
      {"gateway reboot", Transition::kGatewayReboot},
      {"ds dropout", Transition::kDsDropout},
      {"producer stall", Transition::kProducerStall},
  };

  for (const TriggerSpec& trigger : triggers) {
    for (const auto& [transition_name, transition] : transitions) {
      SCOPED_TRACE(std::string{trigger.name} + " across " + transition_name);
      Sim sim = MakeSim(TeleopToml(
          SubTeleop("roller", "feedforward_v = 0.0", {trigger.binding_toml})));
      auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
      auto& teleop = sim.add<PausableTeleop>("teleop");
      SimHardware hw{sim};
      hw.enable();

      // Arm, press to latch on, then release trigger while staying latched.
      Push(hw, sim, DsPacket(kTeleopEnabled, NeutralPovStick()));
      Push(hw, sim, DsPacket(kTeleopEnabled, trigger.pressed));
      Push(hw, sim, DsPacket(kTeleopEnabled, NeutralPovStick()));
      ASSERT_TRUE(roller.seen.has_value());
      ASSERT_TRUE(RollerLane(sim).has_value());
      EXPECT_EQ(RollerLane(sim)->active, 1);

      switch (transition) {
        case Transition::kGatewayReboot:
          hw.reboot();
          sim.step(60ms);
          break;
        case Transition::kDsDropout:
          hw.stop_driver_station();
          sim.step(150ms);
          Push(hw, sim, DsPacket(kTeleopEnabled, NeutralPovStick()));
          break;
        case Transition::kProducerStall:
          teleop.paused = true;
          sim.step(150ms);
          teleop.paused = false;
          sim.step(60ms);
          break;
      }

      // Latch must be cleared and the lane inactive until pressed again.
      EXPECT_FALSE(roller.seen.has_value());
      ASSERT_TRUE(RollerLane(sim).has_value());
      EXPECT_EQ(RollerLane(sim)->active, 0);

      Push(hw, sim, DsPacket(kTeleopEnabled, trigger.pressed));
      ASSERT_TRUE(roller.seen.has_value());
      EXPECT_EQ(RollerLane(sim)->active, 1);
    }
  }
}

// REQ-OPS-55: /teleop/status reports armed state, alert_warning_disarmed
// (only while enabled in teleop and disarmed; never while disabled, e-stopped,
// or in autonomous), and the exact blocking axis/button/POV until inputs return
// to neutral.
TEST(TeleopNode, PublishesStatusAndDisarmedAlertForHeldAxisButtonAndPov) {
  Sim sim = MakeSim(MultiInputToml());
  sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();

  const auto push_sticks = [&](std::uint32_t flags,
                               const ds::JoystickData& stick0,
                               const ds::JoystickData& stick1) {
    ds::DriverStationData data{};
    data.fms.flags = flags;
    data.joysticks[0] = stick0;
    data.joysticks[1] = stick1;
    Push(hw, sim, data);
  };

  // Disabled with an axis held: disarmed, but alert_warning_disarmed is FALSE.
  constexpr std::uint32_t kTeleopDisabled = ds::kTeleop | ds::kDsAttached;
  auto held_axis = NeutralPovStick();
  held_axis.axes[1] = 0.8f;
  push_sticks(kTeleopDisabled, held_axis, NeutralPovStick());
  ASSERT_TRUE(LatestStatus(sim).has_value());
  EXPECT_FALSE(LatestStatus(sim)->armed());
  EXPECT_FALSE(LatestStatus(sim)->alert_warning_disarmed());

  // Autonomous enabled: teleop is inactive, alert_warning_disarmed is FALSE.
  constexpr std::uint32_t kAutoEnabled =
      ds::kEnabled | ds::kAutonomous | ds::kDsAttached;
  push_sticks(kAutoEnabled, NeutralPovStick(), NeutralPovStick());
  ASSERT_TRUE(LatestStatus(sim).has_value());
  EXPECT_FALSE(LatestStatus(sim)->armed());
  EXPECT_FALSE(LatestStatus(sim)->alert_warning_disarmed());

  // Enable teleop with axis 1 on port 0 held -> disarmed alert + exact axis.
  push_sticks(kTeleopEnabled, held_axis, NeutralPovStick());
  ExpectStatus(sim, false, true, ::teleop::BlockingInputKind::AXIS, 0, 1);

  // Release -> armed, alert clears, blocker resets to NONE/-1/-1.
  push_sticks(kTeleopEnabled, NeutralPovStick(), NeutralPovStick());
  ExpectStatus(sim, true, false, ::teleop::BlockingInputKind::NONE);

  // E-stopped teleop with an axis held: disarms and keeps
  // alert_warning_disarmed FALSE.
  push_sticks(kTeleopEnabled | ds::kEStop, held_axis, NeutralPovStick());
  ASSERT_TRUE(LatestStatus(sim).has_value());
  EXPECT_FALSE(LatestStatus(sim)->armed());
  EXPECT_FALSE(LatestStatus(sim)->alert_warning_disarmed());

  // Disable then re-enable with button 3 on port 1 held -> BUTTON / 1 / 3.
  auto held_btn = NeutralPovStick();
  held_btn.buttons = 1u << 2;  // 1-based button 3
  push_sticks(kTeleopDisabled, NeutralPovStick(), held_btn);
  EXPECT_FALSE(LatestStatus(sim)->alert_warning_disarmed());
  push_sticks(kTeleopEnabled, NeutralPovStick(), held_btn);
  ExpectStatus(sim, false, true, ::teleop::BlockingInputKind::BUTTON, 1, 3);

  // Release -> armed again.
  push_sticks(kTeleopEnabled, NeutralPovStick(), NeutralPovStick());
  ExpectStatus(sim, true, false, ::teleop::BlockingInputKind::NONE);

  // Disable then re-enable with POV 1 on port 0 deflected in another direction.
  auto held_pov = NeutralPovStick();
  held_pov.povs[1] = 180;
  push_sticks(kTeleopDisabled, held_pov, NeutralPovStick());
  push_sticks(kTeleopEnabled, held_pov, NeutralPovStick());
  ExpectStatus(sim, false, true, ::teleop::BlockingInputKind::POV, 0, 1);

  // Release POV -> armed, alert clears, blocker resets.
  push_sticks(kTeleopEnabled, NeutralPovStick(), NeutralPovStick());
  ExpectStatus(sim, true, false, ::teleop::BlockingInputKind::NONE);
}

// REQ-OPS-55, REQ-RT-06: while disarmed with a held axis, button, or POV,
// Teleop::update() (blocking-input scan, arming evaluation, and /teleop/status
// publication) allocates nothing.
TEST(TeleopNode, DisarmedStatusUpdateDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  Sim sim = MakeSim(MultiInputToml());
  sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();

  auto held_axis = NeutralPovStick();
  held_axis.axes[1] = 0.8f;
  auto held_btn = NeutralPovStick();
  held_btn.buttons = 1u << 2;
  auto held_pov = NeutralPovStick();
  held_pov.povs[1] = 180;

  struct Case {
    const char* label;
    ds::JoystickData stick0;
    ds::JoystickData stick1;
    ::teleop::BlockingInputKind kind;
  };
  constexpr std::uint32_t kTeleopDisabled = ds::kTeleop | ds::kDsAttached;
  for (const Case& c : {Case{"held axis", held_axis, NeutralPovStick(),
                             ::teleop::BlockingInputKind::AXIS},
                        Case{"held button", NeutralPovStick(), held_btn,
                             ::teleop::BlockingInputKind::BUTTON},
                        Case{"held pov", held_pov, NeutralPovStick(),
                             ::teleop::BlockingInputKind::POV}}) {
    SCOPED_TRACE(c.label);
    ds::DriverStationData data{};
    data.joysticks[0] = c.stick0;
    data.joysticks[1] = c.stick1;
    data.fms.flags = kTeleopDisabled;
    Push(hw, sim, data);
    data.fms.flags = kTeleopEnabled;
    Push(hw, sim, data);

    talos::testing::AllocationProbe probe;
    probe.start();
    sim.step(100ms);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();

    const auto st = LatestStatus(sim);
    ASSERT_TRUE(st.has_value());
    EXPECT_FALSE(st->armed());
    EXPECT_TRUE(st->alert_warning_disarmed());
    EXPECT_EQ(st->blocking_kind(), c.kind);
  }
}

// REQ-SAFE-14: when controller port 0 is armed and driving subsystem A, a
// second bound controller (port 1) connecting or reconnecting with a held
// input disarms shared arming_ and releases subsystem A's lane until every
// connected bound input returns to neutral.
TEST(TeleopNode, MultiControllerConnectAndReconnectWithHeldInputDisarmsAll) {
  Sim sim = MakeSim(TeleopToml(
      SubTeleop(
          "roller", "feedforward_v = 0.0",
          {"port = 0\nbutton = 1\nwhile_held = { velocity_rps = 60.0 }"}) +
      SubTeleop("arm", "feedforward_v = 0.0",
                {"port = 1\naxis = 0\nfield = \"velocity_rps\"\nscale = 10.0\n"
                 "deadband_frac = 0.1"})));
  auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  auto& arm = sim.add<ConsumerNode<control::VelocityTarget>>("arm");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();

  const auto push_sticks = [&](const ds::JoystickData& stick0,
                               const ds::JoystickData& stick1) {
    ds::DriverStationData data{};
    data.fms.flags = kTeleopEnabled;
    data.joysticks[0] = stick0;
    data.joysticks[1] = stick1;
    Push(hw, sim, data);
  };
  const auto latest_status = [&sim] {
    return sim.latest<::teleop::TeleopStatus>(::teleop::topics::kStatus);
  };
  const ds::JoystickData disconnected = MakeStick(0, 0, 0, 0, false);

  // Arm with only port 0 connected, then drive roller from port 0.
  push_sticks(MakeStick(), disconnected);
  push_sticks(MakeStick(0, 0, 0, 1), disconnected);
  ASSERT_TRUE(roller.seen.has_value());
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 60.0);
  ASSERT_TRUE(RollerLane(sim).has_value());
  EXPECT_EQ(RollerLane(sim)->active, 1);
  ASSERT_TRUE(latest_status().has_value());
  EXPECT_TRUE(latest_status()->armed());

  // Port 1 connects with a held axis: shared arming_ disarms and roller's lane
  // is released even though port 0 stayed connected.
  push_sticks(MakeStick(0, 0, 0, 1), MakeStick(0.8f));
  EXPECT_FALSE(roller.seen.has_value());
  EXPECT_FALSE(arm.seen.has_value());
  EXPECT_EQ(RollerLane(sim)->active, 0);
  ASSERT_TRUE(latest_status().has_value());
  EXPECT_FALSE(latest_status()->armed());
  EXPECT_TRUE(latest_status()->alert_warning_disarmed());

  // Releasing port 0 alone is not enough while port 1 stays deflected.
  push_sticks(MakeStick(), MakeStick(0.8f));
  push_sticks(MakeStick(0, 0, 0, 1), MakeStick(0.8f));
  EXPECT_FALSE(roller.seen.has_value());
  EXPECT_FALSE(arm.seen.has_value());

  // Both controllers neutral -> rearms; fresh inputs drive both lanes.
  push_sticks(MakeStick(), MakeStick());
  ASSERT_TRUE(latest_status().has_value());
  EXPECT_TRUE(latest_status()->armed());
  push_sticks(MakeStick(0, 0, 0, 1), MakeStick(1.0f));
  ASSERT_TRUE(roller.seen.has_value());
  ASSERT_TRUE(arm.seen.has_value());
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 60.0);
  EXPECT_NEAR(arm.seen->velocity_rps(), 10.0, 1e-6);

  // Port 1 disconnects, then reconnects with held axis while port 0 is driving
  // roller: reconnect disarms shared arming_ and releases roller's lane again.
  push_sticks(MakeStick(0, 0, 0, 1), disconnected);
  ASSERT_TRUE(roller.seen.has_value());
  EXPECT_EQ(RollerLane(sim)->active, 1);

  push_sticks(MakeStick(0, 0, 0, 1), MakeStick(0.8f));
  EXPECT_FALSE(roller.seen.has_value());
  EXPECT_FALSE(arm.seen.has_value());
  EXPECT_EQ(RollerLane(sim)->active, 0);
  ASSERT_TRUE(latest_status().has_value());
  EXPECT_FALSE(latest_status()->armed());
  EXPECT_TRUE(latest_status()->alert_warning_disarmed());
}

// REQ-SAFE-31: when Teleop starts or restarts while /hw/state/driver_station
// already holds kEnabled | kTeleop with a deflected stick, Teleop starts
// disarmed (OperatorArming disarmed) and keeps its target lane released until
// the stick returns to neutral.
TEST(TeleopNode,
     StartAndRestartWithPreexistingDeflectedStickStartsDisarmedAndReleased) {
  Sim sim = MakeSim(AxisToml());
  auto& arm = sim.add<ConsumerNode<control::VelocityTarget>>("arm");
  SimHardware hw{sim};
  hw.enable();

  const auto latest_status = [&sim] {
    return sim.latest<::teleop::TeleopStatus>(::teleop::topics::kStatus);
  };
  const auto arm_lane = [&sim] {
    return talos::testing::LatestTarget<control::VelocityTarget>(sim, "arm",
                                                                 "teleop");
  };

  // Publish enabled teleop with a deflected stick BEFORE Teleop attaches.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1.0f)));
  ASSERT_TRUE(
      sim.latest<talos::hardware::Packet>(talos::hardware::kDriverStationTopic)
          .has_value());

  // Cold start while /hw/state/driver_station already holds kEnabled | kTeleop
  // with a deflected stick: starts disarmed, reports the blocking axis, and
  // releases the lane once until the stick returns to neutral.
  sim.add<Teleop>("teleop");
  sim.step(60ms);
  ASSERT_TRUE(latest_status().has_value());
  EXPECT_FALSE(latest_status()->armed());
  EXPECT_TRUE(latest_status()->alert_warning_disarmed());
  EXPECT_EQ(latest_status()->blocking_kind(),
            ::teleop::BlockingInputKind::AXIS);
  EXPECT_EQ(latest_status()->blocking_joystick_index(), 0);
  EXPECT_EQ(latest_status()->blocking_input_index(), 0);
  EXPECT_FALSE(arm.seen.has_value());
  ASSERT_TRUE(arm_lane().has_value());
  EXPECT_EQ(arm_lane()->active, 0);

  // Return to neutral to arm, then deflect to actively drive the lane.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  ASSERT_TRUE(latest_status().has_value());
  EXPECT_TRUE(latest_status()->armed());
  EXPECT_FALSE(latest_status()->alert_warning_disarmed());
  EXPECT_FALSE(arm.seen.has_value());

  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1.0f)));
  ASSERT_TRUE(arm.seen.has_value());
  EXPECT_NEAR(arm.seen->velocity_rps(), 10.0, 1e-6);
  ASSERT_TRUE(arm_lane().has_value());
  EXPECT_EQ(arm_lane()->active, 1);

  // Restart Teleop mid-run while /hw/state/driver_station already holds
  // kEnabled | kTeleop with the deflected stick (and while the pre-restart
  // lane envelope is still younger than command_timeout_us): the restarted
  // Teleop must start disarmed and immediately release the target lane once,
  // staying silent on subsequent disarmed ticks until the stick returns to
  // neutral.
  const auto lane_count = [&sim] {
    return talos::detail::SimAccess::message_count(
        sim, "/arm/target/teleop",
        sizeof(talos::TargetEnvelope<control::VelocityTarget>));
  };
  sim.remove("teleop");
  sim.add<Teleop>("teleop");
  sim.step(40ms);
  ASSERT_TRUE(latest_status().has_value());
  EXPECT_FALSE(latest_status()->armed());
  EXPECT_TRUE(latest_status()->alert_warning_disarmed());
  EXPECT_EQ(latest_status()->blocking_kind(),
            ::teleop::BlockingInputKind::AXIS);
  EXPECT_FALSE(arm.seen.has_value());
  ASSERT_TRUE(arm_lane().has_value());
  EXPECT_EQ(arm_lane()->active, 0);
  const std::uint64_t count_after_release = lane_count();

  // Keeping the stick deflected never rearms, drives, or spams releases.
  sim.step(120ms);
  EXPECT_FALSE(latest_status()->armed());
  EXPECT_FALSE(arm.seen.has_value());
  EXPECT_EQ(arm_lane()->active, 0);
  EXPECT_EQ(lane_count(), count_after_release);

  // Returning to neutral rearms without driving; a fresh deflection then
  // drives again.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  EXPECT_TRUE(latest_status()->armed());
  EXPECT_FALSE(latest_status()->alert_warning_disarmed());
  EXPECT_FALSE(arm.seen.has_value());
  EXPECT_EQ(arm_lane()->active, 0);

  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1.0f)));
  ASSERT_TRUE(arm.seen.has_value());
  EXPECT_NEAR(arm.seen->velocity_rps(), 10.0, 1e-6);
  EXPECT_EQ(arm_lane()->active, 1);
}

}  // namespace
}  // namespace talos::teleop
