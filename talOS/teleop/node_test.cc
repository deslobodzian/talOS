#include "talOS/teleop/node.h"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "control/control_generated.h"
#include "schema_test/shapes_generated.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "talOS/process/test_support.h"
#include "talOS/schema/field_path.h"
#include "talOS/teleop/node_test_support.h"

namespace talos::teleop {
namespace {

using namespace std::chrono_literals;
using talos::testing::Sim;
using talos::testing::SimHardware;
using talos::testing::ThrowsContaining;
using test_support::AxisToml;
using test_support::ConsumerNode;
using test_support::DsPacket;
using test_support::kMixedDefaults;
using test_support::kTeleopEnabled;
using test_support::MakeSim;
using test_support::MakeStick;
using test_support::PausableTeleop;
using test_support::Push;
using test_support::RollerLane;
using test_support::RollerToml;
using test_support::SubTeleop;
using test_support::TeleopToml;
namespace ds = talos::driver_station;

// The node test matrix for a producer (REQ-CONTRACT-24): the case names are
// the matrix's, which //tools:check_node_matrix looks for. The producer cases
// assert the lane's own envelope (active, released) besides what a consumer's
// Target accepts, since a consumer rejects a disabled or stale lane whatever
// the producer sends.

// REQ-CONTRACT-24
TEST(TeleopNode, SendsAtALiveInput) {
  Sim sim = MakeSim(RollerToml());
  auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));

  // Initially not pressed
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0)));
  EXPECT_FALSE(roller.seen.has_value());

  // Press button 1 (1-based, bit 0 in buttons mask: 1u << 0 = 1)
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
  if (!roller.seen.has_value()) {
    FAIL() << "Expected teleop target";
  }
  const auto& pressed = roller.seen.value();
  EXPECT_DOUBLE_EQ(pressed.velocity_rps(), 60.0);
  EXPECT_EQ(roller.source, "teleop");
  ASSERT_TRUE(RollerLane(sim).has_value());
  EXPECT_EQ(RollerLane(sim)->active, 1);
  EXPECT_EQ(RollerLane(sim)->mode_since_us(),
            talos::testing::DriverStationGeneration(sim));

  // Release button 1
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0)));
  EXPECT_FALSE(roller.seen.has_value());
  EXPECT_EQ(RollerLane(sim)->active, 0);
}

// REQ-CONTRACT-24
TEST(TeleopNode, PovAndToggleEdgesResetOnSafetyTransitions) {
  for (const std::string trigger : {"button = 1", "pov = 90\npov_index = 1"}) {
    for (const std::string action : {"while_held", "on_toggle"}) {
      SCOPED_TRACE(trigger + action);
      const std::string config = TeleopToml(
          SubTeleop("roller", "feedforward_v = 0.0",
                    {trigger + "\n" + action + " = { velocity_rps = 60.0 }"}));
      Sim sim = MakeSim(config);
      auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
      sim.add<Teleop>("teleop");
      SimHardware hw{sim};
      hw.enable();
      Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
      auto packet = [&](bool pressed, std::uint32_t flags = kTeleopEnabled,
                        bool connected = true) {
        auto stick = MakeStick(0, 0, 0, pressed ? 1 : 0, connected);
        stick.pov_count = 2;
        stick.povs[0] = -1;
        stick.povs[1] = pressed ? 90 : -1;
        Push(hw, sim, DsPacket(flags, stick));
      };
      packet(false);
      EXPECT_FALSE(roller.seen);
      packet(true);
      if (!roller.seen.has_value()) {
        FAIL() << "Expected teleop target";
      }
      const auto& pressed = roller.seen.value();
      EXPECT_DOUBLE_EQ(pressed.velocity_rps(), 60.0);
      packet(true);  // Holding never generates another rising edge.
      EXPECT_TRUE(roller.seen);
      packet(false);
      EXPECT_EQ(roller.seen.has_value(), action == "on_toggle");
      packet(true);
      EXPECT_EQ(roller.seen.has_value(), action == "while_held");
      packet(false);
      packet(true);  // Latch back on.
      EXPECT_TRUE(roller.seen);
      for (const auto flags :
           {ds::kDsAttached | ds::kTeleop,
            ds::kDsAttached | ds::kEnabled | ds::kAutonomous}) {
        packet(false, flags);
        EXPECT_FALSE(roller.seen);
        packet(false);
        EXPECT_FALSE(roller.seen);  // No stale toggle on re-enable.
        packet(true);
        EXPECT_TRUE(roller.seen);
      }
      packet(false, kTeleopEnabled, false);
      EXPECT_FALSE(roller.seen);
      packet(false);
      EXPECT_FALSE(roller.seen);
      packet(true);
      EXPECT_TRUE(roller.seen);
      hw.stop_driver_station();
      sim.step(300ms);
      EXPECT_FALSE(roller.seen);
      packet(false);
      EXPECT_FALSE(roller.seen);
    }
  }
}

TEST(TeleopNode, RichStructFieldEncoding) {
  Sim sim = MakeSim(TeleopToml(
      SubTeleop("mechanism", "sample_count = 0, speed_frac = 0.0",
                {"button = 2\nwhile_held = { flag = true, position_m = 3.5, "
                 "level = \"TOP\", \"inner/mode\" = \"HIGH\", "
                 "\"inner/offset_m\" = 1.25 }"})));
  auto& mech = sim.add<ConsumerNode<schema_test::Mixed>>("mechanism");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));

  // Button 2 (bit 1: mask 2)
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 2)));
  ASSERT_TRUE(mech.seen.has_value());
  const auto& seen = mech.seen.value();
  EXPECT_TRUE(seen.flag());
  EXPECT_DOUBLE_EQ(seen.position_m(), 3.5);
  EXPECT_EQ(seen.level(), schema_test::Level::TOP);
  EXPECT_EQ(seen.inner().mode(), schema_test::Mode::HIGH);
  EXPECT_FLOAT_EQ(seen.inner().offset_m(), 1.25f);
}

TEST(TeleopNode, PrecedenceBetweenTwoBindingsOnOneField) {
  Sim sim = MakeSim(TeleopToml(
      SubTeleop("roller", "feedforward_v = 0.0",
                {"button = 1\nwhile_held = { velocity_rps = 10.0 }",
                 "button = 2\nwhile_held = { velocity_rps = 20.0 }"})));
  auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));

  // Both button 1 and button 2 held (mask 3: bits 0 and 1)
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 3)));
  ASSERT_TRUE(roller.seen.has_value());
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(),
                   10.0);  // First binding in list wins

  // Only button 2 held (mask 2)
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 2)));
  ASSERT_TRUE(roller.seen.has_value());
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 20.0);

  // Neither held
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0)));
  EXPECT_FALSE(roller.seen.has_value());
}

TEST(TeleopNode, AxisDeadbandEdgeAndContinuousScaling) {
  Sim sim = MakeSim(AxisToml());
  auto& arm = sim.add<ConsumerNode<control::VelocityTarget>>("arm");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));

  // Inside deadband (|axis| = 0.0625 <= 0.125) -> none live -> released
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0625f)));
  EXPECT_FALSE(arm.seen.has_value());

  // At deadband edge (|axis| = 0.125 <= 0.125) -> none live -> released
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.125f)));
  EXPECT_FALSE(arm.seen.has_value());

  // Just above deadband (0.2125 -> 1.0), full scale (1.0 -> 10.0), and
  // negative axis (-0.5625 -> -5.0).
  for (const auto& [axis, expected_rps] :
       {std::pair{0.2125f, 1.0}, std::pair{1.0f, 10.0},
        std::pair{-0.5625f, -5.0}}) {
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(axis)));
    ASSERT_TRUE(arm.seen.has_value()) << axis;
    EXPECT_NEAR(arm.seen->velocity_rps(), expected_rps, 1e-6);
  }
}

// REQ-RT-06: with a held axis, each tick's binding evaluation, field
// encoding and lane write allocate nothing (nor does the consumer's Target).
TEST(TeleopNode, UpdateDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  Sim sim = MakeSim(AxisToml());
  auto& arm = sim.add<ConsumerNode<control::VelocityTarget>>("arm");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(-0.5625f)));
  ASSERT_TRUE(arm.seen.has_value());
  talos::testing::AllocationProbe probe;
  probe.start();
  sim.step(100ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  ASSERT_TRUE(arm.seen.has_value());
  EXPECT_NEAR(arm.seen->velocity_rps(), -5.0, 1e-6);
}

// REQ-CONTRACT-24: an axis output that does not fit its field releases the
// whole lane, though the button binding is still live, and the lane
// recovers on the next output that fits. A float field is the one an axis
// in [-1, 1] (REQ-CONTRACT-44) can overflow: a finite scale past FLT_MAX.
TEST(TeleopNode, OverflowingAxisOutputReleasesEntireLaneAndRecovers) {
  Sim sim = MakeSim(TeleopToml(
      SubTeleop("mechanism", kMixedDefaults,
                {"button = 1\nwhile_held = { flag = true }",
                 "axis = 0\nfield = \"inner/offset_m\"\nscale = 1e40"})));
  auto& mechanism = sim.add<ConsumerNode<schema_test::Mixed>>("mechanism");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));

  auto push = [&](float axis, std::uint32_t flags = kTeleopEnabled) {
    Push(hw, sim, DsPacket(flags, MakeStick(axis, 0, 0, 1)));
  };
  // Just past the default 0.05 deadband: a small output that fits.
  constexpr float kSmall = 0.06f;
  push(kSmall);
  ASSERT_TRUE(mechanism.seen);
  EXPECT_TRUE(mechanism.seen->flag());
  EXPECT_TRUE(std::isfinite(mechanism.seen->position_m()));
  EXPECT_TRUE(std::isfinite(mechanism.seen->inner().offset_m()));
  EXPECT_GT(mechanism.seen->inner().offset_m(), 0.0);

  // Full deflection, 1e40, does not narrow to a float: fail closed, even
  // though the button binding is still live.
  push(1.0f);
  EXPECT_FALSE(mechanism.seen);
  push(kSmall);
  EXPECT_TRUE(mechanism.seen);
  push(kSmall, ds::kTeleop | ds::kDsAttached);
  EXPECT_FALSE(mechanism.seen);
  push(kSmall);
  EXPECT_FALSE(mechanism.seen);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  push(kSmall);
  EXPECT_TRUE(mechanism.seen);
  hw.stop_driver_station();
  sim.step(150ms);
  EXPECT_FALSE(mechanism.seen);
}

// REQ-CONTRACT-44: an axis the packet carries past [-1, 1] drives a double
// field at most at full scale, so the largest finite scale cannot overflow
// to infinity and the target is sent, not released.
TEST(TeleopNode, OutOfRangeAxisDrivesAtMostFullScale) {
  Sim sim = MakeSim(TeleopToml(
      SubTeleop("mechanism", kMixedDefaults,
                {"axis = 0\nfield = \"position_m\"\nscale = 1e308"})));
  auto& mechanism = sim.add<ConsumerNode<schema_test::Mixed>>("mechanism");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  for (const float axis : {4.0f, -4.0f}) {
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(axis)));
    ASSERT_TRUE(mechanism.seen) << axis;
    EXPECT_EQ(mechanism.seen->position_m(), std::copysign(1e308, axis));
  }
}

// REQ-SAFE-13: disabled with the button still held, the lane is released
// once and nothing more is written.
TEST(TeleopNode, DisabledRobotReleasesItsLanes) {
  Sim sim = MakeSim(RollerToml());
  auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));

  // Enabled, button 1 pressed
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
  ASSERT_TRUE(roller.seen.has_value());

  const auto lane_count = [&] {
    return talos::detail::SimAccess::message_count(
        sim, "/roller/target/teleop",
        sizeof(talos::TargetEnvelope<control::VelocityTarget>));
  };

  // Disabled
  const std::uint32_t kTeleopDisabled = ds::kTeleop | ds::kDsAttached;
  hw.set_driver_station(DsPacket(kTeleopDisabled, MakeStick(0, 0, 0, 1)));
  sim.step(40ms);
  EXPECT_FALSE(roller.seen.has_value());
  EXPECT_EQ(RollerLane(sim)->active, 0);
  const std::uint64_t count_after_release = lane_count();

  // Next ticks while disabled: no further sends
  sim.step(40ms);
  sim.step(40ms);
  EXPECT_EQ(lane_count(), count_after_release);
}

// REQ-CONTRACT-24
TEST(TeleopNode, NonTeleopModeReleasesTeleopLane) {
  Sim sim = MakeSim(RollerToml());
  auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();

  // Armed and driving in teleop.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
  ASSERT_TRUE(roller.seen.has_value());
  ASSERT_TRUE(RollerLane(sim).has_value());
  ASSERT_EQ(RollerLane(sim)->active, 1);

  // Autonomous with the button still held, then neutral (which would arm
  // an operator producer in a mode that it serves), then pressed again: the
  // teleop lane itself stays released throughout, whatever the consumer's
  // policy would select.
  const std::uint32_t kAutoEnabled =
      ds::kEnabled | ds::kAutonomous | ds::kDsAttached;
  const struct {
    const char* step;
    std::uint32_t buttons;
  } kSteps[] = {{"held", 1}, {"neutral", 0}, {"pressed", 1}};
  for (const auto& step : kSteps) {
    SCOPED_TRACE(step.step);
    Push(hw, sim, DsPacket(kAutoEnabled, MakeStick(0, 0, 0, step.buttons)));
    ASSERT_TRUE(RollerLane(sim).has_value());
    EXPECT_EQ(RollerLane(sim)->active, 0);
  }
}

// REQ-SAFE-13
TEST(TeleopNode, DriverStationLossReleasesItsLanes) {
  Sim sim = MakeSim(RollerToml());
  auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));

  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
  ASSERT_TRUE(roller.seen.has_value());
  // Stop driver station packets (stale after command_timeout_us = 100ms)
  hw.stop_driver_station();
  sim.step(150ms);
  EXPECT_FALSE(roller.seen.has_value());
  EXPECT_EQ(RollerLane(sim)->active, 0);
}

// REQ-SAFE-13: a disable shorter than one teleop period (a radio blip) is
// drained together with the re-enable, so no update() samples it; the new
// mode generation alone must disarm a held stick until it returns to neutral.
TEST(TeleopNode, NewGenerationDisarms) {
  Sim sim = MakeSim(AxisToml());
  auto& arm = sim.add<ConsumerNode<control::VelocityTarget>>("arm");
  auto& teleop = sim.add<PausableTeleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1)));
  ASSERT_TRUE(arm.seen);
  // Two skipped evaluations stay well inside command_timeout_us, so only the
  // generation can disarm.
  teleop.paused = true;
  Push(hw, sim, DsPacket(ds::kTeleop | ds::kDsAttached, MakeStick(1)), 20ms);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1)), 20ms);
  teleop.paused = false;
  sim.step(60ms);
  EXPECT_FALSE(arm.seen);
  const auto lane = talos::testing::LatestTarget<control::VelocityTarget>(
      sim, "arm", "teleop");
  ASSERT_TRUE(lane.has_value());
  EXPECT_EQ(lane->active, 0);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1)));
  ASSERT_TRUE(arm.seen);
}

constexpr const char* kPartialToml = R"(
[robot]
period_us = 20000
[subsystems.mechanism.teleop]
defaults = { flag = false, position_m = 2.0, level = "BOTTOM", sample_count = 7, speed_frac = 0.5, "inner/mode" = "LOW", "inner/offset_m" = 1.25 }
[[subsystems.mechanism.teleop.bindings]]
button = 1
while_held = { position_m = 3.5 }
[subsystems.teleop]
)";

TEST(TeleopNode, PartialBindingPublishesExplicitDefaultsIncludingNestedFields) {
  Sim sim = MakeSim(kPartialToml);
  auto& mechanism = sim.add<ConsumerNode<schema_test::Mixed>>("mechanism");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  EXPECT_FALSE(mechanism.seen);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
  ASSERT_TRUE(mechanism.seen);
  EXPECT_DOUBLE_EQ(mechanism.seen->position_m(), 3.5);
  EXPECT_FALSE(mechanism.seen->flag());
  EXPECT_EQ(mechanism.seen->level(), schema_test::Level::BOTTOM);
  EXPECT_EQ(mechanism.seen->sample_count(), 7u);
  EXPECT_FLOAT_EQ(mechanism.seen->speed_frac(), 0.5f);
  EXPECT_EQ(mechanism.seen->inner().mode(), schema_test::Mode::LOW);
  EXPECT_FLOAT_EQ(mechanism.seen->inner().offset_m(), 1.25f);
}

TEST(TeleopNode, MissingDefaultNamesLaneAndUnassignedField) {
  std::string config{kPartialToml};
  const std::string assignment{", \"inner/offset_m\" = 1.25"};
  config.erase(config.find(assignment), assignment.size());
  Sim sim = MakeSim(config);
  sim.add<ConsumerNode<schema_test::Mixed>>("mechanism");
  EXPECT_THROW(sim.add<Teleop>("teleop"), std::invalid_argument);
}

TEST(TeleopNode, IdleAxisCannotCoverAFieldNeededByAnotherLiveBinding) {
  std::string config{RollerToml()};
  config.insert(config.find("[subsystems.teleop]"),
                "[[subsystems.roller.teleop.bindings]]\naxis = 0\n"
                "field = 'feedforward_v'\nscale = 2.0\n\n");
  Sim sim = MakeSim(config);
  sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  EXPECT_THROW(sim.add<Teleop>("teleop"), std::invalid_argument);
}

TEST(TeleopNode, DefaultsCoverEachIndependentLiveBindingCombination) {
  std::string config{RollerToml()};
  const std::string defaults{"defaults = { feedforward_v = 0.0 }"};
  config.replace(config.find(defaults), defaults.size(),
                 "defaults = { velocity_rps = 0.0, feedforward_v = 1.5 }");
  config.insert(config.find("[subsystems.teleop]"),
                "[[subsystems.roller.teleop.bindings]]\naxis = 0\n"
                "field = 'feedforward_v'\nscale = 2.0\n\n");
  Sim sim = MakeSim(config);
  auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
  ASSERT_TRUE(roller.seen);
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 60.0);
  EXPECT_DOUBLE_EQ(roller.seen->feedforward_v(), 1.5);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1)));
  ASSERT_TRUE(roller.seen);
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 0.0);
  EXPECT_DOUBLE_EQ(roller.seen->feedforward_v(), 2.0);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1, 0, 0, 1)));
  ASSERT_TRUE(roller.seen);
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 60.0);
  EXPECT_DOUBLE_EQ(roller.seen->feedforward_v(), 2.0);
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
  EXPECT_FALSE(roller.seen);
}

TEST(TeleopNode, DefaultsShareAssignmentSchemaValidation) {
  constexpr std::pair<std::string_view, std::string_view> kInvalidDefaults[]{
      {"position_m = 2.0", "position_m = 'fast'"},
      {"position_m = 2.0", "position_m = nan"},
      {"position_m = 2.0", "position_m = inf"},
      {"speed_frac = 0.5", "speed_frac = 1e40"},
      {"sample_count = 7", "sample_count = -1"},
      {"flag = false", "flag = 1"},
      {"level = \"BOTTOM\"", "level = 'UNKNOWN'"},
      {"\"inner/mode\" = \"LOW\"", "\"inner/mode\" = 0"},
  };
  for (const auto& [assignment, replacement] : kInvalidDefaults) {
    SCOPED_TRACE(replacement);
    std::string config{kPartialToml};
    config.replace(config.find(assignment), assignment.size(), replacement);
    EXPECT_THROW(
        {
          Sim sim = MakeSim(config);
          sim.add<ConsumerNode<schema_test::Mixed>>("mechanism");
          sim.add<Teleop>("teleop");
        },
        std::invalid_argument);
  }
}

// --- Construction error tests ---

TEST(TeleopNode, ConstructionRejectsInvalidFloatingPointButtonAssignments) {
  for (const std::string action : {"while_held", "on_toggle"}) {
    for (const std::string field : {"position_m", "inner/offset_m"}) {
      for (const std::string value : {"nan", "inf", "-inf", "1e40", "-1e40"}) {
        if (field == "position_m" && (value == "1e40" || value == "-1e40")) {
          continue;  // These values fit a double.
        }
        SCOPED_TRACE(action + "." + field + " = " + value);
        const std::string config =
            "[robot]\nperiod_us = 20000\n[subsystems.mechanism]\n"
            "[[subsystems.mechanism.teleop.bindings]]\nbutton = 1\n" +
            action + " = { \"" + field + "\" = " + value +
            " }\n[subsystems.teleop]\n";
        EXPECT_THROW(
            {
              Sim sim = MakeSim(config);
              sim.add<ConsumerNode<schema_test::Mixed>>("mechanism");
              sim.add<Teleop>("teleop");
            },
            std::invalid_argument);
      }
    }
  }
}

TEST(TeleopNode, FloatingPointEncodingAcceptsFiniteLimitsWithoutOverflow) {
  using reflection::BaseType;
  std::array<std::byte, 8> bytes{};
  const double float_max = std::numeric_limits<float>::max();
  for (const double value : {float_max, -float_max}) {
    EXPECT_NO_THROW(schema::EncodeNumber(bytes.data(), BaseType::Float, value));
    float decoded{};
    std::memcpy(&decoded, bytes.data(), sizeof(decoded));
    EXPECT_TRUE(std::isfinite(decoded));
    EXPECT_DOUBLE_EQ(decoded, value);
  }
  EXPECT_THROW(
      schema::EncodeNumber(
          bytes.data(), BaseType::Float,
          std::nextafter(float_max, std::numeric_limits<double>::infinity())),
      std::invalid_argument);
  EXPECT_NO_THROW(schema::EncodeNumber(bytes.data(), BaseType::Double,
                                       std::numeric_limits<double>::max()));
}

// REQ-CONTRACT-24: non-finite axis scales are refused during config load (and
// by Teleop construction if passed programmatically).
TEST(TeleopNode, ConstructionRejectsNonFiniteAxisScale) {
  for (const std::string value : {"nan", "inf", "-inf"}) {
    SCOPED_TRACE("scale = " + value);
    std::string config{AxisToml()};
    const std::string old_value = "scale = 10.0";
    config.replace(config.find(old_value), old_value.size(),
                   "scale = " + value);
    EXPECT_THROW(
        {
          Sim sim = MakeSim(config);
          sim.add<ConsumerNode<control::VelocityTarget>>("arm");
          sim.add<Teleop>("teleop");
        },
        std::invalid_argument);
  }
}

TEST(TeleopNode, NumericIntegerEncodingChecksBoundsBeforeConversion) {
  using reflection::BaseType;
  std::array<std::byte, 8> bytes{};
  for (const double value :
       {std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(), std::ldexp(1.0, 63),
        std::nextafter(-std::ldexp(1.0, 63),
                       -std::numeric_limits<double>::infinity())}) {
    EXPECT_THROW(schema::EncodeNumber(bytes.data(), BaseType::Long, value),
                 std::invalid_argument);
  }
  EXPECT_NO_THROW(
      schema::EncodeNumber(bytes.data(), BaseType::Long, -std::ldexp(1.0, 63)));
  std::int64_t signed_value{};
  std::memcpy(&signed_value, bytes.data(), sizeof(signed_value));
  EXPECT_EQ(signed_value, std::numeric_limits<std::int64_t>::min());
  const double largest_signed = std::nextafter(std::ldexp(1.0, 63), 0.0);
  EXPECT_NO_THROW(
      schema::EncodeNumber(bytes.data(), BaseType::Long, largest_signed));
  EXPECT_THROW(
      schema::EncodeNumber(bytes.data(), BaseType::ULong, std::ldexp(1.0, 64)),
      std::invalid_argument);
  EXPECT_THROW(schema::EncodeNumber(bytes.data(), BaseType::ULong, -1.0),
               std::invalid_argument);
  const double largest_unsigned = std::nextafter(std::ldexp(1.0, 64), 0.0);
  EXPECT_NO_THROW(
      schema::EncodeNumber(bytes.data(), BaseType::ULong, largest_unsigned));
  std::uint64_t unsigned_value{};
  std::memcpy(&unsigned_value, bytes.data(), sizeof(unsigned_value));
  EXPECT_EQ(unsigned_value, static_cast<std::uint64_t>(largest_unsigned));
  EXPECT_THROW(schema::EncodeNumber(bytes.data(), BaseType::Byte, 128.0),
               std::invalid_argument);
  EXPECT_THROW(schema::EncodeNumber(bytes.data(), BaseType::UInt, -1.0),
               std::invalid_argument);
}

// REQ-CONTRACT-24: a malformed binding refuses construction, naming the
// field, subsystem or lane at fault. Each row is one subsystem `sub` read
// through a Target of `message` ("velocity" or "mixed"), with `binding` as
// its [[subsystems.<sub>.teleop.bindings]] entry, plus `extra` TOML.
TEST(TeleopNode, BadParameterFailsConstruction) {
  struct Row {
    const char* what;
    const char* sub;
    const char* message;  // the consumer's target type, or "" for none
    const char* binding;
    const char* extra;
    const char* key;  // an identifier the error must name
  };
  const Row rows[] = {
      {"unknown field in a button", "shooter", "velocity",
       "button = 1\nwhile_held = { foo_rps = 60.0 }", "", "foo_rps"},
      {"unknown field in an axis", "shooter", "velocity",
       "axis = 0\nfield = \"bad_field\"\nscale = 1.0", "", "bad_field"},
      {"wrong type in a button", "shooter", "velocity",
       "button = 1\nwhile_held = { velocity_rps = \"fast\" }", "",
       "velocity_rps"},
      {"integer overflow", "mechanism", "mixed",
       "button = 1\nwhile_held = { sample_count = 5000000000 }", "",
       "sample_count"},
      {"fraction for an integer", "mechanism", "mixed",
       "button = 1\nwhile_held = { sample_count = 1.5 }", "", "sample_count"},
      {"axis bound to a bool", "mech", "mixed",
       "axis = 0\nfield = \"flag\"\nscale = 1.0", "", "flag"},
      {"axis bound to an integer", "mechanism", "mixed",
       "axis = 0\nfield = \"sample_count\"\nscale = 1.0", "", "sample_count"},
      {"no reader of the lane", "ghost", "",
       "button = 1\nwhile_held = { position_rot = 1.0 }", "", "ghost"},
      {"teleop missing from the target policy", "roller", "velocity",
       "button = 1\nwhile_held = { velocity_rps = 10.0 }",
       "[subsystems.roller.targets]\nteleop = [\"auto\"]\n", "roller"},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.what);
    const std::string sub{row.sub};
    Sim sim = MakeSim("[robot]\nperiod_us = 20000\n[subsystems." + sub +
                      "]\nperiod_us = 20000\n" + row.extra + "[[subsystems." +
                      sub + ".teleop.bindings]]\n" + row.binding +
                      "\n[subsystems.teleop]\nperiod_us = 20000\n");
    if (std::string_view{row.message} == "velocity") {
      sim.add<ConsumerNode<control::VelocityTarget>>(sub);
    } else if (std::string_view{row.message} == "mixed") {
      sim.add<ConsumerNode<schema_test::Mixed>>(sub);
    }
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { sim.add<Teleop>("teleop"); }, row.key));
  }
}

// REQ-CONTRACT-24: when a button binding and an axis binding target the same
// field, the earlier live binding in config order sets field_set and wins; an
// inactive earlier binding (e.g. axis inside deadband) yields to the later one.
TEST(TeleopNode, CombinedButtonAndAxisOnSameFieldRespectsBindingOrder) {
  const std::string button_binding =
      "[[subsystems.roller.teleop.bindings]]\n"
      "button = 1\n"
      "while_held = { velocity_rps = 60.0 }\n";
  const std::string axis_binding =
      "[[subsystems.roller.teleop.bindings]]\n"
      "axis = 0\n"
      "field = \"velocity_rps\"\n"
      "scale = 10.0\n"
      "deadband_frac = 0.125\n";

  for (const bool button_first : {true, false}) {
    SCOPED_TRACE(button_first ? "button_first" : "axis_first");
    const std::string config =
        "[robot]\nperiod_us = 20000\ncommand_timeout_us = 100000\n"
        "[subsystems.roller]\nperiod_us = 20000\n"
        "[subsystems.roller.teleop]\n"
        "defaults = { velocity_rps = 0.0, feedforward_v = 0.0 }\n" +
        (button_first ? button_binding + axis_binding
                      : axis_binding + button_binding) +
        "[subsystems.teleop]\nperiod_us = 20000\n";
    Sim sim = MakeSim(config);
    auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
    sim.add<Teleop>("teleop");
    SimHardware hw{sim};
    hw.enable();
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));

    // Button only (axis inside deadband): button writes even when axis is
    // listed first.
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.05f, 0, 0, 1)));
    ASSERT_TRUE(roller.seen.has_value());
    EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 60.0);

    // Axis only: axis writes even when button is listed first.
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1.0f, 0, 0, 0)));
    ASSERT_TRUE(roller.seen.has_value());
    EXPECT_NEAR(roller.seen->velocity_rps(), 10.0, 1e-6);

    // Both live simultaneously: first binding in config order wins.
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1.0f, 0, 0, 1)));
    ASSERT_TRUE(roller.seen.has_value());
    EXPECT_NEAR(roller.seen->velocity_rps(), button_first ? 60.0 : 10.0, 1e-6);

    // Release the winning input while keeping the other live: fallback takes
    // over cleanly.
    if (button_first) {
      Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(1.0f, 0, 0, 0)));
      ASSERT_TRUE(roller.seen.has_value());
      EXPECT_NEAR(roller.seen->velocity_rps(), 10.0, 1e-6);
    } else {
      Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0, 0, 1)));
      ASSERT_TRUE(roller.seen.has_value());
      EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 60.0);
    }
  }
}

// REQ-SAFE-14, REQ-CONTRACT-24: an invalid (overflowing) axis on one subsystem
// releases only that subsystem's lane and leaves another subsystem's live lane
// unaffected (including a subsystem evaluated later in map order).
TEST(TeleopNode, InvalidAxisOnOneSubsystemLeavesOtherSubsystemUnaffected) {
  Sim sim = MakeSim(TeleopToml(
      SubTeleop("mechanism", kMixedDefaults,
                {"axis = 0\nfield = \"inner/offset_m\"\nscale = 1e40"}) +
      SubTeleop("roller", "feedforward_v = 0.0",
                {"button = 1\nwhile_held = { velocity_rps = 60.0 }"})));
  auto& mechanism = sim.add<ConsumerNode<schema_test::Mixed>>("mechanism");
  auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));

  // Both subsystems live with finite values.
  constexpr float kSmall = 0.06f;
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(kSmall, 0, 0, 1)));
  ASSERT_TRUE(mechanism.seen.has_value());
  ASSERT_TRUE(roller.seen.has_value());
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 60.0);

  // Overflow mechanism's float field (invalid_axis = true): mechanism's lane
  // releases, while roller (evaluated after mechanism) stays live untouched.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(4.0f, 0, 0, 1)));
  EXPECT_FALSE(mechanism.seen.has_value());
  const auto mech_lane = talos::testing::LatestTarget<schema_test::Mixed>(
      sim, "mechanism", "teleop");
  ASSERT_TRUE(mech_lane.has_value());
  EXPECT_EQ(mech_lane->active, 0);
  ASSERT_TRUE(roller.seen.has_value());
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 60.0);
  ASSERT_TRUE(RollerLane(sim).has_value());
  EXPECT_EQ(RollerLane(sim)->active, 1);

  // Returning mechanism's axis to a finite output recovers mechanism while
  // roller stays live.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(kSmall, 0, 0, 1)));
  ASSERT_TRUE(mechanism.seen.has_value());
  ASSERT_TRUE(roller.seen.has_value());
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 60.0);
}

// REQ-CONTRACT-24: an overflowing axis binding releases the lane while still
// tracking later on_toggle button edges and clearing any latched toggle on
// that subsystem, in either binding order.
TEST(TeleopNode, OverflowingAxisUpdatesToggleEdgesAndClearsLatchedToggle) {
  constexpr std::string_view kAxisB =
      "axis = 0\nfield = \"inner/offset_m\"\nscale = 1e40";
  constexpr std::string_view kToggleB =
      "button = 1\non_toggle = { flag = true }";
  for (const bool toggle_first : {false, true}) {
    SCOPED_TRACE(toggle_first ? "toggle_first" : "axis_first");
    Sim sim = MakeSim(TeleopToml(SubTeleop(
        "mechanism", kMixedDefaults,
        toggle_first
            ? std::initializer_list<std::string_view>{kToggleB, kAxisB}
            : std::initializer_list<std::string_view>{kAxisB, kToggleB})));
    auto& mechanism = sim.add<ConsumerNode<schema_test::Mixed>>("mechanism");
    sim.add<Teleop>("teleop");
    SimHardware hw{sim};
    hw.enable();
    const auto expect_lane_active = [&](int expected) {
      const auto lane = talos::testing::LatestTarget<schema_test::Mixed>(
          sim, "mechanism", "teleop");
      ASSERT_TRUE(lane.has_value());
      EXPECT_EQ(lane->active, expected);
    };

    // Arm with neutral inputs.
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));
    EXPECT_FALSE(mechanism.seen.has_value());

    // (a) Press and hold the toggle button during an overflowing-axis tick:
    // the lane releases, was_pressed updates, and no toggle is latched or
    // synthesized when the axis returns to deadband with the button still held.
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(4.0f, 0, 0, 1)));
    EXPECT_FALSE(mechanism.seen.has_value());
    expect_lane_active(0);

    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0, 0, 1)));
    EXPECT_FALSE(mechanism.seen.has_value());
    expect_lane_active(0);

    // Release the button so the next press is a fresh rising edge.
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0, 0, 0)));
    EXPECT_FALSE(mechanism.seen.has_value());

    // (b) Latch the toggle ON and release the button; verify it stays live.
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0, 0, 1)));
    ASSERT_TRUE(mechanism.seen.has_value());
    EXPECT_TRUE(mechanism.seen->flag());
    expect_lane_active(1);

    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0, 0, 0)));
    ASSERT_TRUE(mechanism.seen.has_value());
    EXPECT_TRUE(mechanism.seen->flag());
    expect_lane_active(1);

    // Overflowing axis clears the latched toggle and releases the lane.
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(4.0f, 0, 0, 0)));
    EXPECT_FALSE(mechanism.seen.has_value());
    expect_lane_active(0);

    // Returning the axis to deadband keeps the lane released (latch stayed
    // cleared) until a fresh press.
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0, 0, 0)));
    EXPECT_FALSE(mechanism.seen.has_value());
    expect_lane_active(0);

    // Fresh press latches the toggle back ON.
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0, 0, 1)));
    ASSERT_TRUE(mechanism.seen.has_value());
    EXPECT_TRUE(mechanism.seen->flag());
    expect_lane_active(1);

    // Releasing the button during an overflowing-axis tick still updates
    // was_pressed so a fresh press after recovery is not swallowed.
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(4.0f, 0, 0, 0)));
    EXPECT_FALSE(mechanism.seen.has_value());
    expect_lane_active(0);

    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0.0f, 0, 0, 1)));
    ASSERT_TRUE(mechanism.seen.has_value());
    EXPECT_TRUE(mechanism.seen->flag());
    expect_lane_active(1);
  }
}

// REQ-RT-20, REQ-SAFE-31: Armed-idle teleop ticks do not flood lane_release
// envelopes at 200 Hz, while commanding -> idle still emits one release
// envelope immediately.
TEST(TeleopNode, ArmedIdleDoesNotFloodLaneReleaseEnvelopes) {
  Sim sim = MakeSim(RollerToml());
  auto& roller = sim.add<ConsumerNode<control::VelocityTarget>>("roller");
  sim.add<Teleop>("teleop");
  SimHardware hw{sim};
  hw.enable();
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()));

  constexpr std::size_t kEnvelopeBytes =
      sizeof(talos::TargetEnvelope<control::VelocityTarget>);
  const auto envelope_count = [&] {
    return talos::detail::SimAccess::message_count(sim, "/roller/target/teleop",
                                                   kEnvelopeBytes);
  };

  // Armed-idle over 20 ticks (10 x 40 ms at 50 Hz = 20 ticks, keeping DS fresh
  // well below command_timeout_us = 100 ms) emits zero extra releases.
  const std::uint64_t after_arm = envelope_count();
  for (int i = 0; i < 10; ++i) {
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()), 40ms);
  }
  EXPECT_EQ(envelope_count(), after_arm);
  EXPECT_FALSE(roller.seen.has_value());

  // Commanding -> idle transitions emit one release envelope immediately, then
  // stay quiet across another 20 armed-idle ticks.
  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 1)));
  ASSERT_TRUE(roller.seen.has_value());
  ASSERT_TRUE(RollerLane(sim).has_value());
  EXPECT_EQ(RollerLane(sim)->active, 1);
  const std::uint64_t after_command = envelope_count();
  EXPECT_GT(after_command, after_arm);

  Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick(0, 0, 0, 0)));
  EXPECT_FALSE(roller.seen.has_value());
  EXPECT_EQ(RollerLane(sim)->active, 0);
  const std::uint64_t after_release = envelope_count();
  EXPECT_GE(after_release, after_command + 1);

  for (int i = 0; i < 10; ++i) {
    Push(hw, sim, DsPacket(kTeleopEnabled, MakeStick()), 40ms);
  }
  EXPECT_EQ(envelope_count(), after_release);
}

}  // namespace
}  // namespace talos::teleop
