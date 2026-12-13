#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/devices/devices.h"
#include "talOS/devices/target.h"
#include "talOS/devices/target_test_support.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/testing.h"
#include "target_test/target_test_message_generated.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
namespace ds = driver_station;
using target_test_support::ActuatingConsumer;
using target_test_support::BootstrapManualState;
using target_test_support::ButtonDs;
using target_test_support::CaptureTemplateState;
using target_test_support::Consumer;
using target_test_support::Goal;
using target_test_support::kAuto;
using target_test_support::kNanosPerUs;
using target_test_support::kOperatorPeriodToml;
using target_test_support::kPeriodUs;
using target_test_support::kRobotToml;
using target_test_support::kTeleop;
using target_test_support::LatestDs;
using target_test_support::LatestState;
using target_test_support::Operator;
using target_test_support::PublishDs;
using target_test_support::PublishState;
using target_test_support::StartTeleop;
using target_test_support::TargetTest;
using testing::DriverStationGeneration;
using testing::DsPacket;
using testing::LatestTarget;
using testing::PublishTarget;
using testing::Sim;
using testing::SimHardware;

TEST_F(TargetTest, FlapBetweenPublishedSamplesRejectsTheOldGeneration) {
  hw.stop_driver_station();
  ds::ModeTracker tracker;
  auto publish_ds = [&] {
    auto data = DsPacket(kTeleop);
    data.sample_time_us =
        static_cast<std::uint64_t>(sim.now().nanos()) / kNanosPerUs;
    tracker.Stamp(data);
    PublishDs(sim, data);
    return data.mode_since_us;
  };

  const std::uint64_t before = publish_ds();
  PublishTarget(sim, "lift", "teleop", Goal{1.0}, before);
  sim.step(5ms);
  ASSERT_EQ(Seen(), 1.0);

  // No DS packet is published during these two hardware observations.
  tracker.Observe(ds::kDsAttached | ds::kTeleop,
                  static_cast<std::uint64_t>(sim.now().nanos()) / kNanosPerUs);
  sim.step(5ms);
  tracker.Observe(ds::kDsAttached | kTeleop,
                  static_cast<std::uint64_t>(sim.now().nanos()) / kNanosPerUs);
  sim.step(10ms);
  const std::uint64_t after = publish_ds();  // 20 ms after the previous packet
  ASSERT_GT(after, before);
  // Still fresh, but stamped before the unreported disable/re-enable.
  PublishTarget(sim, "lift", "teleop", Goal{2.0}, before);
  sim.step(5ms);
  EXPECT_EQ(Seen(), std::nullopt);

  PublishTarget(sim, "lift", "teleop", Goal{3.0}, after);
  sim.step(5ms);
  EXPECT_EQ(Seen(), 3.0);
}

// REQ-SAFE-07, REQ-SAFE-14: the Driver Station packets of a disable and of
// the re-enable after it are lost while the States around them arrive. The
// lift still holds the packet from before the disable, fresh, and the
// producer, blind to the same loss, still stamps its generation. No lane
// drives the new enable spell until a packet sampled in it arrives.
TEST_F(TargetTest, AnEnableSpellNoPacketShowedDrivesNoEarlierGeneration) {
  const auto hw_state = LatestState(sim);
  ASSERT_TRUE(hw_state.has_value());
  hw.stop_driver_station();
  sim.step(5ms);  // past SimHardware's last packet, sampled at this instant
  ds::ModeTracker tracker;  // the RoboRIO's: it observes every tick
  const auto now_us = [&] {
    return static_cast<std::uint64_t>(sim.now().nanos()) / kNanosPerUs;
  };
  const auto publish_ds = [&](std::uint32_t flags) {
    auto data = DsPacket(flags);
    data.boot_id = hw_state->boot_id;
    data.sample_time_us = now_us();  // SimHardware's gateway clock, offset 0
    tracker.Stamp(data);
    PublishDs(sim, data);
    return data.mode_since_us;
  };

  const std::uint64_t before = publish_ds(kTeleop);
  PublishTarget(sim, "lift", "teleop", Goal{1.0}, before);
  sim.step(5ms);
  ASSERT_EQ(Seen(), 1.0);

  // Disabled for 20 ms; the packet that showed it is lost.
  hw.enable(false);
  tracker.Observe(ds::kDsAttached, now_us());
  for (int i = 0; i < 4; ++i) {
    PublishTarget(sim, "lift", "teleop", Goal{1.0}, before);
    sim.step(5ms);
  }
  ASSERT_EQ(Seen(), std::nullopt);

  // Enabled again: a new spell, whose packet is lost too. `before` is at
  // most 45 ms old, younger than command_timeout_us.
  hw.enable(true);
  tracker.Observe(ds::kDsAttached | kTeleop, now_us());
  for (int i = 0; i < 4; ++i) {
    PublishTarget(sim, "lift", "teleop", Goal{2.0}, before);
    sim.step(5ms);
    EXPECT_EQ(Seen(), std::nullopt) << "tick " << i;
  }

  // The next packet, 20 ms on, carries the new spell's generation.
  const std::uint64_t after = publish_ds(kTeleop);
  ASSERT_GT(after, before);
  PublishTarget(sim, "lift", "teleop", Goal{2.0}, before);
  sim.step(5ms);
  EXPECT_EQ(Seen(), std::nullopt);
  PublishTarget(sim, "lift", "teleop", Goal{3.0}, after);
  sim.step(5ms);
  EXPECT_EQ(Seen(), 3.0);
}

class SimHardwareSampleLatencyTest
    : public ::testing::TestWithParam<std::chrono::milliseconds> {};

// REQ-SAFE-07: SimHardware samples a tick's Driver Station packet no later
// than that tick's State, as every gateway does, whatever State latency
// set_gateway_clock gives it. With its packets stopped, a one-tick disable
// and the re-enable after it, seen in consecutive States, leave the lift
// holding a packet from before the disable: no lane stamped with that
// packet's generation drives the new spell, at a latency shorter or longer
// than a tick.
TEST_P(SimHardwareSampleLatencyTest,
       SimHardwareSamplesItsPacketNoLaterThanItsState) {
  const auto latency = GetParam();
  auto sim = Sim::FromToml(kRobotToml);
  auto& lift = sim.add<Consumer<Goal>>("lift");
  SimHardware hw{sim};
  hw.set_gateway_clock(std::chrono::seconds{1}, latency);
  StartTeleop(sim, hw);
  const std::uint64_t before = DriverStationGeneration(sim);
  PublishTarget(sim, "lift", "teleop", Goal{1.0}, before);
  sim.step(5ms);
  ASSERT_TRUE(lift.seen.has_value());

  hw.stop_driver_station();
  hw.enable(false);
  PublishTarget(sim, "lift", "teleop", Goal{1.0}, before);
  sim.step(5ms);
  hw.enable(true);
  int drove = 0;
  for (int i = 0; i < 4; ++i) {
    PublishTarget(sim, "lift", "teleop", Goal{2.0}, before);
    sim.step(5ms);
    if (lift.seen.has_value()) ++drove;
  }
  EXPECT_EQ(drove, 0) << "lift ticks the pre-disable generation drove";
}

INSTANTIATE_TEST_SUITE_P(
    StateLatencies, SimHardwareSampleLatencyTest,
    ::testing::Values(0ms, 4ms, 6ms, 12ms),
    [](const ::testing::TestParamInfo<std::chrono::milliseconds>& info) {
      return "Latency" + std::to_string(info.param.count()) + "Ms";
    });

// A RoboRIO reboot restarts the gateway clock: boot B's generations are low
// where boot A's were high. A lane stamped under A's generation never drives
// after the consumer has taken B's packets, not even after a delayed A packet
// arrives, and B's own generation drives only while B is enabled and fresh.
// REQ-SAFE-11
TEST_F(TargetTest, RebootedGatewayRetiresTheOldBootsGeneration) {
  hw.stop_driver_station();
  ds::ModeTracker boot_a, boot_b;
  auto publish_ds = [&](ds::ModeTracker& tracker, std::uint64_t boot_id,
                        std::uint64_t sample_time_us, std::uint32_t flags) {
    auto data = DsPacket(flags);
    data.boot_id = boot_id;
    data.sample_time_us = sample_time_us;
    tracker.Stamp(data);
    PublishDs(sim, data);
    return data.mode_since_us;
  };
  const auto hw_state = LatestState(sim);
  ASSERT_TRUE(hw_state.has_value());
  const std::uint64_t boot_a_id = hw_state->boot_id;
  const std::uint64_t boot_b_id = boot_a_id + 1;

  const std::uint64_t a = publish_ds(boot_a, boot_a_id, 900'000'000, kTeleop);
  PublishTarget(sim, "lift", "teleop", Goal{1.0}, a);
  sim.step(5ms);
  ASSERT_EQ(Seen(), 1.0);

  hw.reboot();
  const std::uint64_t b = publish_ds(boot_b, boot_b_id, 1'000, kTeleop);
  ASSERT_LT(b, a);
  PublishTarget(sim, "lift", "teleop", Goal{2.0}, a);
  sim.step(5ms);
  EXPECT_EQ(Seen(), std::nullopt);

  // A's last packet, delayed past the reboot, cannot bring A's generation
  // back.
  publish_ds(boot_a, boot_a_id, 900'020'000, kTeleop);
  PublishTarget(sim, "lift", "teleop", Goal{2.5}, a);
  sim.step(5ms);
  EXPECT_EQ(Seen(), std::nullopt);

  publish_ds(boot_b, boot_b_id, 21'000, kTeleop);
  PublishTarget(sim, "lift", "teleop", Goal{3.0}, b);
  sim.step(5ms);
  EXPECT_EQ(Seen(), 3.0);

  // Disabled in boot B: neutral, whatever generation the lane carries.
  const std::uint64_t disabled = publish_ds(boot_b, boot_b_id, 41'000, 0);
  PublishTarget(sim, "lift", "teleop", Goal{3.5}, b);
  sim.step(5ms);
  EXPECT_EQ(Seen(), std::nullopt);
  PublishTarget(sim, "lift", "teleop", Goal{3.5}, disabled);
  sim.step(5ms);
  EXPECT_EQ(Seen(), std::nullopt);

  // Enabled again, then silent past command_timeout_us: stale is neutral.
  const std::uint64_t again = publish_ds(boot_b, boot_b_id, 61'000, kTeleop);
  PublishTarget(sim, "lift", "teleop", Goal{4.0}, again);
  sim.step(5ms);
  ASSERT_EQ(Seen(), 4.0);
  for (int i = 0; i < 30; ++i) {
    PublishTarget(sim, "lift", "teleop", Goal{4.0}, again);
    sim.step(5ms);
  }
  EXPECT_EQ(Seen(), std::nullopt);
}

// REQ-SAFE-07, REQ-SAFE-12: a generation of 0 never matches, even while the
// consumer is enabled and in a mode. A gateway that does not stamp through
// driver_station::ModeTracker can open a boot with teleop packets stamped
// mode_since_us = 0, which a node takes (ordering starts over in a new
// boot): the generation the lift drains is then 0, the stamp of a producer
// with no mode or a stale view too. Once that boot's packets carry a
// generation, a lane stamped with it drives.
TEST_F(TargetTest, AZeroGenerationInAModeNeverMatchesALaneStampedZero) {
  auto data = LatestDs(sim);
  ASSERT_TRUE(data.has_value());
  hw.stop_driver_station();
  hw.reboot();
  data->boot_id += 1;
  // The new boot's teleop packets stamped `generation`, every 5 ms for
  // 30 ms, beside an align lane (the lift's first) stamped the same.
  const auto hold = [&](std::uint64_t generation) {
    data->mode_since_us = generation;
    for (auto t = 0ms; t < 30ms; t += 5ms) {
      data->sample_time_us += kPeriodUs;
      PublishDs(sim, *data);
      PublishTarget(sim, "lift", "align", Goal{0.25}, generation);
      sim.step(5ms);
    }
  };
  hold(0);
  ASSERT_TRUE(robot_enabled(sim.node("lift")));
  EXPECT_EQ(Seen(), std::nullopt);
  hold(1);
  EXPECT_EQ(Seen(), 0.25);
  EXPECT_EQ(lift.source, "align");
}

struct EnableSpellModeCase {
  const char* name;
  std::uint32_t flags;
  const char* source;  // the lane the robot's policy lists for it
};

class EnableSpellModeTest
    : public ::testing::TestWithParam<EnableSpellModeCase> {};

// REQ-SAFE-07: where each enable spell starts, from hand-published States
// (sequence, epoch, sample time, enable) and packets sampled on either side
// of it, in teleop and in autonomous: a sequence gap holding an epoch change
// starts it at the new State's sample time; a disable and re-enable seen in
// consecutive States start it one microsecond after the disabled State's; a
// new epoch between consecutive enabled States (an apply failure) does not
// move it.
TEST_P(EnableSpellModeTest, AnEnableSpellNeedsAPacketSampledInIt) {
  const EnableSpellModeCase mode = GetParam();
  auto sim = Sim::FromToml(kRobotToml);
  auto& lift = sim.add<Consumer<Goal>>("lift");
  const auto latest = BootstrapManualState(sim);
  ASSERT_TRUE(latest.has_value());
  hardware::State state = *latest;
  constexpr std::uint64_t kBootId = 0x77;
  state.boot_id = kBootId;
  const auto publish_state = [&](std::uint64_t sequence, std::uint64_t epoch,
                                 std::uint64_t sample_us, bool enabled) {
    state.sequence = sequence;
    state.epoch = epoch;
    state.sample_time_us = sample_us;
    state.flags = hardware::kConfigured | (enabled ? hardware::kEnabled : 0u);
    PublishState(sim, state);
  };
  ds::ModeTracker tracker;
  const auto publish_ds = [&](std::uint64_t sample_us) {
    auto data = DsPacket(mode.flags);
    data.boot_id = kBootId;
    data.sample_time_us = sample_us;
    tracker.Stamp(data);
    PublishDs(sim, data);
    return data.mode_since_us;
  };
  const auto drive = [&](std::uint64_t generation, double position) {
    PublishTarget(sim, "lift", mode.source, Goal{position}, generation);
    sim.step(5ms);
    return lift.seen ? std::optional{lift.seen->position_rot()} : std::nullopt;
  };

  publish_state(100, 1, 500'000, true);
  const std::uint64_t g1 = publish_ds(500'000);
  ASSERT_EQ(drive(g1, 1.0), 1.0);

  // Ticks 101 to 104 lost: disabled at 101 (epoch 2), enabled at 104
  // (epoch 3), their packets lost too.
  tracker.Observe(ds::kDsAttached, 505'000);
  tracker.Observe(ds::kDsAttached | mode.flags, 520'000);
  publish_state(105, 3, 525'000, true);
  EXPECT_EQ(drive(g1, 2.0), std::nullopt);
  const std::uint64_t g3 = publish_ds(524'999);
  ASSERT_NE(g3, g1);
  EXPECT_EQ(drive(g3, 3.0), std::nullopt);  // sampled before State 105
  publish_ds(525'000);
  EXPECT_EQ(drive(g3, 3.0), 3.0);

  // A new epoch between consecutive enabled States: no disable fits
  // between them, and the packet held still selects.
  publish_state(106, 4, 530'000, true);
  EXPECT_EQ(drive(g3, 3.5), 3.5);

  // A disable and re-enable seen whole: State 107 disabled, 108 enabled.
  // The packet held is g3's, sampled exactly at State 107's sample time
  // (a gateway's packet of tick 107 would show disabled; an enabled mode
  // here pins the inequality).
  publish_state(107, 5, 535'000, false);
  ASSERT_EQ(publish_ds(535'000), g3);
  sim.step(5ms);
  tracker.Observe(ds::kDsAttached, 535'000);               // the disable
  tracker.Observe(ds::kDsAttached | mode.flags, 535'001);  // 108 starts
  publish_state(108, 6, 535'500, true);
  EXPECT_EQ(drive(g3, 4.0), std::nullopt);       // sampled at State 107's time
  const std::uint64_t g6 = publish_ds(535'001);  // as tick 108 starts
  EXPECT_EQ(drive(g6, 4.0), 4.0);
}

INSTANTIATE_TEST_SUITE_P(
    Modes, EnableSpellModeTest,
    ::testing::Values(EnableSpellModeCase{"Teleop", kTeleop, "teleop"},
                      EnableSpellModeCase{"Autonomous", kAuto, "auto"}),
    [](const ::testing::TestParamInfo<EnableSpellModeCase>& info) {
      return std::string{info.param.name};
    });

// REQ-SAFE-07: a packet of no gateway boot (boot id 0, as send_joystick
// writes) is held to the spell bound like any other: one sampled before the
// State that closed a gap holding a new epoch selects nothing, one sampled at
// it drives.
TEST(Target, ABootZeroPacketNeedsAPacketSampledInTheSpell) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& lift = sim.add<Consumer<Goal>>("lift");
  const auto latest = BootstrapManualState(sim);
  ASSERT_TRUE(latest.has_value());
  hardware::State state = *latest;
  state.boot_id = 0x77;
  const auto publish_state = [&](std::uint64_t sequence, std::uint64_t epoch,
                                 std::uint64_t sample_us) {
    state.sequence = sequence;
    state.epoch = epoch;
    state.sample_time_us = sample_us;
    state.flags = hardware::kConfigured | hardware::kEnabled;
    PublishState(sim, state);
  };
  ds::ModeTracker tracker;
  const auto publish_ds = [&](std::uint64_t sample_us) {
    auto data = DsPacket(kTeleop);
    data.boot_id = 0;
    data.sample_time_us = sample_us;
    tracker.Stamp(data);
    PublishDs(sim, data);
    return data.mode_since_us;
  };
  const auto drive = [&](std::uint64_t generation, double position) {
    PublishTarget(sim, "lift", "teleop", Goal{position}, generation);
    sim.step(5ms);
    return lift.seen ? std::optional{lift.seen->position_rot()} : std::nullopt;
  };

  publish_state(100, 1, 500'000);
  const std::uint64_t g1 = publish_ds(500'000);
  ASSERT_EQ(drive(g1, 1.0), 1.0);

  // Ticks 101 to 104 lost, a disable and the enable after it among them.
  tracker.Observe(ds::kDsAttached, 505'000);
  tracker.Observe(ds::kDsAttached | kTeleop, 520'000);
  publish_state(105, 3, 525'000);
  const std::uint64_t g3 = publish_ds(524'999);
  ASSERT_NE(g3, g1);
  EXPECT_EQ(drive(g3, 2.0), std::nullopt)
      << "a boot-0 packet sampled before the spell drove";
  publish_ds(525'000);
  EXPECT_EQ(drive(g3, 3.0), 3.0);
}

class FirstStateOfBootTest : public ::testing::TestWithParam<bool> {};

// REQ-SAFE-07: the first State the lift accepts of a gateway boot starts the
// spell at that State's sample time, whatever packet of that boot it already
// holds. Two ways to get there: the lift starts while the robot runs, or the
// RoboRIO reboots with no saved configuration, so the lift drops each State
// of the new boot (another configuration's id) while the bridge forwards
// that boot's packets. Either way the lift holds a teleop packet of the
// boot; the operator disables (so the configuration can apply) and
// re-enables, the packets that showed both are lost, and the first State the
// lift accepts is of the later spell. The held packet's generation drives
// nothing until a packet sampled in that spell arrives.
TEST_P(FirstStateOfBootTest, TheFirstStateOfABootRefusesItsEarlierPackets) {
  const bool reboot = GetParam();
  const auto latest = CaptureTemplateState();
  ASSERT_TRUE(latest.has_value());
  hardware::State state = *latest;

  auto sim = Sim::FromToml(kRobotToml);
  auto& lift = sim.add<Consumer<Goal>>("lift");
  sim.step(5ms);
  const std::uint64_t config_id = state.config_id;
  const auto publish_state = [&](std::uint64_t boot, std::uint64_t id,
                                 std::uint64_t sequence,
                                 std::uint64_t sample_us) {
    state.boot_id = boot;
    state.config_id = id;
    state.sequence = sequence;
    state.sample_time_us = sample_us;
    state.flags = hardware::kConfigured | hardware::kEnabled;
    PublishState(sim, state);
  };
  ds::ModeTracker tracker;  // the sampling boot's
  const auto publish_ds = [&](std::uint64_t boot, std::uint64_t sample_us) {
    auto data = DsPacket(kTeleop);
    data.boot_id = boot;
    data.sample_time_us = sample_us;
    tracker.Stamp(data);
    PublishDs(sim, data);
    return data.mode_since_us;
  };
  const auto drive = [&](std::uint64_t generation, double position) {
    PublishTarget(sim, "lift", "teleop", Goal{position}, generation);
    sim.step(5ms);
    return lift.seen ? std::optional{lift.seen->position_rot()} : std::nullopt;
  };

  if (reboot) {
    // Boot 0x66 drives; then the RoboRIO reboots as 0x77.
    publish_state(0x66, config_id, 1, 900'000);
    ASSERT_EQ(drive(publish_ds(0x66, 900'000), 1.0), 1.0);
    tracker = ds::ModeTracker{};
  }
  // Boot 0x77's teleop packet, beside its States of another configuration.
  const std::uint64_t g1 = publish_ds(0x77, 500'000);
  if (reboot) publish_state(0x77, config_id + 1, 2, 500'000);
  EXPECT_EQ(drive(g1, 2.0), std::nullopt);
  // Disabled at 505'000 and enabled at 520'000, both packets lost; the
  // first State the lift accepts is of the new spell.
  tracker.Observe(ds::kDsAttached, 505'000);
  tracker.Observe(ds::kDsAttached | kTeleop, 520'000);
  publish_state(0x77, config_id, 7, 525'000);
  EXPECT_EQ(drive(g1, 3.0), std::nullopt)
      << "a packet from before the disable drove the first State's spell";
  // The next packet, sampled after that State, drives.
  const std::uint64_t g2 = publish_ds(0x77, 525'000);
  ASSERT_NE(g2, g1);
  EXPECT_EQ(drive(g2, 4.0), 4.0);
}

INSTANTIATE_TEST_SUITE_P(EntryPaths, FirstStateOfBootTest,
                         ::testing::Values(false, true),
                         [](const ::testing::TestParamInfo<bool>& info) {
                           return info.param ? "RebootDifferentConfigFirst"
                                             : "LiftStart";
                         });

// A gateway and its link to the lift, with the truth kept beside. Each Step
// is one gateway tick and one lift tick: a State sampled `read_us` after the
// tick starts and, on the RoboRIO sampler's cadence (on a change of mode or
// boot, else every 20 ms), a Driver Station packet stamped at the tick's
// start; either may be lost on the way. Every enable and disable edge starts
// a new epoch. The truth is each tick's enable spell, numbered across boots
// (-1 while disabled), recorded for the State and packet the lift holds.
// What it computes, it computes from the ticks it generated, not from the
// gate.
class SpellLink {
 public:
  static constexpr std::uint64_t kDefaultReadUs = 300;
  static constexpr std::uint64_t kDsCadenceUs = 20'000;
  static constexpr std::uint64_t kBootStartUs = 1'000;
  static constexpr std::uint64_t kBootIdBase = 0x100;
  // Clear of command_timeout_us (100 ms, 20 ticks) by a tick, so a boundary
  // of the Sim's freshness never decides an outcome.
  static constexpr std::uint64_t kFreshTickBound = 17;

  struct Tick {
    bool enabled = true;
    // The enabled mode; a switch while enabled is a new generation and a
    // packet at once, but no new spell.
    bool autonomous = false;
    bool bump_epoch = false;  // an apply failure or a command expiry
    bool reboot = false;
    bool lose_state = false;
    bool lose_packet = false;
    std::uint64_t read_us = kDefaultReadUs;  // State sample after tick start
    std::uint64_t spacing_us = kPeriodUs;    // tick start after the last one's
  };
  // What the lift did in one tick, against the truth.
  struct Outcome {
    bool selected = false;
    // What get() would return without the spell gate: an enabled fresh
    // State, a fresh packet showing a mode of the State's boot, and that
    // mode's lane stamped with the packet's generation.
    bool ungated = false;
    // ungated, and the packet was sampled in the held State's spell.
    bool in_spell = false;
    // ungated, and the packet was sampled before the held State's spell:
    // the hazard.
    bool hazard = false;
    // in_spell, and every State from the tick before the spell started to
    // the one held arrived: an enable seen whole (no added neutral).
    bool seen_whole = false;
    // ungated, and the packet is of a later tick than the held State, in
    // the same spell (the neutral a gap or a boot adds has ended).
    bool newer_packet = false;
    bool autonomous = false;  // the packet held shows autonomous
    std::string label;        // tick, spells, ticks of the held State & packet
  };

  explicit SpellLink(std::uint64_t seed = 0) : random_{seed} {
    const auto latest = BootstrapManualState(sim_, 5ms);
    if (!latest) {
      throw std::runtime_error("SpellLink: SimHardware published no State");
    }
    template_ = *latest;
    // SimHardware's States and its boot end here; this link writes /hw/state.
  }

  Outcome Step(const Tick& in, bool stale_stamp = false) {
    const bool new_boot = boot_ == 0 || in.reboot;
    if (new_boot) {
      ++boot_;
      sequence_ = 0;
      epoch_ = 1;
      t_us_ = kBootStartUs;
      enabled_ = false;
      last_packet_us_.reset();
    } else {
      t_us_ += in.spacing_us;
    }
    ++sequence_;
    const bool edge = in.enabled != enabled_;
    const bool mode_switch =
        !new_boot && !edge && in.enabled && in.autonomous != autonomous_;
    if ((edge && !new_boot) || in.bump_epoch) ++epoch_;
    // The mode key changed.
    if (new_boot || edge || mode_switch) generation_ = t_us_;
    if (in.enabled && (new_boot || edge)) {
      ++spell_;
      // An enable seen whole needs the State of the tick before it.
      whole_ = !new_boot && last_state_delivered_;
    }
    whole_ = whole_ && !in.lose_state;
    enabled_ = in.enabled;
    autonomous_ = in.autonomous;
    const std::int64_t spell = in.enabled ? spell_ : -1;
    const std::uint32_t mode =
        in.enabled ? (in.autonomous ? kAuto : kTeleop) : 0u;
    const bool packet_due = new_boot || edge || mode_switch ||
                            !last_packet_us_ ||
                            t_us_ - *last_packet_us_ >= kDsCadenceUs;
    if (packet_due) {
      last_packet_us_ = t_us_;
      generations_.push_back(generation_);
    }

    if (!in.lose_state) {
      hardware::State state = template_;
      state.boot_id = BootId();
      state.sequence = sequence_;
      state.epoch = epoch_;
      state.sample_time_us = t_us_ + in.read_us;
      state.flags =
          hardware::kConfigured | (in.enabled ? hardware::kEnabled : 0u);
      PublishState(sim_, state);
      held_state_ = Held{.boot = boot_, .spell = spell, .tick = tick_};
    }
    last_state_delivered_ = !in.lose_state;
    if (packet_due && !in.lose_packet) {
      auto data = DsPacket(mode);
      data.boot_id = BootId();
      data.sample_time_us = t_us_;
      data.mode_since_us = generation_;
      PublishDs(sim_, data);
      held_packet_ = Held{.boot = boot_,
                          .spell = spell,
                          .tick = tick_,
                          .generation = generation_,
                          .mode = mode};
    }

    // The producer drained the same packets, so it writes the lane of the
    // mode the one held shows, stamped with its generation while it shows
    // one; a stale stamp is any generation this run has sent.
    const bool packet_live =
        held_packet_.have() && Fresh(held_packet_) && held_packet_.mode != 0;
    std::uint64_t stamp = packet_live ? held_packet_.generation : 0;
    if (stale_stamp) {
      stamp = generations_[std::uniform_int_distribution<std::size_t>{
          0, generations_.size() - 1}(random_)];
    }
    const bool autonomous = held_packet_.mode == kAuto;
    PublishTarget(sim_, "lift", autonomous ? "auto" : "teleop",
                  Goal{static_cast<double>(tick_)}, stamp);
    sim_.step(5ms);

    Outcome out;
    out.autonomous = autonomous;
    out.selected = lift_.seen.has_value() &&
                   lift_.seen->position_rot() == static_cast<double>(tick_);
    out.label = "tick " + std::to_string(tick_) + ": State of tick " +
                std::to_string(held_state_.tick) + " (spell " +
                std::to_string(held_state_.spell) + "), packet of tick " +
                std::to_string(held_packet_.tick) + " (spell " +
                std::to_string(held_packet_.spell) + ", " +
                (autonomous ? "autonomous" : "teleop") + "), stamp " +
                std::to_string(stamp);
    // The lift's mode is the packet's, whose lane went out this tick: no
    // other lane can be selected.
    EXPECT_TRUE(!lift_.seen.has_value() || out.selected)
        << "an earlier tick's lane drove: " << out.label;
    // A selection is only ever of the held packet's generation, of the held
    // State's boot, sampled in the State's spell or a later one.
    if (out.selected) {
      EXPECT_TRUE(held_state_.have() && held_packet_.have() &&
                  held_state_.spell >= 0 &&
                  held_packet_.boot == held_state_.boot &&
                  held_packet_.spell >= held_state_.spell &&
                  stamp == held_packet_.generation)
          << out.label;
    }
    out.ungated = held_state_.have() && Fresh(held_state_) &&
                  held_state_.spell >= 0 && packet_live &&
                  held_packet_.boot == held_state_.boot && stamp != 0 &&
                  stamp == held_packet_.generation;
    out.in_spell = out.ungated && held_packet_.spell == held_state_.spell;
    out.hazard = out.ungated && held_packet_.spell < held_state_.spell;
    out.seen_whole = out.in_spell && whole_ && held_state_.tick == tick_;
    out.newer_packet = out.in_spell && held_packet_.tick > held_state_.tick;
    ++tick_;
    return out;
  }

 private:
  struct Held {
    std::uint64_t boot = 0;  // 0: nothing held yet
    std::int64_t spell = -1;
    std::uint64_t tick = 0;
    std::uint64_t generation = 0;
    std::uint32_t mode = 0;  // kTeleop, kAuto or 0 (no mode)
    bool have() const { return boot != 0; }
  };
  std::uint64_t BootId() const { return kBootIdBase + boot_; }
  bool Fresh(const Held& held) const {
    return tick_ - held.tick <= kFreshTickBound;
  }

  Sim sim_ = Sim::FromToml(kRobotToml);
  Consumer<Goal>& lift_ = sim_.add<Consumer<Goal>>("lift");
  std::mt19937_64 random_;
  hardware::State template_{};
  std::uint64_t tick_ = 0;
  // The gateway.
  std::uint64_t boot_ = 0;
  std::uint64_t sequence_ = 0;
  std::uint64_t epoch_ = 1;
  std::uint64_t t_us_ = 0;
  bool enabled_ = false;
  bool autonomous_ = false;
  std::uint64_t generation_ = 0;
  std::optional<std::uint64_t> last_packet_us_;
  std::vector<std::uint64_t> generations_;
  // The truth.
  std::int64_t spell_ = -1;
  bool whole_ = false;
  bool last_state_delivered_ = false;
  Held held_state_;
  Held held_packet_;
};

struct SpellGateCostCase {
  const char* name;
  int from;      // the first tick counted
  int expected;  // added neutral ticks
  std::function<SpellLink::Tick(int)> tick;
};

class SpellGateCostTest : public ::testing::TestWithParam<SpellGateCostCase> {};

// REQ-SAFE-07: what the spell gate costs, in lift ticks of neutral with a
// packet of the State's own spell held (5 ms gateway ticks, a State read
// 300 us into its tick, a packet every 20 ms). None on a normal enable or on
// a new epoch between consecutive enabled States; after a State gap holding
// an edge or an epoch change, a gateway boot or the lift's start, until the
// first packet sampled after the State that closed the gap: with no further
// loss, at most 20 ms plus one gateway tick. Each row pins its count, so a
// gate that refuses too little or too much fails it.
TEST_P(SpellGateCostTest,
       TheEnableSpellGateAddsNeutralOnlyAfterAGapABootOrAStart) {
  const SpellGateCostCase& c = GetParam();
  SpellLink link;
  int added = 0;
  int selected = 0;
  for (int i = 0; i < 40; ++i) {
    const SpellLink::Outcome out = link.Step(c.tick(i));
    if (i < c.from) continue;
    if (out.in_spell && !out.selected) ++added;
    if (out.selected) ++selected;
  }
  EXPECT_EQ(added, c.expected) << "added neutral lift ticks";
  EXPECT_GT(selected, 0);  // and it drives again
}

INSTANTIATE_TEST_SUITE_P(
    Scenarios, SpellGateCostTest,
    ::testing::Values(
        SpellGateCostCase{"NormalEnable", 14, 0,
                          [](int i) {
                            return SpellLink::Tick{.enabled =
                                                       i < 10 || i >= 14};
                          }},
        SpellGateCostCase{
            "NewEpochConsecutiveEnabled", 20, 0,
            [](int i) { return SpellLink::Tick{.bump_epoch = i == 20}; }},
        // State 14 closes the gap; the enable's packet (tick 13, sampled
        // before it) is refused, and the next, at tick 17, drives: 14 to 16.
        SpellGateCostCase{"StateGapHoldingDisableAndEnable", 10, 3,
                          [](int i) {
                            return SpellLink::Tick{
                                .enabled = i < 10 || i >= 13,
                                .lose_state = i >= 10 && i <= 13,
                                .lose_packet = i >= 10 && i <= 12};
                          }},
        // State 12 closes the gap; its own tick's packet is sampled 300 us
        // before it, so ticks 12 to 15 wait for tick 16's.
        SpellGateCostCase{"StateGapHoldingEpochChange", 10, 4,
                          [](int i) {
                            return SpellLink::Tick{
                                .bump_epoch = i == 10,
                                .lose_state = i == 10 || i == 11};
                          }},
        // The first State of a boot, like the lift's first, is read after its
        // tick's packet: neutral until the next packet, 20 ms on.
        SpellGateCostCase{
            "GatewayBoot", 20, 4,
            [](int i) { return SpellLink::Tick{.reboot = i == 20}; }},
        SpellGateCostCase{"LiftStart", 0, 4,
                          [](int) { return SpellLink::Tick{}; }}),
    [](const ::testing::TestParamInfo<SpellGateCostCase>& info) {
      return std::string{info.param.name};
    });

// REQ-SAFE-07: over generated runs of enables, disables, teleop and
// autonomous and switches between them, new epochs, reboots, read delays and
// tick spacings, with States and packets lost alone, together and in bursts,
// and lanes stamped with the generation held or any generation sent:
// Target::get never selects a lane whose packet was sampled before the enable
// spell of the State held (SpellLink's checks); selects whenever an in-spell
// packet is held and the enable was seen whole, or the packet is newer than
// the State. TALOS_SPELL_SEED sets the seed (default 0).
TEST(Target, NoTargetDrivesAnEnableSpellItsPacketWasSampledBefore) {
  const char* env = std::getenv("TALOS_SPELL_SEED");
  const std::uint64_t seed =
      env == nullptr ? 0 : std::strtoull(env, nullptr, 10);
  std::mt19937_64 random{seed};
  const auto chance = [&](double p) {
    return std::bernoulli_distribution{p}(random);
  };
  int hazards = 0;
  int autonomous_hazards = 0;
  int whole = 0;
  int newer = 0;
  for (int run = 0; run < 60; ++run) {
    SCOPED_TRACE("seed " + std::to_string(seed) + ", run " +
                 std::to_string(run));
    SpellLink link{random()};
    const double toggle = chance(0.5) ? 0.05 : 0.25;
    const double state_loss = chance(0.5) ? 0.0 : 0.3;
    const double packet_loss = chance(0.5) ? 0.1 : 0.5;
    const double burst = chance(0.5) ? 0.05 : 0.15;
    const double mode_switch = chance(0.5) ? 0.0 : 0.05;
    bool enabled = true;
    bool autonomous = chance(0.5);
    int burst_left = 0;
    int burst_kind = 0;  // 0: both lost, 1: packets only, 2: States only
    for (int i = 0; i < 150; ++i) {
      if (chance(toggle)) enabled = !enabled;
      if (chance(mode_switch)) autonomous = !autonomous;
      if (burst_left == 0 && chance(burst)) {
        burst_left = std::uniform_int_distribution<int>{1, 10}(random);
        burst_kind = std::uniform_int_distribution<int>{0, 2}(random);
      }
      const bool in_burst = burst_left > 0;
      if (in_burst) --burst_left;
      const SpellLink::Tick tick{
          .enabled = enabled,
          .autonomous = autonomous,
          .bump_epoch = chance(0.03),
          .reboot = i > 0 && chance(0.01),
          .lose_state = chance(state_loss) || (in_burst && burst_kind != 1),
          .lose_packet = chance(packet_loss) || (in_burst && burst_kind != 2),
          .read_us =
              std::uniform_int_distribution<std::uint64_t>{0, 4'999}(random),
          .spacing_us = std::uniform_int_distribution<std::uint64_t>{
              5'000, 6'000}(random)};
      const SpellLink::Outcome out = link.Step(tick, chance(0.2));
      if (out.hazard) ++hazards;
      if (out.hazard && out.autonomous) ++autonomous_hazards;
      if (out.seen_whole) {
        ++whole;
        EXPECT_TRUE(out.selected) << "enable seen whole: " << out.label;
      }
      if (out.newer_packet) {
        ++newer;
        EXPECT_TRUE(out.selected) << "packet newer than State: " << out.label;
      }
      if (::testing::Test::HasFailure()) return;
    }
  }
  std::printf(
      "%d hazard ticks (%d autonomous), %d enables seen whole, "
      "%d newer packets\n",
      hazards, autonomous_hazards, whole, newer);
  // The generator reaches each case the checks judge.
  EXPECT_GT(hazards, 0);
  EXPECT_GT(autonomous_hazards, 0);
  EXPECT_GT(whole, 0);
  EXPECT_GT(newer, 0);
}

// REQ-SAFE-07, REQ-SAFE-11, REQ-SAFE-13: Target::get() refuses cross-boot
// actuation when State(B2, kConfigured|kEnabled) arrives before DS(B2) while
// DS(B1) and an OperatorArming producer's held-stick target remain fresh.
// Once DS(B2) arrives, OperatorArming disarms until neutral, then drives on B2.
// A zero ds.boot_id (send_joystick) still selects with nonzero hw.boot_id.
TEST(Target, TargetGetRefusesCrossBootStateAndDriverStation) {
  auto sim = Sim::FromToml(std::string{kRobotToml} + kOperatorPeriodToml);
  auto& op = sim.add<Operator>("operator");
  auto& lift = sim.add<ActuatingConsumer>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(ButtonDs(kTeleop, false));
  sim.step(60ms);
  hw.set_driver_station(ButtonDs(kTeleop, true));
  sim.step(40ms);
  ASSERT_TRUE(op.arming.armed());
  ASSERT_NE(lift.target.get(), nullptr);
  ASSERT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kDutyCycle);

  const auto state1 = LatestState(sim);
  ASSERT_TRUE(state1.has_value());
  ASSERT_NE(state1->boot_id, 0u);

  // Gateway reboots to B2 and publishes State(B2, kConfigured|kEnabled) while
  // DS(B2) is withheld and DS(B1) stays fresh (< 100 ms command_timeout_us).
  hw.stop_driver_station();
  hw.reboot();
  sim.step(20ms);

  const auto state2 = LatestState(sim);
  ASSERT_TRUE(state2.has_value());
  ASSERT_NE(state2->boot_id, state1->boot_id);
  EXPECT_TRUE(robot_enabled(sim.node("lift")));
  EXPECT_TRUE(op.arming.armed());
  const auto active_b1 = LatestTarget<Goal>(sim, "lift", "teleop");
  ASSERT_TRUE(active_b1.has_value());
  EXPECT_EQ(active_b1->active, 1);

  EXPECT_EQ(lift.target.get(), nullptr);
  EXPECT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("lift", "m").mode, hardware::Mode::kNeutral);
  const auto req_pkt = sim.latest<hardware::Packet>("/hw/request/lift");
  ASSERT_TRUE(req_pkt.has_value());
  hardware::Command req{};
  ASSERT_TRUE(hardware::Decode(req_pkt->bytes(), req));
  EXPECT_EQ(req.boot_id, state2->boot_id);
  ASSERT_GE(req.count, 1u);
  EXPECT_EQ(req.motors[0].mode, hardware::Mode::kNeutral);

  // Deliver DS(B2) with button still held: OperatorArming disarms until
  // neutral, then drives on B2.
  hw.set_driver_station(ButtonDs(kTeleop, true));
  sim.step(40ms);
  EXPECT_FALSE(op.arming.armed());
  EXPECT_EQ(lift.target.get(), nullptr);
  EXPECT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kNeutral);

  hw.set_driver_station(ButtonDs(kTeleop, false));
  sim.step(40ms);
  EXPECT_TRUE(op.arming.armed());
  hw.set_driver_station(ButtonDs(kTeleop, true));
  sim.step(40ms);
  EXPECT_NE(lift.target.get(), nullptr);
  EXPECT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kDutyCycle);
  EXPECT_EQ(hw.applied_motor("lift", "m").mode, hardware::Mode::kDutyCycle);

  // send_joystick compatibility: ds.boot_id == 0 still selects with nonzero
  // hw.boot_id.
  {
    auto sim2 = Sim::FromToml(kRobotToml);
    auto& consumer = sim2.add<ActuatingConsumer>("lift");
    SimHardware hw2{sim2};
    hw2.enable();
    sim2.step(10ms);
    const auto hw2_state = LatestState(sim2);
    ASSERT_TRUE(hw2_state.has_value());
    ASSERT_NE(hw2_state->boot_id, 0u);

    ds::ModeTracker tracker;
    auto zero_boot_ds = DsPacket(kTeleop);
    zero_boot_ds.boot_id = 0;
    zero_boot_ds.sample_time_us = 10'000;
    tracker.Stamp(zero_boot_ds);
    PublishDs(sim2, zero_boot_ds);
    PublishTarget(sim2, "lift", "teleop", Goal{0.5},
                  zero_boot_ds.mode_since_us);
    sim2.step(5ms);
    const Goal* selected = consumer.target.get();
    ASSERT_NE(selected, nullptr);
    EXPECT_DOUBLE_EQ(selected->position_rot(), 0.5);
    EXPECT_EQ(hw2.motor_request("lift", "m").mode, hardware::Mode::kDutyCycle);
  }
}

}  // namespace
}  // namespace talos
