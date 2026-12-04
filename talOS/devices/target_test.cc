#include "talOS/devices/target.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <optional>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <typeinfo>
#include <utility>
#include <vector>

#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/access.h"
#include "talOS/node/sim_access.h"
#include "talOS/node/testing.h"
#include "target_test/target_test_message_generated.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
using testing::DriverStationGeneration;
using testing::DsPacket;
using testing::LatestTarget;
using testing::PublishTarget;
using testing::ReleaseTarget;
using testing::Sim;
using testing::SimHardware;
namespace ds = driver_station;

// A double-aligned message and a 4-byte one, so both alignments run
// (target_test_message.fbs).
using target_test::Goal;
using target_test::Small;
static_assert(sizeof(TargetEnvelope<Goal>) == 24);
static_assert(sizeof(TargetEnvelope<Small>) == 20);
// Neither handle exists without its node: get() and send() always have one.
static_assert(!std::is_default_constructible_v<Target<Goal>>);
static_assert(!std::is_default_constructible_v<TargetLane<Goal>>);

// The lift lets auto-align preempt the driver in teleop (robot default); the
// wrist overrides teleop and opts into test mode.
constexpr const char* kRobotToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[robot.targets]
teleop = ["align", "teleop"]

[subsystems.lift.motors.m]
can_id = 1

[subsystems.wrist.targets]
teleop = ["driver"]
test = ["pit"]
[subsystems.wrist.motors.w]
can_id = 2
)";

// What a consumer saw on its last update().
template <class M>
struct Consumer {
  explicit Consumer(Node& node) : target{node} {}
  void update() {
    const M* t = target.get();
    seen = t != nullptr ? std::optional<M>{*t} : std::nullopt;
    source = std::string{target.source()};
  }
  Target<M> target;
  std::optional<M> seen;
  std::string source;
};

constexpr std::uint32_t kTeleop = ds::kEnabled | ds::kTeleop;
constexpr std::uint32_t kAuto = ds::kEnabled | ds::kAutonomous;

class TargetTest : public ::testing::Test {
 protected:
  TargetTest() {
    hw.enable();
    Mode(kTeleop);
  }
  // SimHardware forwards the packet every robot period from now on.
  void Mode(std::uint32_t flags) {
    hw.set_driver_station(DsPacket(flags));
    sim.step(10ms);
  }
  // A producer's lane, republished every 5 ms for `duration`.
  void Hold(const char* source, double position, std::chrono::milliseconds d) {
    for (auto t = 0ms; t < d; t += 5ms) {
      PublishTarget(sim, "lift", source, Goal{position});
      sim.step(5ms);
    }
  }
  // Disabled, then teleop again: the packet that re-enables lands just
  // after the lift's tick, so it waits for the next drain with whatever the
  // producers queued meanwhile.
  void ReenableBetweenTicks() {
    Mode(0);
    sim.step(1ms);  // off the 5 ms grid the packets and ticks share
    hw.set_driver_station(DsPacket(kTeleop));
    sim.step(4ms);
  }
  std::optional<double> Seen() const {
    return lift.seen ? std::optional{lift.seen->position_rot()} : std::nullopt;
  }

  Sim sim = Sim::FromToml(kRobotToml);
  Consumer<Goal>& lift = sim.add<Consumer<Goal>>("lift");
  SimHardware hw{sim};
};

TEST_F(TargetTest, NeverSentIsNull) {
  sim.step(50ms);
  EXPECT_EQ(Seen(), std::nullopt);
  EXPECT_EQ(lift.source, "");
}

// REQ-SAFE-07: of two live lanes of one mode, the first in its policy order
// is selected; a released lane is not active and falls through
TEST_F(TargetTest, HigherPriorityLaneWinsAndReleaseFallsThroughInOneTick) {
  PublishTarget(sim, "lift", "teleop", Goal{1.0});
  PublishTarget(sim, "lift", "align", Goal{2.0});
  sim.step(5ms);
  EXPECT_EQ(Seen(), 2.0);
  EXPECT_EQ(lift.source, "align");

  // Released, not stale: the driver gets control back on the next tick, not
  // a command timeout later.
  ReleaseTarget<Goal>(sim, "lift", "align");
  sim.step(5ms);
  EXPECT_EQ(Seen(), 1.0);
  EXPECT_EQ(lift.source, "teleop");

  ReleaseTarget<Goal>(sim, "lift", "teleop");
  sim.step(5ms);
  EXPECT_EQ(Seen(), std::nullopt);
}

struct PausableProducer {
  explicit PausableProducer(Node& node) : lane{node, "lift", "teleop"} {}
  void update() { lane.send(Goal{0.5}); }
  TargetLane<Goal> lane;
};

struct ActuatingConsumer {
  explicit ActuatingConsumer(Node& node) : target{node}, motor{node, "m"} {}
  void update() {
    if (const auto* goal = target.get())
      motor.set_duty_cycle(goal->position_rot());
    ++updates;
  }
  Target<Goal> target;
  Motor motor;
  int updates = 0;
};

TEST(Target,
     PausedProducerExpiresToNeutralWhileConsumerAndHardwareKeepRunning) {
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<PausableProducer>("wrist");
  sim.add<ActuatingConsumer>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(20ms);
  ASSERT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kDutyCycle);
  sim.pause("wrist", 200ms);
  sim.step(105ms);
  EXPECT_TRUE(robot_enabled(sim.node("lift")));
  EXPECT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kNeutral);
  sim.resume("wrist");
  sim.step(5ms);
  EXPECT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kDutyCycle);
  hw.enable(false);
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kNeutral);
}

// REQ-SAFE-08: Target::get() judges freshness from the writer's publication
// timestamp, so a paused consumer resuming after command_timeout_us rejects a
// queued target on its first drain rather than treating drain time as fresh
// REQ-SAFE-31: the first request after a gap, as after a restart, is neutral
// on a lane that expired before the consumer drained it
TEST(Target, PausedConsumerNeverActuatesOnExpiredQueuedTargetAfterResume) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& lift = sim.add<ActuatingConsumer>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(20ms);
  const int updates = lift.updates;
  sim.pause("lift", 125ms);
  PublishTarget(sim, "lift", "teleop", Goal{0.5});
  sim.step(124ms);
  EXPECT_EQ(lift.updates, updates);
  sim.step(1ms);
  EXPECT_EQ(lift.updates, updates + 1);
  EXPECT_TRUE(robot_enabled(sim.node("lift")));
  EXPECT_EQ(lift.target.get(), nullptr);
  EXPECT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kNeutral);
}

// Each update() that selects a lane logs one READ record of that lane's
// message (its publish time), the dispatch-log evidence of the target age a
// tick acted on; a stale or released lane, or a disabled robot, selects
// nothing and logs nothing.
// Asks its Target twice per update(), as a node that also reports source().
struct RepeatedlyAskingConsumer {
  explicit RepeatedlyAskingConsumer(Node& node)
      : target{node}, motor{node, "m"} {}
  void update() {
    for (int i = 0; i < 2; ++i) {
      if (const auto* goal = target.get())
        motor.set_duty_cycle(goal->position_rot());
      static_cast<void>(target.source());
    }
    ++updates;
  }
  Target<Goal> target;
  Motor motor;
  int updates = 0;
};

TEST(Target, EachSelectingUpdateLogsOneReadOfTheLane) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& lift = sim.add<RepeatedlyAskingConsumer>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(12ms);  // off the tick grid
  const auto reads = [&] { return detail::SimAccess::reads(sim, "lift"); };
  ASSERT_EQ(reads().count, 0U);
  // 20 ms of updates that log no READ.
  const auto expect_no_reads = [&](const char* why) {
    const std::uint64_t count = reads().count;
    const int updates = lift.updates;
    sim.step(20ms);
    EXPECT_GT(lift.updates, updates) << why;
    EXPECT_EQ(reads().count, count) << why;
  };

  const Time published = sim.now();
  PublishTarget(sim, "lift", "teleop", Goal{0.5});
  int updates = lift.updates;
  sim.step(15ms);
  ASSERT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kDutyCycle);
  EXPECT_GT(lift.updates, updates);
  EXPECT_EQ(reads().count, static_cast<std::uint64_t>(lift.updates - updates));
  EXPECT_EQ(reads().topic, "/lift/target/teleop");
  EXPECT_EQ(reads().publish_time, published);

  sim.step(100ms);  // the lane passes command_timeout_us
  expect_no_reads("stale lane");

  PublishTarget(sim, "lift", "teleop", Goal{0.5});
  sim.step(5ms);
  const std::uint64_t fresh = reads().count;
  ReleaseTarget<Goal>(sim, "lift", "teleop");
  sim.step(5ms);
  EXPECT_GT(fresh, 0U);
  expect_no_reads("released lane");

  PublishTarget(sim, "lift", "teleop", Goal{0.5});
  updates = lift.updates;
  const std::uint64_t before = reads().count;
  sim.step(5ms);
  EXPECT_EQ(reads().count - before,
            static_cast<std::uint64_t>(lift.updates - updates));
  hw.enable(false);
  sim.step(5ms);
  PublishTarget(sim, "lift", "teleop", Goal{0.5});
  expect_no_reads("disabled");
}

// REQ-SAFE-31: a node's first drain judges a lane by its publication time
TEST(Target, FirstDrainAfterCommandTimeoutDoesNotReviveAnOldTarget) {
  auto sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.lift]
period_us = 200000
[subsystems.mech.motors.m]
can_id = 1
)");
  auto& lift = sim.add<Consumer<Goal>>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(10ms);
  PublishTarget(sim, "lift", "teleop", Goal{2.0});
  sim.step(190ms);  // First consumer drain; the producer has been silent.
  EXPECT_TRUE(robot_enabled(sim.node("lift")));
  EXPECT_EQ(lift.target.get(), nullptr);
  EXPECT_FALSE(lift.seen);
  EXPECT_EQ(lift.source, "");
}

// REQ-SAFE-07: only the current mode's policy lists the lanes
TEST_F(TargetTest, ModeSwitchIgnoresTheOldModesLane) {
  Mode(kAuto);
  Hold("auto", 3.0, 20ms);
  ASSERT_EQ(Seen(), 3.0);
  EXPECT_EQ(lift.source, "auto");

  // Teleop does not list auto, and the auto routine is still talking.
  hw.set_driver_station(DsPacket(kTeleop));
  Hold("auto", 3.0, 20ms);
  EXPECT_EQ(Seen(), std::nullopt);
}

// REQ-SAFE-07: a lane is selected only when stamped with the generation the
// consumer last drained
TEST_F(TargetTest, LaneFromBeforeTheModeChangeIsIgnored) {
  Hold("teleop", 1.0, 20ms);
  ASSERT_EQ(Seen(), 1.0);
  Mode(kAuto);
  // Back to teleop within the command timeout: the teleop lane is still
  // fresh, but it was said before this teleop period began.
  Mode(kTeleop);
  EXPECT_EQ(Seen(), std::nullopt);
  Hold("teleop", 1.25, 5ms);
  EXPECT_EQ(Seen(), 1.25);
}

// REQ-SAFE-09
TEST_F(TargetTest, TargetQueuedBeforeTheModeChangeIsRejectedInTheSameDrain) {
  Hold("teleop", 1.0, 20ms);
  ASSERT_EQ(Seen(), 1.0);
  const std::uint64_t teleop = DriverStationGeneration(sim);
  ReenableBetweenTicks();
  ASSERT_NE(DriverStationGeneration(sim), teleop);
  // Said under the first teleop period and delivered in the same drain as
  // the packet that starts the second: both are received at one instant,
  // so only the generation tells them apart.
  PublishTarget(sim, "lift", "teleop", Goal{2.0}, teleop);
  sim.step(5ms);
  EXPECT_EQ(Seen(), std::nullopt);
  EXPECT_EQ(lift.source, "");
}

TEST_F(TargetTest, FlapBetweenPublishedSamplesRejectsTheOldGeneration) {
  hw.stop_driver_station();
  ds::ModeTracker tracker;
  auto publish_ds = [&] {
    auto data = DsPacket(kTeleop);
    data.sample_time_us = static_cast<uint64_t>(sim.now().nanos() / 1000);
    tracker.Stamp(data);
    hardware::Packet packet{};
    packet.size = static_cast<uint32_t>(ds::Encode(data, packet.data));
    sim.publish(hardware::kDriverStationTopic, packet);
    return data.mode_since_us;
  };

  const uint64_t before = publish_ds();
  PublishTarget(sim, "lift", "teleop", Goal{1.0}, before);
  sim.step(5ms);
  ASSERT_EQ(Seen(), 1.0);

  // No DS packet is published during these two hardware observations.
  tracker.Observe(ds::kDsAttached | ds::kTeleop,
                  static_cast<uint64_t>(sim.now().nanos() / 1000));
  sim.step(5ms);
  tracker.Observe(ds::kDsAttached | kTeleop,
                  static_cast<uint64_t>(sim.now().nanos() / 1000));
  sim.step(10ms);
  const uint64_t after = publish_ds();  // 20 ms after the previous packet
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
  const auto latest_state = sim.latest<hardware::Packet>(hardware::kStateTopic);
  ASSERT_TRUE(latest_state.has_value());
  hardware::State hw_state{};
  ASSERT_TRUE(hardware::Decode(latest_state->bytes(), hw_state));
  hw.stop_driver_station();
  sim.step(5ms);  // past SimHardware's last packet, sampled at this instant
  ds::ModeTracker tracker;  // the RoboRIO's: it observes every tick
  const auto now_us = [&] {
    return static_cast<uint64_t>(sim.now().nanos() / 1000);
  };
  const auto publish_ds = [&](std::uint32_t flags) {
    auto data = DsPacket(flags);
    data.boot_id = hw_state.boot_id;
    data.sample_time_us = now_us();  // SimHardware's gateway clock, offset 0
    tracker.Stamp(data);
    hardware::Packet packet{};
    packet.size = static_cast<uint32_t>(ds::Encode(data, packet.data));
    sim.publish(hardware::kDriverStationTopic, packet);
    return data.mode_since_us;
  };

  const uint64_t before = publish_ds(kTeleop);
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
  const uint64_t after = publish_ds(kTeleop);
  ASSERT_GT(after, before);
  PublishTarget(sim, "lift", "teleop", Goal{2.0}, before);
  sim.step(5ms);
  EXPECT_EQ(Seen(), std::nullopt);
  PublishTarget(sim, "lift", "teleop", Goal{3.0}, after);
  sim.step(5ms);
  EXPECT_EQ(Seen(), 3.0);
}

// REQ-SAFE-07: SimHardware samples a tick's Driver Station packet no later
// than that tick's State, as every gateway does, whatever State latency
// set_gateway_clock gives it. With its packets stopped, a one-tick disable
// and the re-enable after it, seen in consecutive States, leave the lift
// holding a packet from before the disable: no lane stamped with that
// packet's generation drives the new spell, at a latency shorter or longer
// than a tick.
TEST(Target, SimHardwareSamplesItsPacketNoLaterThanItsState) {
  for (const auto latency : {0ms, 4ms, 6ms, 12ms}) {
    SCOPED_TRACE("latency " + std::to_string(latency.count()) + " ms");
    auto sim = Sim::FromToml(kRobotToml);
    auto& lift = sim.add<Consumer<Goal>>("lift");
    SimHardware hw{sim};
    hw.set_gateway_clock(std::chrono::seconds{1}, latency);
    hw.enable();
    hw.set_driver_station(DsPacket(kTeleop));
    sim.step(10ms);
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
}

// A RoboRIO reboot restarts the gateway clock: boot B's generations are low
// where boot A's were high. A lane stamped under A's generation never drives
// after the consumer has taken B's packets, not even after a delayed A packet
// arrives, and B's own generation drives only while B is enabled and fresh.
// REQ-SAFE-11
TEST_F(TargetTest, RebootedGatewayRetiresTheOldBootsGeneration) {
  hw.stop_driver_station();
  ds::ModeTracker boot_a, boot_b;
  auto publish_ds = [&](ds::ModeTracker& tracker, uint64_t boot_id,
                        uint64_t sample_time_us, uint32_t flags) {
    auto data = DsPacket(flags);
    data.boot_id = boot_id;
    data.sample_time_us = sample_time_us;
    tracker.Stamp(data);
    hardware::Packet packet{};
    packet.size = static_cast<uint32_t>(ds::Encode(data, packet.data));
    sim.publish(hardware::kDriverStationTopic, packet);
    return data.mode_since_us;
  };
  const auto latest_state = sim.latest<hardware::Packet>(hardware::kStateTopic);
  ASSERT_TRUE(latest_state.has_value());
  hardware::State hw_state{};
  ASSERT_TRUE(hardware::Decode(latest_state->bytes(), hw_state));
  const uint64_t boot_a_id = hw_state.boot_id;
  const uint64_t boot_b_id = boot_a_id + 1;

  const uint64_t a = publish_ds(boot_a, boot_a_id, 900'000'000, kTeleop);
  PublishTarget(sim, "lift", "teleop", Goal{1.0}, a);
  sim.step(5ms);
  ASSERT_EQ(Seen(), 1.0);

  hw.reboot();
  const uint64_t b = publish_ds(boot_b, boot_b_id, 1000, kTeleop);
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

  publish_ds(boot_b, boot_b_id, 21000, kTeleop);
  PublishTarget(sim, "lift", "teleop", Goal{3.0}, b);
  sim.step(5ms);
  EXPECT_EQ(Seen(), 3.0);

  // Disabled in boot B: neutral, whatever generation the lane carries.
  const uint64_t disabled = publish_ds(boot_b, boot_b_id, 41000, 0);
  PublishTarget(sim, "lift", "teleop", Goal{3.5}, b);
  sim.step(5ms);
  EXPECT_EQ(Seen(), std::nullopt);
  PublishTarget(sim, "lift", "teleop", Goal{3.5}, disabled);
  sim.step(5ms);
  EXPECT_EQ(Seen(), std::nullopt);

  // Enabled again, then silent past command_timeout_us: stale is neutral.
  const uint64_t again = publish_ds(boot_b, boot_b_id, 61000, kTeleop);
  PublishTarget(sim, "lift", "teleop", Goal{4.0}, again);
  sim.step(5ms);
  ASSERT_EQ(Seen(), 4.0);
  for (int i = 0; i < 30; ++i) {
    PublishTarget(sim, "lift", "teleop", Goal{4.0}, again);
    sim.step(5ms);
  }
  EXPECT_EQ(Seen(), std::nullopt);
}

TEST_F(TargetTest, TargetOfTheNewGenerationIsAcceptedInTheSameDrain) {
  ReenableBetweenTicks();
  // The operator interface derived this target from the re-enabling packet;
  // it lands in the same drain.
  PublishTarget(sim, "lift", "teleop", Goal{0.5});
  sim.step(5ms);
  EXPECT_EQ(Seen(), 0.5);
}

TEST_F(TargetTest, TargetFromAProducerWithNoModeIsRejected) {
  // A producer whose Driver Station view is stale or disabled stamps 0.
  PublishTarget(sim, "lift", "teleop", Goal{1.0}, 0);
  sim.step(5ms);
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
  const auto last = sim.latest<hardware::Packet>(hardware::kDriverStationTopic);
  ASSERT_TRUE(last.has_value());
  ds::DriverStationData data{};
  ASSERT_TRUE(ds::Decode(last->bytes(), data));
  hw.stop_driver_station();
  hw.reboot();
  data.boot_id += 1;
  // The new boot's teleop packets stamped `generation`, every 5 ms for
  // 30 ms, beside an align lane (the lift's first) stamped the same.
  const auto hold = [&](std::uint64_t generation) {
    data.mode_since_us = generation;
    for (auto t = 0ms; t < 30ms; t += 5ms) {
      data.sample_time_us += 5000;
      hardware::Packet packet{};
      packet.size = static_cast<std::uint32_t>(ds::Encode(data, packet.data));
      sim.publish(hardware::kDriverStationTopic, packet);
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

// REQ-SAFE-07: a lane is selected only while robot_enabled
TEST_F(TargetTest, RobotDisabledIsNull) {
  Hold("teleop", 1.0, 20ms);
  ASSERT_EQ(Seen(), 1.0);
  hw.enable(false);
  Hold("teleop", 1.0, 20ms);
  EXPECT_EQ(Seen(), std::nullopt);
  EXPECT_EQ(lift.source, "");
}

// REQ-SAFE-07: Target::get() returns nullptr whenever robot_enabled(node) is
// false — including stale /hw/state, kEnabled without kConfigured, and
// kHardwareFault — even while /hw/state/driver_station stays fresh and enabled
// in teleop and a fresh target matches the current generation.
TEST(Target, HardwareStateNotReadyIsNullWithFreshTeleopAndTarget) {
  struct ConsumerWithDs {
    explicit ConsumerWithDs(Node& node) : target{node}, ds{node} {}
    void update() {
      const Goal* t = target.get();
      seen = t != nullptr ? std::optional<Goal>{*t} : std::nullopt;
      source = std::string{target.source()};
    }
    Target<Goal> target;
    DriverStation ds;
    std::optional<Goal> seen;
    std::string source;
  };

  auto sim = Sim::FromToml(kRobotToml);
  auto& lift = sim.add<ConsumerWithDs>("lift");
  Node& node = sim.node("lift");
  auto hw = std::make_unique<SimHardware>(sim);
  hw->enable();
  hw->set_driver_station(DsPacket(kTeleop));
  sim.step(10ms);

  const std::uint64_t gen = DriverStationGeneration(sim);
  ASSERT_NE(gen, 0u);
  PublishTarget(sim, "lift", "teleop", Goal{1.0}, gen);
  sim.step(5ms);
  ASSERT_TRUE(robot_enabled(node));
  ASSERT_TRUE(lift.ds.teleop());
  ASSERT_TRUE(lift.seen.has_value());
  ASSERT_DOUBLE_EQ(lift.seen->position_rot(), 1.0);

  const auto latest_ds_packet =
      sim.latest<hardware::Packet>(hardware::kDriverStationTopic);
  ASSERT_TRUE(latest_ds_packet.has_value());
  ds::DriverStationData ds_data{};
  ASSERT_TRUE(ds::Decode(latest_ds_packet->bytes(), ds_data));
  ASSERT_EQ(ds_data.mode_since_us, gen);
  const auto publish_ds = [&] {
    ds_data.sample_time_us += 5000;
    hardware::Packet packet{};
    packet.size = static_cast<std::uint32_t>(ds::Encode(ds_data, packet.data));
    sim.publish(hardware::kDriverStationTopic, packet);
  };

  // (a) /hw/state stale past command_timeout_us while DS and target stay fresh.
  hw->lose_states(25);  // 125 ms > 100 ms command_timeout_us
  for (int i = 0; i < 22; ++i) {
    publish_ds();
    PublishTarget(sim, "lift", "teleop", Goal{1.0}, gen);
    sim.step(5ms);
  }
  ASSERT_FALSE(node.extension<HardwareLink>().fresh());
  ASSERT_FALSE(robot_enabled(node));
  ASSERT_TRUE(lift.ds.teleop());
  EXPECT_EQ(lift.seen, std::nullopt);
  EXPECT_EQ(lift.target.get(), nullptr);
  EXPECT_EQ(lift.source, "");

  // Drop SimHardware so we control /hw/state flags directly.
  const auto latest_state_packet =
      sim.latest<hardware::Packet>(hardware::kStateTopic);
  ASSERT_TRUE(latest_state_packet.has_value());
  hardware::State last_state{};
  ASSERT_TRUE(hardware::Decode(latest_state_packet->bytes(), last_state));
  const std::uint64_t config_id = last_state.config_id;
  hw.reset();
  ds_data.boot_id = 0x55;
  const auto publish_state = [&](std::uint64_t sample_time_us,
                                 std::uint32_t flags) {
    hardware::State state{};
    state.config_id = config_id;
    state.boot_id = 0x55;
    state.sample_time_us = sample_time_us;
    state.flags = flags;
    hardware::Packet packet{};
    packet.size =
        static_cast<std::uint32_t>(hardware::Encode(state, packet.data));
    sim.publish(hardware::kStateTopic, packet);
  };

  // Control: fresh kConfigured | kEnabled selects the target again.
  publish_state(1000, hardware::kConfigured | hardware::kEnabled);
  publish_ds();
  PublishTarget(sim, "lift", "teleop", Goal{2.0}, gen);
  sim.step(5ms);
  ASSERT_TRUE(robot_enabled(node));
  ASSERT_TRUE(lift.ds.teleop());
  ASSERT_TRUE(lift.seen.has_value());
  ASSERT_DOUBLE_EQ(lift.seen->position_rot(), 2.0);

  // (b) kEnabled without kConfigured.
  publish_state(2000, hardware::kEnabled);
  publish_ds();
  PublishTarget(sim, "lift", "teleop", Goal{2.0}, gen);
  sim.step(5ms);
  ASSERT_TRUE(node.extension<HardwareLink>().fresh());
  ASSERT_FALSE(robot_enabled(node));
  ASSERT_TRUE(lift.ds.teleop());
  EXPECT_EQ(lift.seen, std::nullopt);
  EXPECT_EQ(lift.target.get(), nullptr);
  EXPECT_EQ(lift.source, "");

  // Control: restore kConfigured | kEnabled.
  publish_state(3000, hardware::kConfigured | hardware::kEnabled);
  publish_ds();
  PublishTarget(sim, "lift", "teleop", Goal{2.5}, gen);
  sim.step(5ms);
  ASSERT_TRUE(robot_enabled(node));
  ASSERT_TRUE(lift.seen.has_value());
  ASSERT_DOUBLE_EQ(lift.seen->position_rot(), 2.5);

  // (c) kConfigured | kEnabled | kHardwareFault.
  publish_state(4000, hardware::kConfigured | hardware::kEnabled |
                          hardware::kHardwareFault);
  publish_ds();
  PublishTarget(sim, "lift", "teleop", Goal{2.5}, gen);
  sim.step(5ms);
  ASSERT_TRUE(node.extension<HardwareLink>().fresh());
  ASSERT_FALSE(robot_enabled(node));
  ASSERT_TRUE(lift.ds.teleop());
  EXPECT_EQ(lift.seen, std::nullopt);
  EXPECT_EQ(lift.target.get(), nullptr);
  EXPECT_EQ(lift.source, "");
}

// REQ-SAFE-07: where each enable spell starts, from hand-published States
// (sequence, epoch, sample time, enable) and packets sampled on either side
// of it, in teleop and in autonomous: a sequence gap holding an epoch change
// starts it at the new State's sample time; a disable and re-enable seen in
// consecutive States start it one microsecond after the disabled State's; a
// new epoch between consecutive enabled States (an apply failure) does not
// move it.
TEST(Target, AnEnableSpellNeedsAPacketSampledInIt) {
  struct Mode {
    std::uint32_t flags;
    const char* source;  // the lane the robot's policy lists for it
  };
  for (const Mode mode : {Mode{kTeleop, "teleop"}, Mode{kAuto, "auto"}}) {
    SCOPED_TRACE(mode.source);
    auto sim = Sim::FromToml(kRobotToml);
    auto& lift = sim.add<Consumer<Goal>>("lift");
    auto hw = std::make_unique<SimHardware>(sim);
    hw->enable();
    sim.step(10ms);
    const auto latest = sim.latest<hardware::Packet>(hardware::kStateTopic);
    ASSERT_TRUE(latest.has_value());
    hardware::State state{};
    ASSERT_TRUE(hardware::Decode(latest->bytes(), state));
    hw.reset();  // this test writes /hw/state itself
    state.boot_id = 0x77;
    const auto publish_state = [&](std::uint64_t sequence, std::uint64_t epoch,
                                   std::uint64_t sample_us, bool enabled) {
      state.sequence = sequence;
      state.epoch = epoch;
      state.sample_time_us = sample_us;
      state.flags = hardware::kConfigured | (enabled ? hardware::kEnabled : 0u);
      hardware::Packet packet{};
      packet.size =
          static_cast<std::uint32_t>(hardware::Encode(state, packet.data));
      sim.publish(hardware::kStateTopic, packet);
    };
    ds::ModeTracker tracker;
    const auto publish_ds = [&](std::uint64_t sample_us) {
      auto data = DsPacket(mode.flags);
      data.boot_id = 0x77;
      data.sample_time_us = sample_us;
      tracker.Stamp(data);
      hardware::Packet packet{};
      packet.size = static_cast<std::uint32_t>(ds::Encode(data, packet.data));
      sim.publish(hardware::kDriverStationTopic, packet);
      return data.mode_since_us;
    };
    const auto drive = [&](std::uint64_t generation, double position) {
      PublishTarget(sim, "lift", mode.source, Goal{position}, generation);
      sim.step(5ms);
      return lift.seen ? std::optional{lift.seen->position_rot()}
                       : std::nullopt;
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
    EXPECT_EQ(drive(g3, 4.0), std::nullopt);  // sampled at State 107's time
    const std::uint64_t g6 = publish_ds(535'001);  // as tick 108 starts
    EXPECT_EQ(drive(g6, 4.0), 4.0);
  }
}

// REQ-SAFE-07: a packet of no gateway boot (boot id 0, as send_joystick
// writes) is held to the spell bound like any other: one sampled before the
// State that closed a gap holding a new epoch selects nothing, one sampled at
// it drives.
TEST(Target, ABootZeroPacketNeedsAPacketSampledInTheSpell) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& lift = sim.add<Consumer<Goal>>("lift");
  auto hw = std::make_unique<SimHardware>(sim);
  hw->enable();
  sim.step(10ms);
  const auto latest = sim.latest<hardware::Packet>(hardware::kStateTopic);
  ASSERT_TRUE(latest.has_value());
  hardware::State state{};
  ASSERT_TRUE(hardware::Decode(latest->bytes(), state));
  hw.reset();  // this test writes /hw/state itself
  state.boot_id = 0x77;
  const auto publish_state = [&](std::uint64_t sequence, std::uint64_t epoch,
                                 std::uint64_t sample_us) {
    state.sequence = sequence;
    state.epoch = epoch;
    state.sample_time_us = sample_us;
    state.flags = hardware::kConfigured | hardware::kEnabled;
    hardware::Packet packet{};
    packet.size =
        static_cast<std::uint32_t>(hardware::Encode(state, packet.data));
    sim.publish(hardware::kStateTopic, packet);
  };
  ds::ModeTracker tracker;
  const auto publish_ds = [&](std::uint64_t sample_us) {
    auto data = DsPacket(kTeleop);
    data.boot_id = 0;
    data.sample_time_us = sample_us;
    tracker.Stamp(data);
    hardware::Packet packet{};
    packet.size = static_cast<std::uint32_t>(ds::Encode(data, packet.data));
    sim.publish(hardware::kDriverStationTopic, packet);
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
TEST(Target, TheFirstStateOfABootRefusesItsEarlierPackets) {
  for (const bool reboot : {false, true}) {
    SCOPED_TRACE(reboot ? "a reboot that sends another configuration first"
                        : "the lift's start");
    hardware::State state{};
    {
      auto template_sim = Sim::FromToml(kRobotToml);
      SimHardware template_hw{template_sim};
      template_hw.enable();
      template_sim.step(10ms);
      const auto latest =
          template_sim.latest<hardware::Packet>(hardware::kStateTopic);
      ASSERT_TRUE(latest.has_value());
      ASSERT_TRUE(hardware::Decode(latest->bytes(), state));
    }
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
      hardware::Packet packet{};
      packet.size =
          static_cast<std::uint32_t>(hardware::Encode(state, packet.data));
      sim.publish(hardware::kStateTopic, packet);
    };
    ds::ModeTracker tracker;  // the sampling boot's
    const auto publish_ds = [&](std::uint64_t boot, std::uint64_t sample_us) {
      auto data = DsPacket(kTeleop);
      data.boot_id = boot;
      data.sample_time_us = sample_us;
      tracker.Stamp(data);
      hardware::Packet packet{};
      packet.size = static_cast<std::uint32_t>(ds::Encode(data, packet.data));
      sim.publish(hardware::kDriverStationTopic, packet);
      return data.mode_since_us;
    };
    const auto drive = [&](std::uint64_t generation, double position) {
      PublishTarget(sim, "lift", "teleop", Goal{position}, generation);
      sim.step(5ms);
      return lift.seen ? std::optional{lift.seen->position_rot()}
                       : std::nullopt;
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
}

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
  struct Tick {
    bool enabled = true;
    // The enabled mode; a switch while enabled is a new generation and a
    // packet at once, but no new spell.
    bool autonomous = false;
    bool bump_epoch = false;  // an apply failure or a command expiry
    bool reboot = false;
    bool lose_state = false;
    bool lose_packet = false;
    std::uint64_t read_us = 300;       // the State's sample after tick start
    std::uint64_t spacing_us = 5'000;  // tick start after the last one's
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
    std::string label;  // tick, spells, ticks of the held State and packet
  };

  explicit SpellLink(std::uint64_t seed = 0) : random_{seed} {
    auto hw = std::make_unique<SimHardware>(sim_);
    hw->enable();
    sim_.step(5ms);
    const auto latest = sim_.latest<hardware::Packet>(hardware::kStateTopic);
    if (!latest || !hardware::Decode(latest->bytes(), template_)) {
      throw std::runtime_error("SpellLink: SimHardware published no State");
    }
    // SimHardware's States and its boot end here; this link writes /hw/state.
  }

  Outcome Step(const Tick& in, bool stale_stamp = false) {
    const bool new_boot = boot_ == 0 || in.reboot;
    if (new_boot) {
      ++boot_;
      sequence_ = 0;
      epoch_ = 1;
      t_us_ = 1'000;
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
                            t_us_ - *last_packet_us_ >= 20'000;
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
      hardware::Packet packet{};
      packet.size =
          static_cast<std::uint32_t>(hardware::Encode(state, packet.data));
      sim_.publish(hardware::kStateTopic, packet);
      held_state_ = Held{.boot = boot_, .spell = spell, .tick = tick_};
    }
    last_state_delivered_ = !in.lose_state;
    if (packet_due && !in.lose_packet) {
      auto data = DsPacket(mode);
      data.boot_id = BootId();
      data.sample_time_us = t_us_;
      data.mode_since_us = generation_;
      hardware::Packet packet{};
      packet.size = static_cast<std::uint32_t>(ds::Encode(data, packet.data));
      sim_.publish(hardware::kDriverStationTopic, packet);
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
  std::uint64_t BootId() const { return 0x100 + boot_; }
  // Clear of command_timeout_us (100 ms, 20 ticks) by a tick, so a boundary
  // of the Sim's freshness never decides an outcome.
  bool Fresh(const Held& held) const { return tick_ - held.tick <= 17; }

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

// REQ-SAFE-07: what the spell gate costs, in lift ticks of neutral with a
// packet of the State's own spell held (5 ms gateway ticks, a State read
// 300 us into its tick, a packet every 20 ms). None on a normal enable or on
// a new epoch between consecutive enabled States; after a State gap holding
// an edge or an epoch change, a gateway boot or the lift's start, until the
// first packet sampled after the State that closed the gap: with no further
// loss, at most 20 ms plus one gateway tick. Each row pins its count, so a
// gate that refuses too little or too much fails it.
TEST(Target, TheEnableSpellGateAddsNeutralOnlyAfterAGapABootOrAStart) {
  struct Case {
    const char* name;
    int from;      // the first tick counted
    int expected;  // added neutral ticks
    std::function<SpellLink::Tick(int)> tick;
  };
  const std::vector<Case> cases{
      {"a normal enable", 14, 0,
       [](int i) { return SpellLink::Tick{.enabled = i < 10 || i >= 14}; }},
      {"a new epoch between consecutive enabled States", 20, 0,
       [](int i) { return SpellLink::Tick{.bump_epoch = i == 20}; }},
      // State 14 closes the gap; the enable's packet (tick 13, sampled
      // before it) is refused, and the next, at tick 17, drives: 14 to 16.
      {"a State gap holding a disable and the enable after it", 10, 3,
       [](int i) {
         return SpellLink::Tick{.enabled = i < 10 || i >= 13,
                                .lose_state = i >= 10 && i <= 13,
                                .lose_packet = i >= 10 && i <= 12};
       }},
      // State 12 closes the gap; its own tick's packet is sampled 300 us
      // before it, so ticks 12 to 15 wait for tick 16's.
      {"a State gap holding an epoch change", 10, 4,
       [](int i) {
         return SpellLink::Tick{.bump_epoch = i == 10,
                                .lose_state = i == 10 || i == 11};
       }},
      // The first State of a boot, like the lift's first, is read after its
      // tick's packet: neutral until the next packet, 20 ms on.
      {"a gateway boot", 20, 4,
       [](int i) { return SpellLink::Tick{.reboot = i == 20}; }},
      {"the lift's start", 0, 4, [](int) { return SpellLink::Tick{}; }},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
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
}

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

// REQ-SAFE-41: Target::get() and Target::source() must run on the
// node's loop thread so unsynchronized target/hardware state and the
// live-target flush gate cannot be raced from a worker thread.
TEST_F(TargetTest, TargetGetAndSourceRefuseOffLoopThread) {
  Hold("teleop", 1.0, 20ms);
  ASSERT_EQ(Seen(), 1.0);

  bool get_refused = false;
  bool source_refused = false;
  std::thread worker{[&] {
    try {
      (void)lift.target.get();
    } catch (const std::logic_error&) {
      get_refused = true;
    }
    try {
      (void)lift.target.source();
    } catch (const std::logic_error&) {
      source_refused = true;
    }
  }};
  worker.join();
  EXPECT_TRUE(get_refused);
  EXPECT_TRUE(source_refused);
}

TEST_F(TargetTest, DriverStationLossIsNull) {
  Hold("teleop", 1.0, 20ms);
  ASSERT_EQ(Seen(), 1.0);
  hw.stop_driver_station();
  Hold("teleop", 1.0, 110ms);  // the producer keeps talking
  EXPECT_EQ(Seen(), std::nullopt);
}

// REQ-SAFE-10: a link that drops and returns in the same mode keeps its
// generation.
TEST_F(TargetTest, SameModeRecoveryKeepsTheGeneration) {
  Hold("teleop", 1.0, 20ms);
  const std::uint64_t teleop = DriverStationGeneration(sim);
  hw.stop_driver_station();
  sim.step(150ms);
  // While its view was stale the producer stamped 0.
  PublishTarget(sim, "lift", "teleop", Goal{3.0}, 0);
  // The link comes back with the Rio still enabled in teleop: the same
  // generation, so the producer drives again as soon as it resends.
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(10ms);  // the lift has drained the returning packet
  EXPECT_EQ(DriverStationGeneration(sim), teleop);
  EXPECT_EQ(Seen(), std::nullopt);
  Hold("teleop", 1.5, 5ms);
  EXPECT_EQ(Seen(), 1.5);
}

TEST_F(TargetTest, ReattachStartsANewGenerationTheOldLaneCannotDrive) {
  Hold("teleop", 1.0, 20ms);
  const std::uint64_t teleop = DriverStationGeneration(sim);
  ds::DriverStationData detached{};
  detached.fms.flags = kTeleop;  // enabled bits latched, DS not attached
  hw.set_driver_station(detached);
  sim.step(10ms);
  EXPECT_EQ(Seen(), std::nullopt);
  Mode(kTeleop);
  ASSERT_NE(DriverStationGeneration(sim), teleop);
  // A producer that has not drained the re-attach yet resends the old word.
  PublishTarget(sim, "lift", "teleop", Goal{1.0}, teleop);
  sim.step(5ms);
  EXPECT_EQ(Seen(), std::nullopt);
  Hold("teleop", 1.25, 5ms);
  EXPECT_EQ(Seen(), 1.25);
}

// REQ-SAFE-07: a stale lane is skipped for the next fresh one in policy order
TEST_F(TargetTest, StaleHigherPriorityLaneFallsBackToTheNext) {
  PublishTarget(sim, "lift", "align", Goal{2.0});
  Hold("teleop", 1.0, 50ms);
  EXPECT_EQ(Seen(), 2.0);
  EXPECT_EQ(lift.source, "align");
  // Auto-align stopped talking without a release; the driver gets control
  // back once its lane is older than command_timeout_us.
  Hold("teleop", 1.0, 60ms);
  EXPECT_EQ(Seen(), 1.0);
  EXPECT_EQ(lift.source, "teleop");
}

TEST_F(TargetTest, DisabledOrEStoppedDriverStationIsNull) {
  Mode(ds::kTeleop);  // teleop, not enabled
  Hold("teleop", 1.0, 20ms);
  EXPECT_EQ(Seen(), std::nullopt);
  Mode(kTeleop | ds::kEStop);
  Hold("teleop", 1.0, 20ms);
  EXPECT_EQ(Seen(), std::nullopt);
}

TEST_F(TargetTest, TestModeDrivesNothingByDefault) {
  Mode(ds::kEnabled | ds::kTest);
  Hold("teleop", 1.0, 20ms);
  EXPECT_EQ(Seen(), std::nullopt);
}

TEST(TargetPolicy, SubsystemTargetsReplaceTheListedModes) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& wrist = sim.add<Consumer<Small>>("wrist");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(10ms);

  // Teleop is the wrist's own list; the robot's align and teleop lanes are
  // not even subscribed.
  PublishTarget(sim, "wrist", "teleop", Small{9.0f});
  sim.step(5ms);
  EXPECT_EQ(wrist.seen, std::nullopt);
  PublishTarget(sim, "wrist", "driver", Small{2.5f});
  sim.step(5ms);
  if (!wrist.seen.has_value()) {
    FAIL() << "Expected a wrist target";
  }
  const auto& wrist_target = *wrist.seen;
  EXPECT_FLOAT_EQ(wrist_target.speed_rps(), 2.5f);

  // Test mode opted in; autonomous kept the robot default.
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTest));
  sim.step(10ms);
  PublishTarget(sim, "wrist", "pit", Small{1.0f});
  sim.step(5ms);
  ASSERT_TRUE(wrist.seen.has_value());
  EXPECT_EQ(wrist.source, "pit");
  hw.set_driver_station(DsPacket(kAuto));
  sim.step(10ms);
  PublishTarget(sim, "wrist", "auto", Small{4.0f});
  sim.step(5ms);
  EXPECT_EQ(wrist.source, "auto");
}

// The lift's teleop lane comes from a topic of the config's choosing; its
// align lane, and every other node's lanes, stay where they were. The
// blind producer's Driver Station is remapped onto a topic nothing writes.
constexpr const char* kRemapToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[robot.targets]
teleop = ["align", "teleop"]

[subsystems.lift.motors.m]
can_id = 1
[subsystems.lift.remap]
"target/teleop" = "/left_lift/target/teleop"

[subsystems.blind_producer.remap]
"/hw/state/driver_station" = "/hw/state/driver_station_unplugged"
)";

TEST(TargetPolicy, RemapRedirectsOneLane) {
  auto sim = Sim::FromToml(kRemapToml);
  auto& lift = sim.add<Consumer<Goal>>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(10ms);

  PublishTarget(sim, "lift", "teleop", Goal{1.0});
  sim.step(5ms);
  EXPECT_EQ(lift.seen, std::nullopt);  // not the lift's teleop lane any more
  PublishTarget(sim, "left_lift", "teleop", Goal{2.0});
  sim.step(5ms);
  if (!lift.seen.has_value()) {
    FAIL() << "Expected a remapped lift target";
  }
  const auto& remapped_target = *lift.seen;
  EXPECT_EQ(remapped_target.position_rot(), 2.0);
  EXPECT_EQ(lift.source, "teleop");
  // Still the second priority: align, not remapped, preempts it.
  PublishTarget(sim, "lift", "align", Goal{3.0});
  PublishTarget(sim, "left_lift", "teleop", Goal{2.0});
  sim.step(5ms);
  EXPECT_EQ(lift.source, "align");
}

// Who drives, as the node's registry row says it: only get() runs, so the
// report cannot depend on anyone asking for source().
struct Driven {
  explicit Driven(Node& n) : node{n}, target{n} {}
  void update() { target.get(); }
  std::string driver() const {
    const std::int32_t index = detail::NodeAccess::selected(node, 0);
    if (index < 0) return "";
    return std::string{detail::NodeAccess::selection_sources(
        node, 0)[static_cast<std::size_t>(index)]};
  }
  Node& node;
  Target<Goal> target;
};

TEST(TargetSelection, TheNodeReportsWhoDrivesAndNobodyWhenStaleOrDisabled) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& lift = sim.add<Driven>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(10ms);

  ASSERT_EQ(detail::NodeAccess::selection_count(lift.node), 1u);
  const auto sources = detail::NodeAccess::selection_sources(lift.node, 0);
  EXPECT_EQ((std::vector<std::string>{sources.begin(), sources.end()}),
            (std::vector<std::string>{"align", "teleop", "auto"}));
  EXPECT_EQ(lift.driver(), "");

  PublishTarget(sim, "lift", "teleop", Goal{1.0});
  sim.step(5ms);
  EXPECT_EQ(lift.driver(), "teleop");
  PublishTarget(sim, "lift", "align", Goal{2.0});
  sim.step(5ms);
  EXPECT_EQ(lift.driver(), "align");
  ReleaseTarget<Goal>(sim, "lift", "align");
  PublishTarget(sim, "lift", "teleop", Goal{1.0});
  sim.step(5ms);
  EXPECT_EQ(lift.driver(), "teleop");

  // Stale: the teleop lane outlives command_timeout_us unrepeated.
  sim.step(110ms);
  EXPECT_EQ(lift.driver(), "");

  // Disabled: the producer keeps talking, and nobody drives.
  PublishTarget(sim, "lift", "teleop", Goal{1.0});
  sim.step(5ms);
  ASSERT_EQ(lift.driver(), "teleop");
  hw.enable(false);
  for (auto t = 0ms; t < 20ms; t += 5ms) {
    PublishTarget(sim, "lift", "teleop", Goal{1.0});
    sim.step(5ms);
  }
  EXPECT_EQ(lift.driver(), "");
}

// A producer node writes the same envelopes the helpers do.
struct Producer {
  explicit Producer(Node& node) : lane{node, "lift", "teleop"} {}
  void update() {
    if (talking) {
      lane.send(Goal{0.75});
    } else {
      lane.release();
    }
  }
  TargetLane<Goal> lane;
  bool talking = true;
};

TEST(TargetLane, SendsAndReleasesTheEnvelope) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& producer = sim.add<Producer>("producer");
  auto& lift = sim.add<Consumer<Goal>>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(20ms);

  auto envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  if (!envelope.has_value()) {
    FAIL() << "Expected an active target envelope";
  }
  const auto& active_envelope = *envelope;
  EXPECT_EQ(active_envelope.active, 1);
  EXPECT_EQ(active_envelope.message.position_rot(), 0.75);
  if (!lift.seen.has_value()) {
    FAIL() << "Expected a lift target";
  }
  const auto& seen_target = *lift.seen;
  EXPECT_EQ(seen_target.position_rot(), 0.75);

  producer.talking = false;
  sim.step(10ms);
  envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  if (!envelope.has_value()) {
    FAIL() << "Expected a released target envelope";
  }
  const auto& released_envelope = *envelope;
  EXPECT_EQ(released_envelope.active, 0);
  EXPECT_EQ(released_envelope.message.position_rot(), 0.0);
  EXPECT_EQ(lift.seen, std::nullopt);
}

// REQ-SAFE-12: a lane stamps 0 while the Driver Station is disabled
TEST(TargetLane, StampsTheGenerationItsNodeDrained) {
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<Producer>("producer");
  auto& lift = sim.add<Consumer<Goal>>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(20ms);
  const std::uint64_t first = DriverStationGeneration(sim);
  ASSERT_NE(first, 0u);
  auto envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  if (!envelope.has_value()) {
    FAIL() << "Expected the first target envelope";
  }
  const auto& first_envelope = *envelope;
  EXPECT_EQ(first_envelope.mode_since_us(), first);

  // Disabled: the producer keeps sending, stamped 0.
  hw.set_driver_station(DsPacket(0));
  sim.step(20ms);
  envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  if (!envelope.has_value()) {
    FAIL() << "Expected a disabled target envelope";
  }
  const auto& disabled_envelope = *envelope;
  EXPECT_EQ(disabled_envelope.mode_since_us(), 0u);
  EXPECT_EQ(lift.seen, std::nullopt);

  // Re-enabled: a new generation, which the producer picks up on its own.
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(20ms);
  const std::uint64_t second = DriverStationGeneration(sim);
  EXPECT_NE(second, first);
  envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  if (!envelope.has_value()) {
    FAIL() << "Expected the second target envelope";
  }
  const auto& second_envelope = *envelope;
  EXPECT_EQ(second_envelope.mode_since_us(), second);
  if (!lift.seen.has_value()) {
    FAIL() << "Expected a lift target";
  }
  const auto& seen_target = *lift.seen;
  EXPECT_EQ(seen_target.position_rot(), 0.75);
}

// REQ-SAFE-12: once its node's Driver Station view is stale, a lane stamps 0
// though the producer keeps sending and the robot stays enabled: the view's
// age is judged at send(), with no new Driver Station packet drained to
// re-read it (State keeps flowing; only the packets stop)
TEST(TargetLane, StampsZeroOnceItsNodesDriverStationViewIsStale) {
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<Producer>("producer");
  sim.add<Consumer<Goal>>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(20ms);
  auto envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  ASSERT_TRUE(envelope.has_value());
  ASSERT_NE(envelope->mode_since_us(), 0u);

  hw.stop_driver_station();
  sim.step(150ms);  // past command_timeout_us (100 ms)
  envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  ASSERT_TRUE(envelope.has_value());
  EXPECT_EQ(envelope->active, 1);
  EXPECT_EQ(envelope->mode_since_us(), 0u);
}

// REQ-SAFE-12: a fresh, attached Driver Station that shows no mode (enabled
// but e-stopped, or enabled with no mode bit) stamps 0, though the packet
// itself carries a nonzero mode_since_us the lane could have copied
TEST(TargetLane, StampsZeroWhileItsNodesDriverStationShowsNoMode) {
  for (const auto& [label, flags] :
       {std::pair{"e-stopped teleop", kTeleop | ds::kEStop},
        std::pair{"enabled, no mode", std::uint32_t{ds::kEnabled}}}) {
    SCOPED_TRACE(label);
    auto sim = Sim::FromToml(kRobotToml);
    sim.add<Producer>("producer");
    SimHardware hw{sim};
    hw.enable();
    hw.set_driver_station(DsPacket(flags));
    sim.step(20ms);
    const auto packet =
        sim.latest<hardware::Packet>(hardware::kDriverStationTopic);
    ASSERT_TRUE(packet.has_value());
    ds::DriverStationData data{};
    ASSERT_TRUE(ds::Decode(packet->bytes(), data));
    ASSERT_NE(data.mode_since_us, 0u);
    const auto envelope = LatestTarget<Goal>(sim, "lift", "teleop");
    ASSERT_TRUE(envelope.has_value());
    EXPECT_EQ(envelope->active, 1);
    EXPECT_EQ(envelope->mode_since_us(), 0u);
  }
}

// A producer with its own lane, for the remapped config.
struct BlindProducer {
  explicit BlindProducer(Node& node) : lane{node, "lift", "align"} {}
  void update() { lane.send(Goal{5.0}); }
  TargetLane<Goal> lane;
};

// REQ-SAFE-12: a producer that never saw a mode stamps 0
TEST(TargetLane, AProducerThatSeesNoDriverStationNeverDrives) {
  auto sim = Sim::FromToml(kRemapToml);
  sim.add<BlindProducer>("blind_producer");
  auto& lift = sim.add<Consumer<Goal>>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(50ms);
  // The lift is enabled in teleop, and align is its first lane, fresh and
  // active; but its producer never saw the mode it would be driving.
  const auto envelope = LatestTarget<Goal>(sim, "lift", "align");
  if (!envelope.has_value()) {
    FAIL() << "Expected a target envelope without driver station state";
  }
  const auto& blind_envelope = *envelope;
  EXPECT_EQ(blind_envelope.active, 1);
  EXPECT_EQ(blind_envelope.mode_since_us(), 0u);
  EXPECT_EQ(lift.seen, std::nullopt);
  PublishTarget(sim, "left_lift", "teleop", Goal{2.0});
  sim.step(5ms);
  EXPECT_EQ(lift.source, "teleop");
}

struct BadLane {
  explicit BadLane(Node& node) : lane{node, "lift", "Auto"} {}
  TargetLane<Goal> lane;
};

TEST(TargetLane, RejectsASourceThatIsNotATopicSegment) {
  auto sim = Sim::FromToml(kRobotToml);
  EXPECT_THROW(sim.add<BadLane>("producer"), std::invalid_argument);
}

// REQ-SAFE-14: a node that explicitly reads DriverStation (or directly
// subscribes to /hw/state/driver_station) and publishes any target lane in the
// target subsystem's teleop policy without OperatorArming is refused at startup
// (regardless of member init order, raw publish / publish_bytes, or TOML remap)
// and on lazy DriverStation / lane construction in update() (even across
// retries). Autonomous-only lanes, internal-only DS coordinators (Target +
// TargetLane, like Superstructure), and armed teleop lanes succeed.
TEST(TargetLane, OperatorProducerTeleopLaneRequiresOperatorArming) {
  const auto expect_refused = [](const auto& fn, std::string_view expected_node,
                                 std::string_view expected_topic) {
    try {
      fn();
      FAIL() << "expected std::invalid_argument for " << expected_topic;
    } catch (const std::invalid_argument& e) {
      const std::string msg{e.what()};
      EXPECT_NE(msg.find(expected_node), std::string::npos) << msg;
      EXPECT_NE(msg.find(expected_topic), std::string::npos) << msg;
      EXPECT_NE(msg.find("OperatorArming"), std::string::npos) << msg;
      EXPECT_NE(msg.find("REQ-SAFE-14"), std::string::npos) << msg;
    }
  };

  {
    SCOPED_TRACE("DriverStation before unarmed teleop TargetLane");
    struct DsBeforeLane {
      explicit DsBeforeLane(Node& n) : ds{n}, lane{n, "lift", "teleop"} {}
      DriverStation ds;
      TargetLane<Goal> lane;
    };
    auto sim = Sim::FromToml(kRobotToml);
    expect_refused([&] { sim.add<DsBeforeLane>("driver"); }, "driver",
                   "/lift/target/teleop");
  }

  {
    SCOPED_TRACE("unarmed teleop TargetLane before DriverStation");
    struct LaneBeforeDs {
      explicit LaneBeforeDs(Node& n) : lane{n, "lift", "teleop"}, ds{n} {}
      TargetLane<Goal> lane;
      DriverStation ds;
    };
    auto sim = Sim::FromToml(kRobotToml);
    expect_refused([&] { sim.add<LaneBeforeDs>("driver"); }, "driver",
                   "/lift/target/teleop");
  }

  {
    SCOPED_TRACE("two teleop lanes: one armed, one unarmed names the unarmed");
    struct MixedLanes {
      explicit MixedLanes(Node& n)
          : ds{n},
            arming{n},
            armed_lane{n, "lift", "teleop", arming},
            unarmed_lane{n, "wrist", "driver"} {}
      DriverStation ds;
      OperatorArming arming;
      TargetLane<Goal> armed_lane;
      TargetLane<Goal> unarmed_lane;
    };
    auto sim = Sim::FromToml(kRobotToml);
    try {
      sim.add<MixedLanes>("driver");
      FAIL() << "expected std::invalid_argument";
    } catch (const std::invalid_argument& e) {
      const std::string msg{e.what()};
      EXPECT_NE(msg.find("/wrist/target/driver"), std::string::npos) << msg;
      EXPECT_EQ(msg.find("/lift/target/teleop"), std::string::npos) << msg;
      EXPECT_NE(msg.find("OperatorArming"), std::string::npos) << msg;
    }
  }

  {
    SCOPED_TRACE("DriverStation + raw publish<TargetEnvelope<Goal>>");
    struct RawPublish {
      explicit RawPublish(Node& n)
          : ds{n},
            pub{n.publish<TargetEnvelope<Goal>>("/lift/target/teleop")} {}
      DriverStation ds;
      Publisher<TargetEnvelope<Goal>> pub;
    };
    auto sim = Sim::FromToml(kRobotToml);
    expect_refused([&] { sim.add<RawPublish>("driver"); }, "driver",
                   "/lift/target/teleop");
  }

  {
    SCOPED_TRACE("DriverStation + raw publish_bytes on teleop lane");
    struct RawBytePublish {
      explicit RawBytePublish(Node& n)
          : ds{n}, pub{n.publish_bytes("/lift/target/teleop", 64)} {}
      DriverStation ds;
      BytePublisher pub;
    };
    auto sim = Sim::FromToml(kRobotToml);
    expect_refused([&] { sim.add<RawBytePublish>("driver"); }, "driver",
                   "/lift/target/teleop");
  }

  {
    SCOPED_TRACE("DriverStation + remapped /lift/target/auto -> teleop");
    struct RemappedAutoToTeleop {
      explicit RemappedAutoToTeleop(Node& n) : ds{n}, lane{n, "lift", "auto"} {}
      DriverStation ds;
      TargetLane<Goal> lane;
    };
    const std::string toml = std::string{kRobotToml} + R"(
[subsystems.driver.remap]
"/lift/target/auto" = "/lift/target/teleop"
)";
    auto sim = Sim::FromToml(toml);
    expect_refused([&] { sim.add<RemappedAutoToTeleop>("driver"); }, "driver",
                   "/lift/target/teleop");
  }

  {
    SCOPED_TRACE("direct subscribe to /hw/state/driver_station + unarmed lane");
    struct RawDsSub {
      explicit RawDsSub(Node& n)
          : raw_ds{n.subscribe<hardware::Packet>(
                hardware::kDriverStationTopic)},
            lane{n, "lift", "teleop"} {}
      Subscription<hardware::Packet> raw_ds;
      TargetLane<Goal> lane;
    };
    auto sim = Sim::FromToml(kRobotToml);
    expect_refused([&] { sim.add<RawDsSub>("driver"); }, "driver",
                   "/lift/target/teleop");
  }

  {
    SCOPED_TRACE("lazy DriverStation in update() throws on every retry");
    struct LazyDs {
      explicit LazyDs(Node& n) : node{n}, lane{n, "lift", "teleop"} {}
      void update() {
        for (int attempt = 0; attempt < 2; ++attempt) {
          try {
            const DriverStation ds{node};
            (void)ds.joystick(0).button(1);
            ++succeeded;
          } catch (const std::invalid_argument& e) {
            if (std::string_view{e.what()}.find("OperatorArming") !=
                std::string_view::npos) {
              ++refused;
            }
          }
        }
      }
      Node& node;
      TargetLane<Goal> lane;
      int refused = 0;
      int succeeded = 0;
    };
    auto sim = Sim::FromToml(kRobotToml);
    auto& lazy = sim.add<LazyDs>("driver");
    sim.step(10ms);
    EXPECT_EQ(lazy.succeeded, 0);
    EXPECT_GE(lazy.refused, 2);
  }

  {
    SCOPED_TRACE("lazy unarmed TargetLane in update() after DriverStation");
    struct LazyLane {
      explicit LazyLane(Node& n) : node{n}, ds{n} {}
      void update() {
        try {
          TargetLane<Goal> lane{node, "lift", "teleop"};
          lane.send(Goal{1.0});
          ++succeeded;
        } catch (const std::invalid_argument& e) {
          if (std::string_view{e.what()}.find("OperatorArming") !=
              std::string_view::npos) {
            ++refused;
          }
        }
      }
      Node& node;
      DriverStation ds;
      int refused = 0;
      int succeeded = 0;
    };
    auto sim = Sim::FromToml(kRobotToml);
    auto& lazy = sim.add<LazyLane>("driver");
    sim.step(10ms);
    EXPECT_EQ(lazy.succeeded, 0);
    EXPECT_GE(lazy.refused, 1);
  }

  {
    SCOPED_TRACE("allowed: DriverStation + autonomous-only lane");
    struct AutoDriver {
      explicit AutoDriver(Node& n) : ds{n}, lane{n, "lift", "auto"} {}
      DriverStation ds;
      TargetLane<Goal> lane;
    };
    auto sim = Sim::FromToml(kRobotToml);
    EXPECT_NO_THROW(sim.add<AutoDriver>("autonomous"));
    EXPECT_TRUE(
        detail::NodeAccess::armed_target_lane_topics(sim.node("autonomous"))
            .empty());
    EXPECT_TRUE(detail::NodeAccess::internal_driver_station_topics(
                    sim.node("autonomous"))
                    .empty());
  }

  {
    SCOPED_TRACE(
        "allowed: coordinator (Target + unarmed teleop lane, no "
        "DriverStation)");
    struct Coordinator {
      explicit Coordinator(Node& n) : target{n}, lane{n, "lift", "teleop"} {}
      Target<Goal> target;
      TargetLane<Goal> lane;
    };
    auto sim = Sim::FromToml(kRobotToml);
    EXPECT_NO_THROW(sim.add<Coordinator>("superstructure"));
    EXPECT_TRUE(
        detail::NodeAccess::armed_target_lane_topics(sim.node("superstructure"))
            .empty());
    EXPECT_EQ(detail::NodeAccess::internal_driver_station_topics(
                  sim.node("superstructure")),
              (std::vector<std::string_view>{"/hw/state/driver_station"}));
  }

  {
    SCOPED_TRACE("allowed: DriverStation + armed teleop lane");
    struct ArmedDriver {
      explicit ArmedDriver(Node& n)
          : ds{n}, arming{n}, lane{n, "lift", "teleop", arming} {}
      DriverStation ds;
      OperatorArming arming;
      TargetLane<Goal> lane;
    };
    auto sim = Sim::FromToml(kRobotToml);
    EXPECT_NO_THROW(sim.add<ArmedDriver>("driver"));
    EXPECT_EQ(detail::NodeAccess::armed_target_lane_topics(sim.node("driver")),
              (std::vector<std::string_view>{"/lift/target/teleop"}));
    EXPECT_TRUE(
        detail::NodeAccess::internal_driver_station_topics(sim.node("driver"))
            .empty());
  }
}

// REQ-SAFE-14: a lane a remap moved a teleop source to is the lane the
// consumer's Target reads in teleop, so node startup judges its writer as
// that source's, whatever the lane is named: with lift's teleop moved to
// /lift/target/driver (which a published target there shows lift selects as
// "teleop"), or off lift to a topic that is no target lane, an explicit
// Driver Station reader writing it unarmed is refused naming the lane, and an
// armed one starts. Lift's auto moved the same way stays an autonomous lane.
TEST(TargetLane, AnUnarmedWriterOfALaneARemapGaveATeleopSourceIsRefused) {
  const std::string toml = std::string{kRobotToml} + R"(
[subsystems.lift.remap]
"target/teleop" = "target/driver"
"/lift/target/align" = "/operator/command/lift"
"target/auto" = "target/routine"
)";
  const auto expect_refused = [&toml](const auto& add,
                                      std::string_view expected_topic) {
    auto sim = Sim::FromToml(toml);
    sim.add<Consumer<Goal>>("lift");
    try {
      add(sim);
      ADD_FAILURE() << "expected std::invalid_argument for " << expected_topic;
    } catch (const std::invalid_argument& e) {
      const std::string msg{e.what()};
      EXPECT_NE(msg.find("producer"), std::string::npos) << msg;
      EXPECT_NE(msg.find(expected_topic), std::string::npos) << msg;
      EXPECT_NE(msg.find("OperatorArming"), std::string::npos) << msg;
      EXPECT_NE(msg.find("REQ-SAFE-14"), std::string::npos) << msg;
    }
  };

  {
    SCOPED_TRACE("the moved lane is the one lift reads as teleop");
    auto sim = Sim::FromToml(toml);
    auto& lift = sim.add<Consumer<Goal>>("lift");
    SimHardware hw{sim};
    hw.enable();
    hw.set_driver_station(DsPacket(kTeleop));
    sim.step(10ms);
    PublishTarget(sim, "lift", "driver", Goal{1.5});
    sim.step(5ms);
    EXPECT_EQ(lift.source, "teleop");
    ASSERT_TRUE(lift.seen.has_value());
    EXPECT_EQ(lift.seen.value_or(Goal{}).position_rot(), 1.5);
  }

  struct UnarmedMovedLane {
    explicit UnarmedMovedLane(Node& n) : ds{n}, lane{n, "lift", "driver"} {}
    DriverStation ds;
    TargetLane<Goal> lane;
  };
  expect_refused([](Sim& sim) { sim.add<UnarmedMovedLane>("producer"); },
                 "/lift/target/driver");

  struct UnarmedOffSubsystem {
    explicit UnarmedOffSubsystem(Node& n)
        : ds{n},
          pub{n.publish<TargetEnvelope<Goal>>("/operator/command/lift")} {}
    DriverStation ds;
    Publisher<TargetEnvelope<Goal>> pub;
  };
  expect_refused([](Sim& sim) { sim.add<UnarmedOffSubsystem>("producer"); },
                 "/operator/command/lift");

  {
    SCOPED_TRACE("armed, and a moved autonomous lane, start");
    struct ArmedMovedLane {
      explicit ArmedMovedLane(Node& n)
          : ds{n}, arming{n}, lane{n, "lift", "driver", arming} {}
      DriverStation ds;
      OperatorArming arming;
      TargetLane<Goal> lane;
    };
    struct MovedAutoLane {
      explicit MovedAutoLane(Node& n) : ds{n}, lane{n, "lift", "routine"} {}
      DriverStation ds;
      TargetLane<Goal> lane;
    };
    auto sim = Sim::FromToml(toml);
    sim.add<Consumer<Goal>>("lift");
    EXPECT_NO_THROW(sim.add<ArmedMovedLane>("producer"));
    EXPECT_NO_THROW(sim.add<MovedAutoLane>("autonomous"));
  }
}

// An operator producer that sends whenever joystick 0's button 1 is held and
// ignores what evaluate() says: its arming alone holds the lane released.
// Its 20 ms period samples the Driver Station less often than the 5 ms
// packets arrive.
struct Operator {
  explicit Operator(Node& node)
      : ds{node}, arming{node}, lane{node, "lift", "teleop", arming} {}
  void update() {
    if (!ds.connected()) saw_stale = true;
    if (!ds.enabled()) saw_disabled = true;
    const bool held = ds.joystick(0).button(1);
    if (disarm_next) {
      arming.disarm();
      disarm_next = false;
    }
    if (!paused) arming.evaluate(/*neutral=*/!held);
    if (held) {
      lane.send(Goal{0.5});
    } else {
      lane.release();
    }
  }
  DriverStation ds;
  OperatorArming arming;
  TargetLane<Goal> lane;
  bool paused = false;
  bool saw_stale = false;
  bool saw_disabled = false;
  bool disarm_next = false;  // disarm() on the next update(), then evaluate
};

// The Operator above driving the lift, its button held or not.
class OperatorArmingTest : public ::testing::Test {
 protected:
  OperatorArmingTest() { hw.enable(); }

  // A teleop (or `flags`) packet with joystick 0's button 1 held or not.
  void Packet(std::uint32_t flags, bool held) {
    auto data = DsPacket(flags);
    data.joysticks[0].connected = true;
    data.joysticks[0].button_count = 1;
    data.joysticks[0].buttons = held ? 1u : 0u;
    hw.set_driver_station(data);
  }
  bool Active() {
    const auto envelope = LatestTarget<Goal>(sim, "lift", "teleop");
    return envelope.has_value() && envelope->active != 0;
  }
  // Neutral from startup, then held: armed and driving at 140 ms.
  void ArmAndHold() {
    Packet(kTeleop, false);
    sim.step(100ms);
    Packet(kTeleop, true);
    sim.step(40ms);
    ASSERT_TRUE(Active());
    ASSERT_NE(lift.seen, std::nullopt);
  }
  // After a break with the button still held: released until the operator
  // lets go once, then driving again on the next hold.
  void ExpectReleasedUntilNeutralThenDriving() {
    sim.step(60ms);
    EXPECT_FALSE(Active());
    EXPECT_EQ(lift.seen, std::nullopt);
    Packet(kTeleop, false);
    sim.step(40ms);
    Packet(kTeleop, true);
    sim.step(40ms);
    EXPECT_TRUE(Active());
    EXPECT_NE(lift.seen, std::nullopt);
  }

  Sim sim = Sim::FromToml(std::string{kRobotToml} +
                          "[subsystems.operator]\nperiod_us = 20000\n");
  Operator& op = sim.add<Operator>("operator");
  Consumer<Goal>& lift = sim.add<Consumer<Goal>>("lift");
  SimHardware hw{sim};
};

// REQ-SAFE-31: started with the input held, it never arms; one release arms
// it.
TEST_F(OperatorArmingTest, InputHeldFromStartupNeverDrivesUntilReleased) {
  Packet(kTeleop, true);
  sim.step(60ms);
  EXPECT_FALSE(Active());
  EXPECT_EQ(lift.seen, std::nullopt);
  Packet(kTeleop, false);
  sim.step(40ms);
  Packet(kTeleop, true);
  sim.step(40ms);
  EXPECT_TRUE(Active());
  EXPECT_NE(lift.seen, std::nullopt);
}

// REQ-SAFE-13: a button held through a disable is released once, in the new
// view, before the lane drives again.
TEST_F(OperatorArmingTest, InputHeldThroughADisableWaitsForNeutral) {
  ASSERT_NO_FATAL_FAILURE(ArmAndHold());
  Packet(0, true);
  sim.step(40ms);
  Packet(kTeleop, true);
  ExpectReleasedUntilNeutralThenDriving();
}

// REQ-SAFE-13: held through a gateway reboot (a new boot's generation).
TEST_F(OperatorArmingTest, InputHeldThroughAGatewayRebootWaitsForNeutral) {
  ASSERT_NO_FATAL_FAILURE(ArmAndHold());
  hw.reboot();
  ExpectReleasedUntilNeutralThenDriving();
}

// REQ-SAFE-13: held while the producer's evaluations stopped for longer than
// command_timeout_us; the Driver Station stays fresh throughout.
TEST_F(OperatorArmingTest, InputHeldThroughAnEvaluationGapWaitsForNeutral) {
  ASSERT_NO_FATAL_FAILURE(ArmAndHold());
  op.paused = true;
  sim.step(120ms);
  op.paused = false;
  ExpectReleasedUntilNeutralThenDriving();
}

// REQ-SAFE-13: held through a stale spell no evaluation sampled. Silent just
// past command_timeout_us, stale only between two of the operator's 20 ms
// evaluations (the last packet near 150 ms and the next near 255 ms,
// evaluations at 240 and 260 ms): the same generation and boot come back.
TEST_F(OperatorArmingTest,
       InputHeldThroughAnUnsampledStaleSpellWaitsForNeutral) {
  ASSERT_NO_FATAL_FAILURE(ArmAndHold());
  const std::uint64_t generation = DriverStationGeneration(sim);
  sim.step(10ms);
  op.saw_stale = false;
  hw.stop_driver_station();
  sim.step(102ms);
  Packet(kTeleop, true);
  sim.step(20ms);
  ASSERT_FALSE(op.saw_stale);
  ASSERT_EQ(DriverStationGeneration(sim), generation);
  ExpectReleasedUntilNeutralThenDriving();
}

// REQ-SAFE-13: disarm(), the producer's own reason (a joystick reconnecting),
// holds the lane released with nothing else changed: same mode, generation,
// boot and a fresh Driver Station, the button still held.
TEST_F(OperatorArmingTest, InputHeldThroughADisarmWaitsForNeutral) {
  ASSERT_NO_FATAL_FAILURE(ArmAndHold());
  const std::uint64_t generation = DriverStationGeneration(sim);
  op.disarm_next = true;
  sim.step(20ms);
  ASSERT_FALSE(op.disarm_next);
  ASSERT_EQ(DriverStationGeneration(sim), generation);
  ExpectReleasedUntilNeutralThenDriving();
}

// REQ-SAFE-13: held through a disable so brief that no 20 ms evaluation
// sampled it (one 5 ms packet between two evaluations): its new generation
// alone disarms.
TEST_F(OperatorArmingTest, InputHeldThroughAnUnsampledDisableWaitsForNeutral) {
  ASSERT_NO_FATAL_FAILURE(ArmAndHold());
  const std::uint64_t generation = DriverStationGeneration(sim);
  // The operator evaluates at multiples of 20 ms; 140 ms is one. The
  // disabled packet goes out at 145 ms and is replaced at 150 ms.
  op.saw_disabled = false;
  sim.step(5ms);
  Packet(0, true);
  sim.step(5ms);
  Packet(kTeleop, true);
  sim.step(5ms);
  ASSERT_NE(DriverStationGeneration(sim), generation);
  ASSERT_FALSE(op.saw_disabled);
  ExpectReleasedUntilNeutralThenDriving();
}

// REQ-SAFE-14: the button is held through a disable whose Driver Station
// packets were lost while the States around it arrived, so neither the
// operator nor the lift ever holds a packet that shows the disable. Nothing
// drives the new enable spell until the button is released once in it.
TEST_F(OperatorArmingTest,
       InputHeldThroughADisableNoPacketShowedWaitsForNeutral) {
  ASSERT_NO_FATAL_FAILURE(ArmAndHold());  // 140 ms: armed, held, driving
  hw.stop_driver_station();  // from here the link loses every packet ...
  hw.enable(false);          // ... while the States arrive
  sim.step(20ms);
  EXPECT_EQ(lift.seen, std::nullopt);
  hw.enable(true);  // a new enable spell
  // The newest packet is at most 45 ms old: still fresh, and the operator
  // stays armed under its generation.
  sim.step(20ms);
  EXPECT_EQ(lift.seen, std::nullopt);
  // The disable shows at last, then the new generation, button still held.
  Packet(0, true);
  sim.step(5ms);
  Packet(kTeleop, true);
  ExpectReleasedUntilNeutralThenDriving();
}

// REQ-SAFE-13: a neutral reading taken while the Driver Station shows no
// mode does not arm the lane for the enable that follows.
TEST_F(OperatorArmingTest, NeutralWhileDisabledDoesNotArmTheNextEnable) {
  Packet(0, false);
  sim.step(100ms);
  Packet(kTeleop, true);
  ExpectReleasedUntilNeutralThenDriving();
}

// REQ-SAFE-13: held through a gateway reboot whose first packets carry the
// same mode_since_us as the old boot's: the new boot id alone disarms. The
// Driver Station stays fresh throughout.
TEST_F(OperatorArmingTest, InputHeldThroughANewBootOfTheSameGenerationWaits) {
  ASSERT_NO_FATAL_FAILURE(ArmAndHold());
  const auto last = sim.latest<hardware::Packet>(hardware::kDriverStationTopic);
  ASSERT_TRUE(last.has_value());
  ds::DriverStationData data{};
  ASSERT_TRUE(ds::Decode(last->bytes(), data));
  ASSERT_NE(data.mode_since_us, 0u);
  hw.stop_driver_station();
  hw.reboot();
  data.boot_id += 1;
  // The new boot's packets every 5 ms for `d`, with the button held or not.
  const auto publish = [&](bool held, std::chrono::milliseconds d) {
    for (auto t = 0ms; t < d; t += 5ms) {
      data.sample_time_us += 5000;
      data.joysticks[0].buttons = held ? 1u : 0u;
      hardware::Packet packet{};
      packet.size = static_cast<std::uint32_t>(ds::Encode(data, packet.data));
      sim.publish(hardware::kDriverStationTopic, packet);
      sim.step(5ms);
    }
  };
  publish(true, 60ms);
  EXPECT_FALSE(Active());
  EXPECT_EQ(lift.seen, std::nullopt);
  publish(false, 40ms);
  publish(true, 40ms);
  EXPECT_TRUE(Active());
  EXPECT_NE(lift.seen, std::nullopt);
}

// REQ-SAFE-13: e-stop disarms even while kEnabled | kTeleop remain set, and a
// button held through recovery waits for neutral before driving again.
TEST_F(OperatorArmingTest, InputHeldThroughAnEStopWaitsForNeutral) {
  ASSERT_NO_FATAL_FAILURE(ArmAndHold());
  Packet(kTeleop | ds::kEStop, true);
  sim.step(40ms);
  EXPECT_FALSE(op.arming.armed());
  EXPECT_FALSE(Active());
  EXPECT_EQ(lift.seen, std::nullopt);
  Packet(kTeleop, true);
  ExpectReleasedUntilNeutralThenDriving();
}

// REQ-SAFE-13: detaching the Driver Station (!kDsAttached) disarms even if the
// packet still carries kEnabled | kTeleop and the same mode generation; once
// reattached with the button still held, it waits for neutral.
TEST_F(OperatorArmingTest, InputHeldThroughADsDetachWaitsForNeutral) {
  ASSERT_NO_FATAL_FAILURE(ArmAndHold());
  const auto last = sim.latest<hardware::Packet>(hardware::kDriverStationTopic);
  ASSERT_TRUE(last.has_value());
  ds::DriverStationData data{};
  ASSERT_TRUE(ds::Decode(last->bytes(), data));
  ASSERT_NE(data.mode_since_us, 0u);
  hw.stop_driver_station();
  const auto publish = [&](std::uint32_t flags, bool held,
                           std::chrono::milliseconds d) {
    data.fms.flags = flags;
    data.joysticks[0].buttons = held ? 1u : 0u;
    for (auto t = 0ms; t < d; t += 5ms) {
      data.sample_time_us += 5000;
      hardware::Packet packet{};
      packet.size = static_cast<std::uint32_t>(ds::Encode(data, packet.data));
      sim.publish(hardware::kDriverStationTopic, packet);
      sim.step(5ms);
    }
  };
  // Detached packet with kEnabled | kTeleop still set and unchanged generation.
  publish(kTeleop, true, 40ms);
  EXPECT_FALSE(op.arming.armed());
  EXPECT_FALSE(Active());
  EXPECT_EQ(lift.seen, std::nullopt);
  // Reattach with button still held: stays disarmed until a neutral evaluation.
  publish(ds::kDsAttached | kTeleop, true, 60ms);
  EXPECT_FALSE(op.arming.armed());
  EXPECT_FALSE(Active());
  EXPECT_EQ(lift.seen, std::nullopt);
  publish(ds::kDsAttached | kTeleop, false, 40ms);
  publish(ds::kDsAttached | kTeleop, true, 40ms);
  EXPECT_TRUE(op.arming.armed());
  EXPECT_TRUE(Active());
  EXPECT_NE(lift.seen, std::nullopt);
}

// REQ-SAFE-13: switching enabled modes (teleop -> auto -> teleop) without ever
// disabling disarms; a button held across the switch waits for neutral.
TEST_F(OperatorArmingTest, InputHeldThroughAnEnabledModeSwitchWaitsForNeutral) {
  ASSERT_NO_FATAL_FAILURE(ArmAndHold());
  op.saw_disabled = false;
  Packet(kAuto, true);
  sim.step(40ms);
  EXPECT_FALSE(op.saw_disabled);
  EXPECT_FALSE(op.arming.armed());
  EXPECT_FALSE(Active());
  EXPECT_EQ(lift.seen, std::nullopt);
  Packet(kTeleop, true);
  ExpectReleasedUntilNeutralThenDriving();
  EXPECT_FALSE(op.saw_disabled);
}

// REQ-SAFE-13: an evaluation gap of command_timeout_us - 1 us stays armed and
// publishes active targets, while an evaluation gap of exactly
// command_timeout_us disarms and releases the lane.
TEST(OperatorArmingBoundary, EvaluationGapDisarmsAtExactCommandTimeout) {
  struct TimedOp {
    explicit TimedOp(Node& node)
        : arming{node}, lane{node, "lift", "teleop", arming} {}
    OperatorArming arming;
    TargetLane<Goal> lane;
  };
  auto sim = Sim::FromToml(std::string{kRobotToml} +
                           "[subsystems.operator]\nperiod_us = 20000\n");
  auto& op = sim.add<TimedOp>("operator");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(20ms);

  // Neutral evaluation arms the lane.
  EXPECT_FALSE(op.arming.evaluate(true));
  ASSERT_TRUE(op.arming.armed());

  // Gap = command_timeout_us - 1 us (99999 us): stays armed and sends active.
  sim.step(99999us);
  EXPECT_TRUE(op.arming.armed());
  EXPECT_TRUE(op.lane.send(Goal{0.5}));
  const auto active_before = LatestTarget<Goal>(sim, "lift", "teleop");
  ASSERT_TRUE(active_before.has_value());
  EXPECT_NE(active_before->active, 0);
  // Evaluating at 99999 us succeeds while armed and resets the evaluation
  // clock.
  EXPECT_TRUE(op.arming.evaluate(false));
  EXPECT_TRUE(op.arming.armed());

  // Gap = command_timeout_us (100000 us): disarms at the exact bound.
  sim.step(99999us);
  ASSERT_TRUE(op.arming.armed());
  sim.step(1us);
  EXPECT_FALSE(op.arming.armed());
  EXPECT_FALSE(op.lane.send(Goal{0.5}));
  const auto released_at = LatestTarget<Goal>(sim, "lift", "teleop");
  ASSERT_TRUE(released_at.has_value());
  EXPECT_EQ(released_at->active, 0);
  EXPECT_FALSE(op.arming.evaluate(false));
  EXPECT_FALSE(op.arming.armed());

  // A subsequent neutral evaluation re-arms.
  EXPECT_FALSE(op.arming.evaluate(true));
  EXPECT_TRUE(op.arming.armed());
}

// REQ-OPS-55: OperatorArming records the blocking input while disarmed and
// clears it to {kNone, -1, -1} once armed, neutral, or disarmed.
TEST(OperatorArmingBlocker, RecordsBlockingInputWhileDisarmedAndClearsOnArm) {
  struct BlockerOp {
    explicit BlockerOp(Node& node) : arming{node} {}
    OperatorArming arming;
  };
  auto sim = Sim::FromToml(std::string{kRobotToml} +
                           "[subsystems.operator]\nperiod_us = 20000\n");
  auto& op = sim.add<BlockerOp>("operator");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(20ms);

  const ArmingBlocker kNone{};
  EXPECT_FALSE(op.arming.armed());
  EXPECT_EQ(op.arming.blocker(), kNone);

  // One-arg evaluate(false) records kOther/-1/-1 while disarmed.
  EXPECT_FALSE(op.arming.evaluate(false));
  EXPECT_EQ(op.arming.blocker(),
            (ArmingBlocker{ArmingInputKind::kOther, -1, -1}));

  // Two-arg overload records the exact kind, port, and index while disarmed.
  const ArmingBlocker axis{ArmingInputKind::kAxis, 0, 1};
  EXPECT_FALSE(op.arming.evaluate(false, axis));
  EXPECT_FALSE(op.arming.armed());
  EXPECT_EQ(op.arming.blocker(), axis);

  // Neutral evaluation arms immediately and clears the blocker.
  EXPECT_FALSE(op.arming.evaluate(true, {}));
  EXPECT_TRUE(op.arming.armed());
  EXPECT_EQ(op.arming.blocker(), kNone);

  // Once armed, non-neutral inputs may publish and never set a blocker.
  const ArmingBlocker btn{ArmingInputKind::kButton, 1, 3};
  EXPECT_TRUE(op.arming.evaluate(false, btn));
  EXPECT_TRUE(op.arming.armed());
  EXPECT_EQ(op.arming.blocker(), kNone);

  // Disarm clears the blocker until the next non-neutral evaluation.
  op.arming.disarm();
  EXPECT_FALSE(op.arming.armed());
  EXPECT_EQ(op.arming.blocker(), kNone);

  EXPECT_FALSE(op.arming.evaluate(false, btn));
  EXPECT_EQ(op.arming.blocker(), btn);

  // Neutral while disabled still clears blocker (even though it cannot arm).
  hw.set_driver_station(DsPacket(0));
  sim.step(20ms);
  EXPECT_FALSE(op.arming.evaluate(true, {}));
  EXPECT_FALSE(op.arming.armed());
  EXPECT_EQ(op.arming.blocker(), kNone);

  // Off-thread access throws std::logic_error, matching armed().
  bool off_thread_refused = false;
  std::thread worker{[&] {
    try {
      (void)op.arming.blocker();
    } catch (const std::logic_error&) {
      off_thread_refused = true;
    }
  }};
  worker.join();
  EXPECT_TRUE(off_thread_refused);
}

// The live-target gate at the devices flush (RULES.md 1): a tick drives only
// when one of the node's Targets returned a target from a get() made during
// that update(). Every node here owns a motor, a digital output and a PWM
// output and sets them in update(); the robot is enabled in teleop.
constexpr const char* kGateToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.gate.motors.m]
can_id = 1
[subsystems.gate.digital_outputs.led]
dio = 0
[subsystems.gate.pwm_outputs.servo]
channel = 0
)";

// The gate node's outputs as its last request carried them.
struct GateOutputs {
  hardware::Mode mode;
  bool led;
  std::optional<double> servo;  // nullopt: no pulse
};
GateOutputs Requested(const SimHardware& hw) {
  return {hw.motor_request("gate", "m").mode, hw.digital_output("gate", "led"),
          hw.pwm("gate", "servo")};
}
void ExpectNeutral(const SimHardware& hw) {
  const GateOutputs out = Requested(hw);
  EXPECT_EQ(out.mode, hardware::Mode::kNeutral);
  EXPECT_FALSE(out.led);
  EXPECT_EQ(out.servo, std::nullopt);
}
void ExpectDriving(const SimHardware& hw, double value) {
  const GateOutputs out = Requested(hw);
  EXPECT_EQ(out.mode, hardware::Mode::kDutyCycle);
  EXPECT_DOUBLE_EQ(hw.motor_request("gate", "m").demand, value);
  EXPECT_TRUE(out.led);
  EXPECT_EQ(out.servo, value);
}

std::uint64_t GateRequests(const Sim& sim) {
  return detail::SimAccess::message_count(sim, "/hw/request/gate",
                                          sizeof(hardware::Packet));
}

// Every output from one value: what a node drives from its target.
struct GateDevices {
  explicit GateDevices(Node& n)
      : motor{n, "m"}, led{n, "led"}, servo{n, "servo"} {}
  void Drive(double value) {
    motor.set_duty_cycle(value);
    led.set(true);
    servo.set(value);
  }
  Motor motor;
  DigitalOutput led;
  PwmOutput servo;
};

// A joystick-direct node: it reads the Driver Station and has no Target.
struct StickDirect {
  explicit StickDirect(Node& n)
      : ds{n}, motor{n, "m"}, led{n, "led"}, servo{n, "servo"} {}
  void update() {
    const Joystick stick = ds.joystick(0);
    motor.set_voltage(12.0 * stick.axis(0));
    led.set(stick.button(1));
    servo.set(stick.axis(0));
  }
  DriverStation ds;
  Motor motor;
  DigitalOutput led;
  PwmOutput servo;
};

// REQ-SAFE-41
TEST(TargetGate, OutputsSetWithoutATargetAreSentNeutral) {
  auto sim = Sim::FromToml(kGateToml);
  sim.add<StickDirect>("gate");
  SimHardware hw{sim};
  auto held = DsPacket(kTeleop);
  held.joysticks[0].connected = true;
  held.joysticks[0].axis_count = 1;
  held.joysticks[0].axes = {0.5f};
  held.joysticks[0].button_count = 1;
  held.joysticks[0].buttons = 1;
  hw.set_driver_station(held);
  ::testing::internal::CaptureStderr();
  hw.enable();
  sim.step(20ms);
  ASSERT_TRUE(robot_enabled(sim.node("gate")));
  ExpectNeutral(hw);
  // The request still goes out every tick.
  const std::uint64_t sent = GateRequests(sim);
  sim.step(20ms);
  EXPECT_EQ(GateRequests(sim), sent + 4);
  ExpectNeutral(hw);

  // One line per enabled spell: this one, and the next after a disable.
  hw.enable(false);
  sim.step(20ms);
  hw.enable();
  sim.step(20ms);
  ExpectNeutral(hw);
  const std::string err = ::testing::internal::GetCapturedStderr();
  std::size_t lines = 0;
  for (std::size_t at = err.find("gate: "); at != std::string::npos;
       at = err.find("gate: ", at + 1)) {
    ++lines;
  }
  EXPECT_EQ(lines, 2u) << err;
}

// What a Target-driven node does: drive only from what get() returned. It
// has a second Target it never asks: any one of the node's Targets
// returning a target lets the tick drive.
struct Targeted {
  explicit Targeted(Node& n) : unasked{n}, target{n}, devices{n} {}
  void update() {
    if (const Goal* goal = target.get()) devices.Drive(goal->position_rot());
  }
  Target<Goal> unasked;
  Target<Goal> target;
  GateDevices devices;
};

// REQ-SAFE-41
TEST(TargetGate, ALiveTargetDrivesEveryOutputItsTickSet) {
  auto sim = Sim::FromToml(kGateToml);
  sim.add<Targeted>("gate");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(10ms);
  for (auto t = 0ms; t < 20ms; t += 5ms) {
    PublishTarget(sim, "gate", "teleop", Goal{0.5});
    sim.step(5ms);
  }
  ExpectDriving(hw, 0.5);
}

// Keeps driving from the last target it got, whatever get() says now.
struct Latching {
  explicit Latching(Node& n) : target{n}, devices{n} {}
  void update() {
    if (const Goal* goal = target.get()) latched = *goal;
    if (latched) devices.Drive(latched->position_rot());
  }
  Target<Goal> target;
  GateDevices devices;
  std::optional<Goal> latched;
};

// REQ-SAFE-41, REQ-SAFE-07
TEST(TargetGate, ATickWithoutALiveTargetIsNeutralWhateverUpdateSet) {
  enum class Loss { kReleased, kStale, kEarlierGeneration };
  for (const Loss loss :
       {Loss::kReleased, Loss::kStale, Loss::kEarlierGeneration}) {
    SCOPED_TRACE(static_cast<int>(loss));
    auto sim = Sim::FromToml(kGateToml);
    auto& gate = sim.add<Latching>("gate");
    SimHardware hw{sim};
    hw.enable();
    hw.set_driver_station(DsPacket(kTeleop));
    sim.step(10ms);
    for (auto t = 0ms; t < 20ms; t += 5ms) {
      PublishTarget(sim, "gate", "teleop", Goal{0.5});
      sim.step(5ms);
    }
    ExpectDriving(hw, 0.5);
    switch (loss) {
      case Loss::kReleased:
        ReleaseTarget<Goal>(sim, "gate", "teleop");
        sim.step(5ms);  // the next tick
        break;
      case Loss::kStale:
        // The last publication is 5 ms old: at 95 ms it still drives, and
        // the first tick at an age of command_timeout_us does not.
        sim.step(90ms);
        ExpectDriving(hw, 0.5);
        sim.step(5ms);
        break;
      case Loss::kEarlierGeneration: {
        const std::uint64_t before = DriverStationGeneration(sim);
        hw.set_driver_station(DsPacket(kAuto));
        sim.step(10ms);
        ASSERT_NE(DriverStationGeneration(sim), before);
        PublishTarget(sim, "gate", "auto", Goal{0.5}, before);
        sim.step(5ms);  // the drain that takes it
        break;
      }
    }
    ASSERT_TRUE(gate.latched.has_value());
    EXPECT_TRUE(robot_enabled(sim.node("gate")));
    ExpectNeutral(hw);
  }
}

// Asks its Target only where the test says: from every(), or in update() on
// some ticks; it drives every tick from what was seen last.
struct Asking {
  explicit Asking(Node& n) : target{n}, devices{n} {
    n.every(5ms, [this] {
      if (ask_in_every && target.get() != nullptr) seen_in_every = true;
    });
  }
  void update() {
    asked = ask_in_update && (tick++ % 2 == 0);
    if (asked && target.get() != nullptr) seen = true;
    if (seen || seen_in_every) devices.Drive(0.5);
  }
  Target<Goal> target;
  GateDevices devices;
  bool ask_in_every = false;
  bool ask_in_update = false;
  bool seen = false;
  bool seen_in_every = false;
  bool asked = false;
  int tick = 0;
};

// REQ-SAFE-41
TEST(TargetGate, OnlyAGetInsideThisUpdateCounts) {
  auto sim = Sim::FromToml(kGateToml);
  auto& gate = sim.add<Asking>("gate");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(10ms);
  const auto hold = [&](std::chrono::milliseconds d) {
    for (auto t = 0ms; t < d; t += 5ms) {
      PublishTarget(sim, "gate", "teleop", Goal{0.5});
      sim.step(5ms);
    }
  };

  // A live get() in every() alone leaves every tick neutral.
  gate.ask_in_every = true;
  hold(20ms);
  ASSERT_TRUE(gate.seen_in_every);
  ExpectNeutral(hw);

  // Asked on alternate ticks: each tick drives exactly when it asked.
  gate.ask_in_every = false;
  gate.seen_in_every = false;
  gate.ask_in_update = true;
  hold(10ms);
  ASSERT_TRUE(gate.seen);
  for (int i = 0; i < 6; ++i) {
    SCOPED_TRACE(i);
    hold(5ms);
    const auto packet = sim.latest<hardware::Packet>("/hw/request/gate");
    ASSERT_TRUE(packet.has_value());
    hardware::Command command{};
    ASSERT_TRUE(hardware::Decode(packet->bytes(), command));
    EXPECT_EQ(command.motors[0].mode, gate.asked ? hardware::Mode::kDutyCycle
                                                 : hardware::Mode::kNeutral);
  }
}

// REQ-SAFE-41: source() alone (without get()) inside update() counts as a live
// target when a lane is selected, and holds outputs neutral when none is.
TEST(TargetGate, SourceAloneInsideUpdateCountsAsALiveTarget) {
  struct SourceOnly {
    explicit SourceOnly(Node& n) : node{n}, target{n}, devices{n} {}
    void update() {
      last_source = std::string{target.source()};
      devices.Drive(0.5);
    }
    Node& node;
    Target<Goal> target;
    GateDevices devices;
    std::string last_source;
  };
  auto sim = Sim::FromToml(kGateToml);
  auto& gate = sim.add<SourceOnly>("gate");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(10ms);
  ASSERT_EQ(gate.last_source, "");
  ExpectNeutral(hw);
  EXPECT_TRUE(detail::NodeAccess::outputs_held(gate.node));

  PublishTarget(sim, "gate", "teleop", Goal{0.5});
  sim.step(5ms);
  EXPECT_EQ(gate.last_source, "teleop");
  ExpectDriving(hw, 0.5);
  EXPECT_FALSE(detail::NodeAccess::outputs_held(gate.node));

  ReleaseTarget<Goal>(sim, "gate", "teleop");
  sim.step(5ms);
  EXPECT_EQ(gate.last_source, "");
  ExpectNeutral(hw);
  EXPECT_TRUE(detail::NodeAccess::outputs_held(gate.node));
}

// REQ-SAFE-41: a Target::get() made in the constructor or in a message
// callback does not count as a live target for update()'s flush, even when the
// callback's get() returns a live target.
TEST(TargetGate, GetInConstructorOrCallbackDoesNotCountForUpdate) {
  struct NonUpdateAsker {
    explicit NonUpdateAsker(Node& n)
        : node{n},
          target{n},
          devices{n},
          ping{n.subscribe<Small>("/test/ping", [this](const Small&) {
            if (target.get() != nullptr) seen_in_callback = true;
          })} {
      static_cast<void>(target.get());
      asked_in_ctor = true;
    }
    void update() {
      if (ask_in_update) static_cast<void>(target.get());
      devices.Drive(0.5);
    }
    Node& node;
    Target<Goal> target;
    GateDevices devices;
    Subscription<Small> ping;
    bool asked_in_ctor = false;
    bool seen_in_callback = false;
    bool ask_in_update = false;
  };
  auto sim = Sim::FromToml(kGateToml);
  auto& gate = sim.add<NonUpdateAsker>("gate");
  ASSERT_TRUE(gate.asked_in_ctor);
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(10ms);
  // Publish a fresh target so the next tick drains it into the Target's
  // subscription; update() itself does not ask.
  PublishTarget(sim, "gate", "teleop", Goal{0.5});
  sim.step(5ms);
  ExpectNeutral(hw);
  EXPECT_TRUE(detail::NodeAccess::outputs_held(gate.node));

  // Between ticks, wake the message callback while the drained target is live:
  // target.get() returns non-null in the callback, yet the next update() still
  // has no live target of its own and its outputs are held neutral.
  sim.step(1ms);
  sim.publish("/test/ping", Small{1.0f});
  sim.step(4ms);
  ASSERT_TRUE(gate.seen_in_callback);
  ExpectNeutral(hw);
  EXPECT_TRUE(detail::NodeAccess::outputs_held(gate.node));

  // Once update() itself asks, the same live target drives the tick.
  gate.ask_in_update = true;
  sim.step(5ms);
  ExpectDriving(hw, 0.5);
  EXPECT_FALSE(detail::NodeAccess::outputs_held(gate.node));
}

// Drives from a live target each tick until told to throw: that update()
// asks its Target, sets every output from the target, then throws. The
// next update() asks and sets only as `ask` and `set` say.
struct Throwing {
  explicit Throwing(Node& n) : target{n}, devices{n} {}
  void update() {
    ++updates;
    if (throw_now) {
      throw_now = false;
      if (target.get() != nullptr) devices.Drive(0.5);
      throw std::runtime_error{"gate: update() failed"};
    }
    const bool live = ask && target.get() != nullptr;
    if (set && (live || !ask)) devices.Drive(0.5);
  }
  Target<Goal> target;
  GateDevices devices;
  bool throw_now = false;
  bool ask = true;
  bool set = true;
  int updates = 0;
};

// An update() that throws after its Target returned a target and it set
// every output leaves neither to the next tick's flush: the next update()
// has an index of its own, so a tick that sets outputs without asking, or
// that asks but sets nothing, is neutral. Only a harness that keeps
// stepping after the throw (testing::Sim) reaches that tick.
// REQ-SAFE-41, REQ-SAFE-03
TEST(TargetGate, AThrownUpdateLeavesNothingToTheNextTick) {
  struct Case {
    const char* label;
    bool ask;
    bool set;
  };
  for (const auto& [label, ask, set] :
       {Case{"sets without asking", false, true},
        Case{"asks and sets nothing", true, false}}) {
    SCOPED_TRACE(label);
    auto sim = Sim::FromToml(kGateToml);
    auto& gate = sim.add<Throwing>("gate");
    SimHardware hw{sim};
    hw.enable();
    hw.set_driver_station(DsPacket(kTeleop));
    sim.step(10ms);
    for (auto t = 0ms; t < 20ms; t += 5ms) {
      PublishTarget(sim, "gate", "teleop", Goal{0.5});
      sim.step(5ms);
    }
    ExpectDriving(hw, 0.5);

    gate.throw_now = true;
    PublishTarget(sim, "gate", "teleop", Goal{0.5});
    EXPECT_THROW(sim.step(5ms), std::runtime_error);
    gate.ask = ask;
    gate.set = set;
    // Up to the next update(), wherever the throw left the Sim's clock.
    const int before = gate.updates;
    for (int i = 0; i < 4 && gate.updates == before; ++i) {
      PublishTarget(sim, "gate", "teleop", Goal{0.5});
      sim.step(5ms);
    }
    ASSERT_EQ(gate.updates, before + 1) << "one update() after the throw";
    // Applied, not requested: an output the request omits keeps its last
    // requested value in SimHardware's inspection view.
    EXPECT_EQ(hw.applied_motor("gate", "m").mode, hardware::Mode::kNeutral);
    EXPECT_FALSE(hw.applied_digital_output("gate", "led"));
    EXPECT_EQ(hw.applied_pwm("gate", "servo"), std::nullopt);
  }
}

// Sets every output each tick while `set`, from its target when get()
// returned one and from a constant when it did not.
struct Insisting {
  explicit Insisting(Node& n) : node{n}, target{n}, devices{n} {}
  void update() {
    const Goal* goal = target.get();
    if (set) devices.Drive(goal != nullptr ? goal->position_rot() : 0.25);
  }
  Node& node;
  Target<Goal> target;
  GateDevices devices;
  bool set = true;
};

// What Studio's system view shows of the gate (the registry row's
// kFlagOutputsHeld): held while the flush sends neutral what update() set
// with no live target, and cleared by a tick that drives, a tick that sets
// nothing, and a disable. A disabled robot holds nothing back.
// REQ-SAFE-41
TEST(TargetGate, TheNodeReportsOutputsHeldOnlyWhileTheFlushHoldsThem) {
  auto sim = Sim::FromToml(kGateToml);
  auto& gate = sim.add<Insisting>("gate");
  SimHardware hw{sim};
  hw.set_driver_station(DsPacket(kTeleop));
  const auto held = [&gate] {
    return detail::NodeAccess::outputs_held(gate.node);
  };
  sim.step(10ms);
  ASSERT_FALSE(robot_enabled(gate.node));
  ExpectNeutral(hw);
  EXPECT_FALSE(held());

  hw.enable();
  sim.step(10ms);
  ASSERT_TRUE(robot_enabled(gate.node));
  ExpectNeutral(hw);
  EXPECT_TRUE(held());

  PublishTarget(sim, "gate", "teleop", Goal{0.5});
  sim.step(5ms);
  ExpectDriving(hw, 0.5);
  EXPECT_FALSE(held());

  ReleaseTarget<Goal>(sim, "gate", "teleop");
  sim.step(5ms);
  ExpectNeutral(hw);
  EXPECT_TRUE(held());

  gate.set = false;
  sim.step(5ms);
  EXPECT_FALSE(held());
  gate.set = true;
  sim.step(5ms);
  EXPECT_TRUE(held());

  hw.enable(false);
  sim.step(20ms);
  ASSERT_FALSE(robot_enabled(gate.node));
  EXPECT_FALSE(held());
}

// A PWM output set to 0 is the 1.5 ms centre pulse, which moves a servo to
// centre: an actuation like any other. Set with no live target, the flush
// sends it as no pulse and the node reports outputs held.
// REQ-SAFE-41
TEST(TargetGate, ACentrePulseWithoutATargetIsHeld) {
  struct Centring {
    explicit Centring(Node& n) : node{n}, target{n}, servo{n, "servo"} {}
    void update() {
      if (target.get() == nullptr) servo.set(0.0);
    }
    Node& node;
    Target<Goal> target;
    PwmOutput servo;
  };
  auto sim = Sim::FromToml(kGateToml);
  auto& gate = sim.add<Centring>("gate");
  SimHardware hw{sim};
  hw.set_driver_station(DsPacket(kTeleop));
  hw.enable();
  sim.step(20ms);
  ASSERT_TRUE(robot_enabled(gate.node));
  EXPECT_EQ(hw.pwm("gate", "servo"), std::nullopt);
  EXPECT_EQ(hw.applied_pwm("gate", "servo"), std::nullopt);
  EXPECT_TRUE(detail::NodeAccess::outputs_held(gate.node));
}

// Whether a node with no live target reports outputs held and prints the
// stderr line depends on what its update() set: a digital output set true
// alone is held, with one line for the spell; setting nothing, or setting
// every output to its neutral, holds nothing back and prints nothing.
// REQ-SAFE-41
TEST(TargetGate, OnlyANonNeutralOutputSetWithoutATargetIsReportedHeld) {
  enum class Sets { kDigitalOnly, kNothing, kOnlyNeutral };
  struct Untargeted {
    explicit Untargeted(Node& n) : node{n}, devices{n} {}
    void update() {
      switch (sets) {
        case Sets::kDigitalOnly:
          devices.led.set(true);
          break;
        case Sets::kNothing:
          break;
        case Sets::kOnlyNeutral:
          devices.motor.stop();
          devices.led.set(false);
          devices.servo.stop();
          break;
      }
    }
    Node& node;
    GateDevices devices;
    Sets sets = Sets::kNothing;
  };
  struct Case {
    const char* label;
    Sets sets;
    bool held;
    std::size_t lines;
  };
  for (const auto& [label, sets, held, lines] :
       {Case{"digital output only", Sets::kDigitalOnly, true, 1},
        Case{"nothing", Sets::kNothing, false, 0},
        Case{"only neutral", Sets::kOnlyNeutral, false, 0}}) {
    SCOPED_TRACE(label);
    auto sim = Sim::FromToml(kGateToml);
    auto& gate = sim.add<Untargeted>("gate");
    gate.sets = sets;
    SimHardware hw{sim};
    hw.set_driver_station(DsPacket(kTeleop));
    ::testing::internal::CaptureStderr();
    hw.enable();
    sim.step(40ms);
    const std::string err = ::testing::internal::GetCapturedStderr();
    ASSERT_TRUE(robot_enabled(gate.node));
    EXPECT_FALSE(hw.applied_digital_output("gate", "led"));
    EXPECT_EQ(detail::NodeAccess::outputs_held(gate.node), held);
    std::size_t printed = 0;
    for (std::size_t at = err.find("gate: "); at != std::string::npos;
         at = err.find("gate: ", at + 1)) {
      ++printed;
    }
    EXPECT_EQ(printed, lines) << err;
  }
}

// A 0 A torque-current demand is a driving request, not neutral: in a tick
// with a live target it drives, and set without one it is held (sent
// neutral) and the node reports outputs held.
// REQ-SAFE-43, REQ-SAFE-41
TEST(TargetGate, AZeroTorqueDemandIsAnOutputTheGateHolds) {
  struct Holding {
    explicit Holding(Node& n) : node{n}, target{n}, motor{n, "m"} {}
    void update() {
      target.get();  // a live target lets this tick drive
      motor.set_torque_current(0.0);
    }
    Node& node;
    Target<Goal> target;
    Motor motor;
  };
  std::string toml{kGateToml};
  toml.insert(toml.find("can_id = 1\n") + 11,
              "foc = true\nmax_torque_current_a = 5\n");
  auto sim = Sim::FromToml(toml);
  auto& gate = sim.add<Holding>("gate");
  SimHardware hw{sim};
  hw.set_driver_station(DsPacket(kTeleop));
  hw.enable();
  sim.step(20ms);
  ASSERT_TRUE(robot_enabled(gate.node));
  EXPECT_EQ(hw.applied_motor("gate", "m").mode, hardware::Mode::kNeutral);
  EXPECT_TRUE(detail::NodeAccess::outputs_held(gate.node));

  PublishTarget(sim, "gate", "teleop", Goal{0.5});
  sim.step(5ms);
  EXPECT_EQ(hw.applied_motor("gate", "m").mode, hardware::Mode::kTorqueCurrent);
  EXPECT_EQ(hw.applied_motor("gate", "m").demand, 0.0);
  EXPECT_FALSE(detail::NodeAccess::outputs_held(gate.node));
}

TEST(TargetEnvelope, IsTheHeaderThenTheMessage) {
  EXPECT_EQ(detail::TargetEnvelopeBytes(24, 8), 40u);
  EXPECT_EQ(detail::TargetEnvelopeBytes(4, 4), 20u);
  EXPECT_EQ(detail::TargetEnvelopeBytes(1, 1), 17u);
  EXPECT_THROW(detail::TargetEnvelopeBytes(12, 8), std::invalid_argument);
  EXPECT_THROW(detail::TargetEnvelopeBytes(16, 16), std::invalid_argument);
  EXPECT_THROW(detail::TargetEnvelopeBytes(8, 3), std::invalid_argument);

  // The bytes EncodeTargetEnvelope writes are the struct's layout.
  TargetEnvelope<Small> envelope{};
  const Small message{1.5f};
  detail::EncodeTargetEnvelope(0x0102030405060708u, true, &message,
                               sizeof message, alignof(Small),
                               std::as_writable_bytes(std::span{&envelope, 1}));
  EXPECT_EQ(envelope.mode_since_us(), 0x0102030405060708u);
  EXPECT_EQ(envelope.active, 1);
  EXPECT_EQ(envelope.message.speed_rps(), 1.5f);
  const auto header = detail::DecodeTargetEnvelopeHeader(
      std::as_bytes(std::span{&envelope, 1}).data());
  EXPECT_EQ(header.mode_since_us, 0x0102030405060708u);
  EXPECT_TRUE(header.active);
}

// REQ-SAFE-31: a consumer that starts (or restarts) after a target was
// published never drives on it, though that target stays active, younger than
// command_timeout_us and stamped with the consumer's own generation: a
// subscription delivers only what is published after it attached.
TEST(Target, AConsumerStartedAfterATargetWasPublishedNeverDrivesOnIt) {
  // The generation SimHardware stamps on its first teleop packet, from a run
  // of the same setup: the target below carries it before anyone attached.
  const std::uint64_t generation = [] {
    auto sim = Sim::FromToml(kRobotToml);
    sim.add<ActuatingConsumer>("lift");
    SimHardware hw{sim};
    hw.enable();
    hw.set_driver_station(DsPacket(kTeleop));
    sim.step(10ms);
    return DriverStationGeneration(sim);
  }();
  ASSERT_NE(generation, 0U);

  auto sim = Sim::FromToml(kRobotToml);
  const Time published = sim.now();
  PublishTarget(sim, "lift", "teleop", Goal{0.5}, generation);
  auto& lift = sim.add<ActuatingConsumer>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(10ms);
  ASSERT_EQ(DriverStationGeneration(sim), generation);
  ASSERT_TRUE(robot_enabled(sim.node("lift")));
  // Every tick while the target is young enough for Target::get.
  for (; sim.now() - published < 95ms; sim.step(5ms)) {
    EXPECT_EQ(hw.applied_motor("lift", "m").mode, hardware::Mode::kNeutral)
        << "target " << (sim.now() - published).count() / 1'000'000
        << " ms old, update " << lift.updates;
  }
  // The same envelope, published once the consumer has attached, drives it.
  PublishTarget(sim, "lift", "teleop", Goal{0.5}, generation);
  sim.step(5ms);
  EXPECT_EQ(hw.applied_motor("lift", "m").mode, hardware::Mode::kDutyCycle);
}

// REQ-SAFE-31: when /hw/state (enabled) and /hw/state/driver_station
// (kEnabled | kTeleop, stick deflected) are already published before an
// actuator node attaches, the newly attached node never observes
// robot_enabled(), never observes the pre-existing Driver Station packet, and
// never drives on the pre-existing frames -- even if a fresh post-attach target
// arrives -- until fresh post-attach /hw/state and /hw/state/driver_station
// frames arrive.
TEST(Target,
     ActuatorAttachedAfterPreexistingHardwareAndDsNeverDrivesUntilFreshFrames) {
  struct PreexistingActuator {
    explicit PreexistingActuator(Node& n)
        : node{n}, target{n}, ds{n}, motor{n, "m"} {}
    void update() {
      ++updates;
      if (robot_enabled(node)) ++enabled_ticks;
      if (ds.connected()) {
        ++ds_connected_ticks;
        const double axis = std::abs(ds.joystick(0).axis(0));
        if (axis > max_axis_seen) max_axis_seen = axis;
        if (ds.joystick(0).button(1)) saw_button_held = true;
      }
      if (const auto* goal = target.get()) {
        ++target_ticks;
        motor.set_duty_cycle(goal->position_rot());
      }
    }
    Node& node;
    Target<Goal> target;
    DriverStation ds;
    Motor motor;
    int updates = 0;
    int enabled_ticks = 0;
    int ds_connected_ticks = 0;
    int target_ticks = 0;
    double max_axis_seen = 0.0;
    bool saw_button_held = false;
  };

  auto sim = Sim::FromToml(kRobotToml);
  SimHardware hw{sim};
  hw.enable();
  auto held_ds = DsPacket(kTeleop);
  held_ds.joysticks[0].connected = true;
  held_ds.joysticks[0].axis_count = 1;
  held_ds.joysticks[0].axes[0] = 0.8f;
  held_ds.joysticks[0].button_count = 1;
  held_ds.joysticks[0].buttons = 1u;
  hw.set_driver_station(held_ds);
  sim.step(10ms);

  ASSERT_TRUE(sim.latest<hardware::Packet>(hardware::kStateTopic).has_value());
  ASSERT_TRUE(
      sim.latest<hardware::Packet>(hardware::kDriverStationTopic).has_value());
  const std::uint64_t generation = DriverStationGeneration(sim);
  ASSERT_NE(generation, 0u);
  PublishTarget(sim, "lift", "teleop", Goal{0.25}, generation);

  // Hold back post-attach /hw/state and /hw/state/driver_station so all
  // pre-existing frames remain fresh (< 100 ms command_timeout_us) while the
  // newly attached actuator runs its first ticks.
  hw.stop_driver_station();
  hw.lose_states(4);
  auto& lift = sim.add<PreexistingActuator>("lift");
  EXPECT_FALSE(robot_enabled(lift.node));
  EXPECT_FALSE(lift.ds.connected());

  // Two ticks with no post-attach frames at all.
  sim.step(10ms);
  EXPECT_EQ(lift.updates, 2);
  EXPECT_EQ(lift.enabled_ticks, 0);
  EXPECT_EQ(lift.ds_connected_ticks, 0);
  EXPECT_EQ(lift.target_ticks, 0);
  EXPECT_DOUBLE_EQ(lift.max_axis_seen, 0.0);
  EXPECT_FALSE(lift.saw_button_held);
  EXPECT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("lift", "m").mode, hardware::Mode::kNeutral);
  EXPECT_EQ(detail::SimAccess::message_count(sim, "/hw/request/lift",
                                             sizeof(hardware::Packet)),
            0u);

  // Even a fresh post-attach target cannot drive while no post-attach
  // /hw/state or /hw/state/driver_station has arrived.
  PublishTarget(sim, "lift", "teleop", Goal{0.5}, generation);
  sim.step(10ms);
  EXPECT_EQ(lift.updates, 4);
  EXPECT_EQ(lift.enabled_ticks, 0);
  EXPECT_EQ(lift.ds_connected_ticks, 0);
  EXPECT_EQ(lift.target_ticks, 0);
  EXPECT_FALSE(robot_enabled(lift.node));
  EXPECT_FALSE(lift.ds.connected());
  EXPECT_EQ(hw.applied_motor("lift", "m").mode, hardware::Mode::kNeutral);
  EXPECT_EQ(detail::SimAccess::message_count(sim, "/hw/request/lift",
                                             sizeof(hardware::Packet)),
            0u);

  // Fresh post-attach /hw/state alone makes robot_enabled() true, yet the
  // pre-existing /hw/state/driver_station (still < 100 ms old) is never
  // delivered, so the actuator stays neutral.
  sim.step(10ms);
  EXPECT_TRUE(robot_enabled(lift.node));
  EXPECT_GT(lift.enabled_ticks, 0);
  EXPECT_EQ(lift.ds_connected_ticks, 0);
  EXPECT_FALSE(lift.ds.connected());
  EXPECT_DOUBLE_EQ(lift.max_axis_seen, 0.0);
  EXPECT_FALSE(lift.saw_button_held);
  EXPECT_EQ(lift.target_ticks, 0);
  EXPECT_EQ(hw.applied_motor("lift", "m").mode, hardware::Mode::kNeutral);

  // Once a fresh post-attach /hw/state/driver_station arrives (same
  // generation), the actuator sees it and drives on the post-attach target.
  hw.set_driver_station(held_ds);
  sim.step(10ms);
  EXPECT_EQ(DriverStationGeneration(sim), generation);
  EXPECT_TRUE(robot_enabled(lift.node));
  EXPECT_TRUE(lift.ds.connected());
  EXPECT_GT(lift.ds_connected_ticks, 0);
  EXPECT_NEAR(lift.max_axis_seen, 0.8, 1e-6);
  EXPECT_TRUE(lift.saw_button_held);
  EXPECT_GT(lift.target_ticks, 0);
  EXPECT_EQ(hw.applied_motor("lift", "m").mode, hardware::Mode::kDutyCycle);
  EXPECT_DOUBLE_EQ(hw.applied_motor("lift", "m").demand, 0.5);
}

// REQ-CONTRACT-13: TargetEnvelopeBytes rejects sizes that would wrap size_t or
// exceed uint32_t::max() after adding the 16-byte envelope header.
TEST(Target, TargetEnvelopeBytesRejectsOverflowAndUint32Truncation) {
  constexpr std::size_t kSizeWrap =
      std::numeric_limits<std::size_t>::max() - 7;  // divisible by 8; +16 -> 8
  constexpr std::size_t kUint32Wrap =
      std::numeric_limits<std::uint32_t>::max() - 7;  // +16 > UINT32_MAX
  EXPECT_THROW((void)detail::TargetEnvelopeBytes(kSizeWrap, 8),
               std::invalid_argument);
  EXPECT_THROW((void)detail::TargetEnvelopeBytes(kUint32Wrap, 8),
               std::invalid_argument);
}

// REQ-SAFE-07: opening a Target after start() fails atomically without leaking
// lane subscriptions onto the node.
TEST(Target, LateOpenTargetFailsAtomicallyWithoutLeakingSubscriptions) {
  struct Empty {
    explicit Empty(Node&) {}
  };
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<Empty>("lift");
  Node& node = sim.node("lift");
  EXPECT_THROW((void)Target<Goal>(node), std::logic_error);
  EXPECT_TRUE(detail::NodeAccess::optional_topics(node).empty());
}

// REQ-SAFE-07, REQ-SAFE-11, REQ-SAFE-13: Target::get() refuses cross-boot
// actuation when State(B2, kConfigured|kEnabled) arrives before DS(B2) while
// DS(B1) and an OperatorArming producer's held-stick target remain fresh.
// Once DS(B2) arrives, OperatorArming disarms until neutral, then drives on B2.
// A zero ds.boot_id (send_joystick) still selects with nonzero hw.boot_id.
TEST(Target, TargetGetRefusesCrossBootStateAndDriverStation) {
  const auto make_ds = [](bool held) {
    auto data = DsPacket(kTeleop);
    data.joysticks[0].connected = true;
    data.joysticks[0].button_count = 1;
    data.joysticks[0].buttons = held ? 1u : 0u;
    return data;
  };

  auto sim = Sim::FromToml(std::string{kRobotToml} +
                           "[subsystems.operator]\nperiod_us = 20000\n");
  auto& op = sim.add<Operator>("operator");
  auto& lift = sim.add<ActuatingConsumer>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(make_ds(false));
  sim.step(60ms);
  hw.set_driver_station(make_ds(true));
  sim.step(40ms);
  ASSERT_TRUE(op.arming.armed());
  ASSERT_NE(lift.target.get(), nullptr);
  ASSERT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kDutyCycle);

  const auto state1_pkt = sim.latest<hardware::Packet>(hardware::kStateTopic);
  ASSERT_TRUE(state1_pkt.has_value());
  hardware::State state1{};
  ASSERT_TRUE(hardware::Decode(state1_pkt->bytes(), state1));
  ASSERT_NE(state1.boot_id, 0u);

  // Gateway reboots to B2 and publishes State(B2, kConfigured|kEnabled) while
  // DS(B2) is withheld and DS(B1) stays fresh (< 100 ms command_timeout_us).
  hw.stop_driver_station();
  hw.reboot();
  sim.step(20ms);

  const auto state2_pkt = sim.latest<hardware::Packet>(hardware::kStateTopic);
  ASSERT_TRUE(state2_pkt.has_value());
  hardware::State state2{};
  ASSERT_TRUE(hardware::Decode(state2_pkt->bytes(), state2));
  ASSERT_NE(state2.boot_id, state1.boot_id);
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
  EXPECT_EQ(req.boot_id, state2.boot_id);
  ASSERT_GE(req.count, 1u);
  EXPECT_EQ(req.motors[0].mode, hardware::Mode::kNeutral);

  // Deliver DS(B2) with button still held: OperatorArming disarms until
  // neutral, then drives on B2.
  hw.set_driver_station(make_ds(true));
  sim.step(40ms);
  EXPECT_FALSE(op.arming.armed());
  EXPECT_EQ(lift.target.get(), nullptr);
  EXPECT_EQ(hw.motor_request("lift", "m").mode, hardware::Mode::kNeutral);

  hw.set_driver_station(make_ds(false));
  sim.step(40ms);
  EXPECT_TRUE(op.arming.armed());
  hw.set_driver_station(make_ds(true));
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
    const auto hw2_state_pkt =
        sim2.latest<hardware::Packet>(hardware::kStateTopic);
    ASSERT_TRUE(hw2_state_pkt.has_value());
    hardware::State hw2_state{};
    ASSERT_TRUE(hardware::Decode(hw2_state_pkt->bytes(), hw2_state));
    ASSERT_NE(hw2_state.boot_id, 0u);

    ds::ModeTracker tracker;
    auto zero_boot_ds = DsPacket(kTeleop);
    zero_boot_ds.boot_id = 0;
    zero_boot_ds.sample_time_us = 10000;
    tracker.Stamp(zero_boot_ds);
    hardware::Packet packet{};
    packet.size =
        static_cast<std::uint32_t>(ds::Encode(zero_boot_ds, packet.data));
    sim2.publish(hardware::kDriverStationTopic, packet);
    PublishTarget(sim2, "lift", "teleop", Goal{0.5},
                  zero_boot_ds.mode_since_us);
    sim2.step(5ms);
    const Goal* selected = consumer.target.get();
    ASSERT_NE(selected, nullptr);
    EXPECT_DOUBLE_EQ(selected->position_rot(), 0.5);
    EXPECT_EQ(hw2.motor_request("lift", "m").mode, hardware::Mode::kDutyCycle);
  }
}

// Device handle construction refuses off-loop-thread calls and refuses
// registering new devices after NodeAccess::start().
TEST(Target, DeviceHandlesRefuseOffLoopThreadAndPostStart) {
  constexpr const char* kDeviceGuardToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mech.motors.a]
can_id = 1
[subsystems.mech.motors.b]
can_id = 2
[subsystems.mech.digital_outputs.led]
dio = 0
[subsystems.mech.pwm_outputs.servo]
channel = 0
[subsystems.mech.digital_inputs.beam]
dio = 1
)";
  struct LateOpener {
    explicit LateOpener(Node& n) : node{n}, a{n, "a"} {
      AllowUntargetedOutputs(n);
    }
    void update() {
      if (!probe_post_start) return;
      probe_post_start = false;
      const auto expect_refused = [](const auto& fn) {
        try {
          fn();
          return false;
        } catch (const std::logic_error&) {
          return true;
        }
      };
      motor_b_refused = expect_refused([&] { (void)Motor(node, "b"); });
      dout_refused = expect_refused([&] { (void)DigitalOutput(node, "led"); });
      pwm_refused = expect_refused([&] { (void)PwmOutput(node, "servo"); });
      din_refused = expect_refused([&] { (void)DigitalInput(node, "beam"); });
    }
    Node& node;
    Motor a;
    bool probe_post_start = false;
    bool motor_b_refused = false;
    bool dout_refused = false;
    bool pwm_refused = false;
    bool din_refused = false;
  };

  auto sim = Sim::FromToml(kDeviceGuardToml);
  auto& mech = sim.add<LateOpener>("mech");
  mech.probe_post_start = true;
  sim.step(5ms);
  EXPECT_TRUE(mech.motor_b_refused);
  EXPECT_TRUE(mech.dout_refused);
  EXPECT_TRUE(mech.pwm_refused);
  EXPECT_TRUE(mech.din_refused);

  // Off-loop-thread construction refuses both existing and new handles.
  bool off_motor_a = false;
  bool off_motor_b = false;
  bool off_dout = false;
  bool off_pwm = false;
  bool off_din = false;
  std::thread worker{[&] {
    const auto refused = [](const auto& fn) {
      try {
        fn();
        return false;
      } catch (const std::logic_error&) {
        return true;
      }
    };
    off_motor_a = refused([&] { (void)Motor(mech.node, "a"); });
    off_motor_b = refused([&] { (void)Motor(mech.node, "b"); });
    off_dout = refused([&] { (void)DigitalOutput(mech.node, "led"); });
    off_pwm = refused([&] { (void)PwmOutput(mech.node, "servo"); });
    off_din = refused([&] { (void)DigitalInput(mech.node, "beam"); });
  }};
  worker.join();
  EXPECT_TRUE(off_motor_a);
  EXPECT_TRUE(off_motor_b);
  EXPECT_TRUE(off_dout);
  EXPECT_TRUE(off_pwm);
  EXPECT_TRUE(off_din);

  // Post-start input construction on a node without HardwareLink fails without
  // lazily attaching HardwareLink.
  struct Empty {
    explicit Empty(Node&) {}
  };
  auto sim_empty = Sim::FromToml(kDeviceGuardToml);
  sim_empty.add<Empty>("mech");
  Node& empty_node = sim_empty.node("mech");
  EXPECT_THROW((void)DigitalInput(empty_node, "beam"), std::logic_error);
  EXPECT_EQ(
      detail::NodeAccess::find_extension(empty_node, typeid(HardwareLink)),
      nullptr);
}

// REQ-CONTRACT-14: invalid-index TargetAccess lookups
// fail cleanly without lazily attaching Targets, and target_sources /
// target_bytes refuse off-loop-thread calls.
TEST(Target, InvalidTargetLookupsDoNotAttachExtensionAndRefuseOffLoopThread) {
  struct Empty {
    explicit Empty(Node&) {}
  };
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<Empty>("lift");
  Node& empty = sim.node("lift");
  std::int32_t source = -1;
  EXPECT_THROW((void)detail::TargetAccess::target_get(empty, 0, source),
               std::out_of_range);
  EXPECT_THROW((void)detail::TargetAccess::target_sources(empty, 0),
               std::out_of_range);
  EXPECT_THROW((void)detail::TargetAccess::target_bytes(empty, 0),
               std::out_of_range);
  EXPECT_THROW((void)detail::TargetAccess::lane_release(empty, 0),
               std::out_of_range);
  EXPECT_THROW((void)detail::TargetAccess::arming_armed(empty, 0),
               std::out_of_range);

  auto sim2 = Sim::FromToml(kRobotToml);
  sim2.add<Consumer<Goal>>("lift");
  Node& node = sim2.node("lift");
  bool sources_refused = false;
  bool bytes_refused = false;
  std::thread worker{[&] {
    try {
      (void)detail::TargetAccess::target_sources(node, 0);
    } catch (const std::logic_error&) {
      sources_refused = true;
    }
    try {
      (void)detail::TargetAccess::target_bytes(node, 0);
    } catch (const std::logic_error&) {
      bytes_refused = true;
    }
  }};
  worker.join();
  EXPECT_TRUE(sources_refused);
  EXPECT_TRUE(bytes_refused);

  // Post-start and off-loop-thread OperatorArming and TargetLane construction
  // must fail closed without mutating node state or attaching Targets (even
  // when DriverStationLink is already attached).
  struct DsHolder {
    explicit DsHolder(Node& n) : ds{n} {}
    DriverStation ds;
  };
  auto sim_ds = Sim::FromToml(std::string{kRobotToml} +
                              "[subsystems.op]\nperiod_us = 20000\n");
  sim_ds.add<DsHolder>("op");
  Node& ds_node = sim_ds.node("op");
  EXPECT_THROW((void)OperatorArming(ds_node), std::logic_error);
  EXPECT_THROW((void)TargetLane<Goal>(ds_node, "lift", "auto"),
               std::logic_error);
  EXPECT_THROW((void)detail::TargetAccess::arming_armed(ds_node, 0),
               std::out_of_range);
  EXPECT_THROW((void)detail::TargetAccess::lane_release(ds_node, 0),
               std::out_of_range);

  bool off_arming_refused = false;
  bool off_lane_refused = false;
  std::thread off_worker{[&] {
    try {
      (void)OperatorArming(ds_node);
    } catch (const std::logic_error&) {
      off_arming_refused = true;
    }
    try {
      (void)TargetLane<Goal>(ds_node, "lift", "auto");
    } catch (const std::logic_error&) {
      off_lane_refused = true;
    }
  }};
  off_worker.join();
  EXPECT_TRUE(off_arming_refused);
  EXPECT_TRUE(off_lane_refused);
  EXPECT_THROW((void)detail::TargetAccess::arming_armed(ds_node, 0),
               std::out_of_range);
  EXPECT_THROW((void)detail::TargetAccess::lane_release(ds_node, 0),
               std::out_of_range);
}

}  // namespace
}  // namespace talos
