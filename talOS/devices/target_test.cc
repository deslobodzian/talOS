#include "talOS/devices/target.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <typeinfo>
#include <vector>

#include "talOS/devices/devices.h"
#include "talOS/devices/target_test_support.h"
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
namespace ds = driver_station;
using target_test_support::ActuatingConsumer;
using target_test_support::ButtonDs;
using target_test_support::Consumer;
using target_test_support::EmptyNode;
using target_test_support::Goal;
using target_test_support::kAuto;
using target_test_support::kNanosPerMs;
using target_test_support::kPeriodUs;
using target_test_support::kRemapToml;
using target_test_support::kRobotToml;
using target_test_support::kTeleop;
using target_test_support::kTestMode;
using target_test_support::LatestDs;
using target_test_support::LatestState;
using target_test_support::PublishDs;
using target_test_support::PublishState;
using target_test_support::Small;
using target_test_support::StartTeleop;
using target_test_support::TargetTest;
using target_test_support::ThrowsLogicError;
using target_test_support::ThrowsLogicErrorOffThread;
using testing::DriverStationGeneration;
using testing::DsPacket;
using testing::LatestTarget;
using testing::PublishTarget;
using testing::ReleaseTarget;
using testing::Sim;
using testing::SimHardware;

// A double-aligned message and a 4-byte one, so both alignments run
// (target_test_message.fbs).
static_assert(sizeof(TargetEnvelope<Goal>) == 24);
static_assert(sizeof(TargetEnvelope<Small>) == 20);
// Neither handle exists without its node: get() and send() always have one.
static_assert(!std::is_default_constructible_v<Target<Goal>>);
static_assert(!std::is_default_constructible_v<TargetLane<Goal>>);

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

TEST(Target,
     PausedProducerExpiresToNeutralWhileConsumerAndHardwareKeepRunning) {
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<PausableProducer>("wrist");
  sim.add<ActuatingConsumer>("lift");
  SimHardware hw{sim};
  StartTeleop(sim, hw, 20ms);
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
  StartTeleop(sim, hw, 20ms);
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
  StartTeleop(sim, hw, 12ms);  // off the tick grid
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
  StartTeleop(sim, hw);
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
  StartTeleop(sim, *hw);

  const std::uint64_t gen = DriverStationGeneration(sim);
  ASSERT_NE(gen, 0u);
  PublishTarget(sim, "lift", "teleop", Goal{1.0}, gen);
  sim.step(5ms);
  ASSERT_TRUE(robot_enabled(node));
  ASSERT_TRUE(lift.ds.teleop());
  ASSERT_TRUE(lift.seen.has_value());
  ASSERT_DOUBLE_EQ(lift.seen->position_rot(), 1.0);

  auto ds_data_opt = LatestDs(sim);
  ASSERT_TRUE(ds_data_opt.has_value());
  ds::DriverStationData ds_data = *ds_data_opt;
  ASSERT_EQ(ds_data.mode_since_us, gen);
  const auto publish_ds = [&] {
    ds_data.sample_time_us += kPeriodUs;
    PublishDs(sim, ds_data);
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
  const auto last_state = LatestState(sim);
  ASSERT_TRUE(last_state.has_value());
  const std::uint64_t config_id = last_state->config_id;
  hw.reset();
  constexpr std::uint64_t kManualBootId = 0x55;
  ds_data.boot_id = kManualBootId;
  const auto publish_state = [&](std::uint64_t sample_time_us,
                                 std::uint32_t flags) {
    hardware::State state{};
    state.config_id = config_id;
    state.boot_id = kManualBootId;
    state.sample_time_us = sample_time_us;
    state.flags = flags;
    PublishState(sim, state);
  };

  // Control: fresh kConfigured | kEnabled selects the target again.
  publish_state(1'000, hardware::kConfigured | hardware::kEnabled);
  publish_ds();
  PublishTarget(sim, "lift", "teleop", Goal{2.0}, gen);
  sim.step(5ms);
  ASSERT_TRUE(robot_enabled(node));
  ASSERT_TRUE(lift.ds.teleop());
  ASSERT_TRUE(lift.seen.has_value());
  ASSERT_DOUBLE_EQ(lift.seen->position_rot(), 2.0);

  // (b) kEnabled without kConfigured.
  publish_state(2'000, hardware::kEnabled);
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
  publish_state(3'000, hardware::kConfigured | hardware::kEnabled);
  publish_ds();
  PublishTarget(sim, "lift", "teleop", Goal{2.5}, gen);
  sim.step(5ms);
  ASSERT_TRUE(robot_enabled(node));
  ASSERT_TRUE(lift.seen.has_value());
  ASSERT_DOUBLE_EQ(lift.seen->position_rot(), 2.5);

  // (c) kConfigured | kEnabled | kHardwareFault.
  publish_state(4'000, hardware::kConfigured | hardware::kEnabled |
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

// REQ-SAFE-41: Target::get() and Target::source() must run on the
// node's loop thread so unsynchronized target/hardware state and the
// live-target flush gate cannot be raced from a worker thread.
TEST_F(TargetTest, TargetGetAndSourceRefuseOffLoopThread) {
  Hold("teleop", 1.0, 20ms);
  ASSERT_EQ(Seen(), 1.0);
  EXPECT_TRUE(ThrowsLogicErrorOffThread([&] { (void)lift.target.get(); }));
  EXPECT_TRUE(ThrowsLogicErrorOffThread([&] { (void)lift.target.source(); }));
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
  Mode(kTestMode);
  Hold("teleop", 1.0, 20ms);
  EXPECT_EQ(Seen(), std::nullopt);
}

TEST(TargetPolicy, SubsystemTargetsReplaceTheListedModes) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& wrist = sim.add<Consumer<Small>>("wrist");
  SimHardware hw{sim};
  StartTeleop(sim, hw);

  // Teleop is the wrist's own list; the robot's align and teleop lanes are
  // not even subscribed.
  PublishTarget(sim, "wrist", "teleop", Small{9.0f});
  sim.step(5ms);
  EXPECT_EQ(wrist.seen, std::nullopt);
  PublishTarget(sim, "wrist", "driver", Small{2.5f});
  sim.step(5ms);
  ASSERT_TRUE(wrist.seen.has_value());
  EXPECT_FLOAT_EQ(wrist.seen->speed_rps(), 2.5f);

  // Test mode opted in; autonomous kept the robot default.
  hw.set_driver_station(DsPacket(kTestMode));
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

TEST(TargetPolicy, RemapRedirectsOneLane) {
  auto sim = Sim::FromToml(kRemapToml);
  auto& lift = sim.add<Consumer<Goal>>("lift");
  SimHardware hw{sim};
  StartTeleop(sim, hw);

  PublishTarget(sim, "lift", "teleop", Goal{1.0});
  sim.step(5ms);
  EXPECT_EQ(lift.seen, std::nullopt);  // not the lift's teleop lane any more
  PublishTarget(sim, "left_lift", "teleop", Goal{2.0});
  sim.step(5ms);
  ASSERT_TRUE(lift.seen.has_value());
  EXPECT_EQ(lift.seen->position_rot(), 2.0);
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
  StartTeleop(sim, hw);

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
  StartTeleop(sim, hw, 20ms);

  auto envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  ASSERT_TRUE(envelope.has_value());
  EXPECT_EQ(envelope->active, 1);
  EXPECT_EQ(envelope->message.position_rot(), 0.75);
  ASSERT_TRUE(lift.seen.has_value());
  EXPECT_EQ(lift.seen->position_rot(), 0.75);

  producer.talking = false;
  sim.step(10ms);
  envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  ASSERT_TRUE(envelope.has_value());
  EXPECT_EQ(envelope->active, 0);
  EXPECT_EQ(envelope->message.position_rot(), 0.0);
  EXPECT_EQ(lift.seen, std::nullopt);
}

// REQ-SAFE-12: a lane stamps 0 while the Driver Station is disabled
TEST(TargetLane, StampsTheGenerationItsNodeDrained) {
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<Producer>("producer");
  auto& lift = sim.add<Consumer<Goal>>("lift");
  SimHardware hw{sim};
  StartTeleop(sim, hw, 20ms);
  const std::uint64_t first = DriverStationGeneration(sim);
  ASSERT_NE(first, 0u);
  auto envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  ASSERT_TRUE(envelope.has_value());
  EXPECT_EQ(envelope->mode_since_us(), first);

  // Disabled: the producer keeps sending, stamped 0.
  hw.set_driver_station(DsPacket(0));
  sim.step(20ms);
  envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  ASSERT_TRUE(envelope.has_value());
  EXPECT_EQ(envelope->mode_since_us(), 0u);
  EXPECT_EQ(lift.seen, std::nullopt);

  // Re-enabled: a new generation, which the producer picks up on its own.
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(20ms);
  const std::uint64_t second = DriverStationGeneration(sim);
  EXPECT_NE(second, first);
  envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  ASSERT_TRUE(envelope.has_value());
  EXPECT_EQ(envelope->mode_since_us(), second);
  ASSERT_TRUE(lift.seen.has_value());
  EXPECT_EQ(lift.seen->position_rot(), 0.75);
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
  StartTeleop(sim, hw, 20ms);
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

struct NoModeFlagsCase {
  const char* name;
  std::uint32_t flags;
};

class TargetLaneNoModeTest : public ::testing::TestWithParam<NoModeFlagsCase> {
};

// REQ-SAFE-12: a fresh, attached Driver Station that shows no mode (enabled
// but e-stopped, or enabled with no mode bit) stamps 0, though the packet
// itself carries a nonzero mode_since_us the lane could have copied
TEST_P(TargetLaneNoModeTest, StampsZeroWhileItsNodesDriverStationShowsNoMode) {
  const auto& param = GetParam();
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<Producer>("producer");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(param.flags));
  sim.step(20ms);
  const auto data = LatestDs(sim);
  ASSERT_TRUE(data.has_value());
  ASSERT_NE(data->mode_since_us, 0u);
  const auto envelope = LatestTarget<Goal>(sim, "lift", "teleop");
  ASSERT_TRUE(envelope.has_value());
  EXPECT_EQ(envelope->active, 1);
  EXPECT_EQ(envelope->mode_since_us(), 0u);
}

INSTANTIATE_TEST_SUITE_P(
    NoModeFlags, TargetLaneNoModeTest,
    ::testing::Values(NoModeFlagsCase{"EStoppedTeleop", kTeleop | ds::kEStop},
                      NoModeFlagsCase{"EnabledNoMode",
                                      std::uint32_t{ds::kEnabled}}),
    [](const ::testing::TestParamInfo<NoModeFlagsCase>& info) {
      return std::string{info.param.name};
    });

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
  StartTeleop(sim, hw, 50ms);
  // The lift is enabled in teleop, and align is its first lane, fresh and
  // active; but its producer never saw the mode it would be driving.
  const auto envelope = LatestTarget<Goal>(sim, "lift", "align");
  ASSERT_TRUE(envelope.has_value());
  EXPECT_EQ(envelope->active, 1);
  EXPECT_EQ(envelope->mode_since_us(), 0u);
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
  constexpr std::uint64_t kTestStampUs = 0x0102030405060708u;
  detail::EncodeTargetEnvelope(kTestStampUs, true, &message, sizeof message,
                               alignof(Small),
                               std::as_writable_bytes(std::span{&envelope, 1}));
  EXPECT_EQ(envelope.mode_since_us(), kTestStampUs);
  EXPECT_EQ(envelope.active, 1);
  EXPECT_EQ(envelope.message.speed_rps(), 1.5f);
  const auto header = detail::DecodeTargetEnvelopeHeader(
      std::as_bytes(std::span{&envelope, 1}).data());
  EXPECT_EQ(header.mode_since_us, kTestStampUs);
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
    StartTeleop(sim, hw);
    return DriverStationGeneration(sim);
  }();
  ASSERT_NE(generation, 0U);

  auto sim = Sim::FromToml(kRobotToml);
  const Time published = sim.now();
  PublishTarget(sim, "lift", "teleop", Goal{0.5}, generation);
  auto& lift = sim.add<ActuatingConsumer>("lift");
  SimHardware hw{sim};
  StartTeleop(sim, hw);
  ASSERT_EQ(DriverStationGeneration(sim), generation);
  ASSERT_TRUE(robot_enabled(sim.node("lift")));
  // Every tick while the target is young enough for Target::get.
  for (; sim.now() - published < 95ms; sim.step(5ms)) {
    EXPECT_EQ(hw.applied_motor("lift", "m").mode, hardware::Mode::kNeutral)
        << "target "
        << (sim.now() - published).count() /
               static_cast<std::int64_t>(kNanosPerMs)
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
  const auto held_ds = ButtonDs(kTeleop, true, 0.8f);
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
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<EmptyNode>("lift");
  Node& node = sim.node("lift");
  EXPECT_THROW((void)Target<Goal>(node), std::logic_error);
  EXPECT_TRUE(detail::NodeAccess::optional_topics(node).empty());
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
      motor_b_refused = ThrowsLogicError([&] { (void)Motor(node, "b"); });
      dout_refused =
          ThrowsLogicError([&] { (void)DigitalOutput(node, "led"); });
      pwm_refused = ThrowsLogicError([&] { (void)PwmOutput(node, "servo"); });
      din_refused = ThrowsLogicError([&] { (void)DigitalInput(node, "beam"); });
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
  EXPECT_TRUE(ThrowsLogicErrorOffThread([&] { (void)Motor(mech.node, "a"); }));
  EXPECT_TRUE(ThrowsLogicErrorOffThread([&] { (void)Motor(mech.node, "b"); }));
  EXPECT_TRUE(ThrowsLogicErrorOffThread(
      [&] { (void)DigitalOutput(mech.node, "led"); }));
  EXPECT_TRUE(
      ThrowsLogicErrorOffThread([&] { (void)PwmOutput(mech.node, "servo"); }));
  EXPECT_TRUE(ThrowsLogicErrorOffThread(
      [&] { (void)DigitalInput(mech.node, "beam"); }));

  // Post-start input construction on a node without HardwareLink fails without
  // lazily attaching HardwareLink.
  auto sim_empty = Sim::FromToml(kDeviceGuardToml);
  sim_empty.add<EmptyNode>("mech");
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
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<EmptyNode>("lift");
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
  EXPECT_TRUE(ThrowsLogicErrorOffThread(
      [&] { (void)detail::TargetAccess::target_sources(node, 0); }));
  EXPECT_TRUE(ThrowsLogicErrorOffThread(
      [&] { (void)detail::TargetAccess::target_bytes(node, 0); }));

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

  EXPECT_TRUE(
      ThrowsLogicErrorOffThread([&] { (void)OperatorArming(ds_node); }));
  EXPECT_TRUE(ThrowsLogicErrorOffThread(
      [&] { (void)TargetLane<Goal>(ds_node, "lift", "auto"); }));
  EXPECT_THROW((void)detail::TargetAccess::arming_armed(ds_node, 0),
               std::out_of_range);
  EXPECT_THROW((void)detail::TargetAccess::lane_release(ds_node, 0),
               std::out_of_range);
}

}  // namespace
}  // namespace talos
