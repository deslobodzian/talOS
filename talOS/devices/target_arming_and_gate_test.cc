#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/devices/devices.h"
#include "talOS/devices/target.h"
#include "talOS/devices/target_test_support.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/access.h"
#include "talOS/node/sim_access.h"
#include "talOS/node/testing.h"
#include "talOS/process/test_support.h"
#include "target_test/target_test_message_generated.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
namespace ds = driver_station;
using target_test_support::ButtonDs;
using target_test_support::Consumer;
using target_test_support::CountOccurrences;
using target_test_support::Goal;
using target_test_support::kAuto;
using target_test_support::kOperatorPeriodToml;
using target_test_support::kPeriodUs;
using target_test_support::kRobotToml;
using target_test_support::kTeleop;
using target_test_support::LatestDs;
using target_test_support::Operator;
using target_test_support::PublishDs;
using target_test_support::Small;
using target_test_support::StartTeleop;
using target_test_support::ThrowsLogicErrorOffThread;
using testing::DriverStationGeneration;
using testing::DsPacket;
using testing::LatestTarget;
using testing::PublishTarget;
using testing::ReleaseTarget;
using testing::Sim;
using testing::SimHardware;
using testing::ThrowsContaining;

struct DsBeforeLane {
  explicit DsBeforeLane(Node& n) : ds{n}, lane{n, "lift", "teleop"} {}
  DriverStation ds;
  TargetLane<Goal> lane;
};
struct LaneBeforeDs {
  explicit LaneBeforeDs(Node& n) : lane{n, "lift", "teleop"}, ds{n} {}
  TargetLane<Goal> lane;
  DriverStation ds;
};
struct RawPublish {
  explicit RawPublish(Node& n)
      : ds{n}, pub{n.publish<TargetEnvelope<Goal>>("/lift/target/teleop")} {}
  DriverStation ds;
  Publisher<TargetEnvelope<Goal>> pub;
};
struct RawBytePublish {
  static constexpr std::size_t kRawPayloadBytes = 64;
  explicit RawBytePublish(Node& n)
      : ds{n}, pub{n.publish_bytes("/lift/target/teleop", kRawPayloadBytes)} {}
  DriverStation ds;
  BytePublisher pub;
};
struct RemappedAutoToTeleop {
  explicit RemappedAutoToTeleop(Node& n) : ds{n}, lane{n, "lift", "auto"} {}
  DriverStation ds;
  TargetLane<Goal> lane;
};
struct RawDsSub {
  explicit RawDsSub(Node& n)
      : raw_ds{n.subscribe<hardware::Packet>(hardware::kDriverStationTopic)},
        lane{n, "lift", "teleop"} {}
  Subscription<hardware::Packet> raw_ds;
  TargetLane<Goal> lane;
};

struct UnarmedStartupCase {
  const char* name;
  bool use_remap_toml;
  std::function<void(Sim&)> add_fn;
};

class UnarmedOperatorStartupTest
    : public ::testing::TestWithParam<UnarmedStartupCase> {};

// REQ-SAFE-14: a node that explicitly reads DriverStation (or directly
// subscribes to /hw/state/driver_station) and publishes any target lane in the
// target subsystem's teleop policy without OperatorArming is refused at startup
// regardless of member init order, raw publish / publish_bytes, or TOML remap.
TEST_P(UnarmedOperatorStartupTest, RefusesUnarmedTeleopLaneAtStartup) {
  const auto& param = GetParam();
  std::string toml{kRobotToml};
  if (param.use_remap_toml) {
    toml += R"(
[subsystems.driver.remap]
"/lift/target/auto" = "/lift/target/teleop"
)";
  }
  auto sim = Sim::FromToml(toml);
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { param.add_fn(sim); },
      {"driver", "/lift/target/teleop", "OperatorArming", "REQ-SAFE-14"}));
}

INSTANTIATE_TEST_SUITE_P(
    StartupShapes, UnarmedOperatorStartupTest,
    ::testing::Values(
        UnarmedStartupCase{"DsBeforeLane", false,
                           [](Sim& s) { s.add<DsBeforeLane>("driver"); }},
        UnarmedStartupCase{"LaneBeforeDs", false,
                           [](Sim& s) { s.add<LaneBeforeDs>("driver"); }},
        UnarmedStartupCase{"RawPublish", false,
                           [](Sim& s) { s.add<RawPublish>("driver"); }},
        UnarmedStartupCase{"RawBytePublish", false,
                           [](Sim& s) { s.add<RawBytePublish>("driver"); }},
        UnarmedStartupCase{
            "RemappedAutoToTeleop", true,
            [](Sim& s) { s.add<RemappedAutoToTeleop>("driver"); }},
        UnarmedStartupCase{"RawDsSub", false,
                           [](Sim& s) { s.add<RawDsSub>("driver"); }}),
    [](const ::testing::TestParamInfo<UnarmedStartupCase>& info) {
      return std::string{info.param.name};
    });

// REQ-SAFE-14: a node that explicitly reads DriverStation and publishes an
// unarmed teleop lane is refused even alongside an armed lane or on lazy
// DriverStation / lane construction in update() (even across retries);
// autonomous-only lanes, internal-only DS coordinators (Target + TargetLane,
// like Superstructure), and armed teleop lanes succeed.
TEST(TargetLane, OperatorProducerTeleopLaneRequiresOperatorArming) {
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
      const std::string_view msg{e.what()};
      EXPECT_NE(msg.find("/wrist/target/driver"), std::string_view::npos)
          << msg;
      EXPECT_EQ(msg.find("/lift/target/teleop"), std::string_view::npos) << msg;
      EXPECT_NE(msg.find("OperatorArming"), std::string_view::npos) << msg;
    }
  }

  {
    SCOPED_TRACE("lazy DriverStation in update() throws on every retry");
    struct LazyDs {
      explicit LazyDs(Node& n) : node{n}, lane{n, "lift", "teleop"} {}
      void update() {
        for (int attempt = 0; attempt < 2; ++attempt) {
          if (ThrowsContaining<std::invalid_argument>(
                  [&] {
                    const DriverStation ds{node};
                    (void)ds.joystick(0).button(1);
                    ++succeeded;
                  },
                  {"OperatorArming"})) {
            ++refused;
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
        if (ThrowsContaining<std::invalid_argument>(
                [&] {
                  TargetLane<Goal> lane{node, "lift", "teleop"};
                  lane.send(Goal{1.0});
                  ++succeeded;
                },
                {"OperatorArming"})) {
          ++refused;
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
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { add(sim); },
        {"producer", expected_topic, "OperatorArming", "REQ-SAFE-14"}));
  };

  {
    SCOPED_TRACE("the moved lane is the one lift reads as teleop");
    auto sim = Sim::FromToml(toml);
    auto& lift = sim.add<Consumer<Goal>>("lift");
    SimHardware hw{sim};
    StartTeleop(sim, hw);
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

// The Operator driving the lift, its button held or not.
class OperatorArmingTest : public ::testing::Test {
 protected:
  OperatorArmingTest() { hw.enable(); }

  // A teleop (or `flags`) packet with joystick 0's button 1 held or not.
  void Packet(std::uint32_t flags, bool held) {
    hw.set_driver_station(ButtonDs(flags, held));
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

  Sim sim = Sim::FromToml(std::string{kRobotToml} + kOperatorPeriodToml);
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
  auto data = LatestDs(sim);
  ASSERT_TRUE(data.has_value());
  ASSERT_NE(data->mode_since_us, 0u);
  hw.stop_driver_station();
  hw.reboot();
  data->boot_id += 1;
  // The new boot's packets every 5 ms for `d`, with the button held or not.
  const auto publish = [&](bool held, std::chrono::milliseconds d) {
    for (auto t = 0ms; t < d; t += 5ms) {
      data->sample_time_us += kPeriodUs;
      data->joysticks[0].buttons = held ? 1u : 0u;
      PublishDs(sim, *data);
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
  auto data = LatestDs(sim);
  ASSERT_TRUE(data.has_value());
  ASSERT_NE(data->mode_since_us, 0u);
  hw.stop_driver_station();
  const auto publish = [&](std::uint32_t flags, bool held,
                           std::chrono::milliseconds d) {
    data->fms.flags = flags;
    data->joysticks[0].buttons = held ? 1u : 0u;
    for (auto t = 0ms; t < d; t += 5ms) {
      data->sample_time_us += kPeriodUs;
      PublishDs(sim, *data);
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
  auto sim = Sim::FromToml(std::string{kRobotToml} + kOperatorPeriodToml);
  auto& op = sim.add<TimedOp>("operator");
  SimHardware hw{sim};
  StartTeleop(sim, hw, 20ms);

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
  auto sim = Sim::FromToml(std::string{kRobotToml} + kOperatorPeriodToml);
  auto& op = sim.add<BlockerOp>("operator");
  SimHardware hw{sim};
  StartTeleop(sim, hw, 20ms);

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
  EXPECT_TRUE(ThrowsLogicErrorOffThread([&] { (void)op.arming.blocker(); }));
}

// The live-target gate at the devices flush (REQ-SAFE-01): a tick drives only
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
  static constexpr double kNominalBatteryV = 12.0;
  explicit StickDirect(Node& n)
      : ds{n}, motor{n, "m"}, led{n, "led"}, servo{n, "servo"} {}
  void update() {
    const Joystick stick = ds.joystick(0);
    motor.set_voltage(kNominalBatteryV * stick.axis(0));
    led.set(stick.button(1));
    servo.set(stick.axis(0));
  }
  DriverStation ds;
  Motor motor;
  DigitalOutput led;
  PwmOutput servo;
};

template <class NodeT>
struct GateRig {
  explicit GateRig(std::string_view toml = kGateToml, bool enable_now = true)
      : sim{Sim::FromToml(toml)}, gate{sim.add<NodeT>("gate")}, hw{sim} {
    hw.set_driver_station(DsPacket(kTeleop));
    if (enable_now) {
      hw.enable();
      sim.step(10ms);
    }
  }
  void Hold(std::chrono::milliseconds d, double value = 0.5) {
    for (auto t = 0ms; t < d; t += 5ms) {
      PublishTarget(sim, "gate", "teleop", Goal{value});
      sim.step(5ms);
    }
  }
  Sim sim;
  NodeT& gate;
  SimHardware hw;
};

// REQ-SAFE-41
TEST(TargetGate, OutputsSetWithoutATargetAreSentNeutral) {
  GateRig<StickDirect> rig{kGateToml, /*enable_now=*/false};
  rig.hw.set_driver_station(ButtonDs(kTeleop, true, 0.5f));
  ::testing::internal::CaptureStderr();
  rig.hw.enable();
  rig.sim.step(20ms);
  ASSERT_TRUE(robot_enabled(rig.sim.node("gate")));
  ExpectNeutral(rig.hw);
  // The request still goes out every tick.
  const std::uint64_t sent = GateRequests(rig.sim);
  rig.sim.step(20ms);
  EXPECT_EQ(GateRequests(rig.sim), sent + 4);
  ExpectNeutral(rig.hw);

  // One line per enabled spell: this one, and the next after a disable.
  rig.hw.enable(false);
  rig.sim.step(20ms);
  rig.hw.enable();
  rig.sim.step(20ms);
  ExpectNeutral(rig.hw);
  const std::string err = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(CountOccurrences(err, "gate: "), 2u) << err;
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
  GateRig<Targeted> rig;
  rig.Hold(20ms);
  ExpectDriving(rig.hw, 0.5);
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

enum class TargetLossKind { kReleased, kStale, kEarlierGeneration };

class TargetGateLossTest : public ::testing::TestWithParam<TargetLossKind> {};

// REQ-SAFE-41, REQ-SAFE-07
TEST_P(TargetGateLossTest, ATickWithoutALiveTargetIsNeutralWhateverUpdateSet) {
  const TargetLossKind loss = GetParam();
  GateRig<Latching> rig;
  rig.Hold(20ms);
  ExpectDriving(rig.hw, 0.5);
  switch (loss) {
    case TargetLossKind::kReleased:
      ReleaseTarget<Goal>(rig.sim, "gate", "teleop");
      rig.sim.step(5ms);  // the next tick
      break;
    case TargetLossKind::kStale:
      // The last publication is 5 ms old: at 95 ms it still drives, and
      // the first tick at an age of command_timeout_us does not.
      rig.sim.step(90ms);
      ExpectDriving(rig.hw, 0.5);
      rig.sim.step(5ms);
      break;
    case TargetLossKind::kEarlierGeneration: {
      const std::uint64_t before = DriverStationGeneration(rig.sim);
      rig.hw.set_driver_station(DsPacket(kAuto));
      rig.sim.step(10ms);
      ASSERT_NE(DriverStationGeneration(rig.sim), before);
      PublishTarget(rig.sim, "gate", "auto", Goal{0.5}, before);
      rig.sim.step(5ms);  // the drain that takes it
      break;
    }
  }
  ASSERT_TRUE(rig.gate.latched.has_value());
  EXPECT_TRUE(robot_enabled(rig.sim.node("gate")));
  ExpectNeutral(rig.hw);
}

INSTANTIATE_TEST_SUITE_P(
    LossKinds, TargetGateLossTest,
    ::testing::Values(TargetLossKind::kReleased, TargetLossKind::kStale,
                      TargetLossKind::kEarlierGeneration),
    [](const ::testing::TestParamInfo<TargetLossKind>& info) {
      switch (info.param) {
        case TargetLossKind::kReleased:
          return std::string{"Released"};
        case TargetLossKind::kStale:
          return std::string{"Stale"};
        case TargetLossKind::kEarlierGeneration:
          return std::string{"EarlierGeneration"};
      }
      return std::string{"Unknown"};
    });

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
  GateRig<Asking> rig;

  // A live get() in every() alone leaves every tick neutral.
  rig.gate.ask_in_every = true;
  rig.Hold(20ms);
  ASSERT_TRUE(rig.gate.seen_in_every);
  ExpectNeutral(rig.hw);

  // Asked on alternate ticks: each tick drives exactly when it asked.
  rig.gate.ask_in_every = false;
  rig.gate.seen_in_every = false;
  rig.gate.ask_in_update = true;
  rig.Hold(10ms);
  ASSERT_TRUE(rig.gate.seen);
  for (int i = 0; i < 6; ++i) {
    SCOPED_TRACE(i);
    rig.Hold(5ms);
    const auto packet = rig.sim.latest<hardware::Packet>("/hw/request/gate");
    ASSERT_TRUE(packet.has_value());
    hardware::Command command{};
    ASSERT_TRUE(hardware::Decode(packet->bytes(), command));
    EXPECT_EQ(command.motors[0].mode, rig.gate.asked
                                          ? hardware::Mode::kDutyCycle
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
  GateRig<SourceOnly> rig;
  ASSERT_EQ(rig.gate.last_source, "");
  ExpectNeutral(rig.hw);
  EXPECT_TRUE(detail::NodeAccess::outputs_held(rig.gate.node));

  PublishTarget(rig.sim, "gate", "teleop", Goal{0.5});
  rig.sim.step(5ms);
  EXPECT_EQ(rig.gate.last_source, "teleop");
  ExpectDriving(rig.hw, 0.5);
  EXPECT_FALSE(detail::NodeAccess::outputs_held(rig.gate.node));

  ReleaseTarget<Goal>(rig.sim, "gate", "teleop");
  rig.sim.step(5ms);
  EXPECT_EQ(rig.gate.last_source, "");
  ExpectNeutral(rig.hw);
  EXPECT_TRUE(detail::NodeAccess::outputs_held(rig.gate.node));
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
  GateRig<NonUpdateAsker> rig;
  ASSERT_TRUE(rig.gate.asked_in_ctor);
  // Publish a fresh target so the next tick drains it into the Target's
  // subscription; update() itself does not ask.
  PublishTarget(rig.sim, "gate", "teleop", Goal{0.5});
  rig.sim.step(5ms);
  ExpectNeutral(rig.hw);
  EXPECT_TRUE(detail::NodeAccess::outputs_held(rig.gate.node));

  // Between ticks, wake the message callback while the drained target is live:
  // target.get() returns non-null in the callback, yet the next update() still
  // has no live target of its own and its outputs are held neutral.
  rig.sim.step(1ms);
  rig.sim.publish("/test/ping", Small{1.0f});
  rig.sim.step(4ms);
  ASSERT_TRUE(rig.gate.seen_in_callback);
  ExpectNeutral(rig.hw);
  EXPECT_TRUE(detail::NodeAccess::outputs_held(rig.gate.node));

  // Once update() itself asks, the same live target drives the tick.
  rig.gate.ask_in_update = true;
  rig.sim.step(5ms);
  ExpectDriving(rig.hw, 0.5);
  EXPECT_FALSE(detail::NodeAccess::outputs_held(rig.gate.node));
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

struct PostThrowCase {
  const char* name;
  bool ask;
  bool set;
};

class TargetGateThrowTest : public ::testing::TestWithParam<PostThrowCase> {};

// An update() that throws after its Target returned a target and it set
// every output leaves neither to the next tick's flush: the next update()
// has an index of its own, so a tick that sets outputs without asking, or
// that asks but sets nothing, is neutral. Only a harness that keeps
// stepping after the throw (testing::Sim) reaches that tick.
// REQ-SAFE-41, REQ-SAFE-03
TEST_P(TargetGateThrowTest, AThrownUpdateLeavesNothingToTheNextTick) {
  const PostThrowCase& c = GetParam();
  GateRig<Throwing> rig;
  rig.Hold(20ms);
  ExpectDriving(rig.hw, 0.5);

  rig.gate.throw_now = true;
  PublishTarget(rig.sim, "gate", "teleop", Goal{0.5});
  EXPECT_THROW(rig.sim.step(5ms), std::runtime_error);
  rig.gate.ask = c.ask;
  rig.gate.set = c.set;
  // Up to the next update(), wherever the throw left the Sim's clock.
  const int before = rig.gate.updates;
  for (int i = 0; i < 4 && rig.gate.updates == before; ++i) {
    PublishTarget(rig.sim, "gate", "teleop", Goal{0.5});
    rig.sim.step(5ms);
  }
  ASSERT_EQ(rig.gate.updates, before + 1) << "one update() after the throw";
  // Applied, not requested: an output the request omits keeps its last
  // requested value in SimHardware's inspection view.
  EXPECT_EQ(rig.hw.applied_motor("gate", "m").mode, hardware::Mode::kNeutral);
  EXPECT_FALSE(rig.hw.applied_digital_output("gate", "led"));
  EXPECT_EQ(rig.hw.applied_pwm("gate", "servo"), std::nullopt);
}

INSTANTIATE_TEST_SUITE_P(
    NextTickBehaviors, TargetGateThrowTest,
    ::testing::Values(PostThrowCase{"SetsWithoutAsking", false, true},
                      PostThrowCase{"AsksAndSetsNothing", true, false}),
    [](const ::testing::TestParamInfo<PostThrowCase>& info) {
      return std::string{info.param.name};
    });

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
  GateRig<Insisting> rig{kGateToml, /*enable_now=*/false};
  const auto held = [&rig] {
    return detail::NodeAccess::outputs_held(rig.gate.node);
  };
  rig.sim.step(10ms);
  ASSERT_FALSE(robot_enabled(rig.gate.node));
  ExpectNeutral(rig.hw);
  EXPECT_FALSE(held());

  rig.hw.enable();
  rig.sim.step(10ms);
  ASSERT_TRUE(robot_enabled(rig.gate.node));
  ExpectNeutral(rig.hw);
  EXPECT_TRUE(held());

  PublishTarget(rig.sim, "gate", "teleop", Goal{0.5});
  rig.sim.step(5ms);
  ExpectDriving(rig.hw, 0.5);
  EXPECT_FALSE(held());

  ReleaseTarget<Goal>(rig.sim, "gate", "teleop");
  rig.sim.step(5ms);
  ExpectNeutral(rig.hw);
  EXPECT_TRUE(held());

  rig.gate.set = false;
  rig.sim.step(5ms);
  EXPECT_FALSE(held());
  rig.gate.set = true;
  rig.sim.step(5ms);
  EXPECT_TRUE(held());

  rig.hw.enable(false);
  rig.sim.step(20ms);
  ASSERT_FALSE(robot_enabled(rig.gate.node));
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
  GateRig<Centring> rig;
  rig.sim.step(10ms);
  ASSERT_TRUE(robot_enabled(rig.gate.node));
  EXPECT_EQ(rig.hw.pwm("gate", "servo"), std::nullopt);
  EXPECT_EQ(rig.hw.applied_pwm("gate", "servo"), std::nullopt);
  EXPECT_TRUE(detail::NodeAccess::outputs_held(rig.gate.node));
}

enum class UntargetedOutputSet { kDigitalOnly, kNothing, kOnlyNeutral };

struct HeldOutputCase {
  const char* name;
  UntargetedOutputSet sets;
  bool held;
  std::size_t lines;
};

class TargetGateHeldOutputTest
    : public ::testing::TestWithParam<HeldOutputCase> {};

// Whether a node with no live target reports outputs held and prints the
// stderr line depends on what its update() set: a digital output set true
// alone is held, with one line for the spell; setting nothing, or setting
// every output to its neutral, holds nothing back and prints nothing.
// REQ-SAFE-41
TEST_P(TargetGateHeldOutputTest,
       OnlyANonNeutralOutputSetWithoutATargetIsReportedHeld) {
  struct Untargeted {
    explicit Untargeted(Node& n) : node{n}, devices{n} {}
    void update() {
      switch (sets) {
        case UntargetedOutputSet::kDigitalOnly:
          devices.led.set(true);
          break;
        case UntargetedOutputSet::kNothing:
          break;
        case UntargetedOutputSet::kOnlyNeutral:
          devices.motor.stop();
          devices.led.set(false);
          devices.servo.stop();
          break;
      }
    }
    Node& node;
    GateDevices devices;
    UntargetedOutputSet sets = UntargetedOutputSet::kNothing;
  };
  const HeldOutputCase& c = GetParam();
  GateRig<Untargeted> rig{kGateToml, /*enable_now=*/false};
  rig.gate.sets = c.sets;
  ::testing::internal::CaptureStderr();
  rig.hw.enable();
  rig.sim.step(40ms);
  const std::string err = ::testing::internal::GetCapturedStderr();
  ASSERT_TRUE(robot_enabled(rig.gate.node));
  EXPECT_FALSE(rig.hw.applied_digital_output("gate", "led"));
  EXPECT_EQ(detail::NodeAccess::outputs_held(rig.gate.node), c.held);
  EXPECT_EQ(CountOccurrences(err, "gate: "), c.lines) << err;
}

INSTANTIATE_TEST_SUITE_P(
    OutputKinds, TargetGateHeldOutputTest,
    ::testing::Values(
        HeldOutputCase{"DigitalOutputOnly", UntargetedOutputSet::kDigitalOnly,
                       true, 1},
        HeldOutputCase{"Nothing", UntargetedOutputSet::kNothing, false, 0},
        HeldOutputCase{"OnlyNeutral", UntargetedOutputSet::kOnlyNeutral, false,
                       0}),
    [](const ::testing::TestParamInfo<HeldOutputCase>& info) {
      return std::string{info.param.name};
    });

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
  GateRig<Holding> rig{toml};
  rig.sim.step(10ms);
  ASSERT_TRUE(robot_enabled(rig.gate.node));
  EXPECT_EQ(rig.hw.applied_motor("gate", "m").mode, hardware::Mode::kNeutral);
  EXPECT_TRUE(detail::NodeAccess::outputs_held(rig.gate.node));

  PublishTarget(rig.sim, "gate", "teleop", Goal{0.5});
  rig.sim.step(5ms);
  EXPECT_EQ(rig.hw.applied_motor("gate", "m").mode,
            hardware::Mode::kTorqueCurrent);
  EXPECT_EQ(rig.hw.applied_motor("gate", "m").demand, 0.0);
  EXPECT_FALSE(detail::NodeAccess::outputs_held(rig.gate.node));
}

}  // namespace
}  // namespace talos
