#include <gtest/gtest.h>
#include <sys/mman.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <typeinfo>
#include <utility>
#include <vector>

#include "node_test/node_test_message_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/events/delivery.h"
#include "talOS/events/manifest.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/node/access.h"
#include "talOS/node/internal.h"
#include "talOS/node/node.h"
#include "talOS/node/node_test_support.h"
#include "talOS/node/sim_access.h"
#include "talOS/node/testing.h"
#include "talOS/process/process.h"
#include "talOS/rtms/rtms.h"
#include "talOS/schema/identity.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
using node_test::Count;
using node_test_support::Empty;
using node_test_support::ExpectInvalidArgumentNaming;
using node_test_support::kRobotToml;
using node_test_support::OnOwnLoop;
using testing::Sim;

// REQ-CONTRACT-13: RunMain rejects negative argc, null argv/argv[i], negative
// unsigned flags, and trailing garbage on numeric CLI flags cleanly.
TEST(Node, RunMainRejectsNullArgvAndMalformedNumericFlags) {
  const auto noop_factory = detail::MakeInstance<Empty>();
  EXPECT_EQ(detail::RunMain(-1, nullptr, "n", "//a:b", noop_factory), 1);
  EXPECT_EQ(detail::RunMain(2, nullptr, "n", "//a:b", noop_factory), 1);

  char prog[] = "node";
  char* with_null[] = {prog, nullptr};
  EXPECT_EQ(detail::RunMain(2, with_null, "n", "//a:b", noop_factory), 1);

  const auto run_with = [&](std::vector<std::string> args) {
    std::vector<char*> argv;
    argv.reserve(args.size());
    for (auto& a : args) argv.push_back(a.data());
    return detail::RunMain(static_cast<int>(argv.size()), argv.data(),
                           "listener", "//a:listener", noop_factory);
  };
  auto sim = Sim::FromToml(kRobotToml);
  const std::string cfg = detail::SimAccess::config_path(sim);
  for (const auto& bad : std::vector<std::vector<std::string>>{
           {"node", "--describe", "--config", cfg, "--log-max-bytes", "-1"},
           {"node", "--describe", "--config", cfg, "--log-max-bytes", "10abc"},
           {"node", "--describe", "--config", cfg, "--session-id", "-1"},
           {"node", "--describe", "--config", cfg, "--session-id", "42xyz"},
           {"node", "--describe", "--config", cfg, "--duration-s", "5xyz"},
       }) {
    EXPECT_EQ(run_with(bad), 1) << bad.back();
  }
}

}  // namespace

namespace detail {
// node.cc: tests only, snapshots this process's newest alive registry row.
std::vector<introspect::naming::SourceShape> RegistrySourcesForTest(
    std::string_view name);
}  // namespace detail

namespace {

// REQ-OPS-01, REQ-SAFE-14: endpoint attributes (optional, external, observer,
// internal_driver_station, hardware_request, operator_arming,
// untargeted_outputs) stay scoped to their own manifest source_id and do not
// smear onto other endpoints sharing the same topic name in --describe or live
// registry snapshots.
TEST(Node, EndpointAttributesStayScopedBySourceIdInDescribeAndRegistry) {
  constexpr const char* kSourceIdToml = R"(
[robot]
period_us = 2000
command_timeout_us = 100000

[robot.targets]
teleop = ["teleop"]

[subsystems.source_id_node]
period_us = 2000

[subsystems.mechanism.motors.unused]
can_id = 1
)";
  Sim config_holder = Sim::FromToml(kSourceIdToml);
  const std::string& config_path =
      detail::SimAccess::config_path(config_holder);

  struct Captured {
    int status;
    std::string out;
    std::string err;
  };
  const auto run_with = [&](std::vector<std::string> args,
                            const detail::InstanceFactory& factory) {
    std::vector<char*> argv;
    argv.reserve(args.size());
    for (auto& a : args) argv.push_back(a.data());
    ::testing::internal::CaptureStdout();
    ::testing::internal::CaptureStderr();
    const int status = detail::RunMain(static_cast<int>(argv.size()),
                                       argv.data(), "source_id_node",
                                       "//talOS/node:source_id_node", factory);
    std::string out = ::testing::internal::GetCapturedStdout();
    std::string err = ::testing::internal::GetCapturedStderr();
    process::stop_requested.store(false);
    return Captured{status, std::move(out), std::move(err)};
  };

  // Subcase 1: --describe with colliding topic names across every attribute
  // class, including an explicit Driver Station subscriber paired with an
  // observer on /hw/state/driver_station and an armed lane paired with an
  // unarmed lane on /mechanism/target/teleop.
  {
    SCOPED_TRACE("--describe: explicit DS + observer + colliding attributes");
    const auto factory = [](Node& node) -> detail::Instance {
      // source 0: explicit /hw/state/driver_station watcher (flags == 0)
      (void)node.subscribe<Count>(introspect::naming::kDriverStationTopic);
      // source 1: observer /hw/state/driver_station watcher
      (void)detail::NodeAccess::add_observer(
          node, introspect::naming::kDriverStationTopic, sizeof(Count),
          kMessageAlignment, schema::Of<Count>());
      // source 2: required /arm/state watcher
      (void)node.subscribe<Count>("/arm/state");
      // source 3: optional /arm/state watcher
      (void)node.subscribe<Count>("/arm/state", {.optional = true});
      // source 4: armed /mechanism/target/teleop sender
      (void)detail::NodeAccess::add_target_lane_publisher(
          node, "/mechanism/target/teleop", sizeof(Count), kMessageAlignment,
          schema::Of<Count>(), /*operator_arming=*/true);
      // source 5: unarmed /mechanism/target/teleop sender
      (void)detail::NodeAccess::add_target_lane_publisher(
          node, "/mechanism/target/teleop", sizeof(Count), kMessageAlignment,
          schema::Of<Count>(), /*operator_arming=*/false);
      // source 6: hardware_request + untargeted_outputs sender
      (void)detail::NodeAccess::add_hardware_request(
          node, sizeof(Count), kMessageAlignment, schema::Of<Count>());
      detail::NodeAccess::mark_untargeted_outputs(node);
      // source 7: observer on /hw/request/source_id_node
      (void)detail::NodeAccess::add_observer(node, "/hw/request/source_id_node",
                                             sizeof(Count), kMessageAlignment,
                                             schema::Of<Count>());
      // source 8: optional watcher on /source_id_node/telemetry
      (void)node.subscribe<Count>("/source_id_node/telemetry",
                                  {.optional = true});
      // extra source 9: external byte publisher on /source_id_node/telemetry
      (void)node.publish_bytes("/source_id_node/telemetry", 64,
                               {.external = true});
      return std::make_shared<int>(0);
    };

    const auto [status, out, err] = run_with(
        {"source_id_node", "--describe", "--config", config_path}, factory);
    ASSERT_EQ(status, 0) << err;
    introspect::Description described;
    std::string error;
    ASSERT_TRUE(introspect::DescribeReader::Parse(out, described, error))
        << error << "\n"
        << out;
    ASSERT_EQ(described.sources.size(), 10u);

    constexpr std::uint32_t kNonLatestMask =
        ~introspect::naming::kSourceFlagLatestOnly;
    EXPECT_EQ(described.sources[0].name,
              introspect::naming::kDriverStationTopic);
    EXPECT_EQ(described.sources[0].flags & kNonLatestMask, 0u);
    EXPECT_EQ(described.sources[1].name,
              introspect::naming::kDriverStationTopic);
    EXPECT_EQ(described.sources[1].flags & kNonLatestMask,
              introspect::naming::kSourceFlagObserver);

    EXPECT_EQ(described.sources[2].name, "/arm/state");
    EXPECT_EQ(described.sources[2].flags & kNonLatestMask, 0u);
    EXPECT_EQ(described.sources[3].name, "/arm/state");
    EXPECT_EQ(described.sources[3].flags & kNonLatestMask,
              introspect::naming::kSourceFlagOptional);

    EXPECT_EQ(described.sources[4].name, "/mechanism/target/teleop");
    EXPECT_EQ(described.sources[4].flags & kNonLatestMask,
              introspect::naming::kSourceFlagOperatorArming);
    EXPECT_EQ(described.sources[5].name, "/mechanism/target/teleop");
    EXPECT_EQ(described.sources[5].flags & kNonLatestMask, 0u);

    EXPECT_EQ(described.sources[6].name, "/hw/request/source_id_node");
    EXPECT_EQ(described.sources[6].flags & kNonLatestMask,
              introspect::naming::kSourceFlagHardwareRequest |
                  introspect::naming::kSourceFlagUntargetedOutputs);
    EXPECT_EQ(described.sources[7].name, "/hw/request/source_id_node");
    EXPECT_EQ(described.sources[7].flags & kNonLatestMask,
              introspect::naming::kSourceFlagObserver);

    EXPECT_EQ(described.sources[8].name, "/source_id_node/telemetry");
    EXPECT_EQ(described.sources[8].flags & kNonLatestMask,
              introspect::naming::kSourceFlagOptional);
    EXPECT_EQ(described.sources[9].name, "/source_id_node/telemetry");
    EXPECT_EQ(described.sources[9].flags & kNonLatestMask,
              introspect::naming::kSourceFlagExternal);

    // LintGraph must still identify the node as an explicit Driver Station
    // reader (not masked by the observer on the same topic) and flag the
    // unarmed teleop lane (not masked by the armed sender on the same topic).
    const std::vector<introspect::naming::NodeShape> graph = {
        {"hardware_node",
         "//talOS/bridge:hardware_node",
         {{event::SourceKind::SENDER,
           std::string{introspect::naming::kDriverStationTopic}, sizeof(Count),
           0, "node_test.Count", Descriptor<Count>::kHash, kMessageAlignment,
           1024}},
         /*hardware_bridge=*/true},
        {described.name, "//talOS/node:source_id_node", described.sources},
        {"mechanism",
         "//robot/mechanism:node",
         {{event::SourceKind::WATCHER, "/mechanism/target/teleop",
           sizeof(Count), 0, "node_test.Count", Descriptor<Count>::kHash,
           kMessageAlignment, 1024}}},
    };
    const auto diagnostics = introspect::naming::LintGraph(
        graph, {{"mechanism", {"teleop"}}},
        {{"mechanism", {{"teleop", {"teleop"}}}}});
    const auto arming_err =
        std::find_if(diagnostics.begin(), diagnostics.end(), [](const auto& d) {
          return d.severity == introspect::naming::Severity::ERROR &&
                 d.subject == "/mechanism/target/teleop" &&
                 d.message.find("OperatorArming") != std::string::npos;
        });
    EXPECT_NE(arming_err, diagnostics.end());
  }

  // Subcase 2: --describe and live registry snapshot for an internal DS
  // subscriber paired with an observer on /hw/state/driver_station, plus
  // optional/required, armed sender/optional watcher, hardware_request/observer
  // and optional watcher/external byte publisher on shared topic names.
  {
    SCOPED_TRACE(
        "--describe + registry: internal DS + observer + shared topics");
    const std::string pid = std::to_string(::getpid());
    const std::string log_path =
        ::testing::TempDir() + "/node_source_id_" + pid + ".tlog";
    const std::string arm_topic = "/arm/state/s_" + pid;
    const std::string lane_topic = "/mechanism/target/teleop";
    const std::string hw_req_topic = "/hw/request/source_id_node";
    const std::string telem_topic = "/source_id_node/telemetry";
    struct Cleanup {
      std::vector<std::string> topics;
      std::string log;
      ~Cleanup() {
        for (const std::string& t : topics) {
          ::shm_unlink(ShmObjectName(t).c_str());
        }
        ::unlink(log.c_str());
      }
    } cleanup{{std::string{introspect::naming::kDriverStationTopic}, arm_topic,
               lane_topic, hw_req_topic, telem_topic},
              log_path};

    std::vector<introspect::naming::SourceShape> observed;
    const auto make_factory = [&](bool stop_on_registry) {
      return [&, stop_on_registry](Node& node) -> detail::Instance {
        // source 0: internal DS watcher
        (void)detail::NodeAccess::add_internal_driver_station_subscription(
            node, introspect::naming::kDriverStationTopic, sizeof(Count),
            kMessageAlignment, schema::Of<Count>(), {});
        // source 1: observer on /hw/state/driver_station
        (void)detail::NodeAccess::add_observer(
            node, introspect::naming::kDriverStationTopic, sizeof(Count),
            kMessageAlignment, schema::Of<Count>());
        // source 2: required watcher on arm_topic
        (void)node.subscribe<Count>(arm_topic);
        // source 3: optional watcher on arm_topic
        (void)node.subscribe<Count>(arm_topic, {.optional = true});
        // source 4: armed sender on lane_topic
        (void)detail::NodeAccess::add_target_lane_publisher(
            node, lane_topic, sizeof(Count), kMessageAlignment,
            schema::Of<Count>(), /*operator_arming=*/true);
        // source 5: optional watcher on lane_topic
        (void)node.subscribe<Count>(lane_topic, {.optional = true});
        // source 6: hardware_request + untargeted_outputs sender
        (void)detail::NodeAccess::add_hardware_request(
            node, sizeof(Count), kMessageAlignment, schema::Of<Count>());
        detail::NodeAccess::mark_untargeted_outputs(node);
        // source 7: observer on hw_req_topic
        (void)detail::NodeAccess::add_observer(node, hw_req_topic,
                                               sizeof(Count), kMessageAlignment,
                                               schema::Of<Count>());
        // source 8: optional watcher on telem_topic (matching Bytes layout so
        // the live run opens the same RTMS segment as publish_bytes)
        (void)detail::NodeDetail::add_subscription(
            node, telem_topic, 64, kMessageAlignment, schema::Bytes(),
            /*optional=*/true, {});
        // extra source (last): external byte publisher on telem_topic
        (void)node.publish_bytes(telem_topic, 64, {.external = true});
        detail::NodeAccess::set_update(node, [&observed, stop_on_registry] {
          if (!stop_on_registry) return;
          observed = detail::RegistrySourcesForTest("source_id_node");
          if (!observed.empty()) process::stop_requested.store(true);
        });
        return std::make_shared<int>(0);
      };
    };

    const auto assert_sources =
        [&](const std::vector<introspect::naming::SourceShape>& sources,
            std::string_view where) {
          // 9 loop topic sources + 1 tick timer + 1 byte publisher = 11.
          ASSERT_EQ(sources.size(), 11u) << where;
          constexpr std::uint32_t kNonLatestMask =
              ~introspect::naming::kSourceFlagLatestOnly;
          EXPECT_EQ(sources[0].name, introspect::naming::kDriverStationTopic)
              << where;
          EXPECT_EQ(sources[0].flags & kNonLatestMask,
                    introspect::naming::kSourceFlagInternalDriverStation)
              << where;
          EXPECT_EQ(sources[1].name, introspect::naming::kDriverStationTopic)
              << where;
          EXPECT_EQ(sources[1].flags & kNonLatestMask,
                    introspect::naming::kSourceFlagObserver)
              << where;
          EXPECT_EQ(sources[2].name, arm_topic) << where;
          EXPECT_EQ(sources[2].flags & kNonLatestMask, 0u) << where;
          EXPECT_EQ(sources[3].name, arm_topic) << where;
          EXPECT_EQ(sources[3].flags & kNonLatestMask,
                    introspect::naming::kSourceFlagOptional)
              << where;
          EXPECT_EQ(sources[4].name, lane_topic) << where;
          EXPECT_EQ(sources[4].flags & kNonLatestMask,
                    introspect::naming::kSourceFlagOperatorArming)
              << where;
          EXPECT_EQ(sources[5].name, lane_topic) << where;
          EXPECT_EQ(sources[5].flags & kNonLatestMask,
                    introspect::naming::kSourceFlagOptional)
              << where;
          EXPECT_EQ(sources[6].name, hw_req_topic) << where;
          EXPECT_EQ(sources[6].flags & kNonLatestMask,
                    introspect::naming::kSourceFlagHardwareRequest |
                        introspect::naming::kSourceFlagUntargetedOutputs)
              << where;
          EXPECT_EQ(sources[7].name, hw_req_topic) << where;
          EXPECT_EQ(sources[7].flags & kNonLatestMask,
                    introspect::naming::kSourceFlagObserver)
              << where;
          EXPECT_EQ(sources[8].name, telem_topic) << where;
          EXPECT_EQ(sources[8].flags & kNonLatestMask,
                    introspect::naming::kSourceFlagOptional)
              << where;
          EXPECT_EQ(sources[9].kind, event::SourceKind::TIMER) << where;
          EXPECT_EQ(sources[9].flags & kNonLatestMask, 0u) << where;
          EXPECT_EQ(sources[10].kind, event::SourceKind::SENDER) << where;
          EXPECT_EQ(sources[10].name, telem_topic) << where;
          EXPECT_EQ(sources[10].flags & kNonLatestMask,
                    introspect::naming::kSourceFlagExternal)
              << where;
        };

    const auto [desc_status, desc_out, desc_err] =
        run_with({"source_id_node", "--describe", "--config", config_path},
                 make_factory(/*stop_on_registry=*/false));
    ASSERT_EQ(desc_status, 0) << desc_err;
    introspect::Description described;
    std::string error;
    ASSERT_TRUE(introspect::DescribeReader::Parse(desc_out, described, error))
        << error << "\n"
        << desc_out;
    assert_sources(described.sources, "--describe");

    const auto [live_status, live_out, live_err] =
        run_with({"source_id_node", "--sim", "--duration-s", "5", "--log",
                  log_path, "--config", config_path},
                 make_factory(/*stop_on_registry=*/true));
    ASSERT_EQ(live_status, 0) << live_out << "\n" << live_err;
    assert_sources(observed, "registry");
  }

  // Subcase 3: live registry snapshot for explicit DS subscriber + observer on
  // /hw/state/driver_station (REQ-SAFE-14).
  {
    SCOPED_TRACE(
        "registry: explicit DS + observer on /hw/state/driver_station");
    const std::string pid = std::to_string(::getpid());
    const std::string log_path =
        ::testing::TempDir() + "/node_source_id_ds_" + pid + ".tlog";
    struct Cleanup {
      std::string log;
      ~Cleanup() {
        ::shm_unlink(
            ShmObjectName(introspect::naming::kDriverStationTopic).c_str());
        ::unlink(log.c_str());
      }
    } cleanup{log_path};

    std::vector<introspect::naming::SourceShape> observed;
    const auto [live_status, live_out, live_err] = run_with(
        {"source_id_node", "--sim", "--duration-s", "5", "--log", log_path,
         "--config", config_path},
        [&observed](Node& node) -> detail::Instance {
          (void)node.subscribe<Count>(introspect::naming::kDriverStationTopic);
          (void)detail::NodeAccess::add_observer(
              node, introspect::naming::kDriverStationTopic, sizeof(Count),
              kMessageAlignment, schema::Of<Count>());
          detail::NodeAccess::set_update(node, [&observed] {
            observed = detail::RegistrySourcesForTest("source_id_node");
            if (!observed.empty()) process::stop_requested.store(true);
          });
          return std::make_shared<int>(0);
        });
    ASSERT_EQ(live_status, 0) << live_out << "\n" << live_err;
    ASSERT_EQ(observed.size(), 3u);
    constexpr std::uint32_t kNonLatestMask =
        ~introspect::naming::kSourceFlagLatestOnly;
    EXPECT_EQ(observed[0].name, introspect::naming::kDriverStationTopic);
    EXPECT_EQ(observed[0].flags & kNonLatestMask, 0u);
    EXPECT_EQ(observed[1].name, introspect::naming::kDriverStationTopic);
    EXPECT_EQ(observed[1].flags & kNonLatestMask,
              introspect::naming::kSourceFlagObserver);
  }
}

struct CollidingDsReader {
  explicit CollidingDsReader(Node& n)
      : ds{n.subscribe<Count>(current_topic)},
        lane{n.publish<Count>("/lift/target/teleop")} {}
  static inline std::string_view current_topic;
  Subscription<Count> ds;
  Publisher<Count> lane;
};

struct CollidingTypedLane {
  explicit CollidingTypedLane(Node& n)
      : ds{n.subscribe<Count>(introspect::naming::kDriverStationTopic)},
        lane{n.publish<Count>(current_topic)} {}
  static inline std::string_view current_topic;
  Subscription<Count> ds;
  Publisher<Count> lane;
};

struct CollidingByteLane {
  explicit CollidingByteLane(Node& n)
      : ds{n.subscribe<Count>(introspect::naming::kDriverStationTopic)},
        lane{n.publish_bytes(current_topic, 16)} {}
  static inline std::string_view current_topic;
  Subscription<Count> ds;
  BytePublisher lane;
};

struct HostedWithUpdate {
  explicit HostedWithUpdate(Node&) { ++constructed; }
  void update() { ++ticks; }
  static inline int constructed = 0;
  int ticks = 0;
};

struct HostedWithoutUpdate {
  explicit HostedWithoutUpdate(Node&) { ++constructed; }
  static inline int constructed = 0;
};

// REQ-SAFE-14: IsDriverStationTopic and TargetLaneCollisionParts recognise
// every ShmObjectName-colliding topic spelling (`//`, `.`, mixed separators),
// AddSubscription refuses `/~` pre-hashed SHM names (direct or remapped), and
// OperatorArming enforcement blocks colliding DS subscriptions and colliding
// teleop target-lane publishers (typed, bytes, direct, remapped, and lazy).
TEST(Node, OperatorArmingBlocksShmCollidingTopicBypasses) {
  const std::string canonical_ds_shm =
      ShmObjectName(introspect::naming::kDriverStationTopic, "");
  for (const std::string_view topic : {
           "/hw/state/driver_station",
           "//hw/state/driver_station",
           "///hw/state/driver_station",
           "/hw.state.driver_station",
           "//hw.state.driver_station",
           "/hw/state.driver_station",
           "/hw.state/driver_station",
       }) {
    EXPECT_TRUE(introspect::naming::IsDriverStationTopic(topic)) << topic;
    EXPECT_EQ(ShmObjectName(topic, ""), canonical_ds_shm) << topic;
  }
  for (const std::string_view topic : {
           "",
           "/",
           "//",
           "hw/state/driver_station",
           "hw.state.driver_station",
           "/hw/state",
           "/hw/state/driver_station/",
           "/hw/state/driver_station/extra",
           "/hw/state/driver_station2",
           "/hw//state/driver_station",
           "/other/state/driver_station",
       }) {
    EXPECT_FALSE(introspect::naming::IsDriverStationTopic(topic)) << topic;
  }

  const std::string canonical_lane_shm =
      ShmObjectName("/lift/target/teleop", "");
  for (const std::string_view topic : {
           "/lift/target/teleop",
           "//lift/target/teleop",
           "///lift/target/teleop",
           "/lift.target.teleop",
           "//lift.target.teleop",
           "/lift/target.teleop",
           "/lift.target/teleop",
       }) {
    const auto parts = introspect::naming::TargetLaneCollisionParts(topic);
    ASSERT_TRUE(parts.has_value()) << topic;
    EXPECT_EQ(parts->subsystem, "lift") << topic;
    EXPECT_EQ(parts->source, "teleop") << topic;
    EXPECT_EQ(ShmObjectName(topic, ""), canonical_lane_shm) << topic;
  }
  for (const std::string_view topic : {
           "",
           "/",
           "//",
           "lift/target/teleop",
           "/lift/target",
           "/lift/target/",
           "/lift/target.",
           "/.target/teleop",
           "/target/teleop",
           "/lift/state/teleop",
           "/lift/target/teleop/extra",
           "/lift/target/teleop.extra",
           "/lift//target/teleop",
           "/~deadbeef12345678",
       }) {
    EXPECT_FALSE(
        introspect::naming::TargetLaneCollisionParts(topic).has_value())
        << topic;
  }

  constexpr const char* kArmingToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[robot.targets]
teleop = ["teleop"]
autonomous = ["auto"]

[subsystems.driver]
[subsystems.ds_remap.remap]
"state" = "/hw.state.driver_station"
[subsystems.hash_remap.remap]
"state" = "/~deadbeef12345678"
[subsystems.lane_remap.remap]
"out" = "/lift.target.teleop"
[subsystems.auto_driver]

[subsystems.lift.motors.m]
can_id = 1
)";

  // Direct and remapped `/~` and `//~` subscriptions and publishers are
  // refused.
  {
    struct HashedSub {
      explicit HashedSub(Node& n)
          : sub{n.subscribe<Count>("/~deadbeef12345678")} {}
      Subscription<Count> sub;
    };
    struct DoubleSlashHashedSub {
      explicit DoubleSlashHashedSub(Node& n)
          : sub{n.subscribe<Count>("//~deadbeef12345678")} {}
      Subscription<Count> sub;
    };
    struct RemappedHashedSub {
      explicit RemappedHashedSub(Node& n) : sub{n.subscribe<Count>("state")} {}
      Subscription<Count> sub;
    };
    struct DoubleSlashHashedPub {
      explicit DoubleSlashHashedPub(Node& n)
          : pub{n.publish<Count>("//~deadbeef12345678")} {}
      Publisher<Count> pub;
    };
    auto sim = Sim::FromToml(kArmingToml);
    EXPECT_THROW(sim.add<HashedSub>("driver"), std::invalid_argument);
    EXPECT_THROW(sim.add<DoubleSlashHashedSub>("driver"),
                 std::invalid_argument);
    EXPECT_THROW(sim.add<RemappedHashedSub>("hash_remap"),
                 std::invalid_argument);
    EXPECT_THROW(sim.add<DoubleSlashHashedPub>("driver"),
                 std::invalid_argument);
  }

  // Colliding DS subscription spellings + unarmed teleop lane are refused.
  for (const std::string_view ds_topic : {
           "/hw.state.driver_station",
           "//hw/state/driver_station",
           "/hw/state.driver_station",
           "/hw.state/driver_station",
       }) {
    SCOPED_TRACE(ds_topic);
    CollidingDsReader::current_topic = ds_topic;
    auto sim = Sim::FromToml(kArmingToml);
    ExpectInvalidArgumentNaming(
        [&] { sim.add<CollidingDsReader>("driver"); },
        {"OperatorArming", "REQ-SAFE-14", "/lift/target/teleop"});
  }
  {
    struct RemappedDsReader {
      explicit RemappedDsReader(Node& n)
          : ds{n.subscribe<Count>("state")},
            lane{n.publish<Count>("/lift/target/teleop")} {}
      Subscription<Count> ds;
      Publisher<Count> lane;
    };
    auto sim = Sim::FromToml(kArmingToml);
    ExpectInvalidArgumentNaming(
        [&] { sim.add<RemappedDsReader>("ds_remap"); },
        {"OperatorArming", "REQ-SAFE-14", "/lift/target/teleop"});
  }

  // Explicit DS reader + colliding teleop lane spellings (typed and bytes,
  // direct and remapped) are refused.
  for (const std::string_view lane_topic : {
           "/lift.target.teleop",
           "//lift/target/teleop",
           "/lift/target.teleop",
           "/lift.target/teleop",
       }) {
    SCOPED_TRACE(lane_topic);
    CollidingTypedLane::current_topic = lane_topic;
    CollidingByteLane::current_topic = lane_topic;
    auto sim = Sim::FromToml(kArmingToml);
    ExpectInvalidArgumentNaming([&] { sim.add<CollidingTypedLane>("driver"); },
                                {"OperatorArming", "REQ-SAFE-14", lane_topic});
    ExpectInvalidArgumentNaming([&] { sim.add<CollidingByteLane>("driver"); },
                                {"OperatorArming", "REQ-SAFE-14", lane_topic});
  }
  {
    struct RemappedCollidingLane {
      explicit RemappedCollidingLane(Node& n)
          : ds{n.subscribe<Count>(introspect::naming::kDriverStationTopic)},
            lane{n.publish<Count>("out")} {}
      Subscription<Count> ds;
      Publisher<Count> lane;
    };
    auto sim = Sim::FromToml(kArmingToml);
    ExpectInvalidArgumentNaming(
        [&] { sim.add<RemappedCollidingLane>("lane_remap"); },
        {"OperatorArming", "REQ-SAFE-14", "/lift.target.teleop"});
  }

  // Non-teleop colliding lane is allowed and still promotes loop_tier to
  // kControl; post-start lazy colliding DS/lane calls still report
  // OperatorArming before CheckOpen.
  {
    struct AutoCollidingLane {
      explicit AutoCollidingLane(Node& n)
          : ds{n.subscribe<Count>(introspect::naming::kDriverStationTopic)},
            lane{n.publish<Count>("/lift.target.auto")} {}
      Subscription<Count> ds;
      Publisher<Count> lane;
    };
    struct UnarmedTeleopOnly {
      explicit UnarmedTeleopOnly(Node& n)
          : lane{n.publish<Count>("/lift/target/teleop")} {}
      Publisher<Count> lane;
    };
    auto sim = Sim::FromToml(kArmingToml);
    sim.add<AutoCollidingLane>("auto_driver");
    EXPECT_EQ(detail::NodeAccess::loop_tier(sim.node("auto_driver")),
              process::LoopTier::kControl);
    ExpectInvalidArgumentNaming(
        [&] {
          (void)sim.node("auto_driver").publish<Count>("/lift.target.teleop");
        },
        {"OperatorArming", "REQ-SAFE-14", "/lift.target.teleop"});

    sim.add<UnarmedTeleopOnly>("driver");
    ExpectInvalidArgumentNaming(
        [&] {
          (void)sim.node("driver").subscribe<Count>("/hw.state.driver_station");
        },
        {"OperatorArming", "REQ-SAFE-14", "/lift/target/teleop"});
  }
}

// A node that opens one publisher in its constructor: the positive control
// that a publish shows in the loop's manifest.
struct StateWriter {
  explicit StateWriter(Node& n) : state{n.publish<Count>("/listener/state")} {}
  Publisher<Count> state;
};

// REQ-RT-19: after start, every subscribe (plain,
// Wake::kAtDrain, Wake::kOnPublish), publish and publish_bytes throws, and
// throws before it registers anything: the loop's manifest (every watcher and
// sender, so every shared-memory segment the node would open), its delivery
// and prompt watchers, the node's byte topics and its loop tier stay as start
// left them. A /hw/request publish is refused there by its own reason, before
// the open check; that the hardware-request rule refuses every spelling is
// Node.APlainPublisherOnAHardwareRequestIsRefused's.
TEST(Node, PostStartSubscribeAndPublishThrowBeforeMutatingNode) {
  const auto has_sender = [](const event::Manifest& manifest,
                             std::string_view topic) {
    return std::ranges::any_of(manifest, [&](const event::Registration& r) {
      return r.kind == event::SourceKind::SENDER && r.name == topic;
    });
  };
  {
    const OnOwnLoop<StateWriter> control;
    ASSERT_TRUE(has_sender(control.loop.manifest(), "/listener/state"));
  }

  OnOwnLoop<Empty> hosted;
  Node& node = *hosted.node;
  ASSERT_EQ(detail::NodeAccess::loop_tier(node), process::LoopTier::kObserver);
  const event::Manifest manifest = hosted.loop.manifest();
  const event::Delivery delivery = hosted.loop.delivery();

  EXPECT_THROW((void)node.subscribe<Count>("/listener/late_plain"),
               std::logic_error);
  EXPECT_THROW((void)node.subscribe<Count>(
                   "/listener/late_drain", [](const Count&) {}, Wake::kAtDrain),
               std::logic_error);
  EXPECT_THROW(
      (void)node.subscribe<Count>(
          "/listener/late_prompt", [](const Count&) {}, Wake::kOnPublish),
      std::logic_error);
  EXPECT_THROW((void)node.publish<Count>("/listener/state"), std::logic_error);
  EXPECT_THROW((void)node.publish<Count>("/arm/target/auto"), std::logic_error);
  EXPECT_THROW((void)node.publish_bytes("/listener/telemetry", 64),
               std::logic_error);
  ExpectInvalidArgumentNaming(
      [&] { (void)node.publish<Count>("/hw/request/listener"); },
      {"cannot publish", "devices layer's flush"});

  EXPECT_EQ(hosted.loop.manifest(), manifest);
  EXPECT_FALSE(has_sender(hosted.loop.manifest(), "/listener/state"));
  EXPECT_EQ(hosted.loop.delivery(), delivery);
  for (const event::Registration& source : hosted.loop.manifest()) {
    if (source.kind == event::SourceKind::WATCHER) {
      EXPECT_FALSE(hosted.loop.prompt(source.id)) << source.name;
    }
  }
  EXPECT_TRUE(detail::NodeAccess::byte_topics(node).empty());
  EXPECT_EQ(detail::NodeAccess::loop_tier(node), process::LoopTier::kObserver);
}

// REQ-DEV-09: HostCppNode<T> checks that the node is still open before
// constructing or attaching T, and attaches extension + update() atomically so
// a post-start or duplicate call never orphans T in extensions.
TEST(Node, HostCppNodeAfterStartFailsAtomicallyWithoutOrphaningExtension) {
  HostedWithUpdate::constructed = 0;
  HostedWithoutUpdate::constructed = 0;

  auto sim = Sim::FromToml(kRobotToml);
  sim.add<Empty>("listener");
  Node& node = sim.node("listener");

  for (int attempt = 0; attempt < 2; ++attempt) {
    EXPECT_EQ(detail::HostCppNode<HostedWithUpdate>(&node, "HostedWithUpdate"),
              -1);
    const std::string err = detail::NodeDetail::host_error();
    EXPECT_NE(err.find("constructor"), std::string::npos) << err;
    EXPECT_EQ(
        detail::NodeDetail::find_extension(node, typeid(HostedWithUpdate)),
        nullptr);
  }
  EXPECT_EQ(
      detail::HostCppNode<HostedWithoutUpdate>(&node, "HostedWithoutUpdate"),
      -1);
  const std::string no_upd_err = detail::NodeDetail::host_error();
  EXPECT_NE(no_upd_err.find("constructor"), std::string::npos) << no_upd_err;
  EXPECT_EQ(
      detail::NodeDetail::find_extension(node, typeid(HostedWithoutUpdate)),
      nullptr);
  EXPECT_EQ(HostedWithUpdate::constructed, 0);
  EXPECT_EQ(HostedWithoutUpdate::constructed, 0);

  // Pre-start hosting still attaches T and runs update() normally.
  const std::string& config_path = detail::SimAccess::config_path(sim);
  event::SimulationEnvironment env;
  event::SimulatedEventLoop<> loop{env};
  detail::LoopPortFor<event::SimulatedEventLoop<>> port{loop};
  auto fresh = detail::NodeAccess::create(detail::NodeSetup{
      .name = "listener",
      .config_path = config_path,
      .config = std::make_shared<const config::RobotConfig>(
          config::ParseRobotConfig(config_path)),
      .simulation = true,
      .loop = &port,
  });
  ASSERT_EQ(
      detail::HostCppNode<HostedWithUpdate>(fresh.get(), "HostedWithUpdate"), 0)
      << detail::NodeDetail::host_error();
  auto* hosted = static_cast<HostedWithUpdate*>(
      detail::NodeDetail::find_extension(*fresh, typeid(HostedWithUpdate)));
  ASSERT_NE(hosted, nullptr);
  EXPECT_EQ(HostedWithUpdate::constructed, 1);
  detail::NodeAccess::start(*fresh);
  loop.run_until(event::MonotonicTime{} + 15ms);
  EXPECT_EQ(hosted->ticks, 3);
}

// REQ-SAFE-14, REQ-CONTRACT-15: AddPublisher sets writes_target_lane (promoting
// loop_tier out of kObserver to kControl) when is_target_lane is true even if
// remapped off */target/*, or when a plain Publisher resolves to a subsystem's
// remapped teleop target lane.
TEST(Node, AddPublisherPromotesLoopTierForTargetLaneAndRemappedTeleopLane) {
  constexpr const char* kRemapToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[robot.targets]
teleop = ["teleop"]
autonomous = ["auto"]

[subsystems.driver.remap]
"target/teleop" = "/custom/driver_cmd"

[subsystems.lift.remap]
"/lift/target/teleop" = "/custom/lift_cmd"

[subsystems.lift.motors.m]
can_id = 1

[subsystems.raw_writer]
)";

  // 1. Target lane publisher remapped off */target/* still promotes to
  //    kControl via is_target_lane.
  {
    struct RemappedTargetLaneWriter {
      explicit RemappedTargetLaneWriter(Node& n)
          : idx{detail::NodeAccess::add_target_lane_publisher(
                n, "target/teleop", sizeof(Count), alignof(Count),
                schema::Of<Count>(), /*operator_arming=*/true)} {}
      std::size_t idx;
    };
    auto sim = Sim::FromToml(kRemapToml);
    sim.add<RemappedTargetLaneWriter>("driver");
    EXPECT_EQ(detail::NodeAccess::loop_tier(sim.node("driver")),
              process::LoopTier::kControl);
  }

  // 2. Plain publisher resolving to a subsystem's remapped teleop lane
  //    promotes to kControl via TeleopLaneReason.
  {
    struct RemappedRawTeleopWriter {
      explicit RemappedRawTeleopWriter(Node& n)
          : pub{n.publish<Count>("/custom/lift_cmd")} {}
      Publisher<Count> pub;
    };
    auto sim = Sim::FromToml(kRemapToml);
    sim.add<RemappedRawTeleopWriter>("raw_writer");
    EXPECT_EQ(detail::NodeAccess::loop_tier(sim.node("raw_writer")),
              process::LoopTier::kControl);
  }
}

}  // namespace
}  // namespace talos
