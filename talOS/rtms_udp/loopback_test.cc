// Loopback integration tests for RtmsUdpNode over real UDP sockets, covering
// startup topic governance, two-pass declared_graph discovery, multi-chunk
// WorldState & ObjectDetectionFrame relay, timestamp translation, peer boot
// restart failover, AllocationProbe, LintGraph, and RealtimeEventLoop watch_fd
// wakeup.

#include <gtest/gtest.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry/geometry_generated.h"
#include "rtms_udp/rtms_udp_message_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/events/delivery.h"
#include "talOS/events/realtime_event_loop.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/node/access.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/internal.h"
#include "talOS/node/node.h"
#include "talOS/node/sim_access.h"
#include "talOS/node/testing.h"
#include "talOS/rtms_udp/node.h"
#include "world/world_generated.h"

namespace talos::rtms_udp {
namespace {

using namespace std::chrono_literals;

std::pair<std::uint16_t, std::uint16_t> TwoFreeUdpPorts() {
  constexpr int kBase = 20000;
  constexpr int kSpan = 12000;
  const int start = static_cast<int>(std::random_device{}() % kSpan);
  int held[2] = {-1, -1};
  std::uint16_t ports[2] = {0, 0};
  int found = 0;
  for (int offset = 0; offset < kSpan && found < 2; ++offset) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) break;
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    const auto port =
        static_cast<std::uint16_t>(kBase + (start + offset) % kSpan);
    address.sin_port = htons(port);
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&address),
               sizeof(address)) != 0) {
      ::close(fd);
      continue;
    }
    held[found] = fd;
    ports[found] = port;
    ++found;
  }
  for (const int fd : held) {
    if (fd >= 0) ::close(fd);
  }
  if (found < 2) {
    throw std::runtime_error("fewer than 2 free UDP ports in 20000..31999");
  }
  return {ports[0], ports[1]};
}

std::string MakeConfigToml(std::uint16_t bind_port, std::uint16_t peer_port,
                           std::string_view extra_subsystems,
                           std::string_view export_list,
                           std::string_view import_list) {
  return "[robot]\nperiod_us = 10000\ncommand_timeout_us = 200000\n\n" +
         std::string{extra_subsystems} +
         "\n[subsystems.rtms_udp]\n"
         "bind_address = \"127.0.0.1\"\n"
         "bind_port = " +
         std::to_string(bind_port) +
         "\n"
         "peer_address = \"127.0.0.1\"\n"
         "peer_port = " +
         std::to_string(peer_port) +
         "\n"
         "export_topics = [" +
         std::string{export_list} +
         "]\n"
         "import_topics = [" +
         std::string{import_list} +
         "]\n"
         "sync_stale_timeout_us = 200000\n"
         "max_rtt_us = 50000\n";
}

// The sims' clocks are simulated but their datagrams are real, and macOS
// delivers loopback datagrams from a kernel thread after sendto() returns.
// Loopback delivers in send order, so once Wait()'s own datagram comes back,
// every datagram the sims sent before it is in its receiver's socket.
class LoopbackFence {
 public:
  LoopbackFence() : fd_{::socket(AF_INET, SOCK_DGRAM, 0)} {
    socklen_t length = sizeof(address_);
    address_.sin_family = AF_INET;
    address_.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (fd_ < 0 ||
        ::bind(fd_, reinterpret_cast<const sockaddr*>(&address_),
               sizeof(address_)) != 0 ||
        ::getsockname(fd_, reinterpret_cast<sockaddr*>(&address_), &length) !=
            0) {
      if (fd_ >= 0) ::close(fd_);
      throw std::runtime_error("cannot open the loopback fence socket");
    }
  }
  ~LoopbackFence() { ::close(fd_); }
  LoopbackFence(const LoopbackFence&) = delete;
  LoopbackFence& operator=(const LoopbackFence&) = delete;

  void Wait() {
    constexpr int kDeliveryTimeoutMs = 5000;
    ++sent_;
    if (::sendto(fd_, &sent_, sizeof(sent_), 0,
                 reinterpret_cast<const sockaddr*>(&address_),
                 sizeof(address_)) != sizeof(sent_)) {
      throw std::runtime_error("cannot send the loopback fence datagram");
    }
    pollfd ready{.fd = fd_, .events = POLLIN, .revents = 0};
    std::uint32_t received = 0;
    if (::poll(&ready, 1, kDeliveryTimeoutMs) != 1 ||
        ::recv(fd_, &received, sizeof(received), 0) != sizeof(received) ||
        received != sent_) {
      throw std::runtime_error("the loopback fence datagram did not return");
    }
  }

 private:
  int fd_;
  sockaddr_in address_{};
  std::uint32_t sent_{0};
};

// One 20 ms step of each host, each reading all that the other has sent.
void StepBoth(testing::Sim& sim_a, testing::Sim& sim_b, LoopbackFence& fence) {
  sim_a.step(20ms);
  fence.Wait();
  sim_b.step(20ms);
  fence.Wait();
}

struct EgoPoseProducer {
  explicit EgoPoseProducer(Node& n)
      : pub{n.publish<world::Pose3d>("/ego_pose3d/state")} {}
  Publisher<world::Pose3d> pub;
};

struct WorldObserver {
  explicit WorldObserver(Node& n)
      : node{n},
        ws_sub{n.subscribe<world::WorldState>(
            "/world/state",
            [this](const world::WorldState& msg) {
              last_ws = msg;
              ws_publish_time =
                  node.now() - detail::NodeDetail::subscription_age(node, 0);
              ++ws_count;
            })},
        det_sub{n.subscribe<world::ObjectDetectionFrame>(
            "/vision/event/detections",
            [this](const world::ObjectDetectionFrame& msg) {
              last_det = msg;
              det_publish_time =
                  node.now() - detail::NodeDetail::subscription_age(node, 1);
              ++det_count;
            })} {}
  Node& node;
  Subscription<world::WorldState> ws_sub;
  Subscription<world::ObjectDetectionFrame> det_sub;
  world::WorldState last_ws{};
  world::ObjectDetectionFrame last_det{};
  Time ws_publish_time{};
  Time det_publish_time{};
  std::size_t ws_count{0};
  std::size_t det_count{0};
};

struct VisionAndWorldProducer {
  explicit VisionAndWorldProducer(Node& n)
      : node{n},
        ego_sub{n.subscribe<world::Pose3d>(
            "/ego_pose3d/state",
            [this](const world::Pose3d& msg) {
              last_ego = msg;
              ego_publish_time =
                  node.now() - detail::NodeDetail::subscription_age(node, 0);
              ++ego_count;
            })},
        ws_pub{n.publish<world::WorldState>("/world/state")},
        det_pub{n.publish<world::ObjectDetectionFrame>(
            "/vision/event/detections")} {}
  Node& node;
  Subscription<world::Pose3d> ego_sub;
  Publisher<world::WorldState> ws_pub;
  Publisher<world::ObjectDetectionFrame> det_pub;
  world::Pose3d last_ego{};
  Time ego_publish_time{};
  std::size_t ego_count{0};
};

// REQ-SAFE-27: Startup refuses /hw/*, target lanes, overlapping/duplicate
// topics, and non-canonical topics in both live and Pass-1 --describe modes.
TEST(RtmsUdpLoopbackTest, StartupRefusesHwTargetLaneAndBadTopics) {
  const auto [port_a, port_b] = TwoFreeUdpPorts();

  const auto expect_refused = [&](std::string_view export_list,
                                  std::string_view import_list,
                                  bool describing) {
    const std::string toml =
        MakeConfigToml(port_a, port_b, "", export_list, import_list);
    auto sim = testing::Sim::FromToml(toml);
    const std::string& cfg_path = detail::SimAccess::config_path(sim);
    const auto cfg = std::make_shared<const config::RobotConfig>(
        config::ParseRobotConfig(cfg_path));
    event::SimulationEnvironment env;
    event::SimulatedEventLoop<> loop{env};
    detail::LoopPortFor<event::SimulatedEventLoop<>> port{loop};
    auto node = detail::NodeAccess::create(detail::NodeSetup{
        .name = "rtms_udp",
        .config_path = cfg_path,
        .config = cfg,
        .simulation = true,
        .describing = describing,
        .loop = &port,
        .graph = []() -> const detail::DeclaredGraph* { return nullptr; },
    });
    EXPECT_THROW((void)RtmsUdpNode(*node), std::invalid_argument);
  };

  for (const bool describing : {false, true}) {
    expect_refused("\"/hw/state\"", "", describing);
    expect_refused("", "\"/hw/request/drivetrain\"", describing);
    expect_refused("\"/drivetrain/target/teleop\"", "", describing);
    expect_refused("", "\"/drivetrain/target/auto\"", describing);
    expect_refused("\"/world/state\", \"/world/state\"", "", describing);
    expect_refused("", "\"/world/state\", \"/world/state\"", describing);
    expect_refused("\"/world/state\"", "\"/world/state\"", describing);
    expect_refused("\"bad_relative\"", "", describing);
  }

  // Valid Pass-1 --describe succeeds with graph == nullptr without opening UDP.
  {
    const std::string toml = MakeConfigToml(
        port_a, port_b, "", "\"/ego_pose3d/state\"", "\"/world/state\"");
    auto sim = testing::Sim::FromToml(toml);
    const std::string& cfg_path = detail::SimAccess::config_path(sim);
    const auto cfg = std::make_shared<const config::RobotConfig>(
        config::ParseRobotConfig(cfg_path));
    event::SimulationEnvironment env;
    event::SimulatedEventLoop<> loop{env};
    detail::LoopPortFor<event::SimulatedEventLoop<>> port{loop};
    auto node = detail::NodeAccess::create(detail::NodeSetup{
        .name = "rtms_udp",
        .config_path = cfg_path,
        .config = cfg,
        .simulation = true,
        .describing = true,
        .loop = &port,
        .graph = []() -> const detail::DeclaredGraph* { return nullptr; },
    });
    RtmsUdpNode relay_node(*node);
    EXPECT_FALSE(relay_node.live_opened());
    EXPECT_FALSE(relay_node.link().IsOpen());
    EXPECT_TRUE(detail::NodeAccess::reads_graph(*node));
  }
}

// REQ-CONTRACT-03, REQ-RT-06, REQ-SAFE-27: Bidirectional loopback over real UDP
// sockets between two independent Sim timelines (+10 s clock offset),
// including multi-chunk WorldState & ObjectDetectionFrame, LintGraph relay
// validation, peer restart boot_id recovery, and AllocationProbe check.
TEST(RtmsUdpLoopbackTest, BidirectionalMultiChunkFailoverAndZeroAlloc) {
  const auto [port_a, port_b] = TwoFreeUdpPorts();

  const std::string toml_a = MakeConfigToml(
      port_a, port_b, "[subsystems.ego_pose3d]\n[subsystems.world_observer]\n",
      "\"/ego_pose3d/state\"",
      "\"/world/state\", \"/vision/event/detections\"");
  const std::string toml_b =
      MakeConfigToml(port_b, port_a, "[subsystems.vision_world]\n",
                     "\"/world/state\", \"/vision/event/detections\"",
                     "\"/ego_pose3d/state\"");

  auto sim_a = testing::Sim::FromToml(toml_a);
  // Advance sim_a by 10 s before adding nodes so sim_a - sim_b = +10 s.
  sim_a.step(10s);
  auto& ego_prod = sim_a.add<EgoPoseProducer>("ego_pose3d");
  auto& world_obs = sim_a.add<WorldObserver>("world_observer");
  auto& udp_a = sim_a.add<RtmsUdpNode>("rtms_udp");

  auto sim_b = testing::Sim::FromToml(toml_b);
  auto& vision_world = sim_b.add<VisionAndWorldProducer>("vision_world");
  auto& udp_b = sim_b.add<RtmsUdpNode>("rtms_udp");

  ASSERT_TRUE(udp_a.live_opened());
  ASSERT_TRUE(udp_b.live_opened());

  // Verify relay_topics() on both hosts.
  EXPECT_EQ(detail::NodeAccess::relay_topics(sim_a.node("rtms_udp")),
            (std::vector<std::string_view>{"/world/state",
                                           "/vision/event/detections"}));
  EXPECT_EQ(detail::NodeAccess::relay_topics(sim_b.node("rtms_udp")),
            (std::vector<std::string_view>{"/ego_pose3d/state"}));

  // Step both loops so ClockPing/ClockPong converges over loopback UDP.
  LoopbackFence fence;
  for (int i = 0; i < 6; ++i) {
    StepBoth(sim_a, sim_b, fence);
  }
  const auto st_a = sim_a.latest<::rtms_udp::RtmsUdpStatus>("/rtms_udp/status");
  const auto st_b = sim_b.latest<::rtms_udp::RtmsUdpStatus>("/rtms_udp/status");
  ASSERT_TRUE(st_a.has_value());
  ASSERT_TRUE(st_b.has_value());
  EXPECT_TRUE(st_a->clock_synced());
  EXPECT_TRUE(st_b->clock_synced());
  EXPECT_TRUE(st_a->peer_alive());
  EXPECT_TRUE(st_b->peer_alive());
  EXPECT_FALSE(st_a->alert_warning_peer_offline());
  EXPECT_FALSE(st_a->alert_error_clock_unsynced());

  // Publish Pose3d (112 B) from A -> B, and multi-chunk WorldState (2072 B) +
  // ObjectDetectionFrame (1432 B) from B -> A.
  world::Pose3d ego{};
  ego.mutate_sample_time_ns(static_cast<std::uint64_t>(sim_a.now().nanos()));
  ego.mutate_x_m(3.25);
  ego.mutate_y_m(-1.5);
  ego.mutate_z_m(0.4);
  ego_prod.pub.send(ego);

  world::WorldState ws{};
  ws.mutate_sample_time_ns(static_cast<std::uint64_t>(sim_b.now().nanos()));
  ws.mutate_object_count(2);
  world::WorldObject obj0{};
  obj0.mutate_track_id(7);
  obj0.mutate_object_class(world::ObjectClass::GamePiece);
  obj0.mutate_tracking_state(world::TrackingState::Confirmed);
  obj0.mutate_x_m(1.0F);
  obj0.mutate_y_m(2.0F);
  obj0.mutate_last_seen_ns(
      static_cast<std::uint64_t>(sim_b.now().nanos() - 5'000'000));
  ws.mutable_objects()->Mutate(0, obj0);

  world::WorldObject obj1{};
  obj1.mutate_track_id(8);
  obj1.mutate_object_class(world::ObjectClass::RobotBlue);
  obj1.mutate_last_seen_ns(0ULL);
  ws.mutable_objects()->Mutate(1, obj1);
  vision_world.ws_pub.send(ws);

  world::ObjectDetectionFrame det{};
  det.mutate_sample_time_ns(static_cast<std::uint64_t>(sim_b.now().nanos()));
  det.mutate_detection_count(1);
  world::ObjectDetection det0{};
  det0.mutate_class_id(11);
  det0.mutate_object_class(world::ObjectClass::GamePiece);
  det0.mutate_confidence_frac(0.88F);
  det0.mutate_depth_m(2.0F);
  det0.mutate_valid(true);
  det.mutable_detections()->Mutate(0, det0);
  vision_world.det_pub.send(det);

  for (int i = 0; i < 4; ++i) {
    StepBoth(sim_a, sim_b, fence);
  }

  ASSERT_EQ(vision_world.ego_count, 1u);
  EXPECT_DOUBLE_EQ(vision_world.last_ego.x_m(), 3.25);
  EXPECT_NEAR(static_cast<double>(vision_world.last_ego.sample_time_ns()),
              static_cast<double>(sim_b.now().nanos()), 100'000'000.0);

  ASSERT_EQ(world_obs.ws_count, 1u);
  EXPECT_EQ(world_obs.last_ws.object_count(), 2u);
  EXPECT_EQ(world_obs.last_ws.objects()->Get(0)->track_id(), 7u);
  EXPECT_FLOAT_EQ(world_obs.last_ws.objects()->Get(0)->x_m(), 1.0F);
  EXPECT_EQ(world_obs.last_ws.objects()->Get(1)->last_seen_ns(), 0ULL);
  EXPECT_GT(world_obs.last_ws.sample_time_ns(), 10'000'000'000ULL);
  EXPECT_GT(world_obs.last_ws.objects()->Get(0)->last_seen_ns(),
            9'900'000'000ULL);

  ASSERT_EQ(world_obs.det_count, 1u);
  EXPECT_EQ(world_obs.last_det.detection_count(), 1u);
  EXPECT_EQ(world_obs.last_det.detections()->Get(0)->class_id(), 11u);

  // Hot-path zero heap allocations check.
  if (testing::AllocationProbe::Unsupported().empty()) {
    testing::AllocationProbe probe;
    probe.start();
    ego_prod.pub.send(ego);
    vision_world.ws_pub.send(ws);
    StepBoth(sim_a, sim_b, fence);
    StepBoth(sim_a, sim_b, fence);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }

  // Peer kill & restart failover: remove Host B's rtms_udp, advance past
  // sync_stale_timeout_us, then recreate Host B's rtms_udp (new boot_id).
  const std::uint32_t old_boot_b = udp_b.relay()->local_boot_id();
  sim_b.remove("rtms_udp");
  for (int i = 0; i < 12; ++i) {
    sim_a.step(20ms);
  }
  const auto st_offline =
      sim_a.latest<::rtms_udp::RtmsUdpStatus>("/rtms_udp/status");
  ASSERT_TRUE(st_offline.has_value());
  EXPECT_FALSE(st_offline->peer_alive());
  EXPECT_FALSE(st_offline->clock_synced());
  EXPECT_TRUE(st_offline->alert_warning_peer_offline());

  auto& udp_b2 = sim_b.add<RtmsUdpNode>("rtms_udp");
  EXPECT_NE(udp_b2.relay()->local_boot_id(), 0u);
  if (udp_b2.relay()->local_boot_id() == old_boot_b) {
    // Re-add if random_device happened to collide.
    sim_b.remove("rtms_udp");
    sim_b.add<RtmsUdpNode>("rtms_udp");
  }
  for (int i = 0; i < 6; ++i) {
    StepBoth(sim_a, sim_b, fence);
  }
  const auto st_recovered =
      sim_a.latest<::rtms_udp::RtmsUdpStatus>("/rtms_udp/status");
  ASSERT_TRUE(st_recovered.has_value());
  EXPECT_TRUE(st_recovered->peer_alive());
  EXPECT_TRUE(st_recovered->clock_synced());
  EXPECT_FALSE(st_recovered->alert_warning_peer_offline());
  EXPECT_GE(st_recovered->peer_boot_resets_count(), 1u);

  vision_world.ws_pub.send(ws);
  for (int i = 0; i < 3; ++i) {
    StepBoth(sim_a, sim_b, fence);
  }
  EXPECT_GE(world_obs.ws_count, 2u);
}

// REQ-RT-06, REQ-CONTRACT-03: Verifies RealtimeEventLoop watch_fd wakes on an
// incoming UDP datagram and delivers via NodeAccess::publisher_send_at with
// translated publish_time_ns.
TEST(RtmsUdpLoopbackTest,
     RealtimeWatchFdWakesOnUdpAndPublishesAtTranslatedTime) {
  const auto [port_a, port_b] = TwoFreeUdpPorts();
  const std::string toml_a = MakeConfigToml(
      port_a, port_b, "[subsystems.world_observer]\n", "", "\"/world/state\"");
  auto sim_cfg = testing::Sim::FromToml(toml_a);
  const std::string& cfg_path = detail::SimAccess::config_path(sim_cfg);
  const auto cfg = std::make_shared<const config::RobotConfig>(
      config::ParseRobotConfig(cfg_path));

  event::RealtimeEventLoop<>::Options rt_opts;
  rt_opts.delivery = event::Delivery::ON_PUBLISH;
  event::RealtimeEventLoop<> rt_loop{rt_opts};
  detail::LoopPortFor<event::RealtimeEventLoop<>> rt_port{rt_loop};
  std::int64_t start_ns = 0;

  const std::string topic = "/world/state";
  ::shm_unlink("/world.state");
  ::shm_unlink("/rtms_udp.status");
  auto obs_node = detail::NodeAccess::create(detail::NodeSetup{
      .name = "world_observer",
      .config_path = cfg_path,
      .config = cfg,
      .simulation = true,
      .loop = &rt_port,
  });

  std::size_t received_count = 0;
  std::int64_t received_publish_ns = 0;
  world::WorldState received_ws{};
  detail::NodeDetail::add_subscription(
      *obs_node, topic, sizeof(world::WorldState), kMessageAlignment,
      schema::Of<world::WorldState>(), /*optional=*/false,
      [&](const void* payload) {
        std::memcpy(&received_ws, payload, sizeof(received_ws));
        received_publish_ns =
            (obs_node->now() -
             detail::NodeDetail::subscription_age(*obs_node, 0))
                .nanos();
        ++received_count;
        rt_loop.exit();
      },
      /*prompt=*/true);

  const introspect::Description obs_desc = detail::DescribeNode(
      *obs_node, "//frc/world_observer:node", rt_loop.manifest(), {});
  detail::DeclaredGraph graph{obs_desc};

  auto rtms_node = detail::NodeAccess::create(detail::NodeSetup{
      .name = "rtms_udp",
      .config_path = cfg_path,
      .config = cfg,
      .simulation = true,
      .loop = &rt_port,
      .graph = [&graph]() -> const detail::DeclaredGraph* { return &graph; },
  });
  RtmsUdpNode udp_node{*rtms_node, /*local_boot_id=*/777};

  const introspect::Description rtms_desc = detail::DescribeNode(
      *rtms_node, "//talOS/rtms_udp:rtms_udp_node", rt_loop.manifest(), {});
  const auto diags = introspect::naming::LintGraph({
      {obs_desc.name, obs_desc.target, obs_desc.sources},
      {rtms_desc.name, rtms_desc.target, rtms_desc.sources},
  });
  EXPECT_FALSE(introspect::naming::HasError(diags));

  // Standalone peer UdpLink + Relay on port_b -> port_a.
  UdpLink peer_link;
  ASSERT_TRUE(peer_link.Open("127.0.0.1", port_b, "127.0.0.1", port_a));

  constexpr std::uint64_t kPeerAheadUs = 50'000'000ULL;
  Relay peer_relay{Relay::Options{.local_boot_id = 888},
                   [&](std::span<const std::uint8_t> dgram) {
                     return peer_link.Send(dgram);
                   },
                   [](std::size_t, std::span<const std::byte>, std::int64_t) {
                     return true;
                   }};
  const auto world_schema = schema::Of<world::WorldState>();
  const std::size_t exp_idx = peer_relay.AddExportTopic(
      topic, world_schema.hash, sizeof(world::WorldState));

  bool pong_sent = false;
  bool data_sent = false;
  int tick_count = 0;
  std::uint64_t sent_sample_ns = 0;
  obs_node->every(10ms, [&] {
    if (++tick_count >= 50) {
      rt_loop.exit();
      return;
    }
    const std::int64_t now_ns = obs_node->now().nanos();
    if (start_ns == 0) {
      start_ns = now_ns;
    }
    const std::uint64_t local_now_us =
        static_cast<std::uint64_t>(now_ns / 1000);
    const std::uint64_t peer_now_us = local_now_us + kPeerAheadUs;

    std::span<const std::uint8_t> dgram;
    while (peer_link.Receive(dgram) == UdpReceiveStatus::kOk) {
      peer_relay.OnDatagramReceived(dgram, peer_now_us);
      pong_sent = true;
    }
    if (pong_sent && !data_sent &&
        udp_node.relay()->clock_estimator().accuracy_valid() &&
        udp_node.relay()->PeerAlive(local_now_us)) {
      sent_sample_ns = (peer_now_us - 5'000ULL) * 1000ULL;
      world::WorldState ws{};
      ws.mutate_sample_time_ns(sent_sample_ns);
      ws.mutate_object_count(1);
      world::WorldObject obj{};
      obj.mutate_track_id(42);
      obj.mutate_object_class(world::ObjectClass::GamePiece);
      obj.mutate_last_seen_ns(sent_sample_ns - 5'000'000ULL);
      ws.mutable_objects()->Mutate(0, obj);
      ASSERT_TRUE(peer_relay.ExportMessage(
          exp_idx, std::as_bytes(std::span{&ws, std::size_t{1}}), peer_now_us,
          peer_now_us));
      data_sent = true;
    }
  });

  detail::NodeAccess::start(*obs_node);
  detail::NodeAccess::start(*rtms_node);

  rt_loop.run();

  ::shm_unlink("/world.state");
  ::shm_unlink("/rtms_udp.status");

  EXPECT_TRUE(data_sent);
  ASSERT_GT(start_ns, 0);
  EXPECT_EQ(received_count, 1u);
  EXPECT_EQ(received_ws.objects()->Get(0)->track_id(), 42u);
  // Peer clock is +50 s ahead of local monotonic clock; translated timestamps
  // must map back near local `start_ns`.
  EXPECT_GE(received_ws.sample_time_ns(),
            static_cast<std::uint64_t>(start_ns - 20'000'000LL));
  EXPECT_LE(received_ws.sample_time_ns(),
            static_cast<std::uint64_t>(start_ns + 500'000'000LL));
  EXPECT_GE(received_publish_ns, start_ns);
  EXPECT_LE(received_publish_ns, start_ns + 500'000'000LL);
  (void)sent_sample_ns;
}

// REQ-RT-06, REQ-CONTRACT-03: Verifies RtmsUdpNode reopens a broken UDP socket
// (EBADF via SendErrorNeedsNewSocket/ReceiveErrorNeedsNewSocket), re-registers
// the new fd in RealtimeEventLoop via replace_watch_fd, and recovers live data.
TEST(RtmsUdpLoopbackTest, RealtimeWatchFdReopensBrokenSocketAndRecovers) {
  const auto [port_a, port_b] = TwoFreeUdpPorts();
  const std::string toml_a = MakeConfigToml(
      port_a, port_b, "[subsystems.world_observer]\n", "", "\"/world/state\"");
  auto sim_cfg = testing::Sim::FromToml(toml_a);
  const std::string& cfg_path = detail::SimAccess::config_path(sim_cfg);
  const auto cfg = std::make_shared<const config::RobotConfig>(
      config::ParseRobotConfig(cfg_path));

  event::RealtimeEventLoop<>::Options rt_opts;
  rt_opts.delivery = event::Delivery::ON_PUBLISH;
  event::RealtimeEventLoop<> rt_loop{rt_opts};
  detail::LoopPortFor<event::RealtimeEventLoop<>> rt_port{rt_loop};

  const std::string topic = "/world/state";
  ::shm_unlink("/world.state");
  ::shm_unlink("/rtms_udp.status");
  auto obs_node = detail::NodeAccess::create(detail::NodeSetup{
      .name = "world_observer",
      .config_path = cfg_path,
      .config = cfg,
      .simulation = true,
      .loop = &rt_port,
  });

  std::size_t received_count = 0;
  std::uint32_t last_track_id = 0;
  detail::NodeDetail::add_subscription(
      *obs_node, topic, sizeof(world::WorldState), kMessageAlignment,
      schema::Of<world::WorldState>(), /*optional=*/false,
      [&](const void* payload) {
        world::WorldState ws{};
        std::memcpy(&ws, payload, sizeof(ws));
        last_track_id = ws.objects()->Get(0)->track_id();
        ++received_count;
        if (last_track_id == 99u) {
          rt_loop.exit();
        }
      },
      /*prompt=*/true);

  const introspect::Description obs_desc = detail::DescribeNode(
      *obs_node, "//frc/world_observer:node", rt_loop.manifest(), {});
  detail::DeclaredGraph graph{obs_desc};

  auto rtms_node = detail::NodeAccess::create(detail::NodeSetup{
      .name = "rtms_udp",
      .config_path = cfg_path,
      .config = cfg,
      .simulation = true,
      .loop = &rt_port,
      .graph = [&graph]() -> const detail::DeclaredGraph* { return &graph; },
  });
  RtmsUdpNode udp_node{*rtms_node, /*local_boot_id=*/779};

  UdpLink peer_link;
  ASSERT_TRUE(peer_link.Open("127.0.0.1", port_b, "127.0.0.1", port_a));

  Relay peer_relay{Relay::Options{.local_boot_id = 889},
                   [&](std::span<const std::uint8_t> dgram) {
                     return peer_link.Send(dgram);
                   },
                   [](std::size_t, std::span<const std::byte>, std::int64_t) {
                     return true;
                   }};
  const auto world_schema = schema::Of<world::WorldState>();
  const std::size_t exp_idx = peer_relay.AddExportTopic(
      topic, world_schema.hash, sizeof(world::WorldState));

  bool broke_socket = false;
  bool post_reopen_sent = false;
  int tick_count = 0;
  obs_node->every(10ms, [&] {
    if (++tick_count >= 150) {
      rt_loop.exit();
      return;
    }
    const std::uint64_t now_us =
        static_cast<std::uint64_t>(obs_node->now().nanos() / 1000);
    std::span<const std::uint8_t> dgram;
    while (peer_link.Receive(dgram) == UdpReceiveStatus::kOk) {
      peer_relay.OnDatagramReceived(dgram, now_us);
    }

    if (!broke_socket && udp_node.relay()->PeerAlive(now_us)) {
      // Simulate a wedged/dead underlying socket fd (produces EBADF on the
      // next Send/Receive, triggering SendErrorNeedsNewSocket -> Reopen()).
      ASSERT_EQ(::close(udp_node.link().fd()), 0);
      broke_socket = true;
      return;
    }

    if (broke_socket && !post_reopen_sent &&
        udp_node.socket_reopens_count() >= 1u &&
        udp_node.relay()->clock_estimator().accuracy_valid() &&
        udp_node.relay()->PeerAlive(now_us)) {
      world::WorldState ws{};
      ws.mutate_sample_time_ns(now_us * 1000ULL);
      ws.mutate_object_count(1);
      world::WorldObject obj{};
      obj.mutate_track_id(99);
      obj.mutate_object_class(world::ObjectClass::GamePiece);
      obj.mutate_last_seen_ns(now_us * 1000ULL);
      ws.mutable_objects()->Mutate(0, obj);
      ASSERT_TRUE(peer_relay.ExportMessage(
          exp_idx, std::as_bytes(std::span{&ws, std::size_t{1}}), now_us,
          now_us));
      post_reopen_sent = true;
    }
  });

  detail::NodeAccess::start(*obs_node);
  detail::NodeAccess::start(*rtms_node);

  rt_loop.run();

  ::shm_unlink("/world.state");
  ::shm_unlink("/rtms_udp.status");

  EXPECT_TRUE(broke_socket);
  EXPECT_GE(udp_node.socket_reopens_count(), 1u);
  EXPECT_TRUE(post_reopen_sent);
  EXPECT_EQ(received_count, 1u);
  EXPECT_EQ(last_track_id, 99u);
}

}  // namespace
}  // namespace talos::rtms_udp
