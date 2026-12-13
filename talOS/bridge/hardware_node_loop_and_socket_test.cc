// HardwareNode pass budgets, wake/poll loop arming, socket send/receive
// recovery and reopen cadence, registry liveness/log-gap reporting, and
// steady-state zero-allocation checks over loopback UDP (integration tier).

#include <fcntl.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <limits>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "node.h"
#include "talOS/bridge/hardware_node_test_helpers.h"
#include "talOS/bridge/node_test_support.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/hardware/merge.h"
#include "talOS/introspection/registry.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/process/process.h"
#include "talOS/process/test_support.h"
#include "talOS/protocol/udp_test_helpers.h"

namespace talos::hardware {
namespace {
using namespace bridge_test;  // NOLINT(google-build-using-namespace)
using talos::testing::ScopedTempDir;

// A burst beyond one Tick's receive budget is drained pass after pass
// without sleeping in between, until the window's datagram budget is spent:
// then the loop sleeps through input to the end of the window, and drains
// the rest after it. The old 1 ms poll took 32 datagrams a millisecond;
// this takes at most the 64 a 1000 us window allows, the requirement's
// numbers, asserted as such rather than as the constants that set them.
// REQ-RT-20
TEST(HardwareNodeTest, PassDrainsABacklogWithinItsCpuBudget) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  constexpr uint64_t kStartUs = 1'000'000;
  ASSERT_TRUE(InjectState(
      node, gateway, TrustState(NodeConfigId(cfg), 11, 1, 1000), kStartUs));
  // Many more than one pass takes, so the first pass after the sends finds
  // a full receive budget queued even where loopback delivery lags the send.
  constexpr uint64_t kBurst = 100;
  driver_station::DriverStationData data{};
  data.boot_id = 11;
  std::array<uint8_t, 256> bytes{};
  for (uint64_t i = 1; i <= kBurst; ++i) {
    data.sample_time_us = 1000 + i;
    const std::size_t size = driver_station::Encode(data, bytes);
    ASSERT_EQ(gateway.SendFrame(protocol::FrameType::kDriverStation, 0,
                                kStartUs, bytes.data(), size),
              protocol::UdpStatus::kOk);
  }
  constexpr auto kReceiveBudget =
      static_cast<uint64_t>(HardwareNode::kReceiveBudget);
  uint64_t now_us = kStartUs + 1;
  uint64_t in_window = 0;
  bool saw_full_receive = false;
  bool saw_spent = false;
  const bool drained = WaitFor([&] {
    const uint64_t before = node.driver_station_packets_received();
    const HardwareNode::Wait wait = node.Pass(now_us);
    const uint64_t received = node.driver_station_packets_received() - before;
    in_window += received;
    EXPECT_LE(in_window, 64u) << "at " << now_us;
    if (wait.ignore_input) {
      saw_spent = true;
      EXPECT_GT(wait.until_us, now_us);
      EXPECT_LE(wait.until_us, now_us + 1000);
      now_us = wait.until_us;
      in_window = 0;
    } else if (received == kReceiveBudget) {
      saw_full_receive = true;
      EXPECT_EQ(wait.until_us, now_us) << "slept with datagrams queued";
    }
    return node.driver_station_packets_received() == kBurst;
  });
  ASSERT_TRUE(drained) << node.driver_station_packets_received() << " of "
                       << kBurst;
  EXPECT_TRUE(saw_full_receive);
  EXPECT_TRUE(saw_spent);
  EXPECT_GE(node.wakeups().throttled, 1u);
}

// A node publishing requests without pause (rejected ones here, on the
// drivetrain's topic) cannot hold the bridge, the highest-priority loop,
// runnable: each window allows kPassBudget passes before the loop sleeps
// through input to the window's end. Each pass costs kPassCostUs of
// simulated time, and every wait the flood would cut short at once. Duties
// are not delayed: the intake's heartbeats, its owner timeout's neutral
// command and each /hw/status go out at their instants, at most one pass
// late. The windows start mid-way between statuses, so a status falls in a
// window's sleep and must end it.
// REQ-SAFE-15
// REQ-RT-20
TEST(HardwareNodeTest, AFloodOfRequestsIsHeldToThePassBudget) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint16_t roller = cfg.subsystems.at("intake").motors[0];
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  constexpr uint64_t kStartUs = 1'000'000;
  ASSERT_TRUE(InjectState(
      node, gateway, TrustState(NodeConfigId(cfg), 11, 1, 1000), kStartUs));
  ipc::Publisher<Packet> intake{RequestTopic("intake")};
  ipc::Publisher<Packet> drivetrain{RequestTopic("drivetrain")};
  ipc::Subscriber<bridge::BridgeStatus> statuses{
      bridge::topics::kStatus,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST}};
  while (statuses.read()) {
  }
  Command rejected{};
  rejected.config_id = NodeConfigId(cfg) + 1;

  constexpr uint64_t kRequestUs = kStartUs + 7500;
  constexpr uint64_t kFloodUs = 100'000;
  constexpr uint64_t kPassCostUs = 10;
  PublishCommand(intake, IntakeRequest(cfg, 4.0));
  uint64_t now_us = kRequestUs;
  const uint64_t passes_before = node.wakeups().passes;
  const uint64_t rejected_before = node.identity_rejected();
  std::vector<uint64_t> status_us;
  while (now_us < kRequestUs + kFloodUs) {
    PublishCommand(drivetrain, rejected);
    const HardwareNode::Wait wait = node.Pass(now_us);
    if (statuses.read()) status_us.push_back(now_us);
    now_us = wait.ignore_input ? std::max(wait.until_us, now_us + kPassCostUs)
                               : now_us + kPassCostUs;
  }
  const uint64_t passes = node.wakeups().passes - passes_before;
  EXPECT_EQ(node.identity_rejected() - rejected_before, passes)
      << "a pass that did not read the flood";
  // 8 passes a 1000 us window (the requirement's numbers, not the constants
  // that set them), plus one pass per duty that ends a sleep early (100 ms:
  // 5 statuses, 3 heartbeats or the neutral, a probe retry; the registry's
  // liveness rides the passes); unbudgeted, the flood makes
  // kFloodUs / kPassCostUs.
  const uint64_t windows = (kFloodUs / 1000) + 1;
  EXPECT_LE(passes, (windows * 8) + 10)
      << passes << " passes, " << node.wakeups().throttled << " throttled";

  std::vector<SentCommand> commands;
  while (const auto sent = NextCommand(gateway)) {
    commands.push_back(*sent);
    if (MotorOf(sent->command, roller).mode == Mode::kNeutral) break;
  }
  const uint64_t heartbeat_us = node.heartbeat_us();
  const uint64_t timeout_us =
      OwnerTimeoutUs(5000, cfg.hardware.command_timeout_us);
  const std::array<uint64_t, 4> due_us = {kRequestUs, kRequestUs + heartbeat_us,
                                          kRequestUs + (2 * heartbeat_us),
                                          kRequestUs + timeout_us + 1};
  ASSERT_EQ(commands.size(), due_us.size());
  for (std::size_t i = 0; i < commands.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_GE(commands[i].sent_us, due_us[i]);
    EXPECT_LE(commands[i].sent_us, due_us[i] + kPassCostUs);
  }
  ASSERT_EQ(status_us.size(), 5u);
  for (std::size_t i = 0; i < status_us.size(); ++i) {
    const uint64_t status_due_us = kStartUs + ((i + 1) * 20'000);
    EXPECT_GE(status_us[i], status_due_us) << i;
    EXPECT_LE(status_us[i], status_due_us + kPassCostUs) << i;
  }
}

WakeReceiver NoDescriptorsLeft() {
  throw std::system_error(EMFILE, std::generic_category(),
                          "talos wake receiver: socket");
}

// A bridge that cannot build its wake receiver (out of descriptors) still
// runs: it says so on stderr, counts it, and polls its inputs every kRetryUs
// where it would otherwise sleep until its next duty (here its longest
// wait, 10 ms on).
// REQ-RT-20
TEST(HardwareNodeTest, WithoutAWakeReceiverTheBridgePollsItsInputs) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  constexpr uint64_t kStartUs = 1'000'000;
  node.Pass(kStartUs);  // The first pass's duties: probe, status, registry.

  node.set_seams({.make_wake_receiver = &NoDescriptorsLeft});
  ::testing::internal::CaptureStderr();
  EXPECT_FALSE(node.OpenWaits());
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(node.wakeups().wait_fallbacks, 1u);
  EXPECT_NE(stderr_text.find(std::strerror(EMFILE)), std::string::npos)
      << stderr_text;
  EXPECT_EQ(node.Pass(kStartUs + 100).until_us, kStartUs + 1100);

  node.set_seams({});
  ASSERT_TRUE(node.OpenWaits());
  EXPECT_EQ(node.Pass(kStartUs + 200).until_us, kStartUs + 10'200);
  node.CloseWaits();
}

bool NeverCaughtUp(ipc::Subscriber<Packet>& /*subscriber*/) { return false; }

// An arm that keeps reporting unread data no read returns (a read the
// writer keeps tearing) holds the loop awake for kMaxIdlePasses passes, then
// the loop waits for its next duty anyway: it cannot spin. Each request
// topic whose failed arm the guard stops holding the loop awake counts once
// in stalled_arms, which reaches the bridge's registry row,
// stays stalled across subsequent passes without re-spinning, and arms fresh
// again once a read returns a request from that topic.
// REQ-RT-20, REQ-OPS-43
TEST(HardwareNodeTest, AnArmThatNeverCatchesUpCannotSpinTheLoop) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  const auto reader = introspect::RegistryReader::open();
  ASSERT_TRUE(reader.has_value());
  node.set_seams({.arm_request = &NeverCaughtUp});
  uint64_t now_us = 1'000'000;
  // `retries` immediate passes, then one that waits (the guard) until the time
  // it returns, where the next pass runs.
  const auto stall = [&node, &now_us](uint64_t retries) {
    for (uint64_t i = 0; i < retries; ++i, ++now_us) {
      EXPECT_EQ(node.Pass(now_us).until_us, now_us) << i;
    }
    const HardwareNode::Wait wait = node.Pass(now_us);
    EXPECT_FALSE(wait.ignore_input);
    EXPECT_GT(wait.until_us, now_us);
    const uint64_t waited_us = wait.until_us - now_us;
    now_us = wait.until_us;
    return waited_us;
  };
  EXPECT_EQ(stall(HardwareNode::kMaxIdlePasses), 10'000u);  // the longest wait
  // Both subsystems' arms (drivetrain, intake) stalled.
  EXPECT_EQ(node.wakeups().stalled_arms, 2u);
  // Once stalled, subsequent passes wait immediately (here until the next
  // 20 ms /hw/status duty) without re-spinning or recounting stalled_arms.
  EXPECT_EQ(stall(0), 10'000u - HardwareNode::kMaxIdlePasses);
  EXPECT_EQ(node.wakeups().stalled_arms, 2u) << "once per stall, not per pass";

  ipc::Publisher<Packet> intake{RequestTopic("intake")};
  Command request{};
  request.config_id = NodeConfigId(cfg);
  PublishCommand(intake, request);
  // Reading intake's request resets intake's StallGuard; its failed arm in the
  // same pass uses the first of its kMaxIdlePasses retries.
  EXPECT_EQ(node.Pass(now_us).until_us, now_us) << "read the request";
  ++now_us;
  EXPECT_GT(stall(HardwareNode::kMaxIdlePasses - 1), 0u);
  EXPECT_EQ(node.wakeups().stalled_arms, 3u) << "intake stalled again";

  node.PublishIntrospection();
  const auto bridge = LatestBridgeRow(*reader);
  ASSERT_TRUE(bridge.has_value());
  EXPECT_EQ(bridge->delivery_loss().stalled_arms, 3u);
}

// Each request subscriber tracks its own StallGuard via
// WakeChannelWait::arm_reader, so steady UDP State datagrams arriving on every
// tick must NOT reset a stalled request subscriber's guard or hide it from
// stalled_arms.
// REQ-RT-20, REQ-OPS-43
TEST(HardwareNodeTest, StalledRequestArmTripsUnderSteadyUdpTraffic) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  const auto reader = introspect::RegistryReader::open();
  ASSERT_TRUE(reader.has_value());
  node.set_seams({.arm_request = &NeverCaughtUp});

  uint64_t now_us = 1'000'000;
  uint64_t sample_us = 1'000;
  const uint64_t config_id = NodeConfigId(cfg);
  const auto pass_with_udp_state = [&]() {
    sample_us += 1'000;
    const uint64_t states_before = node.states_received();
    EXPECT_TRUE(
        SendState(link.gateway, TrustState(config_id, 11, 1, sample_us)));
    EXPECT_TRUE(DatagramQueued(node));
    const HardwareNode::Wait wait = node.Pass(now_us);
    EXPECT_EQ(node.states_received(), states_before + 1)
        << "each pass must consume a UDP datagram";
    return wait;
  };

  // kMaxIdlePasses retries, each consuming a real UDP datagram, then the next
  // pass trips both request subscribers' guards and waits instead of spinning.
  for (uint64_t i = 0; i < HardwareNode::kMaxIdlePasses; ++i, now_us += 2'000) {
    const HardwareNode::Wait wait = pass_with_udp_state();
    EXPECT_FALSE(wait.ignore_input) << i;
    EXPECT_EQ(wait.until_us, now_us) << i;
  }
  const HardwareNode::Wait tripped = pass_with_udp_state();
  EXPECT_FALSE(tripped.ignore_input);
  EXPECT_GT(tripped.until_us, now_us)
      << "stalled request arms must stop spinning even with UDP traffic";
  EXPECT_EQ(node.wakeups().stalled_arms, 2u);

  // Another pass with another UDP datagram stays stalled without recounting.
  now_us += 2'000;
  const HardwareNode::Wait still_stalled = pass_with_udp_state();
  EXPECT_FALSE(still_stalled.ignore_input);
  EXPECT_GT(still_stalled.until_us, now_us);
  EXPECT_EQ(node.wakeups().stalled_arms, 2u);

  node.PublishIntrospection();
  const auto bridge = LatestBridgeRow(*reader);
  ASSERT_TRUE(bridge.has_value());
  EXPECT_EQ(bridge->delivery_loss().stalled_arms, 2u);
}

// A UDP socket bound to `port` on every address, so binding the port again
// fails; -1 when it cannot be bound.
int HoldPort(uint16_t port) {
  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) return -1;
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_ANY);
  address.sin_port = htons(port);
  if (bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
    close(fd);
    return -1;
  }
  return fd;
}

struct ReceivedCommandFrame {
  uint64_t sequence{0};
  uint64_t sent_us{0};
  Command command{};
};

// The next hardware command frame the gateway receives, with its frame header
// sequence and send timestamp, skipping other frame types; nullopt after
// kReceiveHangBound (a bound on a hang only).
std::optional<ReceivedCommandFrame> NextCommandFrame(
    protocol::RuntimeUdpPeer& gateway) {
  protocol::DecodedFrame frame{};
  while (protocol::testing::ReceiveFrame(gateway, &frame) ==
         protocol::UdpStatus::kOk) {
    if (frame.header.type != protocol::FrameType::kHardwareCommand) continue;
    ReceivedCommandFrame received{
        frame.header.sequence, frame.header.monotonic_time_us, {}};
    if (!Decode(std::span<const uint8_t>{frame.payload, frame.payload_size},
                received.command)) {
      return std::nullopt;
    }
    return received;
  }
  return std::nullopt;
}

// A socket that can no longer send (shut down for writing: EPIPE, as from a
// macOS socket the kernel marked defunct around sleep and wake) is closed by
// the send that finds it and replaced on the same ports: the first attempt
// on the next Tick, any later one kReopenRetryUs after the last. Nothing is
// sent while it is closed, the duty that could not be sent goes out on the
// new socket, and outbound frame sequences increase strictly monotonically
// across the reopen (never resetting to 1, which would fail the gateway's
// replay gate). On macOS without SO_NOSIGPIPE that first send kills the test
// with SIGPIPE instead.
// REQ-RT-22
TEST(HardwareNodeTest, ASocketThatCannotSendIsReplacedAndFramesFlowAgain) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const uint16_t roller = cfg.subsystems.at("intake").motors[0];
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};

  constexpr uint64_t kStartUs = 1'000'000;
  node.Tick(kStartUs);
  ASSERT_EQ(ReceiveNextProbeUs(gateway), kStartUs);

  // Establish a live gateway state and send outbound commands before the
  // socket breaks so header.sequence advances well past 1 prior to reopen.
  ASSERT_TRUE(InjectState(node, gateway, TrustState(config_id, 11, 1, 1'000),
                          kStartUs + 1'000));
  ASSERT_GT(ReceiveConfigs(gateway), 0u);
  PublishCommand(intake_pub, IntakeRequest(cfg, 4.0));
  node.Tick(kStartUs + 2'000);
  const auto cmd_before_1 = NextCommandFrame(gateway);
  ASSERT_TRUE(cmd_before_1.has_value());
  EXPECT_GT(cmd_before_1->sequence, 1u);
  EXPECT_DOUBLE_EQ(MotorOf(cmd_before_1->command, roller).demand, 4.0);

  PublishCommand(intake_pub, IntakeRequest(cfg, 5.0));
  node.Tick(kStartUs + 3'000);
  const auto cmd_before_2 = NextCommandFrame(gateway);
  ASSERT_TRUE(cmd_before_2.has_value());
  EXPECT_GT(cmd_before_2->sequence, cmd_before_1->sequence);
  EXPECT_DOUBLE_EQ(MotorOf(cmd_before_2->command, roller).demand, 5.0);

  // The unanswered probe's retry, 100001 us on, finds the socket broken.
  ASSERT_EQ(shutdown(node.udp_fd(), SHUT_WR), 0);
  const uint64_t lost_us = kStartUs + 100'001;
  node.Tick(lost_us);
  EXPECT_EQ(node.udp_fd(), -1);
  EXPECT_EQ(node.socket_counters().last_send_error, EPIPE);
  // The first reopen is the next Tick's, kRetryUs (1 ms) on at the latest.
  const uint64_t first_us = lost_us + 1'000;
  EXPECT_EQ(node.NextDutyUs(lost_us), first_us);

  // It fails: another socket holds the port meanwhile.
  int holder = HoldPort(link.node_port);
  ASSERT_GE(holder, 0);
  node.Tick(first_us);
  EXPECT_EQ(node.udp_fd(), -1);
  Release(holder);

  // The port is free again, but no attempt is made before the retry.
  const uint64_t retry_us = first_us + HardwareNode::kReopenRetryUs;
  node.Tick(retry_us - 1);
  EXPECT_EQ(node.udp_fd(), -1);
  EXPECT_EQ(node.socket_counters().reopens, 0u);

  node.Tick(retry_us);
  EXPECT_GE(node.udp_fd(), 0);
  EXPECT_EQ(node.socket_counters().reopens, 1u);

  // Both the retried probe and the pending neutral command go out on the
  // replacement socket with header.sequence strictly above cmd_before_2.
  std::optional<uint64_t> probe_after_us;
  std::optional<uint64_t> probe_after_seq;
  std::optional<ReceivedCommandFrame> neutral_after;
  protocol::DecodedFrame frame{};
  while ((!probe_after_us || !neutral_after) &&
         protocol::testing::ReceiveFrame(gateway, &frame) ==
             protocol::UdpStatus::kOk) {
    if (frame.header.type == protocol::FrameType::kClockProbe) {
      probe_after_us = frame.header.monotonic_time_us;
      probe_after_seq = frame.header.sequence;
    } else if (frame.header.type == protocol::FrameType::kHardwareCommand) {
      ReceivedCommandFrame received{
          frame.header.sequence, frame.header.monotonic_time_us, {}};
      ASSERT_TRUE(
          Decode(std::span<const uint8_t>{frame.payload, frame.payload_size},
                 received.command));
      neutral_after = received;
    }
  }
  ASSERT_TRUE(probe_after_us.has_value());
  EXPECT_EQ(*probe_after_us, retry_us);
  EXPECT_GT(*probe_after_seq, cmd_before_2->sequence);
  ASSERT_TRUE(neutral_after.has_value());
  EXPECT_GT(neutral_after->sequence, cmd_before_2->sequence);
  EXPECT_GT(neutral_after->sequence, *probe_after_seq);
  EXPECT_EQ(MotorOf(neutral_after->command, roller).mode, Mode::kNeutral);

  // A fresh driving command after socket replacement keeps increasing the
  // sequence monotonically as well.
  const uint64_t fresh_sample_us = 202'001;
  ASSERT_TRUE(InjectState(node, gateway,
                          TrustState(config_id, 11, 1, fresh_sample_us),
                          retry_us + 1'000));
  Command after_req = IntakeRequest(cfg, 6.0);
  after_req.observed_time_us = fresh_sample_us;
  PublishCommand(intake_pub, after_req);
  node.Tick(retry_us + 2'000);
  const auto cmd_after = NextCommandFrame(gateway);
  ASSERT_TRUE(cmd_after.has_value());
  EXPECT_GT(cmd_after->sequence, neutral_after->sequence);
  EXPECT_DOUBLE_EQ(MotorOf(cmd_after->command, roller).demand, 6.0);
}

// Which send errors replace the socket. One the network clears by itself
// (the gateway's port closed, no interface yet, an ICMP host unreachable, a
// full interface queue) keeps it: nothing is reopened. One that every later
// send on the same socket repeats closes it, and the next Tick opens a new
// one: ENETUNREACH is what Linux returns once the socket's source address
// has left the host, even after a new address appears
// (UdpAddressChangeTest), EADDRNOTAVAIL what macOS returns. Either way the
// failed probe goes out kRetryUs (1 ms) later.
// REQ-RT-22
TEST(HardwareNodeTest, OnlyASendErrorTheSocketKeepsRepeatingReplacesIt) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  node.set_seams({.send_error = &TakeSendError});
  struct Row {
    int error;
    bool replaced;
  };
  uint64_t now_us = 1'000'000;
  uint64_t reopens = 0;
  for (const Row row : {Row{ECONNREFUSED, false}, Row{ENETDOWN, false},
                        Row{EHOSTUNREACH, false}, Row{ENOBUFS, false},
                        Row{ENETUNREACH, true}, Row{EADDRNOTAVAIL, true}}) {
    SCOPED_TRACE(std::strerror(row.error));
    pending_send_error = row.error;
    node.Tick(now_us);  // the probe is due, and fails
    EXPECT_EQ(node.socket_counters().last_send_error, row.error);
    EXPECT_EQ(node.udp_fd() < 0, row.replaced);
    // The loop wakes for it 1 ms later, not at the probe's next period.
    EXPECT_EQ(node.NextDutyUs(now_us), now_us + 1'000);
    node.Tick(now_us + 1'000);
    reopens += row.replaced ? 1 : 0;
    EXPECT_EQ(node.socket_counters().reopens, reopens);
    EXPECT_EQ(ReceiveNextProbeUs(gateway), now_us + 1'000);
    now_us += 200'000;  // past the next unanswered probe's retry
  }
}

// The reopen limit is per outage. A socket that sent again ended its
// outage, so a second loss 29 ms after the first reopen is replaced on the
// next pass too, not kReopenRetryUs after the last attempt: that wait would
// hold every command back for up to 100 ms, the whole command timeout.
// REQ-RT-22
TEST(HardwareNodeTest, EachSocketLossIsReplacedOnTheNextPass) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  node.set_seams({.send_error = &TakeSendError});

  // The first loss: the probe fails, and the next pass replaces the socket
  // and sends it.
  constexpr uint64_t kLostUs = 1'000'000;
  pending_send_error = EPIPE;
  node.Tick(kLostUs);
  ASSERT_EQ(node.udp_fd(), -1);
  ASSERT_EQ(node.NextDutyUs(kLostUs), kLostUs + 1'000);
  node.Tick(kLostUs + 1'000);
  ASSERT_GE(node.udp_fd(), 0);
  ASSERT_EQ(node.socket_counters().reopens, 1u);
  const auto probe = ReceiveNextProbeUs(gateway);
  ASSERT_EQ(probe, kLostUs + 1'000);

  // The gateway answers it, so the next probe is due 20 ms after it.
  auto state = TrustState(NodeConfigId(cfg), 11, 1, 1'000);
  state.clock_probe_time_us = *probe;
  ASSERT_TRUE(InjectState(node, gateway, state, kLostUs + 2'000));

  // The second loss, on that probe.
  const uint64_t second_us = kLostUs + 30'000;
  pending_send_error = EPIPE;
  node.Tick(second_us);
  ASSERT_EQ(node.udp_fd(), -1);
  ASSERT_EQ(node.socket_counters().last_send_error, EPIPE);
  EXPECT_EQ(node.NextDutyUs(second_us), second_us + 1'000);
  node.Tick(second_us + 1'000);
  ASSERT_GE(node.udp_fd(), 0);
  EXPECT_EQ(node.socket_counters().reopens, 2u);
  EXPECT_EQ(ReceiveNextProbeUs(gateway), second_us + 1'000);
}

int UnreachableRecvError() { return ENETUNREACH; }

// A socket that sends but never hears the gateway has not ended its outage.
// A router answering every datagram with ICMP net-unreachable lets each new
// socket's send succeed, then fails its next receive with ENETUNREACH, which
// replaces it. For one second of 1 ms passes the route is tried at most once
// per kReopenRetryUs (attempts at +1 ms, +101 ms, ..., +901 ms), and the
// outage is reported on stderr once, not twice per cycle from the loop.
// REQ-RT-22
TEST(HardwareNodeTest, ASocketThatSendsButNeverHearsKeepsTheReopenLimit) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  node.set_seams({.recv_error = &UnreachableRecvError});

  constexpr uint64_t kLostUs = 1'000'000;
  ::testing::internal::CaptureStderr();
  for (uint64_t now_us = kLostUs; now_us < kLostUs + 1'000'000;
       now_us += 1'000) {
    node.Tick(now_us);
  }
  const std::string text = ::testing::internal::GetCapturedStderr();
  // Every send succeeded (the probe and its retries); every receive failed.
  EXPECT_EQ(node.socket_counters().send_failures, 0u);
  EXPECT_GE(node.socket_counters().recv_failures, 10u);
  EXPECT_EQ(node.socket_counters().reopen_attempts, 10u);
  EXPECT_EQ(node.socket_counters().reopens, 10u);
  EXPECT_EQ(CountOccurrences(text, "UDP socket to the gateway"), 1u) << text;
}

// This process's bridge row's heartbeat in the live registry, which a
// liveness sample stamps; 0 while it has no row.
std::int64_t BridgeHeartbeat(const introspect::RegistryReader& reader) {
  const auto row = LatestBridgeRow(reader);
  return row ? row->heartbeat_monotonic_ns : 0;
}

}  // namespace

// node.cc: tests only, applied to the options of the bridge's --log, and
// whether its full registry sample copies the log's flags.
extern std::function<void(event::log::LogWriterOptions&)> log_options_for_test;
extern bool copy_log_flags_for_test;

namespace {

// Whether this process's newest bridge row in the live registry has
// kFlagLogGap.
bool BridgeHasLogGap(const introspect::RegistryReader& reader) {
  const auto row = LatestBridgeRow(reader);
  return row && row->log_gap();
}

// A bridge with a --log whose writer is held before its first write, so
// its two chunks (each sized for the largest record, a hardware packet)
// fill with /hw/status records and the log opens a gap; its full registry
// samples copy no log flag meanwhile, so the row's kFlagLogGap can only be
// the writer's. Release() lets the writer go.
struct HeldBridgeLog {
  HeldBridgeLog() {
    copy_log_flags_for_test = false;
    log_options_for_test = [this](event::log::LogWriterOptions& options) {
      options.chunk_bytes = 1;
      options.chunk_count = kChunks;
      options.before_write = [this] { released.wait(false); };
    };
  }
  ~HeldBridgeLog() {
    Release();
    log_options_for_test = nullptr;
    copy_log_flags_for_test = true;
  }
  HeldBridgeLog(const HeldBridgeLog&) = delete;
  HeldBridgeLog& operator=(const HeldBridgeLog&) = delete;
  void Release() {
    released.store(true);
    released.notify_all();
  }
  static constexpr std::size_t kChunks = 2;
  std::atomic<bool> released{false};
};

// The /hw/status publications that fill a held HeldBridgeLog's pool and open
// a gap, from the record sizes: each chunk is sized for the largest record
// (LogWriter::start), a hardware packet's, and holds whole status records.
constexpr std::size_t kStatusesToOpenAGap = [] {
  const std::size_t chunk =
      std::max({sizeof(event::log::RecordHeader) + sizeof(Packet),
                sizeof(event::log::RecordHeader) + sizeof(bridge::BridgeStatus),
                event::log::GAP_RECORD_BYTES});
  const std::size_t status =
      sizeof(event::log::RecordHeader) + sizeof(bridge::BridgeStatus);
  return HeldBridgeLog::kChunks * (chunk / status) + 1;
}();

// Passes from `start_us` every 5 ms until the bridge's row shows a log gap,
// or for twice the time a held log's pool takes to fill with /hw/status
// (one every 20 ms). Returns whether the row showed it.
bool PassUntilTheRowShowsAGap(HardwareNode& node, uint64_t start_us,
                              const introspect::RegistryReader& reader) {
  const uint64_t end_us = start_us + 2 * kStatusesToOpenAGap * 20'000;
  for (uint64_t now_us = start_us; now_us < end_us; now_us += 5'000) {
    node.Pass(now_us);
    if (BridgeHasLogGap(reader)) return true;
  }
  return false;
}

// The bridge's registry row says its log has a gap as the gap opens, not
// at its next full registry sample: a bridge killed in between is still
// marked log_gap. /hw/status records, one every 20 ms, fill the held
// writer's pool.
// REQ-OPS-52
TEST(HardwareNodeTest, ItsRowHasTheLogGapBitAsTheGapOpens) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  ScopedTempDir dir;
  const std::string log_path = (dir.path() / "bridge_row_gap.tlog").string();
  Link link;  // destroyed after `held` lets its writer go
  HeldBridgeLog held;
  ASSERT_TRUE(link.Open(cfg, true, log_path, 51));
  const auto reader = introspect::RegistryReader::open();
  ASSERT_TRUE(reader.has_value());
  EXPECT_TRUE(PassUntilTheRowShowsAGap(*link.node, 1'000'000, *reader))
      << "no kFlagLogGap in the bridge's row once its pool filled";
  held.Release();
  link.node.reset();
}

// A bridge run whose own --log has a gap exits 1 when stopped, as a node
// does (Run()'s incomplete() call), and says recording_gaps=1. The writer
// is held until the gap opens, then released before the stop, so no second
// gap can open.
// REQ-OPS-52
TEST(HardwareNodeTest, ARunWhoseOwnLogHasAGapExits1) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  ScopedTempDir dir;
  const std::string log_path = (dir.path() / "bridge_exit_gap.tlog").string();
  Link link;  // destroyed after `held` lets its writer go
  HeldBridgeLog held;
  ASSERT_TRUE(link.Open(cfg, true, log_path, 52));
  const auto reader = introspect::RegistryReader::open();
  ASSERT_TRUE(reader.has_value());
  ASSERT_TRUE(PassUntilTheRowShowsAGap(*link.node, 1'000'000, *reader));
  held.Release();
  // Stopped before its first wait: it exits through the summary at once,
  // having reached no duration of its own.
  const auto [status, output] = RunStoppedCapturingStdout(*link.node);
  EXPECT_EQ(status, 1) << output;
  EXPECT_NE(output.find("recording_gaps=1 "), std::string::npos) << output;
  link.node.reset();
}

// The bridge's loop picks the highest tier itself, above every control
// node, and Run() reports it in the bridge's registry row whether or not
// the OS was asked for it (TALOS_REALTIME=0 keeps this test process
// ordinary). A bridge in the control or observer tier would lose its
// priority over the nodes whose commands it carries.
// REQ-RT-08
TEST(HardwareNodeTest, RunReportsTheBridgeLoopTierInItsRow) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  const auto reader = introspect::RegistryReader::open();
  ASSERT_TRUE(reader.has_value());
  const char* const previous = std::getenv("TALOS_REALTIME");
  const std::optional<std::string> saved =
      previous == nullptr ? std::nullopt : std::optional<std::string>{previous};
  ::setenv("TALOS_REALTIME", "0", 1);
  // Stopped before its first wait: Run() reports its tier and returns.
  (void)RunStoppedCapturingStdout(*link.node);
  if (saved) {
    ::setenv("TALOS_REALTIME", saved->c_str(), 1);
  } else {
    ::unsetenv("TALOS_REALTIME");
  }

  const auto bridge = LatestBridgeRow(*reader);
  ASSERT_TRUE(bridge.has_value());
  const auto realtime = bridge->realtime();
  ASSERT_TRUE(realtime.has_value());
  EXPECT_EQ(realtime->tier, process::LoopTier::kBridge);
  EXPECT_FALSE(realtime->requested);
}

// The registry's liveness sample (heartbeat and dispatch count, which the
// launcher's stall check reads) rides every pass rather than waking the
// bridge on a timer of its own. Driven as Run() drives it, with a State
// every 5 ms (a few hundred microseconds of jitter) for 1 s: every pass
// stores the sample, and the bridge wakes at a deadline only for /hw/status
// (every 20 ms), the unanswered clock probe's retry (every 100001 us) and
// the full registry sample (every 250 ms), never between States for the
// liveness sample alone. Then 200 ms with no input at all: every pass
// still stores it, and none is more than kLivenessBackstopUs (50 ms) after
// the last.
// REQ-RT-18
// REQ-RT-20
TEST(HardwareNodeTest, TheLivenessSampleRidesEveryPass) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  const auto reader = introspect::RegistryReader::open();
  ASSERT_TRUE(reader.has_value());
  constexpr uint64_t kStartUs = 1'000'000;
  ASSERT_TRUE(InjectState(
      node, gateway, TrustState(NodeConfigId(cfg), 11, 1, 1000), kStartUs));

  uint64_t now_us = kStartUs;
  std::int64_t heartbeat_ns = 0;
  const auto pass = [&](uint64_t at_us) {
    EXPECT_LE(at_us - now_us, 50'000u) << "no pass from " << now_us;
    now_us = at_us;
    const HardwareNode::Wait wait = node.Pass(now_us);
    EXPECT_FALSE(wait.ignore_input) << "at " << now_us;
    EXPECT_GT(wait.until_us, now_us) << "input waiting at " << now_us;
    const std::int64_t stored_ns = BridgeHeartbeat(*reader);
    EXPECT_NE(stored_ns, heartbeat_ns) << "no liveness sample at " << now_us;
    heartbeat_ns = stored_ns;
    return wait;
  };

  constexpr uint64_t kStates = 200;
  HardwareNode::Wait wait = pass(kStartUs);
  std::vector<uint64_t> deadline_us;
  uint64_t state_us = kStartUs;
  for (uint64_t k = 1; k <= kStates; ++k) {
    state_us = kStartUs + (5000 * k) - 2500 + ((k % 4) * 100);
    while (wait.until_us < state_us) {
      deadline_us.push_back(wait.until_us);
      wait = pass(wait.until_us);
    }
    const State state = TrustState(NodeConfigId(cfg), 11, 1, 1000 + (5000 * k));
    ASSERT_TRUE(InjectState(node, gateway, state, state_us));
    wait = pass(state_us);
  }
  // Every instant a timed duty other than the liveness sample falls due
  // before the last State. No State shares one: States land 2500-2800 us
  // into each 5 ms.
  std::set<uint64_t> duties_us;
  for (uint64_t t = kStartUs + 20'000; t < state_us; t += 20'000) {
    duties_us.insert(t);
  }
  for (uint64_t t = kStartUs + 100'001; t < state_us; t += 100'001) {
    duties_us.insert(t);
  }
  for (uint64_t t = kStartUs + 250'000; t < state_us; t += 250'000) {
    duties_us.insert(t);
  }
  EXPECT_EQ(deadline_us,
            std::vector<uint64_t>(duties_us.begin(), duties_us.end()));

  const uint64_t idle_end_us = state_us + 200'000;
  while (now_us < idle_end_us) wait = pass(wait.until_us);
}

// RULES.md 3: the bridge's loop allocates nothing in steady state: a
// configured link with a State every millisecond (answering each clock
// probe), a Driver Station packet every 20 ms, two owners' requests every
// 5 ms, the merged command, /hw/status, and each Pass() Run() makes: the
// registry samples, arming the request wakes and the next deadline. Tick()
// and Pass() run on this thread, which is the only one AllocationProbe
// counts.
// REQ-RT-06
TEST(HardwareNodeTest, SteadyStateTickDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  const uint16_t drive = cfg.hardware.motors[0].id;
  const uint16_t roller = cfg.hardware.motors[1].id;
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  const uint64_t config_id = NodeConfigId(cfg);
  // The gateway clock runs 999'000 us behind the bridge's.
  constexpr uint64_t kBehindUs = 999'000;
  uint64_t now_us = 1'000'000;
  State state = TrustState(config_id, 11, 1, now_us - kBehindUs);
  ASSERT_TRUE(InjectState(node, gateway, state, now_us));
  ASSERT_GE(ReceiveConfigs(gateway), 1u);
  ASSERT_TRUE(
      SendConfigAckFrame(gateway, config_id, now_us, ConfigAckStatus::kOk, 0));

  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  Command drive_request{};
  drive_request.config_id = config_id;
  drive_request.boot_id = 11;
  drive_request.epoch = 1;
  drive_request.count = 1;
  drive_request.motors[0] = {drive, Mode::kVelocity, 0, 15.0, 0.0};
  Command intake_request = drive_request;
  intake_request.motors[0] = {roller, Mode::kDutyCycle, 0, 0.4, 0.0};
  driver_station::DriverStationData driver_station{};
  driver_station.boot_id = 11;
  driver_station.fms.flags = driver_station::kDsAttached |
                             driver_station::kEnabled | driver_station::kTeleop;
  std::array<uint8_t, 256> driver_station_bytes{};

  uint64_t echo = 0;
  // One bridge millisecond; false if the State never arrived.
  const auto tick = [&](unsigned i) {
    now_us += 1000;
    protocol::DecodedFrame frame;
    while (gateway.TryReceive(&frame) == protocol::UdpStatus::kOk) {
      if (frame.header.type == protocol::FrameType::kClockProbe) {
        echo = frame.header.monotonic_time_us;
      }
    }
    state.sample_time_us = now_us - kBehindUs;
    state.clock_probe_time_us = echo;
    echo = 0;
    if (i % 20 == 0) {
      driver_station.sample_time_us = state.sample_time_us;
      driver_station.fms.match_time_s = static_cast<float>(i) / 1000.0f;
      const std::size_t size =
          driver_station::Encode(driver_station, driver_station_bytes);
      if (gateway.SendFrame(protocol::FrameType::kDriverStation, 0, now_us,
                            driver_station_bytes.data(),
                            size) != protocol::UdpStatus::kOk) {
        return false;
      }
    }
    if (!InjectState(node, gateway, state, now_us)) return false;
    if (i % 5 == 0) {
      drive_request.observed_time_us = state.sample_time_us;
      drive_request.motors[0].demand = 15.0 + i;
      intake_request.observed_time_us = state.sample_time_us;
      PublishCommand(drive_pub, drive_request);
      PublishCommand(intake_pub, intake_request);
    }
    node.Pass(now_us);
    return true;
  };
  for (unsigned i = 0; i < 300; ++i) ASSERT_TRUE(tick(i)) << i;
  ASSERT_TRUE(node.is_configured());
  ASSERT_TRUE(node.Status(now_us).clock_offset_valid());
  const uint64_t states = node.states_received();
  const uint64_t commands = node.commands_sent();
  const uint64_t driver_station_packets =
      node.driver_station_packets_received();

  talos::testing::AllocationProbe probe;
  probe.start();
  bool delivered = true;
  for (unsigned i = 300; i < 600 && delivered; ++i) delivered = tick(i);
  const uint64_t allocations = probe.stop();
  ASSERT_TRUE(delivered);
  EXPECT_EQ(allocations, 0u) << probe.sites();

  EXPECT_EQ(node.states_received(), states + 300);
  EXPECT_GT(node.commands_sent(), commands + 50);
  EXPECT_GT(node.driver_station_packets_received(), driver_station_packets);
  EXPECT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.identity_rejected(), 0u);
  EXPECT_DOUBLE_EQ(node.current_command().motors[0].demand, 15.0 + 595);
}

// REQ-OPS-21, REQ-RT-22: /hw/command is published and logged only when
// SendToGateway succeeds, so IPC observers and the event log match what
// actually left on the wire.
TEST(HardwareNodeTest, FailedCommandSendIsNotPublishedOrLogged) {
  ScopedTempDir dir;
  const std::string log_path =
      (dir.path() / "bridge_failed_send.tlog").string();
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg, true, log_path, 61));
  HardwareNode& node = link.node.value();
  ipc::Subscriber<Packet> cmd_sub{
      kCommandTopic,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::SEQUENCE}};
  ipc::Publisher<Packet> intake{RequestTopic("intake")};

  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(NodeConfigId(cfg), 11, 1, 1000),
                          1'000'000));
  // Fail the first command send with a transient socket error.
  pending_send_error = ECONNREFUSED;
  node.set_seams({.send_error = &TakeSendError});
  PublishCommand(intake, IntakeRequest(cfg, 4.0));
  node.Tick(1'001'000);
  EXPECT_EQ(node.commands_sent(), 0u);
  EXPECT_FALSE(cmd_sub.read().has_value())
      << "failed UDP send must not publish on /hw/command";

  // Next retry succeeds: published and logged once.
  node.Tick(1'002'000);
  EXPECT_EQ(node.commands_sent(), 1u);
  EXPECT_TRUE(cmd_sub.read().has_value());

  link.node.reset();  // flushes the log
  event::log::LogReader reader{log_path};
  std::size_t logged_commands = 0;
  event::log::LogReader::Record record;
  while (reader.next(record)) {
    if (record.header.kind !=
        static_cast<std::uint16_t>(event::EventKind::SEND)) {
      continue;
    }
    if (reader.manifest()[record.header.source_id].name == kCommandTopic) {
      ++logged_commands;
    }
  }
  EXPECT_EQ(logged_commands, 1u);
}

int pending_recv_error = 0;
int TakeRecvError() { return std::exchange(pending_recv_error, 0); }

// Permanent receive errors close and reopen the socket on the 100 ms cadence
// (incrementing /hw/status socket_reopens_count), while transient errors such
// as ECONNREFUSED keep the socket open.
// REQ-RT-22
TEST(HardwareNodeTest,
     PermanentReceiveErrorReopensSocketWhileTransientKeepsIt) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  ipc::Subscriber<bridge::BridgeStatus> status_sub{
      bridge::topics::kStatus,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST}};

  // 1. Real OS EBADF on TryReceive(): tick with no send due so TryReceive()
  // hits the closed fd directly.
  constexpr uint64_t kStartUs = 1'000'000;
  node.Tick(kStartUs);
  ASSERT_EQ(ReceiveNextProbeUs(link.gateway), kStartUs);
  const int fd = node.udp_fd();
  ASSERT_GE(fd, 0);
  ASSERT_EQ(::close(fd), 0);

  const uint64_t lost_us = kStartUs + 5'000;
  node.Tick(lost_us);
  EXPECT_EQ(node.udp_fd(), -1);
  EXPECT_EQ(node.socket_counters().recv_failures, 1u);
  EXPECT_EQ(node.socket_counters().last_recv_error, EBADF);
  EXPECT_EQ(node.socket_counters().reopens, 0u);
  // First reopen is scheduled on the next Tick (1 ms later at the latest).
  const uint64_t reopen_us = lost_us + 1'000;
  EXPECT_EQ(node.NextDutyUs(lost_us), reopen_us);
  node.Tick(reopen_us);
  EXPECT_GE(node.udp_fd(), 0);
  EXPECT_EQ(node.socket_counters().reopens, 1u);
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(NodeConfigId(cfg), 11, 1, 1000),
                          reopen_us + 1'000));

  // Publish /hw/status and verify socket_reopens_count reflects the reopen.
  uint64_t now_us = reopen_us + 25'000;
  node.Tick(now_us);
  auto published = status_sub.read();
  ASSERT_TRUE(published.has_value());
  EXPECT_EQ(published->socket_reopens_count(), 1u);

  // 2. Transient ECONNREFUSED keeps the socket open without reopening.
  node.set_seams({.recv_error = &TakeRecvError});
  pending_recv_error = ECONNREFUSED;
  now_us += 20'000;
  const int fd_before = node.udp_fd();
  node.Tick(now_us);
  EXPECT_EQ(node.udp_fd(), fd_before);
  EXPECT_EQ(node.socket_counters().last_recv_error, ECONNREFUSED);
  EXPECT_EQ(node.socket_counters().reopens, 1u);

  // 3. Permanent ENETUNREACH closes and reopens once kReopenRetryUs has passed
  // since the previous reopen, incrementing socket_reopens_count on /hw/status.
  now_us = reopen_us + HardwareNode::kReopenRetryUs;
  pending_recv_error = ENETUNREACH;
  node.Tick(now_us);
  EXPECT_EQ(node.udp_fd(), -1);
  EXPECT_EQ(node.socket_counters().last_recv_error, ENETUNREACH);
  EXPECT_EQ(node.socket_counters().reopens, 1u);

  now_us += 1'000;
  node.Tick(now_us);
  EXPECT_GE(node.udp_fd(), 0);
  EXPECT_EQ(node.socket_counters().reopens, 2u);

  // 4. Another permanent receive error inside kReopenRetryUs is throttled.
  const uint64_t second_reopen_us = now_us;
  pending_recv_error = EADDRNOTAVAIL;
  node.Tick(second_reopen_us + 5'000);
  EXPECT_EQ(node.udp_fd(), -1);
  node.Tick(second_reopen_us + HardwareNode::kReopenRetryUs - 1);
  EXPECT_EQ(node.udp_fd(), -1);
  EXPECT_EQ(node.socket_counters().reopens, 2u);

  now_us = second_reopen_us + HardwareNode::kReopenRetryUs;
  node.Tick(now_us);
  EXPECT_GE(node.udp_fd(), 0);
  EXPECT_EQ(node.socket_counters().reopens, 3u);

  now_us += 25'000;
  node.Tick(now_us);
  published = status_sub.read();
  ASSERT_TRUE(published.has_value());
  EXPECT_EQ(published->socket_reopens_count(), 3u);
}

// A HardwareNode pinned to an absent local_address (EADDRNOTAVAIL) does not
// crash or fall back to 0.0.0.0: Open() logs one stderr line naming the
// address and errno, enters deferred open, keeps OpenWaits() out of polling
// fallback, and retries every 100 ms until the interface appears. An address
// conflict (EADDRINUSE) still fails hard.
// REQ-RT-22, REQ-OPS-25
TEST(HardwareNodeTest, AbsentLocalAddressRetriesEvery100MsWithoutFallback) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  // RFC 5737 TEST-NET-1: never assigned to a local interface -> EADDRNOTAVAIL.
  constexpr const char* kAbsentIp = "192.0.2.1";
  uint16_t gateway_port = 0;
  uint16_t node_port = 0;
  int gw_res = ReservePort(gateway_port);
  int node_res = ReservePort(node_port);
  ASSERT_GE(gw_res, 0);
  ASSERT_GE(node_res, 0);
  Release(node_res);

  HardwareNode node{cfg, "127.0.0.1", gateway_port, node_port, true, 0,
                    {},  0,           {},           kAbsentIp};
  ::testing::internal::CaptureStderr();
  const bool opened = node.Open();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_TRUE(opened) << stderr_text;
  EXPECT_NE(stderr_text.find(kAbsentIp), std::string::npos) << stderr_text;
  EXPECT_NE(stderr_text.find(std::to_string(EADDRNOTAVAIL)), std::string::npos)
      << stderr_text;
  EXPECT_EQ(node.udp_fd(), -1)
      << "must not fall back to 0.0.0.0 when local_address is absent";

  // OpenWaits() must succeed without falling back to polling.
  EXPECT_TRUE(node.OpenWaits());
  EXPECT_EQ(node.wakeups().wait_fallbacks, 0u);
  node.CloseWaits();

  // First Tick makes the initial retry attempt; subsequent retries happen on
  // the 100 ms kReopenRetryUs cadence and never before.
  constexpr uint64_t kStartUs = 1'000'000;
  node.Tick(kStartUs);
  EXPECT_EQ(node.udp_fd(), -1);
  EXPECT_EQ(node.socket_counters().reopen_attempts, 1u);
  EXPECT_EQ(node.socket_counters().reopens, 0u);

  node.Tick(kStartUs + 20'000);
  node.Tick(kStartUs + 50'000);
  node.Tick(kStartUs + HardwareNode::kReopenRetryUs - 1);
  EXPECT_EQ(node.socket_counters().reopen_attempts, 1u);

  node.Tick(kStartUs + HardwareNode::kReopenRetryUs);
  EXPECT_EQ(node.udp_fd(), -1);
  EXPECT_EQ(node.socket_counters().reopen_attempts, 2u);

  node.Tick(kStartUs + 2 * HardwareNode::kReopenRetryUs - 1);
  EXPECT_EQ(node.socket_counters().reopen_attempts, 2u);
  node.Tick(kStartUs + 2 * HardwareNode::kReopenRetryUs);
  EXPECT_EQ(node.socket_counters().reopen_attempts, 3u);
  EXPECT_TRUE(node.Status(kStartUs + 2 * HardwareNode::kReopenRetryUs)
                  .alert_error_link_lost());

  // EADDRINUSE on a pinned local address still fails Open() hard.
  int holder = HoldPort(node_port);
  ASSERT_GE(holder, 0);
  HardwareNode conflicting{cfg, "127.0.0.1", gateway_port, node_port,  true, 0,
                           {},  0,           {},           "127.0.0.1"};
  ::testing::internal::CaptureStderr();
  EXPECT_FALSE(conflicting.Open());
  const std::string conflict_err = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(conflict_err.find("127.0.0.1"), std::string::npos) << conflict_err;
  Release(holder);
  Release(gw_res);
}

int AlwaysTransientRecvError() { return ECONNREFUSED; }

// Persistent transient receive errors (such as ECONNREFUSED across all
// kReceiveBudget iterations with zero datagrams consumed) must not leave
// tick_receive_capped_ set and busy-spin Pass() into CPU throttling.
// REQ-RT-20
TEST(HardwareNodeTest, PersistentTransientReceiveErrorsDoNotBusySpinPass) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  node.set_seams({.recv_error = &AlwaysTransientRecvError});

  constexpr uint64_t kStartUs = 1'000'000;
  const HardwareNode::Wait wait = node.Pass(kStartUs);
  EXPECT_EQ(node.socket_counters().recv_failures,
            static_cast<uint64_t>(HardwareNode::kReceiveBudget));
  EXPECT_GT(wait.until_us, kStartUs)
      << "transient receive errors with 0 datagrams requested immediate retry";
  EXPECT_FALSE(wait.ignore_input);
  EXPECT_EQ(node.wakeups().throttled, 0u);
}

// RULES.md 3: config pushes executed on the RT bridge loop (initial push,
// retry after enabled refusal, or gateway reboot) must not heap-allocate.
// REQ-RT-06
TEST(HardwareNodeTest, PushConfigDuringTickDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  const uint64_t config_id = NodeConfigId(cfg);

  // Warm up the first State/boot stderr log and initial config push before
  // measuring.
  uint64_t now_us = 1'000'000;
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id + 1, 11, 1, 1'000), now_us));
  // Drain the initial config chunks sent to the gateway.
  protocol::DecodedFrame drained;
  while (link.gateway.TryReceive(&drained) == protocol::UdpStatus::kOk) {
  }

  // Trigger a retry push via a second mismatched-config State past the 50 ms
  // backoff, plus a direct PushConfig() call: zero heap allocations allowed.
  now_us += 100'000;
  std::array<uint8_t, kMaxStateSize> encoded{};
  const std::size_t n =
      Encode(TrustState(config_id + 1, 11, 1, 101'000), encoded);
  ASSERT_GT(n, 0u);
  ASSERT_EQ(link.gateway.SendFrame(protocol::FrameType::kHardwareState, 0,
                                   now_us, encoded.data(), n),
            protocol::UdpStatus::kOk);
  ASSERT_TRUE(DatagramQueued(node));

  talos::testing::AllocationProbe probe;
  probe.start();
  node.Tick(now_us);
  node.PushConfig(now_us + 1'000);
  const uint64_t allocations = probe.stop();
  EXPECT_EQ(allocations, 0u) << probe.sites();
}

}  // namespace
}  // namespace talos::hardware
