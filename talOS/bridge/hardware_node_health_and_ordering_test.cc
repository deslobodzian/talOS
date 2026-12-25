// HardwareNode Driver Station validation, gateway health/fault/CAN-bus
// reporting, protocol-mismatch and exit-summary counters, 50 Hz status
// cadence, and state ordering/reboot recovery over loopback UDP (integration
// tier).

#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "node.h"
#include "talOS/bridge/hardware_node_test_helpers.h"
#include "talOS/bridge/node_test_support.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/endpoint.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/sim_backend.h"
#include "talOS/introspection/registry.h"
#include "talOS/protocol/udp_test_helpers.h"

namespace talos::hardware {
namespace {
using namespace bridge_test;  // NOLINT(google-build-using-namespace)

TEST(HardwareNodeTest, RejectsMalformedDriverStationPackets) {
  auto cfg = talos::config::ParseRobotConfigString(kTestToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway_peer = link.gateway;

  ipc::Subscriber<talos::hardware::Packet> ds_sub{kDriverStationTopic};

  ASSERT_TRUE(InjectState(node, gateway_peer,
                          TrustState(NodeConfigId(cfg), 42, 1, 1000), 1000));

  driver_station::DriverStationData data{};
  data.boot_id = 42;
  data.sample_time_us = 1000;
  std::vector<uint8_t> dummy_payload(1024);
  dummy_payload.resize(driver_station::Encode(data, dummy_payload));
  ASSERT_FALSE(dummy_payload.empty());
  ASSERT_EQ(gateway_peer.SendFrame(protocol::FrameType::kDriverStation, 1, 1000,
                                   dummy_payload.data(), dummy_payload.size()),
            protocol::UdpStatus::kOk);

  ASSERT_TRUE(DatagramQueued(node));
  node.Tick(2000);

  EXPECT_EQ(node.driver_station_packets_received(), 1u);
  auto pkt = ds_sub.read();
  ASSERT_TRUE(pkt.has_value());
  const talos::hardware::Packet packet =
      pkt.value_or(talos::hardware::Packet{});
  EXPECT_EQ(packet.size, dummy_payload.size());
  EXPECT_EQ(std::memcmp(packet.data.data(), dummy_payload.data(), packet.size),
            0);

  const auto send = [&](const uint8_t* bytes, std::size_t size) {
    ASSERT_EQ(gateway_peer.SendFrame(protocol::FrameType::kDriverStation, 2,
                                     2000, bytes, size),
              protocol::UdpStatus::kOk);
    // Nothing has been sent to an unbound port, but a "nothing forwarded"
    // check must not pass on a datagram the tick never read.
    ASSERT_TRUE(DatagramQueued(node));
    ASSERT_GT(QueuedBytes(node), 0);
    node.Tick(30000);
    ASSERT_EQ(QueuedBytes(node), 0);
  };
  const uint8_t malformed[] = {1, 2, 3};
  send(malformed, sizeof malformed);
  EXPECT_EQ(node.driver_station_packets_received(), 1u);
  EXPECT_FALSE(ds_sub.read());
}

// Commissioning is forced by --sim alone, the flag every node also reads
// (HardwareLink). A loopback bridge without --sim keeps the config's own id,
// as nodes launched without --sim do, or they would drop every State.
// REQ-SAFE-20
TEST(HardwareNodeTest, OnlySimulationForcesCommissioning) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  EXPECT_THROW((HardwareNode{cfg, "10.56.87.2", 5802, 5803, true}),
               std::invalid_argument);
  const uint64_t own_id = ConfigurationId(cfg.hardware);
  HardwareNode real{cfg, "10.56.87.2"};
  EXPECT_EQ(real.current_command().config_id, own_id);
  HardwareNode loopback{cfg};
  EXPECT_EQ(loopback.current_command().config_id, own_id);
  HardwareNode simulation{cfg, "127.0.0.1", 5802, 5803, true};
  EXPECT_EQ(simulation.current_command().config_id, NodeConfigId(cfg));
  EXPECT_NE(NodeConfigId(cfg), own_id);
}

// The bridge reads each /hw/request/<node> latest-value, so a request
// published while an earlier one waits unread is passed over: when that
// node's wakes to the bridge fail, the bridge reads it only on passes
// something else starts, and its subsystem merges at a fraction of its rate.
// Each such skip counts in that subsystem's request row of the bridge's
// registry row, which the launcher and Studio read.
// REQ-RT-20, REQ-OPS-18
TEST(HardwareNodeTest, ARequestPassedOverBetweenTwoReadsIsCounted) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg, /*open_gateway=*/false));
  HardwareNode& node = link.node.value();
  const auto reader = introspect::RegistryReader::open();
  ASSERT_TRUE(reader.has_value());
  const auto skipped = [](const introspect::NodeSnapshot& bridge,
                          std::string_view topic) {
    std::optional<std::uint64_t> dropped;
    for (const auto& source : bridge.sources) {
      if (source.name == topic) dropped = source.dropped;
    }
    return dropped;
  };
  ipc::Publisher<Packet> intake{RequestTopic("intake")};
  ipc::Publisher<Packet> drivetrain{RequestTopic("drivetrain")};
  Command request{};
  request.config_id = NodeConfigId(cfg);

  // One request per read skips nothing; two between reads skip the first.
  PublishCommand(intake, request);
  node.Tick(1'000'000);
  PublishCommand(intake, request);
  PublishCommand(intake, request);
  PublishCommand(drivetrain, request);
  node.Tick(1'001'000);
  node.PublishIntrospection();

  const auto bridge = LatestBridgeRow(*reader);
  ASSERT_TRUE(bridge.has_value());
  EXPECT_EQ(skipped(*bridge, RequestTopic("intake")), 1u);
  EXPECT_EQ(skipped(*bridge, RequestTopic("drivetrain")), 0u)
      << "per subsystem";
  EXPECT_EQ(bridge->delivery_loss().requests_skipped, 1u);
}

// REQ-OPS-20: /hw/status carries the gateway's counters, the motor fault
// mask (a current limiter acting is no fault) and the limit masks.
TEST(HardwareNodeTest, ReportsLatestGatewayHealthAndConfiguredMotorFaults) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  State state = TrustState(NodeConfigId(cfg), 42, 1, 1000);
  state.health = {true, 9.5, true};
  state.motor_count = 2;
  state.motors[0].id = cfg.hardware.motors[1].id;
  state.motors[0].valid = true;
  state.motors[0].fault_flags = 5;
  state.motors[1].id = cfg.hardware.motors[0].id;
  state.motors[1].valid = true;
  // The gateway's counters, each its own value so a swap shows.
  state.counters = {.rejected_command_count = 7,
                    .neutralized_motor_count = 5,
                    .apply_failure_count = 3,
                    .device_reset_count = 2};
  ASSERT_TRUE(InjectState(node, gateway, state, 1000000));
  const auto status = node.Status(1001000);
  EXPECT_TRUE(status.health_valid());
  EXPECT_DOUBLE_EQ(status.battery_v(), 9.5);
  EXPECT_TRUE(status.brownout());
  EXPECT_EQ(status.motor_fault_mask(), 2u);
  EXPECT_EQ(status.gateway_rejected_command_count(), 7u);
  EXPECT_EQ(status.gateway_neutralized_motor_count(), 5u);
  EXPECT_EQ(status.gateway_apply_failure_count(), 3u);
  EXPECT_EQ(status.gateway_device_reset_count(), 2u);
  state.health = {};
  EXPECT_EQ(status.motor_forward_limit_mask(), 0u);
  EXPECT_EQ(status.motor_reverse_limit_mask(), 0u);
  // Soft and hard limits asserted (FaultField bits 14-17) are normal
  // operation, such as a homed mechanism resting on its limit switch, but
  // the hard-limit bits are reported per direction: a normally closed switch
  // with a cut wire reads asserted forever and is a fault in nothing else.
  state.motors[0].fault_flags = 0x3C000;
  state.sample_time_us++;
  ASSERT_TRUE(InjectState(node, gateway, state, 1002000));
  EXPECT_FALSE(node.Status(1002000).health_valid());
  EXPECT_EQ(node.Status(1002000).motor_fault_mask(), 0u);
  EXPECT_EQ(node.Status(1002000).motor_forward_limit_mask(), 2u);
  EXPECT_EQ(node.Status(1002000).motor_reverse_limit_mask(), 2u);
  // The supply or stator current limiter engaging (FaultField bits 8 and
  // 9), as it does for a few milliseconds on any hard acceleration, is the
  // limit working as configured, not a fault; with a real fault bit
  // beside it the motor is faulted.
  state.motors[0].fault_flags = (1u << 8) | (1u << 9);
  state.sample_time_us++;
  ASSERT_TRUE(InjectState(node, gateway, state, 1002100));
  EXPECT_EQ(node.Status(1002100).motor_fault_mask(), 0u);
  state.motors[0].fault_flags = (1u << 9) | 1u;  // StatorCurrLimit, Hardware
  state.sample_time_us++;
  ASSERT_TRUE(InjectState(node, gateway, state, 1002200));
  EXPECT_EQ(node.Status(1002200).motor_fault_mask(), 2u);
  state.motors[0].fault_flags = 0x3C000;
  // An invalid sample needs attention even without a controller fault code,
  // and its limit bits say nothing. IDs are deliberately in reverse order:
  // mask bits follow configuration.
  state.motors[1].valid = false;
  state.motors[1].fault_flags = kMotorForwardHardLimitFlag;
  state.sample_time_us++;
  ASSERT_TRUE(InjectState(node, gateway, state, 1003000));
  EXPECT_EQ(node.Status(1003000).motor_fault_mask(), 1u);
  EXPECT_EQ(node.Status(1003000).motor_forward_limit_mask(), 2u);
  state.motors[1].valid = true;
  state.sample_time_us++;
  ASSERT_TRUE(InjectState(node, gateway, state, 1004000));
  EXPECT_EQ(node.Status(1004000).motor_fault_mask(), 0u);
  EXPECT_EQ(node.Status(1004000).motor_forward_limit_mask(), 3u);
  EXPECT_EQ(node.Status(1004000).motor_reverse_limit_mask(), 2u);
}

// The RoboRIO's States each report one CAN bus, in turn; over the real link
// /hw/status carries each configured bus in the slot its State named, with
// that report's reading. What the table keeps and alerts on is
// CanBusTable's (talOS/hardware/can_buses_test.cc).
// REQ-OPS-20
TEST(HardwareNodeTest, PublishesEachCanBusSlotFromTheStateThatReportedIt) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  cfg.hardware.motors[1].bus = "Shooter";  // Slots: 0 "can_s2", 1 "Shooter".
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  State state = TrustState(NodeConfigId(cfg), 42, 1, 1000);
  state.health = {.valid = true,
                  .battery_v = 12.5,
                  .can_bus_count = 2,
                  .can_bus_index = 0,
                  .can_bus = {CanBusReadState::kOk, 0.04F, 0, 0, 0, 0, 0}};
  ASSERT_TRUE(InjectState(node, link.gateway, state, 1'000'000));
  state.sample_time_us = 6000;
  state.health.can_bus_index = 1;
  state.health.can_bus = {CanBusReadState::kFailed, 0.16F, 2, 5, 96, 130, 3};
  ASSERT_TRUE(InjectState(node, link.gateway, state, 1'005'000));

  const auto status = node.Status(1'005'000);
  EXPECT_EQ(status.can_bus_count(), 2);
  EXPECT_EQ(status.can_buses()->Get(0)->read_state(),
            bridge::CanBusReadState::OK);
  const auto& shooter = *status.can_buses()->Get(1);
  EXPECT_EQ(shooter.read_state(), bridge::CanBusReadState::FAILED);
  EXPECT_EQ(shooter.bus_off_count(), 2u);
}

// A gateway backend that configures as the RoboRIO's does, asynchronously:
// PollConfigure reports kPending for `pending_polls` polls, then kDone.
// It reads no device and leaves every CAN bus slot unread.
class AsyncBackend final : public Backend {
 public:
  bool Configure(const Config&) override { return true; }
  void BeginConfigure(const Config&) override { polls_ = 0; }
  ConfigureStatus PollConfigure() override {
    return ++polls_ > pending_polls ? ConfigureStatus::kDone
                                    : ConfigureStatus::kPending;
  }
  bool Read(State&) override { return true; }
  bool Apply(std::span<const MotorRequest>) override { return true; }
  std::span<const uint16_t> ApplyFailedDevices() const override { return {}; }
  void Neutral() override {}
  int pending_polls{3};

 private:
  int polls_{0};
};

// The bridge against a real Gateway and Endpoint, as the RoboRIO runs them:
// the bridge pushes its configuration, the gateway applies it
// asynchronously and acknowledges it, and the States after it carry the
// configuration's buses. Scenario (bench, a 60 s session): the gateway's
// count from before the asynchronous commit was written back over the
// committed one, so every State carried can_bus_count 0 and /hw/status no
// bus, while a test that hands the bridge built States could not see it.
// REQ-OPS-20
TEST(HardwareNodeTest, ReportsTheBusesOfAnAsynchronouslyAppliedConfiguration) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  cfg.hardware.motors[1].bus = "Shooter";  // Slots: 0 "can_s2", 1 "Shooter".
  Link link;
  ASSERT_TRUE(link.Open(cfg, /*open_gateway=*/false));
  HardwareNode& node = link.node.value();
  AsyncBackend backend;
  Gateway gateway{backend, 42};
  Endpoint endpoint{gateway};
  Release(link.gateway_reservation);
  ASSERT_EQ(endpoint.Open("127.0.0.1", link.gateway_port, "127.0.0.1",
                          link.node_port),
            protocol::UdpStatus::kOk);
  uint64_t now = 1'000'000;
  ASSERT_TRUE(WaitFor([&] {
    now += 5000;
    endpoint.Tick(now, false);
    node.Tick(now);
    return node.is_configured() && node.Status(now).can_bus_count() != 0;
  })) << "can_bus_count "
      << int{node.Status(now).can_bus_count()};
  EXPECT_EQ(node.Status(now).can_bus_count(), 2);
}

// A RoboRIO program one protocol version behind (whose States and Commands
// another build's codecs would misread) is refused frame by frame: no State
// is accepted, so the link stays lost and nothing is commanded, and the
// bridge names the version on stderr once, not per frame.
// REQ-CONTRACT-01
TEST(HardwareNodeTest, RefusesAnOlderProtocolsStatesAndSaysSoOnce) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  const uint64_t config_id = NodeConfigId(cfg);
  const auto older = static_cast<uint16_t>(protocol::kProtocolVersion - 1);

  ::testing::internal::CaptureStderr();
  for (int i = 0; i < 2; ++i) {
    SendWrongProtocolState(link.gateway, config_id, older, 1);
  }
  // A current frame behind them: once the bridge has it, it read both.
  ASSERT_TRUE(SendConfigAckFrame(link.gateway, config_id, 1000));
  const bool delivered = WaitFor([&] {
    node.Tick(1'000'000);
    return node.is_configured();
  });
  const std::string err = ::testing::internal::GetCapturedStderr();
  ASSERT_TRUE(delivered);
  EXPECT_EQ(node.states_received(), 0u);
  EXPECT_EQ(node.commands_sent(), 0u);
  EXPECT_TRUE(node.Status(1'000'000).alert_error_link_lost());
  EXPECT_EQ(CountOccurrences(err, "protocol " + std::to_string(older)), 1u)
      << err;
}

// REQ-OPS-20: receiving a UDP frame with an unsupported protocol version raises
// alert_error_protocol_mismatch and reports mismatched_protocol_version_id on
// /hw/status; stopping mismatched frames clears both after command_timeout_us
// (non-latching), and receiving any valid-version frame clears both at once.
TEST(HardwareNodeTest, ReportsAndClearsProtocolMismatchOnStatus) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const uint64_t timeout_us = cfg.hardware.command_timeout_us;
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();

  constexpr uint64_t kStartUs = 1'000'000;
  node.Tick(kStartUs);
  const bridge::BridgeStatus initial = node.Status(kStartUs);
  EXPECT_FALSE(initial.alert_error_protocol_mismatch());
  EXPECT_EQ(initial.mismatched_protocol_version_id(), 0u);
  EXPECT_EQ(initial.protocol_version_id(), protocol::kProtocolVersion);

  // Wrong-version frame raises the alert and records the peer's version.
  const auto older = static_cast<uint16_t>(protocol::kProtocolVersion - 1);
  SendWrongProtocolState(link.gateway, config_id, older, 1);
  ASSERT_TRUE(DatagramQueued(node));
  ::testing::internal::CaptureStderr();
  node.Tick(kStartUs + 1000);
  (void)::testing::internal::GetCapturedStderr();
  const bridge::BridgeStatus mismatched = node.Status(kStartUs + 1000);
  EXPECT_TRUE(mismatched.alert_error_protocol_mismatch());
  EXPECT_EQ(mismatched.mismatched_protocol_version_id(), older);
  EXPECT_EQ(mismatched.protocol_version_id(), protocol::kProtocolVersion);

  // Stays active through command_timeout_us, then clears once packets stop.
  const bridge::BridgeStatus at_boundary =
      node.Status(kStartUs + 1000 + timeout_us);
  EXPECT_TRUE(at_boundary.alert_error_protocol_mismatch());
  EXPECT_EQ(at_boundary.mismatched_protocol_version_id(), older);
  const bridge::BridgeStatus after_timeout =
      node.Status(kStartUs + 1000 + timeout_us + 1);
  EXPECT_FALSE(after_timeout.alert_error_protocol_mismatch());
  EXPECT_EQ(after_timeout.mismatched_protocol_version_id(), 0u);

  // Another mismatch raises again, and a valid-version frame clears both
  // immediately (well before command_timeout_us).
  const auto newer = static_cast<uint16_t>(protocol::kProtocolVersion + 1);
  const uint64_t t1 = kStartUs + 2 * timeout_us;
  SendWrongProtocolState(link.gateway, config_id, newer, 2);
  ASSERT_TRUE(DatagramQueued(node));
  node.Tick(t1);
  EXPECT_TRUE(node.Status(t1).alert_error_protocol_mismatch());
  EXPECT_EQ(node.Status(t1).mismatched_protocol_version_id(), newer);

  ASSERT_TRUE(SendConfigAckFrame(link.gateway, config_id, 2000,
                                 ConfigAckStatus::kOk, 3));
  ASSERT_TRUE(WaitFor([&] {
    node.Tick(t1 + 1000);
    return node.is_configured();
  }));
  const bridge::BridgeStatus cleared = node.Status(t1 + 1000);
  EXPECT_FALSE(cleared.alert_error_protocol_mismatch());
  EXPECT_EQ(cleared.mismatched_protocol_version_id(), 0u);
}

// /hw/status names the build of the gateway boot the bridge accepted, and a
// new boot's build replaces it: after a RoboRIO rollback the record shows the
// build that drove the robot, not the first one the bridge heard. Its stderr
// names each boot's build once, however many States the boot sends.
// REQ-CONTRACT-30, REQ-OPS-21
TEST(HardwareNodeTest, ReportsTheBuildOfTheAcceptedGatewayBoot) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  EXPECT_EQ(node.Status(999000).gateway_program(),
            bridge::GatewayProgram::UNKNOWN);
  EXPECT_EQ(node.Status(999000).gateway_build_id(), 0u);

  ::testing::internal::CaptureStderr();
  State state = TrustState(NodeConfigId(cfg), 42, 1, 1000);
  state.build = {0x0123456789abcdefull, GatewayProgram::kRoboRio, true};
  ASSERT_TRUE(InjectState(node, link.gateway, state, 1000000));
  auto status = node.Status(1000000);
  EXPECT_EQ(status.gateway_program(), bridge::GatewayProgram::ROBORIO);
  EXPECT_TRUE(status.gateway_build_dirty());
  EXPECT_EQ(status.gateway_build_id(), 0x0123456789abcdefull);
  state.sample_time_us = 6000;
  ASSERT_TRUE(InjectState(node, link.gateway, state, 1000500));

  State rollback = TrustState(NodeConfigId(cfg), 43, 1, 50);
  rollback.build = {0x00fedcba98765432ull, GatewayProgram::kRoboRio, false};
  ASSERT_TRUE(
      InjectState(node, link.gateway, Answering(node, rollback), 1001000));
  status = node.Status(1001000);
  EXPECT_EQ(status.gateway_program(), bridge::GatewayProgram::ROBORIO);
  EXPECT_FALSE(status.gateway_build_dirty());
  EXPECT_EQ(status.gateway_build_id(), 0x00fedcba98765432ull);
  rollback.sample_time_us = 5050;
  ASSERT_TRUE(InjectState(node, link.gateway, rollback, 1006000));
  const std::string err = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(CountOccurrences(err, "0123456789abcdef"), 1u) << err;
  EXPECT_EQ(CountOccurrences(err, "00fedcba98765432"), 1u) << err;
}

// REQ-RT-22 (TODO.md RT-28): the exit summary prints UDP transport loss and
// decode counters from peer_.stats().
TEST(HardwareNodeTest, ExitSummaryReportsUdpGapsDecodeFailuresAndWouldBlock) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();

  // Send seq 1, a corrupt frame (decode failure), then seq 5 (gap of 3) over
  // the connected gateway socket so the bridge accepts them.
  uint64_t now_us = 1'000'000;
  DeliverRawDatagram(node, now_us, 1'000,
                     [&] { SendRawClockProbeSeq(link.gateway, 1); });
  const uint8_t garbage[] = {0xDE, 0xAD, 0xBE, 0xEF};
  DeliverRawDatagram(node, now_us, 1'000, [&] {
    ASSERT_EQ(::send(link.gateway.NativeFd(), garbage, sizeof(garbage), 0),
              static_cast<ssize_t>(sizeof(garbage)));
  });
  DeliverRawDatagram(node, now_us, 1'000,
                     [&] { SendRawClockProbeSeq(link.gateway, 5); });

  const auto [exit_code, output] = RunStoppedCapturingStdout(node);
  static_cast<void>(exit_code);
  EXPECT_NE(output.find("sequence_gaps=3"), std::string::npos) << output;
  EXPECT_NE(output.find("decode_failures=1"), std::string::npos) << output;
  EXPECT_NE(output.find("send_would_block=0"), std::string::npos) << output;
}

// REQ-OPS-20: the bridge's exit summary prints each subsystem's count of
// owner-timeout episodes (timeouts=) and whether it was silent at the last
// Tick (timed_out=), leaving an unheard subsystem at timeouts=0 timed_out=0.
TEST(HardwareNodeTest, ExitSummaryReportsOwnerTimeoutEpisodes) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const uint64_t owner_timeout_us =
      OwnerTimeoutUs(5000, cfg.hardware.command_timeout_us);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();

  constexpr uint64_t kStartUs = 1'000'000;
  AcknowledgeConfig(node, link.gateway, config_id, kStartUs - 500);
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 11, 1, 1000), kStartUs));

  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  constexpr uint64_t kRequestUs = kStartUs + 1'000;
  PublishCommand(intake_pub, IntakeRequest(cfg, 4.0));
  node.Tick(kRequestUs);
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));
  ASSERT_EQ(node.owner_timeouts("intake"), 0u);

  // Keep the link fresh while intake goes silent past its owner timeout, then
  // recovers, times out a second time, and recovers again so requests (3),
  // cumulative timeouts (2), and final timed_out (0) are pairwise distinct.
  const uint64_t timeout1_us = kRequestUs + owner_timeout_us + 1;
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 11, 1, 2000),
                          kRequestUs + owner_timeout_us));
  node.Tick(timeout1_us);
  ASSERT_EQ(node.owner_timeouts("intake"), 1u);
  ASSERT_TRUE(node.is_subsystem_timed_out("intake"));

  const uint64_t request2_us = timeout1_us + 1'000;
  PublishCommand(intake_pub, IntakeRequest(cfg, 4.0));
  node.Tick(request2_us);
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));

  const uint64_t timeout2_us = request2_us + owner_timeout_us + 1;
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 11, 1, 3000),
                          request2_us + owner_timeout_us));
  node.Tick(timeout2_us);
  ASSERT_EQ(node.owner_timeouts("intake"), 2u);
  ASSERT_TRUE(node.is_subsystem_timed_out("intake"));

  const uint64_t request3_us = timeout2_us + 1'000;
  PublishCommand(intake_pub, IntakeRequest(cfg, 4.0));
  node.Tick(request3_us);
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));
  ASSERT_EQ(node.owner_timeouts("intake"), 2u);

  const auto [exit_code, output] = RunStoppedCapturingStdout(node);
  EXPECT_EQ(exit_code, 0) << output;
  EXPECT_NE(
      output.find(
          "hardware_node: sub=intake requests=3 timeouts=2 timed_out=0\n"),
      std::string::npos)
      << output;
  EXPECT_NE(
      output.find(
          "hardware_node: sub=drivetrain requests=0 timeouts=0 timed_out=0\n"),
      std::string::npos)
      << output;
}

// REQ-OPS-20 (TODO.md RT-28): /hw/status carries the bridge's UDP
// socket and incoming State loss counters (socket_send_failures_count,
// socket_reopens_count, state_sequence_gaps_count, state_decode_failures_count,
// socket_send_would_block_count).
TEST(HardwareNodeTest, BridgeStatusReportsUdpSocketAndStateLossCounters) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  ipc::Subscriber<bridge::BridgeStatus> status_sub{
      bridge::topics::kStatus,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST}};

  // 1. Trigger a permanent send error (reopens the socket) and a transient
  // send error (counts a send failure without reopening).
  node.set_seams({.send_error = &TakeSendError});
  pending_send_error = EPIPE;
  node.Tick(1'000'000);  // clock probe fails -> send_failures=1, socket closed
  ASSERT_EQ(node.socket_counters().send_failures, 1u);
  ASSERT_EQ(node.socket_counters().reopens, 0u);
  node.Tick(1'001'000);  // reopens socket -> reopens=1, probe succeeds
  ASSERT_EQ(node.socket_counters().reopens, 1u);

  pending_send_error = ECONNREFUSED;
  node.Tick(1'200'000);  // next probe fails transiently -> send_failures=2
  ASSERT_EQ(node.socket_counters().send_failures, 2u);
  ASSERT_EQ(node.socket_counters().reopens, 1u);

  // 2. Send seq 1, a corrupt frame (decode failure), then seq 6 (gap of 4).
  uint64_t now_us = 1'220'000;
  DeliverRawDatagram(node, now_us, 5'000,
                     [&] { SendRawClockProbeSeq(link.gateway, 1); });
  const uint8_t garbage[] = {0xDE, 0xAD, 0xBE, 0xEF};
  DeliverRawDatagram(node, now_us, 5'000, [&] {
    ASSERT_EQ(::send(link.gateway.NativeFd(), garbage, sizeof(garbage), 0),
              static_cast<ssize_t>(sizeof(garbage)));
  });
  DeliverRawDatagram(node, now_us, 5'000,
                     [&] { SendRawClockProbeSeq(link.gateway, 6); });

  // Ensure a fresh /hw/status publication after draining.
  now_us += 20'000;
  node.Tick(now_us);

  const auto published = status_sub.read();
  ASSERT_TRUE(published.has_value());
  const bridge::BridgeStatus status = *published;
  EXPECT_EQ(status.socket_send_failures_count(), 2u);
  EXPECT_EQ(status.socket_reopens_count(), 1u);
  EXPECT_EQ(status.state_sequence_gaps_count(), 4u);
  EXPECT_EQ(status.state_decode_failures_count(), 1u);
  EXPECT_EQ(status.socket_send_would_block_count(), 0u);
  EXPECT_TRUE(status == node.Status(now_us));

  // 3. A send the socket cannot take now (EAGAIN), from a socket whose send
  // buffer is full: a stream pair, filled to the last byte, put in place of
  // the bridge's socket on its descriptor. A datagram socket's sends on
  // loopback do not block, and a full Unix datagram socket says ENOBUFS on
  // macOS.
  std::array<int, 2> pair{-1, -1};
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_STREAM, 0, pair.data()), 0);
  ASSERT_EQ(::fcntl(pair[0], F_SETFL, O_NONBLOCK), 0);
  std::array<uint8_t, 4096> fill{};
  while (::send(pair[0], fill.data(), fill.size(), 0) > 0) {
  }
  while (::send(pair[0], fill.data(), 1, 0) > 0) {
  }
  ASSERT_TRUE(errno == EAGAIN || errno == EWOULDBLOCK) << std::strerror(errno);
  ASSERT_GE(::dup2(pair[0], node.udp_fd()), 0);
  ::close(pair[0]);
  uint64_t would_block = 0;
  // Each Tick to the next unanswered probe's retry, which finds it full.
  for (int i = 0; i < 10 && would_block == 0; ++i) {
    now_us += 20'000;
    node.Tick(now_us);
    const auto latest = status_sub.read();
    if (latest) would_block = latest->socket_send_would_block_count();
  }
  EXPECT_GE(would_block, 1u);
  link.node.reset();  // closes the full end before its peer
  ::close(pair[1]);
}

// REQ-OPS-20: /hw/status publishes on the first tick and then at 50 Hz
// (kStatusPeriodUs = 20 ms — neither suppressed to a slower cadence nor
// published on intermediate <20 ms ticks), and carries non-zero, accurate
// clock_offset_us and clock_offset_uncertainty_us once converged.
TEST(HardwareNodeTest, PublishesStatusAt50HzWithConvergedClockOffset) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  ipc::Subscriber<bridge::BridgeStatus> status_sub{
      bridge::topics::kStatus,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::SEQUENCE}};

  constexpr uint64_t kStartUs = 2'000'000;
  constexpr uint64_t kStatusPeriodUs = 20'000;
  constexpr int64_t kTrueOffsetUs = 1'500'000;
  constexpr uint64_t kBootId = 11;

  // Initial tick publishes /hw/status #0 (not yet converged) and sends probe 1.
  node.Tick(kStartUs);
  const auto initial = status_sub.read();
  ASSERT_TRUE(initial.has_value());
  EXPECT_FALSE(status_sub.read().has_value());
  EXPECT_FALSE(initial->clock_offset_valid());
  EXPECT_EQ(initial->clock_offset_us(), 0);
  EXPECT_EQ(initial->clock_offset_uncertainty_us(), 0u);

  auto pending_probe = ReceiveNextProbeUs(gateway);
  ASSERT_TRUE(pending_probe.has_value());
  ASSERT_EQ(*pending_probe, kStartUs);

  State state = TrustState(config_id, kBootId, 1, 0);
  state.flags = kConfigured;
  std::vector<bridge::BridgeStatus> published;

  // Drive 6 consecutive 20 ms intervals (120 ms total) with intermediate 5 ms
  // ticks and a 1 us pre-boundary tick in each interval.
  for (uint64_t k = 1; k <= 6; ++k) {
    SCOPED_TRACE(k);
    const uint64_t interval_start = kStartUs + (k - 1) * kStatusPeriodUs;
    const uint64_t interval_end = kStartUs + k * kStatusPeriodUs;

    // +5 ms: echo the interval's clock probe (t1 = interval_start,
    // t2 = interval_start + 5 ms - kTrueOffsetUs); no status published yet.
    const uint64_t t_echo = interval_start + 5'000;
    state.sample_time_us = t_echo - static_cast<uint64_t>(kTrueOffsetUs);
    state.clock_probe_time_us = *pending_probe;
    ASSERT_TRUE(InjectState(node, gateway, state, t_echo));
    EXPECT_FALSE(status_sub.read().has_value())
        << "early /hw/status at " << t_echo;

    // +6 ms: complete the causal two-way exchange (t4 = interval_start + 6 ms,
    // RTT = 6 ms -> midpoint offset = 1'498'000 us, half-RTT = 3'000 us).
    const uint64_t t_complete = interval_start + 6'000;
    node.Tick(t_complete);
    EXPECT_FALSE(status_sub.read().has_value())
        << "early /hw/status at " << t_complete;

    // +10 ms and +15 ms: intermediate hardware ticks inject States without
    // publishing /hw/status.
    for (const uint64_t offset_us : {10'000u, 15'000u}) {
      const uint64_t t = interval_start + offset_us;
      state.sample_time_us = t - static_cast<uint64_t>(kTrueOffsetUs);
      state.clock_probe_time_us = 0;
      ASSERT_TRUE(InjectState(node, gateway, state, t));
      EXPECT_FALSE(status_sub.read().has_value())
          << "early /hw/status at " << t;
    }

    // 1 us before the 20 ms cadence boundary: still no status publication.
    node.Tick(interval_end - 1);
    EXPECT_FALSE(status_sub.read().has_value())
        << "1 us early /hw/status at " << (interval_end - 1);

    // At exactly +20 ms: publishes exactly one /hw/status and the next probe.
    node.Tick(interval_end);
    const auto status = status_sub.read();
    ASSERT_TRUE(status.has_value())
        << "missing 50 Hz /hw/status at " << interval_end;
    EXPECT_FALSE(status_sub.read().has_value())
        << "duplicate /hw/status at " << interval_end;
    published.push_back(*status);

    pending_probe = ReceiveNextProbeUs(gateway);
    ASSERT_TRUE(pending_probe.has_value());
    EXPECT_EQ(*pending_probe, interval_end);
  }

  ASSERT_EQ(published.size(), 6u);
  // Intervals 1 and 2 have 3 and 6 States (< kConvergedSamples = 8).
  EXPECT_FALSE(published[0].clock_offset_valid());
  EXPECT_FALSE(published[1].clock_offset_valid());
  // Intervals 3..6 have >= 8 States and fresh 6 ms two-way exchanges.
  for (std::size_t i = 2; i < published.size(); ++i) {
    SCOPED_TRACE(i);
    const bridge::BridgeStatus& s = published[i];
    EXPECT_TRUE(s.clock_offset_valid());
    EXPECT_EQ(s.clock_boot_id(), kBootId);
    EXPECT_EQ(s.clock_offset_us(), 1'498'000);
    EXPECT_EQ(s.clock_min_round_trip_us(), 6'000u);
    EXPECT_GE(s.clock_offset_uncertainty_us(), 3'000u);
    EXPECT_LE(s.clock_offset_uncertainty_us(), 4'000u);
    EXPECT_LE(std::abs(s.clock_offset_us() - kTrueOffsetUs),
              static_cast<int64_t>(s.clock_offset_uncertainty_us()));
  }
}

// A corrupt or spoofed far-future State sample_time_us within an
// active boot (including UINT64_MAX) is dropped at the ordering gate (counted
// in /hw/status clock_ignored_count) without advancing last_sample_time_us_,
// publishing on /hw/state, refreshing state_age_us, or invalidating active
// subsystem demands, so subsequent valid States keep the link alive. Long
// legitimate outages, burst jitter within the margin, and new gateway boots
// remain accepted.
// REQ-RT-27, REQ-OPS-20
TEST(HardwareNodeTest, FarFutureStateSampleTimeIsIgnoredWithoutLockingOutBoot) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const uint16_t roller = cfg.subsystems.at("intake").motors[0];
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  ipc::Subscriber<Packet> state_sub{
      kStateTopic,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST}};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};

  // Acknowledge config and establish active driving on boot 11.
  constexpr uint64_t kStartUs = 1'000'000;
  AcknowledgeConfig(node, link.gateway, config_id, kStartUs - 500);

  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 11, 1, 1'000), kStartUs));
  ASSERT_TRUE(state_sub.read().has_value());
  PublishCommand(intake_pub, IntakeRequest(cfg, 4.0));
  node.Tick(kStartUs + 1'000);
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));
  ASSERT_DOUBLE_EQ(MotorOf(node.current_command(), roller).demand, 4.0);
  const uint64_t ignored_before =
      node.Status(kStartUs + 1'000).clock_ignored_count();

  // 1. Corrupt far-future States (+60 s and UINT64_MAX, even carrying a new
  // epoch and disabled flags) are dropped whole: nothing published on
  // /hw/state, active demands stay intact, freshness is NOT refreshed, and
  // clock_ignored_count increments for each.
  State future_60s = TrustState(config_id, 11, 9, 60'001'000);
  future_60s.flags = kConfigured;  // disabled
  ASSERT_TRUE(InjectState(node, link.gateway, future_60s, kStartUs + 5'000));
  EXPECT_FALSE(state_sub.read().has_value());
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_DOUBLE_EQ(MotorOf(node.current_command(), roller).demand, 4.0);

  State future_max =
      TrustState(config_id, 11, 10, std::numeric_limits<uint64_t>::max());
  ASSERT_TRUE(InjectState(node, link.gateway, future_max, kStartUs + 10'000));
  EXPECT_FALSE(state_sub.read().has_value());
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_DOUBLE_EQ(MotorOf(node.current_command(), roller).demand, 4.0);

  const bridge::BridgeStatus after_corrupt = node.Status(kStartUs + 10'000);
  EXPECT_EQ(after_corrupt.clock_ignored_count(), ignored_before + 2);
  EXPECT_EQ(after_corrupt.state_age_us(), 10'000u)
      << "dropped far-future States must not refresh freshness";

  // 2. Subsequent valid States of boot 11 are accepted, published, and admit
  // fresh subsystem requests.
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 11, 1, 16'000),
                          kStartUs + 15'000));
  const auto valid_pkt = state_sub.read();
  ASSERT_TRUE(valid_pkt.has_value());
  State decoded{};
  ASSERT_TRUE(Decode(valid_pkt->bytes(), decoded));
  EXPECT_EQ(decoded.boot_id, 11u);
  EXPECT_EQ(decoded.sample_time_us, 16'000u);
  EXPECT_EQ(node.Status(kStartUs + 15'000).state_age_us(), 0u);

  Command next_req = IntakeRequest(cfg, 6.0);
  next_req.observed_time_us = 16'000;
  PublishCommand(intake_pub, next_req);
  node.Tick(kStartUs + 16'000);
  EXPECT_EQ(node.identity_rejected(), 0u);
  EXPECT_DOUBLE_EQ(MotorOf(node.current_command(), roller).demand, 6.0);

  // 3. Burst jitter: a delayed frame followed by a prompt frame at the same
  // bridge timestamp (within the 1 s margin) is accepted.
  const uint64_t burst_now = kStartUs + 220'000;
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 11, 1, 21'000), burst_now));
  ASSERT_TRUE(state_sub.read().has_value());
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 11, 1, 221'000), burst_now));
  ASSERT_TRUE(state_sub.read().has_value());

  // 4. Legitimate 10 s link outage (both clocks advance 10 s, gateway 1000 ppm
  // fast = +10 ms) recovers cleanly on the same boot.
  const uint64_t after_outage_now = burst_now + 10'000'000;
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 11, 1, 221'000 + 10'010'000),
                          after_outage_now));
  const auto recovered = state_sub.read();
  ASSERT_TRUE(recovered.has_value());
  ASSERT_TRUE(Decode(recovered->bytes(), decoded));
  EXPECT_EQ(decoded.sample_time_us, 221'000u + 10'010'000u);
  EXPECT_FALSE(node.Status(after_outage_now).alert_error_link_lost());

  // 5. A new boot resets the baseline and accepts an arbitrary starting
  // sample_time_us (far above the prior boot).
  const uint64_t reboot_now = after_outage_now + 5'000;
  ASSERT_TRUE(InjectState(
      node, link.gateway,
      Answering(node, TrustState(config_id, 12, 1, 900'000'000'000ULL)),
      reboot_now));
  const auto rebooted = state_sub.read();
  ASSERT_TRUE(rebooted.has_value());
  ASSERT_TRUE(Decode(rebooted->bytes(), decoded));
  EXPECT_EQ(decoded.boot_id, 12u);
  EXPECT_EQ(decoded.sample_time_us, 900'000'000'000ULL);
}

// The boot switch against the gateway every controller runs (Endpoint over
// loopback UDP), not a fixture's echo: the gateway program restarts under a
// new boot id after its predecessor has been silent past the probe retry, so
// the bridge has an unanswered probe outstanding. The new boot is entered
// once a State of it answers a probe, within kProbePeriodUs plus two gateway
// ticks (it echoes a probe on the tick after the one that drains it) of its
// first State, and no State of it is published before.
// REQ-SAFE-11
TEST(HardwareNodeTest, ARestartedGatewayIsEnteredOnceItAnswersAProbe) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg, /*open_gateway=*/false));
  HardwareNode& node = link.node.value();
  ipc::Subscriber<Packet> state_sub{kStateTopic};
  constexpr uint64_t kPeriodUs = 5000;
  // One bridge millisecond; on a gateway tick, the gateway's State first,
  // waited for at the bridge's socket. A probe the bridge sends is waited for
  // at the gateway's socket, so the gateway's next tick drains it whatever
  // the loopback's delivery latency (until boot B is entered no other frame
  // is in flight to it: the bridge has no demand to command, and pushes its
  // configuration only to an entered boot).
  const auto step = [&](Endpoint* endpoint, uint64_t now_us,
                        uint64_t gateway_us) {
    if (endpoint != nullptr && now_us % kPeriodUs == 0) {
      ASSERT_EQ(endpoint->Tick(gateway_us, false), protocol::UdpStatus::kOk);
      pollfd readable{node.udp_fd(), POLLIN, 0};
      ASSERT_EQ(::poll(&readable, 1, 10'000), 1);
    }
    node.Tick(now_us);
    if (endpoint != nullptr && node.last_probe_send_us() == now_us) {
      pollfd readable{endpoint->NativeFd(), POLLIN, 0};
      ASSERT_EQ(::poll(&readable, 1, 10'000), 1)
          << "the probe sent at " << now_us << " never reached the gateway";
    }
  };
  const auto published_boot = [&]() -> uint64_t {
    uint64_t boot = 0;
    while (const auto packet = state_sub.read()) {
      State state{};
      if (Decode(packet->bytes(), state)) boot = state.boot_id;
    }
    return boot;
  };

  uint64_t now_us = 1'000'000;
  Release(link.gateway_reservation);
  {
    SimBackend backend;
    Gateway gateway{backend, 0xA};
    Endpoint endpoint{gateway};
    ASSERT_EQ(endpoint.Open("127.0.0.1", link.gateway_port, "127.0.0.1",
                            link.node_port),
              protocol::UdpStatus::kOk);
    for (; now_us < 1'200'000; now_us += 1000) {
      step(&endpoint, now_us, now_us + 5'000'000'000ULL);
    }
  }
  ASSERT_EQ(node.clock().boot_id(), 0xAu);
  EXPECT_EQ(published_boot(), 0xAu);
  // Silent past the probe retry; boot B starts 1 ms after a retried probe,
  // which it never received.
  const uint64_t retried_from_us = now_us + 200'000;
  uint64_t probe_us = node.last_probe_send_us();
  for (; !(now_us > retried_from_us && node.last_probe_send_us() != probe_us);
       now_us += 1000) {
    probe_us = now_us > retried_from_us ? probe_us : node.last_probe_send_us();
    step(nullptr, now_us, 0);
  }
  now_us = (now_us / kPeriodUs + 1) * kPeriodUs;
  const uint64_t restart_us = now_us;
  SimBackend backend;
  Gateway gateway{backend, 0xB};
  Endpoint endpoint{gateway};
  ASSERT_EQ(endpoint.Open("127.0.0.1", link.gateway_port, "127.0.0.1",
                          link.node_port),
            protocol::UdpStatus::kOk);
  uint64_t entered_us = 0;
  for (; now_us < restart_us + 200'000 && entered_us == 0; now_us += 1000) {
    step(&endpoint, now_us, now_us - restart_us + 1000);
    const uint64_t boot = published_boot();
    if (node.clock().boot_id() == 0xB) {
      EXPECT_EQ(boot, 0xBu);
      entered_us = now_us;
    } else {
      EXPECT_EQ(boot, 0u) << "a State of boot B published before it answered";
    }
  }
  ASSERT_NE(entered_us, 0u) << "boot B never entered";
  // Plus one bridge step: this loop's Tick granularity.
  EXPECT_LE(entered_us - restart_us, 20'000u + 2 * kPeriodUs + 1000u)
      << "entered " << entered_us - restart_us << " us after its first State";
}

// The clock ordering gate over loopback UDP:
// 1. A delayed buffered State after a >500 s outage never pulls the prompt
//    anchor backward or locks out the live State immediately behind it.
// 2. An unseen boot whose States reach the bridge first as an SO_RCVBUF
//    drain of stale frames after a 3 s stall answers no probe with them, so
//    none of them enters the boot or anchors its clock; its first live State
//    answering a probe enters it, and the boot is never locked out, while an
//    isolated corrupt jump afterward is still ignored. (A stale anchor is
//    reachable only on the first boot after the bridge starts; the two-frame
//    re-sync that recovers it is ClockOffset's
//    UnseenBootStallTailDropRecoversOnTwoConsistentLiveFrames.)
// REQ-RT-27, REQ-OPS-20, REQ-SAFE-11
TEST(HardwareNodeTest,
     StateOrderingRecoversFromLongOutageDelayedFrameAndUnseenBootStall) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const uint16_t roller = cfg.subsystems.at("intake").motors[0];
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  ipc::Subscriber<Packet> state_sub{
      kStateTopic,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST}};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};

  // Configure bridge and establish boot 11.
  constexpr uint64_t kStartUs = 1'000'000;
  AcknowledgeConfig(node, link.gateway, config_id, kStartUs - 500);
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 11, 1, 1'000'000), kStartUs));
  ASSERT_TRUE(state_sub.read().has_value());

  // 1. 1000 s outage + 1.5 s delayed buffered State + live State 5 ms later.
  const uint64_t delayed_now = kStartUs + 1'001'000'000ULL;
  const uint64_t delayed_sample = 1'000'000 + 999'500'000ULL;
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 11, 1, delayed_sample),
                          delayed_now));
  ASSERT_TRUE(state_sub.read().has_value());

  const uint64_t live_now = delayed_now + 5'000;
  const uint64_t live_sample = 1'000'000 + 1'001'005'000ULL;
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 11, 1, live_sample), live_now));
  const auto live_pkt = state_sub.read();
  ASSERT_TRUE(live_pkt.has_value())
      << "live State after long-outage delayed packet must not be locked out";
  State decoded{};
  ASSERT_TRUE(Decode(live_pkt->bytes(), decoded));
  EXPECT_EQ(decoded.sample_time_us, live_sample);
  const bridge::BridgeStatus after_outage = node.Status(live_now);
  EXPECT_EQ(after_outage.clock_ignored_count(), 0u);
  EXPECT_FALSE(after_outage.alert_error_link_lost());

  Command live_req = IntakeRequest(cfg, 5.0);
  live_req.observed_time_us = live_sample;
  PublishCommand(intake_pub, live_req);
  node.Tick(live_now + 1'000);
  EXPECT_EQ(node.identity_rejected(), 0u);
  EXPECT_DOUBLE_EQ(MotorOf(node.current_command(), roller).demand, 5.0);

  // 2. Unseen boot 12 starting during a 3 s bridge stall + SO_RCVBUF
  // tail-drop (stale frames 10.000 s .. 11.000 s drained at receipt
  // 13.000 s .. 13.001 s). They answer no probe of this bridge's (the boot
  // began while it was stalled), so none enters boot 12: no stale anchor.
  const uint64_t boot12_receipt_base = live_now + 10'000'000ULL;
  const uint64_t ignored_before_boot12 =
      node.Status(boot12_receipt_base).clock_ignored_count();
  for (uint64_t i = 0; i <= 20; ++i) {
    ASSERT_TRUE(
        InjectState(node, link.gateway,
                    TrustState(config_id, 12, 1, 10'000'000 + 50'000 * i),
                    boot12_receipt_base + (i == 0 ? 0 : 1'000)));
    EXPECT_FALSE(state_sub.read().has_value());
  }
  EXPECT_EQ(node.Status(boot12_receipt_base + 1'000).clock_boot_id(), 11u);
  EXPECT_EQ(node.Status(boot12_receipt_base + 1'000).clock_ignored_count(),
            ignored_before_boot12 + 21);

  // The bridge probes; boot 12's first live State answering it enters the
  // boot at once, its own sample the anchor.
  const uint64_t live1_now = boot12_receipt_base + 5'000;
  node.Tick(live1_now - 1'000);
  ASSERT_GE(node.last_probe_send_us(), boot12_receipt_base);
  ASSERT_TRUE(InjectState(
      node, link.gateway,
      Answering(node, TrustState(config_id, 12, 1, 13'005'000)), live1_now));
  State decoded12{};
  const auto entered_pkt = state_sub.read();
  ASSERT_TRUE(entered_pkt.has_value());
  ASSERT_TRUE(Decode(entered_pkt->bytes(), decoded12));
  EXPECT_EQ(decoded12.boot_id, 12u);
  // Re-ACK config for the new boot so the bridge is configured on boot 12.
  AcknowledgeConfig(node, link.gateway, config_id, live1_now + 100, /*seq=*/2);
  const uint64_t live2_now = boot12_receipt_base + 10'000;
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 12, 1, 13'010'000), live2_now));
  const auto resynced_pkt = state_sub.read();
  ASSERT_TRUE(resynced_pkt.has_value());
  ASSERT_TRUE(Decode(resynced_pkt->bytes(), decoded));
  EXPECT_EQ(decoded.boot_id, 12u);
  EXPECT_EQ(decoded.sample_time_us, 13'010'000u);
  EXPECT_EQ(node.Status(live2_now).state_age_us(), 0u);
  EXPECT_FALSE(node.Status(live2_now).alert_error_link_lost());

  Command boot12_req = IntakeRequest(cfg, 7.0);
  boot12_req.boot_id = 12;
  boot12_req.observed_time_us = 13'010'000;
  PublishCommand(intake_pub, boot12_req);
  node.Tick(live2_now + 1'000);
  EXPECT_EQ(node.identity_rejected(), 0u);
  EXPECT_DOUBLE_EQ(MotorOf(node.current_command(), roller).demand, 7.0);

  // After re-sync, an isolated corrupt +60 s State is still ignored without
  // locking out live State 3.
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 12, 9, 73'010'000),
                          live2_now + 5'000));
  EXPECT_FALSE(state_sub.read().has_value());
  EXPECT_EQ(node.Status(live2_now + 5'000).clock_ignored_count(),
            ignored_before_boot12 + 22);
  ASSERT_TRUE(InjectState(node, link.gateway,
                          TrustState(config_id, 12, 1, 13'020'000),
                          live2_now + 10'000));
  EXPECT_TRUE(state_sub.read().has_value());
}

}  // namespace
}  // namespace talos::hardware
