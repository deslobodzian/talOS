// HardwareNode against a fake gateway on loopback UDP, ticked on synthetic
// time: the integration tier (docs/TESTING.md §2). The request trust rules
// are tested without a socket in trust_test.cc, through the frame handler
// this file's datagrams reach (HardwareNode::HandleGatewayFrame); here
// logging/replay, --sim enforcement, status, protocol logging, clock-probe
// bounds, configuration retry, and NextDutyUs cross the socket.

#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "node.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/bridge/hardware_node_test_helpers.h"
#include "talOS/bridge/in_process_gateway.h"
#include "talOS/bridge/node_test_support.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/context.h"
#include "talOS/events/input_replay.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/manifest.h"
#include "talOS/events/os/poller.h"
#include "talOS/events/time.h"
#include "talOS/hardware/endpoint.h"
#include "talOS/hardware/merge.h"
#include "talOS/process/test_support.h"
#include "talOS/protocol/udp_test_helpers.h"

namespace talos::hardware {
namespace {
using namespace bridge_test;  // NOLINT(google-build-using-namespace)
using talos::testing::ReadTextFile;
using talos::testing::ScopedTempDir;
using talos::testing::WriteTextFile;

std::string HardwareNodeExecutable() {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  EXPECT_TRUE(runfiles) << error;
  const char* executable_path = std::getenv("HARDWARE_NODE");
  EXPECT_NE(executable_path, nullptr);
  if (!runfiles || executable_path == nullptr) return {};
  return runfiles->Rlocation(executable_path);
}

// Guards: hardware_node --log records the merged /hw/command, the decoded
// /hw/state and every /hw/status it publishes, each status SEND with the
// transport sequence and publication stamp a live reader received for it
// (what input replay matches a reader's copy to the bridge's SEND by),
// its payload the status with the bridge's protocol. A run that ends on its
// own (here at --duration-s) ends the log with an EXIT record, as an event
// loop's does: input replay judges a log_gap session's log with its EXIT by
// its GAP records, and refuses one without it.
// REQ-OPS-21, REQ-OPS-44, REQ-OPS-14
TEST(HardwareNodeTest, LogOptionRecordsSentCommandsAndReceivedStates) {
  ScopedTempDir dir;
  const std::string config_path = (dir.path() / "bridge.toml").string();
  const std::string log_path = (dir.path() / "bridge.tlog").string();
  WriteTextFile(config_path, kTrustToml);
  const std::string executable = HardwareNodeExecutable();
  ASSERT_FALSE(executable.empty());
  // Keep both ephemeral ports reserved until their respective owners open.
  // Fixed ports collide when Bazel runs repetitions concurrently.
  uint16_t gateway_port = 0;
  uint16_t node_port = 0;
  int gateway_reservation = ReservePort(gateway_port);
  int node_reservation = ReservePort(node_port);
  const bool reserved = gateway_reservation >= 0 && node_reservation >= 0;
  Release(gateway_reservation);
  if (!reserved) Release(node_reservation);
  ASSERT_TRUE(reserved);
  const std::string gateway_port_arg = std::to_string(gateway_port);
  const std::string node_port_arg = std::to_string(node_port);
  protocol::RuntimeUdpPeer gateway;
  ASSERT_EQ(gateway.Open("127.0.0.1", gateway_port, "127.0.0.1", node_port),
            protocol::UdpStatus::kOk);
  ipc::Publisher<Packet> pub{RequestTopic("intake")};
  // A live /hw/status reader, in sequence, registered before the bridge
  // starts: every status it publishes, (transport sequence, publish stamp).
  RTMSQueue status_reader{
      bridge::topics::kStatus,
      sizeof(bridge::BridgeStatus),
      alignof(bridge::BridgeStatus),
      schema::Of<bridge::BridgeStatus>(),
      MAX_SLOTS,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::SEQUENCE}};
  const std::optional<std::size_t> status_reader_id =
      status_reader.register_reader();
  ASSERT_TRUE(status_reader_id);
  Release(node_reservation);
  const pid_t child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    execl(executable.c_str(), executable.c_str(), "--config",
          config_path.c_str(), "--sim", "--remote-port",
          gateway_port_arg.c_str(), "--local-port", node_port_arg.c_str(),
          "--duration-s", "1", "--log", log_path.c_str(), nullptr);
    _exit(127);
  }
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  State state = TrustState(NodeConfigId(cfg), 42, 1, 1000);
  Packet packet{};
  packet.size = static_cast<uint32_t>(Encode(state, packet.data));
  Command request{};
  request.config_id = state.config_id;
  request.boot_id = state.boot_id;
  request.epoch = state.epoch;
  request.observed_time_us = state.sample_time_us;
  request.count = 1;
  request.motors[0] = {cfg.subsystems.at("intake").motors[0], Mode::kVoltage, 0,
                       3.5, 0.0};
  bool received_command = false;
  bool published_request = false;
  // Send until the child has answered or exited: its one second starts only
  // after its startup, which a loaded host can stretch past any fixed window.
  int status = 0;
  bool reaped = false;
  const auto give_up =
      std::chrono::steady_clock::now() + std::chrono::seconds{20};
  while (!reaped && std::chrono::steady_clock::now() < give_up) {
    gateway.SendFrame(protocol::FrameType::kHardwareState, 0, 1000,
                      packet.data.data(), packet.size);
    protocol::DecodedFrame frame;
    while (gateway.TryReceive(&frame) == protocol::UdpStatus::kOk) {
      EXPECT_EQ(frame.header.flags, 0u);
      // Configuration is sent only after accepting the gateway state. Wait
      // for that identity barrier, then publish exactly once. Re-publishing
      // while waiting for UDP receipt could legitimately reactivate a demand
      // after its first subsystem timeout on a delayed parent process.
      if (frame.header.type == protocol::FrameType::kHardwareConfig &&
          !published_request) {
        PublishCommand(pub, request);
        published_request = true;
      }
      if (frame.header.type == protocol::FrameType::kHardwareCommand) {
        received_command = true;
      }
    }
    if (received_command) break;
    reaped = waitpid(child, &status, WNOHANG) == child;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if (!reaped) {
    ASSERT_EQ(waitpid(child, &status, 0), child);
  }
  ASSERT_TRUE(WIFEXITED(status));
  ASSERT_EQ(WEXITSTATUS(status), 0);
  ASSERT_TRUE(received_command);
  ASSERT_TRUE(published_request);
  // The ring holds the run's ~50 statuses (1 s at 50 Hz) well within its
  // window, so reading after the bridge exited loses none.
  std::vector<std::pair<uint64_t, int64_t>> statuses_seen;
  {
    bridge::BridgeStatus published{};
    MessageInfo info{};
    while (status_reader.read_next(
               *status_reader_id,
               std::as_writable_bytes(std::span{&published, 1}),
               info) == ReadResult::OK) {
      statuses_seen.emplace_back(info.sequence, info.publish_time_ns);
    }
  }
  ASSERT_FALSE(statuses_seen.empty());
  event::log::LogReader reader(log_path);
  bool logged_command = false;
  bool logged_neutral = false;
  bool logged_state = false;
  std::vector<std::pair<uint64_t, int64_t>> statuses_logged;
  std::optional<event::EventKind> last_kind;
  event::log::LogReader::Record record;
  while (reader.next(record)) {
    const auto kind = static_cast<event::EventKind>(record.header.kind);
    ASSERT_NE(last_kind, event::EventKind::EXIT) << "a record after the EXIT";
    last_kind = kind;
    if (kind == event::EventKind::EXIT) continue;
    ASSERT_LT(record.header.source_id, reader.manifest().size());
    const auto& source = reader.manifest()[record.header.source_id];
    if (source.name == bridge::topics::kStatus) {
      ASSERT_EQ(record.header.kind,
                static_cast<std::uint16_t>(event::EventKind::SEND));
      ASSERT_EQ(record.payload.size(), sizeof(bridge::BridgeStatus));
      bridge::BridgeStatus logged{};
      std::memcpy(&logged, record.payload.data(), sizeof(logged));
      EXPECT_EQ(logged.protocol_version_id(), protocol::kProtocolVersion);
      statuses_logged.emplace_back(record.header.sequence,
                                   record.header.publish_time_ns);
      continue;
    }
    ASSERT_EQ(record.payload.size(), sizeof(Packet));
    Packet logged{};
    std::memcpy(&logged, record.payload.data(), sizeof(logged));
    if (source.name == kCommandTopic) {
      Command command{};
      ASSERT_TRUE(Decode(logged.bytes(), command));
      EXPECT_EQ(command.boot_id, 42u);
      // One publication may produce active heartbeats, then a final neutral
      // command. With no subsequent requests it must never reactivate.
      if (command.motors[1].mode == Mode::kVoltage) {
        EXPECT_FALSE(logged_neutral);
        EXPECT_DOUBLE_EQ(command.motors[1].demand, 3.5);
        logged_command = true;
      } else {
        EXPECT_TRUE(logged_command);
        EXPECT_EQ(command.motors[1].mode, Mode::kNeutral);
        EXPECT_DOUBLE_EQ(command.motors[1].demand, 0.0);
        logged_neutral = true;
      }
    } else if (source.name == kStateTopic) {
      State decoded{};
      ASSERT_TRUE(Decode(logged.bytes(), decoded));
      EXPECT_EQ(decoded.boot_id, 42u);
      logged_state = true;
    }
  }
  EXPECT_TRUE(logged_command);
  EXPECT_TRUE(logged_neutral);
  EXPECT_TRUE(logged_state);
  EXPECT_EQ(statuses_logged, statuses_seen);
  EXPECT_EQ(last_kind, event::EventKind::EXIT)
      << "the log of a run that ended on its own has no EXIT record";
}

// A config that declares itself for simulation only (here
// through its own [robot] over an included deployable base, as a scaffolded
// robot_sim.toml does) never reaches a controller from a hardware_node started
// by hand without --sim: it exits non-zero naming the key, the config and the
// flag, having sent nothing. Its --describe, which opens nothing, still
// answers, so the launcher's --describe-only probe without --sim works.
// REQ-SAFE-40
TEST(HardwareNodeTest, ASimulationOnlyConfigRunsOnlyWithSim) {
  ScopedTempDir dir;
  const auto deployable_path = dir.path() / "simulation_only_deployable.toml";
  const std::string config_path =
      (dir.path() / "simulation_only.toml").string();
  WriteTextFile(deployable_path, kTrustToml);
  WriteTextFile(config_path, "include = \"" +
                                 deployable_path.filename().string() +
                                 "\"\n[robot]\nsimulation_only = true\n");
  const std::string executable = HardwareNodeExecutable();
  ASSERT_FALSE(executable.empty());
  // Runs hardware_node with `args`, its stdout and stderr in `output_path`,
  // and returns its exit status, or -1 if it did not exit.
  const auto run = [&executable](const std::vector<std::string>& args,
                                 const std::string& output_path) {
    std::vector<char*> argv;
    argv.reserve(args.size() + 2);
    argv.push_back(const_cast<char*>(executable.c_str()));
    for (const auto& arg : args) argv.push_back(const_cast<char*>(arg.c_str()));
    argv.push_back(nullptr);
    const pid_t child = fork();
    if (child < 0) return -1;
    if (child == 0) {
      const int out =
          open(output_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
      if (out < 0 || dup2(out, STDOUT_FILENO) < 0 ||
          dup2(out, STDERR_FILENO) < 0) {
        _exit(126);
      }
      execv(executable.c_str(), argv.data());
      _exit(127);
    }
    int status = 0;
    if (waitpid(child, &status, 0) != child || !WIFEXITED(status)) return -1;
    return WEXITSTATUS(status);
  };

  // The controller's end: a bound loopback socket the bridge would send its
  // probes and configuration to. The bridge's own port stays reserved
  // through its run: a bridge that refuses before it opens a socket never
  // needs it, and one that opened it first would fail to bind and say so
  // instead of naming the key, so the refusal is proved to come first.
  uint16_t gateway_port = 0;
  uint16_t node_port = 0;
  int gateway_reservation = ReservePort(gateway_port);
  int node_reservation = ReservePort(node_port);
  const bool reserved = gateway_reservation >= 0 && node_reservation >= 0;
  Release(gateway_reservation);
  if (!reserved) Release(node_reservation);
  ASSERT_TRUE(reserved);
  protocol::RuntimeUdpPeer gateway;
  ASSERT_EQ(gateway.Open("127.0.0.1", gateway_port, "127.0.0.1", node_port),
            protocol::UdpStatus::kOk);

  // --duration-s bounds a bridge that wrongly runs: it then exits 0 after
  // sending to the gateway, instead of hanging the test.
  const std::string run_output = (dir.path() / "run.txt").string();
  EXPECT_EQ(run({"--config", config_path, "--remote", "127.0.0.1",
                 "--remote-port", std::to_string(gateway_port), "--local-port",
                 std::to_string(node_port), "--duration-s", "1"},
                run_output),
            1);
  Release(node_reservation);
  const std::string message = ReadTextFile(run_output);
  EXPECT_NE(message.find(config_path + " sets [robot] simulation_only = true; "
                                       "hardware_node runs it only with --sim"),
            std::string::npos)
      << message;
  // Exact, not a wait: the bridge has exited, and a datagram it sent over
  // loopback was queued on this socket before its send returned.
  protocol::DecodedFrame frame;
  EXPECT_EQ(gateway.TryReceive(&frame), protocol::UdpStatus::kWouldBlock)
      << "the bridge sent a frame to the controller";

  const std::string describe_output = (dir.path() / "describe.json").string();
  EXPECT_EQ(run({"--config", config_path, "--describe"}, describe_output), 0)
      << ReadTextFile(describe_output);
  EXPECT_NE(ReadTextFile(describe_output).find("\"describe_version\""),
            std::string::npos)
      << ReadTextFile(describe_output);
}

// REQ-OPS-14: replaying a session into a node that did not watch /hw/state
// feeds it every State the bridge published once, with the transport
// sequence and publish stamp a live reader saw, including after a State the
// bridge received and refused (a duplicate). The session holds the bridge's
// --log and the log of one live reader, written as a node's loop writes it.
TEST(HardwareNodeTest, ReplayFeedsEachPublishedStateOnceAsReadersSawIt) {
  constexpr uint64_t kSession = 41;
  ScopedTempDir dir;
  const std::filesystem::path& session = dir.path();
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg, true, (session / "hardware_node.tlog").string(),
                        kSession));
  HardwareNode& node = link.node.value();

  RTMSQueue reader{
      kStateTopic,
      sizeof(Packet),
      alignof(Packet),
      schema::Of<Packet>(),
      MAX_SLOTS,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::SEQUENCE}};
  const std::optional<std::size_t> reader_id = reader.register_reader();
  ASSERT_TRUE(reader_id);
  constexpr std::uint16_t kWatcher = 0;
  auto reader_log = std::make_unique<event::log::LogWriter>(
      (session / "state_reader.tlog").string(), "state_reader",
      event::log::LogWriter::Options{}, kSession);
  reader_log->start(event::Manifest{event::Registration{
                        .id = kWatcher,
                        .kind = event::SourceKind::WATCHER,
                        .name = kStateTopic,
                        .message_bytes = sizeof(Packet),
                        .alignment = alignof(Packet),
                        .schema = schema::Of<Packet>(),
                    }},
                    event::Poller::now());

  // What the live reader saw: (sequence, publish time), in order.
  std::vector<std::pair<uint64_t, int64_t>> seen;
  const auto read_all = [&] {
    Packet packet{};
    MessageInfo info{};
    while (reader.read_next(*reader_id,
                            std::as_writable_bytes(std::span{&packet, 1}),
                            info) == ReadResult::OK) {
      seen.emplace_back(info.sequence, info.publish_time_ns);
      const event::MonotonicTime now = event::Poller::now();
      reader_log->dispatch(
          event::Context{
              .kind = event::EventKind::MESSAGE,
              .source_id = kWatcher,
              .event_time = now,
              .now = now,
              .publish_time =
                  event::MonotonicTime::from_nanos(info.publish_time_ns),
              .sequence = info.sequence,
          },
          std::as_bytes(std::span{&packet, 1}));
    }
  };

  const uint64_t config_id = NodeConfigId(cfg);
  // The third State repeats the second's sample time: received, refused.
  for (const auto& [sample_us, now_us] :
       std::vector<std::pair<uint64_t, uint64_t>>{
           {1000, 1000}, {2000, 2000}, {2000, 3000}, {4000, 4000}}) {
    ASSERT_TRUE(InjectState(node, link.gateway,
                            TrustState(config_id, 11, 1, sample_us), now_us));
    read_all();
  }
  ASSERT_EQ(node.states_received(), 4u);
  ASSERT_EQ(seen.size(), 3u);
  link.node.reset();  // flushes the bridge's log
  reader_log.reset();

  const event::RecordedSession replay{session.string(), "replay_consumer"};
  std::vector<std::pair<uint64_t, int64_t>> fed;
  for (const event::RecordedMessage& message : replay.messages()) {
    if (replay.topics()[message.topic].name == kStateTopic) {
      fed.emplace_back(message.sequence, message.time.nanos());
    }
  }
  EXPECT_EQ(fed, seen);
}

// /hw/status carries the bridge's counters, the age of the last controller
// state on the bridge clock, which actuator subsystems have gone quiet and
// whether the RoboRIO accepted the configuration.
TEST(HardwareNodeTest, PublishesBridgeStatus) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  const uint16_t drive = cfg.hardware.motors[0].id;
  Link link;
  ASSERT_TRUE(link.Open(cfg, /*open_gateway=*/false));
  HardwareNode& node = link.node.value();
  ipc::Subscriber<bridge::BridgeStatus> status_sub{
      bridge::topics::kStatus,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST}};

  // The first tick publishes. Nothing has arrived from the controller, so
  // no actuator subsystem is reported silent yet.
  node.Tick(999000);
  const bridge::BridgeStatus initial = node.Status(999000);
  EXPECT_EQ(initial.states_received_count(), 0u);
  EXPECT_EQ(initial.state_age_us(), 0u);
  EXPECT_EQ(initial.subsystem_count(), 2u);
  EXPECT_EQ(initial.timed_out_mask(), 0u);
  EXPECT_FALSE(initial.configured());
  auto published = status_sub.read();
  ASSERT_TRUE(published.has_value());
  const bridge::BridgeStatus first = published.value_or(bridge::BridgeStatus{});
  EXPECT_TRUE(first == initial);
  // Guards: every status names the hardware protocol of the bridge's own
  // build, before any State, so a session's log tools read its packets
  // under what the bridge spoke, not the launcher's constant. REQ-OPS-51
  EXPECT_EQ(first.protocol_version_id(), protocol::kProtocolVersion);

  ASSERT_TRUE(link.OpenGateway());
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  const uint64_t config_id = NodeConfigId(cfg);

  // The RoboRIO acknowledges this configuration.
  AcknowledgeConfig(node, gateway, config_id, 999500);
  EXPECT_TRUE(node.Status(999500).configured());

  // State age runs on the bridge clock from the frame's receipt.
  ASSERT_TRUE(
      InjectState(node, gateway, TrustState(config_id, 11, 1, 1000), 1000000));
  EXPECT_EQ(node.Status(1000000).states_received_count(), 1u);
  EXPECT_EQ(node.Status(1000000).state_age_us(), 0u);
  EXPECT_EQ(node.Status(1003500).state_age_us(), 3500u);

  // Only the drivetrain publishes, once: it (bit 0; intake is bit 1, sorted
  // name order) gets its bit one owner timeout later. The intake, never
  // heard, gets none.
  ipc::Publisher<talos::hardware::Packet> drive_pub{RequestTopic("drivetrain")};
  Command drive_ok{};
  drive_ok.config_id = config_id;
  drive_ok.boot_id = 11;
  drive_ok.epoch = 1;
  drive_ok.observed_time_us = 1000;
  drive_ok.count = 1;
  drive_ok.motors[0] = {drive, Mode::kVelocity, 0, 15.0, 0.0};
  PublishCommand(drive_pub, drive_ok);
  node.Tick(1001000);
  ASSERT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  ASSERT_TRUE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.Status(1001000).timed_out_mask(), 0u);
  const uint64_t owner_timeout_us =
      OwnerTimeoutUs(5000, cfg.hardware.command_timeout_us);
  EXPECT_EQ(node.Status(1001000 + owner_timeout_us + 1).timed_out_mask(),
            0b01u);
  EXPECT_EQ(node.Status(1001000).commands_sent_count(), 1u);

  // A later publication carries the status of its own tick, not the first
  // one's. Its cadence is PublishesStatusAt50HzWithConvergedClockOffset's.
  node.Tick(1020000);
  published = status_sub.read();
  ASSERT_TRUE(published.has_value());
  const bridge::BridgeStatus later = published.value_or(bridge::BridgeStatus{});
  EXPECT_TRUE(later == node.Status(1020000));
  // The drivetrain, quiet for 19 ms, is still inside its owner timeout.
  EXPECT_EQ(later.timed_out_mask(), 0u);
  EXPECT_EQ(later.state_age_us(), 20000u);
  EXPECT_TRUE(later.configured());
}

// Guards: the bridge's --log registers /hw/status as a sender of this build's
// BridgeStatus schema and records a status SEND among its first Tick's
// records, carrying the bridge's own hardware protocol. That is what the log
// tools' reader of a session's protocol relies on
// (talOS/launcher/hardware_record.cc FirstBridgeStatusVersion, which takes
// the first such SEND within a log's first second, else falls back to the
// manifest's version, the launcher's).
// REQ-OPS-51
TEST(HardwareNodeTest, TheFirstTickLogsTheBridgesProtocol) {
  ScopedTempDir dir;
  const std::string log_path = (dir.path() / "bridge_first_tick.tlog").string();
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg, true, log_path, 43));
  link.node->Tick(1000);
  link.node.reset();  // flushes the bridge's log

  event::log::LogReader reader{log_path};
  std::optional<uint16_t> status_id;
  for (const auto& source : reader.manifest()) {
    if (source.kind == event::SourceKind::SENDER &&
        source.name == bridge::topics::kStatus &&
        source.schema == schema::Of<bridge::BridgeStatus>()) {
      status_id = source.id;
    }
  }
  ASSERT_TRUE(status_id) << "no /hw/status sender of this build's schema";
  std::vector<uint16_t> versions;
  event::log::LogReader::Record record;
  while (reader.next(record)) {
    if (record.header.source_id != *status_id ||
        record.header.kind !=
            static_cast<std::uint16_t>(event::EventKind::SEND)) {
      continue;
    }
    ASSERT_EQ(record.payload.size(), sizeof(bridge::BridgeStatus));
    bridge::BridgeStatus status;
    std::memcpy(&status, record.payload.data(), sizeof status);
    versions.push_back(status.protocol_version_id());
  }
  EXPECT_EQ(versions, std::vector<uint16_t>{protocol::kProtocolVersion});
}

// REQ-OPS-20: /hw/status.configured is the current gateway boot's
// acknowledgement of this bridge's configuration. A RoboRIO program restart (a
// new boot id) voids the last boot's acknowledgement, even when the new boot's
// States name our config id (restored from its saved copy, or named after a
// failed apply); so does a State naming another config id within one boot.
// Either holds until the next acknowledgement. Measured on a RoboRIO: a new
// boot's first 19 States (94 ms) carried config id 0.
TEST(HardwareNodeTest, ConfiguredDropsOnGatewayRebootUntilAcknowledged) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  const uint64_t config_id = NodeConfigId(cfg);
  // Only Tick reads the socket, so the ack crosses real loopback; WaitFor's
  // 10 s deadline bounds a hang only (docs/TESTING.md §6).
  const auto acknowledge = [&](uint64_t now_us) {
    return SendConfigAckFrame(gateway, config_id, now_us, ConfigAckStatus::kOk,
                              0) &&
           WaitFor([&] {
             node.Tick(now_us);
             return node.is_configured();
           });
  };

  ASSERT_TRUE(
      InjectState(node, gateway, TrustState(config_id, 11, 1, 1000), 1000000));
  ASSERT_TRUE(acknowledge(1000500));
  ASSERT_TRUE(
      InjectState(node, gateway, TrustState(config_id, 11, 1, 2000), 1001000));
  ASSERT_TRUE(node.Status(1001000).configured());

  // The RoboRIO program restarts; boot 12 names our config before it acks.
  ASSERT_TRUE(InjectState(node, gateway,
                          Answering(node, TrustState(config_id, 12, 1, 500)),
                          1050000));
  EXPECT_FALSE(node.Status(1050000).configured());
  ASSERT_TRUE(acknowledge(1050500));
  ASSERT_TRUE(
      InjectState(node, gateway, TrustState(config_id, 12, 1, 1500), 1051000));
  EXPECT_TRUE(node.Status(1051000).configured());

  // Within boot 12 the gateway takes another configuration, then ours again.
  ASSERT_TRUE(InjectState(node, gateway, TrustState(config_id + 1, 12, 2, 2500),
                          1052000));
  EXPECT_FALSE(node.Status(1052000).configured());
  ASSERT_TRUE(
      InjectState(node, gateway, TrustState(config_id, 12, 3, 3500), 1053000));
  EXPECT_FALSE(node.Status(1053000).configured());
  ASSERT_TRUE(acknowledge(1053500));
  EXPECT_TRUE(node.Status(1053500).configured());
}

// The send time of the next clock probe the gateway receives, skipping other
// frames; nullopt when none arrives within kHangBound, a bound on a hang only:
// every caller expects a probe a Tick already sent.
std::optional<uint64_t> NextProbeUs(protocol::RuntimeUdpPeer& gateway) {
  const auto deadline = std::chrono::steady_clock::now() + kHangBound;
  protocol::DecodedFrame frame;
  while (protocol::testing::ReceiveFrame(gateway, &frame, deadline) ==
         protocol::UdpStatus::kOk) {
    if (frame.header.type == protocol::FrameType::kClockProbe) {
      return frame.header.monotonic_time_us;
    }
  }
  return std::nullopt;
}

// REQ-RT-20
TEST(HardwareNodeTest, TwoWayClockBoundNeedsNoActiveRequests) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  node.Tick(2000000);
  const auto probe = NextProbeUs(gateway);
  ASSERT_TRUE(probe.has_value());
  const uint64_t sent = *probe;
  auto state = TrustState(NodeConfigId(cfg), 11, 1, 1000);
  state.flags = 0;
  state.clock_probe_time_us = sent;
  ASSERT_TRUE(InjectState(node, gateway, state, 2005000));
  EXPECT_FALSE(node.Status(2005000).clock_offset_valid());
  // The echo is completed by the next Tick, the first whose clock reading
  // follows receipt; Run() makes it at once rather than at a later duty.
  EXPECT_EQ(node.NextDutyUs(2005000), 2005000u);
  node.Tick(2006000);  // First known bridge-clock instant after receipt.
  for (uint64_t i = 1; i < 8; ++i) {
    state.sample_time_us = 1000 + i * 1000;
    state.clock_probe_time_us = 0;
    ASSERT_TRUE(InjectState(node, gateway, state, 2006000 + i * 1000));
  }
  const auto status = node.Status(2013000);
  EXPECT_TRUE(status.clock_offset_valid());
  EXPECT_EQ(status.clock_offset_us(), 2002000);
  EXPECT_EQ(status.clock_min_round_trip_us(), 6000u);
  EXPECT_GE(status.clock_offset_uncertainty_us(), 3000u);
  EXPECT_EQ(node.commands_sent(), 0u);
}

// One lost probe must not open a gap: the bridge replaces it long before the
// exchange it already holds (one second lifetime) expires, so the mapping
// stays valid through the whole second after the last good exchange.
TEST(HardwareNodeTest, OneLostClockProbeLeavesTheMappingValid) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  // The gateway clock runs 2'004'000 us behind the bridge's.
  constexpr uint64_t kBehindUs = 2'004'000;
  auto state = TrustState(NodeConfigId(cfg), 11, 1, 0);
  state.flags = 0;
  const auto inject = [&](uint64_t bridge_us, uint64_t echo) {
    state.sample_time_us = bridge_us - kBehindUs;
    state.clock_probe_time_us = echo;
    return InjectState(node, gateway, state, bridge_us);
  };

  // One answered exchange (completed on the 2'006'000 tick) and eight States.
  node.Tick(2'000'000);
  const auto first = NextProbeUs(gateway);
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(inject(2'005'000, *first));
  for (uint64_t t = 2'006'000; t <= 2'012'000; t += 1000) {
    ASSERT_TRUE(inject(t, 0));
  }
  ASSERT_TRUE(node.Status(2'012'000).clock_offset_valid());

  // The next probe is lost.
  node.Tick(2'020'000);
  ASSERT_TRUE(NextProbeUs(gateway).has_value());

  // A gateway that answers every later probe in its next State. The first
  // exchange expires 1 s after 2'006'000; validity must not lapse.
  uint64_t echo = 0;
  for (uint64_t t = 2'030'000; t <= 3'040'000; t += 10'000) {
    ASSERT_TRUE(inject(t, echo));
    echo = 0;
    EXPECT_TRUE(node.Status(t).clock_offset_valid()) << "at bridge " << t;
    protocol::DecodedFrame frame;
    while (gateway.TryReceive(&frame) == protocol::UdpStatus::kOk) {
      if (frame.header.type == protocol::FrameType::kClockProbe) {
        echo = frame.header.monotonic_time_us;
      }
    }
  }
}

// A link that falls silent stops vouching for the clock mapping: once the
// last exchange is more than its one-second lifetime old on the bridge clock,
// the next /hw/status says clock_offset_valid false and carries no
// uncertainty or round trip, though no State has arrived to re-select. A
// mapping frozen at its last values would read as current through the whole
// outage (Studio's Valid, session_report's valid fraction and drift fit, and
// a node's sample_time() for the first State after it).
// REQ-OPS-20, REQ-CONTRACT-23
TEST(HardwareNodeTest, ASilentLinksClockMappingExpiresAfterOneSecond) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  ipc::Subscriber<bridge::BridgeStatus> status_sub{
      bridge::topics::kStatus,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::SEQUENCE}};
  const auto latest_status = [&status_sub] {
    std::optional<bridge::BridgeStatus> latest;
    while (auto status = status_sub.read()) latest = *status;
    return latest;
  };

  // One exchange, completed on the 2'006'000 tick, and eight States.
  node.Tick(2'000'000);
  const auto probe = NextProbeUs(gateway);
  ASSERT_TRUE(probe.has_value());
  auto state = TrustState(NodeConfigId(cfg), 11, 1, 1000);
  state.flags = 0;
  state.clock_probe_time_us = *probe;
  ASSERT_TRUE(InjectState(node, gateway, state, 2'005'000));
  constexpr uint64_t kExchangeUs = 2'006'000;
  node.Tick(kExchangeUs);
  for (uint64_t i = 1; i < 8; ++i) {
    state.sample_time_us = 1000 + i * 1000;
    state.clock_probe_time_us = 0;
    ASSERT_TRUE(InjectState(node, gateway, state, kExchangeUs + i * 1000));
  }

  // Then nothing from the gateway. The bridge keeps its own duties: a
  // status every 20 ms, a probe retry every 100 ms, all unanswered.
  constexpr uint64_t kLastValidUs =
      kExchangeUs + ClockOffsetEstimator::kExchangeLifetimeUs;
  uint64_t now_us = 2'020'000;
  for (; now_us <= kLastValidUs; now_us += 20'000) {
    node.Tick(now_us);
    const auto status = latest_status();
    ASSERT_TRUE(status.has_value()) << "at bridge " << now_us;
    ASSERT_TRUE(status->clock_offset_valid()) << "at bridge " << now_us;
    ASSERT_EQ(status->clock_min_round_trip_us(), 6000u);
  }
  // The first status past the lifetime (kLastValidUs + 14 ms).
  ASSERT_GT(now_us, kLastValidUs);
  node.Tick(now_us);
  const auto expired = latest_status();
  ASSERT_TRUE(expired.has_value());
  EXPECT_FALSE(expired->clock_offset_valid());
  EXPECT_EQ(expired->clock_offset_uncertainty_us(), 0u);
  EXPECT_EQ(expired->clock_min_round_trip_us(), 0u);
  EXPECT_TRUE(expired->alert_error_link_lost());
  EXPECT_FALSE(expired->alert_error_clock_unsynced());
}

// REQ-CONTRACT-04
TEST(HardwareNodeTest, FailedConfigPushBacksOffWithoutStoppingCommands) {
  auto cfg = config::ParseRobotConfigString(kTestToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  const auto id = NodeConfigId(cfg);
  uint64_t now = 1000000;
  ASSERT_TRUE(InjectState(node, gateway, TrustState(id, 11, 1, now), now));
  ASSERT_EQ(ReceiveConfigs(gateway), 1u);
  ipc::Publisher<Packet> pub{RequestTopic("drivetrain")};
  for (uint64_t delay :
       {100000u, 200000u, 400000u, 800000u, 1600000u, 2000000u, 2000000u}) {
    ASSERT_TRUE(SendConfigAckFrame(gateway, id, now,
                                   ConfigAckStatus::kBackendFailed, 0));
    // The following state is an in-order receive barrier for the ACK: unlike
    // sleeping, InjectState proves Tick consumed the preceding datagram.
    ASSERT_TRUE(
        InjectState(node, gateway, TrustState(id, 11, 1, now + 1), now));
    EXPECT_EQ(DrainConfigFrames(gateway), 0u);
    const auto before = node.commands_sent();
    ASSERT_TRUE(InjectState(node, gateway,
                            TrustState(id, 11, 1, now + delay - 1),
                            now + delay - 1));
    EXPECT_EQ(DrainConfigFrames(gateway), 0u);
    Command request{};
    request.config_id = id;
    request.boot_id = 11;
    request.epoch = 1;
    request.observed_time_us = now + delay - 1;
    request.count = 1;
    request.motors[0] = {cfg.subsystems.at("drivetrain").motors[0],
                         Mode::kDutyCycle, 0, 0.2};
    PublishCommand(pub, request);
    node.Tick(now + delay - 1);
    EXPECT_GT(node.commands_sent(), before);
    EXPECT_EQ(node.current_command().motors[0].mode, Mode::kDutyCycle);
    EXPECT_EQ(DrainConfigFrames(gateway), 0u);
    now += delay;
    ASSERT_TRUE(InjectState(node, gateway, TrustState(id, 11, 1, now), now));
    ASSERT_EQ(ReceiveConfigs(gateway), 1u);
  }

  // After backing off to 2 s via rejected ACKs, a State from a new boot_id
  // triggers an immediate push and resets the next retry gate to 50 ms on no
  // ACK.
  now += 1000;
  uint64_t reboot_sample_us = 1000;
  ASSERT_TRUE(InjectState(
      node, gateway, Answering(node, TrustState(id, 12, 1, reboot_sample_us)),
      now));
  ASSERT_EQ(ReceiveConfigs(gateway), 1u);
  ASSERT_TRUE(InjectState(node, gateway,
                          TrustState(id, 12, 1, reboot_sample_us + 49'999),
                          now + 49'999));
  EXPECT_EQ(DrainConfigFrames(gateway), 0u);
  ASSERT_TRUE(InjectState(node, gateway,
                          TrustState(id, 12, 1, reboot_sample_us + 50'000),
                          now + 50'000));
  ASSERT_EQ(ReceiveConfigs(gateway), 1u);
}

// REQ-CONTRACT-04: when no ConfigAck arrives (lost push or ACK), the bridge
// retries on the 50 ms gate while subsystem commands keep flowing.
TEST(HardwareNodeTest, LostConfigPushRetriesAt50MsWithoutStoppingCommands) {
  auto cfg = config::ParseRobotConfigString(kTestToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  const auto id = NodeConfigId(cfg);
  uint64_t now = 1'000'000;
  ASSERT_TRUE(InjectState(node, gateway, TrustState(id, 11, 1, now), now));
  ASSERT_EQ(ReceiveConfigs(gateway), 1u);

  ipc::Publisher<Packet> pub{RequestTopic("drivetrain")};
  const auto before = node.commands_sent();
  ASSERT_TRUE(InjectState(node, gateway, TrustState(id, 11, 1, now + 49'999),
                          now + 49'999));
  EXPECT_EQ(DrainConfigFrames(gateway), 0u);
  Command request{};
  request.config_id = id;
  request.boot_id = 11;
  request.epoch = 1;
  request.observed_time_us = now + 49'999;
  request.count = 1;
  request.motors[0] = {cfg.subsystems.at("drivetrain").motors[0],
                       Mode::kDutyCycle, 0, 0.2};
  PublishCommand(pub, request);
  node.Tick(now + 49'999);
  EXPECT_GT(node.commands_sent(), before);
  EXPECT_EQ(node.current_command().motors[0].mode, Mode::kDutyCycle);
  EXPECT_EQ(DrainConfigFrames(gateway), 0u);

  ASSERT_TRUE(InjectState(node, gateway, TrustState(id, 11, 1, now + 50'000),
                          now + 50'000));
  ASSERT_EQ(ReceiveConfigs(gateway), 1u);
}

// Run() sleeps between inputs, so every time-driven duty must wake it at the
// instant Tick would do it. NextDutyUs() is that instant: ticking just
// before it does nothing, and ticking only at it sends each command, probe
// and /hw/status exactly when Tick's own conditions fall due. With a
// gateway that sends one State and then nothing: the request's command,
// heartbeats every heartbeat_us(), the neutral command one microsecond past
// the intake's 50 ms owner timeout, and nothing after it. The request lands
// 7 ms after the first status, and the gateway answers the probe retried
// 1 us after a status, so no duty shares another's instant: the answered
// probe's successor is due 20 ms after it, not with the next status.
// REQ-SAFE-15
// REQ-RT-20
TEST(HardwareNodeTest, NextDutyUsIsWhenTickNextHasWork) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint16_t roller = cfg.subsystems.at("intake").motors[0];
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;
  ipc::Subscriber<bridge::BridgeStatus> statuses{
      bridge::topics::kStatus,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST}};
  constexpr uint64_t kStartUs = 1'000'000;
  ASSERT_TRUE(InjectState(
      node, gateway, TrustState(NodeConfigId(cfg), 11, 1, 1000), kStartUs));
  ipc::Publisher<Packet> pub{RequestTopic("intake")};
  constexpr uint64_t kRequestUs = kStartUs + 7000;
  PublishCommand(pub, IntakeRequest(cfg, 4.0));
  node.Tick(kRequestUs);
  ASSERT_EQ(node.commands_sent(), 1u);
  while (statuses.read()) {
  }

  std::vector<uint64_t> status_us;
  uint64_t now_us = kRequestUs;
  bool answered = false;
  while (now_us < kStartUs + 300'000) {
    if (!answered && now_us == kStartUs + 100'001) {
      // The State answering the retried probe, then the pass right after
      // it, which completes the exchange.
      answered = true;
      State echo = TrustState(NodeConfigId(cfg), 11, 1, 2000);
      echo.clock_probe_time_us = now_us;
      now_us = kStartUs + 105'000;
      ASSERT_TRUE(InjectState(node, gateway, echo, now_us));
      ASSERT_EQ(node.NextDutyUs(now_us), now_us);
      node.Tick(now_us);
    }
    const uint64_t due_us = node.NextDutyUs(now_us);
    ASSERT_GT(due_us, now_us) << "nothing is pending at " << now_us;
    if (due_us - 1 > now_us) {
      const uint64_t commands = node.commands_sent();
      node.Tick(due_us - 1);
      EXPECT_EQ(node.commands_sent(), commands) << "early, at " << due_us - 1;
      EXPECT_FALSE(statuses.read()) << "early, at " << due_us - 1;
    }
    now_us = due_us;
    node.Tick(now_us);
    if (statuses.read()) status_us.push_back(now_us);
  }

  // Every frame went out at a duty instant: the request's command, the two
  // heartbeats, the timeout's neutral command, and the clock probe with its
  // retry 100 ms and 1 us after it, the next 20 ms after the answered
  // retry, and that one's retry. A Tick a second later sends at least the
  // unanswered probe's retry, stamped with its own instant; one socket's
  // datagrams arrive in order, so its frame ends the stream, and the read
  // waits for that event rather than for nothing to arrive.
  const uint64_t end_us = kStartUs + 1'300'000;
  node.Tick(end_us);
  std::vector<SentCommand> commands;
  std::vector<uint64_t> probe_us;
  protocol::DecodedFrame frame;
  bool ended = false;
  const auto give_up = std::chrono::steady_clock::now() + kHangBound;
  while (!ended && protocol::testing::ReceiveFrame(gateway, &frame, give_up) ==
                       protocol::UdpStatus::kOk) {
    ended = frame.header.monotonic_time_us == end_us;
    if (ended) continue;
    if (frame.header.type == protocol::FrameType::kClockProbe) {
      probe_us.push_back(frame.header.monotonic_time_us);
    } else if (frame.header.type == protocol::FrameType::kHardwareCommand) {
      SentCommand sent{frame.header.monotonic_time_us, {}};
      ASSERT_TRUE(
          Decode(std::span<const uint8_t>{frame.payload, frame.payload_size},
                 sent.command));
      commands.push_back(sent);
    }
  }
  ASSERT_TRUE(ended) << "no frame from the Tick at " << end_us;
  const uint64_t heartbeat_us = node.heartbeat_us();
  ASSERT_EQ(heartbeat_us, 20'000u);
  const uint64_t timeout_us =
      OwnerTimeoutUs(5000, cfg.hardware.command_timeout_us);
  ASSERT_EQ(commands.size(), 4u);
  const std::array<uint64_t, 4> expected_us = {
      kRequestUs, kRequestUs + heartbeat_us, kRequestUs + (2 * heartbeat_us),
      kRequestUs + timeout_us + 1};
  for (std::size_t i = 0; i < commands.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(commands[i].sent_us, expected_us[i]);
    EXPECT_EQ(MotorOf(commands[i].command, roller).mode,
              i + 1 < commands.size() ? Mode::kVoltage : Mode::kNeutral);
  }
  EXPECT_EQ(probe_us,
            (std::vector<uint64_t>{kStartUs, kStartUs + 100'001,
                                   kStartUs + 120'001, kStartUs + 220'002}));
  ASSERT_EQ(status_us.size(), 15u);
  for (std::size_t i = 0; i < status_us.size(); ++i) {
    EXPECT_EQ(status_us[i], kStartUs + ((i + 1) * 20'000)) << i;
  }
}

// REQ-OPS-12, REQ-CONTRACT-03: Driver Station packets route through
// HardwareNode::Impl::Publish so hardware_node.tlog records authoritative
// /hw/state/driver_station SEND entries; /hw/state relays validated wire bytes
// directly without re-encoding; and oversized payloads are dropped cleanly
// instead of being truncated.
TEST(HardwareNodeTest, DriverStationLoggedStateCopiedAndOversizedDropped) {
  ScopedTempDir dir;
  const std::string log_path =
      (dir.path() / "bridge_ds_and_state.tlog").string();
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);

  constexpr uint64_t kBootId = 99;
  constexpr uint64_t kStartUs = 100'000;
  constexpr uint64_t kSessionId = 77;
  constexpr uint64_t kStateSeq = 1;
  constexpr double kBatteryV = 12.4;

  State state{};
  state.config_id = config_id;
  state.boot_id = kBootId;
  state.epoch = 1;
  state.sequence = kStateSeq;
  state.sample_time_us = kStartUs;
  state.flags = kConfigured | kEnabled;
  state.health.valid = true;
  state.health.battery_v = kBatteryV;
  Packet expected_state_pkt{};
  expected_state_pkt.size =
      static_cast<uint32_t>(Encode(state, expected_state_pkt.data));
  ASSERT_GT(expected_state_pkt.size, 0u);

  driver_station::DriverStationData expected_ds{};
  expected_ds.sample_time_us = kStartUs;
  expected_ds.mode_since_us = kStartUs;
  expected_ds.boot_id = kBootId;
  expected_ds.fms.flags = driver_station::kDsAttached |
                          driver_station::kEnabled | driver_station::kTeleop;
  expected_ds.fms.alliance = driver_station::Alliance::kBlue;
  expected_ds.fms.station = 2;
  Packet expected_ds_pkt{};
  expected_ds_pkt.size = static_cast<uint32_t>(
      driver_station::Encode(expected_ds, expected_ds_pkt.data));
  ASSERT_GT(expected_ds_pkt.size, 0u);

  {
    HardwareNode node{cfg, "127.0.0.1", 0, 0, true, kSessionId, log_path};
    InProcessGateway gw{node};
    ipc::Subscriber<Packet> state_sub{kStateTopic};
    ipc::Subscriber<Packet> ds_sub{kDriverStationTopic};
    while (state_sub.read().has_value()) {
    }
    while (ds_sub.read().has_value()) {
    }

    gw.Receive(protocol::FrameType::kHardwareState, kStartUs,
               expected_state_pkt.bytes());
    ASSERT_EQ(node.states_received(), 1u);
    const auto state_rx = state_sub.read();
    ASSERT_TRUE(state_rx.has_value());
    EXPECT_EQ(state_rx->size, expected_state_pkt.size);
    EXPECT_EQ(std::memcmp(state_rx->data.data(), expected_state_pkt.data.data(),
                          expected_state_pkt.size),
              0);

    gw.Receive(protocol::FrameType::kDriverStation, kStartUs,
               expected_ds_pkt.bytes());
    ASSERT_EQ(node.driver_station_packets_received(), 1u);
    const auto ds_rx = ds_sub.read();
    ASSERT_TRUE(ds_rx.has_value());
    driver_station::DriverStationData decoded_ds{};
    ASSERT_TRUE(driver_station::Decode(ds_rx->bytes(), decoded_ds));
    EXPECT_EQ(decoded_ds, expected_ds);

    // Oversized payloads (> Packet::data.size()) must be dropped cleanly
    // rather than truncated and published.
    const std::vector<uint8_t> oversized(Packet{}.data.size() + 1, 0xAB);
    gw.Receive(protocol::FrameType::kHardwareState, kStartUs + 5'000,
               oversized);
    EXPECT_EQ(node.states_received(), 1u);
    EXPECT_FALSE(state_sub.read().has_value());

    gw.Receive(protocol::FrameType::kDriverStation, kStartUs + 5'000,
               oversized);
    EXPECT_EQ(node.driver_station_packets_received(), 1u);
    EXPECT_FALSE(ds_sub.read().has_value());
  }

  event::log::LogReader reader{log_path};
  std::optional<uint16_t> state_source_id;
  std::optional<uint16_t> ds_source_id;
  for (const auto& source : reader.manifest()) {
    if (source.kind != event::SourceKind::SENDER) continue;
    if (source.name == kStateTopic) state_source_id = source.id;
    if (source.name == kDriverStationTopic) ds_source_id = source.id;
  }
  ASSERT_TRUE(state_source_id.has_value());
  ASSERT_TRUE(ds_source_id.has_value());

  int logged_states = 0;
  int logged_ds = 0;
  event::log::LogReader::Record record;
  while (reader.next(record)) {
    if (record.header.kind !=
        static_cast<std::uint16_t>(event::EventKind::SEND)) {
      continue;
    }
    if (record.header.source_id == *state_source_id) {
      ASSERT_EQ(record.payload.size(), sizeof(Packet));
      Packet logged{};
      std::memcpy(&logged, record.payload.data(), sizeof(logged));
      EXPECT_EQ(logged.size, expected_state_pkt.size);
      EXPECT_EQ(std::memcmp(logged.data.data(), expected_state_pkt.data.data(),
                            expected_state_pkt.size),
                0);
      ++logged_states;
    } else if (record.header.source_id == *ds_source_id) {
      ASSERT_EQ(record.payload.size(), sizeof(Packet));
      Packet logged{};
      std::memcpy(&logged, record.payload.data(), sizeof(logged));
      driver_station::DriverStationData decoded{};
      ASSERT_TRUE(driver_station::Decode(logged.bytes(), decoded));
      EXPECT_EQ(decoded, expected_ds);
      ++logged_ds;
    }
  }
  EXPECT_EQ(logged_states, 1);
  EXPECT_EQ(logged_ds, 1);
}

// REQ-OPS-20: alert_error_clock_unsynced is false before the first State and
// while alert_error_link_lost covers disconnect, true while fresh States arrive
// without a valid converged two-way clock offset, and clears immediately once
// clock_offset_valid becomes true (or when the link goes stale).
TEST(HardwareNodeTest, ClockUnsyncedAlertFollowsClockSyncAndLinkFreshness) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  protocol::RuntimeUdpPeer& gateway = link.gateway;

  // Before first State: link_lost covers disconnect; clock_unsynced is false.
  node.Tick(2'000'000);
  const auto before_first = node.Status(2'000'000);
  EXPECT_TRUE(before_first.alert_error_link_lost());
  EXPECT_FALSE(before_first.clock_offset_valid());
  EXPECT_FALSE(before_first.alert_error_clock_unsynced());

  const auto probe = NextProbeUs(gateway);
  ASSERT_TRUE(probe.has_value());
  auto state = TrustState(NodeConfigId(cfg), 11, 1, 1000);
  state.flags = 0;
  state.clock_probe_time_us = *probe;
  ASSERT_TRUE(InjectState(node, gateway, state, 2'005'000));
  // Fresh State arrived, but clock has not converged yet -> clock_unsynced.
  const auto unconverged = node.Status(2'005'000);
  EXPECT_FALSE(unconverged.alert_error_link_lost());
  EXPECT_FALSE(unconverged.clock_offset_valid());
  EXPECT_TRUE(unconverged.alert_error_clock_unsynced());

  // Complete exchange and converge 8 States -> clock_unsynced clears.
  node.Tick(2'006'000);
  for (uint64_t i = 1; i < 8; ++i) {
    state.sample_time_us = 1000 + i * 1000;
    state.clock_probe_time_us = 0;
    ASSERT_TRUE(InjectState(node, gateway, state, 2'006'000 + i * 1000));
  }
  const auto synced = node.Status(2'013'000);
  EXPECT_FALSE(synced.alert_error_link_lost());
  EXPECT_TRUE(synced.clock_offset_valid());
  EXPECT_FALSE(synced.alert_error_clock_unsynced());

  // Keep streaming fresh States past kExchangeLifetimeUs (1 s) without echoing
  // probes: link stays fresh, exchange expires -> clock_unsynced raises.
  uint64_t bridge_us = 2'013'000;
  uint64_t sample_us = 8'000;
  constexpr uint64_t kStepUs = 20'000;
  while (bridge_us <= 2'006'000 + ClockOffsetEstimator::kExchangeLifetimeUs) {
    bridge_us += kStepUs;
    sample_us += kStepUs;
    state.sample_time_us = sample_us;
    state.clock_probe_time_us = 0;
    ASSERT_TRUE(InjectState(node, gateway, state, bridge_us));
    node.Tick(bridge_us);
  }
  const auto expired_fresh = node.Status(bridge_us);
  EXPECT_FALSE(expired_fresh.alert_error_link_lost());
  EXPECT_FALSE(expired_fresh.clock_offset_valid());
  EXPECT_TRUE(expired_fresh.alert_error_clock_unsynced());

  // Drain the latest probe and echo it -> clock_unsynced clears immediately.
  std::optional<uint64_t> latest_probe;
  while (const auto p = NextProbeUs(gateway)) {
    latest_probe = p;
  }
  ASSERT_TRUE(latest_probe.has_value());
  bridge_us += 5'000;
  sample_us += 5'000;
  state.sample_time_us = sample_us;
  state.clock_probe_time_us = *latest_probe;
  ASSERT_TRUE(InjectState(node, gateway, state, bridge_us));
  bridge_us += 1'000;
  node.Tick(bridge_us);
  const auto resynced = node.Status(bridge_us);
  EXPECT_TRUE(resynced.clock_offset_valid());
  EXPECT_FALSE(resynced.alert_error_clock_unsynced());

  // Link goes silent past command_timeout_us -> link_lost takes over,
  // clock_unsynced stays false even once the exchange expires.
  const uint64_t stale_us =
      bridge_us + ClockOffsetEstimator::kExchangeLifetimeUs + kStepUs;
  node.Tick(stale_us);
  const auto stale = node.Status(stale_us);
  EXPECT_TRUE(stale.alert_error_link_lost());
  EXPECT_FALSE(stale.clock_offset_valid());
  EXPECT_FALSE(stale.alert_error_clock_unsynced());
}

}  // namespace
}  // namespace talos::hardware
