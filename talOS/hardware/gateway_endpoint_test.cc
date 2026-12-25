// The gateway's UDP endpoint over a loopback socket: integration tier
// (checked apart from gateway_test so that target waits on no wall clock).
// Each wait polls a socket with a deadline that only bounds a hang. A test
// that judges what one Tick makes of several frames first moves its link onto
// a socket pair that delivers each frame before its send returns
// (Companion::MakeDeliverySynchronous), since loopback UDP does not on every
// OS.

#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#include "config_wire.h"
#include "endpoint.h"
#include "gateway.h"
#include "gateway_endpoint_test_support.h"
#include "gateway_test_support.h"
#include "messages.h"
#include "sim_backend.h"
#include "talOS/protocol/frame.h"
#include "talOS/protocol/types.h"
#include "talOS/protocol/udp.h"
#include "tuning.h"

namespace talos::hardware {
namespace {

using namespace endpoint_test;  // NOLINT(google-build-using-namespace)
using namespace gateway_test;   // NOLINT(google-build-using-namespace)

constexpr int kWaitDeadlineS = 10;
constexpr int kWaitPollMs = 1;

// Polls `done` until it holds. The deadline only bounds a hang; no test
// asserts how long a wait took.
bool WaitWithDeadline(const std::function<bool()>& done) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds{kWaitDeadlineS};
  while (!done()) {
    if (std::chrono::steady_clock::now() >= deadline) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds{kWaitPollMs});
  }
  return true;
}

const bool kWaiterRegistered = (SetEndpointWaiter(&WaitWithDeadline), true);

TEST(Endpoint, ClockProbeEchoUsesLaterSampleWhileDisabledAndUnconfigured) {
  EndpointRig<SimBackend> rig{2003};
  ASSERT_TRUE(rig.Connect());
  ASSERT_EQ(rig.companion.SendFrame(protocol::FrameType::kClockProbe, 0, 9000,
                                    nullptr, 0),
            protocol::UdpStatus::kOk);
  // The State of the tick that receives the probe cannot echo it yet: that
  // tick's sample was taken before its receive.
  const auto expect_state = [&](uint64_t tick, uint64_t echo_us) {
    const auto state = TickForState(rig.endpoint, rig.companion, tick, false);
    ASSERT_TRUE(state.has_value()) << "tick " << tick;
    EXPECT_EQ(state->clock_probe_time_us, echo_us) << "tick " << tick;
    EXPECT_FALSE(state->flags & (kEnabled | kCommandActive));
    EXPECT_EQ(state->counters.rejected_command_count, 0u);
  };
  uint64_t tick = 1000;
  ASSERT_TRUE(Eventually([&] {
    expect_state(tick++, 0);
    return HasFailure() || rig.endpoint.peer_contact().frame_us != 0;
  }));
  ASSERT_FALSE(HasFailure());
  expect_state(6000, 9000);
}

TEST(Endpoint, OutboundBlackoutPreservesReceiveAndSafetyTicks) {
  EndpointRig<SimBackend> rig{2002};
  ASSERT_TRUE(rig.Connect());

  rig.endpoint.SetSendEnabled(false);
  const auto cfg = SwerveConfig(true);
  SendChunks(rig.companion, CreateConfigChunks(cfg), 1000,
             /*index_as_flags=*/true);
  // Receives config, but drops its ACK.
  ASSERT_TRUE(Eventually([&] {
    EXPECT_EQ(rig.endpoint.Tick(2000, false), protocol::UdpStatus::kOk);
    return rig.gateway.configured();
  }));
  ASSERT_EQ(rig.endpoint.Tick(3000, true), protocol::UdpStatus::kOk);
  EXPECT_TRUE(rig.gateway.snapshot().flags & kEnabled);
  Command command = Request(rig.gateway);
  command.motors[0].demand = 5.0;
  ASSERT_NO_FATAL_FAILURE(SendCommand(rig.companion, command, 3000, 100));
  ASSERT_TRUE(Eventually([&] {
    EXPECT_EQ(rig.endpoint.Tick(4000, true), protocol::UdpStatus::kOk);
    return (rig.gateway.snapshot().flags & kCommandActive) != 0;
  }));
  ASSERT_EQ(rig.endpoint.Tick(5000, true), protocol::UdpStatus::kOk);
  EXPECT_TRUE(rig.gateway.snapshot().flags & kCommandActive);
  EXPECT_DOUBLE_EQ(rig.gateway.snapshot().motors[0].velocity_rps, 5.0);
  ASSERT_EQ(rig.endpoint.Tick(5000 + cfg.command_timeout_us, true),
            protocol::UdpStatus::kOk);
  EXPECT_FALSE(rig.gateway.snapshot().flags & kCommandActive);
  EXPECT_DOUBLE_EQ(rig.gateway.snapshot().motors[0].velocity_rps, 0.0);
  const std::array<uint8_t, 1> ds_payload{0};
  ASSERT_EQ(rig.endpoint.SendFrame(protocol::FrameType::kDriverStation, 3000,
                                   ds_payload.data(), ds_payload.size()),
            protocol::UdpStatus::kOk);

  // One sender to one receiver on loopback keeps its order, so the first
  // frame after the blackout shows that the ACK, every State and the Driver
  // Station frame of the blackout were dropped, not queued.
  rig.endpoint.SetSendEnabled(true);
  const uint64_t resumed_at = 6000 + cfg.command_timeout_us;
  ASSERT_EQ(rig.endpoint.Tick(resumed_at, false), protocol::UdpStatus::kOk);
  ASSERT_EQ(
      rig.endpoint.SendFrame(protocol::FrameType::kDriverStation, resumed_at,
                             ds_payload.data(), ds_payload.size()),
      protocol::UdpStatus::kOk);
  protocol::DecodedFrame frame;
  ASSERT_EQ(rig.companion.Receive(&frame), protocol::UdpStatus::kOk);
  EXPECT_EQ(frame.header.type, protocol::FrameType::kHardwareState);
  State state;
  ASSERT_TRUE(Decode({frame.payload, frame.payload_size}, state));
  EXPECT_EQ(state.sample_time_us, resumed_at);
  EXPECT_FALSE(state.flags & kEnabled);
  ASSERT_EQ(rig.companion.Receive(&frame), protocol::UdpStatus::kOk);
  EXPECT_EQ(frame.header.type, protocol::FrameType::kDriverStation);
  EXPECT_EQ(frame.header.monotonic_time_us, resumed_at);
}

// The RoboRIO program reports to the drive team whether its companion is
// talking, and in which protocol. A clock probe alone (all the bridge sends
// while nothing is commanded) is contact; a frame of another protocol version
// is recorded with that version, not dropped unseen, and is not contact: a
// Command from a bridge one protocol behind (whose PWM requests, for one,
// have another layout) never reaches the gateway.
// REQ-CONTRACT-01
TEST(Endpoint, PeerContactRecordsProbesCommandsAndForeignProtocolVersions) {
  EndpointRig<SimBackend> rig{2004};
  ASSERT_TRUE(rig.Connect());
  // Ticks at `now_us` until the endpoint has received what was sent.
  const auto tick_until = [&](uint64_t now_us, const uint64_t& heard_us) {
    return Eventually([&] {
      rig.endpoint.Tick(now_us, false);
      return heard_us != 0;
    });
  };
  const auto& contact = rig.endpoint.peer_contact();

  ASSERT_EQ(rig.companion.SendFrame(protocol::FrameType::kClockProbe, 0, 0,
                                    nullptr, 0),
            protocol::UdpStatus::kOk);
  ASSERT_TRUE(tick_until(1000, contact.frame_us));
  EXPECT_EQ(contact.frame_us, 1000u);
  EXPECT_EQ(contact.command_us, 0u);

  ASSERT_NO_FATAL_FAILURE(SendCommand(rig.companion, Command{}, 0));
  ASSERT_TRUE(tick_until(2000, contact.command_us));
  EXPECT_EQ(contact.command_us, 2000u);
  EXPECT_EQ(contact.version_mismatch_us, 0u);

  const auto foreign = static_cast<uint16_t>(protocol::kProtocolVersion - 1);
  ASSERT_NO_FATAL_FAILURE(
      SendCommand(rig.companion, Command{}, 0, 0, std::nullopt, foreign));
  ASSERT_TRUE(tick_until(3000, contact.version_mismatch_us));
  EXPECT_EQ(contact.version_mismatch_us, 3000u);
  EXPECT_EQ(contact.mismatched_version, foreign);
  EXPECT_EQ(contact.frame_us, 2000u);
  EXPECT_EQ(contact.command_us, 2000u);
}

TEST(Endpoint, PushesConfigOverUdpAndAcknowledgesIt) {
  EndpointRig<SimBackend> rig{2002};
  ASSERT_TRUE(rig.Connect());

  // 1. Companion sees state with config_id = 0
  auto state = TickForState(rig.endpoint, rig.companion, 1000, true);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->config_id, 0u);
  EXPECT_EQ(state->boot_id, 2002u);

  // 2. Companion pushes config chunks
  const auto cfg = SwerveConfig(true);
  SendChunks(rig.companion, CreateConfigChunks(cfg), 1000,
             /*index_as_flags=*/true);

  // 3. Endpoint ticks, processes chunks, sends ACK. Hardware configuration
  // requires disabled operation, so the config push is serviced disabled.
  ASSERT_TRUE(Eventually([&] {
    rig.endpoint.Tick(2000, false);
    return rig.gateway.configured();
  }));

  // 4. Companion receives ACK
  const auto ack = ReceiveAck(rig.companion);
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->status, ConfigAckStatus::kOk);
  EXPECT_EQ(ack->config_id, ConfigurationId(cfg));

  // 5. Subsequent state from endpoint has config_id set and kConfigured set
  state = TickForState(rig.endpoint, rig.companion, 3000, true);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->config_id, ConfigurationId(cfg));
  EXPECT_TRUE(state->flags & kConfigured);
}

TEST(Endpoint, FailedConfigurationAcknowledgementBoundsReason) {
  EndpointRig rig{3003};
  rig.backend.configure_ok = false;
  rig.backend.config_error = ConfigError{
      .device_name = "front_left_drive",
      .bus = "can_s2",
      .can_id = 3,
      .operation = "apply_talonfx_config",
      .vendor_status = -1,
      .message = "timeout waiting for device response; retries exhausted",
  };
  ASSERT_TRUE(rig.Connect());
  const auto ack =
      PushConfig(rig.endpoint, rig.gateway, rig.companion, SwerveConfig(true));
  ASSERT_TRUE(ack.has_value()) << "no config ack";
  EXPECT_EQ(ack->status, ConfigAckStatus::kBackendFailed);
  EXPECT_NE(std::find(std::begin(ack->reason), std::end(ack->reason), '\0'),
            std::end(ack->reason));
  EXPECT_EQ(ack->reason[sizeof(ack->reason) - 1], '\0');
}

// A configuration ACK whose send fails is sent again on a later tick, here
// once the socket that could not send it is replaced, as the RoboRIO program
// replaces it (Endpoint::Reopen). Lost, it would leave the bridge reporting
// the link unconfigured until its next push, at least 50 ms later. The tick
// reports the failed send, so the program learns the socket is lost.
// REQ-CONTRACT-04
TEST(Endpoint, SendsAgainAConfigAckWhoseSendFailed) {
  EndpointRig rig{3006};
  ASSERT_TRUE(rig.Connect());
  const int endpoint_fd = rig.companion.EndpointFd();
  ASSERT_GE(endpoint_fd, 0) << "the endpoint's socket was not found";
  const auto cfg = SwerveConfig(true);
  SendChunks(rig.companion, CreateConfigChunks(cfg));
  // The socket can no longer send (EPIPE): the ACK of the tick that
  // completes the configuration fails, with that tick's State.
  ASSERT_EQ(::shutdown(endpoint_fd, SHUT_WR), 0);
  ASSERT_TRUE(Eventually([&] {
    EXPECT_EQ(rig.endpoint.Tick(2000, false),
              protocol::UdpStatus::kSocketError);
    return rig.gateway.configured();
  }));
  EXPECT_EQ(rig.endpoint.udp_stats().last_send_error, EPIPE);

  ASSERT_EQ(rig.endpoint.Reopen(), protocol::UdpStatus::kOk);
  ASSERT_TRUE(rig.companion.Reconnect());
  ASSERT_EQ(rig.endpoint.Tick(3000, false), protocol::UdpStatus::kOk);
  const auto ack = ReceiveAck(rig.companion);
  ASSERT_TRUE(ack.has_value())
      << "the ACK whose send failed was never sent again";
  EXPECT_EQ(ack->status, ConfigAckStatus::kOk);
  EXPECT_EQ(ack->config_id, ConfigurationId(cfg));
  // Sent once it went out: no further copy follows.
  ASSERT_EQ(rig.endpoint.Tick(4000, false), protocol::UdpStatus::kOk);
  ExpectNoAckUntilState(rig.companion, 4000);
}

// An ACK still unsent when a newer transfer completes into a pending
// configure answers a superseded push and is never sent: only the pending
// configure's ACK goes out. Here the bridge, hearing no answer to a push
// whose configure failed, pushes the same configuration again; the stale
// failure ACK arriving during that configure would double its push backoff.
// REQ-CONTRACT-04
TEST(Endpoint, DropsAnUnsentAckOnceANewerTransferBeginsConfiguring) {
  class SwitchingBackend : public FakeBackend {
   public:
    void BeginConfigure(const Config& config) override {
      if (!pending) {
        FakeBackend::BeginConfigure(config);
        return;
      }
      started = true;
    }
    ConfigureStatus PollConfigure() override {
      if (!pending) return FakeBackend::PollConfigure();
      return complete ? ConfigureStatus::kDone : ConfigureStatus::kPending;
    }
    bool pending{}, started{}, complete{};
  };
  EndpointRig<SwitchingBackend> rig{3012};
  rig.backend.configure_ok = false;
  ASSERT_TRUE(rig.Connect());
  const int endpoint_fd = rig.companion.EndpointFd();
  ASSERT_GE(endpoint_fd, 0) << "the endpoint's socket was not found";
  const auto cfg = SwerveConfig(true);
  // The first push's configure fails at once; its failure ACK cannot leave.
  ASSERT_EQ(::shutdown(endpoint_fd, SHUT_WR), 0);
  SendChunks(rig.companion, CreateConfigChunks(cfg));
  ASSERT_TRUE(Eventually([&] {
    rig.endpoint.Tick(2000, false);
    return rig.backend.configure_calls == 1;
  }));
  ASSERT_FALSE(rig.gateway.configured());
  // The second begins a configure that stays pending.
  rig.backend.pending = true;
  SendChunks(rig.companion, CreateConfigChunks(cfg));
  ASSERT_TRUE(Eventually([&] {
    rig.endpoint.Tick(3000, false);
    return rig.backend.started;
  }));
  ASSERT_TRUE(rig.gateway.configuring());

  // Sends work again; ticks while the configure is pending send no ACK.
  ASSERT_EQ(rig.endpoint.Reopen(), protocol::UdpStatus::kOk);
  ASSERT_TRUE(rig.companion.Reconnect());
  ASSERT_EQ(rig.endpoint.Tick(4000, false), protocol::UdpStatus::kOk);
  ExpectNoAckUntilState(
      rig.companion, 4000,
      "an ACK went out while the newest push was still configuring");
  rig.backend.complete = true;
  ASSERT_EQ(rig.endpoint.Tick(5000, false), protocol::UdpStatus::kOk);
  const auto ack = ReceiveAck(rig.companion);
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->status, ConfigAckStatus::kOk);
  EXPECT_EQ(ack->config_id, ConfigurationId(cfg));
}

// The ACK is a frame type, not a flag: its header flags stay zero no matter
// which incoming sequence it answers.
TEST(Endpoint, ConfigAckFlagsIgnoreIncomingSequence) {
  EndpointRig rig{3005};
  ASSERT_TRUE(rig.Connect());
  // Advance the companion's sequence so its low bits are nonzero flag bits if
  // the incoming sequence leaked into the ACK header.
  const std::array<uint8_t, 1> junk{};
  for (int i = 0; i < 0xff; ++i) {
    ASSERT_EQ(rig.companion.SendFrame(protocol::FrameType::kDriverStation,
                                      protocol::kFlagNone, 1000, junk.data(),
                                      junk.size()),
              protocol::UdpStatus::kOk);
    if (i % 16 == 15) rig.endpoint.Tick(1000, false);
  }
  SendChunks(rig.companion, CreateConfigChunks(SwerveConfig(true)));
  ASSERT_GT(rig.companion.next_send_sequence(), 0xffu);
  std::optional<uint16_t> ack_flags;
  uint64_t tick = 2000;
  ASSERT_TRUE(Eventually([&] {
    rig.endpoint.Tick(tick++, false);
    protocol::DecodedFrame frame;
    while (rig.companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
      EXPECT_EQ(frame.header.flags, protocol::kFlagNone);
      if (frame.header.type == protocol::FrameType::kHardwareConfigAck)
        ack_flags = frame.header.flags;
    }
    return ack_flags.has_value();
  }));
  EXPECT_EQ(*ack_flags, protocol::kFlagNone);
}

// REQ-SAFE-21: an identical push succeeds enabled without device traffic
TEST(Endpoint, RestoredGatewayAcknowledgesIdenticalConfigWhileEnabled) {
  Config restored;
  ASSERT_TRUE(
      LoadPersistedConfig(PersistedConfig(SwerveConfig(true)), restored));
  EndpointRig rig{3010};
  ASSERT_TRUE(rig.gateway.Reconfigure(restored));
  rig.gateway.Tick(1000, true);
  const auto configure_calls = rig.backend.configure_calls;
  ASSERT_TRUE(rig.Connect());
  const auto ack =
      PushConfig(rig.endpoint, rig.gateway, rig.companion, restored, true);
  ASSERT_TRUE(ack.has_value()) << "Expected configuration acknowledgement";
  EXPECT_EQ(ack->status, ConfigAckStatus::kOk);
  EXPECT_EQ(rig.backend.configure_calls, configure_calls);
  EXPECT_TRUE(rig.gateway.Accept(Request(rig.gateway), 1, 2000));
}

// REQ-SAFE-21: an identical push touches no device, so one that arrives
// while a device restore runs (a bridge restarted while a motor is
// missing) is acknowledged as applied, not as a backend failure (which the
// bridge reports as not configured), and leaves the restore running.
TEST(Endpoint, IdenticalPushDuringARestoreIsAcknowledged) {
  const auto config = SwerveConfig(true);
  EndpointRig rig{config, 3011};
  rig.gateway.Tick(1000, true);
  rig.backend.resets = {config.motors[0].id};
  rig.backend.pending_ticks = 1000000;  // The restore outlasts the push.
  rig.gateway.Tick(1500, true);
  ASSERT_EQ(rig.backend.restoring_ids,
            std::vector<uint16_t>{config.motors[0].id});
  const auto configure_calls = rig.backend.configure_calls;
  ASSERT_TRUE(rig.Connect());
  const auto ack =
      PushConfig(rig.endpoint, rig.gateway, rig.companion, config, true);
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->config_id, ConfigurationId(config));
  EXPECT_EQ(ack->status, ConfigAckStatus::kOk) << ack->reason;
  EXPECT_EQ(rig.backend.configure_calls, configure_calls);
  EXPECT_EQ(rig.backend.restoring_ids,
            std::vector<uint16_t>{config.motors[0].id});
  EXPECT_TRUE(std::none_of(
      rig.backend.calls.begin(), rig.backend.calls.end(), [](const auto& call) {
        return call.kind == FakeBackend::Call::kRestoreFinished;
      }));
}

// REQ-SAFE-21: a partial or rejected transfer never replaces the active
// config. After an accepted push, a transfer that stops one chunk short, one
// whose bytes fail its CRC, and a changed config pushed while enabled each
// leave the State's config id, the gateway's config and the devices it
// drives as they were, with no backend configure.
TEST(Endpoint, PartialOrRejectedTransferKeepsTheActiveConfig) {
  EndpointRig rig{3013};
  ASSERT_TRUE(rig.Connect());
  const auto active = SwerveConfig(true);
  const auto accepted =
      PushConfig(rig.endpoint, rig.gateway, rig.companion, active);
  ASSERT_TRUE(accepted.has_value());
  ASSERT_EQ(accepted->status, ConfigAckStatus::kOk);
  const int configures = rig.backend.configure_calls;

  auto partial = active;
  partial.motors[0].slots[0].p = 1.0;
  auto corrupt = active;
  corrupt.motors[0].slots[0].p = 2.0;
  auto changed = active;
  changed.motors[0].slots[0].p = 3.0;
  uint64_t now_us = 3000;
  // Sends one transfer's chunks and ticks until the endpoint has received
  // every one, so no two transfers' chunks interleave (UDP does not keep
  // order, even on loopback). Order within one transfer cannot change the
  // outcome: the assembler places each chunk by its index
  // (ConfigWire.ReassemblesOutOfOrderIgnoresDuplicatesAndChecksTheCrc).
  const auto deliver = [&](const std::vector<std::vector<uint8_t>>& chunks,
                           bool enabled) {
    const uint64_t received = rig.endpoint.udp_stats().received_frames;
    SendChunks(rig.companion, chunks);
    ASSERT_TRUE(Eventually([&] {
      rig.endpoint.Tick(now_us, enabled);
      now_us += 1000;
      return rig.endpoint.udp_stats().received_frames >=
             received + chunks.size();
    }));
  };
  const auto expect_active = [&](bool enabled) {
    const auto state =
        TickForState(rig.endpoint, rig.companion, now_us, enabled);
    now_us += 1000;
    ASSERT_TRUE(state.has_value());
    EXPECT_EQ(state->config_id, ConfigurationId(active));
    EXPECT_TRUE(state->flags & kConfigured);
    EXPECT_EQ(std::size_t{state->motor_count}, active.motors.size());
    EXPECT_EQ(std::size_t{state->sensor_count}, active.sensors.size());
    EXPECT_EQ(rig.gateway.config(), active);
    EXPECT_EQ(rig.backend.configure_calls, configures);
  };

  {
    SCOPED_TRACE("a transfer one chunk short");
    auto chunks = CreateConfigChunks(partial, 200);
    ASSERT_GT(chunks.size(), 1u);
    chunks.pop_back();
    deliver(chunks, false);
    expect_active(false);
  }
  {
    SCOPED_TRACE("a transfer failing its CRC");
    auto chunks = CreateConfigChunks(corrupt, 200);
    chunks.front().back() ^= 0xff;  // data; the header stays whole
    deliver(chunks, false);
    const auto ack = AwaitAck(rig.endpoint, rig.companion, now_us, false);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kInvalidCrc);
    expect_active(false);
  }
  {
    SCOPED_TRACE("a changed config pushed while enabled");
    expect_active(true);
    deliver(CreateConfigChunks(changed), true);
    const auto ack = AwaitAck(rig.endpoint, rig.companion, now_us, true);
    ASSERT_TRUE(ack.has_value());
    EXPECT_NE(ack->status, ConfigAckStatus::kOk);
    expect_active(true);
  }
  // Still the active config's devices: a command built for it drives.
  EXPECT_TRUE(rig.gateway.Accept(Request(rig.gateway), 1, now_us));
}

// REQ-SAFE-21, REQ-OPS-20: pushing a changed configuration
// while the robot is enabled returns kBackendFailed with the reason telling the
// drive team to disable to accept the new configuration, without changing the
// wire protocol version or ConfigAckPayload layout.
TEST(Endpoint, EnabledReconfigurationRefusalExplainsToDisable) {
  EndpointRig rig{3014};
  ASSERT_TRUE(rig.Connect());

  const auto active = SwerveConfig(true);
  const auto accepted =
      PushConfig(rig.endpoint, rig.gateway, rig.companion, active, false);
  ASSERT_TRUE(accepted.has_value());
  ASSERT_EQ(accepted->status, ConfigAckStatus::kOk);

  // Transition gateway to enabled, then push a changed configuration.
  ASSERT_TRUE(
      TickForState(rig.endpoint, rig.companion, 3000, true).has_value());
  auto changed = active;
  changed.motors[0].slots[0].p = 4.25;
  const auto refused =
      PushConfig(rig.endpoint, rig.gateway, rig.companion, changed, true);
  ASSERT_TRUE(refused.has_value());
  EXPECT_EQ(refused->config_id, ConfigurationId(changed));
  EXPECT_EQ(refused->status, ConfigAckStatus::kBackendFailed);
  EXPECT_STREQ(refused->reason, "disable to accept the new configuration");

  // Disabling lets the same configuration apply cleanly.
  const auto applied =
      PushConfig(rig.endpoint, rig.gateway, rig.companion, changed, false);
  ASSERT_TRUE(applied.has_value());
  EXPECT_EQ(applied->config_id, ConfigurationId(changed));
  EXPECT_EQ(applied->status, ConfigAckStatus::kOk);
}

TEST(Endpoint, PendingDegradedConfigureDoesNotBlockTicksAndRecoversDevice) {
  class PendingBackend : public FakeBackend {
   public:
    void BeginConfigure(const Config&) override { started = true; }
    ConfigureStatus PollConfigure() override {
      return complete ? ConfigureStatus::kDone : ConfigureStatus::kPending;
    }
    bool started{}, complete{};
  };
  const auto config = SwerveConfig(true);
  EndpointRig<PendingBackend> rig{3011};
  rig.backend.unavailable = {config.motors[0].id};
  ASSERT_TRUE(rig.Connect());
  EXPECT_FALSE(
      PushConfig(rig.endpoint, rig.gateway, rig.companion, config).has_value());
  EXPECT_TRUE(rig.backend.started);
  EXPECT_EQ(rig.backend.configure_calls, 0);
  EXPECT_TRUE(rig.gateway.configuring());
  rig.endpoint.Tick(7000, true);
  EXPECT_EQ(rig.gateway.snapshot().sample_time_us, 7000u);
  EXPECT_FALSE(rig.gateway.Accept(Request(rig.gateway), 1, 7000));
  rig.backend.complete = true;
  rig.endpoint.Tick(12000, true);
  EXPECT_TRUE(rig.gateway.configured());
  EXPECT_FALSE(rig.gateway.snapshot().motors[0].valid);
  // The first ACK is the completed configure's: none went out while it was
  // pending.
  const auto ack = ReceiveAck(rig.companion);
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->status, ConfigAckStatus::kOk);
  auto command = Request(rig.gateway);
  for (std::size_t i = 0; i < command.count; ++i)
    command.motors[i] = {config.motors[i].id, Mode::kDutyCycle, 0, 0.2};
  ASSERT_TRUE(rig.gateway.Accept(command, 2, 12000));
  EXPECT_EQ(rig.backend.last_requests[0].mode, Mode::kNeutral);
  EXPECT_EQ(rig.backend.last_requests[1].mode, Mode::kDutyCycle);
  rig.endpoint.Tick(262000, true);
  rig.endpoint.Tick(267000, true);  // Restored, in a State read before it was.
  rig.endpoint.Tick(272000, true);
  command.observed_time_us = 272000;
  command.epoch = rig.gateway.snapshot().epoch;
  ASSERT_TRUE(rig.gateway.Accept(command, 3, 272000));
  EXPECT_EQ(rig.backend.last_requests[0].mode, Mode::kDutyCycle);
}

// REQ-OPS-20, REQ-OPS-51: SendGatewayHealthIfDue emits
// FrameType::kGatewayHealth at 10 Hz (every kGatewayHealthPeriodUs = 100 ms)
// without altering the 200 Hz State cadence, and retries on the next tick after
// a transient send drop.
TEST(Endpoint, SendGatewayHealthIfDueEmitsAt10HzWithoutAlteringStateCadence) {
  const Config cfg = SwerveConfig(true);
  EndpointRig rig{cfg, 3020};
  rig.backend.health.neutral_send_failure_count = 2;
  rig.backend.health.motor_unlicensed_mask = uint32_t{1} << 1;
  rig.backend.health.diagnostic_zeroed = true;
  ASSERT_TRUE(rig.ConnectSynchronous());

  constexpr uint64_t kTickPeriodUs = 5'000;
  constexpr std::size_t kTicks = 45;  // 225 ms -> 3 health frames at 10 Hz
  const GatewayLoopHealth loop{
      .loop_overrun_count = 3,
      .max_tick_us = 6'100,
      .watchdog_stall_count = 1,
  };

  uint64_t now_us = 10'000;
  for (std::size_t i = 0; i < kTicks; ++i, now_us += kTickPeriodUs) {
    ASSERT_EQ(rig.endpoint.Tick(now_us, false), protocol::UdpStatus::kOk);
    ASSERT_EQ(rig.endpoint.SendGatewayHealthIfDue(now_us, loop),
              protocol::UdpStatus::kOk);
  }

  std::size_t state_count = 0;
  std::vector<GatewayHealth> health_frames;
  protocol::DecodedFrame frame{};
  while (rig.companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
    if (frame.header.type == protocol::FrameType::kHardwareState) {
      ++state_count;
    } else if (frame.header.type == protocol::FrameType::kGatewayHealth) {
      GatewayHealth health{};
      ASSERT_TRUE(Decode({frame.payload, frame.payload_size}, health));
      health_frames.push_back(health);
    }
  }
  EXPECT_EQ(state_count, kTicks);
  ASSERT_EQ(health_frames.size(), 3u);
  EXPECT_EQ(health_frames[0].sample_time_us, 10'000u);
  EXPECT_EQ(health_frames[1].sample_time_us, 110'000u);
  EXPECT_EQ(health_frames[2].sample_time_us, 210'000u);
  for (const auto& h : health_frames) {
    EXPECT_EQ(h.boot_id, 3020u);
    EXPECT_EQ(h.config_id, ConfigurationId(cfg));
    EXPECT_EQ(h.loop_overrun_count, 3u);
    EXPECT_EQ(h.max_tick_us, 6'100u);
    EXPECT_EQ(h.watchdog_stall_count, 1u);
    EXPECT_EQ(h.neutral_send_failure_count, 2u);
    EXPECT_EQ(h.motor_unlicensed_mask, uint32_t{1} << 1);
    EXPECT_EQ(h.flags, kGatewayHealthDiagnosticZeroed);
  }

  // A transient EAGAIN on a due health send leaves the cadence timestamp
  // unchanged so the very next tick retries instead of waiting 100 ms.
  static bool drop_once = true;
  drop_once = true;
  rig.endpoint.SetSendErrorSeam([](protocol::FrameType type) -> int {
    if (type == protocol::FrameType::kGatewayHealth && drop_once) {
      drop_once = false;
      return EAGAIN;
    }
    return 0;
  });
  const uint64_t due_us = 310'000;
  EXPECT_EQ(rig.endpoint.SendGatewayHealthIfDue(due_us, loop),
            protocol::UdpStatus::kWouldBlock);
  EXPECT_EQ(rig.endpoint.SendGatewayHealthIfDue(due_us + kTickPeriodUs, loop),
            protocol::UdpStatus::kOk);
  rig.endpoint.SetSendErrorSeam(nullptr);

  bool got_retry = false;
  while (rig.companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
    if (frame.header.type == protocol::FrameType::kGatewayHealth) {
      GatewayHealth health{};
      ASSERT_TRUE(Decode({frame.payload, frame.payload_size}, health));
      EXPECT_EQ(health.sample_time_us, due_us + kTickPeriodUs);
      got_retry = true;
    }
  }
  EXPECT_TRUE(got_retry);
}

// REQ-RT-20, REQ-SAFE-49: Endpoint::Tick dispatches kHardwareTuning
// asynchronously without blocking, emits kHardwareTuningAck on completion
// across both !drain_before_tick and drain_before_tick paths, and retries
// kHardwareTuningAck across transient EAGAIN send drops.
TEST(Endpoint, AsyncTuningDispatchesNonblockingAndRetriesAck) {
  class AsyncTuningBackend : public FakeBackend {
   public:
    bool BeginApplyMotorTuning(const MotorTuningRequest& req,
                               MotorTuningAck& /*out_ack*/) override {
      ++begin_calls;
      last_req = req;
      status = TuningStatus::kPending;
      return true;
    }
    TuningStatus PollApplyMotorTuning(MotorTuningAck& out_ack) override {
      if (status == TuningStatus::kDone) {
        out_ack.gains = last_req.gains;
        out_ack.cruise_velocity_rps = last_req.cruise_velocity_rps;
        out_ack.acceleration_rps2 = last_req.acceleration_rps2;
        out_ack.jerk_rps3 = last_req.jerk_rps3;
        out_ack.motion_magic_expo_kv = last_req.motion_magic_expo_kv;
        out_ack.motion_magic_expo_ka = last_req.motion_magic_expo_ka;
      }
      const auto current = status;
      if (current != TuningStatus::kPending) status = TuningStatus::kIdle;
      return current;
    }
    int begin_calls{0};
    MotorTuningRequest last_req{};
    TuningStatus status{TuningStatus::kIdle};
  };

  auto cfg = SwerveConfig(true);
  EndpointRig<AsyncTuningBackend> rig{cfg, 4040};
  ASSERT_TRUE(rig.ConnectSynchronous());
  ASSERT_EQ(rig.endpoint.Tick(1000, false), protocol::UdpStatus::kOk);

  const auto send_tuning = [&](uint32_t seq, double p) {
    MotorTuningRequest req{};
    req.config_id = rig.gateway.snapshot().config_id;
    req.boot_id = 4040;
    req.sequence = seq;
    req.motor_id = cfg.motors[0].id;
    req.slot = 0;
    req.gains.p = p;
    req.cruise_velocity_rps = 5.0;
    req.acceleration_rps2 = 10.0;
    std::array<uint8_t, kMotorTuningRequestSize> buf{};
    const auto len = Encode(req, buf);
    ASSERT_EQ(len, kMotorTuningRequestSize);
    ASSERT_EQ(
        rig.companion.SendFrame(protocol::FrameType::kHardwareTuning,
                                protocol::kFlagNone, 2000, buf.data(), len),
        protocol::UdpStatus::kOk);
  };

  // Disabled (!drain_before_tick): starts async tuning without blocking and
  // sends kHardwareState immediately while no kHardwareTuningAck is sent yet.
  send_tuning(1, 3.5);
  ASSERT_EQ(rig.endpoint.Tick(2000, false), protocol::UdpStatus::kOk);
  EXPECT_EQ(rig.backend.begin_calls, 1);
  EXPECT_TRUE(rig.gateway.tuning_pending());
  std::vector<MotorTuningAck> acks;
  protocol::DecodedFrame frame{};
  while (rig.companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
    if (frame.header.type == protocol::FrameType::kHardwareTuningAck) {
      MotorTuningAck ack{};
      ASSERT_TRUE(Decode({frame.payload, frame.payload_size}, ack));
      acks.push_back(ack);
    }
  }
  EXPECT_TRUE(acks.empty());

  // A second request while pending returns kBusyConfiguring immediately.
  send_tuning(2, 4.5);
  ASSERT_EQ(rig.endpoint.Tick(3000, false), protocol::UdpStatus::kOk);
  while (rig.companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
    if (frame.header.type == protocol::FrameType::kHardwareTuningAck) {
      MotorTuningAck ack{};
      ASSERT_TRUE(Decode({frame.payload, frame.payload_size}, ack));
      acks.push_back(ack);
    }
  }
  ASSERT_EQ(acks.size(), 1u);
  EXPECT_EQ(acks[0].sequence, 2u);
  EXPECT_EQ(acks[0].status, TuningAckStatus::kBusyConfiguring);
  acks.clear();

  // Complete async tuning while EAGAIN drops the first ACK send attempt; next
  // tick must retry and deliver kOk.
  static bool drop_tuning_ack = true;
  drop_tuning_ack = true;
  rig.endpoint.SetSendErrorSeam([](protocol::FrameType type) -> int {
    if (type == protocol::FrameType::kHardwareTuningAck && drop_tuning_ack) {
      drop_tuning_ack = false;
      return EAGAIN;
    }
    return 0;
  });
  rig.backend.status = Backend::TuningStatus::kDone;
  EXPECT_EQ(rig.endpoint.Tick(4000, false), protocol::UdpStatus::kWouldBlock);
  EXPECT_FALSE(rig.gateway.tuning_pending());
  rig.endpoint.SetSendErrorSeam(nullptr);
  ASSERT_EQ(rig.endpoint.Tick(5000, false), protocol::UdpStatus::kOk);
  while (rig.companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
    if (frame.header.type == protocol::FrameType::kHardwareTuningAck) {
      MotorTuningAck ack{};
      ASSERT_TRUE(Decode({frame.payload, frame.payload_size}, ack));
      acks.push_back(ack);
    }
  }
  ASSERT_EQ(acks.size(), 1u);
  EXPECT_EQ(acks[0].sequence, 1u);
  EXPECT_EQ(acks[0].status, TuningAckStatus::kOk);
  EXPECT_DOUBLE_EQ(acks[0].gains.p, 3.5);
  acks.clear();

  // Enabled (drain_before_tick == true) refuses with kRefusedEnabled.
  ASSERT_EQ(rig.endpoint.Tick(6000, true), protocol::UdpStatus::kOk);
  send_tuning(3, 9.0);
  ASSERT_EQ(rig.endpoint.Tick(7000, true), protocol::UdpStatus::kOk);
  while (rig.companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
    if (frame.header.type == protocol::FrameType::kHardwareTuningAck) {
      MotorTuningAck ack{};
      ASSERT_TRUE(Decode({frame.payload, frame.payload_size}, ack));
      acks.push_back(ack);
    }
  }
  ASSERT_EQ(acks.size(), 1u);
  EXPECT_EQ(acks[0].sequence, 3u);
  EXPECT_EQ(acks[0].status, TuningAckStatus::kRefusedEnabled);
}

}  // namespace
}  // namespace talos::hardware
