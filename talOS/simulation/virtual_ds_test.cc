#include "talOS/simulation/virtual_ds.h"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <span>
#include <string>

#include "talOS/driver_station/driver_station.h"
#include "talOS/driver_station/virtual_ds_wire.h"

namespace talos::simulation {
namespace {

namespace ds = talos::driver_station;

ds::VirtualDsPacket MakeTeleopPacket(uint64_t seq, uint16_t control_flags = 0) {
  ds::VirtualDsPacket pkt{};
  pkt.sequence = seq;
  pkt.control_flags = control_flags;
  pkt.data.fms.flags = ds::kDsAttached | ds::kEnabled | ds::kTeleop;
  pkt.data.fms.alliance = ds::Alliance::kRed;
  pkt.data.fms.station = 2;
  pkt.data.joysticks[0].connected = true;
  pkt.data.joysticks[0].axis_count = 2;
  pkt.data.joysticks[0].axes[0] = 0.5F;
  pkt.data.joysticks[0].axes[1] = -0.25F;
  pkt.data.joysticks[0].button_count = 4;
  pkt.data.joysticks[0].buttons = 0b0101U;
  return pkt;
}

void SendLoopback(uint16_t port, std::span<const uint8_t> bytes) {
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  ASSERT_GE(fd, 0);
  sockaddr_in dst{};
  dst.sin_family = AF_INET;
  dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  dst.sin_port = htons(port);
  const ssize_t sent =
      ::sendto(fd, bytes.data(), bytes.size(), 0,
               reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
  ::close(fd);
  ASSERT_EQ(sent, static_cast<ssize_t>(bytes.size()));
}

// REQ-DEV-05, REQ-SAFE-35: When Virtual-DS has never been active, ApplyTo
// preserves schedule flags, alliance, and joysticks untouched.
TEST(VirtualDsTest, InactiveLeavesScheduleAllianceAndJoysticksUntouched) {
  VirtualDsReceiver receiver;
  ds::DriverStationData out{};
  out.joysticks[0].connected = true;
  out.joysticks[0].axis_count = 1;
  out.joysticks[0].axes[0] = 0.75F;

  receiver.ApplyTo(100'000, /*has_schedule=*/true,
                   ds::kDsAttached | ds::kEnabled | ds::kAutonomous,
                   ds::Alliance::kBlue, /*gamepad_connected_mask=*/0, out);

  EXPECT_EQ(out.fms.flags, ds::kDsAttached | ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(out.fms.alliance, ds::Alliance::kBlue);
  EXPECT_EQ(out.fms.station, 0U);
  EXPECT_TRUE(out.joysticks[0].connected);
  EXPECT_FLOAT_EQ(out.joysticks[0].axes[0], 0.75F);
}

// REQ-DEV-05, REQ-SAFE-35: Fresh Virtual-DS packet overrides mode/alliance/
// station and non-gamepad joysticks; native USB gamepad retains priority on its
// port; Release restores schedule cleanly.
TEST(VirtualDsTest, ActiveArbitratesNativeGamepadAndReleasesCleanly) {
  VirtualDsReceiver receiver;
  ds::VirtualDsPacket pkt =
      MakeTeleopPacket(1, ds::kVirtualDsControlOverrideJoysticks);
  pkt.data.joysticks[1].connected = true;
  pkt.data.joysticks[1].axis_count = 1;
  pkt.data.joysticks[1].axes[0] = 0.4F;
  ASSERT_TRUE(receiver.IngestPacket(pkt, 1'000'000));

  ds::DriverStationData out{};
  out.joysticks[0].connected = true;
  out.joysticks[0].axis_count = 1;
  out.joysticks[0].axes[0] = -0.9F;  // Native USB gamepad on port 0.

  receiver.ApplyTo(1'100'000, /*has_schedule=*/true, ds::kDsAttached,
                   ds::Alliance::kBlue, /*gamepad_connected_mask=*/0x01U, out);

  EXPECT_EQ(out.fms.flags, ds::kDsAttached | ds::kEnabled | ds::kTeleop);
  EXPECT_EQ(out.fms.alliance, ds::Alliance::kRed);
  EXPECT_EQ(out.fms.station, 2U);
  // Port 0 stayed with the native USB gamepad; port 1 got Virtual-DS.
  EXPECT_FLOAT_EQ(out.joysticks[0].axes[0], -0.9F);
  EXPECT_TRUE(out.joysticks[1].connected);
  EXPECT_FLOAT_EQ(out.joysticks[1].axes[0], 0.4F);

  // Without a native gamepad on port 0, Virtual-DS drives port 0.
  ds::DriverStationData out_browser{};
  receiver.ApplyTo(1'200'000, /*has_schedule=*/true, ds::kDsAttached,
                   ds::Alliance::kBlue, /*gamepad_connected_mask=*/0,
                   out_browser);
  EXPECT_TRUE(out_browser.joysticks[0].connected);
  EXPECT_FLOAT_EQ(out_browser.joysticks[0].axes[0], 0.5F);
  EXPECT_EQ(out_browser.joysticks[0].buttons, 0b0101U);

  // Explicit Release hands control back to schedule.
  ds::VirtualDsPacket rel{};
  rel.sequence = 2;
  rel.control_flags = ds::kVirtualDsControlRelease;
  rel.data.fms.flags = ds::kDsAttached;
  ASSERT_TRUE(receiver.IngestPacket(rel, 1'250'000));
  EXPECT_FALSE(receiver.active());

  ds::DriverStationData after_rel{};
  after_rel.joysticks[0].connected = true;
  after_rel.joysticks[0].axis_count = 1;
  after_rel.joysticks[0].axes[0] = 0.25F;
  receiver.ApplyTo(1'260'000, /*has_schedule=*/true,
                   ds::kDsAttached | ds::kEnabled | ds::kAutonomous,
                   ds::Alliance::kBlue, 0, after_rel);
  EXPECT_EQ(after_rel.fms.flags,
            ds::kDsAttached | ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(after_rel.fms.alliance, ds::Alliance::kBlue);
  EXPECT_EQ(after_rel.fms.station, 0U);
  EXPECT_FLOAT_EQ(after_rel.joysticks[0].axes[0], 0.25F);
}

// REQ-DEV-05, REQ-SAFE-35: Dead-man timeout (> 500 ms) fails closed to
// Disabled with all virtual joysticks zeroed, preserving E-Stop if latched.
TEST(VirtualDsTest, DeadManTimeoutFailsClosedAndZerosVirtualJoysticks) {
  VirtualDsReceiver receiver;
  const ds::VirtualDsPacket pkt =
      MakeTeleopPacket(1, ds::kVirtualDsControlOverrideJoysticks);
  ASSERT_TRUE(receiver.IngestPacket(pkt, 1'000'000));

  // Boundary: exactly kVirtualDsTimeoutUs is still fresh.
  ds::DriverStationData at_edge{};
  receiver.ApplyTo(1'000'000 + kVirtualDsTimeoutUs, /*has_schedule=*/false, 0,
                   ds::Alliance::kBlue, 0, at_edge);
  EXPECT_TRUE(ds::GatewayEnabled(at_edge.fms.flags));
  EXPECT_TRUE(at_edge.joysticks[0].connected);

  // 1 us past timeout: fails closed to Disabled and zeros virtual joysticks.
  ds::DriverStationData expired{};
  expired.joysticks[0].connected = true;
  expired.joysticks[0].axes[0] = 0.8F;
  receiver.ApplyTo(1'000'000 + kVirtualDsTimeoutUs + 1, /*has_schedule=*/false,
                   0, ds::Alliance::kBlue, 0, expired);
  EXPECT_EQ(expired.fms.flags, ds::kDsAttached);
  EXPECT_FALSE(ds::GatewayEnabled(expired.fms.flags));
  EXPECT_FALSE(expired.joysticks[0].connected);
  EXPECT_FLOAT_EQ(expired.joysticks[0].axes[0], 0.0F);
  EXPECT_EQ(expired.joysticks[0].buttons, 0U);
}

// REQ-DEV-05, REQ-SAFE-35: E-Stop latches until a disabled packet with
// kVirtualDsControlClearEStop arrives; neither Enabled packets, ClearEStop
// with Enabled, Release, nor timeout can bypass the latch.
TEST(VirtualDsTest, EStopLatchesUntilDisabledClearPacket) {
  VirtualDsReceiver receiver;
  ds::VirtualDsPacket estop{};
  estop.sequence = 1;
  estop.data.fms.flags =
      ds::kDsAttached | ds::kEnabled | ds::kTeleop | ds::kEStop;
  ASSERT_TRUE(receiver.IngestPacket(estop, 100'000));
  EXPECT_TRUE(receiver.estop_latched());

  ds::DriverStationData out{};
  receiver.ApplyTo(110'000, false, 0, ds::Alliance::kBlue, 0, out);
  EXPECT_NE(out.fms.flags & ds::kEStop, 0U);
  EXPECT_EQ(out.fms.flags & ds::kEnabled, 0U);
  EXPECT_FALSE(ds::GatewayEnabled(out.fms.flags));

  // Subsequent Enabled packet without ClearEStop stays latched.
  ASSERT_TRUE(receiver.IngestPacket(MakeTeleopPacket(2), 120'000));
  EXPECT_TRUE(receiver.estop_latched());
  receiver.ApplyTo(130'000, false, 0, ds::Alliance::kBlue, 0, out);
  EXPECT_NE(out.fms.flags & ds::kEStop, 0U);
  EXPECT_FALSE(ds::GatewayEnabled(out.fms.flags));

  // ClearEStop with kEnabled set MUST NOT clear the latch.
  ASSERT_TRUE(receiver.IngestPacket(
      MakeTeleopPacket(3, ds::kVirtualDsControlClearEStop), 140'000));
  EXPECT_TRUE(receiver.estop_latched());

  // Release while latched MUST NOT bypass E-Stop.
  ds::VirtualDsPacket rel{};
  rel.sequence = 4;
  rel.control_flags = ds::kVirtualDsControlRelease;
  rel.data.fms.flags = ds::kDsAttached;
  ASSERT_TRUE(receiver.IngestPacket(rel, 150'000));
  EXPECT_TRUE(receiver.estop_latched());
  EXPECT_TRUE(receiver.active());

  // Timeout preserves E-Stop bit.
  receiver.ApplyTo(150'000 + kVirtualDsTimeoutUs + 1, false, 0,
                   ds::Alliance::kBlue, 0, out);
  EXPECT_EQ(out.fms.flags, ds::kDsAttached | ds::kEStop);

  // Disabled packet with ClearEStop clears the latch.
  ds::VirtualDsPacket clear{};
  clear.sequence = 5;
  clear.control_flags = ds::kVirtualDsControlClearEStop;
  clear.data.fms.flags = ds::kDsAttached;
  ASSERT_TRUE(receiver.IngestPacket(clear, 900'000));
  EXPECT_FALSE(receiver.estop_latched());
  receiver.ApplyTo(910'000, false, 0, ds::Alliance::kBlue, 0, out);
  EXPECT_EQ(out.fms.flags, ds::kDsAttached);

  // Now a normal Teleop Enabled packet enables cleanly.
  ASSERT_TRUE(receiver.IngestPacket(MakeTeleopPacket(6), 920'000));
  receiver.ApplyTo(930'000, false, 0, ds::Alliance::kBlue, 0, out);
  EXPECT_TRUE(ds::GatewayEnabled(out.fms.flags));
}

// REQ-DEV-05, REQ-SAFE-35: Sequence checks reject stale packets, accept seq 0
// and monotonic sequences, allow seq 1 restart after timeout, and reject
// malformed fields (bad alliance, out-of-range axes, non-finite floats).
TEST(VirtualDsTest, SequenceOrderingAndMalformedPacketRejection) {
  VirtualDsReceiver receiver;
  ASSERT_TRUE(receiver.IngestPacket(MakeTeleopPacket(10), 1'000'000));
  EXPECT_EQ(receiver.last_sequence(), 10U);

  // Stale sequence rejected before timeout.
  EXPECT_FALSE(receiver.IngestPacket(MakeTeleopPacket(9), 1'050'000));
  EXPECT_FALSE(receiver.IngestPacket(MakeTeleopPacket(1), 1'060'000));
  EXPECT_EQ(receiver.last_sequence(), 10U);

  // Duplicate sequence and sequence 0 accepted.
  EXPECT_TRUE(receiver.IngestPacket(MakeTeleopPacket(10), 1'100'000));
  EXPECT_TRUE(receiver.IngestPacket(MakeTeleopPacket(0), 1'150'000));
  EXPECT_EQ(receiver.last_sequence(), 10U);

  // Sender restart with sequence == 1 accepted after timeout.
  EXPECT_TRUE(receiver.IngestPacket(MakeTeleopPacket(1),
                                    1'150'000 + kVirtualDsTimeoutUs + 10));
  EXPECT_EQ(receiver.last_sequence(), 1U);

  // Sender restart while active before timeout rejects early lower sequences
  // (seq 1, 2), then resyncs on the first packet after timeout even if its
  // sequence has already advanced past 1 (e.g. studio_bridge heartbeat).
  ASSERT_TRUE(receiver.IngestPacket(MakeTeleopPacket(50), 2'000'000));
  EXPECT_FALSE(receiver.IngestPacket(MakeTeleopPacket(1), 2'100'000));
  EXPECT_FALSE(receiver.IngestPacket(MakeTeleopPacket(2), 2'150'000));
  EXPECT_EQ(receiver.last_sequence(), 50U);
  EXPECT_TRUE(receiver.IngestPacket(MakeTeleopPacket(12),
                                    2'000'000 + kVirtualDsTimeoutUs + 10));
  EXPECT_EQ(receiver.last_sequence(), 12U);

  // Malformed alliance enum rejected.
  ds::VirtualDsPacket bad_alliance = MakeTeleopPacket(13);
  bad_alliance.data.fms.alliance = static_cast<ds::Alliance>(99);
  EXPECT_FALSE(receiver.IngestPacket(bad_alliance, 3'000'000));

  // Out-of-range axis (> 1.001) and NaN axis rejected.
  ds::VirtualDsPacket bad_axis = MakeTeleopPacket(13);
  bad_axis.data.joysticks[0].axes[0] = 1.5F;
  EXPECT_FALSE(receiver.IngestPacket(bad_axis, 3'000'000));

  ds::VirtualDsPacket nan_axis = MakeTeleopPacket(13);
  nan_axis.data.joysticks[0].axes[0] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(receiver.IngestPacket(nan_axis, 3'000'000));

  // Multiple simultaneous mode bits rejected.
  ds::VirtualDsPacket bad_modes = MakeTeleopPacket(13);
  bad_modes.data.fms.flags =
      ds::kDsAttached | ds::kEnabled | ds::kTeleop | ds::kAutonomous;
  EXPECT_FALSE(receiver.IngestPacket(bad_modes, 3'000'000));

  // Malformed raw datagram (bad magic) rejected.
  std::array<uint8_t, ds::kVirtualDsHeaderBytes + 8> junk{};
  EXPECT_FALSE(receiver.IngestDatagram(junk, 3'000'000));
}

// REQ-DEV-05, REQ-SAFE-35: Loopback UDP Open(0, port_file) binds 127.0.0.1 on
// an ephemeral port, atomically writes the port file, drains bounded datagrams,
// and unlinks the port file in RAII destructor.
TEST(VirtualDsTest, LoopbackSocketWritesAndUnlinksPortFileAndDrainsBounded) {
  const std::filesystem::path dir =
      std::filesystem::path{::testing::TempDir()} / "virtual_ds_socket_test";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  const std::filesystem::path port_file = dir / "sim_ds_port";

  {
    VirtualDsReceiver receiver;
    std::string error;
    ASSERT_TRUE(receiver.Open(0, port_file.string(), error)) << error;
    ASSERT_TRUE(receiver.is_open());
    ASSERT_GT(receiver.bound_port(), 0U);

    // Port file contains "<bound_port>\n" and no stray .tmp file remains.
    ASSERT_TRUE(std::filesystem::is_regular_file(port_file));
    EXPECT_FALSE(std::filesystem::exists(port_file.string() + ".tmp"));
    std::ifstream in(port_file);
    std::string content;
    std::getline(in, content);
    EXPECT_EQ(content, std::to_string(receiver.bound_port()));

    // Send malformed packet + valid packet over 127.0.0.1 UDP.
    std::array<uint8_t, 32> garbage{};
    SendLoopback(receiver.bound_port(), garbage);

    const ds::VirtualDsPacket pkt =
        MakeTeleopPacket(1, ds::kVirtualDsControlOverrideJoysticks);
    std::array<uint8_t, ds::kVirtualDsMaxBytes> encoded{};
    const std::size_t n = ds::EncodeVirtualDs(pkt, encoded);
    ASSERT_GT(n, 0U);
    SendLoopback(receiver.bound_port(),
                 std::span<const uint8_t>{encoded.data(), n});

    // Bounded flood check: even if > kMaxVirtualDsPacketsPerTick arrive, Poll
    // caps work per tick without hanging.
    for (uint64_t s = 2; s <= 10; ++s) {
      const ds::VirtualDsPacket p =
          MakeTeleopPacket(s, ds::kVirtualDsControlOverrideJoysticks);
      const std::size_t len = ds::EncodeVirtualDs(p, encoded);
      ASSERT_GT(len, 0U);
      SendLoopback(receiver.bound_port(),
                   std::span<const uint8_t>{encoded.data(), len});
    }

    const std::size_t accepted = receiver.Poll(500'000);
    EXPECT_EQ(accepted, 10U);
    EXPECT_EQ(receiver.last_sequence(), 10U);

    ds::DriverStationData out{};
    receiver.ApplyTo(510'000, false, 0, ds::Alliance::kBlue, 0, out);
    EXPECT_TRUE(ds::GatewayEnabled(out.fms.flags));
    EXPECT_EQ(out.fms.alliance, ds::Alliance::kRed);
    EXPECT_FLOAT_EQ(out.joysticks[0].axes[0], 0.5F);
  }

  // RAII destructor removed the port file cleanly.
  EXPECT_FALSE(std::filesystem::exists(port_file));
  std::filesystem::remove_all(dir);
}

// REQ-DEV-05, REQ-SAFE-35: Reset-pose commands deduplicate strictly by
// monotonic nonce (so duplicate heartbeats never re-teleport), preserve
// inactive schedule / active Virtual-DS state / E-Stop latch when sent as
// pose-only commands, and are not clobbered by subsequent DS heartbeats in
// the same tick.
TEST(VirtualDsTest, ResetPoseDeduplicatesNonceAndPreservesDsState) {
  VirtualDsReceiver receiver;
  EXPECT_FALSE(receiver.TakePendingResetPose().has_value());

  // 1. Pose-only reset while Virtual-DS is inactive keeps active() == false
  // and leaves scheduled mode/alliance untouched.
  ds::VirtualDsPacket pose1{};
  pose1.sequence = 1;
  pose1.control_flags = ds::kVirtualDsControlResetPose;
  pose1.reset_pose = {.nonce = 1, .x_m = 4.5, .y_m = 2.25, .yaw_rad = 1.2};
  ASSERT_TRUE(receiver.IngestPacket(pose1, 100'000));
  EXPECT_FALSE(receiver.active());
  EXPECT_EQ(receiver.last_reset_nonce(), 1U);

  const auto taken1 = receiver.TakePendingResetPose();
  ASSERT_TRUE(taken1.has_value());
  EXPECT_EQ(*taken1, pose1.reset_pose);
  EXPECT_FALSE(receiver.TakePendingResetPose().has_value());

  ds::DriverStationData sched_out{};
  receiver.ApplyTo(110'000, /*has_schedule=*/true,
                   ds::kDsAttached | ds::kAutonomous, ds::Alliance::kBlue, 0,
                   sched_out);
  EXPECT_EQ(sched_out.fms.flags, ds::kDsAttached | ds::kAutonomous);

  // 2. Duplicate nonce (same or higher sequence) never re-triggers.
  ds::VirtualDsPacket dup1 = pose1;
  dup1.sequence = 2;
  ASSERT_TRUE(receiver.IngestPacket(dup1, 120'000));
  EXPECT_FALSE(receiver.TakePendingResetPose().has_value());

  // 3. Activate Virtual-DS with Red alliance, station 2, joysticks.
  ds::VirtualDsPacket active_ds =
      MakeTeleopPacket(3, ds::kVirtualDsControlOverrideJoysticks);
  active_ds.data.fms.flags = ds::kDsAttached | ds::kAutonomous;  // disabled
  ASSERT_TRUE(receiver.IngestPacket(active_ds, 200'000));
  EXPECT_TRUE(receiver.active());

  // Pose-only reset followed in the same tick by a regular DS heartbeat:
  // pending reset-pose survives and Red/station/joysticks stay intact.
  ds::VirtualDsPacket pose2{};
  pose2.sequence = 4;
  pose2.control_flags = ds::kVirtualDsControlResetPose;
  pose2.reset_pose = {.nonce = 2, .x_m = 12.0, .y_m = 6.0, .yaw_rad = -1.5};
  ASSERT_TRUE(receiver.IngestPacket(pose2, 210'000));

  ds::VirtualDsPacket heartbeat = active_ds;
  heartbeat.sequence = 5;
  ASSERT_TRUE(receiver.IngestPacket(heartbeat, 215'000));

  const auto taken2 = receiver.TakePendingResetPose();
  ASSERT_TRUE(taken2.has_value());
  EXPECT_EQ(*taken2, pose2.reset_pose);

  ds::DriverStationData active_out{};
  receiver.ApplyTo(220'000, false, 0, ds::Alliance::kBlue, 0, active_out);
  EXPECT_EQ(active_out.fms.flags, ds::kDsAttached | ds::kAutonomous);
  EXPECT_EQ(active_out.fms.alliance, ds::Alliance::kRed);
  EXPECT_EQ(active_out.fms.station, 2U);
  EXPECT_FLOAT_EQ(active_out.joysticks[0].axes[0], 0.5F);

  // 4. Piggybacked DS heartbeat carrying a new nonce triggers once, then
  // repeated identical heartbeats keep DS alive without re-teleporting.
  ds::VirtualDsPacket piggy = active_ds;
  piggy.sequence = 6;
  piggy.control_flags |= ds::kVirtualDsControlResetPose;
  piggy.reset_pose = {.nonce = 3, .x_m = 1.5, .y_m = 7.0, .yaw_rad = 0.25};
  ASSERT_TRUE(receiver.IngestPacket(piggy, 300'000));
  const auto taken3 = receiver.TakePendingResetPose();
  ASSERT_TRUE(taken3.has_value());
  EXPECT_EQ(*taken3, piggy.reset_pose);

  piggy.sequence = 7;
  ASSERT_TRUE(receiver.IngestPacket(piggy, 350'000));
  EXPECT_FALSE(receiver.TakePendingResetPose().has_value());

  // Stale lower nonce is also ignored.
  piggy.sequence = 8;
  piggy.reset_pose.nonce = 2;
  ASSERT_TRUE(receiver.IngestPacket(piggy, 360'000));
  EXPECT_FALSE(receiver.TakePendingResetPose().has_value());

  // Invalid reset-pose (zero nonce or NaN) rejected outright.
  ds::VirtualDsPacket bad = pose2;
  bad.sequence = 9;
  bad.reset_pose.nonce = 0;
  EXPECT_FALSE(receiver.IngestPacket(bad, 370'000));
  bad.reset_pose.nonce = 4;
  bad.reset_pose.x_m = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(receiver.IngestPacket(bad, 370'000));
}

// REQ-DEV-05, REQ-SAFE-35, REQ-CONTRACT-26: Without a mode schedule, a closed
// receiver defaults to Teleop Enabled (headless), whereas an open Virtual-DS
// receiver defaults fail-closed to Disabled (kDsAttached) both before any
// packet arrives and after Release, while still honoring explicit schedules.
TEST(VirtualDsTest,
     OpenReceiverDefaultsDisabledWithoutScheduleAndHonorsExplicitSchedule) {
  // 1. Closed receiver without schedule keeps headless Teleop Enabled default.
  {
    VirtualDsReceiver closed;
    ASSERT_FALSE(closed.is_open());
    ds::DriverStationData out{};
    closed.ApplyTo(100'000, /*has_schedule=*/false, /*schedule_flags=*/0,
                   ds::Alliance::kBlue, /*gamepad_connected_mask=*/0, out);
    EXPECT_EQ(out.fms.flags, ds::kDsAttached | ds::kEnabled | ds::kTeleop);
    EXPECT_EQ(out.fms.alliance, ds::Alliance::kBlue);
    EXPECT_EQ(out.fms.station, 0U);
  }

  // 2. Open receiver without schedule boots Disabled and releases to Disabled.
  VirtualDsReceiver open_receiver;
  std::string error;
  ASSERT_TRUE(open_receiver.Open(0, "", error)) << error;
  ASSERT_TRUE(open_receiver.is_open());

  ds::DriverStationData boot_zero{};
  open_receiver.ApplyTo(100'000, /*has_schedule=*/false, /*schedule_flags=*/0,
                        ds::Alliance::kRed, /*gamepad_connected_mask=*/0,
                        boot_zero);
  EXPECT_EQ(boot_zero.fms.flags, ds::kDsAttached);
  EXPECT_FALSE(ds::GatewayEnabled(boot_zero.fms.flags));
  EXPECT_EQ(boot_zero.fms.alliance, ds::Alliance::kRed);
  EXPECT_EQ(boot_zero.fms.station, 0U);

  // Explicit schedule is still honored while open and inactive.
  ds::DriverStationData scheduled{};
  open_receiver.ApplyTo(110'000, /*has_schedule=*/true,
                        ds::kDsAttached | ds::kEnabled | ds::kAutonomous,
                        ds::Alliance::kRed, /*gamepad_connected_mask=*/0,
                        scheduled);
  EXPECT_EQ(scheduled.fms.flags,
            ds::kDsAttached | ds::kEnabled | ds::kAutonomous);

  // Virtual-DS enables cleanly, then Release returns to Disabled.
  ASSERT_TRUE(open_receiver.IngestPacket(MakeTeleopPacket(1), 200'000));
  ds::DriverStationData active_out{};
  open_receiver.ApplyTo(210'000, /*has_schedule=*/false, /*schedule_flags=*/0,
                        ds::Alliance::kRed, /*gamepad_connected_mask=*/0,
                        active_out);
  EXPECT_EQ(active_out.fms.flags, ds::kDsAttached | ds::kEnabled | ds::kTeleop);

  ds::VirtualDsPacket release{};
  release.sequence = 2;
  release.control_flags = ds::kVirtualDsControlRelease;
  release.data.fms.flags = ds::kDsAttached;
  ASSERT_TRUE(open_receiver.IngestPacket(release, 220'000));
  EXPECT_FALSE(open_receiver.active());

  ds::DriverStationData after_release{};
  open_receiver.ApplyTo(230'000, /*has_schedule=*/false, /*schedule_flags=*/0,
                        ds::Alliance::kRed, /*gamepad_connected_mask=*/0,
                        after_release);
  EXPECT_EQ(after_release.fms.flags, ds::kDsAttached);
  EXPECT_FALSE(ds::GatewayEnabled(after_release.fms.flags));
  EXPECT_EQ(after_release.fms.alliance, ds::Alliance::kRed);
  EXPECT_EQ(after_release.fms.station, 0U);
}

}  // namespace
}  // namespace talos::simulation
