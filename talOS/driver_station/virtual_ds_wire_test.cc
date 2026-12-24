#include "talOS/driver_station/virtual_ds_wire.h"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <limits>
#include <span>

#include "talOS/protocol/types.h"

namespace talos::driver_station {
namespace {

// REQ-DEV-05, REQ-SAFE-35
TEST(VirtualDsWireTest, MagicIsDistinctFromHardwareFrameMagic) {
  EXPECT_NE(kVirtualDsMagic, talos::protocol::kFrameMagic);
}

// REQ-DEV-05
TEST(VirtualDsWireTest, RoundTripsModeAllianceAndJoysticks) {
  VirtualDsPacket in{};
  in.sequence = 42;
  in.control_flags =
      kVirtualDsControlOverrideJoysticks | kVirtualDsControlClearEStop;
  in.data.fms.flags = kDsAttached | kEnabled | kTeleop;
  in.data.fms.alliance = Alliance::kRed;
  in.data.fms.station = 2;
  in.data.joysticks[0].connected = true;
  in.data.joysticks[0].axis_count = 3;
  in.data.joysticks[0].axes[0] = 0.25F;
  in.data.joysticks[0].axes[1] = -0.75F;
  in.data.joysticks[0].axes[2] = 0.5F;
  in.data.joysticks[0].button_count = 8;
  in.data.joysticks[0].buttons = 0b10101U;
  in.data.joysticks[0].pov_count = 1;
  in.data.joysticks[0].povs[0] = 90;

  std::array<uint8_t, kVirtualDsMaxBytes> buf{};
  const std::size_t n = EncodeVirtualDs(in, buf);
  ASSERT_GT(n, kVirtualDsHeaderBytes);
  ASSERT_LE(n, kVirtualDsMaxBytes);

  VirtualDsPacket out{};
  ASSERT_TRUE(DecodeVirtualDs(std::span<const uint8_t>{buf.data(), n}, out));
  EXPECT_EQ(out.sequence, 42U);
  EXPECT_EQ(out.control_flags, in.control_flags);
  EXPECT_EQ(out.data.fms.flags, in.data.fms.flags);
  EXPECT_EQ(out.data.fms.alliance, Alliance::kRed);
  EXPECT_EQ(out.data.fms.station, 2U);
  ASSERT_TRUE(out.data.joysticks[0].connected);
  EXPECT_EQ(out.data.joysticks[0].axis_count, 3U);
  EXPECT_FLOAT_EQ(out.data.joysticks[0].axes[0], 0.25F);
  EXPECT_FLOAT_EQ(out.data.joysticks[0].axes[1], -0.75F);
  EXPECT_FLOAT_EQ(out.data.joysticks[0].axes[2], 0.5F);
  EXPECT_EQ(out.data.joysticks[0].buttons, 0b10101U);
  EXPECT_EQ(out.data.joysticks[0].povs[0], 90);
}

// REQ-DEV-05, REQ-SAFE-35
TEST(VirtualDsWireTest, RejectsBadMagicVersionFlagsAndTrailingBytes) {
  VirtualDsPacket valid{};
  valid.sequence = 7;
  valid.data.fms.flags = kDsAttached;

  std::array<uint8_t, kVirtualDsMaxBytes> buf{};
  const std::size_t n = EncodeVirtualDs(valid, buf);
  ASSERT_GT(n, kVirtualDsHeaderBytes);

  // Unknown control flag refused on encode.
  VirtualDsPacket bad_ctrl = valid;
  bad_ctrl.control_flags = static_cast<uint16_t>(1U << 15);
  EXPECT_EQ(EncodeVirtualDs(bad_ctrl, buf), 0U);

  // Too-small output buffer refused on encode.
  EXPECT_EQ(EncodeVirtualDs(valid, std::span<uint8_t>{buf.data(), 10}), 0U);

  VirtualDsPacket out{};
  // Corrupt magic.
  auto bad_magic = buf;
  bad_magic[0] ^= 0xFF;
  EXPECT_FALSE(
      DecodeVirtualDs(std::span<const uint8_t>{bad_magic.data(), n}, out));

  // Unsupported version.
  auto bad_ver = buf;
  bad_ver[8] = 2;
  EXPECT_FALSE(
      DecodeVirtualDs(std::span<const uint8_t>{bad_ver.data(), n}, out));

  // Unknown control flag bit.
  auto bad_flag = buf;
  bad_flag[11] = 0x80;
  EXPECT_FALSE(
      DecodeVirtualDs(std::span<const uint8_t>{bad_flag.data(), n}, out));

  // Trailing byte refused.
  ASSERT_LT(n, buf.size());
  EXPECT_FALSE(
      DecodeVirtualDs(std::span<const uint8_t>{buf.data(), n + 1}, out));

  // Truncated packet refused.
  EXPECT_FALSE(
      DecodeVirtualDs(std::span<const uint8_t>{buf.data(), n - 1}, out));
}

// REQ-DEV-05, REQ-SAFE-35: Reset-pose trailer round-trips with exact IEEE-754
// coordinates and monotonic nonce, keeps non-reset packets bit-identical, and
// fails closed on zero nonce, non-finite coordinates, or truncated/trailing
// trailer bytes.
TEST(VirtualDsWireTest, ResetPoseTrailerRoundTripsAndFailsClosed) {
  VirtualDsPacket plain{};
  plain.sequence = 10;
  plain.data.fms.flags = kDsAttached;
  std::array<uint8_t, kVirtualDsMaxBytes> plain_buf{};
  const std::size_t plain_n = EncodeVirtualDs(plain, plain_buf);
  ASSERT_GT(plain_n, kVirtualDsHeaderBytes);

  VirtualDsPacket in{};
  in.sequence = 11;
  in.control_flags = kVirtualDsControlResetPose;
  in.data.fms.flags = 0;
  in.reset_pose = {
      .nonce = 77U,
      .x_m = 14.25,
      .y_m = 6.125,
      .yaw_rad = -2.356194490192345,
  };

  std::array<uint8_t, kVirtualDsMaxBytes> buf{};
  const std::size_t n = EncodeVirtualDs(in, buf);
  ASSERT_EQ(n, plain_n + kVirtualDsResetPoseBytes);

  VirtualDsPacket out{};
  ASSERT_TRUE(DecodeVirtualDs(std::span<const uint8_t>{buf.data(), n}, out));
  EXPECT_EQ(out.sequence, 11U);
  EXPECT_EQ(out.control_flags, kVirtualDsControlResetPose);
  EXPECT_EQ(out.data.fms.flags, 0U);
  EXPECT_EQ(out.reset_pose, in.reset_pose);

  // Combined with DS state flags and joystick override.
  VirtualDsPacket combined = in;
  combined.control_flags |= kVirtualDsControlOverrideJoysticks;
  combined.data.fms.flags = kDsAttached | kAutonomous;
  combined.data.fms.alliance = Alliance::kRed;
  combined.data.fms.station = 3;
  const std::size_t cn = EncodeVirtualDs(combined, buf);
  ASSERT_GT(cn, kVirtualDsHeaderBytes + kVirtualDsResetPoseBytes);
  ASSERT_TRUE(DecodeVirtualDs(std::span<const uint8_t>{buf.data(), cn}, out));
  EXPECT_EQ(out.control_flags, combined.control_flags);
  EXPECT_EQ(out.data.fms.alliance, Alliance::kRed);
  EXPECT_EQ(out.reset_pose, combined.reset_pose);

  // Zero nonce and non-finite coordinates refused on encode.
  VirtualDsPacket bad = in;
  bad.reset_pose.nonce = 0;
  EXPECT_EQ(EncodeVirtualDs(bad, buf), 0U);

  bad = in;
  bad.reset_pose.x_m = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(EncodeVirtualDs(bad, buf), 0U);

  bad = in;
  bad.reset_pose.y_m = std::numeric_limits<double>::infinity();
  EXPECT_EQ(EncodeVirtualDs(bad, buf), 0U);

  bad = in;
  bad.reset_pose.yaw_rad = -std::numeric_limits<double>::infinity();
  EXPECT_EQ(EncodeVirtualDs(bad, buf), 0U);

  // Too-small buffer missing trailer space refused on encode.
  EXPECT_EQ(EncodeVirtualDs(in, std::span<uint8_t>{buf.data(), n - 1}), 0U);

  // Re-encode valid `in` and verify decode rejects truncation, trailing byte,
  // zero nonce, and NaN coordinate on the wire.
  ASSERT_EQ(EncodeVirtualDs(in, buf), n);
  EXPECT_FALSE(
      DecodeVirtualDs(std::span<const uint8_t>{buf.data(), n - 1}, out));
  EXPECT_FALSE(
      DecodeVirtualDs(std::span<const uint8_t>{buf.data(), plain_n}, out));
  ASSERT_LT(n, buf.size());
  EXPECT_FALSE(
      DecodeVirtualDs(std::span<const uint8_t>{buf.data(), n + 1}, out));

  auto zero_nonce = buf;
  for (std::size_t i = 0; i < 8; ++i) zero_nonce[plain_n + i] = 0;
  EXPECT_FALSE(
      DecodeVirtualDs(std::span<const uint8_t>{zero_nonce.data(), n}, out));

  auto nan_x = buf;
  for (std::size_t i = 0; i < 8; ++i) nan_x[plain_n + 8 + i] = 0xFF;
  EXPECT_FALSE(DecodeVirtualDs(std::span<const uint8_t>{nan_x.data(), n}, out));
}

}  // namespace
}  // namespace talos::driver_station
