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

}  // namespace
}  // namespace talos::driver_station
