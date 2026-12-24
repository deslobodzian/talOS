#pragma once

// Simulation-only loopback Virtual Driver Station datagram codec
// (studio_bridge --sim -> sim_gateway). Uses a magic strictly distinct from
// hardware FrameHeader::kFrameMagic ("TALOSRIO") so a packet can never be
// mistaken for a hardware command or RoboRIO frame (REQ-DEV-05, REQ-SAFE-35).

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>

#include "talOS/driver_station/driver_station.h"
#include "talOS/driver_station/little_endian.h"

namespace talos::driver_station {

// ASCII "TALOSVDS" little-endian; strictly distinct from protocol::kFrameMagic.
inline constexpr uint64_t kVirtualDsMagic = 0x534456534F4C4154ULL;
inline constexpr uint16_t kVirtualDsVersion = 1;
inline constexpr std::size_t kVirtualDsHeaderBytes = 24;
// Optional simulation-only chassis reset-pose trailer appended immediately
// after the DriverStationData payload iff kVirtualDsControlResetPose is set:
// uint64_t nonce + 3 x IEEE-754 binary64 (x_m, y_m, yaw_rad).
inline constexpr std::size_t kVirtualDsResetPoseBytes = 32;
inline constexpr std::size_t kVirtualDsMaxBytes =
    kVirtualDsHeaderBytes + kMaxEncodedSize + kVirtualDsResetPoseBytes;

static_assert(kVirtualDsHeaderBytes == 24);
static_assert(kVirtualDsResetPoseBytes == 32);
static_assert(kVirtualDsMaxBytes == kVirtualDsHeaderBytes + kMaxEncodedSize +
                                        kVirtualDsResetPoseBytes);

// Control flags carried in VirtualDsPacket::control_flags.
inline constexpr uint16_t kVirtualDsControlRelease = 1U << 0;
inline constexpr uint16_t kVirtualDsControlClearEStop = 1U << 1;
inline constexpr uint16_t kVirtualDsControlOverrideJoysticks = 1U << 2;
inline constexpr uint16_t kVirtualDsControlResetPose = 1U << 3;
inline constexpr uint16_t kVirtualDsControlMask =
    kVirtualDsControlRelease | kVirtualDsControlClearEStop |
    kVirtualDsControlOverrideJoysticks | kVirtualDsControlResetPose;

struct VirtualDsResetPose {
  // Strictly monotonic non-zero command identifier so duplicate UDP heartbeats
  // never re-teleport the simulated chassis.
  uint64_t nonce{};
  double x_m{};
  double y_m{};
  double yaw_rad{};

  bool operator==(const VirtualDsResetPose&) const = default;
};

struct VirtualDsPacket {
  uint64_t sequence{};
  uint16_t control_flags{};
  DriverStationData data{};
  VirtualDsResetPose reset_pose{};
};

// Encodes `packet` into `out` (which must hold at least `kVirtualDsMaxBytes`
// or the packet's encoded size). Returns encoded byte count, or 0 on overflow,
// unknown control flags, or invalid reset-pose command.
inline std::size_t EncodeVirtualDs(const VirtualDsPacket& packet,
                                   std::span<uint8_t> out) noexcept {
  if ((packet.control_flags & ~kVirtualDsControlMask) != 0) return 0;
  const bool has_reset_pose =
      (packet.control_flags & kVirtualDsControlResetPose) != 0;
  if (has_reset_pose &&
      (packet.reset_pose.nonce == 0 || !std::isfinite(packet.reset_pose.x_m) ||
       !std::isfinite(packet.reset_pose.y_m) ||
       !std::isfinite(packet.reset_pose.yaw_rad))) {
    return 0;
  }
  const std::size_t trailer_bytes =
      has_reset_pose ? kVirtualDsResetPoseBytes : 0;
  if (out.size() < kVirtualDsHeaderBytes + trailer_bytes) return 0;
  const std::size_t payload_bytes =
      Encode(packet.data,
             out.subspan(kVirtualDsHeaderBytes,
                         out.size() - kVirtualDsHeaderBytes - trailer_bytes));
  if (payload_bytes == 0 || payload_bytes > kMaxEncodedSize) return 0;

  LittleEndianWriter w{out.first(kVirtualDsHeaderBytes)};
  w.Int(kVirtualDsMagic, 8);
  w.Int(kVirtualDsVersion, 2);
  w.Int(packet.control_flags, 2);
  w.Int(static_cast<uint32_t>(payload_bytes), 4);
  w.Int(packet.sequence, 8);
  if (!w.ok || w.pos != kVirtualDsHeaderBytes) return 0;

  if (has_reset_pose) {
    LittleEndianWriter tw{out.subspan(kVirtualDsHeaderBytes + payload_bytes,
                                      kVirtualDsResetPoseBytes)};
    tw.Int(packet.reset_pose.nonce, 8);
    tw.Int(std::bit_cast<uint64_t>(packet.reset_pose.x_m), 8);
    tw.Int(std::bit_cast<uint64_t>(packet.reset_pose.y_m), 8);
    tw.Int(std::bit_cast<uint64_t>(packet.reset_pose.yaw_rad), 8);
    if (!tw.ok || tw.pos != kVirtualDsResetPoseBytes) return 0;
  }
  return kVirtualDsHeaderBytes + payload_bytes + trailer_bytes;
}

// Decodes a VirtualDsPacket from `in`. Returns false on bad magic, unsupported
// version, unknown control flags, truncated/trailing bytes, invalid inner
// DriverStationData payload, or invalid reset-pose trailer.
inline bool DecodeVirtualDs(std::span<const uint8_t> in,
                            VirtualDsPacket& out) noexcept {
  if (in.size() < kVirtualDsHeaderBytes || in.size() > kVirtualDsMaxBytes) {
    return false;
  }
  LittleEndianReader r{in.first(kVirtualDsHeaderBytes)};
  const uint64_t magic = r.Int(8);
  const uint16_t version = static_cast<uint16_t>(r.Int(2));
  const uint16_t control_flags = static_cast<uint16_t>(r.Int(2));
  const uint32_t payload_bytes = static_cast<uint32_t>(r.Int(4));
  const uint64_t sequence = r.Int(8);
  if (!r.Done()) return false;
  if (magic != kVirtualDsMagic || version != kVirtualDsVersion) return false;
  if ((control_flags & ~kVirtualDsControlMask) != 0) return false;
  if (payload_bytes == 0 || payload_bytes > kMaxEncodedSize) return false;
  const bool has_reset_pose = (control_flags & kVirtualDsControlResetPose) != 0;
  const std::size_t trailer_bytes =
      has_reset_pose ? kVirtualDsResetPoseBytes : 0;
  if (in.size() != kVirtualDsHeaderBytes + payload_bytes + trailer_bytes) {
    return false;
  }

  VirtualDsPacket decoded{};
  decoded.sequence = sequence;
  decoded.control_flags = control_flags;
  if (!Decode(in.subspan(kVirtualDsHeaderBytes, payload_bytes), decoded.data)) {
    return false;
  }
  if (has_reset_pose) {
    LittleEndianReader tr{in.subspan(kVirtualDsHeaderBytes + payload_bytes,
                                     kVirtualDsResetPoseBytes)};
    decoded.reset_pose.nonce = tr.Int(8);
    decoded.reset_pose.x_m = std::bit_cast<double>(tr.Int(8));
    decoded.reset_pose.y_m = std::bit_cast<double>(tr.Int(8));
    decoded.reset_pose.yaw_rad = std::bit_cast<double>(tr.Int(8));
    if (!tr.Done()) return false;
    if (decoded.reset_pose.nonce == 0 ||
        !std::isfinite(decoded.reset_pose.x_m) ||
        !std::isfinite(decoded.reset_pose.y_m) ||
        !std::isfinite(decoded.reset_pose.yaw_rad)) {
      return false;
    }
  }
  out = decoded;
  return true;
}

}  // namespace talos::driver_station
