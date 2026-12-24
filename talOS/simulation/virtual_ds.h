#pragma once

// Simulation-only IPv4 loopback (127.0.0.1) Virtual Driver Station UDP
// receiver for sim_gateway (REQ-DEV-05, REQ-SAFE-35).
//
// Receives VirtualDsPacket datagrams from `studio_bridge --sim`, enforces
// strict loopback binding, bounded per-tick draining, monotonic sequence
// checks, latched E-Stop, native-gamepad joystick priority, and a 500 ms
// dead-man fail-closed timeout to Disabled with zeroed virtual joysticks.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "talOS/driver_station/driver_station.h"
#include "talOS/driver_station/virtual_ds_wire.h"

namespace talos::simulation {

// Dead-man timeout: if Virtual-DS was active and no fresh packet arrives for
// more than 500 ms, ApplyTo fails closed to Disabled with zeroed joysticks.
inline constexpr uint64_t kVirtualDsTimeoutUs = 500'000;

// Maximum UDP datagrams drained per sim_gateway tick so a loopback flood
// cannot starve the 5 ms simulation loop.
inline constexpr std::size_t kMaxVirtualDsPacketsPerTick = 64;

// Small epsilon tolerance on normalized joystick axes (matching studio_bridge);
// axes outside [-kMaxVirtualDsAxisAbs, +kMaxVirtualDsAxisAbs] are rejected.
inline constexpr float kMaxVirtualDsAxisAbs = 1.001F;

class VirtualDsReceiver {
 public:
  VirtualDsReceiver() = default;
  ~VirtualDsReceiver();

  VirtualDsReceiver(const VirtualDsReceiver&) = delete;
  VirtualDsReceiver& operator=(const VirtualDsReceiver&) = delete;

  // Binds a non-blocking IPv4 UDP socket strictly to 127.0.0.1:`port` (port 0
  // requests an OS ephemeral port). When `port_file` is non-empty, atomically
  // writes "<bound_port>\n" via "<port_file>.tmp" + rename and unlinks it in
  // Close() / ~VirtualDsReceiver(). Returns false with `error` populated on
  // failure.
  bool Open(uint16_t port, std::string_view port_file, std::string& error);

  // Closes the UDP socket and unlinks any port file written by Open().
  void Close() noexcept;

  bool is_open() const noexcept { return fd_ >= 0; }
  uint16_t bound_port() const noexcept { return bound_port_; }
  bool active() const noexcept { return active_; }
  bool estop_latched() const noexcept { return estop_latched_; }
  uint64_t last_sequence() const noexcept { return last_sequence_; }
  uint64_t last_reset_nonce() const noexcept { return last_reset_nonce_; }

  // Consumes and returns the latest fresh reset-pose command received since
  // the previous call (deduplicated strictly by monotonic reset_pose.nonce),
  // or std::nullopt if none is pending.
  std::optional<driver_station::VirtualDsResetPose>
  TakePendingResetPose() noexcept;

  // Drains up to kMaxVirtualDsPacketsPerTick pending datagrams from the
  // loopback socket and ingests each valid packet at `now_us`. Returns the
  // number of packets accepted.
  std::size_t Poll(uint64_t now_us) noexcept;

  // Decodes and ingests one raw datagram at `now_us` (exposed for hermetic
  // unit tests). Returns true if the datagram was valid and accepted.
  bool IngestDatagram(std::span<const uint8_t> datagram,
                      uint64_t now_us) noexcept;

  // Validates and ingests one decoded VirtualDsPacket at `now_us`. Returns
  // true if accepted; malformed fields or stale sequences return false.
  bool IngestPacket(const driver_station::VirtualDsPacket& packet,
                    uint64_t now_us) noexcept;

  // Applies Virtual-DS state, dead-man timeout, E-Stop latch, and native
  // gamepad joystick arbitration onto `ds_out`:
  // - Never active or released: applies `schedule_flags`/`schedule_alliance`
  //   (when `!has_schedule && schedule_flags == 0`, defaults to Disabled
  //   `kDsAttached` while `is_open()` so interactive Virtual-DS sessions boot
  //   and release fail-closed, or Teleop Enabled when closed) and leaves
  //   `ds_out.joysticks` untouched.
  // - Active and fresh (`now_us - last_rx_us <= kVirtualDsTimeoutUs`): owns
  //   `fms.flags` (with kDsAttached and E-Stop latch), `fms.alliance`,
  //   `fms.station`, and (if kVirtualDsControlOverrideJoysticks) non-gamepad
  //   joystick ports.
  // - Active and timed out (`now_us - last_rx_us > kVirtualDsTimeoutUs`):
  //   fails closed to Disabled (kDsAttached, kEnabled cleared, preserving
  //   kEStop if latched) with all non-gamepad joysticks zeroed.
  void ApplyTo(uint64_t now_us, bool has_schedule, uint32_t schedule_flags,
               driver_station::Alliance schedule_alliance,
               uint8_t gamepad_connected_mask,
               driver_station::DriverStationData& ds_out) const noexcept;

 private:
  int fd_{-1};
  uint16_t bound_port_{0};
  std::string port_file_;
  bool wrote_port_file_{false};

  bool active_{false};
  bool have_rx_{false};
  uint64_t last_rx_us_{0};
  bool have_sequence_{false};
  uint64_t last_sequence_{0};
  bool estop_latched_{false};
  uint64_t last_reset_nonce_{0};
  std::optional<driver_station::VirtualDsResetPose> pending_reset_pose_;
  driver_station::VirtualDsPacket latest_{};
};

}  // namespace talos::simulation
