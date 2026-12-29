#pragma once

// Simulation-only loopback Virtual Driver Station client and field GLB file
// reader for studio_bridge (REQ-DEV-05, REQ-DEV-42, REQ-SAFE-35).
//
// HARD REQ-SAFE-35 INVARIANT:
// SimDsClient opens ZERO UDP sockets and ZERO RTMS writers unless explicitly
// configured in `--sim` mode with `--sim-ds-port` or `--sim-ds-port-file`.
// When active, datagrams are encoded with `EncodeVirtualDs` ("TALOSVDS" magic,
// strictly distinct from hardware "TALOSRIO") and sent strictly to IPv4
// loopback `127.0.0.1:<port>`.

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

#include "studio/bridge/disabled_writes.h"
#include "studio/http/bounded_file.h"
#include "studio/http/scoped_fd.h"
#include "talOS/driver_station/driver_station.h"

namespace studio {

// Maximum GLB served over HTTP GET /field.glb and /robot.glb (32 MiB).
inline constexpr std::uintmax_t kMaxFieldGlbBytes = std::uintmax_t{32} << 20;
// Minimum valid binary glTF 2.0 header size ("glTF" + version + length).
inline constexpr std::size_t kMinFieldGlbBytes = 12;
// Maximum port-file size written by sim_gateway (`<port>\n`).
inline constexpr std::uintmax_t kMaxSimDsPortFileBytes = 32;

struct SimDsOptions {
  bool simulation{false};
  std::uint16_t port{0};
  std::string port_file;
  // Optional field bounds for POST /api/sim/reset_pose; when both are finite
  // and positive, x_m must lie in [0, field_length_m] and y_m in
  // [0, field_width_m].
  double field_length_m{0.0};
  double field_width_m{0.0};
};

struct FieldGlbResult {
  studio::http::BoundedFileStatus status{
      studio::http::BoundedFileStatus::kNotFound};
  std::string body;
};

// Reads a configured field `.glb` file up to `max_bytes`, following symlinks
// (required for Bazel runfiles `bazel-bin/.../*.glb`), verifying S_ISREG,
// `size >= 12 && size <= max_bytes`, and the 4-byte `"glTF"` magic header.
FieldGlbResult ReadFieldGlb(const std::filesystem::path& path,
                            std::uintmax_t max_bytes = kMaxFieldGlbBytes);

// O(1) availability check for GET /api/capabilities: follows symlinks, checks
// S_ISREG, size bounds, and reads only the 4-byte `"glTF"` magic header.
bool FieldGlbAvailable(const std::filesystem::path& path,
                       std::uintmax_t max_bytes = kMaxFieldGlbBytes);

// Programmer clients held and allowed. A browser cannot read why its
// WebSocket was refused, so a page turned away at the limit reads it here.
struct ViewerCount {
  std::size_t connected{0};
  std::size_t limit{0};
};

// Augments `DisabledWritesManager::HandleGetCapabilities` JSON with
// `"simulation"`, `"sim_ds_enabled"`, `"field_glb"`, and `"robot_glb"`.
std::string EnrichCapabilitiesJson(
    std::string_view base_capabilities_json, bool simulation,
    bool sim_ds_enabled, bool field_glb_available,
    bool robot_glb_available = false,
    std::optional<ViewerCount> viewers = std::nullopt);

// Parses a non-zero TCP/UDP port (`1..65535`) from `text` (strict digits only).
bool ParseNonZeroPort(std::string_view text, std::uint16_t& port_out) noexcept;

// Simulation-only loopback UDP Virtual Driver Station forwarder.
class SimDsClient {
 public:
  SimDsClient() = default;
  SimDsClient(const SimDsClient&) = delete;
  SimDsClient& operator=(const SimDsClient&) = delete;
  ~SimDsClient();

  // Configures the client. Opens NO socket if `!options.simulation` or if
  // neither `port` nor `port_file` is provided (REQ-SAFE-35).
  void Configure(const SimDsOptions& options);

  bool simulation() const noexcept { return simulation_; }
  bool configured() const noexcept { return configured_; }
#ifdef _WIN32
  bool has_socket() const noexcept { return sock_ != kInvalidWinSocket; }
#else
  bool has_socket() const noexcept { return sock_.valid(); }
#endif
  std::uint64_t last_sequence() const noexcept { return last_sequence_; }
  std::uint64_t last_reset_nonce() const noexcept { return reset_nonce_; }
  std::uint64_t port_file_reads() const noexcept { return port_file_reads_; }

  // Resolves the current target loopback port (serving the cached port while
  // `port_file_` metadata is unchanged, re-reading on first call, metadata
  // change, or send error) and returns `0` when unavailable.
  std::uint16_t ResolvePort() const;

  // GET /api/sim/ds status response.
  ApiResponse HandleGetSimDs(std::int64_t now_ns) const;

  // POST /api/sim/ds handler: strictly validates JSON, builds and encodes a
  // VirtualDsPacket, and forwards it over 127.0.0.1 UDP.
  ApiResponse HandlePostSimDs(std::string_view body, std::int64_t now_ns);

  // POST /api/sim/reset_pose handler (REQ-DEV-05, REQ-SAFE-35): strictly
  // simulation-only; validates finite pose bounds, refuses (409) when enabled
  // or e-stopped (via both local Virtual-DS state and optional authoritative
  // DisabledGate), and forwards a monotonic reset-pose command over 127.0.0.1.
  ApiResponse HandlePostResetPose(std::string_view body, std::int64_t now_ns,
                                  const DisabledGate* gate = nullptr);

 private:
  struct PortFileCache {
    bool valid{false};
    std::uint16_t port{0};
    std::uint64_t dev{0};
    std::uint64_t ino{0};
    std::int64_t size{0};
    std::int64_t mtime_sec{0};
    std::int64_t mtime_nsec{0};
    std::int64_t ctime_sec{0};
    std::int64_t ctime_nsec{0};
  };

  bool EnsureSocket();
  bool SendDatagram(std::uint16_t port, const std::uint8_t* data,
                    std::size_t bytes);
  bool SendWithPortRetry(std::uint16_t initial_port, const std::uint8_t* data,
                         std::size_t bytes, std::uint16_t& sent_port_out);
  bool IsVirtualDsEnabled(std::int64_t now_ns) const noexcept;

  bool simulation_{false};
  bool configured_{false};
  std::uint16_t fixed_port_{0};
  std::string port_file_;
  double field_length_m_{0.0};
  double field_width_m_{0.0};
  mutable PortFileCache port_cache_{};
  mutable std::uint64_t port_file_reads_{0};
#ifdef _WIN32
  static constexpr std::uintptr_t kInvalidWinSocket = ~std::uintptr_t{0};
  std::uintptr_t sock_{kInvalidWinSocket};
  void CloseSocket() noexcept;
#else
  studio::http::ScopedFd sock_;
#endif
  talos::driver_station::ModeTracker mode_tracker_;
  std::uint64_t sequence_{0};
  std::uint64_t last_sequence_{0};
  std::uint64_t reset_nonce_{0};
  bool has_sent_{false};
  std::int64_t last_sent_ns_{0};
  bool last_ds_enabled_{false};
  bool estop_latched_{false};
};

}  // namespace studio
