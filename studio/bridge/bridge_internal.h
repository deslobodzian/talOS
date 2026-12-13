#pragma once

/*
 * Package-private state and module interfaces for studio_bridge:
 * shared across main.cc, bridge_cli.cc, bridge_runtime.cc, and
 * bridge_routes.cc (srcs-only in studio/bridge/BUILD.bazel).
 */

#include <App.h>
#include <sys/types.h>
#include <unistd.h>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "studio/bridge/disabled_writes.h"
#include "studio/bridge/drive.h"
#include "studio/bridge/pieces.h"
#include "studio/bridge/sim_ds.h"
#include "studio/bridge/system.h"
#include "studio/bridge/telemetry.h"
#include "studio/http/bounded_file.h"
#include "studio/http/scoped_fd.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"
#include "talOS/rtms/rtms.h"
#include "talOS/rtms/wake.h"
#include "talOS/telemetry/dashboard_layout.h"
#include "talOS/telemetry/wire.h"

namespace studio::bridge_internal {

// The manifest is read synchronously on the loop thread that also polls RTMS,
// so it is capped at Studio's own MAX_MANIFEST_BYTES
// (studio/src/data/manifest.ts), which rejects anything larger anyway.
inline constexpr std::uintmax_t kMaxManifestBytes = std::uintmax_t{1024} * 1024;
// Static 3D simulation scene JSON cap (REQ-DEV-56): 256 KiB.
inline constexpr std::uintmax_t kMaxSimSceneBytes = std::uintmax_t{256} * 1024;

// uWebSockets' idle timeout bounds, in seconds (docs/DATA_FLOW.md).
inline constexpr unsigned kIdleTimeoutS = 16;
inline constexpr unsigned kMinIdleTimeoutS = 8;
inline constexpr unsigned kMaxIdleTimeoutS = 960;

inline constexpr int kDefaultHttpPort = 5800;
inline constexpr std::uint32_t kRefusalDriveUpdateHz = 5;
inline constexpr std::size_t kTelemetrySlotAlignmentBytes = 8;
inline constexpr std::string_view kDefaultTopic = "/talos/telemetry";
inline constexpr std::string_view kDefaultWebroot = "studio/dist";

struct Client {
  // A programmer client's own bucket. A drive client is charged to its
  // slot's (studio::DriveSlots::Budget), which outlives the connection.
  EgressBudget budget;
  // A driver dashboard client (/drive), sent drive_feed; otherwise a
  // programmer client (/telemetry), sent feeds.
  bool drive = false;
  // What this client has been sent of the graph and the telemetry; its
  // updates carry only what changed.
  ClientFeeds feeds;
  DriveFeed drive_feed;
  // What this programmer client has been sent of the game pieces; a drive
  // client, which is sent none, holds none.
  std::unique_ptr<PiecesFeed> pieces;
};

using Socket = uWS::WebSocket<false, true, Client>;
using ScopedFd = studio::http::ScopedFd;

struct BridgeCliOptions {
  std::string topic{kDefaultTopic};
  std::string port_arg;
  std::filesystem::path webroot;
  std::string declared_path;
  std::string manifest_path;
  std::string sim_scene_path;
  std::string field_glb_path;
  std::string robot_glb_path;
  std::string config_path;
  std::string refusal_file;
  std::string refusal_reason;
  std::string listen_host;
  std::uint64_t session_id = 0;
  unsigned idle_timeout_s = kIdleTimeoutS;
  bool simulation = false;
  std::uint16_t sim_ds_port = 0;
  std::string sim_ds_port_file;
  bool allow_disabled_writes = false;
  std::string config_write_root;
};

// The MuJoCo gateway's game pieces (README.md "Game pieces"): an optional
// observer read of /sim/telemetry/pieces, latest only.
struct PiecesTopic {
  static constexpr std::uint32_t kFlags =
      talos::introspect::naming::kSourceFlagOptional |
      talos::introspect::naming::kSourceFlagObserver;

  std::string segment = ShmObjectName(::sim::topics::kPieces);
  std::optional<RTMSQueue> queue;
  std::size_t reader = 0;
  std::uint64_t segment_id = 0;
  std::string attach_error;
  std::vector<std::byte> frame =
      std::vector<std::byte>(sizeof(::sim::GamePieces));
  PiecesState state;
  std::uint64_t events = 0, dropped = 0;

  PiecesTopic() = default;
  PiecesTopic(const PiecesTopic&) = delete;
  PiecesTopic& operator=(const PiecesTopic&) = delete;
  ~PiecesTopic();

  void detach();
  void attach(std::uint64_t id, const std::optional<talos::WakeReceiver>& wake);
  void check(const std::optional<talos::WakeReceiver>& wake);
  void read();
};

struct Bridge {
  static constexpr std::size_t kDefaultMaxClients = 4;
  static constexpr std::int64_t kWaitingCheckNs = 100'000'000;
  static constexpr std::int64_t kAttachedCheckNs = 1'000'000'000;

  struct RegistryIdentity {
    dev_t dev{0};
    ino_t ino{0};
    bool valid() const { return dev != 0 || ino != 0; }
    bool operator==(const RegistryIdentity&) const = default;
  };

  std::string topic;
  std::string segment;
  std::optional<RTMSQueue> queue;
  std::size_t reader = 0;
  std::uint64_t segment_id = 0;
  bool announced_wait = false;
  std::optional<talos::WakeReceiver> wake;
  bool backlog = false;
  WakeSchedule schedule;
  PiecesTopic pieces;
  DisabledWritesManager disabled_writes;
  SimDsClient sim_ds;
  std::uint16_t bound_port = 0;
  bool loopback_listen = false;
  std::string attach_error;
  ClientRotation<Socket*> clients;
  SharedReservation<Socket*> shared_reservation;
  us_listen_socket_t* listener = nullptr;
  std::uint64_t invalid = 0, ws_drops = 0, forwarded = 0;
  std::uint64_t lapped = 0;
  std::uint64_t held = 0;
  std::vector<std::byte> frame =
      std::vector<std::byte>(talos::telemetry_wire::slot_bytes);
  std::size_t max_clients = kDefaultMaxClients;
  std::uint64_t refused = 0, egress_bytes = 0;
  BridgeEgress egress;
  std::optional<talos::telemetry::DashboardLayout> layout;
  std::string layout_json;
  DriveMask drive_mask;
  DriveSlots<Socket*> drive_clients;
  std::vector<DriveRosterEntry> config_roster;
  std::string manifest_path;
  std::vector<talos::introspect::NodeSnapshot> registry_nodes;
  bool registry_read = false;
  bool refusal_mode = false;
  bool simulation = false;
  std::string drive_summary;
  std::uint64_t evicted = 0;
  std::uint64_t wakes = 0, publication_wakes = 0, deadline_wakes = 0;
  std::uint64_t session_id = 0;
  std::uint64_t loop_passes = 0;
  std::optional<talos::introspect::NodeRegistration> registration;
  TelemetryState telemetry_state;
  std::string registry_segment =
      ShmObjectName(talos::introspect::kRegistryPath);
  std::optional<talos::introspect::RegistryReader> registry;
  std::optional<RegistryIdentity> registry_identity;
  SystemGraphDocument system_graph;
  bool system_json_oversized = false;
  std::int64_t started_wall_ns = talos::introspect::wall_now_ns();

  Bridge() = default;
  Bridge(const Bridge&) = delete;
  Bridge& operator=(const Bridge&) = delete;
  ~Bridge();

  void report_registration();
  void detach();
  bool attach(std::uint64_t id);
  void check_segment();
  void watch(std::int64_t now_ns);
  double client_rate() const;
  bool affordable(Socket* client, std::size_t framed_bytes, std::int64_t now,
                  ClientFeeds::Feed feed = ClientFeeds::Feed::kGraph,
                  std::size_t own_room = 0);
  EgressBudget* budget_of(Socket* client);
  bool send_now(Socket* client, std::string_view bytes, uWS::OpCode opcode);
  bool pump(Socket* client, std::int64_t now_ns);
  void pass_clients();
  void drained(Socket* client);
  void refresh_drive_summary();
  void sync_registry();
  void refresh_system();
  talos::introspect::NodeSnapshot self() const;
  void read_queue();
  void service(std::int64_t now_ns);
  std::int64_t next_wake_ns(std::int64_t now_ns) const;
};

// OS, shared-memory, and bounded-file utilities (bridge_runtime.cc).
bool LoopbackPortHeld(int port);
int OpenShmReadOnly(const std::string& segment);
std::string ReadManifest(const std::string& path);
std::optional<std::uint64_t> SegmentId(const std::string& segment);

// CLI, --describe, config, registration, and missing-page diagnostics
// (bridge_cli.cc).
std::optional<int> MaybeHandleDescribe(int argc, char** argv);
std::optional<BridgeCliOptions> ParseBridgeCli(int argc, char** argv);
std::uint16_t ParsePort(std::string_view text);
std::string MissingPage(const std::filesystem::path& webroot,
                        std::string_view page);
void ConfigureBridge(Bridge& bridge, const BridgeCliOptions& options);
void ClaimRegistration(Bridge& bridge, bool simulation);

// HTTP and WebSocket route wiring (bridge_routes.cc).
void RegisterRoutes(uWS::App& app, Bridge& bridge,
                    const BridgeCliOptions& options,
                    const std::string& declared_json);

}  // namespace studio::bridge_internal
