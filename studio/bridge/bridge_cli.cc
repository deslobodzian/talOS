#include <algorithm>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "sim/sim_descriptor.h"
#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "studio/bridge/asset_cache.h"
#include "studio/bridge/bridge_internal.h"
#include "studio/bridge/drive.h"
#include "studio/bridge/sim_ds.h"
#include "studio/http/bounded_file.h"
#include "studio/http/static_files.h"
#include "studio/http/uws_loopback.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/hardware/sim_rings.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"
#include "talOS/rtms/rtms.h"
#include "talOS/telemetry/dashboard_layout.h"
#include "talOS/telemetry/wire.h"

namespace studio::bridge_internal {
namespace {

namespace fs = std::filesystem;

constexpr std::size_t kMaxPositionalArgs = 4;
constexpr std::size_t kMaxNotBuiltLineBytes = 1024;
constexpr std::uint32_t kRefusalDriveSlotCount = 4;
constexpr std::uint32_t kRefusalDriveBudgetBytesPerS = 24000;

// Where to build the pages is known only to whoever made the webroot: a
// robot repository's `studio_webroot` (webroot.bzl) leaves NOT_BUILT.txt
// there naming the talOS checkout its `studio_web` reads, and its first line
// is the command; without one the answer names no directory, since this
// bridge cannot know which checkout (talOS's own, a submodule, a sibling
// `local_path_override`) the reader uses.
std::string NotBuiltCommand(const fs::path& webroot) {
  const auto read = studio::http::ReadBoundedFile(
      webroot / "NOT_BUILT.txt", kMaxManifestBytes, {.follow_symlinks = true});
  if (read.status == studio::http::BoundedFileStatus::kOk) {
    const std::string& content = read.body;
    const std::size_t nl = content.find('\n');
    std::string_view line = nl == std::string::npos
                                ? std::string_view{content}
                                : std::string_view{content}.substr(0, nl);
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    if (!line.empty() && line.size() <= kMaxNotBuiltLineBytes) {
      return std::string{line};
    }
  }
  return "build them with `bazel build //studio:web_dist` in the talOS "
         "checkout this workspace uses (talOS itself, or the one a robot "
         "repository's MODULE.bazel `talos` override names)";
}

void PrintUsage() {
  std::cerr
      << "Usage: studio_bridge "
         "[topic=/talos/telemetry] [HTTP=5800] [webroot=studio/dist]\n"
         "       [--session-id ID]     launcher session id for live "
         "registry (nonzero registers; default 0)\n"
         "       [--declared PATH]   the launcher's graph.json, served at "
         "/declared.json\n"
         "       [--manifest PATH]   the launcher's manifest.json, served at "
         "/manifest.json\n"
         "       [--sim-scene PATH]  static 3D sim scene JSON, served at "
         "/sim/scene.json\n"
         "       [--field-glb PATH]  configured field 3D GLB, served at "
         "/field.glb\n"
         "       [--robot-glb PATH]  configured robot 3D GLB, served at "
         "/robot.glb\n"
         "       [--config PATH]     reads [studio] max_clients and "
         "dashboard\n"
         "       [--refusal-file PATH]  serve a launcher phase-1 refusal on "
         "/drive\n"
         "       [--refusal-reason TEXT] fallback refusal text on /drive\n"
         "       [--idle-timeout-s S]  client idle timeout, 8 to 960 "
         "(default 16)\n"
         "       [--host ADDR]         bind address (default: every "
         "interface)\n"
         "       [--sim]               simulation mode (timeshare unless "
         "TALOS_REALTIME=1)\n"
         "       [--sim-ds-port PORT]  sim-only loopback UDP port for "
         "Virtual DS (requires --sim)\n"
         "       [--sim-ds-port-file PATH] sim-only file carrying sim_gateway "
         "UDP port (requires --sim)\n"
         "       [--allow-disabled-writes] opt-in disabled-only auto/tuning "
         "writes (REQ-SAFE-49)\n"
         "       [--config-write-root DIR] writable config root for TOML "
         "save-back\n"
         "       [--describe]          print the --describe envelope and "
         "exit\n";
}

}  // namespace

std::optional<int> MaybeHandleDescribe(int argc, char** argv) {
  // `--describe`: answer what this process is without touching shared memory,
  // sockets, or the HTTP port, so the launcher can probe this binary like any
  // other node and carry it in the declared graph. `--config`, `--sim`, and
  // `--session-id` are accepted and otherwise ignored, because the launcher
  // probes every binary with the same flags.
  bool has_describe = false;
  for (int i = 1; i < argc; ++i) {
    if (std::string_view(argv[i]) == "--describe") {
      has_describe = true;
      break;
    }
  }
  if (!has_describe) return std::nullopt;

  std::string config_path;
  bool allow_disabled_writes = false;
  for (int j = 1; j < argc; ++j) {
    const std::string_view argument = argv[j];
    static constexpr std::string_view kConfig = "--config";
    if (argument == "--allow-disabled-writes") {
      allow_disabled_writes = true;
    } else if (argument == "--sim-ds-port" ||
               argument == "--sim-ds-port-file" || argument == "--field-glb" ||
               argument == "--robot-glb" || argument == "--sim-scene") {
      // Accepted and ignored by --describe (launcher probes all binaries with
      // the same session flags).
      if (j + 1 < argc) ++j;
    } else if (argument == kConfig) {
      if (j + 1 >= argc || std::string_view(argv[j + 1]).empty()) {
        std::cerr << "studio_bridge --describe: --config requires a path\n";
        return 2;
      }
      config_path = argv[++j];
    } else if (argument.starts_with(kConfig) &&
               argument.size() > kConfig.size() &&
               argument[kConfig.size()] == '=') {
      const std::string_view value = argument.substr(kConfig.size() + 1);
      if (value.empty()) {
        std::cerr << "studio_bridge --describe: --config requires a path\n";
        return 2;
      }
      config_path = std::string(value);
    }
  }

  // The watched topic is read from [studio] topic in robot configuration.
  std::string topic{kDefaultTopic};
  if (!config_path.empty()) {
    try {
      const auto robot = talos::config::ParseRobotConfig(config_path);
      topic = robot.studio.topic;
    } catch (const std::exception& e) {
      std::cerr << "studio_bridge --describe: cannot parse " << config_path
                << " (" << e.what() << "); describing the default topic\n";
    }
  }

  talos::introspect::Description description;
  description.name = std::string{kStudioBridgeNodeName};
  description.target = "//studio/bridge:studio_bridge";
  // Every topic end names its schema and ring layout (the launcher creates
  // the segment from them): the telemetry byte topic's, as its producer
  // declares it and as the queue attaches.
  talos::introspect::naming::SourceShape source{
      talos::event::SourceKind::WATCHER, topic,
      static_cast<std::uint32_t>(talos::telemetry_wire::slot_bytes), 0};
  const talos::schema::Identity bytes = talos::schema::Bytes();
  source.schema = bytes.name;
  source.schema_hash = bytes.hash;
  source.alignment = static_cast<std::uint32_t>(kTelemetrySlotAlignmentBytes);
  source.slots = static_cast<std::uint32_t>(talos::telemetry_wire::slot_count);
  description.sources.push_back(std::move(source));

  // The game pieces (README.md "Game pieces"): optional, since only the
  // MuJoCo gateway writes them, and an observer's read, on the topic's
  // ring (talOS/hardware/sim_rings.h), as the gateway declares it. After the
  // telemetry watcher, which stays first.
  talos::introspect::naming::SourceShape pieces{
      talos::event::SourceKind::FETCHER, ::sim::topics::kPieces,
      static_cast<std::uint32_t>(sizeof(::sim::GamePieces)),
      PiecesTopic::kFlags};
  const talos::schema::Identity pieces_schema =
      talos::schema::Of<::sim::GamePieces>();
  pieces.schema = pieces_schema.name;
  pieces.schema_hash = pieces_schema.hash;
  pieces.bfbs = pieces_schema.bfbs;
  pieces.alignment = static_cast<std::uint32_t>(alignof(::sim::GamePieces));
  pieces.slots = static_cast<std::uint32_t>(talos::hardware::sim::kPiecesSlots);
  description.sources.push_back(std::move(pieces));

  if (allow_disabled_writes) {
    for (auto& extra : DisabledWritesManager::DescribedSources()) {
      description.sources.push_back(std::move(extra));
    }
  }

  std::cout << talos::introspect::DescribeToJson(description);
  return 0;
}

std::optional<BridgeCliOptions> ParseBridgeCli(int argc, char** argv) {
  // Options are lifted out before anything reads a position, so any flag can
  // be passed anywhere on the line without shifting positional arguments.
  std::vector<const char*> args;
  args.push_back(argc > 0 ? argv[0] : "studio_bridge");
  BridgeCliOptions options;
  bool bad_session_id = false;
  bool bad_option = false;
  bool bad_idle_timeout = false;

  const auto parse_nonempty = [&](std::string_view value, std::string& target) {
    if (value.empty() || value.find('\0') != std::string_view::npos) {
      bad_option = true;
    } else {
      target.assign(value);
    }
  };
  const auto parse_sim_ds_port = [&](std::string_view value) {
    std::uint16_t parsed = 0;
    if (!ParseNonZeroPort(value, parsed)) {
      bad_option = true;
    } else {
      options.sim_ds_port = parsed;
    }
  };
  const auto parse_session_id = [&](std::string_view value) {
    std::uint64_t parsed = 0;
    const auto [end, error] =
        std::from_chars(value.data(), value.data() + value.size(), parsed);
    if (error != std::errc{} || end != value.data() + value.size()) {
      bad_session_id = true;
    } else {
      options.session_id = parsed;
    }
  };
  const auto parse_idle_timeout = [&](std::string_view value) {
    unsigned parsed = 0;
    const auto [end, error] =
        std::from_chars(value.data(), value.data() + value.size(), parsed);
    if (error != std::errc{} || end != value.data() + value.size() ||
        parsed < kMinIdleTimeoutS || parsed > kMaxIdleTimeoutS) {
      bad_idle_timeout = true;
    } else {
      options.idle_timeout_s = parsed;
    }
  };
  const auto match_value_option = [&](int& i, std::string_view flag,
                                      auto&& apply) -> bool {
    const std::string_view argument = argv[i];
    if (argument == flag && i + 1 < argc) {
      apply(std::string_view{argv[++i]});
      return true;
    }
    if (argument.starts_with(flag) && argument.size() > flag.size() &&
        argument[flag.size()] == '=') {
      apply(argument.substr(flag.size() + 1));
      return true;
    }
    return false;
  };

  for (int i = 1; i < argc; ++i) {
    const std::string_view argument = argv[i];
    if (argument == "--sim") {
      options.simulation = true;
      continue;
    }
    if (argument == "--allow-disabled-writes") {
      options.allow_disabled_writes = true;
      continue;
    }
    if (match_value_option(i, "--config-write-root", [&](std::string_view val) {
          parse_nonempty(val, options.config_write_root);
        })) {
      continue;
    }
    if (match_value_option(i, "--host", [&](std::string_view value) {
          parse_nonempty(value, options.listen_host);
        })) {
      continue;
    }
    if (match_value_option(i, "--config", [&](std::string_view value) {
          parse_nonempty(value, options.config_path);
        })) {
      continue;
    }
    if (match_value_option(i, "--refusal-file", [&](std::string_view value) {
          parse_nonempty(value, options.refusal_file);
        })) {
      continue;
    }
    if (match_value_option(i, "--refusal-reason", [&](std::string_view value) {
          parse_nonempty(value, options.refusal_reason);
        })) {
      continue;
    }
    if (match_value_option(i, "--session-id", parse_session_id)) {
      continue;
    }
    if (match_value_option(i, "--idle-timeout-s", parse_idle_timeout)) {
      continue;
    }
    if (match_value_option(i, "--declared", [&](std::string_view value) {
          parse_nonempty(value, options.declared_path);
        })) {
      continue;
    }
    if (match_value_option(i, "--manifest", [&](std::string_view value) {
          parse_nonempty(value, options.manifest_path);
        })) {
      continue;
    }
    if (match_value_option(i, "--sim-scene", [&](std::string_view value) {
          parse_nonempty(value, options.sim_scene_path);
        })) {
      continue;
    }
    if (match_value_option(i, "--field-glb", [&](std::string_view value) {
          parse_nonempty(value, options.field_glb_path);
        })) {
      continue;
    }
    if (match_value_option(i, "--robot-glb", [&](std::string_view value) {
          parse_nonempty(value, options.robot_glb_path);
        })) {
      continue;
    }
    if (match_value_option(i, "--sim-ds-port", parse_sim_ds_port)) {
      continue;
    }
    if (match_value_option(i, "--sim-ds-port-file", [&](std::string_view val) {
          parse_nonempty(val, options.sim_ds_port_file);
        })) {
      continue;
    }
    args.push_back(argv[i]);
  }

  // HARD REQ-SAFE-35 INVARIANT: Virtual DS forwarding is strictly --sim only.
  if (!options.simulation &&
      (options.sim_ds_port != 0 || !options.sim_ds_port_file.empty())) {
    std::cerr << "studio_bridge: --sim-ds-port and --sim-ds-port-file require "
                 "--sim\n";
    PrintUsage();
    return std::nullopt;
  }

  const std::size_t count = args.size();
  const bool unknown_option =
      count > 1 &&
      std::any_of(args.begin() + 1, args.end(), [](const char* argument) {
        return std::string_view(argument).starts_with("--");
      });
  if (count > kMaxPositionalArgs || unknown_option || bad_idle_timeout ||
      bad_session_id || bad_option) {
    PrintUsage();
    return std::nullopt;
  }

  if (count > 1) options.topic = args[1];
  if (count > 2) options.port_arg = args[2];
  // Resolved per request, not here: a webroot that does not exist (its pages
  // never built) leaves the bridge serving its feeds and answering the pages
  // with how to build them, and pages built while it runs are served at once.
  options.webroot = fs::absolute(count > 3 ? args[3] : kDefaultWebroot);
  return options;
}

std::uint16_t ParsePort(std::string_view text) {
  std::uint16_t port = 0;
  if (!studio::http::ParsePort(text, port)) {
    throw std::runtime_error("invalid port");
  }
  return port;
}

std::string MissingPage(const fs::path& webroot, std::string_view page) {
  if (const fs::path out = studio::http::LinkedOut(webroot, page);
      !out.empty()) {
    return "Studio's pages are not served: " + (webroot / page).string() +
           " links to " + out.string() +
           ", outside the webroot, and the bridge serves only files inside "
           "the webroot's real tree. Serve a webroot that holds the pages "
           "themselves (`bazel run` and an installed bundle do; a sandboxed "
           "Bazel test's runfiles link each file out).\n";
  }
  std::error_code absent;
  const bool bundle =
      webroot.filename() == "webroot" &&
      webroot.parent_path().filename() == "studio" &&
      fs::is_regular_file(
          webroot.parent_path().parent_path() / "bundle_manifest.toml", absent);
  const std::string where = webroot.string() + " has no " + std::string(page);
  const std::string build =
      NotBuiltCommand(webroot) + ", then start the session again";
  const std::string install =
      "install a bundle built from the current checkout with "
      "`tools/deploy.sh install <bundle>`, then restart the service";
  if (bundle) {
    return "Studio's pages are missing from the installed bundle: " + where +
           ".\nOn the robot, " + install + ". In a development checkout, " +
           build + ".\n";
  }
  return "Studio's pages are not built: " + where +
         ".\nIn a development checkout, " + build + ". On a robot, " + install +
         ". studio/README.md, \"Built pages\", says where each workspace "
         "serves them from.\n";
}

void ConfigureBridge(Bridge& bridge, const BridgeCliOptions& options) {
  bridge.topic = options.topic;
  bridge.session_id = options.session_id;
  bridge.simulation = options.simulation;
  bridge.refusal_mode =
      !options.refusal_file.empty() || !options.refusal_reason.empty();
  if (!bridge.refusal_mode) {
    // Watched by segment name, not by topic. A topic like /talos/telemetry has
    // an interior slash, which POSIX does not allow in an shm name, so RTMS
    // maps it (`ShmObjectName`) before touching the OS. The bridge attaches
    // only once the segment exists: an empty ring of its own would wait for a
    // publisher that might disagree with its layout.
    bridge.segment = ShmObjectName(bridge.topic);
    try {
      bridge.wake.emplace();
    } catch (const std::exception& e) {
      std::cerr << "no wake channel (" << e.what()
                << "); reading the topic every 1 ms\n";
    }
  }
  std::optional<talos::config::RobotConfig> parsed_robot;
  if (!options.config_path.empty()) {
    try {
      parsed_robot = talos::config::ParseRobotConfig(options.config_path);
      const auto& robot = *parsed_robot;
      bridge.max_clients = robot.studio.max_clients;
      // A layout that does not parse disables only the driver dashboard
      // (/drive answers 404, nothing is reserved): Studio stays up, and the
      // telemetry node refuses the same layout by name.
      if (!robot.studio.dashboard.empty()) {
        try {
          bridge.layout =
              talos::telemetry::ParseDashboardLayout(robot.studio.dashboard);
        } catch (const std::exception& e) {
          std::cerr << "driver dashboard disabled: " << e.what() << '\n';
        }
      }
      // The nodes the config launches: the hardware bridge, then each
      // subsystem with a `node`, critical unless it says otherwise. The drive
      // summary lists them only when there is no manifest, whose roster is
      // the launcher's own; otherwise it takes only `critical` from here.
      bridge.config_roster.push_back(
          {std::string{talos::introspect::naming::kHardwareBridgeNode}, true});
      if (const auto* subsystems =
              talos::config::TomlData(robot)["subsystems"].as_table()) {
        bridge.config_roster.reserve(subsystems->size() + 1);
        for (auto&& [key, value] : *subsystems) {
          const auto* table = value.as_table();
          if (table == nullptr || !table->contains("node")) continue;
          bridge.config_roster.push_back(
              {std::string{key.str()}, (*table)["critical"].value_or(true)});
        }
      }
    } catch (const std::exception& e) {
      if (!bridge.refusal_mode) throw;
      std::cerr << "refusal mode: ignoring unparseable config "
                << options.config_path << " (" << e.what() << ")\n";
    }
  }
  bridge.assets.Start(AssetCacheConfig{
      .manifest_path = options.manifest_path,
      .field_glb_path = options.field_glb_path,
      .robot_glb_path = options.robot_glb_path,
      .max_manifest_bytes = kMaxManifestBytes,
      .max_glb_bytes = kMaxFieldGlbBytes,
  });
  if (bridge.refusal_mode) {
    bridge.drive_summary = DriveSummaryJson(BuildRefusalDriveSummary(
        ReadManifest(options.refusal_file), options.refusal_reason));
  }
  const std::uint32_t drive_slot_count =
      bridge.layout ? bridge.layout->drive_clients
                    : (bridge.refusal_mode ? kRefusalDriveSlotCount : 0u);
  const std::uint32_t drive_budget =
      bridge.layout ? bridge.layout->budget_bytes_per_s
                    : (bridge.refusal_mode ? kRefusalDriveBudgetBytesPerS : 0u);
  bridge.egress = BridgeEgress(EgressPlan::ForMode(
      options.simulation, bridge.max_clients, drive_slot_count, drive_budget));
  if (bridge.layout) {
    bridge.layout_json = talos::telemetry::DashboardLayoutJson(*bridge.layout);
    bridge.drive_mask =
        DriveMask(talos::telemetry::DriveFeedChannels(*bridge.layout));
    bridge.drive_clients = DriveSlots<Socket*>(drive_slot_count);
  } else if (bridge.refusal_mode) {
    bridge.layout_json = std::string{kRefusalDriveLayoutJson};
    bridge.drive_clients = DriveSlots<Socket*>(drive_slot_count);
  }
  bridge.disabled_writes.Configure(
      DisabledWritesOptions{
          .writes_enabled =
              !bridge.refusal_mode && options.allow_disabled_writes,
          .config_path = options.config_path,
          .config_write_root = options.config_write_root,
          .open_rtms = !bridge.refusal_mode,
      },
      parsed_robot ? &*parsed_robot : nullptr);
  bridge.sim_ds.Configure(SimDsOptions{
      .simulation = !bridge.refusal_mode && options.simulation,
      .port = options.sim_ds_port,
      .port_file = options.sim_ds_port_file,
  });
}

void ClaimRegistration(Bridge& bridge, bool simulation) {
  // Only claim a live registry row when supervised by a launcher (--session-id
  // nonzero) and not in refusal mode. Standalone and refusal runs leave the
  // host registry untouched, and a supervised run fails fast if claiming fails
  // instead of serving until the launcher kills it as heartbeat_missing
  // (REQ-OPS-30).
  if (bridge.session_id == 0 || bridge.refusal_mode) return;
  try {
    auto& registration = bridge.registration.emplace(
        talos::introspect::NodeRegistration::Identity{
            .name = std::string{kStudioBridgeNodeName},
            .target = "//studio/bridge:studio_bridge",
            .session_id = bridge.session_id,
            .flags = simulation ? talos::introspect::kFlagSimulation : 0u,
        });
    talos::event::Registration source;
    source.id = 0;
    source.kind = talos::event::SourceKind::WATCHER;
    source.name = bridge.topic;
    source.message_bytes =
        static_cast<std::uint32_t>(talos::telemetry_wire::slot_bytes);
    source.alignment = static_cast<std::uint32_t>(kTelemetrySlotAlignmentBytes);
    source.schema = talos::schema::Bytes();
    talos::event::Registration pieces;
    pieces.id = 1;
    pieces.kind = talos::event::SourceKind::FETCHER;
    pieces.name = ::sim::topics::kPieces;
    pieces.message_bytes =
        static_cast<std::uint32_t>(sizeof(::sim::GamePieces));
    pieces.alignment = static_cast<std::uint32_t>(alignof(::sim::GamePieces));
    pieces.schema = talos::schema::Of<::sim::GamePieces>();
    talos::event::Manifest manifest{source, pieces};
    std::vector<talos::introspect::EndpointAttribute> attrs{
        {::sim::topics::kPieces, PiecesTopic::kFlags}};
    bridge.disabled_writes.AppendRegistration(manifest, attrs, 2);
    registration.publish(manifest, attrs);
  } catch (const std::exception& e) {
    throw std::runtime_error(
        std::string{"studio_bridge: cannot claim node registry row: "} +
        e.what());
  }
}

}  // namespace studio::bridge_internal
