#include <App.h>
#include <sys/socket.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "studio/bridge/bridge_internal.h"
#include "studio/bridge/disabled_writes.h"
#include "studio/bridge/drive.h"
#include "studio/bridge/origin.h"
#include "studio/bridge/pieces.h"
#include "studio/bridge/sim_ds.h"
#include "studio/bridge/static_files.h"
#include "studio/bridge/telemetry.h"
#include "studio/http/bounded_file.h"
#include "studio/http/uws_loopback.h"
#include "talOS/introspection/registry.h"

namespace studio::bridge_internal {
namespace {

namespace fs = std::filesystem;

constexpr unsigned int kMaxWsPayloadBytes = 1024;
constexpr unsigned int kMaxWsBackpressureBytes = 512 * 1024;
constexpr int kHttpStatusMethodNotAllowed = 405;
constexpr int kHttpStatusContentTooLarge = 413;
constexpr int kHttpStatusNotImplemented = 501;

const char* ApiStatusLine(int status) {
  if (status == kHttpStatusNotImplemented) return "501 Not Implemented";
  return studio::http::StatusLine(status);
}

std::vector<std::pair<std::string_view, std::string_view>>
CollectSecurityHeaders(uWS::HttpRequest* req) {
  std::vector<std::pair<std::string_view, std::string_view>> headers;
  for (const auto& [key, value] : *req) {
    if (key == "host" || key == "origin" || key == "content-type") {
      headers.emplace_back(key, value);
    }
  }
  return headers;
}

void SendApiJson(uWS::HttpResponse<false>* res, int status,
                 std::string_view body, std::string_view allowed_origin = {},
                 std::string_view allow_header = {}) {
  res->writeStatus(ApiStatusLine(status));
  if (!allow_header.empty()) res->writeHeader("Allow", allow_header);
  if (!allowed_origin.empty()) {
    res->writeHeader("Access-Control-Allow-Origin", allowed_origin);
    res->writeHeader("Vary", "Origin");
  }
  res->writeHeader("Content-Type", "application/json; charset=utf-8")
      ->writeHeader("X-Content-Type-Options", "nosniff")
      ->writeHeader("Cache-Control", kLiveCacheControl)
      ->end(body);
}

// Browser Origin check on WebSocket upgrades: non-browser clients (CLI,
// studio/agent) omit Origin and stay allowed; when an Origin header is
// present, require a single valid http(s) Origin matching the request Host
// (or a loopback host) to reject cross-origin browser hijacks.
bool CheckWsOrigin(uWS::HttpResponse<false>* response,
                   uWS::HttpRequest* request) {
  std::string_view origin;
  int origin_count = 0;
  std::string_view host;
  int host_count = 0;
  for (const auto& [key, value] : *request) {
    if (key == "origin") {
      ++origin_count;
      origin = value;
    } else if (key == "host") {
      ++host_count;
      host = value;
    }
  }
  if (origin_count == 0) return true;
  if (origin_count == 1 && host_count == 1 &&
      AllowedWebSocketOrigin(origin, host)) {
    return true;
  }
  response->writeStatus("403 Forbidden")
      ->writeHeader("Content-Type", "text/plain; charset=utf-8")
      ->writeHeader("X-Content-Type-Options", "nosniff")
      ->writeHeader("Cache-Control", kLiveCacheControl)
      ->end("cross-origin WebSocket upgrade refused\n");
  return false;
}

void SetClientSendBuffer(Socket* ws, double share_bytes_per_second) {
  const int fd =
      static_cast<int>(reinterpret_cast<std::uintptr_t>(ws->getNativeHandle()));
  const int send_buffer = ClientSendBuffer::Bytes(share_bytes_per_second);
  if (fd >= 0 && ::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &send_buffer,
                              sizeof send_buffer) != 0) {
    std::cerr << "client send buffer not set: " << std::strerror(errno) << '\n';
  }
}

}  // namespace

void RegisterRoutes(uWS::App& app, Bridge& bridge,
                    const BridgeCliOptions& options,
                    const std::string& declared_json) {
  uWS::App::WebSocketBehavior<Client> behavior{};
  behavior.maxPayloadLength = kMaxWsPayloadBytes;
  behavior.maxBackpressure = kMaxWsBackpressureBytes;
  // A client that stopped answering (a laptop that dropped off the network)
  // gives up its slot within the idle timeout (kIdleTimeoutS); one that only
  // receives keeps it by answering the pings, as browsers do.
  behavior.idleTimeout = static_cast<unsigned short>(options.idle_timeout_s);
  behavior.sendPingsAutomatically = true;
  behavior.upgrade = [&bridge](auto* response, auto* request, auto* context) {
    if (!CheckWsOrigin(response, request)) return;
    if (bridge.clients.clients().size() >= bridge.max_clients) {
      ++bridge.refused;
      response->writeStatus("503 Studio client limit")
          ->writeHeader("Retry-After", "5")
          ->end("Studio client limit reached");
      return;
    }
    response->template upgrade<Client>(
        {}, request->getHeader("sec-websocket-key"), {},
        request->getHeader("sec-websocket-extensions"), context);
  };
  behavior.open = [&bridge](auto* ws) {
    ws->getUserData()->pieces = std::make_unique<PiecesFeed>();
    bridge.clients.Add(ws);
    SetClientSendBuffer(ws, bridge.client_rate());
    // The current graph at once, so the client does not open on an empty
    // system view, then the dictionary and a keyframe of the latest tick, so
    // it starts with every channel instead of waiting for the next dictionary
    // the producer schedules.
    bridge.pass_clients();
  };
  // A client held back by buffered output is offered what is due as soon as
  // its socket drains, in a pass: behind any client owed a turn before it,
  // so a client whose writes keep draining is not sent to twice in a turn.
  behavior.drain = [&bridge](auto* ws) { bridge.drained(ws); };
  behavior.close = [&bridge](auto* ws, int, std::string_view) {
    bridge.shared_reservation.Remove(ws);
    bridge.clients.Remove(ws);
  };

  // The driver dashboard's feed (README.md "Driver dashboard feed"): outside
  // max_clients, at most the layout's drive_clients, the newest evicting the
  // oldest; 404 without a layout.
  uWS::App::WebSocketBehavior<Client> drive_behavior{};
  drive_behavior.maxPayloadLength = behavior.maxPayloadLength;
  drive_behavior.maxBackpressure = behavior.maxBackpressure;
  drive_behavior.idleTimeout = behavior.idleTimeout;
  drive_behavior.sendPingsAutomatically = true;
  drive_behavior.upgrade = [&bridge](auto* response, auto* request,
                                     auto* context) {
    if (!CheckWsOrigin(response, request)) return;
    if (!bridge.layout && !bridge.refusal_mode) {
      response->writeStatus("404 Not Found")->end();
      return;
    }
    response->template upgrade<Client>(
        Client{.drive = true}, request->getHeader("sec-websocket-key"), {},
        request->getHeader("sec-websocket-extensions"), context);
  };
  drive_behavior.open = [&bridge](auto* ws) {
    if (!bridge.layout && !bridge.refusal_mode) return;
    ws->getUserData()->drive_feed.Configure(
        bridge.layout ? bridge.layout->update_hz : kRefusalDriveUpdateHz);
    // It takes the bucket of the slot it fills, so a reconnect never
    // starts from a fresh burst (studio::DriveSlots).
    if (const auto oldest = bridge.drive_clients.Admit(ws).evicted) {
      ++bridge.evicted;
      (*oldest)->end(kDriveEvictedCloseCode, kDriveEvictedReason);
    }
    SetClientSendBuffer(ws, bridge.egress.plan().drive_client_bytes_per_s);
    // The dictionary, a keyframe of the layout's channels and the summary
    // at once, the summary from the registry as it is now (the refresh
    // rebuilds it while a drive client is held).
    if (!bridge.refusal_mode) bridge.refresh_system();
    bridge.pass_clients();
  };
  drive_behavior.drain = [&bridge](auto* ws) { bridge.drained(ws); };
  drive_behavior.close = [&bridge](auto* ws, int, std::string_view) {
    bridge.drive_clients.Remove(ws);
  };

  app.ws<Client>("/telemetry", std::move(behavior));
  app.ws<Client>("/drive", std::move(drive_behavior));

  app.get("/drive/layout.json", [&bridge](auto* res, auto*) {
    if (!bridge.layout && !bridge.refusal_mode) {
      res->writeStatus("404 Not Found")->end();
      return;
    }
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(bridge.layout_json);
  });
  app.get("/drive/summary.json", [&bridge](auto* res, auto*) {
    if (!bridge.layout && !bridge.refusal_mode) {
      res->writeStatus("404 Not Found")->end();
      return;
    }
    if (!bridge.refusal_mode) bridge.refresh_drive_summary();
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(bridge.drive_summary);
  });
  app.get("/telemetry.json", [&bridge](auto* res, auto*) {
    // 503 until a dictionary and an aligned frame have both arrived: an
    // empty or half-described document would read as "the robot is doing
    // nothing", which is a different statement from "not known yet".
    if (!bridge.telemetry_state.has_dictionary ||
        !bridge.telemetry_state.has_frame) {
      res->writeStatus("503 Service Unavailable")->end();
      return;
    }
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(TelemetryJson(bridge.telemetry_state,
                            talos::introspect::monotonic_now_ns()));
  });
  app.get("/channels.json", [&bridge](auto* res, auto*) {
    if (!bridge.telemetry_state.has_dictionary) {
      res->writeStatus("503 Service Unavailable")->end();
      return;
    }
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(ChannelsJson(bridge.telemetry_state));
  });
  app.get("/system.json", [&bridge](auto* res, auto*) {
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(bridge.system_graph.json.empty()
                  ? std::string_view{"{}"}
                  : std::string_view{bridge.system_graph.json});
  });
  app.get("/declared.json", [&declared_json](auto* res, auto*) {
    // 404 rather than an empty document: "no declared graph was given" and "the
    // declared graph is empty" are different statements, and a viewer that
    // cannot tell them apart would draw a session with no nodes in it.
    if (declared_json.empty()) {
      res->writeStatus("404 Not Found")->end();
      return;
    }
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(declared_json);
  });
  app.get("/manifest.json", [&options](auto* res, auto*) {
    // Re-read on every request: the launcher atomically replaces the manifest
    // as nodes start, restart, and exit, so /manifest.json is the live view of
    // restart counts and exit status. 404 when no path was given or the file
    // is unreadable, so "no manifest" is not confused with "an empty manifest".
    const auto read =
        studio::http::ReadBoundedFile(options.manifest_path, kMaxManifestBytes);
    if (read.status == studio::http::BoundedFileStatus::kNotFound) {
      res->writeStatus(studio::http::StatusLine(404))->end();
      return;
    }
    if (read.status == studio::http::BoundedFileStatus::kTooLarge) {
      res->writeStatus(studio::http::StatusLine(413))->end();
      return;
    }
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(read.body);
  });
  app.get("/sim/scene.json", [&options](auto* res, auto*) {
    // Read-only static 3D scene exported once by the simulator (REQ-DEV-56,
    // REQ-SAFE-35). Served over HTTP only (0 B/s WebSocket budget), capped at
    // 256 KiB via ReadBoundedRegularFileWithStatus (rejects symlinks and empty
    // files with 404), and never cached by browsers.
    const BoundedFileResult read =
        options.sim_scene_path.empty()
            ? BoundedFileResult{BoundedFileStatus::kNotFound, {}, {}}
            : ReadBoundedRegularFileWithStatus(options.sim_scene_path,
                                               kMaxSimSceneBytes);
    if (read.status == BoundedFileStatus::kNotFound) {
      res->writeStatus(studio::http::StatusLine(404))
          ->writeHeader("Content-Type", "text/plain; charset=utf-8")
          ->writeHeader("X-Content-Type-Options", "nosniff")
          ->writeHeader("Cache-Control", kLiveCacheControl)
          ->end("sim scene not found\n");
      return;
    }
    if (read.status == BoundedFileStatus::kTooLarge) {
      res->writeStatus(studio::http::StatusLine(413))
          ->writeHeader("Content-Type", "text/plain; charset=utf-8")
          ->writeHeader("X-Content-Type-Options", "nosniff")
          ->writeHeader("Cache-Control", kLiveCacheControl)
          ->end("sim scene exceeds 256 KiB limit\n");
      return;
    }
    res->writeHeader("Content-Type", "application/json; charset=utf-8")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(read.body);
  });
  app.get("/field.glb", [&options](auto* res, auto* req) {
    // Configured field 3D model (REQ-DEV-42): bounded at 32 MiB, follows
    // symlinks (Bazel runfiles), verifies S_ISREG and "glTF" magic header.
    const auto headers = CollectSecurityHeaders(req);
    const std::string allowed_origin = AllowedCorsOriginForHeaders(headers);
    const FieldGlbResult read = ReadFieldGlb(options.field_glb_path);
    if (read.status == BoundedFileStatus::kNotFound) {
      res->writeStatus(studio::http::StatusLine(404));
      if (!allowed_origin.empty()) {
        res->writeHeader("Access-Control-Allow-Origin", allowed_origin);
        res->writeHeader("Vary", "Origin");
      }
      res->writeHeader("Content-Type", "text/plain; charset=utf-8")
          ->writeHeader("X-Content-Type-Options", "nosniff")
          ->writeHeader("Cache-Control", kLiveCacheControl)
          ->end("field glb not found\n");
      return;
    }
    if (read.status == BoundedFileStatus::kTooLarge) {
      res->writeStatus(studio::http::StatusLine(413));
      if (!allowed_origin.empty()) {
        res->writeHeader("Access-Control-Allow-Origin", allowed_origin);
        res->writeHeader("Vary", "Origin");
      }
      res->writeHeader("Content-Type", "text/plain; charset=utf-8")
          ->writeHeader("X-Content-Type-Options", "nosniff")
          ->writeHeader("Cache-Control", kLiveCacheControl)
          ->end("field glb exceeds 32 MiB limit\n");
      return;
    }
    if (!allowed_origin.empty()) {
      res->writeHeader("Access-Control-Allow-Origin", allowed_origin);
      res->writeHeader("Vary", "Origin");
    }
    res->writeHeader("Content-Type", "model/gltf-binary")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kRevalidateCacheControl)
        ->end(read.body);
  });

  // Disabled-only Auto Selector and Tuning API (REQ-SAFE-35, REQ-SAFE-49),
  // plus simulation-only Virtual DS status and field GLB advertisement.
  app.get("/api/capabilities", [&bridge, &options](auto* res, auto* req) {
    const std::int64_t now_ns = RtmsMonotonicNowNs();
    bridge.disabled_writes.CheckSegments(bridge.wake);
    bridge.disabled_writes.Poll(now_ns);
    const auto headers = CollectSecurityHeaders(req);
    const ApiResponse reply =
        bridge.disabled_writes.HandleGetCapabilities(now_ns);
    const bool sim_ds_enabled = bridge.simulation && bridge.sim_ds.configured();
    const bool field_glb_available = FieldGlbAvailable(options.field_glb_path);
    const std::string enriched = EnrichCapabilitiesJson(
        reply.body, bridge.simulation, sim_ds_enabled, field_glb_available);
    SendApiJson(res, reply.status, enriched,
                AllowedCorsOriginForHeaders(headers));
  });
  app.get("/api/sim/ds", [&bridge](auto* res, auto* req) {
    const auto headers = CollectSecurityHeaders(req);
    const ApiResponse reply =
        bridge.sim_ds.HandleGetSimDs(RtmsMonotonicNowNs());
    SendApiJson(res, reply.status, reply.body,
                AllowedCorsOriginForHeaders(headers));
  });
  app.get("/api/auto", [&bridge](auto* res, auto* req) {
    const std::int64_t now_ns = RtmsMonotonicNowNs();
    bridge.disabled_writes.CheckSegments(bridge.wake);
    bridge.disabled_writes.Poll(now_ns);
    const auto headers = CollectSecurityHeaders(req);
    const ApiResponse reply = bridge.disabled_writes.HandleGetAuto(now_ns);
    SendApiJson(res, reply.status, reply.body,
                AllowedCorsOriginForHeaders(headers));
  });
  app.get("/api/tuning", [&bridge](auto* res, auto* req) {
    const std::int64_t now_ns = RtmsMonotonicNowNs();
    bridge.disabled_writes.CheckSegments(bridge.wake);
    bridge.disabled_writes.Poll(now_ns);
    const auto headers = CollectSecurityHeaders(req);
    const ApiResponse reply = bridge.disabled_writes.HandleGetTuning(now_ns);
    SendApiJson(res, reply.status, reply.body,
                AllowedCorsOriginForHeaders(headers));
  });

  const auto register_write_post = [&app, &bridge](const char* route,
                                                   auto&& dispatch) {
    app.post(route, [&bridge, dispatch = std::forward<decltype(dispatch)>(
                                  dispatch)](auto* res, auto* req) {
      if (!bridge.disabled_writes.writes_enabled()) {
        SendApiJson(res, kHttpStatusMethodNotAllowed,
                    "{\"ok\":false,\"error\":\"disabled writes are not "
                    "enabled\"}",
                    {}, "GET");
        return;
      }
      const auto headers = CollectSecurityHeaders(req);
      const WriteSecurityResult sec = CheckWriteRequestHeaders(
          headers, bridge.bound_port, bridge.loopback_listen,
          /*require_json_content_type=*/true);
      if (!sec.ok) {
        SendApiJson(res, sec.status,
                    nlohmann::json{{"ok", false}, {"error", sec.error}}.dump());
        return;
      }
      struct BodyState {
        std::string body;
        bool aborted{false};
      };
      auto state = std::make_shared<BodyState>();
      const std::string allowed_origin = sec.allowed_origin;
      res->onAborted([state]() { state->aborted = true; });
      res->onData([res, &bridge, dispatch, allowed_origin, state](
                      std::string_view chunk, bool is_last) {
        if (state->aborted) return;
        if (state->body.size() + chunk.size() > kMaxWriteRequestBodyBytes) {
          state->aborted = true;
          SendApiJson(res, kHttpStatusContentTooLarge,
                      "{\"ok\":false,\"error\":\"request body exceeds 16 KiB "
                      "limit\"}",
                      allowed_origin);
          return;
        }
        state->body.append(chunk.data(), chunk.size());
        if (!is_last) return;
        const std::int64_t now_ns = RtmsMonotonicNowNs();
        bridge.disabled_writes.CheckSegments(bridge.wake);
        bridge.disabled_writes.Poll(now_ns);
        const ApiResponse reply = dispatch(state->body, now_ns);
        SendApiJson(res, reply.status, reply.body, allowed_origin);
      });
    });
  };

  register_write_post("/api/auto/select", [&bridge](std::string_view body,
                                                    std::int64_t now_ns) {
    return bridge.disabled_writes.HandlePostAutoSelect(body, now_ns);
  });
  register_write_post("/api/tuning/apply", [&bridge](std::string_view body,
                                                     std::int64_t now_ns) {
    return bridge.disabled_writes.HandlePostTuningApply(body, now_ns);
  });
  register_write_post("/api/tuning/reset", [&bridge](std::string_view body,
                                                     std::int64_t now_ns) {
    return bridge.disabled_writes.HandlePostTuningReset(body, now_ns);
  });
  register_write_post(
      "/api/tuning/patch", [&bridge](std::string_view body, std::int64_t) {
        return bridge.disabled_writes.HandlePostTuningPatch(body);
      });
  register_write_post("/api/tuning/save", [&bridge](std::string_view body,
                                                    std::int64_t now_ns) {
    return bridge.disabled_writes.HandlePostTuningSave(body, now_ns);
  });

  // Simulation-only Virtual Driver Station input endpoint (REQ-DEV-05,
  // REQ-SAFE-35): strictly 405 unless --sim + --sim-ds-port(-file) is active.
  app.post("/api/sim/ds", [&bridge](auto* res, auto* req) {
    if (!bridge.simulation || !bridge.sim_ds.configured()) {
      SendApiJson(res, kHttpStatusMethodNotAllowed,
                  "{\"ok\":false,\"error\":\"sim virtual DS is not enabled\"}",
                  {}, "GET");
      return;
    }
    const auto headers = CollectSecurityHeaders(req);
    const WriteSecurityResult sec = CheckWriteRequestHeaders(
        headers, bridge.bound_port, bridge.loopback_listen,
        /*require_json_content_type=*/true);
    if (!sec.ok) {
      SendApiJson(res, sec.status,
                  nlohmann::json{{"ok", false}, {"error", sec.error}}.dump());
      return;
    }
    struct BodyState {
      std::string body;
      bool aborted{false};
    };
    auto state = std::make_shared<BodyState>();
    const std::string allowed_origin = sec.allowed_origin;
    res->onAborted([state]() { state->aborted = true; });
    res->onData([res, &bridge, allowed_origin, state](std::string_view chunk,
                                                      bool is_last) {
      if (state->aborted) return;
      if (state->body.size() + chunk.size() > kMaxWriteRequestBodyBytes) {
        state->aborted = true;
        SendApiJson(res, kHttpStatusContentTooLarge,
                    "{\"ok\":false,\"error\":\"request body exceeds 16 KiB "
                    "limit\"}",
                    allowed_origin);
        return;
      }
      state->body.append(chunk.data(), chunk.size());
      if (!is_last) return;
      const ApiResponse reply =
          bridge.sim_ds.HandlePostSimDs(state->body, RtmsMonotonicNowNs());
      SendApiJson(res, reply.status, reply.body, allowed_origin);
    });
  });

  app.options("/api/*", [&bridge](auto* res, auto* req) {
    const bool any_post_enabled =
        bridge.disabled_writes.writes_enabled() ||
        (bridge.simulation && bridge.sim_ds.configured());
    if (!any_post_enabled) {
      res->writeStatus("405 Method Not Allowed")
          ->writeHeader("Allow", "GET")
          ->writeHeader("Content-Type", "text/plain; charset=utf-8")
          ->writeHeader("X-Content-Type-Options", "nosniff")
          ->writeHeader("Cache-Control", kLiveCacheControl)
          ->end("method not allowed\n");
      return;
    }
    const auto headers = CollectSecurityHeaders(req);
    const WriteSecurityResult sec = CheckWriteRequestHeaders(
        headers, bridge.bound_port, bridge.loopback_listen,
        /*require_json_content_type=*/false);
    if (!sec.ok) {
      SendApiJson(res, sec.status,
                  nlohmann::json{{"ok", false}, {"error", sec.error}}.dump());
      return;
    }
    res->writeStatus("204 No Content");
    if (!sec.allowed_origin.empty()) {
      res->writeHeader("Access-Control-Allow-Origin", sec.allowed_origin);
      res->writeHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
      res->writeHeader("Access-Control-Allow-Headers", "Content-Type");
      res->writeHeader("Vary", "Origin");
    }
    res->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end();
  });

  app.get("/*", [&options](auto* res, auto* req) {
    const std::string_view url = req->getUrl();
    // `/` is Studio and `/drive` the driver dashboard's page (a WebSocket
    // upgrade of /drive is the feed, above).
    const std::string_view mapped = url == "/"        ? "/index.html"
                                    : url == "/drive" ? "/drive.html"
                                                      : url;
    const StaticFileResult result = ReadStaticFile(options.webroot, mapped);
    if (result.status == 200) {
      res->writeHeader("Content-Type", result.content_type)
          ->writeHeader("X-Content-Type-Options", "nosniff")
          ->writeHeader("Cache-Control", result.cache_control)
          ->end(result.body);
      return;
    }
    if (result.status == 400) {
      res->writeStatus(studio::http::StatusLine(400))->end();
      return;
    }
    if (result.status == 413) {
      res->writeStatus(studio::http::StatusLine(413))->end();
      return;
    }
    if (mapped == "/index.html" || mapped == "/drive.html") {
      std::error_code error;
      const fs::path root = fs::weakly_canonical(options.webroot, error);
      res->writeStatus("503 Service Unavailable")
          ->writeHeader("Content-Type", "text/plain; charset=utf-8")
          ->writeHeader("Cache-Control", kLiveCacheControl)
          ->end(MissingPage(error ? options.webroot : root, mapped.substr(1)));
      return;
    }
    res->writeStatus("404 Not Found")->end();
  });
  app.any("/*", nullptr);
  app.any("/*", [](auto* res, auto*) {
    res->writeStatus("405 Method Not Allowed")
        ->writeHeader("Allow", "GET")
        ->writeHeader("Content-Type", "text/plain; charset=utf-8")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end("method not allowed\n");
  });
}

}  // namespace studio::bridge_internal
