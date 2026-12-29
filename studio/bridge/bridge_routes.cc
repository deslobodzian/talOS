#include <App.h>
#ifndef _WIN32
#include <sys/socket.h>
#endif

#include <atomic>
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

#include "studio/bridge/asset_cache.h"
#include "studio/bridge/bridge_internal.h"
#include "studio/bridge/disabled_writes.h"
#include "studio/bridge/drive.h"
#include "studio/bridge/origin.h"
#include "studio/bridge/pieces.h"
#include "studio/bridge/sim_ds.h"
#include "studio/bridge/telemetry.h"
#include "studio/http/bounded_file.h"
#include "studio/http/static_files.h"
#include "studio/http/uws_loopback.h"
#include "talOS/introspection/registry.h"

namespace studio::bridge_internal {
namespace {

namespace fs = std::filesystem;

constexpr unsigned int kMaxWsPayloadBytes = 1024;
constexpr unsigned int kMaxWsBackpressureBytes = 512 * 1024;
constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusBadRequest = 400;
constexpr int kHttpStatusForbidden = 403;
constexpr int kHttpStatusNotFound = 404;
constexpr int kHttpStatusMethodNotAllowed = 405;
constexpr int kHttpStatusContentTooLarge = 413;
constexpr int kHttpStatusNotImplemented = 501;
constexpr int kHttpStatusServiceUnavailable = 503;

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

void SendResponse(
    uWS::HttpResponse<false>* res, int status, std::string_view content_type,
    std::string_view body,
    std::string_view cache_control = studio::http::kLiveCacheControl,
    std::string_view allowed_origin = {}, std::string_view allow_header = {}) {
  res->writeStatus(ApiStatusLine(status));
  if (!allow_header.empty()) res->writeHeader("Allow", allow_header);
  if (!allowed_origin.empty()) {
    res->writeHeader("Access-Control-Allow-Origin", allowed_origin);
    res->writeHeader("Vary", "Origin");
  }
  res->writeHeader("Content-Type", content_type)
      ->writeHeader("X-Content-Type-Options", "nosniff")
      ->writeHeader("Cache-Control", cache_control)
      ->end(body);
}

void SendApiJson(uWS::HttpResponse<false>* res, int status,
                 std::string_view body, std::string_view allowed_origin = {},
                 std::string_view allow_header = {}) {
  SendResponse(res, status, "application/json; charset=utf-8", body,
               studio::http::kLiveCacheControl, allowed_origin, allow_header);
}

void SendLiveJson(uWS::HttpResponse<false>* res, std::string_view body) {
  SendResponse(res, kHttpStatusOk, "application/json", body);
}

void SendMethodNotAllowed(uWS::HttpResponse<false>* res) {
  SendResponse(res, kHttpStatusMethodNotAllowed, "text/plain; charset=utf-8",
               "method not allowed\n", studio::http::kLiveCacheControl, {},
               "GET");
}

void SendManifestSnapshot(uWS::HttpResponse<false>* res,
                          const AssetSnapshot& snapshot) {
  if (snapshot.status == studio::http::BoundedFileStatus::kNotFound) {
    res->writeStatus(studio::http::StatusLine(kHttpStatusNotFound))->end();
    return;
  }
  if (snapshot.status == studio::http::BoundedFileStatus::kTooLarge) {
    res->writeStatus(studio::http::StatusLine(kHttpStatusContentTooLarge))
        ->end();
    return;
  }
  SendLiveJson(res, snapshot.view());
}

void ServeCachedGlb(uWS::HttpResponse<false>* res, uWS::HttpRequest* req,
                    const AssetSnapshot& snapshot, std::string_view label) {
  // Configured 3D GLB model (REQ-DEV-42, REQ-DEV-56): preloaded and refreshed
  // off-loop by BridgeAssetCache (bounded at 32 MiB, follows symlinks,
  // verifies S_ISREG and "glTF" magic).
  const auto headers = CollectSecurityHeaders(req);
  const std::string allowed_origin = AllowedCorsOriginForHeaders(headers);
  if (snapshot.status == studio::http::BoundedFileStatus::kNotFound) {
    SendResponse(res, kHttpStatusNotFound, "text/plain; charset=utf-8",
                 std::string{label} + " glb not found\n",
                 studio::http::kLiveCacheControl, allowed_origin);
    return;
  }
  if (snapshot.status == studio::http::BoundedFileStatus::kTooLarge) {
    SendResponse(res, kHttpStatusContentTooLarge, "text/plain; charset=utf-8",
                 std::string{label} + " glb exceeds 32 MiB limit\n",
                 studio::http::kLiveCacheControl, allowed_origin);
    return;
  }
  SendResponse(res, kHttpStatusOk, "model/gltf-binary", snapshot.view(),
               studio::http::kRevalidateCacheControl, allowed_origin);
}

// Browser Origin check on WebSocket upgrades: non-browser clients (CLI,
// studio/agent) omit Origin and stay allowed; when an Origin header is
// present, require a single valid http(s) Origin matching the validated request
// Host (or a loopback host) under the bridge's bound port and listen policy to
// block cross-origin browser hijacks and DNS rebinding.
bool CheckWsOrigin(uWS::HttpResponse<false>* response,
                   uWS::HttpRequest* request, const Bridge& bridge) {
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
      AllowedWebSocketRequest(origin, host,
                              WebSocketOriginPolicy{
                                  .bound_port = bridge.bound_port,
                                  .loopback_only = bridge.loopback_listen,
                                  .listen_host = bridge.listen_host,
                              })) {
    return true;
  }
  SendResponse(response, kHttpStatusForbidden, "text/plain; charset=utf-8",
               "cross-origin WebSocket upgrade refused\n");
  return false;
}

void SetClientSendBuffer(Socket* ws, double share_bytes_per_second) {
  const int send_buffer = ClientSendBuffer::Bytes(share_bytes_per_second);
#ifdef _WIN32
  const auto fd = reinterpret_cast<SOCKET>(ws->getNativeHandle());
  if (fd != INVALID_SOCKET &&
      ::setsockopt(fd, SOL_SOCKET, SO_SNDBUF,
                   reinterpret_cast<const char*>(&send_buffer),
                   sizeof send_buffer) != 0) {
    std::cerr << "client send buffer not set: WSA error "
              << ::WSAGetLastError() << '\n';
  }
#else
  const int fd =
      static_cast<int>(reinterpret_cast<std::uintptr_t>(ws->getNativeHandle()));
  if (fd >= 0 && ::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &send_buffer,
                              sizeof send_buffer) != 0) {
    std::cerr << "client send buffer not set: " << std::strerror(errno) << '\n';
  }
#endif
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
    if (!CheckWsOrigin(response, request, bridge)) return;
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
    if (!CheckWsOrigin(response, request, bridge)) return;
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
      res->writeStatus(studio::http::StatusLine(kHttpStatusNotFound))->end();
      return;
    }
    SendLiveJson(res, bridge.layout_json);
  });
  app.get("/drive/summary.json", [&bridge](auto* res, auto*) {
    if (!bridge.layout && !bridge.refusal_mode) {
      res->writeStatus(studio::http::StatusLine(kHttpStatusNotFound))->end();
      return;
    }
    if (!bridge.refusal_mode) bridge.refresh_drive_summary();
    SendLiveJson(res, bridge.drive_summary);
  });
  app.get("/telemetry.json", [&bridge](auto* res, auto*) {
    // 503 until a dictionary and an aligned frame have both arrived: an
    // empty or half-described document would read as "the robot is doing
    // nothing", which is a different statement from "not known yet".
    if (!bridge.telemetry_state.has_dictionary ||
        !bridge.telemetry_state.has_frame) {
      res->writeStatus(studio::http::StatusLine(kHttpStatusServiceUnavailable))
          ->end();
      return;
    }
    SendLiveJson(res, TelemetryJson(bridge.telemetry_state,
                                    talos::introspect::monotonic_now_ns()));
  });
  app.get("/channels.json", [&bridge](auto* res, auto*) {
    if (!bridge.telemetry_state.has_dictionary) {
      res->writeStatus(studio::http::StatusLine(kHttpStatusServiceUnavailable))
          ->end();
      return;
    }
    SendLiveJson(res, ChannelsJson(bridge.telemetry_state));
  });
  app.get("/system.json", [&bridge](auto* res, auto*) {
    SendLiveJson(res, bridge.system_graph.json.empty()
                          ? std::string_view{"{}"}
                          : std::string_view{bridge.system_graph.json});
  });
  app.get("/declared.json", [&declared_json](auto* res, auto*) {
    // 404 rather than an empty document: "no declared graph was given" and "the
    // declared graph is empty" are different statements, and a viewer that
    // cannot tell them apart would draw a session with no nodes in it.
    if (declared_json.empty()) {
      res->writeStatus(studio::http::StatusLine(kHttpStatusNotFound))->end();
      return;
    }
    SendLiveJson(res, declared_json);
  });
  app.get("/manifest.json", [&bridge](auto* res, auto*) {
    // Offload the bounded manifest reload onto BridgeAssetCache's helper thread
    // so /manifest.json stays live across launcher replacements without
    // blocking RTMS telemetry polling on the uWS event loop.
    if (!bridge.assets.HasManifestPath()) {
      res->writeStatus(studio::http::StatusLine(kHttpStatusNotFound))->end();
      return;
    }
    auto aborted = std::make_shared<std::atomic<bool>>(false);
    res->onAborted(
        [aborted]() { aborted->store(true, std::memory_order_release); });
    uWS::Loop* loop = uWS::Loop::get();
    const bool queued = bridge.assets.RequestManifestRefresh(
        [loop, res, aborted](AssetSnapshot snapshot) {
          loop->defer([res, aborted, snapshot = std::move(snapshot)]() {
            if (aborted->load(std::memory_order_acquire)) return;
            SendManifestSnapshot(res, snapshot);
          });
        });
    if (!queued) {
      SendManifestSnapshot(res, bridge.assets.ManifestSnapshot());
    }
  });
  app.get("/sim/scene.json", [&options](auto* res, auto*) {
    // Read-only static 3D scene exported once by the simulator (REQ-DEV-56,
    // REQ-SAFE-35). Served over HTTP only (0 B/s WebSocket budget), capped at
    // 256 KiB via ReadBoundedRegularFileWithStatus (rejects symlinks and empty
    // files with 404), and never cached by browsers.
    const studio::http::BoundedFileResult read =
        options.sim_scene_path.empty()
            ? studio::http::
                  BoundedFileResult{studio::http::BoundedFileStatus::kNotFound,
                                    {},
                                    {}}
            : studio::http::ReadBoundedRegularFileWithStatus(
                  options.sim_scene_path, kMaxSimSceneBytes);
    if (read.status == studio::http::BoundedFileStatus::kNotFound) {
      SendResponse(res, kHttpStatusNotFound, "text/plain; charset=utf-8",
                   "sim scene not found\n");
      return;
    }
    if (read.status == studio::http::BoundedFileStatus::kTooLarge) {
      SendResponse(res, kHttpStatusContentTooLarge, "text/plain; charset=utf-8",
                   "sim scene exceeds 256 KiB limit\n");
      return;
    }
    SendApiJson(res, kHttpStatusOk, read.body);
  });
  app.get("/field.glb", [&bridge](auto* res, auto* req) {
    ServeCachedGlb(res, req, bridge.assets.FieldGlbSnapshot(), "field");
  });
  app.get("/robot.glb", [&bridge](auto* res, auto* req) {
    ServeCachedGlb(res, req, bridge.assets.RobotGlbSnapshot(), "robot");
  });

  // Disabled-only Auto Selector and Tuning API (REQ-SAFE-35, REQ-SAFE-49),
  // plus simulation-only Virtual DS status and field/robot GLB advertisement.
  app.get("/api/capabilities", [&bridge](auto* res, auto* req) {
    const std::int64_t now_ns = RtmsMonotonicNowNs();
    bridge.disabled_writes.CheckSegments(bridge.wake);
    bridge.disabled_writes.Poll(now_ns);
    const auto headers = CollectSecurityHeaders(req);
    const ApiResponse reply =
        bridge.disabled_writes.HandleGetCapabilities(now_ns);
    const bool sim_ds_enabled = bridge.simulation && bridge.sim_ds.configured();
    const bool field_glb_available = bridge.assets.FieldGlbAvailable();
    const bool robot_glb_available = bridge.assets.RobotGlbAvailable();
    const std::string enriched = EnrichCapabilitiesJson(
        reply.body, bridge.simulation, sim_ds_enabled, field_glb_available,
        robot_glb_available,
        ViewerCount{bridge.clients.clients().size(), bridge.max_clients});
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
      const std::string allowed_origin = sec.allowed_origin;
      studio::http::ReadUwsBodyBounded(
          res, kMaxWriteRequestBodyBytes,
          [res, &bridge, dispatch, allowed_origin](const std::string& body) {
            const std::int64_t now_ns = RtmsMonotonicNowNs();
            bridge.disabled_writes.CheckSegments(bridge.wake);
            bridge.disabled_writes.Poll(now_ns);
            const ApiResponse reply = dispatch(body, now_ns);
            SendApiJson(res, reply.status, reply.body, allowed_origin);
          },
          [res, allowed_origin]() {
            SendApiJson(res, kHttpStatusContentTooLarge,
                        "{\"ok\":false,\"error\":\"request body exceeds 16 KiB "
                        "limit\"}",
                        allowed_origin);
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
  app.post("/api/tuning/save", [&bridge](auto* res, auto* req) {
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
    const std::string allowed_origin = sec.allowed_origin;
    studio::http::ReadUwsBodyBounded(
        res, kMaxWriteRequestBodyBytes,
        [res, &bridge, allowed_origin](const std::string& body) {
          const std::int64_t now_ns = RtmsMonotonicNowNs();
          bridge.disabled_writes.CheckSegments(bridge.wake);
          bridge.disabled_writes.Poll(now_ns);
          auto aborted = std::make_shared<std::atomic<bool>>(false);
          res->onAborted(
              [aborted]() { aborted->store(true, std::memory_order_release); });
          uWS::Loop* loop = uWS::Loop::get();
          const auto alive = bridge.disabled_writes.alive_token();
          const std::optional<ApiResponse> immediate =
              bridge.disabled_writes.StartPostTuningSave(
                  body, now_ns,
                  [loop, res, aborted, alive, allowed_origin, &bridge](
                      DisabledWritesManager::TuningSaveOutcome outcome,
                      std::uint64_t generation) {
                    loop->defer([res, aborted, alive, allowed_origin, &bridge,
                                 outcome = std::move(outcome), generation]() {
                      if (!alive->load(std::memory_order_acquire)) return;
                      const ApiResponse reply =
                          bridge.disabled_writes.CompletePostTuningSave(
                              outcome, generation);
                      if (aborted->load(std::memory_order_acquire)) return;
                      SendApiJson(res, reply.status, reply.body,
                                  allowed_origin);
                    });
                  });
          if (immediate && !aborted->load(std::memory_order_acquire)) {
            SendApiJson(res, immediate->status, immediate->body,
                        allowed_origin);
          }
        },
        [res, allowed_origin]() {
          SendApiJson(res, kHttpStatusContentTooLarge,
                      "{\"ok\":false,\"error\":\"request body exceeds 16 KiB "
                      "limit\"}",
                      allowed_origin);
        });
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
    const std::string allowed_origin = sec.allowed_origin;
    studio::http::ReadUwsBodyBounded(
        res, kMaxWriteRequestBodyBytes,
        [res, &bridge, allowed_origin](const std::string& body) {
          const ApiResponse reply =
              bridge.sim_ds.HandlePostSimDs(body, RtmsMonotonicNowNs());
          SendApiJson(res, reply.status, reply.body, allowed_origin);
        },
        [res, allowed_origin]() {
          SendApiJson(
              res, kHttpStatusContentTooLarge,
              "{\"ok\":false,\"error\":\"request body exceeds 16 KiB limit\"}",
              allowed_origin);
        });
  });

  // Simulation-only chassis staging & match reset endpoint (REQ-DEV-05,
  // REQ-SAFE-35): strictly 405 unless --sim + --sim-ds-port(-file) is active.
  app.post("/api/sim/reset_pose", [&bridge](auto* res, auto* req) {
    if (!bridge.simulation || !bridge.sim_ds.configured()) {
      SendApiJson(res, kHttpStatusMethodNotAllowed,
                  "{\"ok\":false,\"error\":\"sim pose reset is not enabled\"}",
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
    const std::string allowed_origin = sec.allowed_origin;
    studio::http::ReadUwsBodyBounded(
        res, kMaxWriteRequestBodyBytes,
        [res, &bridge, allowed_origin](const std::string& body) {
          const std::int64_t now_ns = RtmsMonotonicNowNs();
          DisabledGate gate{};
          const DisabledGate* gate_ptr = nullptr;
          if (bridge.disabled_writes.writes_enabled()) {
            bridge.disabled_writes.CheckSegments(bridge.wake);
            bridge.disabled_writes.Poll(now_ns);
            gate = bridge.disabled_writes.EvaluateGate(now_ns);
            gate_ptr = &gate;
          }
          const ApiResponse reply =
              bridge.sim_ds.HandlePostResetPose(body, now_ns, gate_ptr);
          SendApiJson(res, reply.status, reply.body, allowed_origin);
        },
        [res, allowed_origin]() {
          SendApiJson(
              res, kHttpStatusContentTooLarge,
              "{\"ok\":false,\"error\":\"request body exceeds 16 KiB limit\"}",
              allowed_origin);
        });
  });

  app.options("/api/*", [&bridge](auto* res, auto* req) {
    const bool any_post_enabled =
        bridge.disabled_writes.writes_enabled() ||
        (bridge.simulation && bridge.sim_ds.configured());
    if (!any_post_enabled) {
      SendMethodNotAllowed(res);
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
        ->writeHeader("Cache-Control", studio::http::kLiveCacheControl)
        ->end();
  });

  app.get("/*", [&options](auto* res, auto* req) {
    const std::string_view url = req->getUrl();
    // `/` is Studio and `/drive` the driver dashboard's page (a WebSocket
    // upgrade of /drive is the feed, above).
    const std::string_view mapped = url == "/"        ? "/index.html"
                                    : url == "/drive" ? "/drive.html"
                                                      : url;
    const studio::http::StaticFileResult result =
        studio::http::ReadStaticFile(options.webroot, mapped);
    if (result.status == kHttpStatusOk) {
      SendResponse(res, kHttpStatusOk, result.content_type, result.body,
                   result.cache_control);
      return;
    }
    if (result.status == kHttpStatusBadRequest ||
        result.status == kHttpStatusContentTooLarge) {
      res->writeStatus(studio::http::StatusLine(result.status))->end();
      return;
    }
    if (mapped == "/index.html" || mapped == "/drive.html") {
      std::error_code error;
      const fs::path root = fs::weakly_canonical(options.webroot, error);
      res->writeStatus("503 Service Unavailable")
          ->writeHeader("Content-Type", "text/plain; charset=utf-8")
          ->writeHeader("Cache-Control", studio::http::kLiveCacheControl)
          ->end(MissingPage(error ? options.webroot : root, mapped.substr(1)));
      return;
    }
    res->writeStatus(studio::http::StatusLine(kHttpStatusNotFound))->end();
  });
  app.any("/*", nullptr);
  app.any("/*", [](auto* res, auto*) { SendMethodNotAllowed(res); });
}

}  // namespace studio::bridge_internal
