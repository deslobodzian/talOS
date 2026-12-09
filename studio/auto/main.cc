// auto_builder: loopback-only offline HTTP server for the talOS Autonomous &
// Spatial Path Builder (`studio/auto/web/`).
//
//   auto_builder (--robot-dir DIR | --config PATH | --demo)
//                [--port 5806] [--webroot DIR]
//
// Listens on 127.0.0.1 only; zero RTMS, zero IPC, zero UDP hardware links.
// `--port 0` binds an ephemeral port and prints `listening 127.0.0.1:<port>`
// (flushed) on stdout.

#include <App.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <atomic>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "studio/auto/auto_api.h"

namespace {

constexpr const char* kLoopback = "127.0.0.1";

const char* StatusLine(int status) {
  switch (status) {
    case 200:
      return "200 OK";
    case 204:
      return "204 No Content";
    case 400:
      return "400 Bad Request";
    case 403:
      return "403 Forbidden";
    case 404:
      return "404 Not Found";
    case 405:
      return "405 Method Not Allowed";
    case 409:
      return "409 Conflict";
    case 413:
      return "413 Content Too Large";
    case 415:
      return "415 Unsupported Media Type";
    case 503:
      return "503 Service Unavailable";
    default:
      return "500 Internal Server Error";
  }
}

std::string BoundAddress(us_listen_socket_t* listener) {
  const auto fd = static_cast<int>(
      reinterpret_cast<std::intptr_t>(us_socket_get_native_handle(
          0, reinterpret_cast<us_socket_t*>(listener))));
  sockaddr_storage address{};
  socklen_t length = sizeof(address);
  if (::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &length) != 0) {
    return "?";
  }
  char host[INET6_ADDRSTRLEN] = {};
  std::uint16_t port = 0;
  if (address.ss_family == AF_INET) {
    const auto* v4 = reinterpret_cast<const sockaddr_in*>(&address);
    ::inet_ntop(AF_INET, &v4->sin_addr, host, sizeof(host));
    port = ntohs(v4->sin_port);
  } else if (address.ss_family == AF_INET6) {
    const auto* v6 = reinterpret_cast<const sockaddr_in6*>(&address);
    ::inet_ntop(AF_INET6, &v6->sin6_addr, host, sizeof(host));
    port = ntohs(v6->sin6_port);
  }
  return std::string{host} + ':' + std::to_string(port);
}

bool ParseUnsigned(std::string_view text, std::uint64_t max,
                   std::uint64_t& out) {
  const auto [end, error] =
      std::from_chars(text.data(), text.data() + text.size(), out);
  return error == std::errc{} && end == text.data() + text.size() && out <= max;
}

int Usage(const std::string& error) {
  std::cerr << "auto_builder: " << error
            << "\nusage: auto_builder (--robot-dir DIR | --config PATH | "
               "--demo) [--port 5806] [--webroot DIR]\n";
  return 2;
}

std::filesystem::path FromInvocation(std::string_view path) {
  std::filesystem::path given{path};
  const char* invoked = std::getenv("BUILD_WORKING_DIRECTORY");
  if (given.is_absolute() || invoked == nullptr) return given;
  return std::filesystem::path{invoked} / given;
}

struct HeaderCheck {
  bool ok = false;
  int error_status = 403;
  std::string error_body;
  std::string allowed_origin;
};

// Enforces single loopback Host (DNS-rebinding guard) and strict loopback
// Origin when any Origin header is present (CSRF guard across
// GET/POST/OPTIONS).
HeaderCheck ValidateRequestHeaders(uWS::HttpRequest* req,
                                   std::uint16_t bound_port) {
  HeaderCheck out;
  std::string_view host;
  int host_count = 0;
  std::string_view origin;
  int origin_count = 0;
  for (const auto& [key, value] : *req) {
    if (key == "host") {
      ++host_count;
      host = value;
    } else if (key == "origin") {
      ++origin_count;
      origin = value;
    }
  }
  if (host_count != 1) {
    out.error_status = 400;
    out.error_body = "missing or duplicate Host header\n";
    return out;
  }
  if (!studio::auto_builder::AllowedHost(host, bound_port)) {
    out.error_status = 403;
    out.error_body =
        "auto_builder answers only 127.0.0.1, localhost or [::1] with its "
        "port\n";
    return out;
  }
  if (origin_count > 1) {
    out.error_status = 403;
    out.error_body = "duplicate Origin header refused\n";
    return out;
  }
  if (origin_count == 1) {
    out.allowed_origin = studio::auto_builder::AllowedOrigin(origin);
    if (out.allowed_origin.empty()) {
      out.error_status = 403;
      out.error_body = "cross-origin request refused\n";
      return out;
    }
  }
  out.ok = true;
  return out;
}

void SendResponse(uWS::HttpResponse<false>* res, const std::string& origin,
                  const studio::auto_builder::Response& response,
                  bool allow_methods_header = false) {
  res->writeStatus(StatusLine(response.status));
  if (allow_methods_header) {
    res->writeHeader("Allow", "GET, POST, OPTIONS");
  }
  if (!origin.empty()) {
    res->writeHeader("Access-Control-Allow-Origin", origin);
    res->writeHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    res->writeHeader("Access-Control-Allow-Headers", "Content-Type");
  }
  res->writeHeader("Vary", "Origin")
      ->writeHeader("Content-Type", response.content_type)
      ->writeHeader("X-Content-Type-Options", "nosniff")
      ->writeHeader("Cache-Control", "no-store")
      ->end(response.body);
}

int Run(int argc, char** argv) {
  studio::auto_builder::Options opts;
  std::filesystem::path webroot;
  std::uint64_t port = 5806;

  for (int i = 1; i < argc; ++i) {
    const std::string_view flag = argv[i];
    if (flag == "--demo") {
      opts.demo = true;
      continue;
    }
    if (i + 1 == argc) return Usage("missing value for " + std::string{flag});
    const std::string_view value = argv[++i];
    if (flag == "--robot-dir") {
      opts.robot_dir = FromInvocation(value);
    } else if (flag == "--config") {
      opts.config_path = FromInvocation(value);
    } else if (flag == "--webroot") {
      webroot = FromInvocation(value);
    } else if (flag == "--port") {
      if (!ParseUnsigned(value, 65535, port)) {
        return Usage("invalid --port " + std::string{value});
      }
    } else {
      return Usage("unknown flag " + std::string{flag});
    }
  }

  if (!opts.demo && opts.robot_dir.empty() && opts.config_path.empty()) {
    return Usage("specify --robot-dir DIR, --config PATH, or --demo");
  }

  std::string rf_err;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::Create(
          argv[0], BAZEL_CURRENT_REPOSITORY, &rf_err));
  std::error_code ec;
  if (runfiles != nullptr) {
    if (webroot.empty()) {
      const std::filesystem::path built =
          runfiles->Rlocation(TALOS_AUTO_WEB_DIST);
      if (std::filesystem::is_directory(built, ec)) webroot = built;
    }
    const std::filesystem::path bb = runfiles->Rlocation(TALOS_BUNDLE_BUILDER);
    if (std::filesystem::is_regular_file(bb, ec)) {
      opts.bundle_builder_path = bb;
      opts.bundle_builder_env = runfiles->EnvVars();
    }
  }

  if (!webroot.empty() && !std::filesystem::is_directory(webroot, ec)) {
    return Usage("--webroot must name a directory");
  }
  if (webroot.empty()) {
    std::cerr << "auto_builder: no built auto_web_dist found; only /api/* is "
                 "served (pass --webroot DIR)\n";
  }

  studio::auto_builder::AutoApi api{std::move(opts)};
  std::uint16_t bound_port = 0;
  auto in_flight_manifests = std::make_shared<std::atomic<int>>(0);

  uWS::App app;

  app.get("/*", [&](auto* res, auto* req) {
    const HeaderCheck check = ValidateRequestHeaders(req, bound_port);
    if (!check.ok) {
      SendResponse(
          res, "",
          {check.error_status, "text/plain; charset=utf-8", check.error_body});
      return;
    }
    const std::string_view url = req->getUrl();
    if (url == "/api/robot/manifest") {
      std::string target =
          studio::auto_builder::ExtractManifestTargetQuery(req->getQuery());
      if (target.empty()) {
        SendResponse(res, check.allowed_origin,
                     {400, "application/json; charset=utf-8",
                      "{\"ok\":false,\"error\":\"missing 'target' query "
                      "parameter\"}"});
        return;
      }
      const int prev =
          in_flight_manifests->fetch_add(1, std::memory_order_acq_rel);
      if (prev >= studio::auto_builder::kMaxInFlightManifests) {
        in_flight_manifests->fetch_sub(1, std::memory_order_acq_rel);
        SendResponse(res, check.allowed_origin,
                     {503, "application/json; charset=utf-8",
                      "{\"ok\":false,\"error\":\"too many concurrent manifest "
                      "requests\"}"});
        return;
      }

      // Offload blocking POSIX DNS/TCP fetch off the uWS event loop so hung
      // targets never stall /api/evaluate or /api/path/save.
      auto aborted = std::make_shared<std::atomic<bool>>(false);
      res->onAborted(
          [aborted]() { aborted->store(true, std::memory_order_relaxed); });
      uWS::Loop* loop = uWS::Loop::get();
      std::string origin = check.allowed_origin;
      std::thread([res, aborted, loop, &api, in_flight_manifests,
                   origin = std::move(origin),
                   target = std::move(target)]() mutable {
        studio::auto_builder::RawManifestFetch fetched =
            studio::auto_builder::FetchRobotManifestRaw(target);
        loop->defer([res, aborted, &api, in_flight_manifests,
                     origin = std::move(origin), target = std::move(target),
                     fetched = std::move(fetched)]() {
          in_flight_manifests->fetch_sub(1, std::memory_order_acq_rel);
          if (aborted->load(std::memory_order_relaxed)) return;
          SendResponse(res, origin, api.FormatRobotManifest(target, fetched));
        });
      }).detach();
      return;
    }
    if (url.starts_with("/api/")) {
      SendResponse(res, check.allowed_origin,
                   api.HandleRequest("GET", url, req->getQuery(), ""));
    } else {
      SendResponse(res, check.allowed_origin,
                   studio::auto_builder::StaticFile(webroot, url));
    }
  });

  const auto handle_api_post = [&](auto* res, auto* req) {
    const HeaderCheck check = ValidateRequestHeaders(req, bound_port);
    if (!check.ok) {
      SendResponse(
          res, "",
          {check.error_status, "text/plain; charset=utf-8", check.error_body});
      return;
    }
    const std::string url(req->getUrl());
    const std::string query(req->getQuery());
    if (!studio::auto_builder::IsJsonContentType(
            req->getHeader("content-type"))) {
      SendResponse(res, check.allowed_origin,
                   {415, "application/json; charset=utf-8",
                    "{\"ok\":false,\"error\":\"Content-Type must be "
                    "application/json\"}"});
      return;
    }

    const std::string origin = check.allowed_origin;
    auto state = std::make_shared<std::pair<std::string, bool>>("", false);
    res->onAborted([state]() { state->second = true; });
    res->onData([res, &api, origin, url, query, state](std::string_view chunk,
                                                       bool is_last) {
      if (state->second) return;
      if (state->first.size() + chunk.size() >
          studio::auto_builder::kMaxRequestBodyBytes) {
        state->second = true;
        SendResponse(
            res, origin,
            {413, "application/json; charset=utf-8",
             "{\"ok\":false,\"error\":\"request body exceeds 1 MiB\"}"});
        return;
      }
      state->first.append(chunk.data(), chunk.size());
      if (is_last) {
        SendResponse(res, origin,
                     api.HandleRequest("POST", url, query, state->first));
      }
    });
  };

  for (const char* route :
       {"/api/evaluate", "/api/path/save", "/api/path/delete",
        "/api/path/rename", "/api/path/import-choreo", "/api/routine/validate",
        "/api/routine/save", "/api/routine/evaluate"}) {
    app.post(route, handle_api_post);
  }

  app.post("/*", [&](auto* res, auto* req) {
    const HeaderCheck check = ValidateRequestHeaders(req, bound_port);
    if (!check.ok) {
      SendResponse(
          res, "",
          {check.error_status, "text/plain; charset=utf-8", check.error_body});
      return;
    }
    const std::string_view url = req->getUrl();
    if (!url.starts_with("/api/")) {
      SendResponse(res, check.allowed_origin,
                   {405, "text/plain; charset=utf-8", "method not allowed\n"},
                   /*allow_methods_header=*/true);
      return;
    }
    SendResponse(res, check.allowed_origin,
                 {404, "application/json; charset=utf-8",
                  "{\"ok\":false,\"error\":\"unknown API endpoint\"}"});
  });

  app.options("/*", [&](auto* res, auto* req) {
    const HeaderCheck check = ValidateRequestHeaders(req, bound_port);
    if (!check.ok) {
      SendResponse(
          res, "",
          {check.error_status, "text/plain; charset=utf-8", check.error_body});
      return;
    }
    SendResponse(res, check.allowed_origin,
                 {204, "text/plain; charset=utf-8", ""},
                 /*allow_methods_header=*/true);
  });

  app.any("/*", nullptr);
  app.any("/*", [&](auto* res, auto* req) {
    const HeaderCheck check = ValidateRequestHeaders(req, bound_port);
    if (!check.ok) {
      SendResponse(
          res, "",
          {check.error_status, "text/plain; charset=utf-8", check.error_body});
      return;
    }
    SendResponse(res, check.allowed_origin,
                 {405, "text/plain; charset=utf-8", "method not allowed\n"},
                 /*allow_methods_header=*/true);
  });

  us_listen_socket_t* listener = nullptr;
  app.listen(kLoopback, static_cast<int>(port), LIBUS_LISTEN_EXCLUSIVE_PORT,
             [&listener](us_listen_socket_t* token) { listener = token; });
  if (listener == nullptr) {
    throw std::runtime_error("cannot listen on " + std::string{kLoopback} +
                             ':' + std::to_string(port));
  }
  const std::string bound = BoundAddress(listener);
  const std::size_t colon = bound.rfind(':');
  std::uint64_t parsed_port = 0;
  if (colon == std::string::npos ||
      !ParseUnsigned(std::string_view{bound}.substr(colon + 1), 65535,
                     parsed_port)) {
    throw std::runtime_error("cannot read the bound port");
  }
  bound_port = static_cast<std::uint16_t>(parsed_port);
  std::cout << "listening " << bound << '\n' << std::flush;
  app.run();
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return Run(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "auto_builder: " << e.what() << '\n';
    return 1;
  }
}
