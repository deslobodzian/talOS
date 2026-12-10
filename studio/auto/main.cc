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

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "studio/auto/auto_api.h"
#include "studio/http/loopback.h"
#include "studio/http/uws_loopback.h"

namespace {

constexpr std::uint16_t kDefaultPort = 5806;

const studio::http::LoopbackHeaderPolicy kAutoPolicy{
    .server_name = "auto_builder",
    .cors = studio::http::CorsPolicy::kStrictCsrfLoopback,
    .allow_methods = "GET, POST, OPTIONS",
    .cors_allow_headers = "Content-Type",
};

int Usage(const std::string& error) {
  std::cerr << "auto_builder: " << error
            << "\nusage: auto_builder (--robot-dir DIR | --config PATH | "
               "--demo) [--port 5806] [--webroot DIR]\n";
  return 2;
}

void SendResponse(uWS::HttpResponse<false>* res, std::string_view origin,
                  const studio::auto_builder::Response& response,
                  bool allow_methods_header = false) {
  studio::http::WriteLoopbackResponse(res, response, origin, kAutoPolicy,
                                      allow_methods_header);
}

int Run(int argc, char** argv) {
  studio::auto_builder::Options opts;
  std::filesystem::path webroot;
  std::uint16_t port = kDefaultPort;

  for (int i = 1; i < argc; ++i) {
    const std::string_view flag = argv[i];
    if (flag == "--demo") {
      opts.demo = true;
      continue;
    }
    if (i + 1 == argc) return Usage("missing value for " + std::string{flag});
    const std::string_view value = argv[++i];
    if (flag == "--robot-dir") {
      opts.robot_dir = studio::http::ResolveFromInvocationDir(value);
    } else if (flag == "--config") {
      opts.config_path = studio::http::ResolveFromInvocationDir(value);
    } else if (flag == "--webroot") {
      webroot = studio::http::ResolveFromInvocationDir(value);
    } else if (flag == "--port") {
      if (!studio::http::ParsePort(value, port)) {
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

  const auto check_headers = [&bound_port](uWS::HttpRequest* req) {
    return studio::http::CheckLoopbackRequest(req, bound_port, kAutoPolicy);
  };

  app.get("/*", [&](auto* res, auto* req) {
    const auto check = check_headers(req);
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
    const auto check = check_headers(req);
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
       {"/api/reload", "/api/evaluate", "/api/path/save", "/api/path/delete",
        "/api/path/rename", "/api/path/import-choreo", "/api/routine/validate",
        "/api/routine/save", "/api/routine/evaluate"}) {
    app.post(route, handle_api_post);
  }

  app.post("/*", [&](auto* res, auto* req) {
    const auto check = check_headers(req);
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
    const auto check = check_headers(req);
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
    const auto check = check_headers(req);
    if (!check.ok) {
      SendResponse(
          res, "",
          {check.error_status, "text/plain; charset=utf-8", check.error_body});
      return;
    }
    SendResponse(res, check.allowed_origin,
                 studio::http::Plain(405, "method not allowed"),
                 /*allow_methods_header=*/true);
  });

  const studio::http::LoopbackListener listener =
      studio::http::ListenLoopbackExclusive(app, port);
  bound_port = listener.port;
  std::cout << "listening " << listener.bound_address << '\n' << std::flush;
  studio::http::RunLoopbackAppAndExit(app);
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
