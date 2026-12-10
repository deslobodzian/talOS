// studio_review: serves recorded sessions, and the Studio that reviews them,
// to a browser on this machine (studio/README.md "Reviewing a recorded
// session").
//
//   studio_review --library DIR [--port 5805] [--cache-mb 256]
//                 [--webroot DIR]
//
// Listens on 127.0.0.1 only; there is no flag to listen anywhere else. Port
// 0 asks the OS for one; a port another listener holds is refused, and the
// server exits naming it. Once listening, the address the socket is bound to,
// as the kernel reports it (getsockname), is printed on stdout:
// "listening 127.0.0.1:<port>".
//
// /review/* is the review API (review.h); every other path is a file of the
// built Studio (--webroot, by default the //studio:web_dist this binary was
// built with, from its runfiles), so a Studio opened here reads the API from
// its own origin. A request whose Host header is not this server's loopback
// name and port is refused (403); a request from another loopback origin
// gets CORS headers for it (http.h). Relative paths are taken from the
// directory `bazel run` was invoked in.

#include <App.h>

#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "studio/http/loopback.h"
#include "studio/http/uws_loopback.h"
#include "studio/review/http.h"
#include "studio/review/review.h"

namespace {

constexpr std::uint16_t kDefaultPort = 5805;
constexpr std::uint64_t kDefaultCacheMb = 256;
constexpr std::uint64_t kMaxCacheMb = std::uint64_t{1} << 20;
constexpr unsigned kMegabyteShift = 20;

int Usage(const std::string& error) {
  std::cerr << "studio_review: " << error
            << "\nusage: studio_review --library DIR [--port 5805] "
               "[--cache-mb 256] [--webroot DIR]\n";
  return 2;
}

// The built Studio this binary was built with, from its runfiles; empty
// when there are none (a binary copied out of bazel-bin).
std::filesystem::path BuiltStudio(const char* argv0) {
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::Create(argv0, BAZEL_CURRENT_REPOSITORY,
                                               &error));
  if (runfiles == nullptr) return {};
  const std::filesystem::path root = runfiles->Rlocation(TALOS_WEB_DIST);
  std::error_code ignored;
  return std::filesystem::is_directory(root, ignored) ? root
                                                      : std::filesystem::path{};
}

// Serves until stopped. A failure once the uWS::App exists is thrown, not
// returned: main reports it with the same status.
int Run(int argc, char** argv) {
  std::filesystem::path library;
  std::filesystem::path webroot;
  std::uint16_t port = kDefaultPort;
  std::uint64_t cache_mb = kDefaultCacheMb;
  for (int i = 1; i < argc; ++i) {
    const std::string_view flag = argv[i];
    if (i + 1 == argc) return Usage("missing value for " + std::string{flag});
    const std::string_view value = argv[++i];
    if (flag == "--library") {
      library = studio::http::ResolveFromInvocationDir(value);
    } else if (flag == "--webroot") {
      webroot = studio::http::ResolveFromInvocationDir(value);
    } else if (flag == "--port") {
      if (!studio::http::ParsePort(value, port)) {
        return Usage("invalid --port " + std::string{value});
      }
    } else if (flag == "--cache-mb") {
      if (!studio::http::ParseUnsigned(value, kMaxCacheMb, cache_mb)) {
        return Usage("invalid --cache-mb " + std::string{value});
      }
    } else {
      return Usage("unknown flag " + std::string{flag});
    }
  }
  std::error_code error;
  if (library.empty() || !std::filesystem::is_directory(library, error)) {
    return Usage("--library must name a directory");
  }
  if (webroot.empty()) {
    webroot = BuiltStudio(argv[0]);
  } else if (!std::filesystem::is_directory(webroot, error)) {
    return Usage("--webroot must name a directory");
  }
  if (webroot.empty()) {
    std::cerr << "studio_review: no built Studio beside this binary; only "
                 "/review/* is served (pass --webroot DIR)\n";
  }

  studio::review::Review review{library, cache_mb << kMegabyteShift};
  const studio::http::LoopbackHeaderPolicy policy{
      .server_name = "studio_review",
      .cors = studio::http::CorsPolicy::kReadOnlyLoopback,
      .allow_methods = "GET",
  };
  std::uint16_t bound_port = 0;  // set once listening, before any request
  uWS::App app;
  app.get("/*", [&](auto* res, auto* req) {
    const auto check =
        studio::http::CheckLoopbackRequest(req, bound_port, policy);
    if (!check.ok) {
      studio::http::WriteLoopbackResponse(
          res,
          {check.error_status, "text/plain; charset=utf-8", check.error_body},
          "", policy);
      return;
    }
    const std::string_view url = req->getUrl();
    const studio::review::Response response =
        url.starts_with("/review/") ? review.Get(url, req->getQuery())
                                    : studio::review::StaticFile(webroot, url);
    studio::http::WriteLoopbackResponse(res, response, check.allowed_origin,
                                        policy);
  });
  // Enforce the loopback Host check on non-GET methods too, and answer with
  // plain-text 405 instead of uWebSockets' default HTML 404.
  app.any("/*", nullptr);
  app.any("/*", [&](auto* res, auto* req) {
    const auto check =
        studio::http::CheckLoopbackRequest(req, bound_port, policy);
    if (!check.ok) {
      studio::http::WriteLoopbackResponse(
          res,
          {check.error_status, "text/plain; charset=utf-8", check.error_body},
          "", policy);
      return;
    }
    studio::http::WriteLoopbackResponse(
        res, studio::http::Plain(405, "method not allowed"),
        check.allowed_origin, policy, /*emit_allow_header=*/true);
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
  } catch (const std::exception& error) {
    std::cerr << "studio_review: " << error.what() << '\n';
    return 1;
  }
}
