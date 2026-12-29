#pragma once

// Shared loopback HTTP test harness (testonly) for studio_review,
// auto_builder, and studio_bridge tests: Bazel runfile lookup, RAII child
// server process management, and bounded-timeout TCP loopback HTTP requests.

#ifndef _WIN32
#include <sys/types.h>
#endif

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace studio::http::testing {

#ifdef _WIN32
using ProcessId = int;
#else
using ProcessId = pid_t;
#endif

inline constexpr int kDefaultLoopbackTimeoutS = 5;

// Resolves the runfile path named by environment variable `env_var` via
// rules_cc Runfiles::CreateForTest. Returns empty path if unset or runfiles
// creation fails. When `source_repository` is empty, defaults to this target's
// Bazel repository.
std::filesystem::path ResolveTestRunfile(
    const char* env_var, const std::string& source_repository = {});

// Returns the Bazel runfiles environment variables to forward into spawned
// server binaries so they can locate bundled webroots and tools.
std::vector<std::pair<std::string, std::string>> TestRunfilesEnvVars(
    const std::string& source_repository = {});

struct ServerProcessOptions {
  // Executable path in args[0], followed by CLI arguments.
  std::vector<std::string> args;
  // Environment variables to set in the child before execv.
  std::vector<std::pair<std::string, std::string>> set_env;
  // Environment variables to unset in the child before execv.
  std::vector<std::string> unset_env;
  // Capture child stderr so tests can inspect diagnostics after Stop()/Wait().
  bool capture_stderr = false;
};

// RAII handle for a spawned loopback HTTP server that announces readiness with
// a first stdout line of the form "listening <port>" or
// "listening <host>:<port>". Sends SIGTERM and reaps in the destructor if not
// already stopped.
class ScopedServerProcess {
 public:
  ScopedServerProcess() = default;
  ~ScopedServerProcess();

  ScopedServerProcess(const ScopedServerProcess&) = delete;
  ScopedServerProcess& operator=(const ScopedServerProcess&) = delete;
  ScopedServerProcess(ScopedServerProcess&& other) noexcept;
  ScopedServerProcess& operator=(ScopedServerProcess&& other) noexcept;

  // Spawns the child and reads its first stdout line. Returns true iff the
  // line starts with "listening " and carries a valid port in [1, 65535].
  bool Start(const ServerProcessOptions& options);

  // Sends SIGTERM (if running), drains captured stderr, and reaps the child.
  // Returns the raw waitpid status.
  int Stop();

  // Waits for the child to exit naturally (without sending SIGTERM), draining
  // captured stderr first. Returns the raw waitpid status.
  int Wait();

  ProcessId pid() const noexcept { return pid_; }
  std::uint16_t port() const noexcept { return port_; }
  const std::string& listening_line() const noexcept { return listening_line_; }
  const std::string& stderr_output() const noexcept { return stderr_output_; }
  bool running() const noexcept { return pid_ > 0 && !reaped_; }

 private:
  void DrainStderr();
  int Reap();

  ProcessId pid_{-1};
#ifdef _WIN32
  void* process_handle_{nullptr};
  void* stderr_handle_{nullptr};
#else
  int stderr_fd_{-1};
#endif
  bool reaped_{true};
  int exit_status_{0};
  std::uint16_t port_{0};
  std::string listening_line_;
  std::string stderr_output_;
};

struct LoopbackHttpRequest {
  std::string method = "GET";
  std::string target = "/";
  std::string body;
  // Defaults to "127.0.0.1:<port>" when empty.
  std::string host;
  // Additional pre-formatted header lines, each ending in "\r\n".
  std::string extra_headers;
  // Sent when `body` is non-empty (and `content_type` is non-empty).
  std::string content_type = "application/json";
  // When true, omits `Connection: close` and stops reading once the
  // Content-Length body has arrived (so the client initiates TCP close).
  bool keep_alive = false;
  int timeout_s = kDefaultLoopbackTimeoutS;
};

struct LoopbackHttpReply {
  int status = 0;
  std::string headers;
  std::string body;
  std::string raw;
};

// Sends raw bytes to 127.0.0.1:`port` over TCP with SO_RCVTIMEO and
// SO_SNDTIMEO set to `timeout_s`, returning the raw response bytes read until
// EOF (or empty on connect/socket failure).
std::string SendRawLoopbackHttp(std::uint16_t port, std::string_view raw,
                                int timeout_s = kDefaultLoopbackTimeoutS);

// Sends an HTTP/1.1 request with `Connection: close` to 127.0.0.1:`port` and
// parses status, headers, and body with safe status-line bounds checking.
LoopbackHttpReply SendLoopbackHttp(std::uint16_t port,
                                   const LoopbackHttpRequest& req = {});

}  // namespace studio::http::testing
