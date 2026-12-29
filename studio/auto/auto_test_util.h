#pragma once

// What //studio/auto's loopback tests share: a robot workspace in a scratch
// directory of its own, an HTTP request to the auto_builder under test, and a
// one-connection TCP server standing in for a robot's /manifest.json.

#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>

#include "studio/http/loopback_test_util.h"
#include "talOS/process/test_support.h"

namespace studio::auto_builder::testing {

// The two robots the tests build on. Both: one autonomous subsystem with a
// routine, a pose, an `intake_on` action, and trajectories/sample_path.
enum class WorkspaceShape {
  // A drivetrain with one drive motor and no swerve modules; plain stop
  // waypoints; one declared action.
  kOneDriveMotor,
  // Four swerve modules and their eight motors; waypoints carrying
  // corridor_m and stop_dwell_s; a second, C++ action (custom_cpp_decl).
  kSwerve,
};

// A fresh workspace of `shape`: main_processor/configuration/{robot.toml,
// subsystems/,trajectories/} under the returned directory, which removes it
// all when it goes.
talos::testing::ScopedTempDir CreateTempWorkspace(WorkspaceShape shape);

// `method` `target` to the server on 127.0.0.1:`port`, with a JSON `body`
// when not empty. For a Host, Origin, or content-type case, call
// studio::http::testing::SendLoopbackHttp with those fields named.
studio::http::testing::LoopbackHttpReply SendHttp(std::uint16_t port,
                                                  std::string_view method,
                                                  std::string_view target,
                                                  std::string_view body = {});

// A server on 127.0.0.1 (an ephemeral port) that accepts one connection,
// reads its request, answers `raw_response` verbatim, and closes it. With
// Reply::kAfterRelease the answer waits for Release(), so a test can check
// that the client did not block on it without sleeping. Throws
// std::runtime_error when it cannot listen.
class LocalTcpServer {
 public:
  enum class Reply { kAtOnce, kAfterRelease };

  explicit LocalTcpServer(std::string raw_response,
                          Reply reply = Reply::kAtOnce);
  ~LocalTcpServer();
  LocalTcpServer(const LocalTcpServer&) = delete;
  LocalTcpServer& operator=(const LocalTcpServer&) = delete;

  std::uint16_t port() const { return port_; }
  // "127.0.0.1:<port>", as a manifest target.
  std::string target() const;

  // Returns once the connection's request has been read.
  void WaitUntilAccepted();
  // Lets a Reply::kAfterRelease server answer; the destructor calls it.
  void Release();

 private:
  void Serve();

  const std::string response_;
  const Reply reply_;
#ifdef _WIN32
  static constexpr std::uintptr_t kInvalidSocket = ~std::uintptr_t{0};
  std::uintptr_t listen_fd_{kInvalidSocket};
#else
  int listen_fd_{-1};
#endif
  std::uint16_t port_{0};
  std::mutex mutex_;
  std::condition_variable changed_;
  bool accepted_{false};  // Guarded by mutex_.
  bool released_{false};  // Guarded by mutex_.
  std::thread thread_;
};

}  // namespace studio::auto_builder::testing
