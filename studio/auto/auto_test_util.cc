#include "studio/auto/auto_test_util.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

#include "studio/http/loopback_test_util.h"
#include "talOS/process/test_support.h"

namespace studio::auto_builder::testing {
namespace {

// robot.toml: the fixture chassis, then swerve modules (kSwerve only), then
// the two subsystems.
constexpr std::string_view kRobotHead = R"([robot]
name = "test_swerve"
period_us = 5000
command_timeout_us = 100000
commissioned = false

[field]
length_m = 16.5
width_m = 8.2

[simulation]
wheel_radius_m = 0.0508
[simulation.chassis]
mass_kg = 58.0
moment_of_inertia_kg_m2 = 6.0
traction_coefficient = 1.1
cg_height_m = 0.25
[simulation.battery]
nominal_voltage_v = 12.4
internal_resistance_ohm = 0.02
base_current_a = 12.0
brownout_voltage_v = 6.75

)";

constexpr std::string_view kSwerveModules = R"([[simulation.swerve_modules]]
drive = "front_left_drive"
steer = "front_left_steer"
x_m = 0.32
y_m = 0.28

[[simulation.swerve_modules]]
drive = "front_right_drive"
steer = "front_right_steer"
x_m = 0.32
y_m = -0.28

[[simulation.swerve_modules]]
drive = "rear_left_drive"
steer = "rear_left_steer"
x_m = -0.32
y_m = 0.28

[[simulation.swerve_modules]]
drive = "rear_right_drive"
steer = "rear_right_steer"
x_m = -0.32
y_m = -0.28

)";

constexpr std::string_view kRobotSubsystems = R"([[subsystems]]
name = "autonomous"
path = "subsystems/autonomous.toml"

[[subsystems]]
name = "drivetrain"
path = "subsystems/drivetrain.toml"
)";

// drivetrain.toml: the drive motor both shapes have, then kSwerve's other
// seven.
constexpr std::string_view kDrivetrain = R"([subsystem]
name = "drivetrain"
node = "//main_processor/drivetrain:node"
period_us = 5000
max_steer_radps = 24.0

[motors.front_left_drive]
type = "TalonFX"
bus = "can_s2"
can_id = 1
supply_limit_a = 45.0
stator_limit_a = 80.0
max_voltage = 12.0
sensor_to_mechanism_ratio = 6.75
)";

constexpr std::string_view kSwerveMotors = R"([motors.front_left_steer]
type = "TalonFX"
bus = "can_s2"
can_id = 2
[motors.front_right_drive]
type = "TalonFX"
bus = "can_s2"
can_id = 3
[motors.front_right_steer]
type = "TalonFX"
bus = "can_s2"
can_id = 4
[motors.rear_left_drive]
type = "TalonFX"
bus = "can_s2"
can_id = 5
[motors.rear_left_steer]
type = "TalonFX"
bus = "can_s2"
can_id = 6
[motors.rear_right_drive]
type = "TalonFX"
bus = "can_s2"
can_id = 7
[motors.rear_right_steer]
type = "TalonFX"
bus = "can_s2"
can_id = 8
)";

// autonomous.toml: a top comment the shapes word differently (each test
// checks its own survives a save), the shared body, kSwerve's extra action,
// and the routine with the comments a save must keep.
constexpr std::string_view kOneDriveMotorTopComment =
    "# Keep this top comment verbatim.\n";
constexpr std::string_view kSwerveTopComment = "# Top comment preserved.\n";

constexpr std::string_view kAutonomousBody = R"([subsystem]
name = "autonomous"
node = "//main_processor/autonomous:node"
period_us = 20000
routines = ["center_auto"]
poses = ["score_pose"]
actions = ["intake_on"]

[trajectories]
sample_path = "../trajectories/sample_path.path.json"

[subsystem.pose.score_pose]
x_m = 2.0
y_m = 4.0
yaw_rad = 0.0

[subsystem.action.intake_on]
subsystem = "intake"
source = "auto"
)";

constexpr std::string_view kSwerveActions = R"(summary = "Spin intake roller"

[subsystem.action.custom_cpp_decl]
kind = "cpp"
subsystem = "arm"
source = "auto"
summary = "Declared C++ action"
default_timeout_s = 1.25
)";

constexpr std::string_view kAutonomousRoutine = R"(
# Keep routine comment verbatim.
[subsystem.routine.center_auto]
start_x_m = 1.800
start_y_m = 4.100
start_yaw_rad = 0.0000
steps = [
  "mpcc sample_path",
  "wait 0.25",
]
# Keep trailing comment verbatim.
)";

// sample_path.path.json: the waypoints differ by shape.
constexpr std::string_view kPathHead = R"({
  "version": 2,
  "name": "sample_path",
  "sample_spacing_m": 0.1,
  "default_corridor_m": 0.35,
  "default_max_speed_mps": 3.8,
  "default_max_accel_mps2": 4.0,
  "waypoints": [
)";

constexpr std::string_view kOneDriveMotorWaypoints =
    R"(    {"x_m": 1.8, "y_m": 4.1, "yaw_rad": 0, "stop": true},
    {"x_m": 5.2, "y_m": 5.4, "yaw_rad": 0.4},
    {"x_m": 7.6, "y_m": 3.2, "yaw_rad": 0, "stop": true}
)";

constexpr std::string_view kSwerveWaypoints =
    R"(    {"x_m": 1.8, "y_m": 4.1, "yaw_rad": 0, "corridor_m": 0.15, "stop": true, "stop_dwell_s": 0.4},
    {"x_m": 5.2, "y_m": 5.4, "yaw_rad": 0.4},
    {"x_m": 7.6, "y_m": 3.2, "yaw_rad": 0, "corridor_m": 0.22, "stop": true, "stop_dwell_s": 0.3}
)";

constexpr std::string_view kPathTail = R"(  ],
  "zones": [
    {"name": "slow_entry", "s_start_m": 1.0, "s_end_m": 3.0, "max_linear_mps": 2.2}
  ],
  "obstacles": [
    {"name": "pillar", "x_m": 5.0, "y_m": 3.5, "radius_m": 0.4}
  ],
  "events": [
    {"name": "deploy", "s_m": 1.5, "action": "intake_on"}
  ]
}
)";

// One pending connection is all a one-shot server ever has.
constexpr int kListenBacklog = 1;
// The request is read only to consume it; no test request is larger.
constexpr std::size_t kRequestBufferBytes = 2048;
// A client that stops reading early (a size cap under test) must fail the
// send, not raise SIGPIPE in the test process. macOS has no MSG_NOSIGNAL;
// SO_NOSIGPIPE on the accepted socket does the same there.
#ifdef MSG_NOSIGNAL
constexpr int kSendFlags = MSG_NOSIGNAL;
#else
constexpr int kSendFlags = 0;
#endif

std::string Join(std::initializer_list<std::string_view> parts) {
  std::string out;
  for (const std::string_view part : parts) out += part;
  return out;
}

[[noreturn]] void ThrowErrno(std::string_view what) {
  throw std::system_error(errno, std::generic_category(), std::string{what});
}

}  // namespace

talos::testing::ScopedTempDir CreateTempWorkspace(WorkspaceShape shape) {
  const bool swerve = shape == WorkspaceShape::kSwerve;
  talos::testing::ScopedTempDir dir;
  const std::string config = "main_processor/configuration/";
  dir.write(config + "robot.toml",
            Join({kRobotHead, swerve ? kSwerveModules : "", kRobotSubsystems}));
  dir.write(config + "subsystems/drivetrain.toml",
            Join({kDrivetrain, swerve ? kSwerveMotors : ""}));
  dir.write(config + "subsystems/autonomous.toml",
            Join({swerve ? kSwerveTopComment : kOneDriveMotorTopComment,
                  kAutonomousBody, swerve ? kSwerveActions : "",
                  kAutonomousRoutine}));
  dir.write(
      config + "trajectories/sample_path.path.json",
      Join({kPathHead, swerve ? kSwerveWaypoints : kOneDriveMotorWaypoints,
            kPathTail}));
  return dir;
}

studio::http::testing::LoopbackHttpReply SendHttp(std::uint16_t port,
                                                  std::string_view method,
                                                  std::string_view target,
                                                  std::string_view body) {
  return studio::http::testing::SendLoopbackHttp(port,
                                                 {.method = std::string{method},
                                                  .target = std::string{target},
                                                  .body = std::string{body}});
}

LocalTcpServer::LocalTcpServer(std::string raw_response, Reply reply)
    : response_{std::move(raw_response)}, reply_{reply} {
#ifdef _WIN32
  static const bool wsa_ok = [] {
    WSADATA data{};
    return ::WSAStartup(MAKEWORD(2, 2), &data) == 0;
  }();
  if (!wsa_ok) throw std::runtime_error("WSAStartup failed");
  const SOCKET raw = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (raw == INVALID_SOCKET) {
    throw std::runtime_error("socket failed: WSA " +
                             std::to_string(::WSAGetLastError()));
  }
  listen_fd_ = static_cast<std::uintptr_t>(raw);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = 0;
  int len = sizeof(addr);
  if (::bind(raw, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 ||
      ::getsockname(raw, reinterpret_cast<sockaddr*>(&addr), &len) != 0 ||
      ::listen(raw, kListenBacklog) != 0) {
    const int err = ::WSAGetLastError();
    ::closesocket(raw);
    listen_fd_ = kInvalidSocket;
    throw std::runtime_error("listen on 127.0.0.1 failed: WSA " +
                             std::to_string(err));
  }
  port_ = ntohs(addr.sin_port);
  thread_ = std::thread{[this] { Serve(); }};
#else
  listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd_ < 0) ThrowErrno("socket");
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = 0;  // Ephemeral: no fixed port to collide on.
  socklen_t len = sizeof(addr);
  if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) !=
          0 ||
      ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len) !=
          0 ||
      ::listen(listen_fd_, kListenBacklog) != 0) {
    const int error = errno;
    ::close(listen_fd_);
    errno = error;
    ThrowErrno("listen on 127.0.0.1");
  }
  port_ = ntohs(addr.sin_port);
  thread_ = std::thread{[this] { Serve(); }};
#endif
}

LocalTcpServer::~LocalTcpServer() {
  Release();
  bool accepted = false;
  {
    const std::lock_guard lock{mutex_};
    accepted = accepted_;
  }
  // A client that never came leaves accept() waiting; be that client
  // (shutdown() of a listening socket wakes accept() on Linux, not macOS).
  if (!accepted) {
#ifdef _WIN32
    const SOCKET wake = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(port_);
    if (wake == INVALID_SOCKET ||
        ::connect(wake, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) !=
            0) {
      ::closesocket(static_cast<SOCKET>(listen_fd_));
      listen_fd_ = kInvalidSocket;
    }
    if (wake != INVALID_SOCKET) ::closesocket(wake);
#else
    const int wake = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(port_);
    if (wake < 0 || ::connect(wake, reinterpret_cast<sockaddr*>(&addr),
                              sizeof(addr)) != 0) {
      ::shutdown(listen_fd_, SHUT_RDWR);  // Wakes accept() on Linux at least.
    }
    if (wake >= 0) ::close(wake);
#endif
  }
  thread_.join();
#ifdef _WIN32
  if (listen_fd_ != kInvalidSocket) {
    ::closesocket(static_cast<SOCKET>(listen_fd_));
    listen_fd_ = kInvalidSocket;
  }
#else
  ::close(listen_fd_);
#endif
}

std::string LocalTcpServer::target() const {
  return "127.0.0.1:" + std::to_string(port_);
}

void LocalTcpServer::WaitUntilAccepted() {
  std::unique_lock lock{mutex_};
  changed_.wait(lock, [this] { return accepted_; });
}

void LocalTcpServer::Release() {
  {
    const std::lock_guard lock{mutex_};
    released_ = true;
  }
  changed_.notify_all();
}

void LocalTcpServer::Serve() {
#ifdef _WIN32
  const SOCKET client =
      ::accept(static_cast<SOCKET>(listen_fd_), nullptr, nullptr);
  if (client == INVALID_SOCKET) return;
  char request[kRequestBufferBytes];
  (void)::recv(client, request, static_cast<int>(sizeof(request)), 0);
  {
    const std::lock_guard lock{mutex_};
    accepted_ = true;
  }
  changed_.notify_all();
  if (reply_ == Reply::kAfterRelease) {
    std::unique_lock lock{mutex_};
    changed_.wait(lock, [this] { return released_; });
  }
  for (std::size_t sent = 0; sent < response_.size();) {
    const int n = ::send(client, response_.data() + sent,
                         static_cast<int>(response_.size() - sent), 0);
    if (n <= 0) break;
    sent += static_cast<std::size_t>(n);
  }
  ::closesocket(client);
#else
  const int client = ::accept(listen_fd_, nullptr, nullptr);
  if (client < 0) return;
#ifdef SO_NOSIGPIPE
  const int no_sigpipe = 1;
  ::setsockopt(client, SOL_SOCKET, SO_NOSIGPIPE, &no_sigpipe,
               sizeof(no_sigpipe));
#endif
  char request[kRequestBufferBytes];
  (void)::recv(client, request, sizeof(request), 0);
  {
    const std::lock_guard lock{mutex_};
    accepted_ = true;
  }
  changed_.notify_all();
  if (reply_ == Reply::kAfterRelease) {
    std::unique_lock lock{mutex_};
    changed_.wait(lock, [this] { return released_; });
  }
  for (std::size_t sent = 0; sent < response_.size();) {
    const ssize_t n = ::send(client, response_.data() + sent,
                             response_.size() - sent, kSendFlags);
    if (n <= 0) break;
    sent += static_cast<std::size_t>(n);
  }
  ::close(client);
#endif
}

}  // namespace studio::auto_builder::testing
