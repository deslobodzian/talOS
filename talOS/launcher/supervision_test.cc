// Launcher supervision: clear failures, isolated sessions, and exit-code
// propagation from critical nodes.
//
// Every session runs in an RAII ScopedTempDir with shell-stub nodes, so no two
// tests share state, ports, or shared memory. Stubs describe an empty graph
// unless a test explicitly exercises a failed probe.

#include <arpa/inet.h>
#include <fcntl.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/introspection/lock_file.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/launcher/testdata/first_exec.h"
#include "talOS/launcher/testdata/supervision_events.h"
#include "talOS/launcher/testdata/udp_ports.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/process/test_support.h"
#include "talOS/protocol/types.h"
#include "talOS/rtms/process_liveness.h"
#include "talOS/rtms/rtms.h"
#include "talOS/schema/identity.h"

namespace talos::launcher {
namespace {

using namespace std::chrono_literals;
using ::talos::launcher::testing::DescribingScript;
using ::talos::testing::ReadTextFile;
using ::talos::testing::RunfileFromEnv;
using ::talos::testing::ScopedTempDir;
using ::talos::testing::WriteTextFile;

// A session that ends on an event, not a duration, sets this to bound hangs.
constexpr int kHangSeconds = 20;
constexpr std::array<const char*, 3> kCoreNodes{"hardware_node", "alpha",
                                                "beta"};

// Stop trap paired with kLoopUntilStopped: exits 0 on SIGINT or SIGTERM and
// terminates the background sleep so it cannot linger or hold pipes open.
constexpr std::string_view kStopTrap =
    "trap 'p=${_sleep_pid:-$!}; [ -n \"$p\" ] && kill \"$p\" 2>/dev/null; "
    "exit 0' INT TERM\n";

// Tail that runs until stopped; only safe after an active INT/TERM trap.
constexpr std::string_view kLoopUntilStopped =
    "while :; do sleep 86400 </dev/null >/dev/null 2>&1 & _sleep_pid=$!; "
    "wait $_sleep_pid; done\n";

constexpr std::string_view kRunUntilStopped =
    "trap 'p=${_sleep_pid:-$!}; [ -n \"$p\" ] && kill \"$p\" 2>/dev/null; "
    "exit 0' INT TERM\n"
    "while :; do sleep 86400 </dev/null >/dev/null 2>&1 & _sleep_pid=$!; "
    "wait $_sleep_pid; done\n";

std::string ReadIfExists(const std::filesystem::path& path) {
  std::ifstream in{path, std::ios::binary};
  if (!in) return {};
  return {std::istreambuf_iterator<char>{in}, std::istreambuf_iterator<char>{}};
}

std::vector<std::string> ReadLines(const std::filesystem::path& path) {
  std::ifstream in{path};
  std::vector<std::string> lines;
  for (std::string line; std::getline(in, line);) lines.push_back(line);
  return lines;
}

std::string MemberTarget(std::string_view node) {
  if (node == "hardware_node") return "//talOS/bridge:hardware_node";
  if (node == "studio_bridge") return "//studio/bridge:studio_bridge";
  return "//example/" + std::string{node} + ":node";
}

introspect::Description EmptyDescription(std::string_view node) {
  introspect::Description d;
  d.name = std::string{node};
  d.target = MemberTarget(node);
  return d;
}

std::string NodeStubScript(std::string_view node, std::string_view body,
                           bool answers_describe = true) {
  if (answers_describe) return DescribingScript(EmptyDescription(node), body);
  return "#!/bin/sh\n"
         "for arg in \"$@\"; do\n"
         "  if [ \"$arg\" = \"--describe\" ]; then exit 1; fi\n"
         "done\n" +
         std::string{body};
}

std::string RecordLogArgThen(const std::string& record,
                             std::string_view ending) {
  return "prev=\"\"\nlog=\"\"\n"
         "for arg in \"$@\"; do\n"
         "  if [ \"$prev\" = \"--log\" ]; then log=\"$arg\"; fi\n"
         "  prev=\"$arg\"\n"
         "done\n"
         "echo \"$log\" >> " +
         record + "\n" + std::string{ending};
}

std::string TrappedRun(const std::string& record, std::string_view then) {
  return std::string{kStopTrap} + RecordLogArgThen(record, then);
}

std::string BridgeRun(const std::string& record, std::string_view then) {
  return std::string{kStopTrap} + "echo $$ >> " + record + "\n" +
         std::string{then};
}

std::string ManifestEntry(const std::string& manifest, std::string_view name) {
  const std::size_t start =
      manifest.find("\"name\": \"" + std::string{name} + "\"");
  if (start == std::string::npos) return {};
  return manifest.substr(start, manifest.find("\"runs\": [", start) - start);
}

std::vector<std::string> ManifestRuns(const std::string& manifest,
                                      std::string_view name) {
  const std::size_t node =
      manifest.find("\"name\": \"" + std::string{name} + "\"");
  if (node == std::string::npos) return {};
  const std::size_t start = manifest.find("\"runs\": [", node);
  if (start == std::string::npos) return {};
  const std::string runs =
      manifest.substr(start, manifest.find(']', start) - start);
  std::vector<std::string> out;
  for (std::size_t at = runs.find('{'); at != std::string::npos;
       at = runs.find('{', at + 1)) {
    out.push_back(runs.substr(at, runs.find('}', at) - at + 1));
  }
  return out;
}

int64_t EntryInteger(const std::string& entry, std::string_view key) {
  const std::string name = "\"" + std::string{key} + "\": ";
  const std::size_t at = entry.find(name);
  if (at == std::string::npos) return -1;
  return std::strtoll(entry.c_str() + at + name.size(), nullptr, 10);
}

bool HasReason(std::string_view run, std::string_view reason) {
  return run.find("\"reason\": \"" + std::string{reason} + "\"") !=
         std::string_view::npos;
}

bool IsRunning(std::string_view run) { return HasReason(run, "running"); }

std::chrono::nanoseconds SessionLength(const std::string& manifest) {
  const auto field = [&manifest](std::string_view key) -> int64_t {
    const std::string name = "\n  \"" + std::string{key} + "\": ";
    const std::size_t at = manifest.find(name);
    if (at == std::string::npos) return 0;
    return std::stoll(manifest.substr(at + name.size()));
  };
  return std::chrono::nanoseconds{field("end_wall_ns") -
                                  field("start_wall_ns")};
}

bool Running(const std::string& manifest) {
  return manifest.find("\n  \"end_wall_ns\": 0,") != std::string::npos;
}

bool Registered(std::string_view name, uint64_t session) {
  const auto registry = introspect::RegistryReader::open();
  if (!registry) return false;
  const auto nodes = registry->nodes();
  return std::any_of(nodes.begin(), nodes.end(), [&](const auto& node) {
    return node.name == name && node.session_id == session &&
           (node.flags & introspect::kFlagConstructing) == 0;
  });
}

bool RegisteredPid(std::string_view name, uint64_t session, pid_t pid) {
  if (pid <= 0 || ::kill(pid, 0) != 0) return false;
  const auto registry = introspect::RegistryReader::open();
  if (!registry) return false;
  const auto nodes = registry->nodes();
  return std::any_of(nodes.begin(), nodes.end(), [&](const auto& node) {
    return node.name == name && node.session_id == session &&
           node.pid == static_cast<uint64_t>(pid) &&
           node.heartbeat_monotonic_ns > 0 && node.dispatch_count > 0 &&
           (node.flags & introspect::kFlagConstructing) == 0;
  });
}

pid_t ParsePidLine(std::string_view line) {
  pid_t pid = 0;
  const auto [ptr, ec] =
      std::from_chars(line.data(), line.data() + line.size(), pid);
  if (ec != std::errc{} || ptr != line.data() + line.size() || pid <= 0) {
    return 0;
  }
  return pid;
}

[[nodiscard]] bool WaitFor(const std::stop_token& stop,
                           const std::function<bool()>& done,
                           std::chrono::steady_clock::duration bound =
                               std::chrono::seconds{kHangSeconds}) {
  const auto give_up = std::chrono::steady_clock::now() + bound;
  while (!stop.stop_requested() && !done() &&
         std::chrono::steady_clock::now() < give_up) {
    std::this_thread::sleep_for(2ms);
  }
  return !stop.stop_requested() && done();
}

[[nodiscard]] bool ObserveTwoPasses(const std::stop_token& stop,
                                    testing::SupervisionPasses& passes) {
  const uint64_t next = passes.Started() + 2;
  return WaitFor(stop, [&] {
    SupervisionWakeup::Wake();
    return passes.Started() >= next;
  });
}

[[nodiscard]] bool SessionEndedWhileHeld(const std::stop_token& stop) {
  (void)WaitFor(stop, [] {
    SupervisionWakeup::Wake();
    return false;
  });
  return stop.stop_requested();
}

// Self-cleaning test harness for Launcher supervision sessions.
struct SupervisionEnv {
  ScopedTempDir dir;
  LauncherOptions options;

  explicit SupervisionEnv(std::string_view robot_keys = {}) {
    options.session_id = GenerateSessionId();
    options.output_dir = dir.file("out").string();
    options.config_path = testing::WriteFixtureToml(dir, robot_keys);
    SetStub("hardware_node", "exit 0\n");
  }

  std::string file(std::string_view name) const {
    return dir.file(name).string();
  }
  std::string run_dir() const {
    return options.output_dir + "/" + std::to_string(options.session_id);
  }
  std::string manifest_path() const { return run_dir() + "/manifest.json"; }
  std::string talos_log_path() const {
    return run_dir() + "/" + std::string{kLauncherOutputFile};
  }
  std::string manifest() const { return ReadIfExists(manifest_path()); }
  std::string talos_log() const { return ReadIfExists(talos_log_path()); }

  std::string SetStub(std::string_view node, std::string_view body,
                      bool answers_describe = true) {
    const std::string path =
        testing::WriteStub(dir, std::string{node} + ".sh",
                           NodeStubScript(node, body, answers_describe));
    options.binary_overrides[MemberTarget(node)] = path;
    return path;
  }

  void SetStubs(std::initializer_list<std::string_view> nodes,
                std::string_view body) {
    for (const std::string_view node : nodes) SetStub(node, body);
  }

  std::string SetDescribedStub(std::string_view node,
                               const introspect::Description& desc,
                               std::string_view body) {
    const std::string path = testing::WriteStub(dir, std::string{node} + ".sh",
                                                DescribingScript(desc, body));
    options.binary_overrides[MemberTarget(node)] = path;
    return path;
  }

  void MakeAlphaNonCritical() {
    auto config = toml::parse_file(options.config_path);
    auto* alpha = config["subsystems"]["alpha"].as_table();
    alpha->erase("motors");
    alpha->insert_or_assign("critical", false);
    std::ofstream{options.config_path} << config;
  }

  void SetAlphaInt(std::string_view key, int value) {
    auto config = toml::parse_file(options.config_path);
    config["subsystems"]["alpha"].as_table()->insert_or_assign(key, value);
    std::ofstream{options.config_path} << config;
  }

  void SetNoDeadlines(int duration_s = 3600) {
    options.max_restarts = 0;
    options.duration_s = duration_s;
    options.heartbeat_periods = 1'000'000;
    options.heartbeat_startup_grace_ms = 3'600'000;
    options.construction_timeout = 1h;
  }

  void SetHourPlusDeadlines() {
    options.max_restarts = 0;
    options.duration_s = 1'000'000;
    options.heartbeat_periods = 10'000'000;
    options.heartbeat_startup_grace_ms = 1'000'000'000;
    options.construction_timeout = 1000h;
  }

  void UseDeliveryLoss(std::string_view node, std::string_view spec,
                       std::string_view prefix = {},
                       bool extra_log_null = false) {
    const std::string bin = RunfileFromEnv("TALOS_DELIVERY_LOSS_NODE");
    SetStub(node, std::string{prefix} + "exec " + bin + " " +
                      std::string{node} + " " + MemberTarget(node) + " " +
                      std::string{spec} +
                      (extra_log_null ? " --log /dev/null" : "") + " \"$@\"\n");
  }

  void UseHealthyRegisteringNodes() {
    for (const char* name : kCoreNodes) UseDeliveryLoss(name, "0,0,0,0,run");
  }

  int Run() const { return Launcher{options}.Run(); }

  int RunUntil(const std::function<bool(const std::string&)>& ready,
               std::string& seen) const {
    const std::string live = manifest_path();
    testing::SupervisionPasses passes;
    std::jthread stopper{[&](const std::stop_token& stop) {
      std::optional<uint64_t> stop_at;
      for (; !stop.stop_requested(); std::this_thread::sleep_for(2ms)) {
        if (!stop_at) {
          std::string text = ReadIfExists(live);
          if (!Running(text) || !ready(text)) continue;
          seen = std::move(text);
          stop_at = passes.Started() + 2;
        }
        if (passes.Started() >= *stop_at) {
          ::kill(::getpid(), SIGTERM);
          return;
        }
        SupervisionWakeup::Wake();
      }
    }};
    const int status = Run();
    stopper.request_stop();
    return status;
  }
};

// RAII systemd NOTIFY_SOCKET capture with optional WATCHDOG_USEC env binding.
class NotifySocket {
 public:
  explicit NotifySocket(const char* watchdog_usec = nullptr,
                        bool set_env = true)
      : set_env_(set_env) {
    fd_ = ::socket(AF_UNIX, SOCK_DGRAM, 0);
    if (fd_ < 0) return;
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::memcpy(addr.sun_path, path_.c_str(), path_.size() + 1);
    const auto len = static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) +
                                            path_.size() + 1);
    if (::bind(fd_, reinterpret_cast<const sockaddr*>(&addr), len) != 0) {
      ::close(fd_);
      fd_ = -1;
      return;
    }
    if (set_env_) {
      ::setenv("NOTIFY_SOCKET", path_.c_str(), 1);
      if (watchdog_usec != nullptr) {
        ::setenv("WATCHDOG_USEC", watchdog_usec, 1);
        set_watchdog_ = true;
      }
    }
  }
  ~NotifySocket() {
    if (set_env_) ::unsetenv("NOTIFY_SOCKET");
    if (set_watchdog_) ::unsetenv("WATCHDOG_USEC");
    if (fd_ >= 0) ::close(fd_);
    ::unlink(path_.c_str());
  }
  NotifySocket(const NotifySocket&) = delete;
  NotifySocket& operator=(const NotifySocket&) = delete;

  int fd() const { return fd_; }
  const std::string& path() const { return path_; }

  std::string Receive(int timeout_ms) const {
    pollfd ready{fd_, POLLIN, 0};
    if (::poll(&ready, 1, timeout_ms) <= 0) return {};
    char buffer[64];
    const auto size = ::recv(fd_, buffer, sizeof(buffer), 0);
    return size > 0 ? std::string(buffer, static_cast<std::size_t>(size))
                    : std::string{};
  }

  void Drain() const {
    while (!Receive(0).empty()) {
    }
  }

 private:
  testing::SocketDir dir_;
  std::string path_ = dir_.Path("notify");
  int fd_{-1};
  bool set_env_{false};
  bool set_watchdog_{false};
};

// Unlinks /alpha/event left behind by endpoint_drift_node after tests finish.
class DriftTopicCleanup : public ::testing::Environment {
 public:
  void TearDown() override {
    ::shm_unlink(ShmObjectName("/alpha/event").c_str());
  }
};
[[maybe_unused]] ::testing::Environment* const kDriftTopicCleanup =
    ::testing::AddGlobalTestEnvironment(new DriftTopicCleanup);

SupervisionEnv MakeConstructionEnv(int delay_ms) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.SetAlphaInt("construction_ms", delay_ms);
  env.options.binary_overrides["//example/alpha:node"] =
      RunfileFromEnv("TALOS_CONSTRUCTION_NODE");
  env.SetStub("beta", "exit 0\n");
  return env;
}

SupervisionEnv MakeEndpointEnv(bool drift) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.options.duration_s = kHangSeconds;
  env.SetAlphaInt("drift", drift ? 1 : 0);
  env.options.binary_overrides["//example/alpha:node"] =
      RunfileFromEnv("TALOS_ENDPOINT_DRIFT_NODE");
  env.SetStub("beta", "exit 0\n");
  return env;
}

SupervisionEnv MakeLaneEnv(std::string_view lane) {
  SupervisionEnv env = MakeEndpointEnv(false);
  env.options.simulation = true;
  env.options.remote = "127.0.0.1";
  std::tie(env.options.remote_port, env.options.local_port) =
      testing::TwoFreeUdpPorts();
  auto config = toml::parse_file(env.options.config_path);
  for (const char* name : {"alpha", "beta"})
    config["subsystems"][name].as_table()->erase("motors");
  config["subsystems"]["alpha"].as_table()->insert_or_assign("lane",
                                                             std::string{lane});
  std::ofstream{env.options.config_path} << config;
  env.options.binary_overrides["//talOS/bridge:hardware_node"] =
      RunfileFromEnv("TALOS_BRIDGE");
  return env;
}

std::pair<std::string, std::string> MismatchEnds(std::string_view text,
                                                 std::string_view member) {
  const std::string head =
      "[launcher] error: " + std::string{member} + " (pid ";
  const std::size_t at = text.find(head);
  if (at == std::string_view::npos) return {};
  const std::string_view line = text.substr(at, text.find('\n', at) - at);
  const auto between = [line](std::string_view open, std::string_view close) {
    const std::size_t from = line.find(open);
    if (from == std::string_view::npos) return std::string{};
    const std::size_t start = from + open.size();
    return std::string{line.substr(start, line.find(close, start) - start)};
  };
  return {between("live only: ", "; described only: "),
          between("; described only: ", "; ")};
}

// REQ-CONTRACT-11: live endpoints differing from the probe stop the session.
TEST(Supervision, LiveEndpointsThatDifferFromTheProbeStopTheSession) {
  {
    auto env = MakeEndpointEnv(true);
    EXPECT_EQ(env.Run(), 1);
    const std::string manifest = env.manifest();
    EXPECT_LT(SessionLength(manifest), std::chrono::seconds{kHangSeconds});
    const std::string alpha = ManifestEntry(manifest, "alpha");
    EXPECT_NE(alpha.find("\"endpoint_mismatch\": true"), std::string::npos)
        << alpha;
  }

  auto allowed = MakeEndpointEnv(true);
  allowed.options.allow_graph_errors = true;
  allowed.options.simulation = true;
  std::string seen;
  EXPECT_NE(allowed.RunUntil(
                [](const std::string& live) {
                  return ManifestEntry(live, "alpha")
                             .find("\"endpoint_mismatch\": true") !=
                         std::string::npos;
                },
                seen),
            1);
  ASSERT_FALSE(seen.empty()) << "no running session recorded the mismatch";
  const std::string manifest = allowed.manifest();
  const std::string alpha = ManifestEntry(manifest, "alpha");
  EXPECT_NE(alpha.find("\"endpoint_mismatch\": true"), std::string::npos)
      << alpha;
  const auto runs = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(runs.size(), 1u) << manifest;
  EXPECT_NE(runs[0].find("\"reason\": \"stop"), std::string::npos) << runs[0];
}

TEST(Supervision, LiveEndpointMismatchStopsOnlyANonCriticalMember) {
  auto env = MakeEndpointEnv(true);
  env.MakeAlphaNonCritical();
  env.options.max_restarts = 5;
  env.SetStub("beta", "exec sleep 30\n");
  std::string seen;
  EXPECT_NE(
      env.RunUntil(
          [](const std::string& live) {
            return ManifestEntry(live, "alpha").find("\"exit_signal\": 9") !=
                   std::string::npos;
          },
          seen),
      1);
  ASSERT_FALSE(seen.empty()) << "no running session recorded alpha's kill";
  const auto killed = ManifestEntry(seen, "alpha");
  EXPECT_NE(killed.find("\"retry_at_monotonic_ns\": 0"), std::string::npos)
      << killed;
  const std::string manifest = env.manifest();
  const auto alpha = ManifestEntry(manifest, "alpha");
  EXPECT_NE(alpha.find("\"endpoint_mismatch\": true"), std::string::npos)
      << alpha;
  EXPECT_NE(alpha.find("\"exit_signal\": 9"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"restart_count\": 0"), std::string::npos) << alpha;
  const auto beta = ManifestRuns(manifest, "beta");
  ASSERT_EQ(beta.size(), 1u) << manifest;
  EXPECT_TRUE(HasReason(beta[0], "stop")) << beta[0];
}

// REQ-CONTRACT-11
TEST(Supervision, ACriticalMembersRestartThatDiffersIsOnlyReported) {
  auto env = MakeEndpointEnv(false);
  env.options.max_restarts = 2;
  env.SetStubs({"hardware_node", "beta"}, "exec sleep 30\n");
  const uint64_t session = env.options.session_id;
  const std::string config_path = env.options.config_path;
  const auto alpha_pid = [session]() -> pid_t {
    const auto registry = introspect::RegistryReader::open();
    if (!registry) return 0;
    for (const auto& node : registry->nodes()) {
      if (node.name == "alpha" && node.session_id == session &&
          (node.flags & introspect::kFlagConstructing) == 0 &&
          ::kill(static_cast<pid_t>(node.pid), 0) == 0) {
        return static_cast<pid_t>(node.pid);
      }
    }
    return 0;
  };
  pid_t first = 0;
  std::string seen;
  const int status = env.RunUntil(
      [&](const std::string& live) {
        if (first == 0) {
          first = alpha_pid();
          if (first == 0) return false;
          auto config = toml::parse_file(config_path);
          config["subsystems"]["alpha"].as_table()->insert_or_assign("drift",
                                                                     1);
          const std::string staged = config_path + ".drift";
          std::ofstream{staged} << config;
          std::filesystem::rename(staged, config_path);
          ::kill(first, SIGKILL);
          return false;
        }
        const pid_t now = alpha_pid();
        return now != 0 && now != first &&
               ManifestRuns(live, "alpha").size() == 2 &&
               ManifestEntry(live, "alpha")
                       .find("\"endpoint_mismatch\": true") !=
                   std::string::npos;
      },
      seen);
  EXPECT_NE(status, 1);
  ASSERT_FALSE(seen.empty()) << "no running session recorded the restart's "
                                "mismatch";
  const std::string manifest = env.manifest();
  const auto alpha = ManifestEntry(manifest, "alpha");
  EXPECT_NE(alpha.find("\"endpoint_mismatch\": true"), std::string::npos)
      << alpha;
  EXPECT_NE(alpha.find("\"restart_count\": 1"), std::string::npos) << alpha;
  const auto runs = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(runs.size(), 2u) << manifest;
  EXPECT_NE(runs[1].find("\"reason\": \"stop"), std::string::npos) << runs[1];
  const auto beta = ManifestRuns(manifest, "beta");
  ASSERT_EQ(beta.size(), 1u) << manifest;
  EXPECT_TRUE(HasReason(beta[0], "stop")) << beta[0];
}

TEST(Supervision, LiveEndpointsThatMatchTheProbeAreNotReported) {
  auto env = MakeEndpointEnv(false);
  const uint64_t session = env.options.session_id;
  std::string seen;
  env.RunUntil(
      [session](const std::string&) { return Registered("alpha", session); },
      seen);
  ASSERT_FALSE(seen.empty()) << "alpha's row was never constructed";
  const auto alpha = ManifestEntry(env.manifest(), "alpha");
  EXPECT_NE(alpha.find("\"endpoint_mismatch\": false"), std::string::npos)
      << alpha;
}

// REQ-SAFE-14, REQ-CONTRACT-11
TEST(Supervision, AnEndDifferingOnlyInAnArmingAttributeIsAMismatch) {
  struct Row {
    std::string_view lane;
    std::string_view topic;
    std::string_view attribute;
    bool probe_has_it;
  };
  for (const Row& row : {
           Row{"armed_in_probe", "/beta/target/teleop", ", operator_arming",
               true},
           Row{"armed_live", "/beta/target/teleop", ", operator_arming", false},
           Row{"driver_station_live", "/hw/state/driver_station",
               ", internal_driver_station", true},
       }) {
    SCOPED_TRACE(std::string{row.lane});
    auto env = MakeLaneEnv(row.lane);
    ::testing::internal::CaptureStderr();
    EXPECT_EQ(env.Run(), 1);
    const std::string stderr_text = ::testing::internal::GetCapturedStderr();
    const auto [live, described] = MismatchEnds(stderr_text, "alpha");
    const std::string& with = row.probe_has_it ? described : live;
    const std::string& without = row.probe_has_it ? live : described;
    EXPECT_NE(without.find(std::string{" "} + std::string{row.topic} + " ("),
              std::string::npos)
        << stderr_text;
    EXPECT_EQ(std::count(without.begin(), without.end(), '('), 1)
        << stderr_text;
    EXPECT_TRUE(without.ends_with(")")) << stderr_text;
    const std::string bare =
        without.ends_with(")") ? without.substr(0, without.size() - 1) : "";
    EXPECT_EQ(with, bare + std::string{row.attribute} + ")") << stderr_text;
    const std::string manifest = env.manifest();
    EXPECT_LT(SessionLength(manifest), std::chrono::seconds{kHangSeconds});
    EXPECT_NE(
        ManifestEntry(manifest, "alpha").find("\"endpoint_mismatch\": true"),
        std::string::npos)
        << manifest;
  }

  auto env = MakeLaneEnv("armed");
  const uint64_t session = env.options.session_id;
  std::string seen;
  ::testing::internal::CaptureStderr();
  env.RunUntil(
      [session](const std::string&) { return Registered("alpha", session); },
      seen);
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  ASSERT_FALSE(seen.empty()) << "alpha's row was never constructed";
  EXPECT_EQ(stderr_text.find("live endpoints differ"), std::string::npos)
      << stderr_text;
  EXPECT_NE(ManifestEntry(env.manifest(), "alpha")
                .find("\"endpoint_mismatch\": false"),
            std::string::npos);
}

// REQ-OPS-05
TEST(Supervision, HeartbeatingConstructorStillHasAFiniteDeadline) {
  auto env = MakeConstructionEnv(60000);
  env.options.heartbeat_startup_grace_ms = 2000;
  env.options.construction_timeout = 3000ms;
  env.options.duration_s = kHangSeconds;
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  env.options.supervision_clock = clock.clock();
  const uint64_t session = env.options.session_id;
  testing::SupervisionPasses passes;
  bool observed_constructing = false;
  bool alive_past_grace = false;
  bool ended_while_held = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    const auto constructing_heartbeat = [&]() -> std::optional<int64_t> {
      const auto registry = introspect::RegistryReader::open();
      if (!registry) return std::nullopt;
      for (const auto& node : registry->nodes()) {
        if (node.name == "alpha" && node.session_id == session &&
            (node.flags & introspect::kFlagConstructing) != 0 &&
            ::kill(static_cast<pid_t>(node.pid), 0) == 0) {
          return node.heartbeat_monotonic_ns;
        }
      }
      return std::nullopt;
    };
    if (!WaitFor(stop, [&] { return constructing_heartbeat().has_value(); }) ||
        !ObserveTwoPasses(stop, passes)) {
      return;
    }
    clock.HoldAt(start + 1800ms);
    if (!ObserveTwoPasses(stop, passes)) return;
    const auto beat_at_1800 = constructing_heartbeat();
    if (!beat_at_1800) return;
    if (!WaitFor(stop,
                 [&] {
                   const auto beat = constructing_heartbeat();
                   return beat && *beat > *beat_at_1800;
                 }) ||
        !ObserveTwoPasses(stop, passes)) {
      return;
    }
    observed_constructing = true;
    clock.HoldAt(start + 2200ms);
    if (!ObserveTwoPasses(stop, passes)) return;
    alive_past_grace = constructing_heartbeat().has_value();
    clock.HoldAt(start + env.options.construction_timeout);
    ended_while_held = SessionEndedWhileHeld(stop);
  }};
  EXPECT_NE(env.Run(), 0);
  driver.request_stop();
  driver.join();
  EXPECT_TRUE(observed_constructing)
      << "alpha never published a moving construction heartbeat";
  EXPECT_TRUE(alive_past_grace)
      << "alpha did not stay alive past startup grace";
  EXPECT_TRUE(ended_while_held)
      << "the session did not end at the construction deadline";
  const std::string manifest = env.manifest();
  EXPECT_NE(ManifestEntry(manifest, "alpha").find("\"restart_count\": 0"),
            std::string::npos)
      << manifest;
  const auto history = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(history.size(), 1u) << manifest;
  EXPECT_TRUE(HasReason(history[0], "construction_deadline")) << history[0];
}

TEST(Supervision, ConstructorFailureExitsNonzeroAndIsReported) {
  auto env = MakeConstructionEnv(-1);
  env.options.duration_s = kHangSeconds;
  EXPECT_NE(env.Run(), 0);
  const auto entry = ManifestEntry(env.manifest(), "alpha");
  EXPECT_NE(entry.find("\"exit_code\": 1"), std::string::npos) << entry;
}

TEST(Supervision, StoppedEventLogReachesTheLiveManifest) {
  auto env = MakeConstructionEnv(0);
  auto config = toml::parse_file(env.options.config_path);
  config["robot"].as_table()->insert_or_assign("log_max_bytes", 2);
  std::ofstream{env.options.config_path} << config;
  env.options.duration_s = kHangSeconds;
  std::string seen;
  EXPECT_EQ(
      env.RunUntil(
          [](const std::string& live) {
            return ManifestEntry(live, "alpha").find("\"log_capped\": true") !=
                   std::string::npos;
          },
          seen),
      0);
  ASSERT_FALSE(seen.empty()) << "no live manifest recorded the capped log";
  const auto live = ManifestEntry(seen, "alpha");
  EXPECT_NE(live.find("\"recorder_failed\": false"), std::string::npos) << live;
  std::uintmax_t kept = 0;
  for (const auto& file : std::filesystem::directory_iterator{env.run_dir()}) {
    if (file.path().filename().string().starts_with("alpha.tlog"))
      kept += file.file_size();
  }
  EXPECT_LE(kept, 1u) << "alpha's event log kept more than its share";
}

// REQ-OPS-43, REQ-OPS-16, REQ-RT-19
TEST(Supervision, DeliveryLossOfEachRunReachesTheManifest) {
  SupervisionEnv env;
  env.options.allow_graph_errors = true;
  env.options.simulation = true;
  env.options.duration_s = kHangSeconds;
  env.UseDeliveryLoss("hardware_node", "0,0,0,4,run");
  env.UseDeliveryLoss("alpha", "3,1,2,0,exit 5,4,7,0,run");
  env.UseDeliveryLoss("beta", "0,0,0,0,run");
  const uint64_t session = env.options.session_id;
  std::string seen;
  EXPECT_EQ(env.RunUntil(
                [session](const std::string& live) {
                  const auto runs = ManifestRuns(live, "alpha");
                  return runs.size() == 2 &&
                         runs[1].find("\"wake_failures\": 5,") !=
                             std::string::npos &&
                         ManifestEntry(live, "hardware_node")
                                 .find("\"requests_skipped\": 4,\n") !=
                             std::string::npos &&
                         Registered("beta", session);
                },
                seen),
            0);
  ASSERT_FALSE(seen.empty()) << "no live manifest carried every count";
  const std::string manifest = env.manifest();

  const auto alpha = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(alpha.size(), 2u) << manifest;
  EXPECT_NE(
      alpha[0].find("\"reason\": \"crash\", \"stopped_by_session\": false, "
                    "\"wake_failures\": 3, \"stalled_arms\": 1, "
                    "\"wake_fallbacks\": 2, \"requests_skipped\": 0}"),
      std::string::npos)
      << alpha[0];
  EXPECT_NE(alpha[1].find("\"wake_failures\": 5, \"stalled_arms\": 4, "
                          "\"wake_fallbacks\": 7, \"requests_skipped\": 0}"),
            std::string::npos)
      << alpha[1];
  const auto alpha_entry = ManifestEntry(manifest, "alpha");
  for (const char* sum : {"\"wake_failures\": 8,\n", "\"stalled_arms\": 5,\n",
                          "\"wake_fallbacks\": 9,\n"}) {
    EXPECT_NE(alpha_entry.find(sum), std::string::npos)
        << sum << " in " << alpha_entry;
  }
  const auto beta = ManifestEntry(manifest, "beta");
  for (const char* zero :
       {"\"wake_failures\": 0,\n", "\"stalled_arms\": 0,\n",
        "\"wake_fallbacks\": 0,\n", "\"requests_skipped\": 0,\n"}) {
    EXPECT_NE(beta.find(zero), std::string::npos) << zero << " in " << beta;
  }
  const auto bridge = ManifestEntry(manifest, "hardware_node");
  EXPECT_NE(bridge.find("\"requests_skipped\": 4,\n"), std::string::npos)
      << bridge;
  EXPECT_NE(bridge.find("\"requests_skipped_by_subsystem\": {\"alpha\": 4}"),
            std::string::npos)
      << bridge;
}

// REQ-OPS-43
TEST(Supervision, DeliveryLossDuringTheStopReachesTheFinalManifest) {
  SupervisionEnv env;
  env.options.allow_graph_errors = true;
  env.options.simulation = true;
  env.options.duration_s = kHangSeconds;
  env.UseDeliveryLoss("hardware_node", "0,0,0,6,stop");
  env.UseDeliveryLoss("alpha", "2,1,3,0,stop");
  env.UseDeliveryLoss("beta", "0,0,0,0,run");
  const uint64_t session = env.options.session_id;
  std::string seen;
  EXPECT_EQ(env.RunUntil(
                [session](const std::string&) {
                  return Registered("alpha", session) &&
                         Registered("hardware_node", session) &&
                         Registered("beta", session);
                },
                seen),
            0);
  ASSERT_FALSE(seen.empty()) << "a stub never registered";
  const std::string manifest = env.manifest();
  const auto alpha = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(alpha.size(), 1u) << manifest;
  EXPECT_NE(
      alpha[0].find("\"reason\": \"stop\", \"stopped_by_session\": false, "
                    "\"wake_failures\": 2, \"stalled_arms\": 1, "
                    "\"wake_fallbacks\": 3, \"requests_skipped\": 0}"),
      std::string::npos)
      << alpha[0];
  const auto bridge = ManifestEntry(manifest, "hardware_node");
  EXPECT_NE(bridge.find("\"requests_skipped_by_subsystem\": {\"alpha\": 6}"),
            std::string::npos)
      << bridge;
}

// REQ-OPS-52
TEST(Supervision, ALogGapInTheRowMarksTheMemberThoughItsLogHasNoGapRecord) {
  SupervisionEnv env;
  env.options.simulation = true;
  env.options.duration_s = kHangSeconds;
  env.UseDeliveryLoss("hardware_node", "0,0,0,0,run");
  env.UseDeliveryLoss("alpha", "0,0,0,0,gap");
  env.UseDeliveryLoss("beta", "0,0,0,0,gapexit 0,0,0,0,run");
  std::string seen;
  ::testing::internal::CaptureStderr();
  const int status = env.RunUntil(
      [](const std::string& live) {
        return ManifestEntry(live, "alpha").find("\"log_gap\": true") !=
                   std::string::npos &&
               ManifestRuns(live, "beta").size() == 2 &&
               ManifestEntry(live, "beta").find("\"log_gap\": true") !=
                   std::string::npos;
      },
      seen);
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(status, 0);
  ASSERT_FALSE(seen.empty()) << "no live manifest carried both gaps";
  const std::string manifest = env.manifest();
  for (const char* name : {"alpha", "beta"}) {
    const auto entry = ManifestEntry(manifest, name);
    EXPECT_NE(entry.find("\"log_gap\": true"), std::string::npos) << entry;
    EXPECT_NE(entry.find("\"recorder_failed\": true"), std::string::npos)
        << entry;
    EXPECT_NE(entry.find("\"recorder_failed_logs\": []"), std::string::npos)
        << entry;
    const std::string expected_gap =
        "\"gap_logs\": [\"" + env.run_dir() + "/" + name + ".tlog\"]";
    EXPECT_NE(entry.find(expected_gap), std::string::npos) << entry;
  }
  std::vector<std::string> named;
  std::istringstream text{stderr_text};
  for (std::string line; std::getline(text, line);) {
    if (line.find("lost records") == std::string::npos) continue;
    const std::size_t at = line.rfind('/');
    named.push_back(at == std::string::npos
                        ? line
                        : line.substr(at + 1, line.find(' ', at) - at - 1));
  }
  std::sort(named.begin(), named.end());
  EXPECT_EQ(named, (std::vector<std::string>{"alpha.tlog", "beta.tlog"}))
      << stderr_text;
  for (const char* log : {"/alpha.tlog", "/beta.tlog"}) {
    EXPECT_FALSE(std::filesystem::exists(env.run_dir() + log)) << log;
  }
}

// REQ-OPS-14
TEST(Supervision, RecorderFailedLogsTrackEveryRunAcrossRestarts) {
  auto env = MakeConstructionEnv(0);
  env.options.simulation = true;
  env.options.max_restarts = 2;
  env.options.duration_s = kHangSeconds;
  env.UseDeliveryLoss("hardware_node", "0,0,0,0,run");
  env.UseDeliveryLoss("beta", "0,0,0,0,run");
  const std::string real_node =
      env.options.binary_overrides["//example/alpha:node"];
  const std::string wrapper = env.file("rec_failed_alpha.sh");
  WriteTextFile(
      wrapper,
      "#!/bin/sh\n"
      "for arg in \"$@\"; do\n"
      "  if [ \"$arg\" = \"--describe\" ]; then\n"
      "    exec \"" +
          real_node +
          "\" \"$@\"\n"
          "  fi\n"
          "done\n"
          "log=\"\"\nprev=\"\"\n"
          "for arg in \"$@\"; do\n"
          "  if [ \"$prev\" = \"--log\" ]; then log=\"$arg\"; break; fi\n"
          "  prev=\"$arg\"\n"
          "done\n"
          "mkdir -p \"$log\"\n"
          "case \"$log\" in\n"
          "  *.restart*) exec \"" +
          real_node +
          "\" \"$@\" ;;\n"
          "  *)\n"
          "    parent=$$\n"
          "    manifest=\"$(dirname \"$log\")/manifest.json\"\n"
          "    (\n"
          "      i=0\n"
          "      while [ $i -lt 200 ]; do\n"
          "        if grep -q '\"recorder_failed_logs\": \\[\"' \"$manifest\" "
          "2>/dev/null; then\n"
          "          kill -9 $parent 2>/dev/null\n"
          "          exit 0\n"
          "        fi\n"
          "        sleep 0.02\n"
          "        i=$((i + 1))\n"
          "      done\n"
          "    ) &\n"
          "    exec \"" +
          real_node + "\" \"$@\"\n    ;;\nesac\n");
  ASSERT_EQ(::chmod(wrapper.c_str(), 0755), 0);
  env.options.binary_overrides["//example/alpha:node"] = wrapper;

  std::string seen;
  ::testing::internal::CaptureStderr();
  const int status = env.RunUntil(
      [](const std::string& live) {
        const std::string alpha = ManifestEntry(live, "alpha");
        const std::size_t key = alpha.find("\"recorder_failed_logs\": [");
        if (key == std::string::npos) return false;
        const std::size_t end = alpha.find(']', key);
        if (end == std::string::npos) return false;
        const std::string arr = alpha.substr(key, end - key + 1);
        return arr.find("alpha.tlog") != std::string::npos &&
               arr.find("alpha.restart1.tlog") != std::string::npos;
      },
      seen);
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(status, 1);
  ASSERT_FALSE(seen.empty())
      << "live manifest never recorded both runs in recorder_failed_logs";
  const auto alpha = ManifestEntry(env.manifest(), "alpha");
  const std::string expected = "\"recorder_failed_logs\": [\"" + env.run_dir() +
                               "/alpha.tlog\", \"" + env.run_dir() +
                               "/alpha.restart1.tlog\"]";
  EXPECT_NE(alpha.find(expected), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"recorder_failed\": true"), std::string::npos)
      << alpha;
  std::size_t warnings = 0;
  for (std::size_t pos = 0;
       (pos = stderr_text.find("failed; the rest of this run is not recorded",
                               pos)) != std::string::npos;
       ++warnings, ++pos) {
  }
  EXPECT_EQ(warnings, 1u) << stderr_text;
}

// REQ-OPS-43
TEST(Supervision, AnEarlierRunsRowWithTheSamePidIsNotTheRunsCounts) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.options.duration_s = kHangSeconds;
  const std::string pid_file = env.file("pid");
  const std::string go_file = env.file("go");
  env.SetStub("alpha", "echo $$ > " + pid_file + "\nwhile [ ! -e " + go_file +
                           " ]; do sleep 0.01; done\nexit 0\n");
  env.SetStub("beta", "exit 0\n");
  const int64_t before = introspect::monotonic_now_ns();
  std::atomic<bool> planted{false};
  std::jthread plant{[&, session_id = env.options.session_id](
                         const std::stop_token& stop) {
    pid_t pid = 0;
    (void)WaitFor(stop, [&] {
      std::ifstream input{pid_file};
      return static_cast<bool>(input >> pid) && pid > 0;
    });
    if (pid <= 0) return;
    {
      introspect::NodeRegistration registration{
          {"alpha", "//example/alpha:node", session_id, 0}};
      introspect::RegistryMapping mapping;
      for (auto& row : mapping.header()->nodes) {
        if (row.state.load(std::memory_order_acquire) !=
                static_cast<uint64_t>(introspect::SlotState::ACTIVE) ||
            row.session_id != session_id ||
            row.pid != static_cast<uint64_t>(::getpid())) {
          continue;
        }
        row.state.store(static_cast<uint64_t>(introspect::SlotState::CLAIMING),
                        std::memory_order_release);
        row.pid = static_cast<uint64_t>(pid);
        row.pid_start = 0;
        row.heartbeat_monotonic_ns.store(before);
        row.wake_failures.store(3);
        row.stalled_arms.store(1);
        row.wake_fallbacks.store(2);
        row.state.store(static_cast<uint64_t>(introspect::SlotState::FREE),
                        std::memory_order_release);
        planted = true;
        break;
      }
    }
    WriteTextFile(go_file, "go\n");
  }};
  env.Run();
  plant.request_stop();
  plant.join();
  ASSERT_TRUE(planted) << "no row to leave behind";
  const std::string manifest = env.manifest();
  const auto alpha = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(alpha.size(), 1u) << manifest;
  const auto alpha_entry = ManifestEntry(manifest, "alpha");
  for (const char* key :
       {"\"wake_failures\"", "\"stalled_arms\"", "\"wake_fallbacks\"",
        "\"requests_skipped\"", "\"requests_skipped_by_subsystem\""}) {
    EXPECT_EQ(alpha_entry.find(key), std::string::npos) << alpha_entry;
    EXPECT_EQ(alpha[0].find(key), std::string::npos) << alpha[0];
  }
}

// REQ-OPS-05, REQ-OPS-43
TEST(Supervision, AnEarlierRunsActiveRowIsNotTheRunsRow) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.options.duration_s = kHangSeconds;
  testing::SteppedClock clock;
  env.options.supervision_clock = clock.clock();
  const testing::SteppedClock::ReleaseOnExit release{clock};
  const std::string pid_file = env.file("pid");
  const std::string go_file = env.file("go");
  env.SetStub("alpha", "echo $$ > " + pid_file + ".tmp && mv " + pid_file +
                           ".tmp " + pid_file + "\nwhile [ ! -e " + go_file +
                           " ]; do sleep 0.01; done\nexit 0\n");
  env.SetStub("beta", "exit 0\n");
  const int64_t before = introspect::monotonic_now_ns();
  testing::SupervisionPasses passes;
  bool planted = false;
  bool passed = false;
  std::jthread driver{[&, session_id = env.options.session_id](
                          const std::stop_token& stop) {
    pid_t pid = 0;
    (void)WaitFor(stop, [&] {
      std::ifstream input{pid_file};
      return static_cast<bool>(input >> pid) && pid > 0;
    });
    introspect::RegistryMapping mapping;
    const auto plant = [&](int64_t heartbeat, uint64_t wake_failures) {
      const introspect::NodeRegistration registration{
          {"alpha", "//example/alpha:node", session_id, 0}};
      auto& rows = mapping.header()->nodes;
      for (auto& row : rows) {
        if (row.state.load(std::memory_order_acquire) !=
                static_cast<uint64_t>(introspect::SlotState::ACTIVE) ||
            row.session_id != session_id ||
            row.pid != static_cast<uint64_t>(::getpid())) {
          continue;
        }
        row.state.store(static_cast<uint64_t>(introspect::SlotState::CLAIMING),
                        std::memory_order_release);
        row.pid = static_cast<uint64_t>(pid);
        row.pid_start = 0;
        row.flags.store(0, std::memory_order_release);
        row.heartbeat_monotonic_ns.store(heartbeat);
        row.dispatch_count.store(7);
        row.wake_failures.store(wake_failures);
        row.state.store(static_cast<uint64_t>(introspect::SlotState::ACTIVE),
                        std::memory_order_release);
        return static_cast<std::ptrdiff_t>(&row - &rows[0]);
      }
      return std::ptrdiff_t{-1};
    };
    const std::ptrdiff_t earlier = pid > 0 ? plant(before, 3) : -1;
    const std::ptrdiff_t own =
        earlier >= 0 ? plant(introspect::monotonic_now_ns(), 0) : -1;
    planted = earlier >= 0 && own > earlier;
    passed = planted;
    for (int step = 0; passed && step < 15; ++step) {
      auto& row = mapping.header()->nodes[own];
      row.dispatch_count.fetch_add(1);
      row.heartbeat_monotonic_ns.store(introspect::monotonic_now_ns());
      clock.Advance(400ms);
      passed = ObserveTwoPasses(stop, passes);
    }
    WriteTextFile(go_file, "go\n");
    for (const std::ptrdiff_t row : {earlier, own}) {
      if (row >= 0) {
        mapping.header()->nodes[row].state.store(
            static_cast<uint64_t>(introspect::SlotState::FREE),
            std::memory_order_release);
      }
    }
  }};
  env.Run();
  driver.join();
  ASSERT_TRUE(planted) << "no rows to plant";
  EXPECT_TRUE(passed) << "the supervision passes did not run";
  const auto alpha = ManifestRuns(env.manifest(), "alpha");
  ASSERT_EQ(alpha.size(), 1u);
  EXPECT_TRUE(HasReason(alpha[0], "exit")) << alpha[0];
  EXPECT_EQ(alpha[0].find("\"wake_failures\": 3"), std::string::npos)
      << alpha[0];
}

struct StrictReport {
  int status{-1};
  std::string stderr_text;
};

StrictReport RunStrictReport(const ScopedTempDir& dir,
                             const std::string& session_dir) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles{
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error)};
  if (!runfiles) return {};
  for (const auto& [key, value] : runfiles->EnvVars())
    ::setenv(key.c_str(), value.c_str(), 1);
  const char* report = std::getenv("TALOS_SESSION_REPORT");
  if (report == nullptr) return {};
  const std::string errors = dir.file("strict_report.stderr").string();
  const std::string command = "'" + runfiles->Rlocation(report) +
                              "' --strict '" + session_dir +
                              "' >/dev/null 2>'" + errors + "'";
  const int status = std::system(command.c_str());
  return {.status = WIFEXITED(status) ? WEXITSTATUS(status) : -1,
          .stderr_text = ReadIfExists(errors)};
}

// REQ-OPS-43, REQ-RT-19
TEST(Supervision, AWakeLostOnAByteTopicFailsTheStrictReport) {
#if defined(__SANITIZE_ADDRESS__)
  GTEST_SKIP() << "ASan runtime calls pipe() while byte_wake_loss exhausts "
                  "RLIMIT_NOFILE";
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
  GTEST_SKIP() << "ASan runtime calls pipe() while byte_wake_loss exhausts "
                  "RLIMIT_NOFILE";
#endif
#endif
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.options.duration_s = kHangSeconds;
  env.UseDeliveryLoss("hardware_node", "0,0,0,0,run");
  env.UseDeliveryLoss("beta", "0,0,0,0,run");
  env.options.binary_overrides["//example/alpha:node"] =
      RunfileFromEnv("TALOS_BYTE_WAKE_LOSS_NODE");
  const uint64_t session = env.options.session_id;
  std::string seen;
  EXPECT_EQ(env.RunUntil(
                [session](const std::string& live) {
                  return ManifestEntry(live, "alpha")
                                 .find("\"wake_failures\": 1,\n") !=
                             std::string::npos &&
                         Registered("hardware_node", session) &&
                         Registered("beta", session);
                },
                seen),
            0);
  ASSERT_FALSE(seen.empty()) << "no live manifest carried alpha's lost wake";
  const StrictReport report = RunStrictReport(env.dir, env.run_dir());
  EXPECT_EQ(report.status, 2) << report.stderr_text;
  EXPECT_NE(report.stderr_text.find(
                "session_report: strict: alpha: wake_failures=1\n"),
            std::string::npos)
      << report.stderr_text;
}

TEST(Supervision,
     NonCriticalDescribeFailureWarnsAndRestartsWithoutBlockingPeers) {
  SupervisionEnv env;
  env.MakeAlphaNonCritical();
  const std::string runs = env.file("runs");
  env.SetStub(
      "alpha",
      RecordLogArgThen(runs,
                       "case \"$log\" in *restart1.tlog) exit 0;; esac\n"
                       "exit 3\n"),
      /*answers_describe=*/false);
  env.SetStub("beta", "exit 0\n");
  const auto config = config::ParseRobotConfig(env.options.config_path);
  std::vector<NodeDescription> described;
  const auto findings =
      DescribeGraph(DiscoverNodes(config, env.options), env.options, described);
  EXPECT_FALSE(naming::HasError(findings));
  EXPECT_TRUE(std::any_of(findings.begin(), findings.end(), [](const auto& d) {
    return d.subject == "alpha" && d.severity == naming::Severity::WARNING;
  }));
  EXPECT_EQ(env.Run(), 0);
  EXPECT_EQ(ReadLines(runs).size(), 2u);
  EXPECT_NE(ManifestEntry(env.manifest(), "beta").find("\"exit_code\": 0"),
            std::string::npos);
}

// REQ-SAFE-29
TEST(Supervision, CriticalCleanExitRestarts) {
  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  const std::string runs = env.file("runs");
  const std::string peers = env.file("peers");
  env.SetStubs({"hardware_node", "beta"}, TrappedRun(peers, kLoopUntilStopped));
  env.SetStub("alpha",
              TrappedRun(runs, "case \"$log\" in *alpha.tlog) exit 0;; esac\n" +
                                   std::string{kLoopUntilStopped}));
  std::string seen;
  EXPECT_EQ(env.RunUntil(
                [&](const std::string&) {
                  return ReadLines(runs).size() == 2 &&
                         ReadLines(peers).size() == 2;
                },
                seen),
            0);
  ASSERT_FALSE(seen.empty()) << "alpha never restarted";
  EXPECT_EQ(ReadLines(runs),
            (std::vector<std::string>{env.run_dir() + "/alpha.tlog",
                                      env.run_dir() + "/alpha.restart1.tlog"}));
  const std::string manifest = env.manifest();
  EXPECT_NE(ManifestEntry(manifest, "alpha").find("\"restart_count\": 1"),
            std::string::npos);
  const auto history = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(history.size(), 2u) << manifest;
  const long long restarted_pid = std::strtoll(
      history[1].c_str() + std::string_view{"{\"pid\": "}.size(), nullptr, 10);
  ASSERT_GT(restarted_pid, 0) << history[1];
  const std::string output = env.talos_log();
  EXPECT_NE(output.find("alpha (pid " + std::to_string(restarted_pid) + ","),
            std::string::npos)
      << output;
}

// REQ-SAFE-29
TEST(Supervision, CriticalCleanExitRestartsWhileRestartedPeerRuns) {
  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  const std::string hw_restarted = env.file("hw");
  const std::string alpha_restarted = env.file("alpha");
  const std::string beta_runs = env.file("beta");
  const auto restart_once_then_signal = [](const std::string& marker) {
    return std::string{kStopTrap} +
           "prev=\"\"\nlog=\"\"\n"
           "for arg in \"$@\"; do\n"
           "  if [ \"$prev\" = \"--log\" ]; then log=\"$arg\"; fi\n"
           "  prev=\"$arg\"\n"
           "done\n"
           "case \"$log\" in\n"
           "  *restart1.tlog) : > " +
           marker + "\n" + std::string{kLoopUntilStopped} +
           " ;;\n  *) exit 0 ;;\nesac\n";
  };
  env.SetStub("hardware_node", restart_once_then_signal(hw_restarted));
  env.SetStub("alpha", restart_once_then_signal(alpha_restarted));
  env.SetStub("beta",
              TrappedRun(beta_runs,
                         "case \"$log\" in\n  *beta.tlog)\n"
                         "    while [ ! -f " +
                             hw_restarted + " ] || [ ! -f " + alpha_restarted +
                             " ]; do sleep 0.01; done\n"
                             "    exit 0 ;;\nesac\n" +
                             std::string{kLoopUntilStopped}));
  std::string seen;
  EXPECT_EQ(env.RunUntil(
                [&](const std::string& live) {
                  if (ReadLines(beta_runs).size() >= 2) return true;
                  const auto beta = ManifestEntry(live, "beta");
                  return beta.find("\"exit_code\": 0") != std::string::npos &&
                         beta.find("\"restart_count\": 0") !=
                             std::string::npos &&
                         beta.find("\"retry_at_monotonic_ns\": 0") !=
                             std::string::npos;
                },
                seen),
            0);
  ASSERT_FALSE(seen.empty())
      << "session ended before beta finished or restarted";
  EXPECT_EQ(ReadLines(beta_runs),
            (std::vector<std::string>{env.run_dir() + "/beta.tlog",
                                      env.run_dir() + "/beta.restart1.tlog"}));
  EXPECT_NE(ManifestEntry(env.manifest(), "beta").find("\"restart_count\": 1"),
            std::string::npos);
  EXPECT_EQ(env.talos_log().find("beta finished with the rest of the roster"),
            std::string::npos);
}

// REQ-SAFE-29
TEST(Supervision, FailedSpawnAfterCleanExitRetriesWhenPeersExitCleanly) {
  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  env.options.supervision_clock = clock.clock();
  const std::string alpha_runs = env.file("alpha_runs");
  const std::string peers_exit = env.file("peers_exit");
  const std::string peer_body =
      "trap 'exit 0' INT TERM\nprev=\"\"\nlog=\"\"\n"
      "for arg in \"$@\"; do\n"
      "  if [ \"$prev\" = \"--log\" ]; then log=\"$arg\"; fi\n"
      "  prev=\"$arg\"\n"
      "done\n"
      "case \"$log\" in *restart1.tlog) exit 0 ;; esac\n"
      "while [ ! -f " +
      peers_exit + " ]; do sleep 0.01; done\nexit 0\n";
  env.SetStubs({"hardware_node", "beta"}, peer_body);
  const std::string alpha_bin = env.SetStub(
      "alpha",
      RecordLogArgThen(alpha_runs,
                       "case \"$log\" in\n  *alpha.tlog) chmod a-x \"$0\"; "
                       "exit 0 ;;\nesac\nexit 0\n"));
  const std::string live = env.manifest_path();
  bool ended_while_held = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    const auto reaped_runs = [&](const char* name, std::size_t count) {
      const auto runs = ManifestRuns(ReadIfExists(live), name);
      return runs.size() >= count && !IsRunning(runs.back());
    };
    if (!WaitFor(stop, [&] {
          SupervisionWakeup::Wake();
          return reaped_runs("alpha", 1);
        })) {
      return;
    }
    clock.HoldAt(start + 50ms);
    if (!WaitFor(stop, [&] {
          SupervisionWakeup::Wake();
          const auto runs = ManifestRuns(ReadIfExists(live), "alpha");
          return runs.size() >= 2 && HasReason(runs[1], "spawn_failed");
        })) {
      return;
    }
    ::chmod(alpha_bin.c_str(), 0755);
    WriteTextFile(peers_exit, "");
    if (!WaitFor(stop, [&] {
          SupervisionWakeup::Wake();
          return reaped_runs("hardware_node", 1) && reaped_runs("beta", 1);
        })) {
      return;
    }
    clock.HoldAt(start + 150ms);
    if (!WaitFor(stop, [&] {
          SupervisionWakeup::Wake();
          return reaped_runs("alpha", 3) && reaped_runs("hardware_node", 2) &&
                 reaped_runs("beta", 2);
        })) {
      return;
    }
    clock.HoldAt(start + 450ms);
    ended_while_held = SessionEndedWhileHeld(stop);
  }};
  EXPECT_EQ(env.Run(), 0);
  driver.request_stop();
  driver.join();
  ::chmod(alpha_bin.c_str(), 0755);
  EXPECT_TRUE(ended_while_held)
      << "the session did not end past the last clean-exit backoff";
  EXPECT_EQ(ReadLines(alpha_runs),
            (std::vector<std::string>{env.run_dir() + "/alpha.tlog",
                                      env.run_dir() + "/alpha.restart1.tlog"}));
  const std::string manifest = env.manifest();
  EXPECT_NE(ManifestEntry(manifest, "alpha").find("\"restart_count\": 1"),
            std::string::npos);
  const auto history = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(history.size(), 3u) << manifest;
  EXPECT_TRUE(HasReason(history[0], "exit")) << history[0];
  EXPECT_TRUE(HasReason(history[1], "spawn_failed")) << history[1];
  EXPECT_TRUE(HasReason(history[2], "exit")) << history[2];
}

TEST(Supervision, FailedSpawnIsRetriedNotAbandoned) {
  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  env.options.spawn_failures["alpha"] = 2;
  const std::string runs = env.file("runs");
  const std::string peers = env.file("peers");
  env.SetStubs({"hardware_node", "beta"}, TrappedRun(peers, kLoopUntilStopped));
  env.SetStub("alpha", TrappedRun(runs, kLoopUntilStopped));
  std::string seen;
  EXPECT_EQ(env.RunUntil(
                [&](const std::string&) {
                  return !ReadLines(runs).empty() &&
                         ReadLines(peers).size() == 2;
                },
                seen),
            0);
  ASSERT_FALSE(seen.empty()) << "alpha never ran";
  EXPECT_EQ(ReadLines(runs),
            std::vector<std::string>{env.run_dir() + "/alpha.tlog"});
}

// REQ-OPS-01
TEST(Supervision, ExecFailureIsASpawnFailureThatNamesItsCause) {
  SupervisionEnv env{"max_restarts = 1\n"};
  env.MakeAlphaNonCritical();
  const std::string alpha = env.SetStub("alpha", "chmod a-x \"$0\"\nexit 3\n");
  env.SetStub("beta", kRunUntilStopped);
  const std::string log = env.file("stderr");
  const pid_t launcher = ::fork();
  ASSERT_GE(launcher, 0);
  if (launcher == 0) {
    const int fd = ::open(log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
    if (fd < 0 || ::dup2(fd, STDERR_FILENO) < 0) ::_exit(100);
    ::_exit(env.Run());
  }
  const std::string cause = std::strerror(EACCES);
  std::string reported;
  (void)WaitFor(std::stop_token{}, [&] {
    std::istringstream lines{ReadIfExists(log)};
    for (std::string line; std::getline(lines, line);) {
      if (line.find(alpha) != std::string::npos &&
          line.find(cause) != std::string::npos) {
        reported = line;
        return true;
      }
    }
    return false;
  });
  ::kill(launcher, SIGTERM);
  while (::waitpid(launcher, nullptr, 0) < 0 && errno == EINTR) {
  }
  ::chmod(alpha.c_str(), 0755);
  EXPECT_FALSE(reported.empty()) << ReadIfExists(log);
  EXPECT_NE(reported.find("execv"), std::string::npos) << reported;
  const std::string manifest = env.manifest();
  const auto entry = ManifestEntry(manifest, "alpha");
  EXPECT_NE(entry.find("\"restart_count\": 0,"), std::string::npos) << entry;
  EXPECT_NE(entry.find("\"recorder_failed\": true"), std::string::npos)
      << entry;
  EXPECT_NE(entry.find("\"recorder_failed_logs\": []"), std::string::npos)
      << entry;
  const auto history = ManifestRuns(manifest, "alpha");
  ASSERT_GE(history.size(), 2u) << manifest;
  EXPECT_NE(history[1].find("{\"pid\": -1,"), std::string::npos) << history[1];
  EXPECT_NE(history[1].find("\"exit_code\": -1, \"exit_signal\": 0, "
                            "\"reason\": \"spawn_failed\""),
            std::string::npos)
      << history[1];
}

TEST(Supervision, RequestedStopDoesNotRestartCleanExits) {
  SupervisionEnv env;
  const std::string runs = env.file("runs");
  env.SetStubs({"hardware_node", "alpha", "beta"},
               TrappedRun(runs, kLoopUntilStopped));
  const pid_t launcher = ::fork();
  ASSERT_GE(launcher, 0);
  if (launcher == 0) ::_exit(env.Run());
  const bool ready =
      WaitFor(std::stop_token{}, [&] { return ReadLines(runs).size() == 3; });
  ::kill(launcher, SIGTERM);
  int status = 0;
  while (::waitpid(launcher, &status, 0) < 0 && errno == EINTR) {
  }
  EXPECT_TRUE(ready) << "not every node installed its stop handler";
  EXPECT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  const std::string dir = env.run_dir();
  auto recorded = ReadLines(runs);
  std::sort(recorded.begin(), recorded.end());
  EXPECT_EQ(recorded,
            (std::vector<std::string>{dir + "/alpha.tlog", dir + "/beta.tlog",
                                      dir + "/hardware_node.tlog"}));
  const std::string manifest = env.manifest();
  for (const char* name : kCoreNodes) {
    const auto entry = ManifestEntry(manifest, name);
    EXPECT_NE(entry.find("\"restart_count\": 0"), std::string::npos) << entry;
    EXPECT_NE(entry.find("\"exit_code\": 0"), std::string::npos) << entry;
  }
}

// REQ-OPS-06
TEST(Supervision, AMemberEndedByTheStopsOwnSignalLeavesTheSessionClean) {
  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  const std::string runs = env.file("runs");
  env.SetStubs({"hardware_node", "beta"}, TrappedRun(runs, kLoopUntilStopped));
  env.SetStub("alpha", RecordLogArgThen(runs, "exec sleep 600\n"));
  std::string seen;
  const int status = env.RunUntil(
      [&](const std::string&) { return ReadLines(runs).size() == 3; }, seen);
  EXPECT_FALSE(seen.empty()) << "the session ended before every member ran";
  const std::string manifest = env.manifest();
  EXPECT_EQ(status, 0) << manifest;
  const std::string alpha = ManifestEntry(manifest, "alpha");
  EXPECT_NE(alpha.find("\"restart_count\": 0"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"exit_code\": -1"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"exit_signal\": " + std::to_string(SIGINT)),
            std::string::npos)
      << alpha;
  const auto alpha_runs = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(alpha_runs.size(), 1u) << manifest;
  EXPECT_NE(alpha_runs[0].find("\"reason\": \"stop\", "
                               "\"stopped_by_session\": true"),
            std::string::npos)
      << alpha_runs[0];
}

// REQ-OPS-06
TEST(Supervision, AStopDuringAMembersRuntimeStartUpIsHeldUntilItHandlesIt) {
  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  env.options.binary_overrides["//example/alpha:node"] =
      RunfileFromEnv("TALOS_HELD_STOP_NODE");
  env.SetStub("beta", "exit 0\n");
  const std::string started = env.run_dir() + "/alpha.tlog.started";
  bool marked = false;
  env.options.member_spawned = [&](const std::string& member) {
    if (member != "alpha") return;
    marked = WaitFor(std::stop_token{},
                     [&] { return std::filesystem::exists(started); });
    ::raise(SIGINT);
  };
  const int status = env.Run();
  EXPECT_TRUE(marked) << "alpha never reached its runtime's start-up";
  const std::string manifest = env.manifest();
  const auto alpha_runs = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(alpha_runs.size(), 1u) << manifest;
  EXPECT_NE(alpha_runs[0].find("\"exit_code\": 0, \"exit_signal\": 0, "
                               "\"reason\": \"stop\""),
            std::string::npos)
      << alpha_runs[0];
  EXPECT_EQ(status, 0) << manifest;
}

// REQ-OPS-06
TEST(Supervision, AStopSignalFromElsewhereIsNotTheSessionsStop) {
  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  testing::SteppedClock clock;
  clock.Freeze();
  env.options.supervision_clock = clock.clock();
  const std::string runs = env.file("runs");
  const std::string alpha_pid = env.file("alpha_pid");
  env.SetStubs({"hardware_node", "beta"}, TrappedRun(runs, kLoopUntilStopped));
  env.SetStub("alpha", "trap '' INT\necho $$ > " + alpha_pid +
                           "\necho ready >> " + alpha_pid +
                           "\nexec sleep 600\n");
  const std::string live = env.manifest_path();
  const auto ended_by_stop = [](const std::string& manifest,
                                std::string_view name) {
    const auto history = ManifestRuns(manifest, name);
    return history.size() == 1 && HasReason(history[0], "stop");
  };
  bool interrupted = false;
  std::jthread interrupter{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    (void)WaitFor(stop, [&] {
      if (interrupted) return true;
      const std::string manifest = ReadIfExists(live);
      const auto lines = ReadLines(alpha_pid);
      if (ended_by_stop(manifest, "hardware_node") &&
          ended_by_stop(manifest, "beta") && lines.size() == 2) {
        if (const pid_t pid = ParsePidLine(lines[0]); pid > 0) {
          interrupted = ::kill(-pid, SIGTERM) == 0;
          return true;
        }
      }
      return false;
    });
  }};
  std::string seen;
  const int status = env.RunUntil(
      [&](const std::string&) {
        const auto lines = ReadLines(alpha_pid);
        return ReadLines(runs).size() == 2 && lines.size() == 2 &&
               lines[1] == "ready";
      },
      seen);
  interrupter.request_stop();
  interrupter.join();
  EXPECT_FALSE(seen.empty()) << "the session ended before every member ran";
  EXPECT_TRUE(interrupted) << "alpha was never sent the SIGTERM";
  const std::string manifest = env.manifest();
  EXPECT_NE(status, 0) << manifest;
  const auto alpha_runs = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(alpha_runs.size(), 1u) << manifest;
  EXPECT_NE(alpha_runs[0].find("\"exit_signal\": " + std::to_string(SIGTERM) +
                               ", \"reason\": \"stop\", "
                               "\"stopped_by_session\": false"),
            std::string::npos)
      << alpha_runs[0];
}

// REQ-OPS-06
TEST(Supervision, ASigintTheStopDidNotSendIsStillACrash) {
  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  env.options.max_restarts = 0;
  const std::string runs = env.file("runs");
  const std::string alpha_pid = env.file("alpha_pid");
  env.SetStubs({"hardware_node", "beta"}, TrappedRun(runs, kLoopUntilStopped));
  env.SetStub("alpha", "echo $$ > " + alpha_pid + "\necho ready >> " +
                           alpha_pid + "\nexec sleep 600\n");
  std::jthread interrupter{[&](const std::stop_token& stop) {
    bool sent = false;
    (void)WaitFor(stop, [&] {
      if (sent) return true;
      const auto lines = ReadLines(alpha_pid);
      if (lines.size() < 2 || lines[1] != "ready") return false;
      const pid_t pid = ParsePidLine(lines[0]);
      if (pid <= 0) return false;
      ::kill(-pid, SIGINT);
      sent = true;
      return true;
    });
  }};
  std::string seen;
  const int status = env.RunUntil(
      [&](const std::string& manifest) {
        const auto alpha = ManifestRuns(manifest, "alpha");
        return ReadLines(runs).size() == 2 && alpha.size() == 1 &&
               HasReason(alpha[0], "crash");
      },
      seen);
  interrupter.request_stop();
  EXPECT_FALSE(seen.empty()) << "the session ended before alpha crashed";
  const std::string manifest = env.manifest();
  EXPECT_NE(status, 0) << manifest;
  const std::string alpha = ManifestEntry(manifest, "alpha");
  EXPECT_NE(alpha.find("\"restart_count\": 0"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"exit_signal\": " + std::to_string(SIGINT)),
            std::string::npos)
      << alpha;
  const auto alpha_runs = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(alpha_runs.size(), 1u) << manifest;
  EXPECT_TRUE(HasReason(alpha_runs[0], "crash")) << alpha_runs[0];
}

pid_t BridgeLoopStarted(uint64_t session) {
  const auto registry = introspect::RegistryReader::open();
  if (!registry) return 0;
  for (const auto& node : registry->nodes()) {
    if (node.name == "hardware_node" && node.session_id == session &&
        node.alive && node.realtime()) {
      return static_cast<pid_t>(node.pid);
    }
  }
  return 0;
}

// REQ-OPS-06
TEST(Supervision, ABoundedSessionEndsAtItsStopNotAtAMembersOwnDuration) {
  SupervisionEnv env;
  env.options.duration_s = 1;
  env.options.simulation = true;
  env.options.remote = "127.0.0.1";
  std::tie(env.options.remote_port, env.options.local_port) =
      testing::TwoFreeUdpPorts();
  env.options.heartbeat_startup_grace_ms = 60000;
  auto config = toml::parse_file(env.options.config_path);
  for (const char* name : {"alpha", "beta"})
    config["subsystems"][name].as_table()->erase("motors");
  std::ofstream{env.options.config_path} << config;
  env.options.binary_overrides["//talOS/bridge:hardware_node"] =
      RunfileFromEnv("TALOS_BRIDGE");
  env.SetStubs({"alpha", "beta"}, kRunUntilStopped);
  testing::SteppedClock clock;
  const SupervisionTime held = clock.Freeze();
  env.options.supervision_clock = clock.clock();
  bool ran_its_duration = false;
  std::jthread mover{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    pid_t pid = 0;
    if (!WaitFor(stop, [&] {
          pid = BridgeLoopStarted(env.options.session_id);
          return pid != 0;
        })) {
      return;
    }
    (void)WaitFor(
        stop, [&] { return ::kill(pid, 0) != 0; },
        std::chrono::seconds{env.options.duration_s} + 250ms);
    ran_its_duration = true;
    clock.HoldAt(held + std::chrono::seconds{env.options.duration_s});
  }};
  const int status = env.Run();
  mover.request_stop();
  mover.join();
  const std::string bridge_log =
      "\nports " + std::to_string(env.options.local_port) + "/" +
      std::to_string(env.options.remote_port) + "; hardware_node.log:\n" +
      ReadIfExists(NodeOutputPath(env.run_dir(), "hardware_node"));
  ASSERT_TRUE(ran_its_duration)
      << "the bridge's loop never started" << bridge_log;
  const std::string manifest = env.manifest();
  EXPECT_EQ(status, 0) << manifest << bridge_log;
  EXPECT_NE(
      ManifestEntry(manifest, "hardware_node").find("\"restart_count\": 0"),
      std::string::npos)
      << manifest << bridge_log;
  const auto runs = ManifestRuns(manifest, "hardware_node");
  ASSERT_EQ(runs.size(), 1u) << manifest << bridge_log;
  EXPECT_NE(runs[0].find("\"exit_code\": 0, \"exit_signal\": 0, "
                         "\"reason\": \"stop\""),
            std::string::npos)
      << runs[0] << bridge_log;
}

TEST(Supervision, SteppedClockReleaseContinuesFromHeldWithoutJumpingAhead) {
  SupervisionTime base_now{100s};
  testing::SteppedClock clock{[&] { return base_now; }};
  const SupervisionTime held = clock.Freeze();
  base_now += 10s;
  const SupervisionTime deadline = held + 1s;
  clock.HoldAt(deadline);
  clock.Release();
  EXPECT_EQ(clock.clock()(), deadline);
  base_now += 250ms;
  EXPECT_EQ(clock.clock()(), deadline + 250ms);
}

// REQ-OPS-01
TEST(Supervision, MissingConfigFailsFastWithClearError) {
  ScopedTempDir dir;
  LauncherOptions options;
  options.session_id = GenerateSessionId();
  options.output_dir = dir.file("out").string();
  options.config_path = dir.file("does_not_exist.toml").string();
  EXPECT_EQ(Launcher{options}.Run(), 1);
  EXPECT_FALSE(std::filesystem::exists(options.output_dir + "/" +
                                       std::to_string(options.session_id) +
                                       "/graph.json"));
}

// REQ-OPS-19
TEST(Supervision, RosterThatDoesNotFitTheRegistryIsRefused) {
  SupervisionEnv env;
  const std::string runs = env.file("runs");
  env.SetStubs({"alpha", "beta"}, RecordLogArgThen(runs, "exit 0\n"));
  std::vector<std::unique_ptr<introspect::NodeRegistration>> held;
  held.reserve(30);
  for (int i = 0; i < 30; ++i) {
    held.push_back(std::make_unique<introspect::NodeRegistration>(
        introspect::NodeRegistration::Identity{.name = "held" +
                                                       std::to_string(i)}));
  }
  ::testing::internal::CaptureStderr();
  const int refused_status = env.Run();
  const std::string refused_stderr = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(refused_status, 1);
  EXPECT_TRUE(ReadLines(runs).empty());
  EXPECT_NE(refused_stderr.find("held0"), std::string::npos) << refused_stderr;
  EXPECT_NE(refused_stderr.find("held29"), std::string::npos) << refused_stderr;
  EXPECT_NE(refused_stderr.find("pid " + std::to_string(::getpid())),
            std::string::npos)
      << refused_stderr;
  held.pop_back();
  env.options.start_studio_bridge = true;
  env.SetStub("studio_bridge", "exit 1\n", /*answers_describe=*/false);
  env.options.session_id = GenerateSessionId();
  env.options.duration_s = kHangSeconds;
  EXPECT_EQ(env.Run(), 0);
  EXPECT_GE(ReadLines(runs).size(), 2u);
}

// REQ-OPS-19
TEST(Supervision, UnopenableRegistryOrLockFileRefusesLaunchBeforeProbing) {
  if (::geteuid() == 0) GTEST_SKIP() << "root can open 0444/0000 modes";
  const std::string mapped = ShmObjectName(introspect::kRegistryPath);
  const std::string lock_path = introspect::LockFilePath(mapped);
  const std::string uid_owner = "owner uid " + std::to_string(::geteuid());

  const auto cleanup_registry = [&] {
    ::chmod(lock_path.c_str(), 0644);
    ::unlink(lock_path.c_str());
    introspect::RegistryMapping::unlink();
  };
  struct CleanupGuard {
    std::function<void()> fn;
    ~CleanupGuard() { fn(); }
  } guard{cleanup_registry};

  struct Case {
    const char* name;
    bool lock_case;
  };
  for (const Case c :
       {Case{"segment_0444", false}, Case{"lock_file_0000", true}}) {
    SCOPED_TRACE(c.name);
    cleanup_registry();
    SupervisionEnv env;
    const std::string probed = env.file("probed");
    for (const char* node : kCoreNodes) {
      const std::string script =
          "#!/bin/sh\nprintf '%s\\n' \"$*\" >> '" + probed + "'\n" +
          DescribingScript(EmptyDescription(node), "exit 0\n")
              .substr(std::string_view{"#!/bin/sh\n"}.size());
      env.options.binary_overrides[MemberTarget(node)] =
          testing::WriteStub(env.dir, std::string{node} + "_probe.sh", script);
    }
    ::remove(probed.c_str());

    if (c.lock_case) {
      const int fd = ::open(lock_path.c_str(),
                            O_CREAT | O_EXCL | O_RDWR | O_CLOEXEC, 0000);
      ASSERT_GE(fd, 0) << std::strerror(errno);
      ASSERT_EQ(::fchmod(fd, 0000), 0);
      ::close(fd);
    } else {
      const int fd =
          ::shm_open(mapped.c_str(), O_CREAT | O_EXCL | O_RDWR, 0444);
      ASSERT_GE(fd, 0) << std::strerror(errno);
#ifndef __APPLE__
      ASSERT_EQ(::fchmod(fd, 0444), 0) << std::strerror(errno);
#endif
      ::close(fd);
    }

    ::testing::internal::CaptureStderr();
    const int status = env.Run();
    const std::string stderr_text = ::testing::internal::GetCapturedStderr();
    cleanup_registry();

    EXPECT_EQ(status, 1) << stderr_text;
    EXPECT_TRUE(ReadLines(probed).empty()) << ReadIfExists(probed);
    EXPECT_NE(stderr_text.find(c.lock_case ? lock_path : mapped),
              std::string::npos)
        << stderr_text;
    EXPECT_NE(stderr_text.find(uid_owner), std::string::npos) << stderr_text;
    EXPECT_NE(stderr_text.find(c.lock_case ? "mode 0000" : "mode 0444"),
              std::string::npos)
        << stderr_text;
  }
}

TEST(Supervision, SessionsAreIsolatedAndCleanOnlyOwnedDirs) {
  ScopedTempDir sentinel_dir;
  const std::string sentinel =
      sentinel_dir.write("sentinel", "do not touch\n").string();
  SupervisionEnv a;
  a.SetStubs({"alpha", "beta"}, "exit 0\n");
  SupervisionEnv b;
  b.SetStubs({"alpha", "beta"}, "exit 0\n");
  EXPECT_EQ(a.Run(), 0);
  EXPECT_EQ(b.Run(), 0);
  EXPECT_TRUE(std::filesystem::exists(a.manifest_path()));
  EXPECT_TRUE(std::filesystem::exists(b.manifest_path()));
  const std::string a_manifest = a.manifest();
  EXPECT_NE(a_manifest.find(a.run_dir()), std::string::npos);
  EXPECT_EQ(a_manifest.find(b.run_dir()), std::string::npos);
  EXPECT_EQ(ReadTextFile(sentinel), "do not touch\n");
}

// REQ-OPS-04
TEST(Supervision, CrashingNodeQuarantinesUntilTheSessionStops) {
  SupervisionEnv env{"max_restarts = 2\n"};
  env.MakeAlphaNonCritical();
  env.options.heartbeat_startup_grace_ms = 60'000;
  const std::string alpha_runs = env.file("alpha_runs");
  const std::string beta_runs = env.file("beta_runs");
  env.SetStub("alpha", RecordLogArgThen(alpha_runs, "kill -KILL $$\n"));
  env.SetStub("beta", RecordLogArgThen(beta_runs, kRunUntilStopped));

  const std::string live = env.manifest_path();
  bool quarantined = false;
  std::string quarantined_entry;
  std::int64_t seen_quarantined_ns = 0;
  std::jthread stopper{[&](const std::stop_token& stop) {
    quarantined = WaitFor(stop, [&] {
      std::string entry = ManifestEntry(ReadIfExists(live), "alpha");
      if (entry.find("\"quarantined\": true") == std::string::npos)
        return false;
      seen_quarantined_ns = introspect::monotonic_now_ns();
      quarantined_entry = std::move(entry);
      return true;
    });
    if (!stop.stop_requested()) ::kill(::getpid(), SIGTERM);
  }};
  const std::int64_t session_started_ns = introspect::monotonic_now_ns();
  EXPECT_NE(env.Run(), 0);
  stopper.request_stop();
  stopper.join();
  EXPECT_TRUE(quarantined);
  const std::int64_t retry_at_ns =
      EntryInteger(quarantined_entry, "retry_at_monotonic_ns");
  ASSERT_GE(retry_at_ns, 0) << quarantined_entry;
  const std::int64_t window_ns =
      std::int64_t{env.options.restart_window_ms} * 1'000'000;
  EXPECT_GE(retry_at_ns - session_started_ns, window_ns) << quarantined_entry;
  EXPECT_LE(retry_at_ns - seen_quarantined_ns, window_ns + 1'000'000'000)
      << quarantined_entry;

  const std::string dir = env.run_dir();
  const std::vector<std::string> expected_logs{dir + "/alpha.tlog",
                                               dir + "/alpha.restart1.tlog",
                                               dir + "/alpha.restart2.tlog"};
  EXPECT_EQ(ReadLines(alpha_runs), expected_logs);
  EXPECT_EQ(ReadLines(beta_runs), std::vector<std::string>{dir + "/beta.tlog"});

  const std::string manifest = env.manifest();
  const std::string alpha = ManifestEntry(manifest, "alpha");
  EXPECT_NE(alpha.find("\"restart_count\": 2"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"quarantined\": false"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"retry_at_monotonic_ns\": 0"), std::string::npos)
      << alpha;
  EXPECT_NE(alpha.find("\"log_path\": \"" + expected_logs[0] + "\""),
            std::string::npos)
      << alpha;
  EXPECT_NE(alpha.find("\"log_paths\": [\"" + expected_logs[0] + "\", \"" +
                       expected_logs[1] + "\", \"" + expected_logs[2] + "\"]"),
            std::string::npos)
      << alpha;
  const std::string beta = ManifestEntry(manifest, "beta");
  EXPECT_NE(beta.find("\"restart_count\": 0"), std::string::npos) << beta;
  EXPECT_NE(beta.find("\"log_paths\": [\"" + dir + "/beta.tlog\"]"),
            std::string::npos)
      << beta;
}

// REQ-OPS-04
TEST(Supervision,
     QuarantinedNodeRetriesOnlyAtDeadlineThenRequarantinesOnCrash) {
  SupervisionEnv env{"max_restarts = 1\n"};
  env.MakeAlphaNonCritical();
  env.SetNoDeadlines();
  env.options.max_restarts.reset();  // Use config's max_restarts = 1.
  testing::SteppedClock clock;
  clock.Freeze();
  env.options.supervision_clock = clock.clock();
  const std::string alpha_runs = env.file("alpha_runs");
  const std::string crash_retry = env.file("crash");
  env.SetStubs({"hardware_node", "beta"}, kRunUntilStopped);
  env.SetStub("alpha", RecordLogArgThen(alpha_runs,
                                        "case \"$log\" in\n"
                                        "  *restart2.tlog)\n"
                                        "    while [ ! -e '" +
                                            crash_retry +
                                            "' ]; do sleep 0.01; done\n"
                                            "    exit 3 ;;\nesac\nexit 3\n"));
  const std::string live = env.manifest_path();
  testing::SupervisionPasses passes;
  int64_t quarantine_retry_at = 0;
  bool stayed_quarantined_before_deadline = false;
  bool retried_and_cleared_quarantine = false;
  bool requarantined_after_retry_crash = false;
  int64_t requarantine_retry_at = 0;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    int64_t first_retry_at = 0;
    if (!WaitFor(stop, [&] {
          const std::string manifest = ReadIfExists(live);
          const auto history = ManifestRuns(manifest, "alpha");
          first_retry_at = EntryInteger(ManifestEntry(manifest, "alpha"),
                                        "retry_at_monotonic_ns");
          return history.size() == 1 && HasReason(history.back(), "crash") &&
                 first_retry_at > 0;
        })) {
      ::kill(::getpid(), SIGTERM);
      return;
    }
    clock.HoldAt(SupervisionTime{std::chrono::nanoseconds{first_retry_at}});
    SupervisionWakeup::Wake();

    const bool entered_quarantine = WaitFor(stop, [&] {
      const std::string manifest = ReadIfExists(live);
      const std::string entry = ManifestEntry(manifest, "alpha");
      const auto history = ManifestRuns(manifest, "alpha");
      quarantine_retry_at = EntryInteger(entry, "retry_at_monotonic_ns");
      return history.size() == 2 &&
             entry.find("\"quarantined\": true") != std::string::npos &&
             quarantine_retry_at > 0;
    });
    if (entered_quarantine) {
      clock.HoldAt(
          SupervisionTime{std::chrono::nanoseconds{quarantine_retry_at}} - 1ms);
      if (!ObserveTwoPasses(stop, passes)) {
        ADD_FAILURE() << "no two supervision passes before the retry";
      }
      const std::string before_manifest = ReadIfExists(live);
      stayed_quarantined_before_deadline =
          ReadLines(alpha_runs).size() == 2 &&
          ManifestRuns(before_manifest, "alpha").size() == 2 &&
          ManifestEntry(before_manifest, "alpha")
                  .find("\"quarantined\": true") != std::string::npos;

      clock.HoldAt(
          SupervisionTime{std::chrono::nanoseconds{quarantine_retry_at}});
      SupervisionWakeup::Wake();
      retried_and_cleared_quarantine = WaitFor(stop, [&] {
        const std::string manifest = ReadIfExists(live);
        const std::string entry = ManifestEntry(manifest, "alpha");
        const auto history = ManifestRuns(manifest, "alpha");
        return ReadLines(alpha_runs).size() == 3 && history.size() == 3 &&
               IsRunning(history.back()) &&
               entry.find("\"quarantined\": false") != std::string::npos;
      });
    }
    if (retried_and_cleared_quarantine) {
      WriteTextFile(crash_retry, "");
      requarantined_after_retry_crash = WaitFor(stop, [&] {
        const std::string manifest = ReadIfExists(live);
        const std::string entry = ManifestEntry(manifest, "alpha");
        const auto history = ManifestRuns(manifest, "alpha");
        requarantine_retry_at = EntryInteger(entry, "retry_at_monotonic_ns");
        return history.size() == 3 && HasReason(history.back(), "crash") &&
               entry.find("\"quarantined\": true") != std::string::npos &&
               requarantine_retry_at > quarantine_retry_at;
      });
    }
    ::kill(::getpid(), SIGTERM);
  }};

  EXPECT_NE(env.Run(), 0);
  driver.join();
  EXPECT_GT(quarantine_retry_at, 0);
  EXPECT_TRUE(stayed_quarantined_before_deadline);
  EXPECT_TRUE(retried_and_cleared_quarantine);
  EXPECT_TRUE(requarantined_after_retry_crash);
  EXPECT_GT(requarantine_retry_at, quarantine_retry_at);
  EXPECT_EQ(ReadLines(alpha_runs).size(), 3u);
}

// REQ-SAFE-29
TEST(Supervision, CriticalMemberCrashesPastMaxRestartsWithoutQuarantine) {
  SupervisionEnv env{"max_restarts = 2\n"};
  env.options.duration_s = kHangSeconds;
  env.options.heartbeat_startup_grace_ms = 60'000;
  testing::SteppedClock clock;
  clock.Freeze();
  env.options.supervision_clock = clock.clock();
  const std::string alpha_runs = env.file("alpha_runs");
  env.SetStubs({"hardware_node", "beta"}, kRunUntilStopped);
  env.SetStub("alpha", RecordLogArgThen(alpha_runs, "exit 3\n"));

  const std::string live = env.manifest_path();
  constexpr std::size_t kTargetRuns = 5;
  bool reached_past_limit = false;
  bool ever_quarantined = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    for (std::size_t run = 1; run <= kTargetRuns; ++run) {
      int64_t retry_at = 0;
      const bool crashed = WaitFor(stop, [&] {
        const std::string manifest = ReadIfExists(live);
        const std::string entry = ManifestEntry(manifest, "alpha");
        if (entry.find("\"quarantined\": true") != std::string::npos) {
          ever_quarantined = true;
        }
        const auto history = ManifestRuns(manifest, "alpha");
        if (history.size() < run || !HasReason(history[run - 1], "crash")) {
          return false;
        }
        if (history.size() > run) return true;
        retry_at = EntryInteger(entry, "retry_at_monotonic_ns");
        return retry_at > 0;
      });
      if (!crashed) break;
      if (run == kTargetRuns) {
        reached_past_limit = true;
        break;
      }
      if (retry_at > 0) {
        clock.HoldAt(SupervisionTime{std::chrono::nanoseconds{retry_at}});
      }
    }
    ::kill(::getpid(), SIGTERM);
  }};
  EXPECT_NE(env.Run(), 0);
  driver.request_stop();
  driver.join();

  ASSERT_TRUE(reached_past_limit);
  EXPECT_FALSE(ever_quarantined);
  const std::string dir = env.run_dir();
  const auto recorded = ReadLines(alpha_runs);
  ASSERT_GE(recorded.size(), kTargetRuns);
  EXPECT_EQ(recorded[0], dir + "/alpha.tlog");
  for (std::size_t i = 1; i < kTargetRuns; ++i) {
    EXPECT_EQ(recorded[i],
              dir + "/alpha.restart" + std::to_string(i) + ".tlog");
  }
  const std::string manifest = env.manifest();
  const std::string alpha = ManifestEntry(manifest, "alpha");
  EXPECT_GE(EntryInteger(alpha, "restart_count"),
            static_cast<int64_t>(kTargetRuns - 1))
      << alpha;
  EXPECT_NE(alpha.find("\"quarantined\": false"), std::string::npos) << alpha;
  const auto history = ManifestRuns(manifest, "alpha");
  ASSERT_GE(history.size(), kTargetRuns) << manifest;
  for (std::size_t i = 0; i < kTargetRuns; ++i) {
    EXPECT_TRUE(HasReason(history[i], "crash")) << i << ": " << history[i];
  }
}

// REQ-SAFE-29
TEST(Supervision, MaxRestartsZeroDisablesRestarts) {
  SupervisionEnv env{"max_restarts = 4\n"};
  env.options.max_restarts = 0;
  const std::string alpha_runs = env.file("alpha_runs");
  env.SetStub("alpha", RecordLogArgThen(alpha_runs, "exit 3\n"));
  env.SetStub("beta", "exit 0\n");

  EXPECT_EQ(env.Run(), 3);
  EXPECT_EQ(ReadLines(alpha_runs),
            std::vector<std::string>{env.run_dir() + "/alpha.tlog"});
  const std::string alpha = ManifestEntry(env.manifest(), "alpha");
  EXPECT_NE(alpha.find("\"restart_count\": 0"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"exit_code\": 3"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"quarantined\": false"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"retry_at_monotonic_ns\": 0"), std::string::npos)
      << alpha;
}

TEST(Supervision, SignalDeathRecordsTheSignal) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.SetStub("alpha", "kill -KILL $$\n");
  env.SetStub("beta", "exit 0\n");

  EXPECT_NE(env.Run(), 0);
  const std::string manifest = env.manifest();
  const std::string alpha = ManifestEntry(manifest, "alpha");
  EXPECT_NE(alpha.find("\"exit_code\": -1"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"exit_signal\": " + std::to_string(SIGKILL)),
            std::string::npos)
      << alpha;
  EXPECT_NE(ManifestEntry(manifest, "beta").find("\"exit_signal\": 0"),
            std::string::npos);
}

TEST(Supervision, ConfigPathIsRecordedAbsolute) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.SetStubs({"alpha", "beta"}, "exit 0\n");
  const std::filesystem::path config = env.options.config_path;
  const auto cwd = std::filesystem::current_path();
  std::filesystem::current_path(config.parent_path());
  env.options.config_path = config.filename().string();
  const auto expected = std::filesystem::current_path() / config.filename();
  env.Run();
  std::filesystem::current_path(cwd);

  const std::string absolute = "\"config_path\": \"" + expected.string() + "\"";
  EXPECT_NE(env.manifest().find(absolute), std::string::npos);
  EXPECT_NE(ReadTextFile(env.run_dir() + "/graph.json").find(absolute),
            std::string::npos);
}

TEST(Supervision, NodeOutputNeverWaitsForTheLaunchersStdout) {
  SupervisionEnv env;
  const std::string written = env.file("written");
  constexpr int kBytes = 2 * 1024 * 1024;
  env.SetStubs({"hardware_node", "beta"}, kRunUntilStopped);
  env.SetStub("alpha", "head -c " + std::to_string(kBytes) +
                           " /dev/zero | tr '\\0' x\necho done > " + written +
                           "\n" + std::string{kRunUntilStopped});
  int launcher_stdout[2];
  ASSERT_EQ(::pipe(launcher_stdout), 0);
  const pid_t launcher = ::fork();
  ASSERT_GE(launcher, 0);
  if (launcher == 0) {
    ::close(launcher_stdout[0]);
    if (::dup2(launcher_stdout[1], STDOUT_FILENO) < 0) ::_exit(100);
    ::close(launcher_stdout[1]);
    ::_exit(env.Run());
  }
  ::close(launcher_stdout[1]);
  const bool got_past = WaitFor(
      std::stop_token{}, [&] { return std::filesystem::exists(written); });
  std::thread drain{[fd = launcher_stdout[0]] {
    char bytes[4096];
    while (::read(fd, bytes, sizeof bytes) > 0) {
    }
  }};
  ::kill(launcher, SIGTERM);
  while (::waitpid(launcher, nullptr, 0) < 0 && errno == EINTR) {
  }
  drain.join();
  ::close(launcher_stdout[0]);
  EXPECT_TRUE(got_past) << "alpha blocked on its output";
  const std::string log = ReadTextFile(env.run_dir() + "/alpha.log");
  EXPECT_EQ(log.rfind("[launcher] alpha run 0, pid ", 0), 0u)
      << log.substr(0, 200);
  auto accounted = std::count(log.begin(), log.end(), 'x');
  const std::regex dropped{"\\[launcher\\] ([0-9]+) bytes of output dropped"};
  for (std::sregex_iterator it{log.begin(), log.end(), dropped}, end; it != end;
       ++it) {
    accounted += std::stol((*it)[1].str());
  }
  EXPECT_EQ(accounted, kBytes);
}

TEST(Supervision, CrashOutputIsNotCreditedToTheRestart) {
  ScopedTempDir dir;
  const std::string path = dir.file("output_restart.log").string();
  int first[2];
  int second[2];
  ASSERT_EQ(::pipe(first), 0);
  ASSERT_EQ(::pipe(second), 0);
  const std::string last_words = "last words\n";
  ASSERT_EQ(::write(first[1], last_words.data(), last_words.size()),
            static_cast<ssize_t>(last_words.size()));
  {
    ChildOutput output;
    output.Add(first[0], path, "alpha", 100, false);
    output.Add(second[0], path, "alpha", 101, false);
    ::close(first[1]);
    ::close(second[1]);
    output.Stop();
  }
  EXPECT_EQ(ReadTextFile(path),
            "[launcher] alpha run 0, pid 100\nlast words\n"
            "[launcher] alpha run 1, pid 101\n");
}

TEST(Supervision, NegativeMaxRestartsRefusesToLaunch) {
  SupervisionEnv env{"max_restarts = -1\n"};
  env.SetStubs({"alpha", "beta"}, "exit 0\n");
  EXPECT_EQ(env.Run(), 1);
  EXPECT_FALSE(std::filesystem::exists(env.manifest_path()));
}

TEST(Supervision, StalledNodeGroupKillStopsItsHelper) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.options.heartbeat_startup_grace_ms = 0;
  env.options.duration_s = kHangSeconds;
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  env.options.supervision_clock = clock.clock();
  const std::string helper_pid = env.file("helper_pid");
  int lifetime[2];
  ASSERT_EQ(::pipe(lifetime), 0);
  env.SetStub("alpha", "sleep 30 &\necho $! > " + helper_pid + ".tmp && mv " +
                           helper_pid + ".tmp " + helper_pid + "\nwait\n");
  env.SetStub("beta", "exit 0\n");
  testing::SupervisionPasses passes;
  bool helper_started = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    helper_started = WaitFor(stop, [&] {
      pid_t pid = 0;
      std::ifstream in{helper_pid};
      return (in >> pid) && pid > 0;
    });
    if (!helper_started || !ObserveTwoPasses(stop, passes)) return;
    clock.HoldAt(start + kMinHeartbeatTimeout);
  }};
  EXPECT_NE(env.Run(), 0);
  driver.request_stop();
  driver.join();
  EXPECT_TRUE(helper_started) << "alpha's helper never wrote its pid";
  ::close(lifetime[1]);
  pollfd ready{lifetime[0], POLLIN, 0};
  const int result = ::poll(&ready, 1, kHangSeconds * 1000);
  char byte = 0;
  EXPECT_GT(result, 0);
  if (result > 0) {
    EXPECT_EQ(::read(lifetime[0], &byte, 1), 0);
  }
  ::close(lifetime[0]);
  pid_t helper = 0;
  std::ifstream{helper_pid} >> helper;
  EXPECT_GT(helper, 0);
  if (helper > 0) ::kill(helper, SIGKILL);
}

TEST(Supervision, KillingLauncherKillsNodeAndItsHelper) {
  int output[2];
  ASSERT_EQ(::pipe(output), 0);
  const pid_t launcher = ::fork();
  ASSERT_GE(launcher, 0);
  if (launcher == 0) {
    ::close(output[0]);
    std::string error;
    if (::dup2(output[1], STDOUT_FILENO) < 0) ::_exit(1);
    ::close(output[1]);
    const auto node =
        SpawnProcess({"/bin/sh", "-c", "sleep 30 & echo $$; wait"}, error);
    if (node < 0) ::_exit(1);
    for (;;) ::pause();
  }
  ::close(output[1]);
  pollfd ready{output[0], POLLIN, 0};
  const int started = ::poll(&ready, 1, kHangSeconds * 1000);
  char text[64]{};
  ssize_t size = 0;
  if (started > 0) size = ::read(output[0], text, sizeof(text) - 1);
  ::kill(launcher, SIGKILL);
  int status = 0;
  while (::waitpid(launcher, &status, 0) < 0 && errno == EINTR) {
  }
  const int stopped = ::poll(&ready, 1, kHangSeconds * 1000);
  char byte = 0;
  EXPECT_GT(started, 0);
  EXPECT_GT(size, 0);
  EXPECT_GT(stopped, 0);
  if (stopped > 0) {
    EXPECT_EQ(::read(output[0], &byte, 1), 0);
  }
  if (size > 0) {
    SignalProcessGroup(static_cast<pid_t>(std::strtol(text, nullptr, 10)),
                       SIGKILL);
  }
  ::close(output[0]);
}

TEST(Supervision, GuardianKeepsNoLockHeldAtSpawn) {
  ScopedTempDir dir;
  const std::string path = dir.file("guardian_lock").string();
  const int held = ::open(path.c_str(), O_CREAT | O_RDONLY | O_CLOEXEC, 0600);
  const int probe = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
  ASSERT_GE(held, 0);
  ASSERT_GE(probe, 0);
  ASSERT_EQ(::flock(held, LOCK_EX), 0);
  std::string error;
  const pid_t node = SpawnProcess({"/bin/sh", "-c", "exec sleep 30"}, error);
  ::close(held);
  ASSERT_GT(node, 0) << error;
  const bool released = WaitFor(std::stop_token{}, [&] {
    return ::flock(probe, LOCK_EX | LOCK_NB) == 0;
  });
  EXPECT_TRUE(released) << "the node's guardian still holds the lock";
  ::close(probe);
  SignalProcessGroup(node, SIGKILL);
  while (::waitpid(node, nullptr, 0) < 0 && errno == EINTR) {
  }
  FinishProcessGroup(node);
}

// REQ-OPS-07
TEST(Supervision, SendsReadyThenWatchdogDatagrams) {
  NotifySocket notify{nullptr, /*set_env=*/false};
  ASSERT_GE(notify.fd(), 0);
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.SetStub("alpha", "sleep 0.1\nexit 0\n");
  env.SetStub("beta", "exit 0\n");
  const pid_t launcher = ::fork();
  ASSERT_GE(launcher, 0);
  if (launcher == 0) {
    ::close(notify.fd());
    ::setenv("NOTIFY_SOCKET", notify.path().c_str(), 1);
    ::_exit(env.Run());
  }
  std::vector<std::string> messages;
  for (int i = 0; i < 2; ++i) {
    const std::string msg = notify.Receive(kHangSeconds * 1000);
    if (msg.empty()) break;
    messages.push_back(msg);
  }
  int status = 0;
  while (::waitpid(launcher, &status, 0) < 0 && errno == EINTR) {
  }
  EXPECT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  EXPECT_EQ(messages, (std::vector<std::string>{"READY=1", "WATCHDOG=1"}));
}

// REQ-OPS-07
TEST(Supervision, AStalledLoopStopsFeedingTheServiceWatchdog) {
  NotifySocket notify{"200000"};
  ASSERT_GE(notify.fd(), 0);
  constexpr auto kInterval = 100ms;
  SupervisionEnv env;
  env.options.duration_s = 4 * kHangSeconds;
  env.options.heartbeat_startup_grace_ms = 60'000;
  env.SetStubs({"hardware_node", "alpha", "beta"}, kRunUntilStopped);
  std::mutex mutex;
  std::condition_variable changed;
  bool stall = false;
  bool stalled = false;
  env.options.supervision_clock = [&] {
    std::unique_lock lock{mutex};
    if (stall) {
      stalled = true;
      changed.notify_all();
      changed.wait(lock, [&] { return !stall; });
    }
    return std::chrono::steady_clock::now();
  };
  bool pinged = false;
  bool held = false;
  std::string while_stalled;
  bool resumed = false;
  std::jthread driver{[&] {
    const int hang_ms = kHangSeconds * 1000;
    for (int i = 0; i < 2 && !pinged; ++i)
      pinged = notify.Receive(hang_ms) == "WATCHDOG=1";
    if (pinged) {
      {
        const std::lock_guard lock{mutex};
        stall = true;
      }
      SupervisionWakeup::Wake();
      std::unique_lock lock{mutex};
      held = changed.wait_for(lock, std::chrono::seconds{kHangSeconds},
                              [&] { return stalled; });
    }
    if (held) {
      notify.Drain();
      while_stalled = notify.Receive(static_cast<int>((3 * kInterval).count()));
    }
    {
      const std::lock_guard lock{mutex};
      stall = false;
    }
    changed.notify_all();
    if (held) resumed = notify.Receive(hang_ms) == "WATCHDOG=1";
    if (pinged) ::kill(::getpid(), SIGTERM);
  }};
  const int status = env.Run();
  driver.join();
  EXPECT_EQ(status, 0);
  ASSERT_TRUE(pinged) << "no WATCHDOG=1 before the stall";
  ASSERT_TRUE(held) << "the loop never read its clock once told to stall";
  EXPECT_EQ(while_stalled, "") << "ping during stalled loop";
  EXPECT_TRUE(resumed) << "no WATCHDOG=1 after the loop resumed";
}

// REQ-OPS-07
TEST(Supervision, SessionEndFeedsTheServiceWatchdogUntilTheFinalManifest) {
  NotifySocket notify{"1000000"};
  ASSERT_GE(notify.fd(), 0);
  constexpr int kWatchdogMs = 1000;
  constexpr int kHoldMs = 60;
  constexpr int kSegments = 23;
  SupervisionEnv env;
  env.options.max_restarts = 0;
  const std::string session = env.run_dir();
  const std::string log = NodeLogPath(session, "alpha", 0);
  std::vector<std::string> pipes;
  pipes.reserve(kSegments + 1);
  for (int k = 0; k < kSegments; ++k)
    pipes.push_back(session + "/alpha.segment" + std::to_string(k) + ".tlog");
  pipes.push_back(log);
  std::string make = "set -e\n";
  for (const auto& pipe : pipes) make += "mkfifo '" + pipe + "'\n";
  env.SetStub("alpha", make + "exit 0\n");
  const std::string after_alpha =
      "while [ ! -p '" + log + "' ]; do sleep 0.01; done\nexit 0\n";
  env.SetStubs({"beta", "hardware_node"}, after_alpha);

  int quiet_ms = 0;
  int longest_quiet_ms = 0;
  const auto await_beat = [&](int ms) {
    const std::string msg = notify.Receive(ms);
    if (msg.empty()) {
      quiet_ms += ms;
      longest_quiet_ms = std::max(longest_quiet_ms, quiet_ms);
    } else if (msg == "WATCHDOG=1") {
      quiet_ms = 0;
    }
  };
  std::size_t served = 0;
  std::jthread disk{[&] {
    std::vector<bool> done(pipes.size(), false);
    for (int round = 0; round < kHangSeconds * 200 && served < pipes.size();
         ++round) {
      bool opened = false;
      for (std::size_t i = 0; i < pipes.size(); ++i) {
        if (done[i]) continue;
        const int fd =
            ::open(pipes[i].c_str(), O_WRONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        await_beat(kHoldMs);
        ::close(fd);
        done[i] = true;
        ++served;
        opened = true;
      }
      if (!opened) await_beat(5);
    }
  }};
  const int status = env.Run();
  disk.join();
  EXPECT_EQ(status, 0);
  ASSERT_EQ(served, pipes.size()) << "the summary did not read every log file";
  EXPECT_LT(longest_quiet_ms, kWatchdogMs);
  const std::string manifest = env.manifest();
  EXPECT_NE(manifest.find("\"end_wall_ns\": "), std::string::npos);
  EXPECT_EQ(manifest.find("\n  \"end_wall_ns\": 0,"), std::string::npos)
      << manifest;
}

// REQ-OPS-07
TEST(Supervision, AHungSessionEndStopsFeedingTheServiceWatchdog) {
  NotifySocket notify{"200000"};
  ASSERT_GE(notify.fd(), 0);
  constexpr int kWatchdogMs = 200;
  SupervisionEnv env;
  env.options.max_restarts = 0;
  const std::string log = NodeLogPath(env.run_dir(), "alpha", 0);
  env.SetStub("alpha", "mkfifo '" + log + "'\nexit 0\n");
  const std::string after_alpha =
      "while [ ! -p '" + log + "' ]; do sleep 0.01; done\nexit 0\n";
  env.SetStubs({"beta", "hardware_node"}, after_alpha);
  bool held = false;
  std::string while_hung;
  bool resumed = false;
  std::jthread disk{[&] {
    int fd = -1;
    for (int round = 0; round < kHangSeconds * 200 && fd < 0; ++round) {
      fd = ::open(log.c_str(), O_WRONLY | O_NONBLOCK | O_CLOEXEC);
      if (fd < 0) (void)notify.Receive(5);
    }
    if (fd < 0) return;
    held = true;
    notify.Drain();
    while_hung = notify.Receive(kWatchdogMs);
    ::close(fd);
    while (!resumed) {
      const std::string message = notify.Receive(kHangSeconds * 1000);
      if (message.empty()) break;
      resumed = message == "WATCHDOG=1";
    }
  }};
  const int status = env.Run();
  disk.join();
  EXPECT_EQ(status, 0);
  ASSERT_TRUE(held) << "the summary never opened alpha's log";
  EXPECT_EQ(while_hung, "");
  EXPECT_TRUE(resumed) << "no WATCHDOG=1 after the held read returned";
}

// REQ-OPS-08
TEST(Supervision, SessionEndTimeIsDurableBeforeTheLogSummary) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  const std::string log = NodeLogPath(env.run_dir(), "alpha", 0);
  const std::string live = env.manifest_path();
  env.SetStub("alpha",
              ": > '" + log + ".capped'\nmkfifo '" + log + "'\nexit 0\n");
  const std::string after_alpha =
      "while [ ! -p '" + log + "' ]; do sleep 0.01; done\nexit 0\n";
  env.SetStubs({"beta", "hardware_node"}, after_alpha);
  const auto ended = [](const std::string& text) {
    return text.find("\n  \"end_wall_ns\": ") != std::string::npos &&
           text.find("\n  \"end_wall_ns\": 0,") == std::string::npos &&
           ManifestEntry(text, "alpha").find("\"log_capped\": true") !=
               std::string::npos;
  };
  std::atomic<bool> synced_end{false};
  env.options.sync_file = [&](int fd) {
    const int result = ::fsync(fd);
    struct stat status {};
    if (::fstat(fd, &status) == 0 && S_ISDIR(status.st_mode))
      synced_end = ended(ReadIfExists(live));
    return result;
  };
  bool held = false;
  bool on_disk_while_held = false;
  bool durable_while_held = false;
  std::jthread disk{[&](const std::stop_token& stop) {
    int fd = -1;
    held = WaitFor(stop, [&] {
      if (fd < 0) fd = ::open(log.c_str(), O_WRONLY | O_NONBLOCK | O_CLOEXEC);
      return fd >= 0;
    });
    if (!held) return;
    on_disk_while_held = ended(ReadIfExists(live));
    durable_while_held = synced_end.load();
    ::close(fd);
  }};
  const int status = env.Run();
  disk.join();
  EXPECT_EQ(status, 0);
  ASSERT_TRUE(held) << "the summary never opened alpha's log";
  EXPECT_TRUE(on_disk_while_held);
  EXPECT_TRUE(durable_while_held);
}

#ifdef __linux__
TEST(Supervision, NotifierSupportsAbstractSocketNames) {
  const std::string path = "@tn_" + std::to_string(GenerateSessionId());
  const int sock = ::socket(AF_UNIX, SOCK_DGRAM, 0);
  ASSERT_GE(sock, 0);
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  std::memcpy(address.sun_path, path.data(), path.size());
  address.sun_path[0] = '\0';
  ASSERT_EQ(::bind(sock, reinterpret_cast<const sockaddr*>(&address),
                   static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) +
                                          path.size())),
            0);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    ::close(sock);
    ::setenv("NOTIFY_SOCKET", path.c_str(), 1);
    ServiceNotifier notifier;
    notifier.Send("WATCHDOG=1");
    ::_exit(0);
  }
  pollfd ready{sock, POLLIN, 0};
  const int received = ::poll(&ready, 1, kHangSeconds * 1000);
  char buffer[64]{};
  ssize_t size = 0;
  if (received > 0) size = ::recv(sock, buffer, sizeof(buffer), 0);
  int status = 0;
  ::waitpid(child, &status, 0);
  EXPECT_EQ(
      std::string(buffer, static_cast<std::size_t>(std::max<ssize_t>(size, 0))),
      "WATCHDOG=1");
  ::close(sock);
}
#endif

// REQ-OPS-07
TEST(Supervision, HeldRegistryLockDoesNotStallSupervision) {
  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  const std::string runs = env.file("runs");
  env.SetStubs({"hardware_node", "alpha", "beta"},
               TrappedRun(runs, kLoopUntilStopped));
  introspect::PrepareRegistry();
  const introspect::RegistryLock held{ShmObjectName(introspect::kRegistryPath)};
  const pid_t launcher = ::fork();
  ASSERT_GE(launcher, 0);
  if (launcher == 0) ::_exit(env.Run());
  const bool started =
      WaitFor(std::stop_token{}, [&] { return ReadLines(runs).size() == 3; });
  ::kill(launcher, SIGTERM);
  int status = 0;
  pid_t reaped = 0;
  (void)WaitFor(std::stop_token{}, [&] {
    if (reaped == launcher) return true;
    reaped = ::waitpid(launcher, &status, WNOHANG);
    return reaped == launcher || (reaped < 0 && errno != EINTR);
  });
  if (reaped != launcher) {
    ::kill(launcher, SIGKILL);
    while (::waitpid(launcher, &status, 0) < 0 && errno == EINTR) {
    }
  }
  EXPECT_TRUE(started) << "not every member started";
  EXPECT_EQ(reaped, launcher) << "supervision stalled on the registry lock";
  EXPECT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  EXPECT_EQ(ReadLines(runs).size(), 3u);
}

// REQ-OPS-02
TEST(Supervision, SecondLaunchInTheNamespaceIsRefused) {
  int ready[2];
  ASSERT_EQ(::pipe(ready), 0);
  const pid_t holder = ::fork();
  ASSERT_GE(holder, 0);
  if (holder == 0) {
    ::close(ready[0]);
    std::string error;
    const auto lock = SessionLock::Acquire(error);
    const char held = lock ? 1 : 0;
    if (::write(ready[1], &held, 1) != 1 || !lock) ::_exit(1);
    for (;;) ::pause();
  }
  ::close(ready[1]);
  char held = 0;
  const bool reported = ::read(ready[0], &held, 1) == 1;
  ::close(ready[0]);
  const auto make_env = [](bool describe_only) {
    SupervisionEnv env;
    env.options.describe_only = describe_only;
    env.SetStubs({"alpha", "beta"}, "exit 0\n");
    return env;
  };
  auto second = make_env(false);
  auto describe = make_env(true);
  ::testing::internal::CaptureStderr();
  const int refused = second.Run();
  const std::string error = ::testing::internal::GetCapturedStderr();
  const int described = describe.Run();
  ::kill(holder, SIGKILL);
  while (::waitpid(holder, nullptr, 0) < 0 && errno == EINTR) {
  }
  ASSERT_TRUE(reported && held == 1);
  EXPECT_EQ(refused, 1);
  EXPECT_NE(error.find("pid " + std::to_string(holder)), std::string::npos)
      << error;
  EXPECT_FALSE(std::filesystem::exists(second.run_dir()));
  EXPECT_EQ(described, 0);
  auto after = make_env(false);
  EXPECT_EQ(after.Run(), 0);
}

std::vector<std::string> LockFiles() {
  std::vector<std::string> names;
  std::error_code error;
  for (const auto& entry : std::filesystem::directory_iterator{
           introspect::LockDirectory(), error}) {
    const std::string name = entry.path().filename().string();
    if (name.starts_with("talos-") && name.ends_with(".lock"))
      names.push_back(name);
  }
  std::sort(names.begin(), names.end());
  return names;
}

bool SegmentExists(const std::string& mapped) {
  const int fd = ::shm_open(mapped.c_str(), O_RDONLY, 0);
  if (fd >= 0) ::close(fd);
  return fd >= 0;
}

void RemoveRegistry() {
  introspect::RegistryMapping::unlink();
  ::unlink(introspect::LockFilePath(ShmObjectName(introspect::kRegistryPath))
               .c_str());
}

// REQ-OPS-03
TEST(Supervision, ANamespacedSessionLeavesNoNamesBehind) {
  const std::string registry = ShmObjectName(introspect::kRegistryPath);
  ASSERT_TRUE(registry.starts_with("/~"))
      << "not in a test namespace: " << registry;
  const std::string registry_lock = introspect::LockFilePath(registry);
  const std::string session_lock =
      introspect::LockFilePath(ShmObjectName(kSessionLockName));
  SupervisionEnv env;
  env.SetStubs({"alpha", "beta"}, "exit 0\n");
  const std::vector<std::string> before = LockFiles();
  bool held_all = false;
  env.options.member_spawned = [&](const std::string&) {
    held_all = SegmentExists(registry) &&
               std::filesystem::exists(registry_lock) &&
               std::filesystem::exists(session_lock);
  };
  EXPECT_EQ(env.Run(), 0);
  ASSERT_TRUE(held_all);
  EXPECT_FALSE(SegmentExists(registry)) << registry;
  EXPECT_FALSE(std::filesystem::exists(registry_lock)) << registry_lock;
  EXPECT_FALSE(std::filesystem::exists(session_lock)) << session_lock;
  const std::vector<std::string> after = LockFiles();
  std::vector<std::string> added;
  std::set_difference(after.begin(), after.end(), before.begin(), before.end(),
                      std::back_inserter(added));
  EXPECT_TRUE(added.empty()) << ::testing::PrintToString(added);
}

// REQ-OPS-03
TEST(Supervision, ALiveRowOfAnotherSessionKeepsTheRegistry) {
  const std::string registry = ShmObjectName(introspect::kRegistryPath);
  const std::string registry_lock = introspect::LockFilePath(registry);
  SupervisionEnv env;
  env.SetStubs({"alpha", "beta"}, "exit 0\n");
  std::optional<introspect::NodeRegistration> foreign;
  foreign.emplace(introspect::NodeRegistration::Identity{
      "foreign", "//example/foreign:node", env.options.session_id + 1, 0});
  EXPECT_EQ(env.Run(), 0);
  EXPECT_TRUE(SegmentExists(registry));
  EXPECT_TRUE(std::filesystem::exists(registry_lock));
  foreign.reset();
  RemoveRegistry();
}

// REQ-OPS-03
TEST(Supervision, AHeldRegistryLockKeepsTheRegistry) {
  const std::string registry = ShmObjectName(introspect::kRegistryPath);
  const std::string registry_lock = introspect::LockFilePath(registry);
  SupervisionEnv env;
  env.SetStubs({"alpha", "beta"}, "exit 0\n");
  introspect::PrepareRegistry();
  std::optional<introspect::RegistryLock> held;
  held.emplace(registry, 0ms);
  EXPECT_EQ(env.Run(), 0);
  EXPECT_TRUE(SegmentExists(registry));
  EXPECT_TRUE(std::filesystem::exists(registry_lock));
  held.reset();
  RemoveRegistry();
}

// REQ-OPS-03
TEST(Supervision, ARowWhoseProcessIsGoneDoesNotKeepTheRegistry) {
  const std::string registry = ShmObjectName(introspect::kRegistryPath);
  SupervisionEnv env;
  env.SetStubs({"alpha", "beta"}, "exit 0\n");
  const uint64_t gone = talos::OwnProcessWord() ^ (1ULL << kProcessPidBits);
  ASSERT_FALSE(talos::ProcessWordAlive(gone));
  const introspect::NodeRegistration registration{
      {"gone", "//example/gone:node", env.options.session_id + 1, 0}};
  bool planted = false;
  {
    introspect::RegistryMapping mapping;
    for (auto& row : mapping.header()->nodes) {
      if (row.state.load(std::memory_order_acquire) !=
              static_cast<uint64_t>(introspect::SlotState::ACTIVE) ||
          row.session_id != env.options.session_id + 1)
        continue;
      row.pid_start = gone >> kProcessPidBits;
      planted = true;
      break;
    }
  }
  ASSERT_TRUE(planted) << "no row to plant";
  EXPECT_EQ(env.Run(), 0);
  EXPECT_FALSE(SegmentExists(registry));
  RemoveRegistry();
}

// REQ-OPS-08
TEST(Supervision, StuckManifestSyncDelaysNoRestartAndSyncsItLater) {
  SupervisionEnv env;
  env.options.heartbeat_startup_grace_ms = 60'000;
  const std::string runs = env.file("runs");
  env.SetStubs({"hardware_node", "beta"}, kRunUntilStopped);
  env.SetStub(
      "alpha",
      RecordLogArgThen(runs, "case \"$log\" in *alpha.tlog) exit 3;; esac\n" +
                                 std::string{kRunUntilStopped}));
  const std::string live = env.manifest_path();
  std::mutex mutex;
  std::condition_variable release;
  bool released = false;
  std::atomic<bool> synced_restart{false};
  env.options.sync_file = [&](int fd) {
    if (!ReadLines(runs).empty()) {
      std::unique_lock lock{mutex};
      release.wait(lock, [&] { return released; });
    }
    const int result = ::fsync(fd);
    struct stat status {};
    if (::fstat(fd, &status) == 0 && S_ISDIR(status.st_mode)) {
      const std::string text = ReadIfExists(live);
      if (ManifestEntry(text, "alpha").find("\"restart_count\": 1,") !=
              std::string::npos &&
          Running(text)) {
        synced_restart = true;
      }
    }
    return result;
  };
  bool restarted = false;
  std::jthread stopper{[&](const std::stop_token& stop) {
    restarted = WaitFor(stop, [&] { return ReadLines(runs).size() >= 2; });
    {
      const std::lock_guard lock{mutex};
      released = true;
    }
    release.notify_all();
    (void)WaitFor(stop, [&] { return synced_restart.load(); });
    if (!stop.stop_requested()) ::kill(::getpid(), SIGTERM);
  }};
  env.Run();
  stopper.request_stop();
  stopper.join();
  EXPECT_TRUE(restarted) << "the restart waited for a manifest sync";
  EXPECT_TRUE(synced_restart);
}

// REQ-OPS-08
TEST(Supervision, ManifestExistsBeforeFirstSpawnWithBinaryDigests) {
  SupervisionEnv env;
  env.SetStubs({"alpha", "beta"}, "exit 0\n");
  const std::string live = env.manifest_path();
  const std::string hw_sha =
      FileSha256(env.options.binary_overrides["//talOS/bridge:hardware_node"]);
  const std::string alpha_sha =
      FileSha256(env.options.binary_overrides["//example/alpha:node"]);
  const std::string beta_sha =
      FileSha256(env.options.binary_overrides["//example/beta:node"]);
  ASSERT_EQ(hw_sha.size(), 64u);
  ASSERT_EQ(alpha_sha.size(), 64u);
  ASSERT_EQ(beta_sha.size(), 64u);

  int spawn_calls = 0;
  bool existed_at_first_spawn = false;
  std::string manifest_at_first_spawn;
  env.options.member_spawned = [&](const std::string&) {
    if (spawn_calls++ == 0) {
      existed_at_first_spawn = std::filesystem::exists(live);
      manifest_at_first_spawn = ReadIfExists(live);
    }
  };
  EXPECT_EQ(env.Run(), 0);
  EXPECT_EQ(spawn_calls, 3);
  EXPECT_TRUE(existed_at_first_spawn);
  const std::string final_manifest = env.manifest();
  const std::array<std::pair<std::string_view, const std::string*>, 3> expected{
      {{"hardware_node", &hw_sha}, {"alpha", &alpha_sha}, {"beta", &beta_sha}}};
  for (const auto& [name, sha] : expected) {
    SCOPED_TRACE(name);
    const std::string needle = "\"binary_sha256\": \"" + *sha + "\"";
    EXPECT_NE(ManifestEntry(manifest_at_first_spawn, name).find(needle),
              std::string::npos);
    EXPECT_NE(ManifestEntry(final_manifest, name).find(needle),
              std::string::npos);
  }
}

std::jthread PublishStubRow(const LauncherOptions& options,
                            const std::string& pid_file,
                            std::function<void(introspect::NodeRecord&)> tick) {
  return std::jthread{[session_id = options.session_id, pid_file,
                       tick = std::move(tick)](const std::stop_token& stop) {
    pid_t pid = 0;
    (void)WaitFor(stop, [&] {
      std::ifstream input{pid_file};
      return static_cast<bool>(input >> pid) && pid > 0;
    });
    if (pid <= 0) return;
    introspect::NodeRegistration registration{
        {"alpha", "//example/alpha:node", session_id, 0}};
    introspect::RegistryMapping mapping;
    introspect::NodeRecord* stub = nullptr;
    for (auto& row : mapping.header()->nodes) {
      if (row.state.load(std::memory_order_acquire) !=
          static_cast<uint64_t>(introspect::SlotState::ACTIVE)) {
        continue;
      }
      if (row.session_id == session_id &&
          row.pid == static_cast<uint64_t>(::getpid())) {
        row.state.store(static_cast<uint64_t>(introspect::SlotState::CLAIMING),
                        std::memory_order_release);
        row.pid = static_cast<uint64_t>(pid);
        row.pid_start = 0;
        row.heartbeat_monotonic_ns.store(introspect::monotonic_now_ns());
        row.dispatch_count.store(1);
        row.state.store(static_cast<uint64_t>(introspect::SlotState::ACTIVE),
                        std::memory_order_release);
        stub = &row;
        break;
      }
    }
    while (!stop.stop_requested()) {
      if (stub != nullptr) tick(*stub);
      std::this_thread::sleep_for(5ms);
    }
  }};
}

// REQ-SAFE-29, REQ-OPS-05
TEST(Supervision, StalledLoopIsKilledAndRestartedThoughItsHeartbeatMoves) {
  SupervisionEnv env{"max_restarts = 1\n"};
  constexpr auto kGrace = 1000ms;
  env.options.heartbeat_startup_grace_ms = static_cast<int>(kGrace.count());
  env.options.duration_s = kHangSeconds;
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  env.options.supervision_clock = clock.clock();
  const std::string pid_file = env.file("pid");
  const std::string runs = env.file("runs");
  env.SetStub("alpha", RecordLogArgThen(
                           runs,
                           "case \"$log\" in *restart1.tlog) exit 0;; esac\n"
                           "echo $$ > " +
                               pid_file + ".tmp && mv " + pid_file + ".tmp " +
                               pid_file + "\nexec sleep 60\n"));
  env.SetStub("beta", "exit 0\n");
  auto publisher =
      PublishStubRow(env.options, pid_file, [](introspect::NodeRecord& row) {
        row.heartbeat_monotonic_ns.store(introspect::monotonic_now_ns());
      });
  const uint64_t session = env.options.session_id;
  const std::string live = env.manifest_path();
  testing::SupervisionPasses passes;
  bool stepped = false;
  bool ended_while_held = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    if (!WaitFor(stop, [&] { return Registered("alpha", session); }) ||
        !ObserveTwoPasses(stop, passes)) {
      return;
    }
    clock.HoldAt(start + kGrace);
    if (!WaitFor(stop, [&] {
          SupervisionWakeup::Wake();
          const std::string manifest = ReadIfExists(live);
          if (ManifestRuns(manifest, "alpha").size() < 2) return false;
          for (const char* name : kCoreNodes) {
            const auto member_runs = ManifestRuns(manifest, name);
            if (member_runs.empty() || IsRunning(member_runs.back()))
              return false;
          }
          return true;
        })) {
      return;
    }
    stepped = true;
    clock.HoldAt(start + kGrace + 200ms);
    ended_while_held = SessionEndedWhileHeld(stop);
  }};
  EXPECT_EQ(env.Run(), 0);
  driver.request_stop();
  driver.join();
  publisher.request_stop();
  publisher.join();
  EXPECT_TRUE(stepped);
  EXPECT_TRUE(ended_while_held);
  EXPECT_EQ(ReadLines(runs).size(), 2u);
  const std::string manifest = env.manifest();
  EXPECT_NE(ManifestEntry(manifest, "alpha").find("\"restart_count\": 1"),
            std::string::npos);
  const auto history = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(history.size(), 2u) << manifest;
  EXPECT_NE(history[0].find("\"exit_signal\": " + std::to_string(SIGKILL) +
                            ", \"reason\": \"stalled\""),
            std::string::npos)
      << history[0];
  EXPECT_TRUE(HasReason(history[1], "exit")) << history[1];
}

// REQ-OPS-05
TEST(Supervision, UndescribedNodeAllowedExplicitlyStillMustRegister) {
  SupervisionEnv env{"max_restarts = 1\n"};
  env.options.allow_graph_errors = true;
  env.options.simulation = true;
  env.options.heartbeat_startup_grace_ms = 0;
  env.options.duration_s = kHangSeconds;
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  env.options.supervision_clock = clock.clock();
  const std::string runs = env.file("runs");
  env.SetStub(
      "alpha",
      RecordLogArgThen(runs,
                       "case \"$log\" in *restart1.tlog) exit 0;; esac\n"
                       "exec sleep 60\n"),
      /*answers_describe=*/false);
  env.SetStub("beta", "exit 0\n");
  const std::string live = env.manifest_path();
  testing::SupervisionPasses passes;
  bool stepped = false;
  bool ended_while_held = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    if (!WaitFor(stop,
                 [&] {
                   SupervisionWakeup::Wake();
                   if (ReadLines(runs).empty()) return false;
                   const std::string manifest = ReadIfExists(live);
                   for (const char* name : {"hardware_node", "beta"}) {
                     const auto member_runs = ManifestRuns(manifest, name);
                     if (member_runs.empty() || IsRunning(member_runs.back()))
                       return false;
                   }
                   return true;
                 }) ||
        !ObserveTwoPasses(stop, passes)) {
      return;
    }
    clock.HoldAt(start + kMinHeartbeatTimeout);
    if (!WaitFor(stop, [&] {
          SupervisionWakeup::Wake();
          const std::string manifest = ReadIfExists(live);
          for (const char* name : kCoreNodes) {
            const auto member_runs = ManifestRuns(manifest, name);
            if (member_runs.size() < 2 || IsRunning(member_runs.back()))
              return false;
          }
          return true;
        })) {
      return;
    }
    stepped = true;
    clock.HoldAt(start + kMinHeartbeatTimeout + 200ms);
    ended_while_held = SessionEndedWhileHeld(stop);
  }};
  EXPECT_EQ(env.Run(), 0);
  driver.request_stop();
  driver.join();
  EXPECT_TRUE(stepped);
  EXPECT_TRUE(ended_while_held);
  EXPECT_EQ(ReadLines(runs).size(), 2u);
  const std::string manifest = env.manifest();
  const auto alpha = ManifestEntry(manifest, "alpha");
  EXPECT_NE(alpha.find("\"described\": false"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"restart_count\": 1"), std::string::npos) << alpha;
  const auto history = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(history.size(), 2u) << manifest;
  EXPECT_TRUE(HasReason(history[0], "heartbeat_missing")) << history[0];
}

// REQ-OPS-45
TEST(Supervision, IdleSessionPassesOncePerLookIntervalNotOnAPoll) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.options.duration_s = kHangSeconds;
  env.options.heartbeat_startup_grace_ms = 60'000;
  env.SetStubs({"hardware_node", "alpha", "beta"}, "exec sleep 60\n");
  const std::chrono::nanoseconds look = LivenessLookInterval(
      {HeartbeatTimeout(5000, env.options.heartbeat_periods), {}, {}});
  constexpr uint64_t kPasses = 8;
  testing::SupervisionPasses passes;
  uint64_t counted = 0;
  std::chrono::nanoseconds window{};
  std::jthread stopper{[&](const std::stop_token& stop) {
    (void)WaitFor(stop, [&] { return passes.Started() > 0; });
    const uint64_t base = passes.Started();
    const auto from = std::chrono::steady_clock::now();
    (void)WaitFor(stop, [&] { return passes.Started() - base >= kPasses; });
    counted = passes.Started() - base;
    window = std::chrono::steady_clock::now() - from;
    if (!stop.stop_requested()) ::kill(::getpid(), SIGTERM);
  }};
  env.Run();
  stopper.request_stop();
  stopper.join();
  ASSERT_GE(counted, kPasses);
  const auto ms = [](std::chrono::nanoseconds d) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(d).count();
  };
  EXPECT_GE(window, (static_cast<int64_t>(counted) - 1) * look)
      << counted << " passes in " << ms(window) << " ms (look=" << ms(look)
      << " ms)";
}

// REQ-OPS-06, REQ-OPS-45
TEST(Supervision, ChildExitAndStopSignalWakeTheSleepingLoop) {
  SupervisionEnv env;
  env.SetNoDeadlines(/*duration_s=*/60);
  const std::string runs = env.file("runs");
  const std::string trigger = env.file("exit");
  env.SetStubs({"hardware_node", "beta"},
               RecordLogArgThen(runs, "exec sleep 60\n"));
  env.SetStub("alpha",
              RecordLogArgThen(runs, "while [ ! -e " + trigger +
                                         " ]; do sleep 0.01; done\nexit 3\n"));
  const std::string live = env.manifest_path();
  std::atomic<bool> returned{false};
  std::thread launcher{[&] {
    sigset_t blocked;
    sigemptyset(&blocked);
    sigaddset(&blocked, SIGCHLD);
    sigaddset(&blocked, SIGTERM);
    ::pthread_sigmask(SIG_BLOCK, &blocked, nullptr);
    env.Run();
    returned = true;
  }};
  bool reaped = false;
  bool stopped = false;
  if (WaitFor(std::stop_token{}, [&] { return ReadLines(runs).size() == 3; })) {
    WriteTextFile(trigger, "");
    reaped = WaitFor(std::stop_token{}, [&] {
      const auto history = ManifestRuns(ReadIfExists(live), "alpha");
      return !history.empty() && HasReason(history.back(), "crash");
    });
  }
  if (reaped) {
    ::kill(::getpid(), SIGTERM);
    stopped = WaitFor(std::stop_token{}, [&] { return returned.load(); });
  }
  launcher.join();
  EXPECT_TRUE(reaped) << "alpha's exit waited for the loop's next deadline";
  EXPECT_TRUE(stopped) << "SIGTERM waited for the loop's next deadline";
}

// REQ-OPS-11, REQ-OPS-45
TEST(Supervision, SessionDirectoryLockIsRefreshedAndRetakenWhileHeld) {
  SupervisionEnv env;
  std::atomic<int> refreshes{0};
  env.options.session_file_job =
      [&refreshes](SessionFileJob kind, const std::function<void()>& run) {
        run();
        if (kind == SessionFileJob::kLockRefresh) ++refreshes;
      };
  env.SetHourPlusDeadlines();
  testing::SteppedClock clock;
  env.options.supervision_clock = clock.clock();
  const std::string runs = env.file("runs");
  env.SetStubs({"hardware_node", "alpha", "beta"},
               TrappedRun(runs, kLoopUntilStopped));
  const std::string dir = env.run_dir();
  const std::string lock = dir + "/" + std::string{kSessionDirectoryLockFile};
  const std::string talos_log = env.talos_log_path();
  constexpr time_t kAged = 1'000'000;
  const auto age = [&lock] {
    const timespec times[2] = {{kAged, 0}, {kAged, 0}};
    return ::utimensat(AT_FDCWD, lock.c_str(), times, 0) == 0;
  };
  const auto aged = [&lock] {
    struct stat status {};
    return ::stat(lock.c_str(), &status) == 0 && status.st_mtime == kAged;
  };
  constexpr std::string_view kRetaken = "was removed while this session held";
  const auto reports = [&talos_log, kRetaken] {
    const std::string text = ReadIfExists(talos_log);
    std::size_t count = 0;
    for (std::size_t at = text.find(kRetaken); at != std::string::npos;
         at = text.find(kRetaken, at + 1)) {
      ++count;
    }
    return count;
  };
  testing::SupervisionPasses passes;
  bool started = false;
  bool aged_before_due = false;
  bool touched_when_due = false;
  bool retaken = false;
  bool retaken_again = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const auto refreshed = [&](int count) {
      return WaitFor(stop, [&] { return refreshes.load() >= count; });
    };
    started = WaitFor(stop, [&] { return ReadLines(runs).size() == 3; }) &&
              refreshed(1) && age();
    const std::chrono::nanoseconds half =
        std::chrono::nanoseconds{kLockFileRefresh} / 2;
    if (started) {
      clock.Advance(half);
      aged_before_due =
          ObserveTwoPasses(stop, passes) && refreshes.load() == 1 && aged();
      clock.Advance(half);
      touched_when_due = refreshed(2) && !aged();
      int expected = 2;
      for (bool* outcome : {&retaken, &retaken_again}) {
        ::unlink(lock.c_str());
        clock.Advance(kLockFileRefresh);
        *outcome =
            refreshed(++expected) && SessionDirectoryLock::Held(dir, false);
      }
      (void)WaitFor(stop, [&] { return reports() > 0; });
      if (!ObserveTwoPasses(stop, passes))
        ADD_FAILURE() << "no pass after report";
    }
    ::kill(::getpid(), SIGTERM);
  }};
  env.Run();
  driver.join();
  ASSERT_TRUE(started);
  EXPECT_TRUE(aged_before_due);
  EXPECT_TRUE(touched_when_due);
  EXPECT_TRUE(retaken);
  EXPECT_TRUE(retaken_again);
  EXPECT_EQ(reports(), 1u) << ReadIfExists(talos_log);
}

// REQ-OPS-11, REQ-OPS-30
TEST(Supervision, ManifestRecordsLockLossRetakeCriticalAndStudioBridge) {
  SupervisionEnv env;
  env.MakeAlphaNonCritical();
  env.SetHourPlusDeadlines();
  env.options.start_studio_bridge = true;
  testing::SteppedClock clock;
  env.options.supervision_clock = clock.clock();
  std::atomic<bool> block_dir_lock{false};
  env.options.lock_session_directory = [&block_dir_lock](int fd, int op) {
    if (block_dir_lock.load()) {
      errno = EWOULDBLOCK;
      return -1;
    }
    return ::flock(fd, op);
  };
  const std::string runs = env.file("runs");
  env.SetStubs({"hardware_node", "alpha", "beta"},
               TrappedRun(runs, kLoopUntilStopped));
  env.SetStub("studio_bridge", kRunUntilStopped);

  const std::string dir_lock =
      env.run_dir() + "/" + std::string{kSessionDirectoryLockFile};
  const std::string session_lock =
      introspect::LockFilePath(ShmObjectName(kSessionLockName));
  const std::string live = env.manifest_path();

  testing::SupervisionPasses passes;
  bool started = false;
  bool initial_false = false;
  bool live_retaken = false;
  bool live_dir_lost = false;
  bool live_session_lost = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    started = WaitFor(stop, [&] { return ReadLines(runs).size() == 3; }) &&
              ObserveTwoPasses(stop, passes);
    if (started) {
      const std::string before = ReadIfExists(live);
      initial_false =
          before.find("\"session_lock_lost\": false") != std::string::npos &&
          before.find("\"directory_lock_lost\": false") != std::string::npos &&
          before.find("\"directory_lock_retaken\": false") != std::string::npos;

      const auto trigger_and_wait = [&](const std::string& path_to_unlink,
                                        std::string_view key) {
        ::unlink(path_to_unlink.c_str());
        clock.Advance(kLockFileRefresh);
        SupervisionWakeup::Wake();
        return WaitFor(stop, [&] {
          return ReadIfExists(live).find(key) != std::string::npos;
        });
      };
      live_retaken =
          trigger_and_wait(dir_lock, "\"directory_lock_retaken\": true");
      block_dir_lock.store(true);
      live_dir_lost =
          trigger_and_wait(dir_lock, "\"directory_lock_lost\": true");
      live_session_lost =
          trigger_and_wait(session_lock, "\"session_lock_lost\": true");
    }
    ::kill(::getpid(), SIGTERM);
  }};
  env.Run();
  driver.join();

  ASSERT_TRUE(started);
  EXPECT_TRUE(initial_false);
  EXPECT_TRUE(live_retaken);
  EXPECT_TRUE(live_dir_lost);
  EXPECT_TRUE(live_session_lost);

  const std::string final_manifest = env.manifest();
  for (const char* flag :
       {"\"session_lock_lost\": true", "\"directory_lock_lost\": true",
        "\"directory_lock_retaken\": true"}) {
    EXPECT_NE(final_manifest.find(flag), std::string::npos) << final_manifest;
  }
  const auto expect_role = [&](const char* name, bool critical, bool bridge) {
    const std::string entry = ManifestEntry(final_manifest, name);
    EXPECT_NE(
        entry.find(critical ? "\"critical\": true" : "\"critical\": false"),
        std::string::npos)
        << entry;
    EXPECT_NE(entry.find(bridge ? "\"studio_bridge\": true"
                                : "\"studio_bridge\": false"),
              std::string::npos)
        << entry;
  };
  expect_role("hardware_node", true, false);
  expect_role("alpha", false, false);
  expect_role("beta", true, false);
  expect_role("studio_bridge", false, true);
}

SupervisionEnv MakeNothingDueEnv(std::string& runs_out,
                                 std::string_view member_prefix = {}) {
  SupervisionEnv env;
  env.SetNoDeadlines();
  runs_out = env.file("runs");
  env.SetStubs({"hardware_node", "alpha", "beta"},
               std::string{member_prefix} +
                   RecordLogArgThen(runs_out, "exec sleep 60\n"));
  return env;
}

SupervisionEnv MakeBridgeEnv(std::string& runs_out,
                             testing::SteppedClock& clock) {
  SupervisionEnv env = MakeNothingDueEnv(runs_out);
  env.options.max_restarts = 3;
  env.options.start_studio_bridge = true;
  env.options.supervision_clock = clock.clock();
  return env;
}

void ExpectPeersUndisturbed(const std::string& manifest,
                            const std::string& before_manifest = {}) {
  for (const char* name : kCoreNodes) {
    SCOPED_TRACE(name);
    const std::string entry = ManifestEntry(manifest, name);
    EXPECT_EQ(EntryInteger(entry, "restart_count"), 0) << entry;
    if (!before_manifest.empty()) {
      EXPECT_EQ(EntryInteger(entry, "pid"),
                EntryInteger(ManifestEntry(before_manifest, name), "pid"))
          << entry;
    }
    EXPECT_EQ(ManifestRuns(manifest, name).size(), 1u) << manifest;
  }
}

// REQ-OPS-06, REQ-OPS-45
TEST(Supervision, StopTimeoutAloneWakesTheLoop) {
  std::string runs;
  auto env = MakeNothingDueEnv(runs, "trap '' INT HUP\n");
  std::atomic<bool> returned{false};
  bool rescued = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    if (!WaitFor(stop, [&] { return ReadLines(runs).size() == 3; })) {
      ADD_FAILURE() << "a node never recorded its start";
    }
    ::kill(::getpid(), SIGTERM);
    if (!WaitFor(
            stop, [&] { return returned.load(); },
            kStopTimeout + std::chrono::seconds{kHangSeconds})) {
      rescued = true;
      SupervisionWakeup::Wake();
    }
  }};
  env.Run();
  returned = true;
  driver.join();
  EXPECT_FALSE(rescued) << "the stop timeout's SIGKILL waited for a wake";
  const auto history = ManifestRuns(env.manifest(), "alpha");
  ASSERT_FALSE(history.empty());
  EXPECT_TRUE(HasReason(history.back(), "stop_timeout")) << history.back();
}

// REQ-OPS-30, REQ-OPS-45
TEST(Supervision, StudioBridgeRestartAloneWakesTheLoop) {
  std::string runs;
  auto env = MakeNothingDueEnv(runs);
  const std::string attempts = env.file("attempts");
  env.options.max_restarts = 1;
  env.options.start_studio_bridge = true;
  env.SetStub("studio_bridge", "echo x >> " + attempts + "\nexit 1\n");
  bool retried = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    retried = WaitFor(stop, [&] { return ReadLines(attempts).size() >= 2; });
    ::kill(::getpid(), SIGTERM);
  }};
  env.Run();
  driver.join();
  EXPECT_TRUE(retried) << "the bridge's restart waited for an unrelated wake";
}

// REQ-OPS-45
TEST(Supervision, NextSupervisionWakeSelectsEarliestActiveTerm) {
  constexpr SupervisionTime kT0 = SupervisionTime{} + 1h;
  const SupervisionTime kFar = kT0 + 10h;
  EXPECT_EQ(NextSupervisionWake(SupervisionWakeInputs{.now = kT0}),
            SupervisionTime::max());

  const auto baseline = [&] {
    SupervisionWakeInputs inputs;
    inputs.now = kT0;
    inputs.watchdog = std::chrono::hours{12};
    inputs.next_lock_refresh = kFar;
    inputs.session_deadline = kFar;
    inputs.studio_next_check = kFar;
    return inputs;
  };

  {
    auto inputs = baseline();
    inputs.watchdog = 100ms;
    EXPECT_EQ(NextSupervisionWake(inputs), kT0 + 100ms);
  }
  {
    auto inputs = baseline();
    inputs.next_lock_refresh = kT0 + kLockFileRefresh;
    EXPECT_EQ(NextSupervisionWake(inputs), kT0 + kLockFileRefresh);
  }
  {
    auto inputs = baseline();
    inputs.session_deadline = kT0 + 5s;
    EXPECT_EQ(NextSupervisionWake(inputs), kT0 + 5s);
    inputs.stop_phase = SupervisionStopPhase::kBridge;
    inputs.bridge_killed = true;
    EXPECT_EQ(NextSupervisionWake(inputs), kFar);
    inputs.stop_phase = SupervisionStopPhase::kAllSignaled;
    inputs.shutdown_deadline = kT0;
    EXPECT_EQ(NextSupervisionWake(inputs), kFar);
  }
  {
    auto inputs = baseline();
    inputs.sim_schedule_polling = true;
    EXPECT_EQ(NextSupervisionWake(inputs), kT0 + kSimScheduleStartPoll);
    inputs.stop_phase = SupervisionStopPhase::kAllSignaled;
    inputs.shutdown_deadline = kT0;
    EXPECT_EQ(NextSupervisionWake(inputs), kFar);
  }
  {
    auto inputs = baseline();
    inputs.bridge_protocol_polling = true;
    EXPECT_EQ(NextSupervisionWake(inputs), kT0 + kBridgeProtocolPoll);
    inputs.stop_phase = SupervisionStopPhase::kBridge;
    inputs.bridge_killed = true;
    EXPECT_EQ(NextSupervisionWake(inputs), kFar);
  }
  {
    const std::array looks{kT0 + 400ms, kT0 + 125ms, kT0 + 300ms};
    auto inputs = baseline();
    inputs.member_next_looks = looks;
    EXPECT_EQ(NextSupervisionWake(inputs), kT0 + 125ms);
    inputs.stop_phase = SupervisionStopPhase::kAllSignaled;
    inputs.shutdown_deadline = kT0;
    EXPECT_EQ(NextSupervisionWake(inputs), kFar);
  }
  {
    const std::array restarts{kT0 + 200ms, kT0 + 50ms};
    auto inputs = baseline();
    inputs.pending_restarts = restarts;
    EXPECT_EQ(NextSupervisionWake(inputs), kT0 + 50ms);
    inputs.stop_phase = SupervisionStopPhase::kBridge;
    inputs.bridge_killed = true;
    EXPECT_EQ(NextSupervisionWake(inputs), kT0 + 50ms);
  }
  {
    auto inputs = baseline();
    inputs.studio_next_check = kT0 + kStudioBridgeSettleInterval;
    EXPECT_EQ(NextSupervisionWake(inputs), kT0 + kStudioBridgeSettleInterval);
  }
  {
    auto inputs = baseline();
    inputs.stop_phase = SupervisionStopPhase::kBridge;
    inputs.bridge_stop_deadline = kT0 + kBridgeStopTimeout;
    EXPECT_EQ(NextSupervisionWake(inputs), kT0 + kBridgeQuiescePoll);
    inputs.bridge_stop_deadline = kT0 + 2ms;
    EXPECT_EQ(NextSupervisionWake(inputs), kT0 + 2ms);
    inputs.bridge_killed = true;
    EXPECT_EQ(NextSupervisionWake(inputs), kFar);
    inputs.bridge_killed = false;
    inputs.bridge_stop_deadline = kT0;
    EXPECT_EQ(NextSupervisionWake(inputs), kFar);
  }
  {
    auto inputs = baseline();
    inputs.stop_phase = SupervisionStopPhase::kAllSignaled;
    inputs.shutdown_deadline = kT0 + kStopTimeout;
    EXPECT_EQ(NextSupervisionWake(inputs), kT0 + kStopTimeout);
    inputs.shutdown_deadline = kT0;
    EXPECT_EQ(NextSupervisionWake(inputs), kFar);
  }
}

// REQ-OPS-07, REQ-OPS-45
TEST(Supervision, WatchdogAloneWakesTheLoop) {
  NotifySocket notify{"200000"};
  ASSERT_GE(notify.fd(), 0);
  std::string runs;
  auto env = MakeNothingDueEnv(runs);
  int pings = 0;
  std::jthread driver{[&](const std::stop_token& stop) {
    for (int datagrams = 0;
         !stop.stop_requested() && pings < 3 && datagrams < 10; ++datagrams) {
      const std::string msg = notify.Receive(kHangSeconds * 1000);
      if (msg.empty()) break;
      if (msg == "WATCHDOG=1") ++pings;
    }
    ::kill(::getpid(), SIGTERM);
  }};
  const int status = env.Run();
  driver.join();
  EXPECT_EQ(status, 0);
  EXPECT_GE(pings, 3) << "WATCHDOG=1 waited for an unrelated wake";
}

// REQ-OPS-45
TEST(Supervision, SessionDurationAloneWakesTheLoop) {
  std::string runs;
  auto env = MakeNothingDueEnv(runs);
  env.options.duration_s = 1;
  std::atomic<bool> returned{false};
  bool rescued = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    if (!WaitFor(stop, [&] { return returned.load(); })) {
      rescued = !returned.load();
      ::kill(::getpid(), SIGTERM);
    }
  }};
  const int status = env.Run();
  returned = true;
  driver.join();
  EXPECT_FALSE(rescued) << "--duration-s waited for an unrelated wake";
  EXPECT_EQ(status, 0);
}

// REQ-OPS-04, REQ-OPS-45
TEST(Supervision, MemberRestartAloneWakesTheLoop) {
  std::string runs;
  auto env = MakeNothingDueEnv(runs);
  const std::string alpha_runs = env.file("alpha_runs");
  env.options.max_restarts = 2;
  env.SetStub("alpha", "echo x >> '" + alpha_runs + "'\n" +
                           testing::CountLines("runs", alpha_runs) +
                           "if [ \"$runs\" -le 2 ]; then exit 1; fi\n"
                           "exec sleep 60\n");
  bool restarted = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    restarted =
        WaitFor(stop, [&] { return ReadLines(alpha_runs).size() >= 3; });
    ::kill(::getpid(), SIGTERM);
  }};
  env.Run();
  driver.join();
  EXPECT_TRUE(restarted);
}

// REQ-OPS-30, REQ-OPS-45
TEST(Supervision, StudioBridgeSettleAloneWakesTheLoop) {
  std::string runs;
  auto env = MakeNothingDueEnv(runs);
  env.options.start_studio_bridge = true;
  env.options.studio_http_port = 8080;
  env.SetStub("studio_bridge", "exec sleep 60\n");
  const std::string talos_log = env.talos_log_path();
  bool settled = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    settled = WaitFor(stop, [&] {
      return ReadIfExists(talos_log).find("Started studio_bridge (pid ") !=
             std::string::npos;
    });
    ::kill(::getpid(), SIGTERM);
  }};
  env.Run();
  driver.join();
  EXPECT_TRUE(settled) << ReadIfExists(talos_log);
}

// REQ-OPS-11, REQ-OPS-45
TEST(Supervision, LockRefreshAloneWakesTheLoop) {
  std::string runs;
  auto env = MakeNothingDueEnv(runs);
  std::atomic<int> refreshes{0};
  env.options.session_file_job =
      [&refreshes](SessionFileJob kind, const std::function<void()>& run) {
        run();
        if (kind == SessionFileJob::kLockRefresh) ++refreshes;
      };
  env.SetHourPlusDeadlines();
  testing::SteppedClock clock;
  env.options.supervision_clock = clock.clock();
  const std::string lock =
      env.run_dir() + "/" + std::string{kSessionDirectoryLockFile};
  constexpr time_t kAged = 1'000'000;
  const auto age = [&lock] {
    const timespec times[2] = {{kAged, 0}, {kAged, 0}};
    return ::utimensat(AT_FDCWD, lock.c_str(), times, 0) == 0;
  };
  const auto aged = [&lock] {
    struct stat status {};
    return ::stat(lock.c_str(), &status) == 0 && status.st_mtime == kAged;
  };
  testing::SupervisionPasses passes;
  bool started = false;
  bool aged_before_due = false;
  bool touched_on_own_wake = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    started = WaitFor(stop, [&] { return ReadLines(runs).size() == 3; }) &&
              WaitFor(stop, [&] { return refreshes.load() >= 1; }) &&
              ObserveTwoPasses(stop, passes) && age();
    if (started) {
      const uint64_t before_advance = passes.Started();
      clock.Advance(kLockFileRefresh - 300ms);
      if (WaitFor(stop, [&] { return passes.Started() > before_advance; })) {
        aged_before_due = aged();
        touched_on_own_wake = WaitFor(stop, [&] { return !aged(); });
      }
    }
    ::kill(::getpid(), SIGTERM);
  }};
  env.Run();
  driver.join();
  ASSERT_TRUE(started);
  EXPECT_TRUE(aged_before_due);
  EXPECT_TRUE(touched_on_own_wake);
}

// REQ-OPS-30
TEST(Supervision, CrashedStudioBridgeRestartsAndNoNodeIsDisturbed) {
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  std::string runs;
  auto env = MakeBridgeEnv(runs, clock);
  const std::string bridge_runs = env.file("bridge_runs");
  const std::string crash = env.file("crash");
  env.SetStub("studio_bridge",
              BridgeRun(bridge_runs, testing::CountLines("runs", bridge_runs) +
                                         "if [ \"$runs\" -eq 1 ]; then\n"
                                         "  while [ ! -e '" +
                                         crash +
                                         "' ]; do sleep 0.01; done\n"
                                         "  kill -KILL $$\n"
                                         "fi\n" +
                                         std::string{kLoopUntilStopped}));
  const std::string live = env.manifest_path();
  testing::SupervisionPasses passes;
  std::string before;
  bool crashed = false;
  bool restarted = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    const auto every_member_ran = [&] {
      if (ReadLines(runs).size() != 3 || ReadLines(bridge_runs).size() != 1)
        return false;
      before = ReadIfExists(live);
      return std::ranges::all_of(kCoreNodes, [&](const char* name) {
        return EntryInteger(ManifestEntry(before, name), "pid") > 0;
      });
    };
    if (WaitFor(stop, every_member_ran)) {
      clock.HoldAt(start + kStudioBridgeSettleInterval);
      if (ObserveTwoPasses(stop, passes)) {
        WriteTextFile(crash, "");
        crashed = WaitFor(stop, [&] {
          const auto history =
              ManifestRuns(ReadIfExists(live), "studio_bridge");
          return !history.empty() && HasReason(history.front(), "crash");
        });
      }
    }
    if (crashed) {
      clock.Release();
      restarted =
          WaitFor(stop, [&] { return ReadLines(bridge_runs).size() == 2; });
    }
    ::kill(::getpid(), SIGTERM);
  }};
  const int status = env.Run();
  driver.join();
  ASSERT_TRUE(crashed);
  EXPECT_TRUE(restarted);
  EXPECT_EQ(status, 0);
  const std::string manifest = env.manifest();
  EXPECT_EQ(
      EntryInteger(ManifestEntry(manifest, "studio_bridge"), "restart_count"),
      1);
  EXPECT_EQ(ManifestRuns(manifest, "studio_bridge").size(), 2u);
  EXPECT_EQ(ReadLines(runs).size(), 3u);
  ExpectPeersUndisturbed(manifest, before);
}

// REQ-OPS-30, REQ-OPS-08, REQ-OPS-34
TEST(Supervision,
     StudioBridgeEphemeralPortRecordedInManifestAndReusedOnRestart) {
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  std::string runs;
  auto env = MakeBridgeEnv(runs, clock);
  const std::string bridge_runs = env.file("bridge_runs");
  const std::string bridge_ports = env.file("bridge_ports");
  const std::string crash = env.file("crash");
  env.options.studio_http_port = 0;
  env.SetStub(
      "studio_bridge",
      BridgeRun(bridge_runs, "echo \"$2\" >> '" + bridge_ports + "'\n" +
                                 testing::CountLines("runs", bridge_runs) +
                                 "if [ \"$runs\" -eq 1 ]; then\n"
                                 "  echo 'bridge starting up'\n"
                                 "  printf 'list'\n"
                                 "  printf 'ening 43210\\n'\n"
                                 "  while [ ! -e '" +
                                 crash +
                                 "' ]; do sleep 0.01; done\n"
                                 "  kill -KILL $$\n"
                                 "fi\n"
                                 "printf 'listening %s\\n' \"$2\"\n" +
                                 std::string{kLoopUntilStopped}));
  const std::string live = env.manifest_path();
  const std::string talos_log = env.talos_log_path();
  bool port_recorded = false;
  bool settled = false;
  bool crashed = false;
  bool restarted = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    port_recorded = WaitFor(stop, [&] {
      if (ReadLines(runs).size() != 3 || ReadLines(bridge_runs).size() != 1)
        return false;
      return EntryInteger(ManifestEntry(ReadIfExists(live), "studio_bridge"),
                          "http_port") == 43210;
    });
    if (port_recorded) {
      clock.HoldAt(start + kStudioBridgeSettleInterval);
      SupervisionWakeup::Wake();
      settled = WaitFor(stop, [&] {
        return ReadIfExists(talos_log).find("Started studio_bridge (pid ") !=
               std::string::npos;
      });
    }
    if (settled) {
      WriteTextFile(crash, "");
      crashed = WaitFor(stop, [&] {
        const auto history = ManifestRuns(ReadIfExists(live), "studio_bridge");
        return !history.empty() && HasReason(history.front(), "crash");
      });
    }
    if (crashed) {
      clock.Release();
      restarted =
          WaitFor(stop, [&] { return ReadLines(bridge_ports).size() == 2; });
    }
    ::kill(::getpid(), SIGTERM);
  }};
  const int status = env.Run();
  driver.join();
  ASSERT_TRUE(port_recorded);
  ASSERT_TRUE(settled);
  ASSERT_TRUE(crashed);
  ASSERT_TRUE(restarted);
  EXPECT_EQ(status, 0);
  EXPECT_EQ(ReadLines(bridge_ports), (std::vector<std::string>{"0", "43210"}));
  const std::string manifest = env.manifest();
  EXPECT_EQ(EntryInteger(ManifestEntry(manifest, "studio_bridge"), "http_port"),
            43210);
  EXPECT_EQ(EntryInteger(ManifestEntry(manifest, "alpha"), "http_port"), -1);
  const std::string log_text = env.talos_log();
  EXPECT_NE(log_text.find("on http://localhost:43210\n"), std::string::npos)
      << log_text;
  EXPECT_EQ(log_text.find("http://localhost:0"), std::string::npos) << log_text;
}

// REQ-OPS-30
TEST(Supervision, FailingStudioBridgeRestartsBoundedTimesThenIsLeft) {
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  std::string runs;
  auto env = MakeBridgeEnv(runs, clock);
  const std::string bridge_runs = env.file("bridge_runs");
  env.SetStub("studio_bridge", BridgeRun(bridge_runs, "exit 0\n"));
  const std::string live = env.manifest_path();
  testing::SupervisionPasses passes;
  std::vector<SupervisionTime> retries;
  bool left = false;
  bool looked_later = false;
  bool nodes_ran = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    nodes_ran = WaitFor(stop, [&] { return ReadLines(runs).size() >= 3; });
    const auto bridge_runs_ended = [&](std::size_t count, int64_t& retry_at) {
      const std::string manifest = ReadIfExists(live);
      retry_at = EntryInteger(ManifestEntry(manifest, "studio_bridge"),
                              "retry_at_monotonic_ns");
      const auto history = ManifestRuns(manifest, "studio_bridge");
      return history.size() == count && !IsRunning(history.back());
    };
    for (std::size_t run = 1; nodes_ran && run <= 3; ++run) {
      int64_t retry_at = 0;
      if (!WaitFor(stop, [&] {
            return bridge_runs_ended(run, retry_at) && retry_at > 0;
          }))
        break;
      retries.emplace_back(std::chrono::nanoseconds{retry_at});
      clock.HoldAt(retries.back());
    }
    if (retries.size() == 3) {
      left = WaitFor(stop, [&] {
        int64_t retry_at = 0;
        return bridge_runs_ended(4, retry_at) && retry_at == 0 &&
               ManifestEntry(ReadIfExists(live), "studio_bridge")
                       .find("\"recorder_failed\": true") != std::string::npos;
      });
    }
    if (left) {
      clock.HoldAt(retries.back() +
                   std::chrono::milliseconds{env.options.restart_window_ms} +
                   kRestartMaxBackoff);
      looked_later = ObserveTwoPasses(stop, passes);
    }
    ::kill(::getpid(), SIGTERM);
  }};
  const int status = env.Run();
  driver.join();
  ASSERT_TRUE(nodes_ran);
  ASSERT_EQ(retries.size(), 3u);
  EXPECT_EQ(retries[0] - start, 50ms);
  EXPECT_EQ(retries[1] - retries[0], 100ms);
  EXPECT_EQ(retries[2] - retries[1], 200ms);
  ASSERT_TRUE(left);
  EXPECT_TRUE(looked_later);
  EXPECT_EQ(ReadLines(bridge_runs).size(), 4u);
  EXPECT_EQ(status, 0);
  const std::string manifest = env.manifest();
  const std::string bridge = ManifestEntry(manifest, "studio_bridge");
  EXPECT_EQ(EntryInteger(bridge, "restart_count"), 3) << bridge;
  EXPECT_EQ(EntryInteger(bridge, "retry_at_monotonic_ns"), 0) << bridge;
  EXPECT_NE(bridge.find("\"recorder_failed\": true"), std::string::npos)
      << bridge;
  EXPECT_NE(env.talos_log().find("will not be restarted again"),
            std::string::npos);
  EXPECT_EQ(ReadLines(runs).size(), 3u);
  ExpectPeersUndisturbed(manifest);
}

// REQ-OPS-30
TEST(Supervision, StudioBridgeWithZeroMaxRestartsGivesUpWithoutRestarting) {
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  std::string runs;
  auto env = MakeBridgeEnv(runs, clock);
  const std::string bridge_runs = env.file("bridge_runs");
  env.options.max_restarts = 0;
  env.SetStub("studio_bridge", BridgeRun(bridge_runs, "exit 1\n"));
  const std::string live = env.manifest_path();
  testing::SupervisionPasses passes;
  bool left = false;
  bool looked_later = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    left = WaitFor(stop, [&] {
      if (ReadLines(runs).size() != 3) return false;
      const std::string manifest = ReadIfExists(live);
      const std::string entry = ManifestEntry(manifest, "studio_bridge");
      const auto history = ManifestRuns(manifest, "studio_bridge");
      return history.size() == 1 && !IsRunning(history.back()) &&
             EntryInteger(entry, "retry_at_monotonic_ns") == 0 &&
             entry.find("\"recorder_failed\": true") != std::string::npos;
    });
    if (left) {
      clock.HoldAt(start +
                   std::chrono::milliseconds{env.options.restart_window_ms} +
                   kRestartMaxBackoff);
      looked_later = ObserveTwoPasses(stop, passes);
    }
    ::kill(::getpid(), SIGTERM);
  }};
  const int status = env.Run();
  driver.join();

  ASSERT_TRUE(left);
  EXPECT_TRUE(looked_later);
  EXPECT_EQ(status, 0);
  EXPECT_EQ(ReadLines(bridge_runs).size(), 1u);
  const std::string manifest = env.manifest();
  const std::string bridge = ManifestEntry(manifest, "studio_bridge");
  EXPECT_EQ(EntryInteger(bridge, "restart_count"), 0) << bridge;
  EXPECT_EQ(EntryInteger(bridge, "retry_at_monotonic_ns"), 0) << bridge;
  EXPECT_EQ(ManifestRuns(manifest, "studio_bridge").size(), 1u);
  EXPECT_NE(bridge.find("\"recorder_failed\": true"), std::string::npos);
  EXPECT_NE(env.talos_log().find("will not be restarted again"),
            std::string::npos);
  EXPECT_EQ(ReadLines(runs).size(), 3u);
  ExpectPeersUndisturbed(manifest);
}

// REQ-OPS-30
TEST(Supervision,
     StudioBridgeSpawnFailureAfterDescribeRestartsOnNonCriticalBackoff) {
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  std::string runs;
  auto env = MakeBridgeEnv(runs, clock);
  std::ostringstream script;
  script << "#!/bin/sh\n"
         << "for arg in \"$@\"; do\n"
         << "  if [ \"$arg\" = \"--describe\" ]; then\n"
         << "    cat <<'TALOS_DESCRIBE'\n"
         << introspect::DescribeToJson(EmptyDescription("studio_bridge"))
         << "TALOS_DESCRIBE\n"
         << "    printf '#!/nonexistent/talos_studio_interp\\n' > \"$0.tmp\"\n"
         << "    chmod +x \"$0.tmp\"\n"
         << "    mv \"$0.tmp\" \"$0\"\n"
         << "    exit 0\n"
         << "  fi\n"
         << "done\n"
         << "exit 0\n";
  env.options.binary_overrides["//studio/bridge:studio_bridge"] =
      testing::WriteStub(env.dir, "studio_bridge.sh", script.str());

  const std::string live = env.manifest_path();
  std::vector<SupervisionTime> retries;
  bool left = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    const auto bridge_failed = [&](std::size_t count, int64_t& retry_at) {
      const std::string manifest = ReadIfExists(live);
      retry_at = EntryInteger(ManifestEntry(manifest, "studio_bridge"),
                              "retry_at_monotonic_ns");
      const auto history = ManifestRuns(manifest, "studio_bridge");
      return history.size() == count &&
             HasReason(history.back(), "spawn_failed");
    };
    for (std::size_t attempt = 1; attempt <= 3; ++attempt) {
      int64_t retry_at = 0;
      if (!WaitFor(stop, [&] {
            return bridge_failed(attempt, retry_at) && retry_at > 0;
          })) {
        break;
      }
      retries.emplace_back(std::chrono::nanoseconds{retry_at});
      clock.HoldAt(retries.back());
      SupervisionWakeup::Wake();
    }
    if (retries.size() == 3) {
      left = WaitFor(stop, [&] {
        int64_t retry_at = 0;
        return bridge_failed(4, retry_at) && retry_at == 0 &&
               ManifestEntry(ReadIfExists(live), "studio_bridge")
                       .find("\"recorder_failed\": true") != std::string::npos;
      });
    }
    if (!WaitFor(stop, [&] { return ReadLines(runs).size() == 3; })) {
      ADD_FAILURE() << "the other members did not all start";
    }
    ::kill(::getpid(), SIGTERM);
  }};

  const int status = env.Run();
  driver.join();
  ASSERT_EQ(retries.size(), 3u);
  EXPECT_EQ(retries[0] - start, 50ms);
  EXPECT_EQ(retries[1] - retries[0], 100ms);
  EXPECT_EQ(retries[2] - retries[1], 200ms);
  ASSERT_TRUE(left);
  EXPECT_EQ(status, 0);
  const std::string manifest = env.manifest();
  const std::string bridge = ManifestEntry(manifest, "studio_bridge");
  EXPECT_EQ(EntryInteger(bridge, "restart_count"), 3) << bridge;
  EXPECT_EQ(EntryInteger(bridge, "retry_at_monotonic_ns"), 0) << bridge;
  EXPECT_NE(bridge.find("\"recorder_failed\": true"), std::string::npos);
  const auto history = ManifestRuns(manifest, "studio_bridge");
  ASSERT_EQ(history.size(), 4u) << manifest;
  for (const auto& run : history) {
    EXPECT_NE(run.find("{\"pid\": -1,"), std::string::npos) << run;
    EXPECT_TRUE(HasReason(run, "spawn_failed")) << run;
  }
  ExpectPeersUndisturbed(manifest);
}

// REQ-OPS-30
TEST(Supervision, StopDuringStudioBridgeBackoffStartsNoBridge) {
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  std::string runs;
  auto env = MakeBridgeEnv(runs, clock);
  const std::string bridge_runs = env.file("bridge_runs");
  const std::string release = env.file("release");
  env.SetStub("alpha", "trap '' INT\n" +
                           RecordLogArgThen(
                               runs, "while [ ! -e '" + release +
                                         "' ]; do sleep 0.01; done\nexit 0\n"));
  env.SetStub("studio_bridge", BridgeRun(bridge_runs, "exit 1\n"));
  const std::string live = env.manifest_path();
  testing::SupervisionPasses passes;
  std::atomic<bool> returned{false};
  bool pending = false;
  bool stopping = false;
  bool rescued = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release_clock{clock};
    const auto stopped = [&](const std::string& manifest, const char* name) {
      const auto history = ManifestRuns(manifest, name);
      return !history.empty() && HasReason(history.back(), "stop");
    };
    pending = WaitFor(stop, [&] {
      return ReadLines(runs).size() == 3 &&
             EntryInteger(ManifestEntry(ReadIfExists(live), "studio_bridge"),
                          "retry_at_monotonic_ns") > 0;
    });
    ::kill(::getpid(), SIGTERM);
    if (pending) {
      stopping = WaitFor(stop, [&] {
        const std::string manifest = ReadIfExists(live);
        return stopped(manifest, "hardware_node") && stopped(manifest, "beta");
      });
    }
    if (stopping) {
      clock.HoldAt(start + kRestartMaxBackoff);
      if (!ObserveTwoPasses(stop, passes)) {
        ADD_FAILURE() << "no two supervision passes past the restart's due";
      }
    }
    WriteTextFile(release, "");
    if (!WaitFor(stop, [&] { return returned.load(); })) rescued = true;
  }};
  const int status = env.Run();
  returned = true;
  driver.join();
  ASSERT_TRUE(pending);
  ASSERT_TRUE(stopping);
  EXPECT_FALSE(rescued);
  EXPECT_EQ(ReadLines(bridge_runs).size(), 1u);
  EXPECT_EQ(status, 0);
  const std::string manifest = env.manifest();
  const std::string bridge = ManifestEntry(manifest, "studio_bridge");
  EXPECT_EQ(EntryInteger(bridge, "retry_at_monotonic_ns"), 0) << bridge;
  EXPECT_EQ(EntryInteger(bridge, "restart_count"), 0) << bridge;
  const auto alpha = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(alpha.size(), 1u) << manifest;
  EXPECT_TRUE(HasReason(alpha.back(), "stop")) << alpha.back();
}

bool AdvanceClockWithHealthyNodes(const std::stop_token& stop,
                                  testing::SteppedClock& clock,
                                  testing::SupervisionPasses& passes,
                                  uint64_t session, SupervisionTime& now,
                                  SupervisionTime target) {
  const auto node_dispatches = [session] {
    std::array<uint64_t, 3> counts{0, 0, 0};
    const auto reader = introspect::RegistryReader::open();
    if (!reader) return counts;
    for (const auto& row : reader->nodes()) {
      if (row.session_id != session) continue;
      for (std::size_t idx = 0; idx < kCoreNodes.size(); ++idx) {
        if (row.name == kCoreNodes[idx]) counts[idx] = row.dispatch_count;
      }
    }
    return counts;
  };
  while (now < target) {
    const auto before_step = node_dispatches();
    if (!WaitFor(stop,
                 [&] {
                   const auto current = node_dispatches();
                   return current[0] > before_step[0] &&
                          current[1] > before_step[1] &&
                          current[2] > before_step[2];
                 }) ||
        !ObserveTwoPasses(stop, passes)) {
      return false;
    }
    const auto remaining = target - now;
    now += remaining < 250ms ? remaining : 250ms;
    clock.HoldAt(now);
    SupervisionWakeup::Wake();
  }
  return true;
}

// REQ-OPS-30
TEST(Supervision, HungStudioBridgeIsKilledAndRestartedWithoutDisturbingNodes) {
  SupervisionEnv env;
  const std::string bridge_runs = env.file("bridge_runs");
  const std::string hang = env.file("hang");
  const std::string hung_ack = hang + ".hung";
  const std::string hold_run2 = env.file("hold_run2");
  const std::string hold_ready = hold_run2 + ".ready";
  WriteTextFile(hold_run2, "");
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  env.options.duration_s = 3600;
  env.options.max_restarts = 2;
  env.options.heartbeat_periods = 1;
  env.options.heartbeat_startup_grace_ms = 500;
  env.options.construction_timeout = 1h;
  env.options.start_studio_bridge = true;
  env.options.supervision_clock = clock.clock();
  env.UseHealthyRegisteringNodes();
  const std::string binary = RunfileFromEnv("TALOS_HANGING_BRIDGE");
  env.SetStub("studio_bridge", "TALOS_HOLD_RUN2_BEFORE_REGISTER='" + hold_run2 +
                                   "' exec " + binary + " '" + bridge_runs +
                                   "' '" + hang + "' once \"$@\"\n");
  const std::string live = env.manifest_path();
  const uint64_t session = env.options.session_id;
  testing::SupervisionPasses passes;
  std::string before;
  bool held_before_register = false;
  std::vector<std::string> held_history;
  bool restarted = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    SupervisionTime now = start;
    const auto ready = [&] {
      const auto lines = ReadLines(bridge_runs);
      if (lines.size() != 1) return false;
      if (!RegisteredPid("studio_bridge", session, ParsePidLine(lines[0])) ||
          !Registered("hardware_node", session) ||
          !Registered("alpha", session) || !Registered("beta", session)) {
        return false;
      }
      before = ReadIfExists(live);
      return std::ranges::all_of(kCoreNodes, [&](const char* name) {
        return EntryInteger(ManifestEntry(before, name), "pid") > 0;
      });
    };
    if (WaitFor(stop, ready)) {
      WriteTextFile(hang, "");
      if (WaitFor(stop, [&] { return std::filesystem::exists(hung_ack); }) &&
          ObserveTwoPasses(stop, passes) &&
          AdvanceClockWithHealthyNodes(stop, clock, passes, session, now,
                                       start + kStudioBridgePeriod)) {
        int64_t retry_at = 0;
        const bool stalled = WaitFor(stop, [&] {
          const std::string manifest = ReadIfExists(live);
          retry_at = EntryInteger(ManifestEntry(manifest, "studio_bridge"),
                                  "retry_at_monotonic_ns");
          const auto history = ManifestRuns(manifest, "studio_bridge");
          return history.size() == 1 && HasReason(history[0], "stalled") &&
                 retry_at > 0;
        });
        if (stalled &&
            AdvanceClockWithHealthyNodes(
                stop, clock, passes, session, now,
                SupervisionTime{std::chrono::nanoseconds{retry_at}})) {
          held_before_register =
              WaitFor(stop,
                      [&] {
                        return std::filesystem::exists(hold_ready) &&
                               ManifestRuns(ReadIfExists(live), "studio_bridge")
                                       .size() >= 2;
                      }) &&
              ObserveTwoPasses(stop, passes) && ObserveTwoPasses(stop, passes);
          if (held_before_register) {
            held_history = ManifestRuns(ReadIfExists(live), "studio_bridge");
          }
          ::remove(hold_run2.c_str());
          if (held_before_register) {
            restarted = WaitFor(stop,
                                [&] {
                                  const auto lines = ReadLines(bridge_runs);
                                  if (lines.size() != 2) return false;
                                  return RegisteredPid("studio_bridge", session,
                                                       ParsePidLine(lines[1]));
                                }) &&
                        ObserveTwoPasses(stop, passes);
          }
        }
      }
    }
    ::kill(::getpid(), SIGTERM);
  }};
  const int status = env.Run();
  driver.join();
  EXPECT_TRUE(held_before_register);
  EXPECT_EQ(held_history.size(), 2u);
  if (held_history.size() >= 2u) {
    EXPECT_TRUE(IsRunning(held_history[1])) << held_history[1];
  }
  EXPECT_TRUE(restarted);
  EXPECT_EQ(status, 0);
  const std::string manifest = env.manifest();
  const std::string bridge = ManifestEntry(manifest, "studio_bridge");
  EXPECT_EQ(EntryInteger(bridge, "restart_count"), 1) << bridge;
  EXPECT_NE(bridge.find("\"loop_tier\": \"observer\""), std::string::npos);
  EXPECT_NE(bridge.find("\"realtime\": \"not_requested\""), std::string::npos);
  const auto history = ManifestRuns(manifest, "studio_bridge");
  ASSERT_EQ(history.size(), 2u) << manifest;
  EXPECT_TRUE(HasReason(history[0], "stalled")) << history[0];
  EXPECT_NE(history[0].find("\"exit_signal\": 9"), std::string::npos);
  ExpectPeersUndisturbed(manifest, before);
}

// REQ-OPS-30
TEST(Supervision, RepeatedlyHangingStudioBridgeExhaustsRestartsAndIsLeft) {
  SupervisionEnv env;
  const std::string bridge_runs = env.file("bridge_runs");
  const std::string hang = env.file("hang");
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  env.options.duration_s = 3600;
  env.options.max_restarts = 2;
  env.options.heartbeat_periods = 1;
  env.options.heartbeat_startup_grace_ms = 500;
  env.options.construction_timeout = 1h;
  env.options.start_studio_bridge = true;
  env.options.supervision_clock = clock.clock();
  env.UseHealthyRegisteringNodes();
  env.SetStub("studio_bridge",
              "exec " + RunfileFromEnv("TALOS_HANGING_BRIDGE") + " '" +
                  bridge_runs + "' '" + hang + "' always \"$@\"\n");
  const std::string live = env.manifest_path();
  const uint64_t session = env.options.session_id;
  testing::SupervisionPasses passes;
  bool left = false;
  std::string failure_detail;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    SupervisionTime now = start;
    const auto run_stalled = [&](std::size_t count, int64_t& retry_at) {
      const std::string manifest = ReadIfExists(live);
      retry_at = EntryInteger(ManifestEntry(manifest, "studio_bridge"),
                              "retry_at_monotonic_ns");
      const auto history = ManifestRuns(manifest, "studio_bridge");
      return history.size() == count && HasReason(history.back(), "stalled");
    };
    const bool nodes_up = WaitFor(stop, [&] {
      return Registered("hardware_node", session) &&
             Registered("alpha", session) && Registered("beta", session);
    });
    if (!nodes_up) failure_detail = "nodes_up";
    for (std::size_t run = 1; nodes_up && run <= 3; ++run) {
      if (!WaitFor(stop,
                   [&] {
                     const auto lines = ReadLines(bridge_runs);
                     return lines.size() == run &&
                            RegisteredPid("studio_bridge", session,
                                          ParsePidLine(lines[run - 1]));
                   }) ||
          !ObserveTwoPasses(stop, passes) ||
          !AdvanceClockWithHealthyNodes(stop, clock, passes, session, now,
                                        now + 1000ms)) {
        failure_detail = "run=" + std::to_string(run);
        break;
      }
      int64_t retry_at = 0;
      if (run <= 2) {
        if (!WaitFor(
                stop,
                [&] { return run_stalled(run, retry_at) && retry_at > 0; }) ||
            !AdvanceClockWithHealthyNodes(
                stop, clock, passes, session, now,
                SupervisionTime{std::chrono::nanoseconds{retry_at}})) {
          failure_detail = "retry run=" + std::to_string(run);
          break;
        }
      } else {
        left = WaitFor(stop, [&] {
          return run_stalled(run, retry_at) && retry_at == 0 &&
                 ManifestEntry(ReadIfExists(live), "studio_bridge")
                         .find("\"recorder_failed\": true") !=
                     std::string::npos;
        });
        if (!left) failure_detail = "left";
      }
    }
    ::kill(::getpid(), SIGTERM);
  }};
  const int status = env.Run();
  driver.join();
  ASSERT_TRUE(left) << failure_detail;
  EXPECT_EQ(status, 0);
  EXPECT_EQ(ReadLines(bridge_runs).size(), 3u);
  const std::string manifest = env.manifest();
  const std::string bridge = ManifestEntry(manifest, "studio_bridge");
  EXPECT_EQ(EntryInteger(bridge, "restart_count"), 2) << bridge;
  EXPECT_EQ(EntryInteger(bridge, "retry_at_monotonic_ns"), 0) << bridge;
  EXPECT_NE(bridge.find("\"recorder_failed\": true"), std::string::npos);
  const auto history = ManifestRuns(manifest, "studio_bridge");
  ASSERT_EQ(history.size(), 3u) << manifest;
  for (const auto& entry : history) {
    EXPECT_TRUE(HasReason(entry, "stalled")) << entry;
  }
  ExpectPeersUndisturbed(manifest);
}

// REQ-OPS-30, REQ-OPS-45
TEST(Supervision, StudioBridgeLivenessAloneWakesTheLoop) {
  SupervisionEnv env;
  const std::string bridge_runs = env.file("bridge_runs");
  const std::string hang = env.file("hang");
  env.options.duration_s = 3600;
  env.options.max_restarts = 0;
  env.options.heartbeat_periods = 1;
  env.options.heartbeat_startup_grace_ms = 2000;
  env.options.construction_timeout = 1h;
  env.options.start_studio_bridge = true;
  env.UseHealthyRegisteringNodes();
  env.SetStub("studio_bridge",
              "exec " + RunfileFromEnv("TALOS_HANGING_BRIDGE") + " '" +
                  bridge_runs + "' '" + hang + "' once \"$@\"\n");
  const std::string live = env.manifest_path();
  const std::string talos_log = env.talos_log_path();
  const uint64_t session = env.options.session_id;
  std::atomic<bool> returned{false};
  bool settled = false;
  bool nodes_exited = false;
  bool rescued = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    std::array<pid_t, 3> pids{0, 0, 0};
    settled = WaitFor(stop, [&] {
      if (ReadLines(bridge_runs).size() != 1 ||
          !Registered("studio_bridge", session) ||
          !Registered("hardware_node", session) ||
          !Registered("alpha", session) || !Registered("beta", session)) {
        return false;
      }
      if (ReadIfExists(talos_log).find("Started studio_bridge (pid ") ==
          std::string::npos) {
        return false;
      }
      const std::string manifest = ReadIfExists(live);
      for (std::size_t i = 0; i < kCoreNodes.size(); ++i) {
        const int64_t pid =
            EntryInteger(ManifestEntry(manifest, kCoreNodes[i]), "pid");
        if (pid <= 0) return false;
        pids[i] = static_cast<pid_t>(pid);
      }
      return true;
    });
    if (settled) {
      for (const pid_t pid : pids) ::kill(pid, SIGTERM);
      nodes_exited = WaitFor(stop, [&] {
        const std::string manifest = ReadIfExists(live);
        return std::ranges::all_of(kCoreNodes, [&](const char* name) {
          const auto runs = ManifestRuns(manifest, name);
          return !runs.empty() && !IsRunning(runs.back());
        });
      });
    }
    if (nodes_exited) {
      WriteTextFile(hang, "");
      if (!WaitFor(stop, [&] { return returned.load(); })) {
        rescued = true;
        ::kill(::getpid(), SIGTERM);
      }
    } else {
      ::kill(::getpid(), SIGTERM);
    }
  }};
  const int status = env.Run();
  returned = true;
  driver.join();
  ASSERT_TRUE(settled);
  ASSERT_TRUE(nodes_exited);
  EXPECT_FALSE(rescued);
  EXPECT_EQ(status, 0);
  const auto history = ManifestRuns(env.manifest(), "studio_bridge");
  ASSERT_EQ(history.size(), 1u);
  EXPECT_TRUE(HasReason(history[0], "stalled")) << history[0];
  EXPECT_NE(history[0].find("\"exit_signal\": 9"), std::string::npos);
}

SupervisionEnv MakeSimScheduleEnv() {
  SupervisionEnv env{"sim_gateway = \"//example/sim_gateway:node\"\n"};
  env.options.simulation = true;
  env.options.remote = "127.0.0.1";
  env.options.start_sim_gateway = true;
  env.options.max_restarts = 0;
  env.options.duration_s = kHangSeconds;
  return env;
}

void ExpectPositiveTimestampFile(const std::string& path) {
  std::string stamp = ReadIfExists(path);
  if (stamp.ends_with('\n')) stamp.pop_back();
  ASSERT_FALSE(stamp.empty()) << path;
  EXPECT_TRUE(std::all_of(stamp.begin(), stamp.end(), [](char c) {
    return c >= '0' && c <= '9';
  })) << stamp;
  EXPECT_GT(std::stoll(stamp), 0);
}

// REQ-DEV-05, REQ-DEV-10
TEST(Supervision, SimGatewayScheduleWaitsForEveryNonObserverLoop) {
  auto env = MakeSimScheduleEnv();
  const std::string gateway_args = env.file("gw_args");
  env.options.start_studio_bridge = true;
  env.SetAlphaInt("construction_ms", 1200);
  env.UseDeliveryLoss("hardware_node", "0,0,0,0,run");
  env.options.binary_overrides["//example/alpha:node"] =
      RunfileFromEnv("TALOS_CONSTRUCTION_NODE");
  env.UseDeliveryLoss("beta", "0,0,0,0,run");
  env.UseDeliveryLoss("sim_gateway", "0,0,0,0,run",
                      "printf '%s\\n' \"$*\" > '" + gateway_args + "'\n",
                      /*extra_log_null=*/true);
  env.SetStub("studio_bridge", "trap 'exit 0' INT TERM\nexec sleep 30\n");

  const std::string start_file =
      env.run_dir() + "/" + std::string{kSimScheduleStartFile};
  const uint64_t session = env.options.session_id;
  bool saw_constructing_without_file = false;
  bool wrote_early = false;
  std::string seen;
  EXPECT_EQ(env.RunUntil(
                [&](const std::string&) {
                  const bool file_exists = std::filesystem::exists(start_file);
                  if (!Registered("alpha", session)) {
                    if (Registered("sim_gateway", session) &&
                        Registered("hardware_node", session) &&
                        Registered("beta", session)) {
                      if (file_exists) wrote_early = true;
                      saw_constructing_without_file = true;
                    }
                    return false;
                  }
                  return file_exists;
                },
                seen),
            0);
  ASSERT_FALSE(seen.empty());
  EXPECT_TRUE(saw_constructing_without_file);
  EXPECT_FALSE(wrote_early);
  EXPECT_FALSE(Registered("studio_bridge", session));
  EXPECT_NE(
      ReadIfExists(gateway_args).find("--schedule-start-file " + start_file),
      std::string::npos);
  ExpectPositiveTimestampFile(start_file);
}

// REQ-DEV-05
TEST(Supervision, CallerScheduleStartFileDisablesLauncherCoordination) {
  auto env = MakeSimScheduleEnv();
  const std::string gateway_args = env.file("gw_args");
  const std::string custom_file = env.file("custom_start");
  env.options.sim_gateway_args = {"--schedule-start-file", custom_file};
  env.UseHealthyRegisteringNodes();
  env.UseDeliveryLoss("sim_gateway", "0,0,0,0,run",
                      "printf '%s\\n' \"$*\" > '" + gateway_args + "'\n",
                      /*extra_log_null=*/true);

  const std::string launcher_file =
      env.run_dir() + "/" + std::string{kSimScheduleStartFile};
  const uint64_t session = env.options.session_id;
  std::string seen;
  EXPECT_EQ(env.RunUntil(
                [session](const std::string&) {
                  return Registered("sim_gateway", session) &&
                         Registered("hardware_node", session) &&
                         Registered("alpha", session) &&
                         Registered("beta", session);
                },
                seen),
            0);
  ASSERT_FALSE(seen.empty());
  const std::string passed = ReadIfExists(gateway_args);
  EXPECT_NE(passed.find("--schedule-start-file " + custom_file),
            std::string::npos)
      << passed;
  EXPECT_EQ(passed.find(std::string{kSimScheduleStartFile}), std::string::npos)
      << passed;
  EXPECT_FALSE(std::filesystem::exists(launcher_file));
  EXPECT_FALSE(std::filesystem::exists(custom_file));
}

// REQ-DEV-10, REQ-DEV-24
TEST(Supervision, SimGatewayEarlyExitStopsScheduleStartPolling) {
  auto env = MakeSimScheduleEnv();
  env.SetNoDeadlines();
  env.SetStubs({"hardware_node", "alpha", "beta"}, "exec sleep 60\n");
  env.SetStub("sim_gateway", "exit 1\n");

  const std::string live = env.manifest_path();
  const std::string start_file =
      env.run_dir() + "/" + std::string{kSimScheduleStartFile};
  testing::SupervisionPasses passes;
  bool gateway_exited = false;
  uint64_t passes_after_exit = 0;
  std::jthread driver{[&](const std::stop_token& stop) {
    gateway_exited = WaitFor(stop, [&] {
      const auto runs = ManifestRuns(ReadIfExists(live), "sim_gateway");
      return !runs.empty() && HasReason(runs.back(), "crash");
    });
    if (gateway_exited) {
      const uint64_t base = passes.Started();
      (void)WaitFor(stop, [&] { return passes.Started() - base >= 4; }, 300ms);
      passes_after_exit = passes.Started() - base;
    }
    ::kill(::getpid(), SIGTERM);
  }};
  EXPECT_EQ(env.Run(), 1);
  driver.join();
  ASSERT_TRUE(gateway_exited);
  EXPECT_LT(passes_after_exit, 4u);
  EXPECT_FALSE(std::filesystem::exists(start_file));
}

// REQ-DEV-10, REQ-DEV-24
TEST(Supervision, NonCriticalExitOrQuarantineDoesNotBlockSimGatewaySchedule) {
  struct Case {
    const char* name;
    int max_restarts;
    const char* alpha_body;
    int expected_status;
    std::size_t expected_alpha_runs;
    bool expect_quarantined;
  };
  for (const Case c : {
           Case{"clean_exit", 5, "exit 0\n", 0, 1u, false},
           Case{"quarantine", 1, "exit 1\n", 1, 2u, true},
       }) {
    SCOPED_TRACE(c.name);
    auto env = MakeSimScheduleEnv();
    env.options.max_restarts = c.max_restarts;
    if (c.expect_quarantined) env.options.restart_window_ms = 60000;
    env.MakeAlphaNonCritical();
    env.UseHealthyRegisteringNodes();
    env.SetStub("alpha", c.alpha_body);
    env.UseDeliveryLoss("sim_gateway", "0,0,0,0,run", {},
                        /*extra_log_null=*/true);

    const std::string start_file =
        env.run_dir() + "/" + std::string{kSimScheduleStartFile};
    std::string seen;
    EXPECT_EQ(env.RunUntil(
                  [&](const std::string& live) {
                    if (!std::filesystem::exists(start_file)) return false;
                    if (c.expect_quarantined) {
                      return ManifestEntry(live, "alpha")
                                 .find("\"quarantined\": true") !=
                             std::string::npos;
                    }
                    const auto runs = ManifestRuns(live, "alpha");
                    return !runs.empty() && HasReason(runs.back(), "exit");
                  },
                  seen),
              c.expected_status);
    ASSERT_FALSE(seen.empty());
    ExpectPositiveTimestampFile(start_file);
    EXPECT_EQ(ManifestRuns(env.manifest(), "alpha").size(),
              c.expected_alpha_runs);
  }
}

// REQ-DEV-10, REQ-DEV-24
TEST(Supervision, SimGatewayCrashAndRestartStillStartsSchedule) {
  testing::SteppedClock clock;
  clock.Freeze();
  auto env = MakeSimScheduleEnv();
  env.SetNoDeadlines();
  env.options.max_restarts = 1;
  env.options.supervision_clock = clock.clock();
  env.UseHealthyRegisteringNodes();
  const std::string gw_runs = env.file("gw_runs");
  env.UseDeliveryLoss("sim_gateway", "0,0,0,0,run",
                      "echo run >> '" + gw_runs +
                          "'\n"
                          "if [ \"$(wc -l < '" +
                          gw_runs + "')\" -le 2 ]; then exit 1; fi\n",
                      /*extra_log_null=*/true);

  const std::string live = env.manifest_path();
  const std::string start_file =
      env.run_dir() + "/" + std::string{kSimScheduleStartFile};
  const uint64_t session = env.options.session_id;
  testing::SupervisionPasses passes;
  bool saw_pending_backoff = false;
  bool wrote_while_down = false;
  bool started_after_retry = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    int64_t retry_at = 0;
    saw_pending_backoff = WaitFor(stop, [&] {
      if (!Registered("hardware_node", session) ||
          !Registered("alpha", session) || !Registered("beta", session)) {
        return false;
      }
      const std::string manifest = ReadIfExists(live);
      const auto runs = ManifestRuns(manifest, "sim_gateway");
      if (runs.size() != 2 || !HasReason(runs.back(), "crash")) return false;
      retry_at = EntryInteger(ManifestEntry(manifest, "sim_gateway"),
                              "retry_at_monotonic_ns");
      return retry_at > 0;
    });
    if (saw_pending_backoff) {
      if (!ObserveTwoPasses(stop, passes)) {
        ADD_FAILURE() << "no two supervision passes while sim_gateway is down";
      }
      wrote_while_down = std::filesystem::exists(start_file);
      clock.HoldAt(SupervisionTime{std::chrono::nanoseconds{retry_at}});
      SupervisionWakeup::Wake();
      started_after_retry = WaitFor(stop, [&] {
        return Registered("sim_gateway", session) &&
               std::filesystem::exists(start_file);
      });
    }
    ::kill(::getpid(), SIGTERM);
  }};

  EXPECT_EQ(env.Run(), 0);
  driver.join();
  ASSERT_TRUE(saw_pending_backoff);
  EXPECT_FALSE(wrote_while_down);
  ASSERT_TRUE(started_after_retry);
  ExpectPositiveTimestampFile(start_file);
  const std::string manifest = env.manifest();
  const auto runs = ManifestRuns(manifest, "sim_gateway");
  ASSERT_EQ(runs.size(), 3u) << manifest;
  EXPECT_TRUE(HasReason(runs[0], "crash")) << runs[0];
  EXPECT_TRUE(HasReason(runs[1], "crash")) << runs[1];
  EXPECT_TRUE(HasReason(runs[2], "stop")) << runs[2];
  EXPECT_EQ(
      EntryInteger(ManifestEntry(manifest, "sim_gateway"), "restart_count"), 2);
}

// REQ-OPS-51
TEST(Supervision, BridgeProtocolMismatchWarnsOncePerRunAndRewarnsOnRestart) {
  const auto status_schema = talos::schema::Of<bridge::BridgeStatus>();
  introspect::naming::SourceShape status_sender;
  status_sender.kind = event::SourceKind::SENDER;
  status_sender.name = std::string{bridge::topics::kStatus};
  status_sender.message_bytes = sizeof(bridge::BridgeStatus);
  status_sender.alignment = alignof(bridge::BridgeStatus);
  status_sender.slots = MAX_SLOTS;
  status_sender.schema = status_schema.name;
  status_sender.schema_hash = status_schema.hash;
  status_sender.bfbs = status_schema.bfbs;

  introspect::Description bridge_desc = EmptyDescription("hardware_node");
  bridge_desc.sources.push_back(status_sender);

  {
    const auto has_reader_limit_error =
        [](const std::vector<introspect::naming::Diagnostic>& diags) {
          return std::any_of(diags.begin(), diags.end(), [](const auto& d) {
            return d.severity == introspect::naming::Severity::ERROR &&
                   d.subject == bridge::topics::kStatus &&
                   d.message.find("reader limit") != std::string::npos;
          });
        };
    ScopedTempDir dir;
    const std::string bridge_bin = testing::WriteStub(
        dir, "hw.sh", DescribingScript(bridge_desc, "exit 0\n"));
    for (const std::size_t readers : {MAX_READERS - 1, MAX_READERS}) {
      introspect::Description reader_desc = EmptyDescription("alpha");
      introspect::naming::SourceShape reader_shape = status_sender;
      reader_shape.kind = event::SourceKind::FETCHER;
      reader_desc.sources.assign(readers, reader_shape);
      const std::string alpha_bin =
          testing::WriteStub(dir, "alpha_" + std::to_string(readers) + ".sh",
                             DescribingScript(reader_desc, "exit 0\n"));
      SupervisionEnv env;
      const std::vector<NodeSpec> specs{
          {.name = "hardware_node",
           .target = "//talOS/bridge:hardware_node",
           .binary_path = bridge_bin,
           .critical = true},
          {.name = "alpha",
           .target = "//example/alpha:node",
           .binary_path = alpha_bin,
           .critical = true},
      };
      std::vector<NodeDescription> described;
      const auto diags = DescribeGraph(specs, env.options, described);
      EXPECT_EQ(has_reader_limit_error(diags), readers == MAX_READERS)
          << "readers=" << readers;
    }
  }

  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  env.options.max_restarts = 2;
  const std::string hw_runs = env.file("hw_runs");
  const std::string crash_run1 = env.file("crash1");
  env.SetDescribedStub("hardware_node", bridge_desc,
                       "echo $$ >> '" + hw_runs + "'\n" +
                           testing::CountLines("runs", hw_runs) +
                           "if [ \"$runs\" -eq 1 ]; then\n"
                           "  while [ ! -e '" +
                           crash_run1 +
                           "' ]; do sleep 0.01; done\n"
                           "  exit 1\n"
                           "fi\nexec sleep 86400\n");
  env.SetStubs({"alpha", "beta"}, "exec sleep 86400\n");

  const std::string talos_log = env.talos_log_path();
  const std::string live = env.manifest_path();
  const std::uint16_t wrong_version =
      static_cast<std::uint16_t>(talos::protocol::kProtocolVersion - 1);
  const std::string needle = "reports hardware protocol " +
                             std::to_string(wrong_version) + " on /hw/status";
  const auto count_warnings = [&] {
    const std::string text = ReadIfExists(talos_log);
    std::size_t count = 0;
    for (std::size_t at = text.find(needle); at != std::string::npos;
         at = text.find(needle, at + needle.size())) {
      ++count;
    }
    return count;
  };

  testing::SupervisionPasses passes;
  bool warned_run1 = false;
  std::size_t count_after_extra_publishes = 0;
  bool warned_run2 = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    if (!WaitFor(stop, [&] { return ReadLines(hw_runs).size() == 1; })) {
      ::kill(::getpid(), SIGTERM);
      return;
    }
    RTMSQueue status_pub{bridge::topics::kStatus,
                         sizeof(bridge::BridgeStatus),
                         alignof(bridge::BridgeStatus),
                         status_schema,
                         MAX_SLOTS,
                         RTMSOptions{.publisher = true}};
    bridge::BridgeStatus msg{};
    msg.mutate_protocol_version_id(wrong_version);
    const auto payload = std::as_bytes(std::span{&msg, 1});
    status_pub.write(payload);
    SupervisionWakeup::Wake();
    warned_run1 = WaitFor(stop, [&] { return count_warnings() == 1; });
    if (warned_run1) {
      status_pub.write(payload);
      status_pub.write(payload);
      if (!ObserveTwoPasses(stop, passes)) {
        ADD_FAILURE() << "no two supervision passes after extra publishes";
      }
      count_after_extra_publishes = count_warnings();

      WriteTextFile(crash_run1, "");
      if (WaitFor(stop, [&] { return ReadLines(hw_runs).size() == 2; })) {
        (void)WaitFor(stop, [&] {
          return ManifestRuns(ReadIfExists(live), "hardware_node").size() == 2;
        });
        status_pub.write(payload);
        SupervisionWakeup::Wake();
        warned_run2 = WaitFor(stop, [&] { return count_warnings() == 2; });
      }
    }
    ::kill(::getpid(), SIGTERM);
  }};

  EXPECT_EQ(env.Run(), 0);
  driver.join();
  EXPECT_TRUE(warned_run1) << env.talos_log();
  EXPECT_EQ(count_after_extra_publishes, 1u) << env.talos_log();
  EXPECT_TRUE(warned_run2) << env.talos_log();
  EXPECT_EQ(count_warnings(), 2u) << env.talos_log();
  const auto pids = ReadLines(hw_runs);
  ASSERT_EQ(pids.size(), 2u);
  const std::string log_text = env.talos_log();
  EXPECT_NE(log_text.find("hardware_node (pid " + pids[0] + ") " + needle),
            std::string::npos);
  EXPECT_NE(log_text.find("hardware_node (pid " + pids[1] + ") " + needle),
            std::string::npos);
}

std::string WaitForIntThen(std::string_view ready_line,
                           const std::string& ready_file,
                           std::string_view after_int) {
  return "got_int=0\n"
         "trap 'got_int=1; p=${_sleep_pid:-$!}; [ -n \"$p\" ] && kill \"$p\" "
         "2>/dev/null' INT\n"
         "sleep 86400 </dev/null >/dev/null 2>&1 &\n_sleep_pid=$!\n"
         "echo " +
         std::string{ready_line} + " >> '" + ready_file +
         "'\nwhile [ \"$got_int\" -eq 0 ]; do\n"
         "  wait \"$_sleep_pid\"\n"
         "  if [ \"$got_int\" -eq 0 ] && ! kill -0 \"$_sleep_pid\" "
         "2>/dev/null; then\n"
         "    sleep 86400 </dev/null >/dev/null 2>&1 &\n    _sleep_pid=$!\n"
         "  fi\ndone\n" +
         std::string{after_int};
}

void WireQuiesceBridge(SupervisionEnv& env, std::string_view mode,
                       const std::string& ready, const std::string& events,
                       const std::string& release) {
  env.SetStub("hardware_node",
              "exec '" + RunfileFromEnv("TALOS_QUIESCE_BRIDGE") + "' " +
                  std::string{mode} + " '" + ready + "' '" + events + "' '" +
                  release + "' \"$@\"\n");
}

void WireIntOwners(SupervisionEnv& env, const std::string& ready,
                   const std::string& events) {
  for (const char* name : {"alpha", "beta"}) {
    env.SetStub(name, WaitForIntThen(name, ready,
                                     "echo " + std::string{name} + "_int >> '" +
                                         events + "'\nexit 0\n"));
  }
}

bool BridgeSignaled(const std::string& events) {
  const auto lines = ReadLines(events);
  return !lines.empty() && lines[0] == "hw_int";
}

void ExpectBridgeStopTimeoutAndCleanOwners(const std::string& manifest,
                                           bool check_sigkill = true) {
  const auto hw = ManifestRuns(manifest, "hardware_node");
  ASSERT_EQ(hw.size(), 1u);
  EXPECT_TRUE(HasReason(hw.back(), "stop_timeout")) << hw.back();
  if (check_sigkill) {
    EXPECT_NE(hw.back().find("\"exit_signal\": 9"), std::string::npos)
        << hw.back();
  }
  for (const char* name : {"alpha", "beta"}) {
    const auto runs = ManifestRuns(manifest, name);
    ASSERT_EQ(runs.size(), 1u);
    EXPECT_TRUE(HasReason(runs.back(), "stop")) << name << ": " << runs.back();
  }
}

// REQ-OPS-06
TEST(Supervision, ShutdownStopsHardwareNodeBeforeActuatorOwners) {
  // Case 1: hardware_node exits cleanly; actuator owners signaled afterward.
  {
    testing::SteppedClock clock;
    clock.Freeze();
    SupervisionEnv env;
    env.SetNoDeadlines();
    env.options.supervision_clock = clock.clock();
    const std::string ready = env.file("ready");
    const std::string events = env.file("events");
    const std::string release_hw = env.file("release_hw");
    env.SetStub("hardware_node",
                WaitForIntThen("hw", ready,
                               "echo hw_int >> '" + events +
                                   "'\nwhile [ ! -e '" + release_hw +
                                   "' ]; do sleep 0.01; done\n"
                                   "echo hw_exit >> '" +
                                   events + "'\nexit 0\n"));
    WireIntOwners(env, ready, events);

    testing::SupervisionPasses passes;
    std::vector<std::string> events_while_hw_alive;
    std::jthread driver{[&](const std::stop_token& stop) {
      const testing::SteppedClock::ReleaseOnExit release_clock{clock};
      if (!WaitFor(stop, [&] { return ReadLines(ready).size() == 3; })) {
        ::kill(::getpid(), SIGTERM);
        return;
      }
      ::kill(::getpid(), SIGTERM);
      if (WaitFor(stop, [&] { return BridgeSignaled(events); })) {
        if (!ObserveTwoPasses(stop, passes))
          ADD_FAILURE() << "no two passes after hw_int";
        events_while_hw_alive = ReadLines(events);
      }
      WriteTextFile(release_hw, "");
      if (!WaitFor(stop, [&] { return ReadLines(events).size() >= 4; }))
        ADD_FAILURE() << "owners not stopped while frozen";
    }};

    EXPECT_EQ(env.Run(), 0);
    driver.join();
    EXPECT_EQ(events_while_hw_alive, (std::vector<std::string>{"hw_int"}));
    const auto all_events = ReadLines(events);
    ASSERT_EQ(all_events.size(), 4u);
    EXPECT_EQ(all_events[0], "hw_int");
    EXPECT_EQ(all_events[1], "hw_exit");
    std::vector<std::string> owners(all_events.begin() + 2, all_events.end());
    std::sort(owners.begin(), owners.end());
    EXPECT_EQ(owners, (std::vector<std::string>{"alpha_int", "beta_int"}));
  }

  // Case 2: hung hardware_node is SIGKILLed at kBridgeStopTimeout (500 ms).
  {
    testing::SteppedClock clock;
    const SupervisionTime start = clock.Freeze();
    SupervisionEnv env;
    env.SetNoDeadlines();
    env.options.supervision_clock = clock.clock();
    const std::string ready = env.file("ready");
    env.SetStub("hardware_node",
                "trap '' INT\necho hw >> '" + ready + "'\nexec sleep 60\n");
    env.SetStub("alpha", "echo alpha >> '" + ready + "'\nexec sleep 60\n");
    env.SetStub("beta", "echo beta >> '" + ready + "'\nexec sleep 60\n");

    const std::string live = env.manifest_path();
    testing::SupervisionPasses passes;
    bool held_before_timeout = false;
    bool ended_while_held = false;
    std::jthread driver{[&](const std::stop_token& stop) {
      const testing::SteppedClock::ReleaseOnExit release_clock{clock};
      if (!WaitFor(stop, [&] {
            if (ReadLines(ready).size() != 3) return false;
            const std::string init = ReadIfExists(live);
            return !ManifestRuns(init, "hardware_node").empty() &&
                   !ManifestRuns(init, "alpha").empty();
          })) {
        ::kill(::getpid(), SIGTERM);
        return;
      }
      ::kill(::getpid(), SIGTERM);
      if (!ObserveTwoPasses(stop, passes)) ADD_FAILURE() << "no passes";
      clock.HoldAt(start + kBridgeStopTimeout - 50ms);
      if (!ObserveTwoPasses(stop, passes))
        ADD_FAILURE() << "no passes at 450ms";
      const std::string mid = ReadIfExists(live);
      const auto mid_hw = ManifestRuns(mid, "hardware_node");
      const auto mid_alpha = ManifestRuns(mid, "alpha");
      held_before_timeout = !mid_hw.empty() && IsRunning(mid_hw.back()) &&
                            !mid_alpha.empty() && IsRunning(mid_alpha.back());
      clock.HoldAt(start + kBridgeStopTimeout);
      ended_while_held = SessionEndedWhileHeld(stop);
    }};

    EXPECT_EQ(env.Run(), -1);
    driver.request_stop();
    driver.join();
    EXPECT_TRUE(held_before_timeout);
    EXPECT_TRUE(ended_while_held);
    ExpectBridgeStopTimeoutAndCleanOwners(env.manifest(),
                                          /*check_sigkill=*/false);
  }
}

// REQ-OPS-06
TEST(Supervision, QuiescedBridgeDecouplesActuatorStopFromLogFlushTimeout) {
  // Case (a): quiesced bridge stalls past 500 ms and exits 0 at 800 ms.
  {
    testing::SteppedClock clock;
    const SupervisionTime start = clock.Freeze();
    SupervisionEnv env;
    env.SetNoDeadlines();
    env.options.supervision_clock = clock.clock();
    const std::string ready = env.file("ready");
    const std::string events = env.file("events");
    const std::string release_hw = env.file("release");
    WireQuiesceBridge(env, "quiesce", ready, events, release_hw);
    WireIntOwners(env, ready, events);

    const uint64_t session = env.options.session_id;
    const std::string live = env.manifest_path();
    testing::SupervisionPasses passes;
    bool owners_signaled_on_quiesced = false;
    bool hw_alive_at_800ms = false;
    bool ended_while_held = false;
    std::jthread driver{[&](const std::stop_token& stop) {
      const testing::SteppedClock::ReleaseOnExit release_clock{clock};
      if (!WaitFor(stop, [&] {
            const auto init_hw =
                ManifestRuns(ReadIfExists(live), "hardware_node");
            return ReadLines(ready).size() == 3 &&
                   Registered("hardware_node", session) && !init_hw.empty() &&
                   IsRunning(init_hw.back());
          })) {
        WriteTextFile(release_hw, "");
        ::kill(::getpid(), SIGTERM);
        return;
      }
      ::kill(::getpid(), SIGTERM);
      owners_signaled_on_quiesced = WaitFor(stop, [&] {
        SupervisionWakeup::Wake();
        return ReadLines(events).size() >= 4;
      });
      clock.HoldAt(start + 800ms);
      if (!ObserveTwoPasses(stop, passes))
        ADD_FAILURE() << "no passes at 800ms";
      const auto mid_hw = ManifestRuns(ReadIfExists(live), "hardware_node");
      hw_alive_at_800ms = !mid_hw.empty() && IsRunning(mid_hw.back());
      WriteTextFile(release_hw, "");
      ended_while_held = SessionEndedWhileHeld(stop);
    }};

    EXPECT_EQ(env.Run(), 0);
    driver.request_stop();
    driver.join();
    EXPECT_TRUE(owners_signaled_on_quiesced);
    EXPECT_TRUE(hw_alive_at_800ms);
    EXPECT_TRUE(ended_while_held);
    const auto all_events = ReadLines(events);
    ASSERT_EQ(all_events.size(), 5u);
    EXPECT_EQ(all_events[0], "hw_int");
    std::vector<std::string> middle(all_events.begin() + 1,
                                    all_events.begin() + 4);
    std::sort(middle.begin(), middle.end());
    EXPECT_EQ(middle, (std::vector<std::string>{"alpha_int", "beta_int",
                                                "hw_quiesced"}));
    EXPECT_EQ(all_events[4], "hw_exit");
    const auto hw = ManifestRuns(env.manifest(), "hardware_node");
    ASSERT_EQ(hw.size(), 1u);
    EXPECT_TRUE(HasReason(hw.back(), "stop")) << hw.back();
    EXPECT_NE(hw.back().find("\"exit_code\": 0"), std::string::npos);
  }

  // Case (b): quiesced bridge hanging past kStopTimeout (2 s) is SIGKILLed.
  {
    testing::SteppedClock clock;
    const SupervisionTime start = clock.Freeze();
    SupervisionEnv env;
    env.SetNoDeadlines();
    env.options.supervision_clock = clock.clock();
    const std::string ready = env.file("ready");
    const std::string events = env.file("events");
    const std::string release_hw = env.file("release");
    WireQuiesceBridge(env, "quiesce", ready, events, release_hw);
    WireIntOwners(env, ready, events);

    const uint64_t session = env.options.session_id;
    const std::string live = env.manifest_path();
    testing::SupervisionPasses passes;
    bool hw_alive_before_2s = false;
    bool ended_while_held = false;
    std::jthread driver{[&](const std::stop_token& stop) {
      const testing::SteppedClock::ReleaseOnExit release_clock{clock};
      if (!WaitFor(stop, [&] {
            const auto init_hw =
                ManifestRuns(ReadIfExists(live), "hardware_node");
            return ReadLines(ready).size() == 3 &&
                   Registered("hardware_node", session) && !init_hw.empty() &&
                   IsRunning(init_hw.back());
          })) {
        ::kill(::getpid(), SIGTERM);
        return;
      }
      ::kill(::getpid(), SIGTERM);
      if (!WaitFor(stop, [&] {
            SupervisionWakeup::Wake();
            if (ReadLines(events).size() < 4) return false;
            const std::string cur = ReadIfExists(live);
            const auto alpha = ManifestRuns(cur, "alpha");
            const auto beta = ManifestRuns(cur, "beta");
            return !alpha.empty() && !IsRunning(alpha.back()) &&
                   !beta.empty() && !IsRunning(beta.back());
          })) {
        return;
      }
      clock.HoldAt(start + kStopTimeout - 100ms);
      if (!ObserveTwoPasses(stop, passes)) ADD_FAILURE() << "no passes at 1.9s";
      const auto mid_hw = ManifestRuns(ReadIfExists(live), "hardware_node");
      hw_alive_before_2s = !mid_hw.empty() && IsRunning(mid_hw.back());
      clock.HoldAt(start + kStopTimeout);
      ended_while_held = SessionEndedWhileHeld(stop);
    }};

    EXPECT_EQ(env.Run(), -1);
    driver.request_stop();
    driver.join();
    EXPECT_TRUE(hw_alive_before_2s);
    EXPECT_TRUE(ended_while_held);
    ExpectBridgeStopTimeoutAndCleanOwners(env.manifest());
  }

  // Case (c): un-quiesced hung bridge is still SIGKILLed at 500 ms.
  {
    testing::SteppedClock clock;
    const SupervisionTime start = clock.Freeze();
    SupervisionEnv env;
    env.SetNoDeadlines();
    env.options.supervision_clock = clock.clock();
    const std::string ready = env.file("ready");
    const std::string events = env.file("events");
    const std::string release_hw = env.file("release");
    WireQuiesceBridge(env, "hang", ready, events, release_hw);
    WireIntOwners(env, ready, events);

    const uint64_t session = env.options.session_id;
    const std::string live = env.manifest_path();
    testing::SupervisionPasses passes;
    std::vector<std::string> events_before_500ms;
    bool held_before_500ms = false;
    bool ended_while_held = false;
    std::jthread driver{[&](const std::stop_token& stop) {
      const testing::SteppedClock::ReleaseOnExit release_clock{clock};
      if (!WaitFor(stop, [&] {
            if (ReadLines(ready).size() != 3 ||
                !Registered("hardware_node", session)) {
              return false;
            }
            const std::string init = ReadIfExists(live);
            for (const char* name : kCoreNodes) {
              const auto runs = ManifestRuns(init, name);
              if (runs.empty() || !IsRunning(runs.back())) return false;
            }
            return true;
          })) {
        ::kill(::getpid(), SIGTERM);
        return;
      }
      ::kill(::getpid(), SIGTERM);
      if (!WaitFor(stop, [&] { return BridgeSignaled(events); })) return;
      if (!ObserveTwoPasses(stop, passes)) ADD_FAILURE() << "no passes";
      clock.HoldAt(start + kBridgeStopTimeout - 50ms);
      if (!ObserveTwoPasses(stop, passes))
        ADD_FAILURE() << "no passes at 450ms";
      events_before_500ms = ReadLines(events);
      const std::string mid = ReadIfExists(live);
      const auto mid_hw = ManifestRuns(mid, "hardware_node");
      const auto mid_alpha = ManifestRuns(mid, "alpha");
      held_before_500ms = !mid_hw.empty() && IsRunning(mid_hw.back()) &&
                          !mid_alpha.empty() && IsRunning(mid_alpha.back());
      clock.HoldAt(start + kBridgeStopTimeout);
      ended_while_held = SessionEndedWhileHeld(stop);
    }};

    EXPECT_EQ(env.Run(), -1);
    driver.request_stop();
    driver.join();
    EXPECT_TRUE(held_before_500ms);
    EXPECT_TRUE(ended_while_held);
    EXPECT_EQ(events_before_500ms, (std::vector<std::string>{"hw_int"}));
    ExpectBridgeStopTimeoutAndCleanOwners(env.manifest());
  }
}

// REQ-OPS-07, REQ-OPS-09, REQ-SAFE-29
TEST(Supervision, RestartIsNotHeldByItsLogTrim) {
  testing::SteppedClock clock;
  clock.Freeze();
  SupervisionEnv env{"log_max_bytes = 1200\n"};
  env.SetNoDeadlines();
  env.options.max_restarts.reset();  // Use default restart budget.
  env.options.supervision_clock = clock.clock();
  const std::string attempts = env.file("attempts");
  const std::string ready = env.file("ready");
  const std::string events = env.file("events");
  const std::string release = env.file("release");
  WireQuiesceBridge(env, "hang", ready, events, release);
  env.SetStub(
      "alpha",
      "log=''\ncap=''\n"
      "while [ $# -gt 0 ]; do\n"
      " case \"$1\" in\n"
      " --log) shift; log=\"$1\" ;;\n"
      " --log-max-bytes) shift; cap=\"$1\" ;;\n"
      " esac\n shift\ndone\n"
      "echo \"$cap\" >> '" +
          attempts + "'\nruns=$(wc -l < '" + attempts +
          "')\n"
          "if [ \"$runs\" -eq 1 ]; then\n"
          " dd if=/dev/zero of=\"$log\" bs=100 count=1 2>/dev/null; exit 1\n"
          "fi\n"
          "if [ \"$runs\" -eq 2 ]; then\n"
          " dd if=/dev/zero of=\"$log\" bs=\"$cap\" count=1 2>/dev/null; exit "
          "1\n"
          "fi\n" +
          std::string{kStopTrap} + std::string{kLoopUntilStopped});
  env.SetStub("beta", std::string{kStopTrap} + std::string{kLoopUntilStopped});
  const std::string first_log = env.run_dir() + "/alpha.tlog";
  const std::string marker = first_log + ".capped";
  const std::string live = env.manifest_path();
  env.options.session_segments_created = [marker] {
    ::mkfifo(marker.c_str(), 0600);
  };
  std::atomic<int> trims{0};
  std::atomic<int> trims_returned{0};
  env.options.session_file_job = [&trims, &trims_returned](
                                     SessionFileJob kind,
                                     const std::function<void()>& run) {
    if (kind == SessionFileJob::kRestartTrim) ++trims;
    run();
    if (kind == SessionFileJob::kRestartTrim) ++trims_returned;
  };

  testing::SupervisionPasses passes;
  bool second_crashed = false;
  bool first_trimmed = false;
  bool restarted = false;
  bool passes_ran = false;
  bool stop_reached = false;
  bool marked_first = false;
  bool trimmed = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release_clock{clock};
    int64_t retry_at = 0;
    second_crashed = WaitFor(stop, [&] {
      const std::string manifest = ReadIfExists(live);
      if (ManifestRuns(manifest, "alpha").size() != 2) return false;
      retry_at = EntryInteger(ManifestEntry(manifest, "alpha"),
                              "retry_at_monotonic_ns");
      return retry_at > 0 && ReadLines(ready).size() == 1;
    });
    first_trimmed = second_crashed &&
                    WaitFor(stop, [&] { return trims_returned.load() == 1; });
    if (first_trimmed) {
      clock.HoldAt(SupervisionTime{std::chrono::nanoseconds{retry_at}});
      restarted =
          WaitFor(stop, [&] { return ReadLines(attempts).size() == 3; });
    }
    if (restarted && WaitFor(stop, [&] { return trims.load() >= 2; })) {
      passes_ran = ObserveTwoPasses(stop, passes);
      ::kill(::getpid(), SIGTERM);
      stop_reached = WaitFor(stop, [&] { return BridgeSignaled(events); });
      marked_first = std::filesystem::exists(first_log);
    }
    const int reader =
        ::open(marker.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    trimmed =
        WaitFor(stop, [&] { return !std::filesystem::exists(first_log); });
    if (reader >= 0) ::close(reader);
    if (!stop_reached) ::kill(::getpid(), SIGTERM);
    WriteTextFile(release, "");
  }};
  env.Run();
  driver.join();

  ASSERT_TRUE(second_crashed);
  ASSERT_TRUE(first_trimmed);
  ASSERT_TRUE(restarted);
  EXPECT_TRUE(passes_ran);
  EXPECT_TRUE(stop_reached);
  EXPECT_TRUE(marked_first);
  EXPECT_TRUE(trimmed);
  std::istringstream caps{ReadIfExists(attempts)};
  uint64_t share = 0;
  uint64_t first_restart = 0;
  uint64_t second_restart = 0;
  ASSERT_TRUE(caps >> share >> first_restart >> second_restart);
  EXPECT_GE(share, 200u);
  EXPECT_EQ(first_restart, share / 2);
  EXPECT_EQ(second_restart, share / 2);
  const std::string alpha = ManifestEntry(env.manifest(), "alpha");
  EXPECT_NE(alpha.find("\"log_capped\": true"), std::string::npos) << alpha;
  EXPECT_EQ(EntryInteger(alpha, "restart_count"), 2) << alpha;
}

// REQ-OPS-07, REQ-DEV-10
TEST(Supervision, SimScheduleStartDoesNotHoldSupervision) {
  testing::SteppedClock clock;
  clock.Freeze();
  auto env = MakeSimScheduleEnv();
  env.SetNoDeadlines();
  env.options.supervision_clock = clock.clock();
  const std::string ready = env.file("ready");
  const std::string events = env.file("events");
  const std::string release = env.file("release");
  env.UseHealthyRegisteringNodes();
  WireQuiesceBridge(env, "hang", ready, events, release);
  env.UseDeliveryLoss("sim_gateway", "0,0,0,0,run", {},
                      /*extra_log_null=*/true);
  const std::string start_file =
      env.run_dir() + "/" + std::string{kSimScheduleStartFile};
  const std::string temporary = start_file + ".tmp";
  env.options.session_segments_created = [temporary] {
    ::mkfifo(temporary.c_str(), 0600);
  };
  std::atomic<bool> entered{false};
  env.options.session_file_job = [&entered](SessionFileJob kind,
                                            const std::function<void()>& run) {
    if (kind == SessionFileJob::kScheduleStart) entered = true;
    run();
  };

  testing::SupervisionPasses passes;
  bool held = false;
  bool passes_ran = false;
  bool stop_reached = false;
  bool written = false;
  std::string stamp;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release_clock{clock};
    held = WaitFor(stop, [&] { return entered.load(); });
    if (held) {
      passes_ran = ObserveTwoPasses(stop, passes);
      ::kill(::getpid(), SIGTERM);
      stop_reached = WaitFor(stop, [&] { return BridgeSignaled(events); });
    }
    const int reader =
        ::open(temporary.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (reader >= 0) {
      (void)WaitFor(stop, [&] {
        char buffer[64];
        for (ssize_t size; (size = ::read(reader, buffer, sizeof buffer)) > 0;)
          stamp.append(buffer, static_cast<std::size_t>(size));
        return stamp.ends_with('\n');
      });
      ::close(reader);
    }
    written =
        WaitFor(stop, [&] { return std::filesystem::exists(start_file); });
    if (!held) ::kill(::getpid(), SIGTERM);
    WriteTextFile(release, "");
  }};
  env.Run();
  driver.join();

  ASSERT_TRUE(held);
  EXPECT_TRUE(passes_ran);
  EXPECT_TRUE(stop_reached);
  EXPECT_TRUE(written);
  ASSERT_TRUE(stamp.ends_with('\n')) << stamp;
  stamp.pop_back();
  EXPECT_TRUE(!stamp.empty() &&
              std::all_of(stamp.begin(), stamp.end(),
                          [](char c) { return c >= '0' && c <= '9'; }))
      << stamp;
}

// REQ-OPS-07, REQ-OPS-06, REQ-OPS-11
TEST(Supervision, LockRefreshDoesNotHoldTheStop) {
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  SupervisionEnv env;
  env.SetHourPlusDeadlines();
  env.options.supervision_clock = clock.clock();
  const std::string ready = env.file("ready");
  const std::string events = env.file("events");
  const std::string release = env.file("release");
  const std::string runs = env.file("runs");
  WireQuiesceBridge(env, "hang", ready, events, release);
  env.SetStubs({"alpha", "beta"}, TrappedRun(runs, kLoopUntilStopped));
  struct Gate {
    std::mutex mutex;
    std::condition_variable opened;
    bool armed{false};
    bool reached{false};
    bool open{false};
  };
  auto gate = std::make_shared<Gate>();
  env.options.lock_session_directory = [gate](int fd, int operation) {
    {
      std::unique_lock lock{gate->mutex};
      if (gate->armed) {
        gate->reached = true;
        gate->opened.wait(lock, [&gate] { return gate->open; });
      }
    }
    return ::flock(fd, operation);
  };
  const auto with_gate = [&gate](const auto& change) {
    const std::lock_guard lock{gate->mutex};
    change(*gate);
  };
  const std::string lock =
      env.run_dir() + "/" + std::string{kSessionDirectoryLockFile};
  const std::string live = env.manifest_path();

  bool started = false;
  bool held = false;
  bool stop_reached = false;
  bool recorded = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release_clock{clock};
    started = WaitFor(stop, [&] {
      return ReadLines(ready).size() == 1 && ReadLines(runs).size() == 2;
    });
    if (started) {
      with_gate([](Gate& g) { g.armed = true; });
      ::unlink(lock.c_str());
      clock.HoldAt(start + kLockFileRefresh);
      held = WaitFor(stop, [&] {
        bool reached = false;
        with_gate([&reached](Gate& g) { reached = g.reached; });
        return reached;
      });
    }
    if (held) {
      ::kill(::getpid(), SIGTERM);
      stop_reached = WaitFor(stop, [&] { return BridgeSignaled(events); });
    }
    with_gate([](Gate& g) {
      g.open = true;
      g.opened.notify_all();
    });
    recorded =
        held && WaitFor(stop, [&] {
          return ReadIfExists(live).find("\"directory_lock_retaken\": true") !=
                 std::string::npos;
        });
    if (!held) ::kill(::getpid(), SIGTERM);
    WriteTextFile(release, "");
  }};
  env.Run();
  driver.join();

  ASSERT_TRUE(started);
  ASSERT_TRUE(held);
  EXPECT_TRUE(stop_reached);
  EXPECT_TRUE(recorded);
}

// REQ-OPS-07, REQ-OPS-06
TEST(Supervision, AFileThreadTheHostRefusesStartsNoMember) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  const std::string runs = env.file("runs");
  env.SetStubs({"hardware_node", "alpha", "beta"},
               RecordLogArgThen(runs, "exit 0\n"));
  env.options.start_session_file_thread = [](SessionFileWorker&) {
    throw std::system_error{EAGAIN, std::generic_category(),
                            "cannot create the session file thread"};
  };
  int status = -1;
  try {
    status = env.Run();
  } catch (const std::exception& e) {
    ADD_FAILURE() << "the refused thread left RunSession: " << e.what();
  }
  EXPECT_EQ(status, 1);
  EXPECT_TRUE(ReadLines(runs).empty()) << ReadIfExists(runs);
  const std::string manifest = env.manifest();
  EXPECT_NE(manifest.find("\"final_version\": true"), std::string::npos)
      << manifest;
  for (const char* name : kCoreNodes)
    EXPECT_TRUE(ManifestRuns(manifest, name).empty()) << name;
}

// REQ-OPS-07
TEST(Supervision, SessionEndBeatsOnceTheFileThreadDrainEnds) {
  NotifySocket notify{"3000000"};
  ASSERT_GE(notify.fd(), 0);
  constexpr int kHalfDrainMs = static_cast<int>(kSessionFileDrain.count()) / 2;
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.options.heartbeat_startup_grace_ms = 60'000;
  env.SetStubs({"hardware_node", "alpha", "beta"}, kRunUntilStopped);
  struct Shared {
    std::mutex mutex;
    std::condition_variable changed;
    bool refresh_held{false};
    bool session_over{false};
    int quiet_ms{0};
    bool armed{false};
    std::optional<int> quiet_at_sync_ms;
    void Read(int sock) {
      char buffer[64];
      for (ssize_t size;
           (size = ::recv(sock, buffer, sizeof(buffer), MSG_DONTWAIT)) > 0;) {
        if (std::string_view{buffer, static_cast<std::size_t>(size)} ==
            "WATCHDOG=1") {
          quiet_ms = 0;
        }
      }
    }
  };
  const auto shared = std::make_shared<Shared>();
  env.options.session_file_job = [shared](SessionFileJob kind,
                                          const std::function<void()>& run) {
    if (kind != SessionFileJob::kLockRefresh) {
      run();
      return;
    }
    std::unique_lock lock{shared->mutex};
    shared->refresh_held = true;
    shared->changed.notify_all();
    shared->changed.wait(lock, [&] { return shared->session_over; });
  };
  const auto session_thread = std::this_thread::get_id();
  const int sock = notify.fd();
  env.options.sync_file = [shared, session_thread, sock](int fd) {
    {
      const std::lock_guard lock{shared->mutex};
      if (shared->armed && !shared->quiet_at_sync_ms &&
          std::this_thread::get_id() == session_thread) {
        shared->Read(sock);
        shared->quiet_at_sync_ms = shared->quiet_ms;
      }
    }
    return process::DurableSync(fd);
  };
  std::atomic<bool> receiving{true};
  std::jthread receiver{[&] {
    while (receiving.load()) {
      pollfd ready{sock, POLLIN, 0};
      const bool timed_out = ::poll(&ready, 1, 5) == 0;
      const std::lock_guard lock{shared->mutex};
      if (timed_out) shared->quiet_ms += 5;
      shared->Read(sock);
    }
  }};
  bool stopped = false;
  std::jthread driver{[&] {
    std::unique_lock lock{shared->mutex};
    if (shared->changed.wait_for(lock, std::chrono::seconds{kHangSeconds},
                                 [&] { return shared->refresh_held; })) {
      shared->armed = true;
      stopped = true;
    }
    lock.unlock();
    ::kill(::getpid(), SIGTERM);
  }};
  const int status = env.Run();
  driver.join();
  receiving = false;
  receiver.join();
  std::optional<int> quiet_at_sync_ms;
  {
    const std::lock_guard lock{shared->mutex};
    shared->session_over = true;
    quiet_at_sync_ms = shared->quiet_at_sync_ms;
  }
  shared->changed.notify_all();
  EXPECT_EQ(status, 0);
  ASSERT_TRUE(stopped);
  ASSERT_TRUE(quiet_at_sync_ms.has_value());
  EXPECT_LT(*quiet_at_sync_ms, kHalfDrainMs);
}

// REQ-OPS-07, REQ-OPS-09, REQ-SAFE-29
TEST(Supervision, AnAbandonedTrimMarksItsMemberCapped) {
  SupervisionEnv env;
  const std::string attempts = env.file("attempts");
  env.options.heartbeat_startup_grace_ms = 60'000;
  env.SetStubs({"hardware_node", "beta"}, kRunUntilStopped);
  env.SetStub("alpha", std::string{kStopTrap} + "echo run >> '" + attempts +
                           "'\n[ \"$(wc -l < '" + attempts +
                           "')\" -eq 1 ] && exit 1\n" +
                           std::string{kLoopUntilStopped});
  struct Shared {
    std::mutex mutex;
    std::condition_variable changed;
    bool trim_held{false};
    bool session_over{false};
  };
  const auto shared = std::make_shared<Shared>();
  env.options.session_file_job = [shared](SessionFileJob kind,
                                          const std::function<void()>& run) {
    if (kind != SessionFileJob::kRestartTrim) {
      run();
      return;
    }
    std::unique_lock lock{shared->mutex};
    shared->trim_held = true;
    shared->changed.notify_all();
    shared->changed.wait(lock, [&] { return shared->session_over; });
  };
  bool held = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    held = WaitFor(stop, [&] {
      const std::lock_guard lock{shared->mutex};
      return shared->trim_held && ReadLines(attempts).size() == 2;
    });
    ::kill(::getpid(), SIGTERM);
  }};
  env.Run();
  driver.join();
  {
    const std::lock_guard lock{shared->mutex};
    shared->session_over = true;
  }
  shared->changed.notify_all();

  ASSERT_TRUE(held);
  const std::string alpha = ManifestEntry(env.manifest(), "alpha");
  EXPECT_NE(alpha.find("\"log_capped\": true"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"recorder_failed\": false"), std::string::npos)
      << alpha;
  EXPECT_NE(
      env.talos_log().find("alpha: a restart's log trim was still running"),
      std::string::npos);
}

// REQ-OPS-02, REQ-OPS-07
TEST(Supervision, RunReleasesTheSessionLockBeforeItReturns) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.SetStubs({"alpha", "beta"}, "exit 0\n");
  struct stat lock_file {};
  bool acquired = false;
  env.options.acquire_session_lock = [&](std::string& error, bool* no_room) {
    auto lock = SessionLock::Acquire(error, no_room);
    if (lock) acquired = ::stat(lock->path().c_str(), &lock_file) == 0;
    return lock;
  };
  Launcher launcher{env.options};
  launcher.Run();
  ASSERT_TRUE(acquired);
  std::vector<int> holding;
  for (int fd = 0; fd < 1024; ++fd) {
    struct stat open_file {};
    if (::fstat(fd, &open_file) == 0 && open_file.st_dev == lock_file.st_dev &&
        open_file.st_ino == lock_file.st_ino) {
      holding.push_back(fd);
    }
  }
  EXPECT_TRUE(holding.empty())
      << "session lock still open on " << holding.size() << " fd(s)";
}

// REQ-RT-09, REQ-OPS-18
TEST(Supervision, LateRingLockRefusalWarnsAndMergesIntoManifest) {
  {
    const std::string reg_path =
        "/late_rt_test_" + std::to_string(GenerateSessionId()) + ".reg";
    introspect::RegistryMapping::unlink(reg_path);
    {
      introspect::NodeRegistration reg{{.name = "alpha", .session_id = 1},
                                       reg_path};
      auto reader = introspect::RegistryReader::open(reg_path);
      ASSERT_TRUE(reader.has_value());
      reg.note_realtime_refused(process::kStepRingLock);
      EXPECT_EQ(reader->nodes().front().realtime(), std::nullopt);
      reg.set_realtime({.tier = process::LoopTier::kControl,
                        .requested = false,
                        .refused = 0});
      reg.note_realtime_refused(process::kStepRingLock);
      ASSERT_TRUE(reader->nodes().front().realtime().has_value());
      EXPECT_EQ(reader->nodes().front().realtime()->refused, 0u);
    }
    introspect::RegistryMapping::unlink(reg_path);
    {
      introspect::NodeRegistration reg{{.name = "alpha", .session_id = 2},
                                       reg_path};
      auto reader = introspect::RegistryReader::open(reg_path);
      ASSERT_TRUE(reader.has_value());
      reg.set_realtime({.tier = process::LoopTier::kControl,
                        .requested = true,
                        .refused = process::kStepStackLock});
      reg.note_realtime_refused(process::kStepRingLock);
      const auto rt = reader->nodes().front().realtime();
      ASSERT_TRUE(rt.has_value());
      EXPECT_EQ(rt->grant(), process::RealtimeGrant::kPartial);
      EXPECT_EQ(rt->refused, process::kStepStackLock | process::kStepRingLock);
    }
    introspect::RegistryMapping::unlink(reg_path);
  }

  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  env.options.max_restarts = 0;
  env.UseHealthyRegisteringNodes();

  const std::string live = env.manifest_path();
  const uint64_t session = env.options.session_id;
  const auto set_member_flags = [&](std::string_view name, uint32_t bits) {
    introspect::RegistryMapping mapping{introspect::kRegistryPath,
                                        /*read_only=*/false};
    for (auto& row : mapping.header()->nodes) {
      if (row.state.load(std::memory_order_acquire) !=
          static_cast<uint64_t>(introspect::SlotState::ACTIVE)) {
        continue;
      }
      if (row.session_id == session &&
          introspect::read_name(row.name, introspect::kMaxNameBytes) == name) {
        row.flags.fetch_or(bits, std::memory_order_release);
        return true;
      }
    }
    return false;
  };

  bool initial_seen = false;
  bool late_seen = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    if (!WaitFor(stop, [&] {
          return Registered("hardware_node", session) &&
                 Registered("alpha", session) && Registered("beta", session);
        })) {
      ::kill(::getpid(), SIGTERM);
      return;
    }
    set_member_flags("hardware_node", introspect::RealtimeFlags(
                                          {.tier = process::LoopTier::kBridge,
                                           .requested = true,
                                           .refused = 0}));
    set_member_flags(
        "alpha", introspect::RealtimeFlags({.tier = process::LoopTier::kControl,
                                            .requested = true,
                                            .refused = 0}));
    set_member_flags("beta", introspect::RealtimeFlags(
                                 {.tier = process::LoopTier::kControl,
                                  .requested = true,
                                  .refused = process::kStepStackLock}));
    SupervisionWakeup::Wake();
    initial_seen = WaitFor(stop, [&] {
      const std::string m = ReadIfExists(live);
      return ManifestEntry(m, "hardware_node").find("\"realtime\": \"full\"") !=
                 std::string::npos &&
             ManifestEntry(m, "alpha").find("\"realtime\": \"full\"") !=
                 std::string::npos &&
             ManifestEntry(m, "beta").find(
                 "\"realtime_refused\": \"stack mlock\"") != std::string::npos;
    });
    if (initial_seen) {
      const uint32_t late_ring = static_cast<uint32_t>(process::kStepRingLock)
                                 << (introspect::kFlagRealtimeShift + 3);
      set_member_flags("alpha", late_ring);
      set_member_flags("beta", late_ring);
      SupervisionWakeup::Wake();
      late_seen = WaitFor(stop, [&] {
        const std::string m = ReadIfExists(live);
        return ManifestEntry(m, "alpha")
                       .find("\"realtime_refused\": \"ring mlock\"") !=
                   std::string::npos &&
               ManifestEntry(m, "beta").find(
                   "\"realtime_refused\": \"ring mlock, stack mlock\"") !=
                   std::string::npos;
      });
      set_member_flags("hardware_node", late_ring);
    }
    ::kill(::getpid(), SIGTERM);
  }};

  EXPECT_EQ(env.Run(), 0);
  driver.join();
  ASSERT_TRUE(initial_seen);
  ASSERT_TRUE(late_seen);

  const std::string manifest = env.manifest();
  const std::string log_text = env.talos_log();
  const auto expect_partial = [&](const char* name, std::string_view refused) {
    const std::string entry = ManifestEntry(manifest, name);
    EXPECT_NE(entry.find("\"realtime\": \"partial\""), std::string::npos)
        << entry;
    EXPECT_NE(
        entry.find("\"realtime_refused\": \"" + std::string{refused} + "\""),
        std::string::npos)
        << entry;
  };
  expect_partial("alpha", "ring mlock");
  expect_partial("beta", "ring mlock, stack mlock");
  expect_partial("hardware_node", "ring mlock");
  EXPECT_NE(log_text.find("alpha (pid "), std::string::npos) << log_text;
  EXPECT_NE(log_text.find("partial (ring mlock)"), std::string::npos)
      << log_text;
  EXPECT_NE(log_text.find("partial (ring mlock, stack mlock)"),
            std::string::npos)
      << log_text;
}

// REQ-RT-18
TEST(Supervision, AdvancingDispatchCountPreventsStallKillWithFrozenHeartbeat) {
  SupervisionEnv env{"max_restarts = 1\n"};
  constexpr auto kGrace = 1000ms;
  env.options.heartbeat_periods = 1;
  env.options.heartbeat_startup_grace_ms = static_cast<int>(kGrace.count());
  env.options.construction_timeout = 1h;
  env.options.duration_s = 3600;
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  env.options.supervision_clock = clock.clock();
  env.UseHealthyRegisteringNodes();

  const std::string pid_file = env.file("pid");
  const std::string runs = env.file("runs");
  env.SetStub("alpha",
              TrappedRun(runs, "echo $$ > '" + pid_file + ".tmp' && mv '" +
                                   pid_file + ".tmp' '" + pid_file + "'\n" +
                                   std::string{kLoopUntilStopped}));
  auto publisher =
      PublishStubRow(env.options, pid_file, [](introspect::NodeRecord& row) {
        row.dispatch_count.fetch_add(1, std::memory_order_relaxed);
      });

  const uint64_t session = env.options.session_id;
  const std::string live = env.manifest_path();
  const auto read_alpha_row = [&] {
    std::pair<int64_t, uint64_t> out{0, 0};
    introspect::RegistryMapping mapping{introspect::kRegistryPath,
                                        /*read_only=*/true};
    for (const auto& row : mapping.header()->nodes) {
      if (row.state.load(std::memory_order_acquire) !=
          static_cast<uint64_t>(introspect::SlotState::ACTIVE)) {
        continue;
      }
      if (row.session_id == session &&
          introspect::read_name(row.name, introspect::kMaxNameBytes) ==
              "alpha") {
        out.first = row.heartbeat_monotonic_ns.load(std::memory_order_relaxed);
        out.second = row.dispatch_count.load(std::memory_order_relaxed);
        break;
      }
    }
    return out;
  };

  testing::SupervisionPasses passes;
  int64_t initial_heartbeat = 0;
  int64_t final_heartbeat = 0;
  uint64_t initial_dispatch = 0;
  uint64_t final_dispatch = 0;
  bool survived_past_liveness_timeout = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    if (!WaitFor(stop, [&] {
          const auto init_alpha = ManifestRuns(ReadIfExists(live), "alpha");
          return Registered("hardware_node", session) &&
                 Registered("alpha", session) && Registered("beta", session) &&
                 !init_alpha.empty() && IsRunning(init_alpha.front());
        })) {
      ::kill(::getpid(), SIGTERM);
      return;
    }
    std::tie(initial_heartbeat, initial_dispatch) = read_alpha_row();
    SupervisionTime now = start;
    const SupervisionTime target =
        start + kGrace + introspect::kLivenessTimeout + 1s;
    if (AdvanceClockWithHealthyNodes(stop, clock, passes, session, now,
                                     target)) {
      if (!ObserveTwoPasses(stop, passes)) ADD_FAILURE() << "no passes";
      std::tie(final_heartbeat, final_dispatch) = read_alpha_row();
      const auto history = ManifestRuns(ReadIfExists(live), "alpha");
      survived_past_liveness_timeout =
          history.size() == 1 && IsRunning(history.front());
    }
    ::kill(::getpid(), SIGTERM);
  }};

  EXPECT_EQ(env.Run(), 0);
  driver.join();
  publisher.request_stop();
  publisher.join();

  EXPECT_GT(initial_heartbeat, 0);
  EXPECT_EQ(final_heartbeat, initial_heartbeat);
  EXPECT_GT(final_dispatch, initial_dispatch);
  EXPECT_TRUE(survived_past_liveness_timeout);
  EXPECT_EQ(ReadLines(runs).size(), 1u);
  const std::string manifest = env.manifest();
  EXPECT_EQ(EntryInteger(ManifestEntry(manifest, "alpha"), "restart_count"), 0);
  const auto history = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(history.size(), 1u) << manifest;
  EXPECT_TRUE(HasReason(history[0], "stop")) << history[0];
}

// REQ-SAFE-30
TEST(Supervision, GuardianIgnoresSighupAndStillKillsOrphanGroup) {
  int info_pipe[2];
  int gc_alive[2];
  int gc_block[2];
  ASSERT_EQ(::pipe(info_pipe), 0);
  ASSERT_EQ(::pipe(gc_alive), 0);
  ASSERT_EQ(::pipe(gc_block), 0);

  ScopedTempDir dir;
  const std::string script =
      dir.write("guardian_sighup.sh",
                "#!/bin/sh\n"
                "(trap '' HUP; echo \"gc_ready\"; read ignored <&8) &\n"
                "echo \"ready $!\"\n"
                "read ignored <&8\n")
          .string();
  ASSERT_EQ(::chmod(script.c_str(), 0755), 0);

  std::fflush(nullptr);
  const pid_t helper = ::fork();
  ASSERT_GE(helper, 0);
  if (helper == 0) {
    ::close(info_pipe[0]);
    ::close(gc_alive[0]);
    ::close(gc_block[1]);
    const int info_out = ::fcntl(info_pipe[1], F_DUPFD_CLOEXEC, 12);
    const int alive_tmp = ::fcntl(gc_alive[1], F_DUPFD, 12);
    const int block_tmp = ::fcntl(gc_block[0], F_DUPFD, 12);
    ::close(info_pipe[1]);
    ::close(gc_alive[1]);
    ::close(gc_block[0]);
    if (info_out < 0 || alive_tmp < 0 || block_tmp < 0 ||
        ::dup2(alive_tmp, 7) < 0 || ::dup2(block_tmp, 8) < 0)
      ::_exit(100);
    ::close(alive_tmp);
    ::close(block_tmp);
    std::string error;
    int child_out = -1;
    const pid_t child = SpawnProcess({script}, error, SpawnOutput::kPipe,
                                     &child_out, nullptr, /*hold_stop=*/false);
    if (child <= 0) ::_exit(101);
    std::string lines;
    char buf[128];
    while (lines.find("ready ") == std::string::npos ||
           lines.find("gc_ready\n") == std::string::npos) {
      const ssize_t n = ::read(child_out, buf, sizeof buf);
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) ::_exit(102);
      lines.append(buf, static_cast<std::size_t>(n));
    }
    ::close(7);
    ::close(8);
    const std::string msg =
        "child " + std::to_string(child) + "\n" + lines + "done\n";
    [[maybe_unused]] const ssize_t w =
        ::write(info_out, msg.data(), msg.size());
    int child_status = 0;
    while (::waitpid(child, &child_status, 0) < 0 && errno == EINTR) {
    }
    if (WIFSIGNALED(child_status) && WTERMSIG(child_status) == SIGHUP) {
      [[maybe_unused]] const ssize_t w2 = ::write(info_out, "hup\n", 4);
    }
    for (;;) ::pause();
  }

  ::close(info_pipe[1]);
  ::close(gc_alive[1]);
  ::close(gc_block[0]);

  const auto read_until = [&](int fd, std::string& acc,
                              std::string_view marker) {
    while (acc.find(marker) == std::string::npos) {
      pollfd pfd{fd, POLLIN, 0};
      const int r = ::poll(&pfd, 1, kHangSeconds * 1000);
      if (r < 0 && errno == EINTR) continue;
      if (r <= 0) return false;
      char buf[128];
      const ssize_t n = ::read(fd, buf, sizeof buf);
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) return false;
      acc.append(buf, static_cast<std::size_t>(n));
    }
    return true;
  };

  std::string info;
  ASSERT_TRUE(read_until(info_pipe[0], info, "done\n")) << info;
  pid_t child_pid = -1;
  pid_t gc_pid = -1;
  {
    std::istringstream in{info};
    std::string tok;
    while (in >> tok) {
      if (tok == "child") in >> child_pid;
      if (tok == "ready") in >> gc_pid;
    }
  }
  ASSERT_GT(child_pid, 0) << info;
  ASSERT_GT(gc_pid, 0) << info;

  ASSERT_EQ(::kill(-child_pid, SIGHUP), 0);
  ASSERT_TRUE(read_until(info_pipe[0], info, "hup\n")) << info;

  pollfd before_kill{gc_alive[0], POLLIN, 0};
  ASSERT_EQ(::poll(&before_kill, 1, 0), 0)
      << "grandchild exited before parent SIGKILL";

  ::kill(helper, SIGKILL);
  int helper_status = 0;
  while (::waitpid(helper, &helper_status, 0) < 0 && errno == EINTR) {
  }
  ::close(info_pipe[0]);

  pollfd alive_pfd{gc_alive[0], POLLIN, 0};
  int poll_rc = 0;
  do {
    poll_rc = ::poll(&alive_pfd, 1, 2000);
  } while (poll_rc < 0 && errno == EINTR);

  bool gc_killed = false;
  if (poll_rc > 0) {
    char c = 0;
    gc_killed = ::read(gc_alive[0], &c, 1) == 0;
  }
  if (!gc_killed) ::kill(-child_pid, SIGKILL);
  ::close(gc_alive[0]);
  ::close(gc_block[1]);

  EXPECT_TRUE(gc_killed);
}

// REQ-OPS-07, REQ-OPS-45
TEST(Supervision, ServiceNotifierRejectsInvalidOrTinyWatchdogUsec) {
  NotifySocket notify{nullptr, /*set_env=*/true};
  ASSERT_GE(notify.fd(), 0);

  struct Case {
    const char* raw;
    std::optional<std::chrono::microseconds> expected;
  };
  const std::vector<Case> cases = {
      {"-100000", std::nullopt},
      {"0", std::nullopt},
      {"1", std::nullopt},
      {"2", std::chrono::microseconds{1}},
      {"99999999999999999999999", std::nullopt},
      {"1000000", std::chrono::microseconds{500000}},
      {"", std::nullopt},
      {" 1000000", std::nullopt},
      {"+1000000", std::nullopt},
      {"1000000abc", std::nullopt},
      {"9223372036854775808", std::nullopt},
      {"9223372036854775807",
       std::chrono::microseconds{std::numeric_limits<int64_t>::max() / 2}},
  };

  for (const auto& c : cases) {
    SCOPED_TRACE(std::string{"WATCHDOG_USEC="} + c.raw);
    ::setenv("WATCHDOG_USEC", c.raw, 1);
    ServiceNotifier notifier;
    const auto interval = notifier.watchdog_interval();
    EXPECT_EQ(interval, c.expected);
    if (interval) {
      EXPECT_GE(*interval, std::chrono::microseconds{1});
    }
  }
  ::unsetenv("WATCHDOG_USEC");
}

}  // namespace
}  // namespace talos::launcher
