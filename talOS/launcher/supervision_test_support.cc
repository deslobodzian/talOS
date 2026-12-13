#include "talOS/launcher/supervision_test_support.h"

#include <poll.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <optional>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/introspection/describe.h"
#include "talOS/introspection/registry.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/launcher/testdata/supervision_events.h"
#include "talOS/process/runfile_test_support.h"
#include "toml.hpp"

namespace talos::launcher::supervision_testing {
namespace {

using namespace std::chrono_literals;
using ::talos::launcher::testing::DescribingScript;
using ::talos::testing::RunfileFromEnv;

constexpr auto kPollIntervalMs = 2ms;
constexpr auto kHealthyClockStepMs = 250ms;

}  // namespace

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
                           bool answers_describe) {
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

bool WaitFor(const std::stop_token& stop, const std::function<bool()>& done,
             std::chrono::steady_clock::duration bound) {
  const auto give_up = std::chrono::steady_clock::now() + bound;
  while (!stop.stop_requested() && !done() &&
         std::chrono::steady_clock::now() < give_up) {
    std::this_thread::sleep_for(kPollIntervalMs);
  }
  return !stop.stop_requested() && done();
}

bool ObserveTwoPasses(const std::stop_token& stop,
                      testing::SupervisionPasses& passes) {
  const uint64_t next = passes.Started() + 2;
  return WaitFor(stop, [&] {
    SupervisionWakeup::Wake();
    return passes.Started() >= next;
  });
}

bool SessionEndedWhileHeld(const std::stop_token& stop) {
  (void)WaitFor(stop, [] {
    SupervisionWakeup::Wake();
    return false;
  });
  return stop.stop_requested();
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
    now += remaining < kHealthyClockStepMs ? remaining : kHealthyClockStepMs;
    clock.HoldAt(now);
    SupervisionWakeup::Wake();
  }
  return true;
}

SupervisionEnv::SupervisionEnv(std::string_view robot_keys) {
  options.session_id = GenerateSessionId();
  options.output_dir = dir.file("out").string();
  options.config_path = testing::WriteFixtureToml(dir, robot_keys);
  SetStub("hardware_node", "exit 0\n");
}

std::string SupervisionEnv::file(std::string_view name) const {
  return dir.file(name).string();
}

std::string SupervisionEnv::run_dir() const {
  return options.output_dir + "/" + std::to_string(options.session_id);
}

std::string SupervisionEnv::manifest_path() const {
  return run_dir() + "/manifest.json";
}

std::string SupervisionEnv::talos_log_path() const {
  return run_dir() + "/" + std::string{kLauncherOutputFile};
}

std::string SupervisionEnv::manifest() const {
  return ReadIfExists(manifest_path());
}

std::string SupervisionEnv::talos_log() const {
  return ReadIfExists(talos_log_path());
}

std::string SupervisionEnv::SetStub(std::string_view node,
                                    std::string_view body,
                                    bool answers_describe) {
  const std::string path =
      testing::WriteStub(dir, std::string{node} + ".sh",
                         NodeStubScript(node, body, answers_describe));
  options.binary_overrides[MemberTarget(node)] = path;
  return path;
}

void SupervisionEnv::SetStubs(std::initializer_list<std::string_view> nodes,
                              std::string_view body) {
  for (const std::string_view node : nodes) SetStub(node, body);
}

std::string SupervisionEnv::SetDescribedStub(
    std::string_view node, const introspect::Description& desc,
    std::string_view body) {
  const std::string path = testing::WriteStub(dir, std::string{node} + ".sh",
                                              DescribingScript(desc, body));
  options.binary_overrides[MemberTarget(node)] = path;
  return path;
}

void SupervisionEnv::MakeAlphaNonCritical() {
  auto config = toml::parse_file(options.config_path);
  auto* alpha = config["subsystems"]["alpha"].as_table();
  alpha->erase("motors");
  alpha->insert_or_assign("critical", false);
  std::ofstream{options.config_path} << config;
}

void SupervisionEnv::SetAlphaInt(std::string_view key, int value) {
  auto config = toml::parse_file(options.config_path);
  config["subsystems"]["alpha"].as_table()->insert_or_assign(key, value);
  std::ofstream{options.config_path} << config;
}

void SupervisionEnv::SetNoDeadlines(int duration_s) {
  options.max_restarts = 0;
  options.duration_s = duration_s;
  options.heartbeat_periods = 1'000'000;
  options.heartbeat_startup_grace_ms = 3'600'000;
  options.construction_timeout = 1h;
}

void SupervisionEnv::SetHourPlusDeadlines() {
  options.max_restarts = 0;
  options.duration_s = 1'000'000;
  options.heartbeat_periods = 10'000'000;
  options.heartbeat_startup_grace_ms = 1'000'000'000;
  options.construction_timeout = 1000h;
}

void SupervisionEnv::UseDeliveryLoss(std::string_view node,
                                     std::string_view spec,
                                     std::string_view prefix,
                                     bool extra_log_null) {
  const std::string bin = RunfileFromEnv("TALOS_DELIVERY_LOSS_NODE");
  SetStub(node, std::string{prefix} + "exec " + bin + " " + std::string{node} +
                    " " + MemberTarget(node) + " " + std::string{spec} +
                    (extra_log_null ? " --log /dev/null" : "") + " \"$@\"\n");
}

void SupervisionEnv::UseHealthyRegisteringNodes() {
  for (const char* name : kCoreNodes) UseDeliveryLoss(name, "0,0,0,0,run");
}

int SupervisionEnv::Run() const { return Launcher{options}.Run(); }

int SupervisionEnv::RunUntil(
    const std::function<bool(const std::string&)>& ready,
    std::string& seen) const {
  const std::string live = manifest_path();
  testing::SupervisionPasses passes;
  std::jthread stopper{[&](const std::stop_token& stop) {
    std::optional<uint64_t> stop_at;
    for (; !stop.stop_requested();
         std::this_thread::sleep_for(kPollIntervalMs)) {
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

NotifySocket::NotifySocket(const char* watchdog_usec, bool set_env)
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

NotifySocket::~NotifySocket() {
  if (set_env_) ::unsetenv("NOTIFY_SOCKET");
  if (set_watchdog_) ::unsetenv("WATCHDOG_USEC");
  if (fd_ >= 0) ::close(fd_);
  ::unlink(path_.c_str());
}

std::string NotifySocket::Receive(int timeout_ms) const {
  pollfd ready{fd_, POLLIN, 0};
  if (::poll(&ready, 1, timeout_ms) <= 0) return {};
  char buffer[64];
  const auto size = ::recv(fd_, buffer, sizeof(buffer), 0);
  return size > 0 ? std::string(buffer, static_cast<std::size_t>(size))
                  : std::string{};
}

void NotifySocket::Drain() const {
  while (!Receive(0).empty()) {
  }
}

}  // namespace talos::launcher::supervision_testing
