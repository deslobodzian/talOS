// Launcher supervision: service watchdog and notifier, namespace and
// registry lock lifecycle, manifest persistence, stall detection, and
// idle look-interval waking.

#include <fcntl.h>
#include <gtest/gtest.h>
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
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "talOS/introspection/lock_file.h"
#include "talOS/introspection/registry.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/supervision_test_support.h"
#include "talOS/launcher/testdata/supervision_events.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/process/test_support.h"
#include "talOS/rtms/process_liveness.h"

namespace talos::launcher {
namespace {

using namespace std::chrono_literals;
using ::talos::launcher::supervision_testing::AdvanceClockWithHealthyNodes;
using ::talos::launcher::supervision_testing::EntryInteger;
using ::talos::launcher::supervision_testing::HasReason;
using ::talos::launcher::supervision_testing::IsRunning;
using ::talos::launcher::supervision_testing::kCoreNodes;
using ::talos::launcher::supervision_testing::kHangSeconds;
using ::talos::launcher::supervision_testing::kLoopUntilStopped;
using ::talos::launcher::supervision_testing::kRunUntilStopped;
using ::talos::launcher::supervision_testing::ManifestEntry;
using ::talos::launcher::supervision_testing::ManifestRuns;
using ::talos::launcher::supervision_testing::NotifySocket;
using ::talos::launcher::supervision_testing::ObserveTwoPasses;
using ::talos::launcher::supervision_testing::ReadIfExists;
using ::talos::launcher::supervision_testing::ReadLines;
using ::talos::launcher::supervision_testing::RecordLogArgThen;
using ::talos::launcher::supervision_testing::Registered;
using ::talos::launcher::supervision_testing::Running;
using ::talos::launcher::supervision_testing::SessionEndedWhileHeld;
using ::talos::launcher::supervision_testing::SupervisionEnv;
using ::talos::launcher::supervision_testing::TrappedRun;
using ::talos::launcher::supervision_testing::WaitFor;
using ::talos::testing::WriteTextFile;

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
