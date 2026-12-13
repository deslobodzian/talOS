// Launcher supervision: exact wake-deadline selection and Studio
// bridge supervision (restarts, ephemeral ports, backoff, hang kills).

#include <gtest/gtest.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/introspection/lock_file.h"
#include "talOS/introspection/registry.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/launcher/supervision_test_support.h"
#include "talOS/launcher/testdata/first_exec.h"
#include "talOS/launcher/testdata/supervision_events.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/process/test_support.h"

namespace talos::launcher {
namespace {

using namespace std::chrono_literals;
using ::talos::launcher::supervision_testing::AdvanceClockWithHealthyNodes;
using ::talos::launcher::supervision_testing::BridgeRun;
using ::talos::launcher::supervision_testing::EmptyDescription;
using ::talos::launcher::supervision_testing::EntryInteger;
using ::talos::launcher::supervision_testing::HasReason;
using ::talos::launcher::supervision_testing::IsRunning;
using ::talos::launcher::supervision_testing::kCoreNodes;
using ::talos::launcher::supervision_testing::kHangSeconds;
using ::talos::launcher::supervision_testing::kLoopUntilStopped;
using ::talos::launcher::supervision_testing::ManifestEntry;
using ::talos::launcher::supervision_testing::ManifestRuns;
using ::talos::launcher::supervision_testing::NotifySocket;
using ::talos::launcher::supervision_testing::ObserveTwoPasses;
using ::talos::launcher::supervision_testing::ParsePidLine;
using ::talos::launcher::supervision_testing::ReadIfExists;
using ::talos::launcher::supervision_testing::ReadLines;
using ::talos::launcher::supervision_testing::RecordLogArgThen;
using ::talos::launcher::supervision_testing::Registered;
using ::talos::launcher::supervision_testing::RegisteredPid;
using ::talos::launcher::supervision_testing::Running;
using ::talos::launcher::supervision_testing::SupervisionEnv;
using ::talos::launcher::supervision_testing::WaitFor;
using ::talos::testing::RunfileFromEnv;
using ::talos::testing::WriteTextFile;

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
    inputs.settle_deadline = kFar;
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
    inputs.settle_deadline = kT0 + kStudioBridgeSettleInterval;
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

}  // namespace
}  // namespace talos::launcher
