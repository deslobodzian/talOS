// Launcher supervision: simulation schedule coordination, decoupled
// bridge-quiescence shutdown ordering, and off-thread session file
// worker operations.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <signal.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/introspection/lock_file.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/supervision_test_support.h"
#include "talOS/launcher/testdata/supervision_events.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/process/test_support.h"

namespace talos::launcher {
namespace {

using namespace std::chrono_literals;
using ::talos::launcher::supervision_testing::EntryInteger;
using ::talos::launcher::supervision_testing::HasReason;
using ::talos::launcher::supervision_testing::IsRunning;
using ::talos::launcher::supervision_testing::kCoreNodes;
using ::talos::launcher::supervision_testing::kHangSeconds;
using ::talos::launcher::supervision_testing::kLoopUntilStopped;
using ::talos::launcher::supervision_testing::kRunUntilStopped;
using ::talos::launcher::supervision_testing::kStopTrap;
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
using ::talos::testing::RunfileFromEnv;
using ::talos::testing::WriteTextFile;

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

}  // namespace
}  // namespace talos::launcher
