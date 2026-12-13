// Launcher supervision: clean-exit restarts, spawn/exec failures,
// stop signals, quarantine, max restarts, crash output, and
// process-group/guardian cleanup.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <signal.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <optional>
#include <regex>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "talOS/introspection/lock_file.h"
#include "talOS/introspection/registry.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/launcher/supervision_test_support.h"
#include "talOS/launcher/testdata/supervision_events.h"
#include "talOS/launcher/testdata/udp_ports.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/process/test_support.h"
#include "toml.hpp"

namespace talos::launcher {
namespace {

using namespace std::chrono_literals;
using ::talos::launcher::supervision_testing::EmptyDescription;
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
using ::talos::launcher::supervision_testing::MemberTarget;
using ::talos::launcher::supervision_testing::ObserveTwoPasses;
using ::talos::launcher::supervision_testing::ParsePidLine;
using ::talos::launcher::supervision_testing::ReadIfExists;
using ::talos::launcher::supervision_testing::ReadLines;
using ::talos::launcher::supervision_testing::RecordLogArgThen;
using ::talos::launcher::supervision_testing::Running;
using ::talos::launcher::supervision_testing::SessionEndedWhileHeld;
using ::talos::launcher::supervision_testing::SupervisionEnv;
using ::talos::launcher::supervision_testing::TrappedRun;
using ::talos::launcher::supervision_testing::WaitFor;
using ::talos::launcher::testing::DescribingScript;
using ::talos::testing::ReadTextFile;
using ::talos::testing::RunfileFromEnv;
using ::talos::testing::ScopedTempDir;
using ::talos::testing::WriteTextFile;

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

}  // namespace
}  // namespace talos::launcher
