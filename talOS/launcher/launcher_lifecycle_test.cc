#include <fcntl.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_process_test_support.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/launcher/session_lock.h"
#include "talOS/launcher/testdata/supervision_events.h"
#include "talOS/process/test_support.h"
#include "talOS/schema/identity.h"

namespace talos::launcher {
namespace {

using ::talos::launcher::testing::BridgeDescribeThen;
using ::talos::launcher::testing::DescribeThenRecord;
using ::talos::launcher::testing::DescribingStub;
using ::talos::launcher::testing::ForkLauncher;
using ::talos::launcher::testing::kHang;
using ::talos::launcher::testing::LoadManifestJson;
using ::talos::launcher::testing::ManifestRuns;
using ::talos::launcher::testing::NodeDescribeThenSleep;
using ::talos::launcher::testing::ReadIfExists;
using ::talos::launcher::testing::RecordingStub;
using ::talos::launcher::testing::SegmentLeft;
using ::talos::launcher::testing::Sender;
using ::talos::launcher::testing::SessionEnv;
using ::talos::launcher::testing::Watcher;
using ::talos::launcher::testing::WriteStub;
using ::talos::testing::ReadTextFile;
using ::talos::testing::ScopedTempDir;
using ::talos::testing::WriteTextFile;

TEST(LauncherTest, ARefusedSetpgidOfAGroupLeaderStillEntersItsGroup) {
  int results[2];
  ASSERT_EQ(::pipe(results), 0);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    ::close(results[0]);
    ChildReport report;
    report.fatal = ::setsid() < 0 || !EnterOwnProcessGroup(report);
    [[maybe_unused]] const ssize_t written =
        ::write(results[1], &report, sizeof report);
    ::_exit(0);
  }
  ::close(results[1]);
  ChildReport report;
  const ssize_t got = ::read(results[0], &report, sizeof report);
  ::close(results[0]);
  ::waitpid(child, nullptr, 0);
  ASSERT_EQ(got, static_cast<ssize_t>(sizeof report));
  EXPECT_FALSE(report.fatal);
  EXPECT_EQ(report.code, EPERM);
  EXPECT_EQ(report.attempts, 1);
  EXPECT_FALSE(report.new_session);
  EXPECT_EQ(report.pid, child);
  EXPECT_EQ(report.pgrp, child);
  EXPECT_EQ(report.sid, child);
}

TEST(LauncherTest, ChildReportsReadPastARecoveredRefusal) {
  ChildReport refusal;
  refusal.step = ChildStep::kProcessGroup;
  refusal.code = EPERM;
  refusal.attempts = 3;
  refusal.new_session = true;
  refusal.pid = 812;
  refusal.pgrp = 640;
  refusal.sid = 101;
  refusal.ppid = 640;
  ChildReport exec_failure;
  exec_failure.code = ENOENT;
  exec_failure.fatal = true;
  for (const bool then_fails : {false, true}) {
    int pipe_ends[2];
    ASSERT_EQ(::pipe(pipe_ends), 0);
    ASSERT_EQ(::write(pipe_ends[1], &refusal, sizeof refusal),
              static_cast<ssize_t>(sizeof refusal));
    if (then_fails) {
      ASSERT_EQ(::write(pipe_ends[1], &exec_failure, sizeof exec_failure),
                static_cast<ssize_t>(sizeof exec_failure));
    }
    ::close(pipe_ends[1]);
    std::ostringstream notes;
    const std::optional<ChildReport> fatal =
        ReadChildReports(pipe_ends[0], "/bin/alpha", 812, EACCES, notes);
    ::close(pipe_ends[0]);
    EXPECT_NE(notes.str().find("pgrp 640, sid 101"), std::string::npos);
    EXPECT_NE(notes.str().find(std::strerror(EACCES)), std::string::npos);
    ASSERT_EQ(fatal.has_value(), then_fails);
    if (then_fails) {
      EXPECT_EQ(fatal->step, ChildStep::kExec);
      EXPECT_EQ(fatal->code, ENOENT);
    }
  }
}

TEST(LauncherTest, RunHistoryKeepsFirstAndNewestRunsAndCountsTheRest) {
  NodeProcessInfo proc;
  const int total = static_cast<int>(kMaxRecordedRuns) + 8;
  for (int pid = 1; pid <= total; ++pid) {
    proc.BeginRun(pid);
    proc.exit_signal = SIGKILL;
    proc.EndRun(kRunStalled);
  }
  ASSERT_EQ(proc.runs.size(), kMaxRecordedRuns);
  EXPECT_EQ(proc.runs_dropped, 8u);
  EXPECT_EQ(proc.runs.front().pid, 1);
  EXPECT_EQ(proc.runs[1].pid, 10);
  EXPECT_EQ(proc.runs.back().pid, total);
  EXPECT_EQ(proc.runs.back().reason, kRunStalled);
  EXPECT_EQ(proc.runs.back().exit_signal, SIGKILL);
}

TEST(LauncherTest, RunEndReasonKeepsACrashDuringAStop) {
  const auto exited = [](int code) { return code << 8; };
  EXPECT_EQ(RunEndReason({}, false, exited(0)), kRunExit);
  EXPECT_EQ(RunEndReason({}, false, SIGSEGV), kRunCrash);
  EXPECT_EQ(RunEndReason(kRunStalled, false, SIGKILL), kRunStalled);
  EXPECT_EQ(RunEndReason(kRunEndpointMismatch, true, exited(0)),
            kRunEndpointMismatch);
  EXPECT_EQ(RunEndReason(kRunStop, true, exited(0)), kRunStop);
  EXPECT_EQ(RunEndReason({}, true, SIGTERM), kRunStop);
  EXPECT_EQ(RunEndReason(kRunStop, true, SIGABRT), kRunCrash);
  EXPECT_EQ(RunEndReason(kRunStop, true, exited(1)), kRunCrash);
  EXPECT_EQ(RunEndReason(kRunStopTimeout, true, SIGKILL), kRunStopTimeout);
  EXPECT_EQ(RunEndReason(kRunStopTimeout, true, SIGINT), kRunStop);
}

// REQ-OPS-03, REQ-OPS-06
TEST(LauncherSessions, AStopOnceSegmentsExistEndsTheSessionBeforeAnySpawn) {
  struct SegmentSnapshot {
    std::uint64_t lifetime{0};
    std::uint64_t schema_hash{0};
    std::uint64_t message_bytes{0};
    std::uint64_t message_alignment{0};
    std::uint64_t slots{0};
    char schema_name[talos::schema::kMaxSchemaName + 1]{};
    bool had_record_before_spawn{false};
  };
  const auto expected = Sender("/alpha/state");
  const auto snapshot_segment = [&](const std::string& rec_path) {
    SegmentSnapshot snap{};
    snap.had_record_before_spawn = !ReadIfExists(rec_path).empty();
    SharedMemoryPtr segment{"/alpha/state", sizeof(RTMSHeader)};
    const auto* header = static_cast<const RTMSHeader*>(segment.ptr());
    snap.lifetime = header->lifetime.load(std::memory_order_acquire);
    snap.schema_hash = header->schema_hash;
    snap.message_bytes = header->message_bytes;
    snap.message_alignment = header->message_alignment;
    snap.slots = header->slots;
    std::memcpy(snap.schema_name, header->schema_name,
                sizeof(snap.schema_name));
    return snap;
  };
  const auto check_snapshot = [&](const SegmentSnapshot& snap) {
    EXPECT_FALSE(snap.had_record_before_spawn)
        << "a member ran before session_segments_created";
    EXPECT_NE(snap.lifetime & kLifetimeSessionOwned, 0u);
    EXPECT_EQ(std::string_view{snap.schema_name}, expected.schema);
    EXPECT_EQ(snap.schema_hash, expected.schema_hash);
    EXPECT_EQ(snap.message_bytes, expected.message_bytes);
    EXPECT_EQ(snap.message_alignment, expected.alignment);
    EXPECT_EQ(snap.slots, expected.slots);
  };
  const auto wire_recording = [&](SessionEnv& env, const std::string& record) {
    env.options.binary_overrides["//talOS/bridge:hardware_node"] = WriteStub(
        env.dir, "hw_r.sh",
        DescribeThenRecord("hardware_node", "//talOS/bridge:hardware_node", {},
                           record));
    env.options.binary_overrides["//example/alpha:node"] =
        WriteStub(env.dir, "alpha_r.sh",
                  DescribeThenRecord("alpha", "//example/alpha:node",
                                     {expected}, record));
    env.options.binary_overrides["//example/beta:node"] =
        WriteStub(env.dir, "beta_r.sh",
                  DescribeThenRecord("beta", "//example/beta:node",
                                     {Watcher("/alpha/state")}, record));
  };

  // Case 1: stop arriving once segments exist unlinks them before any spawn.
  {
    SessionEnv env{1};
    const std::string record = env.dir.file("runs").string();
    env.options.duration_s = static_cast<int>(kHang.count());
    wire_recording(env, record);
    int snap_pipe[2]{-1, -1};
    ASSERT_EQ(::pipe(snap_pipe), 0);
    env.options.session_segments_created = [&, write_fd = snap_pipe[1]] {
      const SegmentSnapshot snap = snapshot_segment(record);
      [[maybe_unused]] const ssize_t n = ::write(write_fd, &snap, sizeof(snap));
      ::close(write_fd);
      ::raise(SIGINT);
    };
    const pid_t launcher = ForkLauncher(env.options);
    ASSERT_GE(launcher, 0);
    ::close(snap_pipe[1]);
    SegmentSnapshot snap{};
    const ssize_t got = ::read(snap_pipe[0], &snap, sizeof(snap));
    ::close(snap_pipe[0]);
    int status = 0;
    ASSERT_EQ(::waitpid(launcher, &status, 0), launcher);
    const bool left = SegmentLeft("/alpha/state");
    ASSERT_EQ(got, static_cast<ssize_t>(sizeof(snap)))
        << "session_segments_created did not run";
    check_snapshot(snap);
    EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0)
        << "the launcher ended with " << ExitReason(status);
    EXPECT_EQ(ReadIfExists(record), "") << "members spawned after the stop";
    EXPECT_FALSE(left) << "the session's /alpha/state segment was not unlinked";
    const auto manifest = LoadManifestJson(env.out_dir);
    EXPECT_NE(manifest.at("end_wall_ns").get<int64_t>(), 0);
    EXPECT_TRUE(manifest.at("stopped_before_start").get<bool>());
  }

  // Case 2: normal session end creates /alpha/state before spawn and unlinks.
  {
    SessionEnv env{1};
    const std::string record = env.dir.file("runs").string();
    wire_recording(env, record);
    bool saw_segments = false;
    SegmentSnapshot snap{};
    env.options.session_segments_created = [&] {
      snap = snapshot_segment(record);
      saw_segments = true;
    };
    EXPECT_EQ(Launcher{env.options}.Run(), 0);
    const bool left = SegmentLeft("/alpha/state");
    ASSERT_TRUE(saw_segments);
    check_snapshot(snap);
    EXPECT_FALSE(left)
        << "the session's /alpha/state segment survived normal end";
    EXPECT_NE(ReadIfExists(record).find("alpha"), std::string::npos);
  }
}

// REQ-OPS-06
TEST(LauncherSessions, AStopBetweenTwoSpawnsStopsTheStartedAndStartsNoOther) {
  SessionEnv env{1};
  const std::string spawned = env.dir.file("spawned").string();
  env.options.duration_s = static_cast<int>(kHang.count());
  const int sleep_s = 3 * env.options.duration_s;
  env.options.binary_overrides["//talOS/bridge:hardware_node"] = WriteStub(
      env.dir, "hw_s.sh",
      NodeDescribeThenSleep("hardware_node", "//talOS/bridge:hardware_node", {},
                            sleep_s));
  env.options.binary_overrides["//example/alpha:node"] =
      WriteStub(env.dir, "alpha_s.sh",
                NodeDescribeThenSleep("alpha", "//example/alpha:node",
                                      {Sender("/alpha/state")}, sleep_s));
  env.options.binary_overrides["//example/beta:node"] =
      WriteStub(env.dir, "beta_s.sh",
                NodeDescribeThenSleep("beta", "//example/beta:node",
                                      {Watcher("/alpha/state")}, sleep_s));
  env.options.member_spawned = [spawned,
                                count = 0](const std::string& member) mutable {
    std::ofstream{spawned, std::ios::app} << member << "\n";
    if (++count == 2) ::raise(SIGINT);
  };
  const pid_t launcher = ForkLauncher(env.options);
  ASSERT_GE(launcher, 0);
  int status = 0;
  ASSERT_EQ(::waitpid(launcher, &status, 0), launcher);
  const bool left = SegmentLeft("/alpha/state");
  EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0)
      << "the launcher ended with " << ExitReason(status);
  EXPECT_FALSE(left) << "the session's /alpha/state segment was not unlinked";
  std::vector<std::string> started;
  {
    std::istringstream lines{ReadIfExists(spawned)};
    for (std::string line; std::getline(lines, line);) started.push_back(line);
  }
  EXPECT_EQ(started.size(), 2u) << "members spawned: " << ReadIfExists(spawned);
  const auto manifest = LoadManifestJson(env.out_dir);
  EXPECT_NE(manifest.at("end_wall_ns").get<int64_t>(), 0);
  EXPECT_TRUE(manifest.at("stopped_before_start").get<bool>());
  int unstarted = 0;
  for (const std::string name : {"hardware_node", "alpha", "beta"}) {
    const auto runs = ManifestRuns(manifest, name);
    if (std::find(started.begin(), started.end(), name) == started.end()) {
      ++unstarted;
      EXPECT_TRUE(runs.empty()) << name << " was never started";
      continue;
    }
    ASSERT_EQ(runs.size(), 1u) << name << ": " << runs.dump();
    EXPECT_EQ(runs[0].at("exit_signal").get<int>(), SIGINT) << name;
    EXPECT_EQ(runs[0].at("reason").get<std::string>(), "stop") << name;
  }
  EXPECT_EQ(unstarted, 1);
}

// REQ-OPS-06
TEST(LauncherSessions, ARosterRunPutsBackTheStopSignalDispositions) {
  SessionEnv env{1};
  constexpr std::array kStopSignals{SIGINT, SIGTERM, SIGHUP};
  struct sigaction own {};
  own.sa_handler = [](int) {};
  sigemptyset(&own.sa_mask);
  std::array<struct sigaction, kStopSignals.size()> before{};
  for (std::size_t i = 0; i < kStopSignals.size(); ++i)
    ASSERT_EQ(::sigaction(kStopSignals[i], &own, &before[i]), 0);
  const int status = Launcher{env.options}.Run();
  std::array<struct sigaction, kStopSignals.size()> after{};
  for (std::size_t i = 0; i < kStopSignals.size(); ++i)
    ::sigaction(kStopSignals[i], &before[i], &after[i]);
  EXPECT_EQ(status, 0);
  for (std::size_t i = 0; i < kStopSignals.size(); ++i) {
    EXPECT_EQ(after[i].sa_handler, own.sa_handler)
        << "signal " << SignalText(kStopSignals[i])
        << " kept the launcher's handler after Run returned";
  }
}

std::string HttpGetLoopback(uint16_t port, std::string_view path) {
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) return {};
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) !=
      0) {
    ::close(fd);
    return {};
  }
  const std::string request = "GET " + std::string{path} +
                              " HTTP/1.1\r\nHost: localhost\r\n"
                              "Connection: close\r\n\r\n";
  (void)::send(fd, request.data(), request.size(), 0);
  std::string response;
  char buf[1024];
  for (;;) {
    const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
    if (n <= 0) break;
    response.append(buf, static_cast<std::size_t>(n));
  }
  ::close(fd);
  return response;
}

std::string RefusalBridgeStub(const std::string& ready_fifo) {
  return R"(#!/bin/sh
exec python3 - "$@" <<'PYEOF'
import http.server, json, os, signal, sys

if "--describe" in sys.argv:
    print(json.dumps({
        "describe_version": 1,
        "name": "studio_bridge",
        "target": "//studio/bridge:studio_bridge",
        "sources": [{"kind": "WATCHER", "name": "/talos/telemetry",
                     "message_bytes": 1200, "alignment": 8,
                     "schema": "bytes", "schema_hash": 0, "slots": 64}]
    }))
    sys.exit(0)

refusal_file = ""
for i, arg in enumerate(sys.argv):
    if arg == "--refusal-file" and i + 1 < len(sys.argv):
        refusal_file = sys.argv[i + 1]

with open(refusal_file, encoding="utf-8") as f:
    rec = json.load(f)
body = json.dumps({
    "kind": "talos.drive.summary",
    "session": "",
    "supervised": False,
    "registry": False,
    "launch_refused": True,
    "refusal_reason": rec.get("reason", ""),
    "nodes": [],
    "omitted": 0,
}).encode("utf-8")

class Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/drive/summary.json":
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(404)
            self.end_headers()
    def log_message(self, *args):
        pass

server = http.server.HTTPServer(("127.0.0.1", 0), Handler)
port = server.server_address[1]
print(f"listening {port}", flush=True)

def on_stop(signum, frame):
    os._exit(0)

signal.signal(signal.SIGINT, on_stop)
signal.signal(signal.SIGTERM, on_stop)

with open(")" +
         ready_fifo + R"(", "w", encoding="utf-8") as fifo:
    fifo.write(f"{port}\n")
    fifo.flush()

server.serve_forever()
PYEOF
)";
}

class NotifyCapture {
 public:
  NotifyCapture() {
    fd_ = ::socket(AF_UNIX, SOCK_DGRAM, 0);
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::memcpy(addr.sun_path, path_.c_str(), path_.size() + 1);
    const auto len = static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) +
                                            path_.size() + 1);
    if (fd_ >= 0 &&
        ::bind(fd_, reinterpret_cast<const sockaddr*>(&addr), len) == 0) {
      ::fcntl(fd_, F_SETFL, O_NONBLOCK);
      ::setenv("NOTIFY_SOCKET", path_.c_str(), 1);
    }
  }
  ~NotifyCapture() {
    ::unsetenv("NOTIFY_SOCKET");
    if (fd_ >= 0) ::close(fd_);
  }
  NotifyCapture(const NotifyCapture&) = delete;
  NotifyCapture& operator=(const NotifyCapture&) = delete;

  std::vector<std::string> Drain() const {
    std::vector<std::string> out;
    if (fd_ < 0) return out;
    char buf[128];
    for (;;) {
      const ssize_t n = ::recv(fd_, buf, sizeof(buf), 0);
      if (n <= 0) break;
      out.emplace_back(buf, static_cast<std::size_t>(n));
    }
    return out;
  }

  bool WaitFor(std::string_view expected, std::chrono::seconds timeout) const {
    if (fd_ < 0) return false;
    const int timeout_ms = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(timeout).count());
    for (int attempt = 0; attempt < 64; ++attempt) {
      for (const auto& msg : Drain()) {
        if (msg == expected) return true;
      }
      pollfd pfd{.fd = fd_, .events = POLLIN, .revents = 0};
      const int ready = ::poll(&pfd, 1, timeout_ms);
      if (ready <= 0) return false;
    }
    return false;
  }

 private:
  testing::SocketDir dir_;
  std::string path_ = dir_.Path("notify");
  int fd_{-1};
};

// REQ-OPS-34, REQ-OPS-36
TEST(LauncherGraphTest, ServeRefusalStartsBridgeAndServesSummaryUntilStopped) {
  NotifyCapture notify;
  SessionEnv env{
      0x0123456789ABCDEFULL,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node", {Sender("/alpha/state")})};
  const std::string ready_fifo = env.dir.file("ready.fifo").string();
  ASSERT_EQ(::mkfifo(ready_fifo.c_str(), 0600), 0);
  env.options.start_studio_bridge = true;
  env.options.serve_refusal = true;
  env.options.studio_http_port = 0;
  env.options.duration_s = static_cast<int>(kHang.count());
  env.options.binary_overrides["//studio/bridge:studio_bridge"] =
      WriteStub(env.dir, "refusal_bridge.sh", RefusalBridgeStub(ready_fifo));

  int exit_code = -1;
  std::thread runner([&] { exit_code = Launcher{env.options}.Run(); });

  uint16_t bound_port = 0;
  {
    std::ifstream in{ready_fifo};
    int parsed = 0;
    ASSERT_TRUE(in >> parsed) << "refusal bridge did not report a port";
    bound_port = static_cast<uint16_t>(parsed);
  }
  ASSERT_GT(bound_port, 0u);
  EXPECT_TRUE(notify.WaitFor("READY=1", kHang))
      << "launcher did not send READY=1 after refusal bridge announced port";

  const std::string response =
      HttpGetLoopback(bound_port, "/drive/summary.json");
  EXPECT_NE(response.find("200 OK"), std::string::npos) << response;
  EXPECT_NE(response.find("\"launch_refused\": true"), std::string::npos)
      << response;
  EXPECT_NE(response.find("/alpha/state"), std::string::npos) << response;

  const std::string refusal_json = ReadTextFile(env.options.output_dir + "/" +
                                                std::string{kLastRefusalFile});
  EXPECT_NE(refusal_json.find("\"refused\": true"), std::string::npos)
      << refusal_json;
  EXPECT_NE(refusal_json.find("/alpha/state"), std::string::npos)
      << refusal_json;

  ASSERT_EQ(::raise(SIGINT), 0);
  runner.join();

  EXPECT_EQ(exit_code, 1);
  EXPECT_FALSE(env.has_manifest());
}

// REQ-OPS-34
TEST(LauncherGraphTest,
     RefusalWithoutServeFlagOrWithExitingBridgeReturnsOneImmediately) {
  const std::string writer_alpha =
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")});
  const std::string writer_beta =
      DescribingStub("beta", "//example/beta:node", {Sender("/alpha/state")});

  // Case 1: serve_refusal = false -> refusal bridge is never spawned.
  {
    SessionEnv env{0x0123456789ABCDEFULL, writer_alpha, writer_beta};
    const std::string spawned = env.dir.file("spawned").string();
    env.options.start_studio_bridge = true;
    env.options.serve_refusal = false;
    env.options.binary_overrides["//studio/bridge:studio_bridge"] = WriteStub(
        env.dir, "bridge.sh",
        DescribingStub("studio_bridge", "//studio/bridge:studio_bridge", {},
                       "echo spawned > \"" + spawned + "\"\nexit 0\n"));
    EXPECT_EQ(Launcher{env.options}.Run(), 1);
    EXPECT_FALSE(std::filesystem::exists(spawned))
        << "refusal bridge ran without --serve-refusal";
    const std::string refusal_json = ReadTextFile(
        env.options.output_dir + "/" + std::string{kLastRefusalFile});
    EXPECT_NE(refusal_json.find("/alpha/state"), std::string::npos)
        << refusal_json;
  }

  // Case 2: --describe-only with --serve-refusal writes no last_refusal.json.
  {
    SessionEnv env{0x0123456789ABCDEFULL, writer_alpha, writer_beta};
    env.options.describe_only = true;
    env.options.start_studio_bridge = true;
    env.options.serve_refusal = true;
    EXPECT_EQ(Launcher{env.options}.Run(), 1);
    EXPECT_FALSE(std::filesystem::exists(env.options.output_dir + "/" +
                                         std::string{kLastRefusalFile}))
        << "--describe-only must not write last_refusal.json";
  }

  // Case 3: refusal bridge exits immediately (e.g. EADDRINUSE) -> returns 1
  // without waiting for duration_s and without sending READY=1.
  {
    NotifyCapture notify;
    SessionEnv env{0x0123456789ABCDEFULL, writer_alpha, writer_beta};
    testing::SteppedClock clock;
    env.options.supervision_clock = clock.clock();
    env.options.start_studio_bridge = true;
    env.options.serve_refusal = true;
    env.options.duration_s = static_cast<int>(kHang.count());
    env.options.binary_overrides["//studio/bridge:studio_bridge"] = WriteStub(
        env.dir, "bridge.sh",
        DescribingStub("studio_bridge", "//studio/bridge:studio_bridge", {},
                       "echo 'cannot listen on port 5800 (another process "
                       "holds it?)' >&2\n"
                       "exit 1\n"));
    EXPECT_EQ(Launcher{env.options}.Run(), 1);
    const auto notifications = notify.Drain();
    EXPECT_EQ(std::find(notifications.begin(), notifications.end(), "READY=1"),
              notifications.end())
        << "READY=1 must not be sent when refusal bridge exits before "
           "listening";
  }
}

// REQ-OPS-34
TEST(LauncherGraphTest,
     RefusalWithoutSessionLockPreservesLastRefusalAndSkipsBridge) {
  const std::string sentinel =
      "{\"refused\":true,\"reason\":\"existing live refusal\"}\n";
  const std::string writer_alpha =
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")});
  const std::string writer_beta =
      DescribingStub("beta", "//example/beta:node", {Sender("/alpha/state")});

  for (const bool held_lock : {true, false}) {
    SCOPED_TRACE(held_lock ? "held_lock" : "pre_lock");
    SessionEnv env{0x0123456789ABCDEFULL, writer_alpha, writer_beta};
    const std::string spawned = env.dir.file("spawned").string();
    const std::string refusal_path =
        env.options.output_dir + "/" + std::string{kLastRefusalFile};
    WriteTextFile(refusal_path, sentinel);
    testing::SteppedClock clock;
    env.options.supervision_clock = clock.clock();
    env.options.start_studio_bridge = true;
    env.options.serve_refusal = true;
    env.options.duration_s = static_cast<int>(kHang.count());
    if (held_lock) {
      env.options.acquire_session_lock = [](std::string& error, bool* no_room) {
        error = "another launcher (pid 99999) is running a session";
        if (no_room != nullptr) *no_room = false;
        return std::optional<SessionLock>{};
      };
    } else {
      env.options.allow_graph_errors = true;
      env.options.simulation = false;
    }
    env.options.binary_overrides["//studio/bridge:studio_bridge"] =
        WriteStub(env.dir, "bridge.sh",
                  "#!/bin/sh\necho spawned > \"" + spawned + "\"\nexit 0\n");

    EXPECT_EQ(Launcher{env.options}.Run(), 1);
    EXPECT_FALSE(std::filesystem::exists(spawned))
        << "refusal bridge must not spawn without session lock";
    EXPECT_EQ(ReadTextFile(refusal_path), sentinel)
        << "existing last_refusal.json must not be clobbered";
  }
}

// REQ-OPS-34
TEST(LauncherGraphTest,
     RefuseLaunchHonorsPendingStopSignalWithoutSpawningBridge) {
  SessionEnv env{1};
  const std::string spawned = env.dir.file("spawned").string();
  WriteTextFile(env.options.config_path, "[robot\n");
  testing::SteppedClock clock;
  env.options.supervision_clock = clock.clock();
  env.options.start_studio_bridge = true;
  env.options.serve_refusal = true;
  env.options.duration_s = static_cast<int>(kHang.count());
  env.options.acquire_session_lock = [](std::string& error, bool* no_room) {
    auto lock = SessionLock::Acquire(error, no_room);
    if (lock) ::raise(SIGINT);
    return lock;
  };
  env.options.binary_overrides["//studio/bridge:studio_bridge"] =
      WriteStub(env.dir, "bridge.sh",
                "#!/bin/sh\necho spawned > \"" + spawned + "\"\nsleep 60\n");

  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_FALSE(std::filesystem::exists(spawned))
      << "refusal bridge must not spawn when a stop signal is already pending";
}

// REQ-OPS-20
TEST(LauncherTest, CheckSessionLockReportsFreeAndHeldWithoutConfig) {
  ScopedTempDir dir;
  const std::string log_root = dir.file("out").string();
  LauncherOptions options;
  options.check_session_lock = true;
  options.output_dir = log_root;

  EXPECT_EQ(Launcher{options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(log_root));
  {
    std::string lock_error;
    EXPECT_TRUE(SessionLock::Acquire(lock_error).has_value()) << lock_error;
  }

  int ready_pipe[2]{-1, -1};
  int hold_pipe[2]{-1, -1};
  ASSERT_EQ(::pipe(ready_pipe), 0);
  ASSERT_EQ(::pipe(hold_pipe), 0);
  const pid_t holder = ::fork();
  ASSERT_GE(holder, 0);
  if (holder == 0) {
    ::close(ready_pipe[0]);
    ::close(hold_pipe[1]);
    std::string err;
    auto lock = SessionLock::Acquire(err);
    const char ok = lock ? '1' : '0';
    static_cast<void>(::write(ready_pipe[1], &ok, 1));
    ::close(ready_pipe[1]);
    char sink = 0;
    static_cast<void>(::read(hold_pipe[0], &sink, 1));
    ::close(hold_pipe[0]);
    _exit(lock ? 0 : 2);
  }
  ::close(ready_pipe[1]);
  ::close(hold_pipe[0]);
  char ok = 0;
  ASSERT_EQ(::read(ready_pipe[0], &ok, 1), 1);
  ::close(ready_pipe[0]);
  ASSERT_EQ(ok, '1');

  ::testing::internal::CaptureStderr();
  const int held_status = Launcher{options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(held_status, 1) << stderr_text;
  EXPECT_NE(stderr_text.find("pid " + std::to_string(holder)),
            std::string::npos)
      << stderr_text;
  EXPECT_FALSE(std::filesystem::exists(log_root));

  ::close(hold_pipe[1]);
  int wait_status = 0;
  ASSERT_EQ(::waitpid(holder, &wait_status, 0), holder);
  EXPECT_EQ(Launcher{options}.Run(), 0);
}

// REQ-OPS-12
TEST(LauncherTest, WriteFileAtomicallySyncsTempBeforeRenameAndDirAfterRename) {
  ScopedTempDir dir;
  const std::string target =
      dir.write("manifest.json", "prior-version").string();
  const std::string temp = target + ".tmp";

  struct stat dir_stat {};
  ASSERT_EQ(::stat(dir.path().c_str(), &dir_stat), 0);

  {
    std::vector<std::string> events;
    std::string error;
    const SyncFunction record_sync = [&](int fd) {
      struct stat st {};
      if (::fstat(fd, &st) != 0) {
        events.push_back("fstat_failed");
        errno = EIO;
        return -1;
      }
      if (S_ISREG(st.st_mode)) {
        struct stat tmp_st {};
        const bool matches_tmp = ::stat(temp.c_str(), &tmp_st) == 0 &&
                                 st.st_dev == tmp_st.st_dev &&
                                 st.st_ino == tmp_st.st_ino;
        events.push_back(matches_tmp &&
                                 ReadIfExists(target) == "prior-version" &&
                                 ReadIfExists(temp) == "new-version"
                             ? "sync_temp_before_rename"
                             : "sync_temp_wrong_state");
      } else if (S_ISDIR(st.st_mode)) {
        const bool matches_dir =
            st.st_dev == dir_stat.st_dev && st.st_ino == dir_stat.st_ino;
        events.push_back(matches_dir && ReadIfExists(target) == "new-version" &&
                                 !std::filesystem::exists(temp)
                             ? "sync_dir_after_rename"
                             : "sync_dir_wrong_state");
      } else {
        events.push_back("sync_unexpected_kind");
      }
      return 0;
    };
    EXPECT_TRUE(WriteFileAtomically(target, "new-version", record_sync, error))
        << error;
    EXPECT_EQ(events, (std::vector<std::string>{"sync_temp_before_rename",
                                                "sync_dir_after_rename"}));
    EXPECT_EQ(ReadTextFile(target), "new-version");
    EXPECT_FALSE(std::filesystem::exists(temp));
  }

  {
    int sync_calls = 0;
    std::string error;
    EXPECT_FALSE(WriteFileAtomically(
        target, "corrupt-attempt",
        [&](int) {
          ++sync_calls;
          errno = EIO;
          return -1;
        },
        error));
    EXPECT_FALSE(error.empty());
    EXPECT_EQ(sync_calls, 1);
    EXPECT_EQ(ReadTextFile(target), "new-version");
    EXPECT_FALSE(std::filesystem::exists(temp));
  }
}

// REQ-OPS-08, REQ-OPS-11
TEST(LauncherTest, ManifestWriterStopsBeforeTeardownOnException) {
  SessionEnv env{
      0x0123456789ABCDEFULL,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node", {Watcher("/alpha/state")})};
  const std::string session_dir = env.out_dir;
  const std::thread::id main_thread = std::this_thread::get_id();

  std::mutex mutex;
  std::condition_variable cv;
  bool worker_in_sync = false;
  bool worker_synced = false;
  bool lock_lost_while_writing = false;

  env.options.sync_file = [&](int) {
    if (std::this_thread::get_id() == main_thread) return 0;
    {
      const std::lock_guard lock{mutex};
      worker_in_sync = true;
      worker_synced = true;
    }
    cv.notify_all();
    std::unique_lock lock{mutex};
    for (int i = 0; i < 30; ++i) {
      if (!SessionDirectoryLock::Held(session_dir, false)) {
        lock_lost_while_writing = true;
        break;
      }
      cv.wait_for(lock, std::chrono::milliseconds{5});
    }
    errno = EIO;
    return -1;
  };

  bool threw_once = false;
  env.options.member_spawned = [&](const std::string&) {
    if (threw_once) return;
    threw_once = true;
    std::unique_lock lock{mutex};
    cv.wait_for(lock, kHang, [&] { return worker_in_sync; });
    throw std::runtime_error("injected unwind");
  };

  EXPECT_THROW(static_cast<void>(Launcher{env.options}.Run()),
               std::runtime_error);
  EXPECT_TRUE(worker_synced);
  EXPECT_FALSE(lock_lost_while_writing)
      << "SessionDirectoryLock was released while ManifestWriter was still "
         "running";
  EXPECT_FALSE(SessionDirectoryLock::Held(session_dir, false));
  const std::string talos_log =
      ReadTextFile(session_dir + "/" + std::string{kLauncherOutputFile});
  EXPECT_NE(talos_log.find("cannot persist"), std::string::npos) << talos_log;
}

void WireAlphaWaitForBridge(SessionEnv& env, const std::string& invoked,
                            const std::string& done_fifo) {
  ASSERT_EQ(::mkfifo(done_fifo.c_str(), 0600), 0);
  env.options.binary_overrides["//example/alpha:node"] = WriteStub(
      env.dir, "alpha_wait.sh",
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")},
                     "read _ < '" + done_fifo + "'\nexit 0\n"));
  env.options.binary_overrides["//studio/bridge:studio_bridge"] = WriteStub(
      env.dir, "bridge_rec.sh",
      BridgeDescribeThen("echo \"studio_bridge $*\" >> '" + invoked +
                         "'\necho ok > '" + done_fifo + "'\nexit 0\n"));
}

// REQ-RT-08, REQ-OPS-30
TEST(LauncherTest, StudioBridgeReceivesSimFlagIffSessionIsSimulation) {
  for (const bool simulation : {false, true}) {
    SCOPED_TRACE(simulation ? "simulation" : "robot");
    SessionEnv env{1};
    env.options.simulation = simulation;
    if (simulation) env.options.remote = "127.0.0.1";
    env.options.start_studio_bridge = true;
    env.options.max_restarts = 0;
    const std::string invoked = env.dir.file("invoked").string();
    WireAlphaWaitForBridge(env, invoked, env.dir.file("done.fifo").string());

    ASSERT_EQ(Launcher{env.options}.Run(), 0);
    const std::string launched = ReadIfExists(invoked);
    ASSERT_FALSE(launched.empty()) << "studio_bridge did not record args";
    const bool has_sim = launched.find(" --sim ") != std::string::npos ||
                         launched.find(" --sim\n") != std::string::npos;
    EXPECT_EQ(has_sim, simulation) << launched;
  }
}

// REQ-DEV-56
TEST(LauncherTest, SimSceneFlagsWireGatewayAndStudioBridge) {
  EXPECT_FALSE(HasSimulatorSimSceneOutArg({}));
  EXPECT_FALSE(HasSimulatorSimSceneOutArg({"--physics", "--duration-s", "5"}));
  EXPECT_TRUE(HasSimulatorSimSceneOutArg({"--sim-scene-out", "/tmp/s.json"}));
  EXPECT_TRUE(HasSimulatorSimSceneOutArg({"--sim-scene-out=/tmp/s.json"}));

  auto run_case = [](bool simulation, bool start_gateway,
                     std::vector<std::string> custom_gw_args) {
    SessionEnv env{1};
    std::string toml = ReadTextFile(env.options.config_path);
    const auto pos = toml.find("//example/sim:gateway");
    if (pos != std::string::npos) {
      toml.replace(pos, std::string_view{"//example/sim:gateway"}.size(),
                   "//talOS/simulation:sim_gateway");
    }
    WriteTextFile(env.options.config_path, toml);
    env.options.simulation = simulation;
    if (simulation) env.options.remote = "127.0.0.1";
    env.options.start_sim_gateway = start_gateway;
    env.options.sim_gateway_args = std::move(custom_gw_args);
    env.options.start_studio_bridge = true;
    env.options.max_restarts = 0;

    const std::string invoked = env.dir.file("invoked").string();
    WireAlphaWaitForBridge(env, invoked, env.dir.file("done.fifo").string());
    env.options.binary_overrides["//talOS/simulation:sim_gateway"] =
        WriteStub(env.dir, "gw_rec.sh",
                  RecordingStub("sim_gateway", "//talOS/simulation:sim_gateway",
                                invoked));

    const int rc = Launcher{env.options}.Run();
    return std::tuple{rc, env.out_dir, ReadIfExists(invoked)};
  };

  {
    const auto [rc, session_dir, launched] =
        run_case(/*simulation=*/true, /*start_gateway=*/true, {});
    ASSERT_EQ(rc, 0) << launched;
    const std::string expected_scene =
        session_dir + "/" + std::string{kSimSceneFile};
    EXPECT_NE(launched.find("--sim-scene-out " + expected_scene),
              std::string::npos)
        << launched;
    EXPECT_NE(launched.find("--sim-scene " + expected_scene), std::string::npos)
        << launched;
  }
  {
    ScopedTempDir custom_dir;
    const std::string custom_path =
        custom_dir.file("custom_sim_scene.json").string();
    const auto [rc, session_dir, launched] = run_case(
        /*simulation=*/true, /*start_gateway=*/true,
        {"--sim-scene-out", custom_path});
    ASSERT_EQ(rc, 0) << launched;
    const std::string default_scene =
        session_dir + "/" + std::string{kSimSceneFile};
    EXPECT_NE(launched.find("--sim-scene-out " + custom_path),
              std::string::npos)
        << launched;
    EXPECT_EQ(launched.find("--sim-scene-out " + default_scene),
              std::string::npos)
        << launched;
    EXPECT_NE(launched.find("--sim-scene " + default_scene), std::string::npos)
        << launched;
  }
  {
    const auto [rc, session_dir, launched] =
        run_case(/*simulation=*/false, /*start_gateway=*/false, {});
    ASSERT_EQ(rc, 0) << launched;
    EXPECT_EQ(launched.find("--sim-scene"), std::string::npos) << launched;
  }
}

}  // namespace
}  // namespace talos::launcher
