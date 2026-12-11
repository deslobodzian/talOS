// The launcher's stdout and stderr closed or never read, and its terminal
// hanging up: the session runs on (or, on the hangup, stops in order), and
// what it spawns starts with default signal dispositions and an empty mask
// whatever the launcher's are.
//
// Every wait here is on an event -- a pipe's data or its end -- bounded by
// kHangMs, which only bounds a hang (docs/TESTING.md §6.3).

#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#ifdef __APPLE__
#include <util.h>
#else
#include <pty.h>
#endif
#include <pthread.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <regex>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/launcher/child_output.h"
#include "talOS/launcher/console_line.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/process/test_support.h"

namespace talos::launcher {
namespace {

using ::talos::launcher::testing::EntryInteger;
using ::talos::launcher::testing::LoadManifestJson;
using ::talos::launcher::testing::WriteDescribingStub;
using ::talos::testing::ReadTextFile;
using ::talos::testing::RunfileFromEnv;
using ::talos::testing::ScopedTempDir;
using ::talos::testing::WriteTextFile;

// How long a wait for one event may see nothing before the test gives up.
constexpr int kHangMs = 20000;
constexpr int kMsPerS = 1000;
constexpr int kUsPerMs = 1000;
constexpr std::size_t kIoChunkBytes = 4096;
constexpr int kDescribeTimeoutMs = 4000;
constexpr int kHeartbeatGraceMs = 60000;
constexpr int kChildSetupFailExit = 100;
constexpr int kChildStepFailExit = 101;
constexpr int kChildSyncFailExit = 102;
constexpr int kMinReportFd = 10;
constexpr mode_t kDefaultMode = 0644;

// The descriptor a forked launcher's members find the test's event pipe on.
// They inherit it across exec; their guardians close it.
constexpr int kEventFd = 9;

// Single-subsystem fixture: avoids spawning an unused second node per test.
constexpr std::string_view kSingleMemberToml = R"(
[robot]
name = "closed_output_fixture"
period_us = 5000

[subsystems.alpha]
node = "//example/alpha:node"
period_us = 5000

[subsystems.alpha.motors.m1]
type = "TalonFX"
bus = "rio"
can_id = 1
)";

class ScopedFd {
 public:
  ScopedFd() = default;
  explicit ScopedFd(int fd) : fd_{fd} {}
  ~ScopedFd() { Close(); }
  ScopedFd(const ScopedFd&) = delete;
  ScopedFd& operator=(const ScopedFd&) = delete;
  ScopedFd(ScopedFd&& o) noexcept : fd_{std::exchange(o.fd_, -1)} {}
  ScopedFd& operator=(ScopedFd&& o) noexcept {
    if (this != &o) {
      Close();
      fd_ = std::exchange(o.fd_, -1);
    }
    return *this;
  }
  int get() const { return fd_; }
  int release() { return std::exchange(fd_, -1); }
  void Close() {
    if (fd_ >= 0) ::close(std::exchange(fd_, -1));
  }

 private:
  int fd_{-1};
};

struct Pipe {
  ScopedFd rd;
  ScopedFd wr;
  static Pipe Open() {
    int fds[2]{-1, -1};
    EXPECT_EQ(::pipe(fds), 0);
    return {ScopedFd{fds[0]}, ScopedFd{fds[1]}};
  }
};

int FailedAssertions() {
  const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
  if (info == nullptr || info->result() == nullptr) return 0;
  int failed = 0;
  for (int i = 0; i < info->result()->total_part_count(); ++i) {
    if (info->result()->GetTestPartResult(i).failed()) ++failed;
  }
  return failed;
}

std::string CurrentTestName() {
  const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
  if (info == nullptr) return "closed_output";
  return std::string{info->test_suite_name()} + "_" + info->name();
}

// Copies a failing test's session directory into TEST_UNDECLARED_OUTPUTS_DIR so
// CI archives manifest.json, talos.log, and member logs (docs/TESTING.md §8.2).
void PreserveFailureArtifacts(const std::filesystem::path& output_dir,
                              const std::filesystem::path& session_dir,
                              const std::string& label, int failed_at_start) {
  if (FailedAssertions() <= failed_at_start) return;
  std::error_code ec;
  const std::filesystem::path source =
      std::filesystem::exists(session_dir, ec) ? session_dir : output_dir;
  if (!std::filesystem::exists(source, ec)) return;
  const char* dest_root = std::getenv("TEST_UNDECLARED_OUTPUTS_DIR");
  if (dest_root == nullptr || dest_root[0] == '\0') return;
  const std::filesystem::path dest =
      std::filesystem::path{dest_root} / "closed_output_failures" / label;
  std::filesystem::create_directories(dest.parent_path(), ec);
  if (!ec) {
    std::filesystem::copy(source, dest,
                          std::filesystem::copy_options::recursive |
                              std::filesystem::copy_options::overwrite_existing,
                          ec);
  }
  std::cerr << "[closed_output_test] failing session (" << label << ") "
            << (ec ? "copy failed: " + ec.message()
                   : "saved in " + dest.string())
            << "\n";
}

// A session of the fixture: a hardware stub that runs until stopped, and
// alpha, which prints "tick" every 20 ms. Once its stop trap is set, the
// hardware stub writes "hardware ready" to kEventFd, and each alpha run
// "alpha <run>"; run 1 also writes "alpha 1 ticked" once it has printed
// twenty ticks. Once `crash` exists, run 0 exits 1. Each alpha run starts with
// a 16 KiB line, more than a terminal holds. With `slow_hardware_stop` the
// hardware stub exits 1 s after its stop signal, later than kBridgeStopTimeout.
struct Fixture {
  ScopedTempDir dir;
  LauncherOptions options;
  std::string crash;
  std::string crashed;
  std::string session_dir;
  std::string tag;
  int failed_at_start{0};

  explicit Fixture(std::string_view tag_in, bool slow_hardware_stop = false)
      : tag{tag_in}, failed_at_start{FailedAssertions()} {
    options.session_id = GenerateSessionId();
    options.output_dir = dir.file("session").string();
    options.describe_timeout_ms = kDescribeTimeoutMs;
    // The stubs never take a registry row; nothing here waits for one.
    options.heartbeat_startup_grace_ms = kHeartbeatGraceMs;
    // The supervision clock is held at one instant, so no supervision
    // deadline passes: a member's stop latency never decides a verdict here,
    // and alpha restarts only because a critical member's first restart has no
    // backoff. A session whose members never stop ends at kHangMs.
    options.supervision_clock = [] {
      return SupervisionTime{std::chrono::hours{1}};
    };
    options.config_path = dir.write("fixture.toml", kSingleMemberToml).string();
    crash = dir.file("crash").string();
    crashed = dir.file("crashed").string();
    const std::string events = std::to_string(kEventFd);
    static_assert(kBridgeStopTimeout < std::chrono::seconds{1},
                  "the slow stub must outlast the bridge stop deadline");
    const std::string hardware_trap = slow_hardware_stop
                                          ? "trap 'sleep 1; exit 0' INT TERM"
                                          : "trap 'exit 0' INT TERM";
    options.binary_overrides["//talOS/bridge:hardware_node"] =
        WriteDescribingStub(dir, "hardware.sh", "hardware_node",
                            hardware_trap + "\necho 'hardware ready' >&" +
                                events + "\nwhile :; do sleep 0.05; done\n");
    std::string alpha = "trap 'exit 0' INT TERM\nrun=0\n";
    alpha += "[ -e " + crashed + " ] && run=1\n";
    alpha += "head -c 16384 /dev/zero | tr '\\0' x\necho\n";
    alpha += "echo \"alpha $run\" >&" + events + "\nticks=0\nwhile :; do\n";
    alpha += "  echo tick\n  ticks=$((ticks + 1))\n";
    alpha += "  if [ $run = 1 ] && [ $ticks = 20 ]; then\n";
    alpha += "    echo 'alpha 1 ticked' >&" + events + "\n  fi\n";
    alpha += "  if [ $run = 0 ] && [ -e " + crash + " ]; then\n";
    alpha += "    : > " + crashed + "\n    exit 1\n  fi\n";
    alpha += "  sleep 0.02\ndone\n";
    options.binary_overrides["//example/alpha:node"] =
        WriteDescribingStub(dir, "alpha.sh", "alpha", alpha);
    session_dir = options.output_dir + "/" + std::to_string(options.session_id);
  }
  ~Fixture() {
    PreserveFailureArtifacts(options.output_dir, session_dir,
                             CurrentTestName() + "_" + tag + "_" +
                                 std::to_string(options.session_id),
                             failed_at_start);
  }
  Fixture(const Fixture&) = delete;
  Fixture& operator=(const Fixture&) = delete;
};

struct Forked {
  pid_t pid{-1};
  ScopedFd events;
};

// Forks a launcher with stdout -> `out_fd`, stderr -> `err_fd` (may alias
// `out_fd`), closing `close_in_child` before running. With `ignore_hangup` the
// launcher starts with SIGHUP ignored, as `nohup` starts it.
Forked ForkLauncher(const LauncherOptions& options, int out_fd, int err_fd,
                    std::initializer_list<int> close_in_child = {},
                    bool ignore_hangup = false) {
  Pipe events = Pipe::Open();
  // Nothing the test buffered may reach the launcher's output twice.
  std::fflush(nullptr);
  const pid_t pid = ::fork();
  if (pid < 0) return {};
  if (pid == 0) {
    for (const int fd : close_in_child) {
      if (fd >= 0) ::close(fd);
    }
    events.rd.Close();
    if (::dup2(out_fd, STDOUT_FILENO) < 0 ||
        ::dup2(err_fd, STDERR_FILENO) < 0 ||
        ::dup2(events.wr.get(), kEventFd) < 0) {
      ::_exit(kChildSetupFailExit);
    }
    ::close(out_fd);
    if (err_fd != out_fd) ::close(err_fd);
    events.wr.Close();
    // Started as a shell starts it, whatever this test inherited.
    std::signal(SIGPIPE, SIG_DFL);
    std::signal(SIGHUP, ignore_hangup ? SIG_IGN : SIG_DFL);
    const int code = Launcher{options}.Run();
    std::cout.flush();
    std::fflush(nullptr);
    ::_exit(code);
  }
  return {pid, std::move(events.rd)};
}

// Forks a child whose stdout is `stdout_fd`, stderr is `stderr_fd` (or
// /dev/null when < 0), closing `close_in_child`, and runs `body()` before
// exiting 0.
pid_t ForkChild(int stdout_fd, int stderr_fd,
                std::initializer_list<int> close_in_child,
                const std::function<void()>& body) {
  std::fflush(nullptr);
  const pid_t child = ::fork();
  if (child != 0) return child;
  for (const int fd : close_in_child) {
    if (fd >= 0) ::close(fd);
  }
  int err_target = stderr_fd;
  if (err_target < 0) err_target = ::open("/dev/null", O_WRONLY);
  if (err_target < 0 || ::dup2(stdout_fd, STDOUT_FILENO) < 0 ||
      ::dup2(err_target, STDERR_FILENO) < 0) {
    ::_exit(kChildSetupFailExit);
  }
  ::close(stdout_fd);
  if (err_target != stdout_fd) ::close(err_target);
  body();
  ::_exit(0);
}

// Waits for `fd` to become readable or hit EOF, up to `timeout_ms`. Uses
// select() when `fd` fits in FD_SETSIZE because macOS's poll() on an
// O_NONBLOCK FIFO can miss wakeups while a large write() refills the FIFO.
bool WaitReadable(int fd, int timeout_ms) {
  for (;;) {
    if (fd >= 0 && fd < FD_SETSIZE) {
      fd_set rfds;
      FD_ZERO(&rfds);
      FD_SET(fd, &rfds);
      timeval tv{};
      tv.tv_sec = timeout_ms / kMsPerS;
      tv.tv_usec =
          static_cast<decltype(tv.tv_usec)>(timeout_ms % kMsPerS) * kUsPerMs;
      const int ready = ::select(fd + 1, &rfds, nullptr, nullptr, &tv);
      if (ready < 0 && errno == EINTR) continue;
      return ready > 0;
    }
    ::pollfd ready{fd, POLLIN, 0};
    const int polled = ::poll(&ready, 1, timeout_ms);
    if (polled < 0 && errno == EINTR) continue;
    return polled > 0;
  }
}

// Reads `fd` into `seen` until `done(seen)` holds (when `on_eof` is false) or
// EOF (when `on_eof` is true). False if `fd` stays silent for kHangMs first.
bool ReadUntil(int fd, std::string& seen,
               const std::function<bool(const std::string&)>& done,
               bool on_eof) {
  while (!done(seen)) {
    if (!WaitReadable(fd, kHangMs)) return false;
    char buffer[kIoChunkBytes];
    const ssize_t got = ::read(fd, buffer, sizeof buffer);
    if (got < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
      continue;
    if (got <= 0) return on_eof;
    seen.append(buffer, static_cast<std::size_t>(got));
  }
  return true;
}

bool AwaitText(int fd, std::string& seen, std::string_view want) {
  return ReadUntil(
      fd, seen,
      [want](const std::string& s) {
        return s.find(want) != std::string::npos;
      },
      /*on_eof=*/false);
}

bool AwaitSize(int fd, std::string& seen, std::size_t want_bytes) {
  return ReadUntil(
      fd, seen,
      [want_bytes](const std::string& s) { return s.size() >= want_bytes; },
      /*on_eof=*/false);
}

bool AwaitEnd(int fd, std::string& seen) {
  return ReadUntil(
      fd, seen, [](const std::string&) { return false; },
      /*on_eof=*/true);
}

bool WriteAllFd(int fd, std::string_view bytes) {
  while (!bytes.empty()) {
    const ssize_t n = ::write(fd, bytes.data(), bytes.size());
    if (n < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    bytes.remove_prefix(static_cast<std::size_t>(n));
  }
  return true;
}

int Reap(pid_t pid) {
  int status = 0;
  while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
  }
  return status;
}

void ExpectCleanExit(int status) {
  EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0)
      << ExitReason(status);
}

// Parses session_dir/manifest.json and checks that it was finalized and
// recorded `expected_stopped` runs with reason "stop".
void ExpectFinalizedStoppedManifest(const std::string& session_dir,
                                    std::size_t expected_stopped) {
  const nlohmann::json manifest = LoadManifestJson(session_dir);
  EXPECT_GT(EntryInteger(manifest, "end_wall_ns").value_or(0), 0)
      << manifest.dump(2);
  std::size_t stopped = 0;
  const auto nodes = manifest.find("nodes");
  if (nodes != manifest.end() && nodes->is_array()) {
    for (const auto& node : *nodes) {
      const auto runs = node.find("runs");
      if (runs == node.end() || !runs->is_array()) continue;
      for (const auto& run : *runs) {
        if (run.value("reason", "") == "stop") ++stopped;
      }
    }
  }
  EXPECT_EQ(stopped, expected_stopped) << manifest.dump(2);
}

bool HasLine(const std::string& text, std::string_view first,
             std::string_view second) {
  std::size_t start = 0;
  while (start < text.size()) {
    std::size_t end = text.find('\n', start);
    if (end == std::string::npos) end = text.size();
    const std::string_view line{text.data() + start, end - start};
    if (line.find(first) != std::string_view::npos &&
        line.find(second) != std::string_view::npos) {
      return true;
    }
    start = end + 1;
  }
  return false;
}

void FillPipe(int writer) {
  const int flags = ::fcntl(writer, F_GETFL);
  ::fcntl(writer, F_SETFL, flags | O_NONBLOCK);
  const std::string filler(kIoChunkBytes, 'f');
  while (::write(writer, filler.data(), filler.size()) > 0) {
  }
  ::fcntl(writer, F_SETFL, flags);
}

ScopedFd MakeNonBlockingFifo(const std::string& path) {
  EXPECT_EQ(::mkfifo(path.c_str(), kDefaultMode), 0);
  return ScopedFd{::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC)};
}

// REQ-OPS-33
// A session whose launcher stdout and stderr are one pipe (`launcher 2>&1 |
// tee`) that is not read. Row "closed": closes the reader after alpha echoes,
// so writes fail with EPIPE. Row "full": pipe is full before launch and never
// read. Row "terminal": pseudo-terminal full except one read's room, so poll()
// reports writable while a blocking write would stall.
TEST(ClosedOutput, SessionOutlivesAnUnreadStdout) {
  enum class Output { kClosed, kFull, kTerminal };
  struct Row {
    const char* name;
    Output output;
  };
  for (const Row row :
       {Row{"closed", Output::kClosed}, Row{"full", Output::kFull},
        Row{"terminal", Output::kTerminal}}) {
    SCOPED_TRACE(row.name);
    Fixture fixture{row.name};
    const std::string alpha_log = NodeOutputPath(fixture.session_dir, "alpha");
    ScopedFd out_rd;
    ScopedFd out_wr;
    if (row.output == Output::kTerminal) {
      int fds[2]{-1, -1};
      ASSERT_EQ(::openpty(&fds[0], &fds[1], nullptr, nullptr, nullptr), 0);
      out_rd = ScopedFd{fds[0]};
      out_wr = ScopedFd{fds[1]};
      FillPipe(out_wr.get());
      char taken[kIoChunkBytes];
      ASSERT_GT(::read(out_rd.get(), taken, sizeof taken), 0);
    } else {
      Pipe p = Pipe::Open();
      out_rd = std::move(p.rd);
      out_wr = std::move(p.wr);
      if (row.output == Output::kFull) FillPipe(out_wr.get());
    }
    Forked launcher = ForkLauncher(fixture.options, out_wr.get(), out_wr.get(),
                                   {out_rd.get()});
    out_wr.Close();
    ASSERT_GT(launcher.pid, 0);

    std::string seen;
    std::string events;
    bool started = false;
    if (row.output != Output::kClosed) {
      started = AwaitText(launcher.events.get(), events, "alpha 0") &&
                AwaitText(launcher.events.get(), events, "hardware ready");
    } else {
      started = AwaitText(out_rd.get(), seen, "tick");
      out_rd.Close();
    }
    WriteTextFile(fixture.crash, "");
    const bool restarted =
        started && AwaitText(launcher.events.get(), events, "alpha 1 ticked");
    int status = 0;
    const bool alive = ::waitpid(launcher.pid, &status, WNOHANG) == 0;
    if (alive) ::kill(launcher.pid, SIGTERM);
    const bool ended = AwaitEnd(launcher.events.get(), events);
    launcher.events.Close();
    if (!ended) ::kill(launcher.pid, SIGKILL);
    if (alive) status = Reap(launcher.pid);
    out_rd.Close();

    ASSERT_TRUE(started) << (row.output != Output::kClosed
                                 ? "alpha never started; events: "
                                 : "alpha's output never reached the "
                                   "launcher's stdout: ")
                         << (row.output != Output::kClosed ? events : seen);
    EXPECT_TRUE(alive) << "the launcher ended: " << ExitReason(status);
    EXPECT_TRUE(restarted)
        << "alpha's second run never printed twenty lines; events: " << events;
    EXPECT_TRUE(ended) << "the launcher did not exit after SIGTERM";
    ExpectCleanExit(status);
    ExpectFinalizedStoppedManifest(fixture.session_dir, /*expected_stopped=*/2);

    const std::string log = ReadTextFile(alpha_log);
    const std::size_t second_run = log.find("[launcher] alpha run 1,");
    ASSERT_NE(second_run, std::string::npos) << alpha_log << ":\n" << log;
    std::size_t ticks = 0;
    for (std::size_t at = log.find("tick", second_run); at != std::string::npos;
         at = log.find("tick", at + 1)) {
      ++ticks;
    }
    EXPECT_GE(ticks, 20u) << alpha_log << ":\n" << log;
    const std::string launcher_log = ReadTextFile(
        fixture.session_dir + "/" + std::string{kLauncherOutputFile});
    EXPECT_TRUE(HasLine(launcher_log, "alpha", "exit code 1")) << "talos.log:\n"
                                                               << launcher_log;
  }
}

// REQ-OPS-33
// A terminal hangup sends the launcher SIGHUP: default SIGHUP stops the session
// cleanly; ignored SIGHUP (nohup) keeps supervising until SIGTERM.
TEST(ClosedOutput, HangupStopsTheSessionUnlessIgnoredAtStart) {
  struct Row {
    const char* name;
    bool ignored;
  };
  for (const Row row : {Row{"hangup", false}, Row{"nohup", true}}) {
    SCOPED_TRACE(row.name);
    Fixture fixture{row.name};
    const std::string output_path = fixture.dir.file("launcher.out").string();
    ScopedFd output{::open(output_path.c_str(),
                           O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC,
                           kDefaultMode)};
    ASSERT_GE(output.get(), 0);
    Forked launcher = ForkLauncher(fixture.options, output.get(), output.get(),
                                   {}, row.ignored);
    output.Close();
    ASSERT_GT(launcher.pid, 0);

    std::string events;
    const bool started =
        AwaitText(launcher.events.get(), events, "alpha 0") &&
        AwaitText(launcher.events.get(), events, "hardware ready");
    ::kill(launcher.pid, SIGHUP);
    bool restarted = false;
    if (row.ignored) {
      WriteTextFile(fixture.crash, "");
      restarted = AwaitText(launcher.events.get(), events, "alpha 1");
      ::kill(launcher.pid, SIGTERM);
    }
    const bool ended = AwaitEnd(launcher.events.get(), events);
    launcher.events.Close();
    if (!ended) ::kill(launcher.pid, SIGKILL);
    const int status = Reap(launcher.pid);

    ASSERT_TRUE(started) << "alpha never started; events: " << events;
    if (row.ignored) {
      EXPECT_TRUE(restarted)
          << "no restart after an ignored SIGHUP; events: " << events;
    }
    EXPECT_TRUE(ended) << "the session did not end";
    ExpectCleanExit(status);
    ExpectFinalizedStoppedManifest(fixture.session_dir, /*expected_stopped=*/2);
  }
}

// A roster member named `talos` or `Talos` (colliding with talos.log) is
// refused even under --allow-graph-errors; a legal name launches normally.
TEST(ClosedOutput, MisnamedMemberIsRefusedEvenAllowingGraphErrors) {
  struct Row {
    const char* name;
    bool refused;
  };
  for (const Row row :
       {Row{"talos", true}, Row{"Talos", true}, Row{"gamma", false}}) {
    SCOPED_TRACE(row.name);
    ScopedTempDir dir;
    const std::string name{row.name};
    LauncherOptions options;
    options.session_id = GenerateSessionId();
    options.output_dir = dir.file("session").string();
    options.allow_graph_errors = true;
    options.simulation = true;  // The flag requires --sim.
    options.config_path =
        dir.write("member.toml",
                  "[robot]\nname = \"member_fixture\"\nperiod_us = 5000\n\n"
                  "[subsystems." +
                      name + "]\nnode = \"//example/" + name +
                      ":node\"\nperiod_us = 5000\n\n[subsystems." + name +
                      ".motors.m1]\ntype = \"TalonFX\"\nbus = \"rio\"\n"
                      "can_id = 1\n")
            .string();
    const std::string ran = dir.file("ran").string();
    options.binary_overrides["//talOS/bridge:hardware_node"] =
        WriteDescribingStub(dir, "hw.sh", "hardware_node", "exit 0\n");
    options.binary_overrides["//example/" + name + ":node"] =
        WriteDescribingStub(dir, "member.sh", name,
                            ": > " + ran + "\nexit 0\n");

    const int failed_at_start = FailedAssertions();
    const int status = Launcher{options}.Run();
    const std::string session_dir =
        options.output_dir + "/" + std::to_string(options.session_id);
    EXPECT_EQ(status, row.refused ? 1 : 0);
    EXPECT_EQ(std::filesystem::exists(ran), !row.refused);
    EXPECT_EQ(std::filesystem::exists(session_dir), !row.refused);
    PreserveFailureArtifacts(options.output_dir, session_dir,
                             CurrentTestName() + "_" + name + "_" +
                                 std::to_string(options.session_id),
                             failed_at_start);
  }
}

// REQ-OPS-33
// Output the launcher's stdout drops mid-session is noted in talos.log with the
// same count as the stream note, in the format session_report parses.
TEST(ClosedOutput, StdoutDropsMidSessionAreNotedInTalosLog) {
  ScopedTempDir dir;
  const std::string log = dir.file("dropped_stdout.log").string();
  Pipe output = Pipe::Open();
  Pipe echoed = Pipe::Open();
  Pipe stop = Pipe::Open();
  constexpr std::size_t kEchoBytes = std::size_t{2} << 20;

  const pid_t child =
      ForkChild(output.wr.get(), -1,
                {output.rd.get(), echoed.rd.get(), stop.wr.get()}, [&] {
                  LauncherOutput launcher;
                  launcher.Record(log);
                  launcher.Echo(std::string(kEchoBytes, 'e'));
                  char go = 0;
                  if (::write(echoed.wr.get(), "e", 1) != 1 ||
                      ::read(stop.rd.get(), &go, 1) != 0) {
                    ::_exit(kChildStepFailExit);
                  }
                  launcher.Stop(std::chrono::milliseconds{kHangMs});
                });
  ASSERT_GE(child, 0);
  output.wr.Close();
  echoed.wr.Close();
  stop.rd.Close();

  std::string ready;
  std::string seen;
  const bool noted = AwaitText(echoed.rd.get(), ready, "e") &&
                     AwaitText(output.rd.get(), seen, " here: ");
  stop.wr.Close();
  AwaitEnd(output.rd.get(), seen);
  const int status = Reap(child);
  const std::string talos_log = ReadTextFile(log);

  ASSERT_TRUE(noted) << "the stream never noted a drop";
  ExpectCleanExit(status);
  const std::regex stream_note{
      R"(\[launcher\] (\d+) bytes of output dropped here: )"};
  std::smatch in_stream;
  ASSERT_TRUE(std::regex_search(seen, in_stream, stream_note));
  const std::regex log_note{
      R"((^|\n)\[launcher\] (\d+) bytes for the launcher's stdout were not written)"};
  std::smatch in_log;
  ASSERT_TRUE(std::regex_search(talos_log, in_log, log_note)) << "talos.log:\n"
                                                              << talos_log;
  EXPECT_EQ(in_log[2].str(), in_stream[1].str()) << talos_log;
}

// REQ-OPS-33
// The launcher's note about a broken stream never lands inside a line in
// progress in talos.log.
TEST(ClosedOutput, StreamNoteWaitsForTheLineInProgress) {
  ScopedTempDir dir;
  const std::string log = dir.file("note_line.log").string();
  Pipe errors = Pipe::Open();
  Pipe resume = Pipe::Open();

  std::fflush(nullptr);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    errors.rd.Close();
    resume.wr.Close();
    int closed[2];
    if (::pipe(closed) != 0) ::_exit(kChildSetupFailExit);
    ::close(closed[0]);             // Every write to stdout fails with EPIPE.
    std::signal(SIGPIPE, SIG_IGN);  // As Launcher::Run sets it.
    if (::dup2(closed[1], STDOUT_FILENO) < 0 ||
        ::dup2(errors.wr.get(), STDERR_FILENO) < 0) {
      ::_exit(kChildStepFailExit);
    }
    ::close(closed[1]);
    errors.wr.Close();
    {
      LauncherOutput launcher;
      launcher.Record(log);
      std::cout << "[launcher] alpha";
      char go = 0;
      if (::read(resume.rd.get(), &go, 1) != 0) ::_exit(kChildSyncFailExit);
      std::cout << " exited (exit code 1)\n";
      launcher.Stop(std::chrono::milliseconds{kHangMs});
    }
    ::_exit(0);
  }
  errors.wr.Close();
  resume.rd.Close();

  std::string seen;
  const bool noted = AwaitText(errors.rd.get(), seen, "no longer writes to it");
  resume.wr.Close();
  AwaitEnd(errors.rd.get(), seen);
  const int status = Reap(child);
  const std::string talos_log = ReadTextFile(log);

  ASSERT_TRUE(noted) << "the stream's failure was never noted: " << seen;
  ExpectCleanExit(status);
  const std::string line = "[launcher] alpha exited (exit code 1)\n";
  const std::size_t whole = talos_log.find(line);
  ASSERT_NE(whole, std::string::npos) << "talos.log:\n" << talos_log;
  const std::size_t note = talos_log.find("[launcher] stdout: ");
  ASSERT_NE(note, std::string::npos) << "talos.log:\n" << talos_log;
  EXPECT_EQ(note, whole + line.size()) << "talos.log:\n" << talos_log;
}

// REQ-OPS-33
// A member's line split across reads is held until newline (or past
// kChildOutputReadBytes, or EOF) so launcher lines and peer lines never splice
// into it on the console, while the member's log receives every raw byte.
TEST(ClosedOutput, EchoForwardsAMembersLinesWhole) {
  ScopedTempDir dir;
  const std::string a_log = dir.file("echo_a.log").string();
  const std::string b_log = dir.file("echo_b.log").string();
  Pipe output = Pipe::Open();
  Pipe a = Pipe::Open();
  Pipe b = Pipe::Open();
  Pipe go = Pipe::Open();

  const pid_t child =
      ForkChild(output.wr.get(), -1,
                {output.rd.get(), a.wr.get(), b.wr.get(), go.wr.get()}, [&] {
                  LauncherOutput launcher;
                  ChildOutput members{&launcher};
                  members.Add(a.rd.release(), a_log, "a", 1, /*echo=*/true);
                  members.Add(b.rd.release(), b_log, "b", 2, /*echo=*/true);
                  char byte = 0;
                  if (::read(go.rd.get(), &byte, 1) != 1)
                    ::_exit(kChildStepFailExit);
                  std::cout << "[launcher] between\n";
                  if (::read(go.rd.get(), &byte, 1) != 0)
                    ::_exit(kChildSyncFailExit);
                  members.Stop(std::chrono::milliseconds{kHangMs});
                  launcher.Stop(std::chrono::milliseconds{kHangMs});
                });
  ASSERT_GE(child, 0);
  output.wr.Close();
  a.rd.Close();
  b.rd.Close();
  go.rd.Close();

  const std::string unended(kChildOutputReadBytes + 1, 'x');
  const std::string lines = "one\n[launcher] between\nabcdef\n";
  std::string seen;
  const bool steps =
      WriteAllFd(a.wr.get(), "abc") && WriteAllFd(b.wr.get(), "one\n") &&
      AwaitText(output.rd.get(), seen, "one\n") &&
      WriteAllFd(go.wr.get(), "g") &&
      AwaitText(output.rd.get(), seen, "between\n") &&
      WriteAllFd(a.wr.get(), "def\n") && WriteAllFd(a.wr.get(), unended) &&
      AwaitText(output.rd.get(), seen, unended + "\n") &&
      WriteAllFd(a.wr.get(), "tail");
  a.wr.Close();
  b.wr.Close();
  go.wr.Close();
  const bool ended = AwaitEnd(output.rd.get(), seen);
  const int status = Reap(child);
  const std::string a_written = ReadTextFile(a_log);

  ASSERT_TRUE(steps) << "stdout so far:\n" << seen.substr(0, 200);
  EXPECT_TRUE(ended);
  ExpectCleanExit(status);
  EXPECT_EQ(seen.substr(0, lines.size()), lines);
  EXPECT_TRUE(seen == lines + unended + "\ntail\n")
      << "stdout ends: "
      << seen.substr(seen.size() - std::min<std::size_t>(seen.size(), 16));
  EXPECT_TRUE(a_written ==
              "[launcher] a run 0, pid 1\nabcdef\n" + unended + "tail")
      << a_log << " starts: " << a_written.substr(0, 48);
}

std::string RunSignalProbe(bool hold_stop) {
  const std::string probe = RunfileFromEnv("TALOS_SIGNAL_PROBE");
  EXPECT_FALSE(probe.empty()) << "TALOS_SIGNAL_PROBE";
  std::string error;
  int reader_fd = -1;
  const pid_t child = SpawnProcess({probe}, error, SpawnOutput::kStdoutPipe,
                                   &reader_fd, nullptr, hold_stop);
  ScopedFd reader{reader_fd};
  EXPECT_GT(child, 0) << error;
  if (child <= 0) return {};
  std::string report;
  EXPECT_TRUE(AwaitEnd(reader.get(), report)) << report;
  reader.Close();
  const int status = Reap(child);
  FinishProcessGroup(child);
  ExpectCleanExit(status);
  return report;
}

// REQ-OPS-33
// A spawned program starts with default signal dispositions and an empty signal
// mask even when the spawning thread ignores SIGPIPE/SIGHUP/SIGINT/SIGQUIT and
// blocks SIGUSR1/SIGTERM.
TEST(ClosedOutput, SpawnedChildStartsWithDefaultSignals) {
  struct Row {
    const char* why;
    int signal;
    bool block;  // Else ignore.
  };
  const Row rows[] = {
      {"the launcher ignores SIGPIPE", SIGPIPE, false},
      {"nohup", SIGHUP, false},
      {"& from a non-interactive shell", SIGINT, false},
      {"& from a non-interactive shell", SIGQUIT, false},
      {"a caller's blocked signal", SIGUSR1, true},
      {"a caller's blocked signal", SIGTERM, true},
  };
  struct sigaction ignore {};
  ignore.sa_handler = SIG_IGN;
  sigemptyset(&ignore.sa_mask);
  struct sigaction previous[NSIG]{};
  sigset_t blocked;
  sigset_t mask;
  sigemptyset(&blocked);
  std::string set;
  for (const Row& row : rows) {
    set += std::string{"\n  "} + row.why + ": " +
           (row.block ? "blocks " : "ignores ") + SignalText(row.signal);
    if (row.block) {
      sigaddset(&blocked, row.signal);
    } else {
      ASSERT_EQ(::sigaction(row.signal, &ignore, &previous[row.signal]), 0);
    }
  }
  ASSERT_EQ(::pthread_sigmask(SIG_BLOCK, &blocked, &mask), 0);
  const std::string report = RunSignalProbe(/*hold_stop=*/false);
  ::pthread_sigmask(SIG_SETMASK, &mask, nullptr);
  for (const Row& row : rows) {
    if (!row.block) ::sigaction(row.signal, &previous[row.signal], nullptr);
  }
  EXPECT_EQ(report, "ignored:\nblocked:\n")
      << "spawned from a thread set up so:" << set;
}

// REQ-OPS-06
// A member whose --describe says holds_stop is spawned with exactly SIGINT,
// SIGTERM, and SIGHUP blocked, and nothing else (not SIGCHLD or SIGPIPE).
TEST(ClosedOutput, HeldStopSpawnBlocksExactlyTheStopSignals) {
  sigset_t blocked;
  sigset_t mask;
  sigemptyset(&blocked);
  sigaddset(&blocked, SIGCHLD);
  sigaddset(&blocked, SIGPIPE);
  ASSERT_EQ(::pthread_sigmask(SIG_BLOCK, &blocked, &mask), 0);
  const std::string report = RunSignalProbe(/*hold_stop=*/true);
  ::pthread_sigmask(SIG_SETMASK, &mask, nullptr);
  int held[] = {SIGINT, SIGTERM, SIGHUP};
  std::sort(std::begin(held), std::end(held));
  std::string expected = "ignored:\nblocked:";
  for (const int signal : held) expected += " " + std::to_string(signal);
  expected += "\n";
  EXPECT_EQ(report, expected);
}

// REQ-OPS-10
// Every member's stdout and stderr both land in `<session>/<name>.log`.
TEST(ClosedOutput, MemberStdoutAndStderrBothLandInNodeLog) {
  ScopedTempDir dir;
  LauncherOptions options;
  options.session_id = GenerateSessionId();
  options.output_dir = dir.file("session").string();
  options.config_path = dir.write("fixture.toml", kSingleMemberToml).string();
  options.max_restarts = 0;
  options.heartbeat_startup_grace_ms = kHeartbeatGraceMs;
  options.binary_overrides["//talOS/bridge:hardware_node"] =
      WriteDescribingStub(dir, "hw.sh", "hardware_node", "exit 0\n");
  options.binary_overrides["//example/alpha:node"] = WriteDescribingStub(
      dir, "alpha.sh", "alpha",
      "echo 'alpha_stdout_payload'\necho 'alpha_stderr_payload' >&2\nexit 0\n");

  const int failed_at_start = FailedAssertions();
  const int status = Launcher{options}.Run();
  const std::string session_dir =
      options.output_dir + "/" + std::to_string(options.session_id);
  const std::string alpha_log =
      ReadTextFile(NodeOutputPath(session_dir, "alpha"));

  EXPECT_EQ(status, 0);
  EXPECT_NE(alpha_log.find("alpha_stdout_payload\n"), std::string::npos)
      << alpha_log;
  EXPECT_NE(alpha_log.find("alpha_stderr_payload\n"), std::string::npos)
      << alpha_log;
  PreserveFailureArtifacts(
      options.output_dir, session_dir,
      CurrentTestName() + "_" + std::to_string(options.session_id),
      failed_at_start);
}

// REQ-OPS-10
// When a member's log writer stalls (unread FIFO), ChildOutput keeps draining
// the pipe into its bounded buffer, counts drops past the limit, and writes
// drop markers whose counts sum with kept bytes to the full payload.
TEST(ClosedOutput, ChildOutputDropsAndMarksWhenLogWriterStalls) {
  ScopedTempDir dir;
  const std::string fifo_path = dir.file("stalled_writer.fifo").string();
  ScopedFd fifo_rd = MakeNonBlockingFifo(fifo_path);
  ASSERT_GE(fifo_rd.get(), 0);
  Pipe in = Pipe::Open();
  constexpr std::size_t kPayloadBytes = std::size_t{4} << 20;

  std::string drained;
  uint64_t dropped_while_stalled = 0;
  uint64_t dropped_total = 0;
  {
    ChildOutput output{nullptr};
    output.Add(in.rd.release(), fifo_path, "alpha", 1, /*echo=*/false);
    ASSERT_TRUE(WriteAllFd(in.wr.get(), "writer_open\n"));
    ASSERT_TRUE(AwaitText(fifo_rd.get(), drained, "writer_open\n"));

    ASSERT_TRUE(WriteAllFd(in.wr.get(), std::string(kPayloadBytes, 's')));
    in.wr.Close();
    dropped_while_stalled = output.Dropped(fifo_path);

    std::jthread drainer{[&] { AwaitEnd(fifo_rd.get(), drained); }};
    output.Stop(std::chrono::milliseconds{kHangMs});
    drainer.join();
    dropped_total = output.Dropped(fifo_path);
  }

  constexpr std::string_view kLauncher = "[launcher] ";
  uint64_t kept = 0;
  uint64_t noted = 0;
  std::size_t notes = 0;
  std::string_view rest = drained;
  while (!rest.empty()) {
    const std::size_t newline = rest.find('\n');
    const std::string_view line = rest.substr(0, newline);
    rest = newline == std::string_view::npos ? std::string_view{}
                                             : rest.substr(newline + 1);
    if (!line.starts_with(kLauncher)) {
      kept += static_cast<uint64_t>(std::count(line.begin(), line.end(), 's'));
      continue;
    }
    uint64_t count = 0;
    const char* const last = line.data() + line.size();
    const auto [end, error] =
        std::from_chars(line.data() + kLauncher.size(), last, count);
    if (error != std::errc{}) continue;
    ASSERT_TRUE(std::string_view(end, last - end).starts_with(" bytes "))
        << line;
    noted += count;
    ++notes;
  }
  EXPECT_GT(dropped_while_stalled, 0u);
  EXPECT_GE(notes, 1u);
  EXPECT_EQ(kept + noted, kPayloadBytes) << kept << " kept";
  EXPECT_EQ(dropped_total, noted);
}

// REQ-OPS-10
// A member's output log is capped at kChildOutputLogMaxBytes (64 MiB) per
// session: once reached, ChildOutput writes the cap notice, drops later output,
// counts dropped bytes, and stops growing the file.
TEST(ClosedOutput, ChildOutputCapsLogAtPerSessionMaxBytes) {
  ScopedTempDir dir;
  // Alphabetical order: a_log < z_fifo, so WriteLoop flushes a_log first.
  const std::string a_log = dir.file("cap_a.log").string();
  const std::string z_fifo = dir.file("cap_z.fifo").string();
  ScopedFd z_rd = MakeNonBlockingFifo(z_fifo);
  ASSERT_GE(z_rd.get(), 0);
  Pipe a_pipe = Pipe::Open();
  Pipe z_pipe = Pipe::Open();

  constexpr std::size_t kChunkBytes = std::size_t{256} << 10;
  constexpr int kCapSteps = 257;  // 64.25 MiB
  constexpr std::size_t kExtraBytes = std::size_t{64} << 10;
  const std::string cap_note = "\n[launcher] output log reached " +
                               std::to_string(kChildOutputLogMaxBytes) +
                               " bytes; later output is dropped\n";
  uint64_t capped_size = 0;
  uint64_t dropped_at_cap = 0;
  uint64_t dropped_after_extra = 0;
  std::string fence_seen;
  {
    ChildOutput output{nullptr};
    output.Add(a_pipe.rd.release(), a_log, "alpha", 1, /*echo=*/false);
    output.Add(z_pipe.rd.release(), z_fifo, "fence", 2, /*echo=*/false);

    const std::string chunk(kChunkBytes, 'c');
    for (int i = 0; i < kCapSteps; ++i) {
      ASSERT_TRUE(WriteAllFd(a_pipe.wr.get(), chunk));
      const std::string tag = "f" + std::to_string(i) + "\n";
      ASSERT_TRUE(WriteAllFd(z_pipe.wr.get(), tag));
      ASSERT_TRUE(AwaitText(z_rd.get(), fence_seen, tag));
      fence_seen.clear();
    }
    capped_size = std::filesystem::file_size(a_log);
    dropped_at_cap = output.Dropped(a_log);

    ASSERT_TRUE(WriteAllFd(a_pipe.wr.get(), std::string(kExtraBytes, 'd')));
    ASSERT_TRUE(WriteAllFd(z_pipe.wr.get(), "extra\n"));
    ASSERT_TRUE(AwaitText(z_rd.get(), fence_seen, "extra\n"));

    a_pipe.wr.Close();
    z_pipe.wr.Close();
    std::jthread drainer{[&] { AwaitEnd(z_rd.get(), fence_seen); }};
    output.Stop(std::chrono::milliseconds{kHangMs});
    drainer.join();
    dropped_after_extra = output.Dropped(a_log);
  }

  const uint64_t final_size = std::filesystem::file_size(a_log);
  std::string tail(cap_note.size(), '\0');
  {
    std::ifstream in{a_log, std::ios::binary};
    ASSERT_TRUE(in.good());
    in.seekg(static_cast<std::streamoff>(final_size - cap_note.size()));
    in.read(tail.data(), static_cast<std::streamsize>(tail.size()));
  }

  EXPECT_EQ(final_size, capped_size);
  EXPECT_LE(final_size, kChildOutputLogMaxBytes + cap_note.size());
  EXPECT_GT(dropped_at_cap, 0u);
  EXPECT_GE(dropped_after_extra, dropped_at_cap + kExtraBytes);
  EXPECT_EQ(tail, cap_note);
}

// REQ-OPS-33
// Distinct stdout (actively drained) and stderr (closed or full unread pipe):
// LauncherOutput keeps separate descriptor queues, so an unread or broken
// stderr never stalls stdout echo or supervision.
TEST(ClosedOutput, SessionOutlivesAnUnreadSeparateStderr) {
  struct Row {
    const char* name;
    bool closed;
  };
  for (const Row row :
       {Row{"stderr_closed", true}, Row{"stderr_full", false}}) {
    SCOPED_TRACE(row.name);
    Fixture fixture{row.name, /*slow_hardware_stop=*/!row.closed};
    fixture.options.member_spawned = [](const std::string& name) {
      ConsoleLine(std::cerr) << "[launcher] stderr probe for " << name << "\n";
    };
    const std::string alpha_log = NodeOutputPath(fixture.session_dir, "alpha");
    Pipe out_pipe = Pipe::Open();
    Pipe err_pipe = Pipe::Open();
    if (!row.closed) FillPipe(err_pipe.wr.get());

    Forked launcher =
        ForkLauncher(fixture.options, out_pipe.wr.get(), err_pipe.wr.get(),
                     {out_pipe.rd.get(), err_pipe.rd.get()});
    out_pipe.wr.Close();
    err_pipe.wr.Close();
    ASSERT_GT(launcher.pid, 0);
    if (row.closed) err_pipe.rd.Close();

    std::string stdout_seen;
    std::jthread out_drainer{[&] { AwaitEnd(out_pipe.rd.get(), stdout_seen); }};

    std::string ev;
    const bool started = AwaitText(launcher.events.get(), ev, "alpha 0") &&
                         AwaitText(launcher.events.get(), ev, "hardware ready");
    WriteTextFile(fixture.crash, "");
    const bool restarted =
        started && AwaitText(launcher.events.get(), ev, "alpha 1 ticked");
    int status = 0;
    const bool alive = ::waitpid(launcher.pid, &status, WNOHANG) == 0;
    if (alive) ::kill(launcher.pid, SIGTERM);
    const bool ended = AwaitEnd(launcher.events.get(), ev);
    launcher.events.Close();
    if (!ended) ::kill(launcher.pid, SIGKILL);
    if (alive) status = Reap(launcher.pid);
    out_drainer.join();

    ASSERT_TRUE(started) << ev;
    EXPECT_TRUE(alive) << ExitReason(status);
    EXPECT_TRUE(restarted) << ev;
    EXPECT_TRUE(ended);
    ExpectCleanExit(status);
    EXPECT_NE(stdout_seen.find("tick\n"), std::string::npos)
        << "drained stdout missed member echo";
    ExpectFinalizedStoppedManifest(fixture.session_dir, /*expected_stopped=*/2);
    const std::string log = ReadTextFile(alpha_log);
    EXPECT_NE(log.find("[launcher] alpha run 1,"), std::string::npos) << log;
    const std::string launcher_log = ReadTextFile(
        fixture.session_dir + "/" + std::string{kLauncherOutputFile});
    EXPECT_TRUE(HasLine(launcher_log, "alpha", "exit code 1")) << launcher_log;
    EXPECT_TRUE(HasLine(launcher_log, "stderr probe for", "alpha"))
        << launcher_log;
    if (row.closed) {
      EXPECT_TRUE(HasLine(launcher_log, "stderr:", "no longer writes to it"))
          << launcher_log;
    } else {
      EXPECT_TRUE(HasLine(launcher_log, "bytes for the launcher's stderr",
                          "were not written"))
          << launcher_log;
    }
  }
}

// REQ-OPS-33
// Concurrent multi-piece ConsoleLine(std::cout) writes and LauncherOutput::Echo
// writes from separate threads enter stdout whole with zero spliced lines.
TEST(ClosedOutput, ConcurrentConsoleLineAndEchoNeverSpliceLines) {
  Pipe output = Pipe::Open();
  constexpr int kLinesPerWriter = 200;
  constexpr std::size_t kPadBytes = 32;

  const pid_t child = ForkChild(output.wr.get(), -1, {output.rd.get()}, [&] {
    LauncherOutput launcher;
    std::thread launcher_writer{[&] {
      for (int i = 0; i < kLinesPerWriter; ++i) {
        ConsoleLine(std::cout) << "[launcher] seq=" << i << " "
                               << std::string(kPadBytes, 'L') << " end\n";
      }
    }};
    std::thread echo_writer{[&] {
      for (int i = 0; i < kLinesPerWriter; ++i) {
        launcher.Echo("[node] seq=" + std::to_string(i) + " " +
                      std::string(kPadBytes, 'E') + " end\n");
      }
    }};
    launcher_writer.join();
    echo_writer.join();
    launcher.Stop(std::chrono::milliseconds{kHangMs});
  });
  ASSERT_GE(child, 0);
  output.wr.Close();

  std::string seen;
  const bool ended = AwaitEnd(output.rd.get(), seen);
  const int status = Reap(child);

  ASSERT_TRUE(ended);
  ExpectCleanExit(status);
  const std::regex launcher_re{R"(^\[launcher\] seq=\d+ L{32} end$)"};
  const std::regex echo_re{R"(^\[node\] seq=\d+ E{32} end$)"};
  std::istringstream in{seen};
  std::string line;
  int launcher_count = 0;
  int echo_count = 0;
  while (std::getline(in, line)) {
    if (std::regex_match(line, launcher_re)) {
      ++launcher_count;
    } else if (std::regex_match(line, echo_re)) {
      ++echo_count;
    } else {
      ADD_FAILURE() << "spliced line: " << line;
    }
  }
  EXPECT_EQ(launcher_count, kLinesPerWriter);
  EXPECT_EQ(echo_count, kLinesPerWriter);
}

// REQ-OPS-33
// Exact partial-line echo threshold: 65,536 bytes (kChildOutputReadBytes)
// without a newline stay held while launcher output passes ahead of them, and
// the 65,537th byte immediately forwards the line (with a console newline).
TEST(ClosedOutput, EchoHoldsExact64KiBAndForwardsAt64KiBPlusOne) {
  static_assert(kChildOutputReadBytes == 65536u);
  ScopedTempDir dir;
  const std::string a_fifo = dir.file("exact64k_a.fifo").string();
  ScopedFd a_log_rd = MakeNonBlockingFifo(a_fifo);
  ASSERT_GE(a_log_rd.get(), 0);
  Pipe output = Pipe::Open();
  Pipe a = Pipe::Open();
  Pipe go = Pipe::Open();

  const pid_t child = ForkChild(
      output.wr.get(), -1,
      {a_log_rd.get(), output.rd.get(), a.wr.get(), go.wr.get()}, [&] {
        LauncherOutput launcher;
        ChildOutput members{&launcher};
        members.Add(a.rd.release(), a_fifo, "a", 1, /*echo=*/true);
        char byte = 0;
        if (::read(go.rd.get(), &byte, 1) != 1) ::_exit(kChildStepFailExit);
        ConsoleLine(std::cout) << "[launcher] at_64k\n";
        if (::read(go.rd.get(), &byte, 1) != 0) ::_exit(kChildSyncFailExit);
        members.Stop(std::chrono::milliseconds{kHangMs});
        launcher.Stop(std::chrono::milliseconds{kHangMs});
      });
  ASSERT_GE(child, 0);
  output.wr.Close();
  a.rd.Close();
  go.rd.Close();

  const std::string header = "[launcher] a run 0, pid 1\n";
  const std::string held_exact(kChildOutputReadBytes, 'h');
  ASSERT_TRUE(WriteAllFd(a.wr.get(), held_exact));
  std::string log_seen;
  ASSERT_TRUE(
      AwaitSize(a_log_rd.get(), log_seen, header.size() + held_exact.size()));

  ASSERT_TRUE(WriteAllFd(go.wr.get(), "g"));
  std::string stdout_seen;
  ASSERT_TRUE(AwaitText(output.rd.get(), stdout_seen, "[launcher] at_64k\n"));
  EXPECT_EQ(stdout_seen, "[launcher] at_64k\n");

  ASSERT_TRUE(WriteAllFd(a.wr.get(), "z"));
  ASSERT_TRUE(AwaitText(output.rd.get(), stdout_seen, held_exact + "z\n"));

  a.wr.Close();
  go.wr.Close();
  std::jthread log_drainer{[&] { AwaitEnd(a_log_rd.get(), log_seen); }};
  const bool ended = AwaitEnd(output.rd.get(), stdout_seen);
  log_drainer.join();
  const int status = Reap(child);

  EXPECT_TRUE(ended);
  ExpectCleanExit(status);
  EXPECT_EQ(stdout_seen, "[launcher] at_64k\n" + held_exact + "z\n");
  EXPECT_EQ(log_seen, header + held_exact + "z");
}

// REQ-OPS-33
// Launching with closed standard descriptors (`<&- >&-` or `>&- 2>&-`) must not
// let LauncherOutput's wake pipe occupy fd 0/1/2 and be hijacked as stdout or
// stderr.
TEST(ClosedOutput, ClosedStandardDescriptorsNeverHijackWakePipe) {
  struct Row {
    const char* name;
    bool close_stdin;
    bool close_stdout;
    bool close_stderr;
  };
  for (const Row row : {Row{"closed_stdin_stdout", true, true, false},
                        Row{"closed_stdout_stderr", false, true, true}}) {
    SCOPED_TRACE(row.name);
    ScopedTempDir dir;
    const std::string log_path = dir.file("talos.log").string();
    Pipe err_pipe;
    if (!row.close_stderr) err_pipe = Pipe::Open();
    Pipe report_pipe = Pipe::Open();

    std::fflush(nullptr);
    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
      report_pipe.rd.Close();
      if (!row.close_stderr) {
        err_pipe.rd.Close();
        if (::dup2(err_pipe.wr.get(), STDERR_FILENO) < 0)
          ::_exit(kChildSetupFailExit);
        err_pipe.wr.Close();
      }
      const int report_fd =
          ::fcntl(report_pipe.wr.get(), F_DUPFD_CLOEXEC, kMinReportFd);
      report_pipe.wr.Close();
      if (report_fd < 0) ::_exit(kChildStepFailExit);

      if (row.close_stdin) {
        ::close(STDIN_FILENO);
      } else {
        const int null_rd = ::open("/dev/null", O_RDONLY);
        if (null_rd < 0 || ::dup2(null_rd, STDIN_FILENO) < 0)
          ::_exit(kChildSyncFailExit);
        if (null_rd > STDERR_FILENO) ::close(null_rd);
      }
      if (row.close_stdout) ::close(STDOUT_FILENO);
      if (row.close_stderr) ::close(STDERR_FILENO);

      {
        LauncherOutput launcher;
        launcher.Record(log_path);

        const auto fd_is_closed = [](int fd) {
          errno = 0;
          return ::fcntl(fd, F_GETFD) < 0 && errno == EBADF;
        };
        std::string report;
        if (row.close_stdin && !fd_is_closed(STDIN_FILENO))
          report += "stdin_hijacked ";
        if (row.close_stdout && !fd_is_closed(STDOUT_FILENO))
          report += "stdout_hijacked ";
        if (row.close_stderr && !fd_is_closed(STDERR_FILENO))
          report += "stderr_hijacked ";
        if (report.empty()) report = "ok";
        [[maybe_unused]] const ssize_t ignored =
            ::write(report_fd, report.data(), report.size());

        constexpr int kBurstLines = 64;
        constexpr int kStopTimeoutMs = 1000;
        const std::string payload(kIoChunkBytes, 's');
        for (int i = 0; i < kBurstLines; ++i) {
          ConsoleLine(std::cout)
              << "[launcher] out_" << i << " " << payload << "\n";
          launcher.Echo("[node] echo_" + std::to_string(i) + "\n");
        }
        ConsoleLine(std::cerr) << "[launcher] stderr_marker\n";
        launcher.Stop(std::chrono::milliseconds{kStopTimeoutMs});
      }
      ::close(report_fd);
      ::_exit(0);
    }

    report_pipe.wr.Close();
    err_pipe.wr.Close();

    std::string report;
    std::string err_seen;
    std::jthread err_drainer{[&] {
      if (!row.close_stderr) AwaitEnd(err_pipe.rd.get(), err_seen);
    }};
    const bool report_ended = AwaitEnd(report_pipe.rd.get(), report);
    err_drainer.join();
    const int status = Reap(child);
    const std::string log = ReadTextFile(log_path);

    ASSERT_TRUE(report_ended);
    ExpectCleanExit(status);
    EXPECT_EQ(report, "ok") << "closed fd hijacked by wake pipe: " << report;
    EXPECT_EQ(log.find("Bad file descriptor"), std::string::npos) << log;
    EXPECT_EQ(log.find("no longer writes to it"), std::string::npos) << log;
    EXPECT_EQ(log.find("were not written"), std::string::npos) << log;
    EXPECT_NE(log.find("[launcher] out_0 "), std::string::npos) << log;
    EXPECT_NE(log.find("[launcher] out_63 "), std::string::npos) << log;
    EXPECT_NE(log.find("[launcher] stderr_marker\n"), std::string::npos) << log;
    if (!row.close_stderr) {
      EXPECT_NE(err_seen.find("[launcher] stderr_marker\n"), std::string::npos)
          << err_seen;
      EXPECT_EQ(err_seen.find("[launcher] out_0 "), std::string::npos)
          << err_seen;
    }
  }
}

}  // namespace
}  // namespace talos::launcher
