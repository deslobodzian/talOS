// Adversarial and boundary tests of the launcher that spawn processes
// (SpawnProcess and its guardian, a --describe probe, the launcher binary):
// the integration lane (docs/TESTING.md §2). The in-process cases are in
// launcher_adversarial_test.cc.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <signal.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/introspection/describe.h"
#include "talOS/launcher/describe_graph.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_adversarial_test_support.h"
#include "talOS/launcher/roster.h"
#include "talOS/launcher/spawn.h"

namespace talos::launcher {
namespace {

namespace fs = std::filesystem;
using testing::FreshDir;

struct BinaryResult {
  int exit_code{-1};
  std::string stderr_output;
};

BinaryResult RunBinary(const std::string& binary,
                       std::vector<std::string> args) {
  args.insert(args.begin(), binary);
  int err_pipe[2]{-1, -1};
  if (::pipe(err_pipe) != 0) return {};
  const pid_t child = ::fork();
  if (child == 0) {
    ::close(err_pipe[0]);
    const int devnull = ::open("/dev/null", O_WRONLY);
    if (devnull >= 0) {
      ::dup2(devnull, STDOUT_FILENO);
      ::close(devnull);
    }
    ::dup2(err_pipe[1], STDERR_FILENO);
    ::close(err_pipe[1]);
    std::vector<char*> argv;
    argv.reserve(args.size() + 1);
    for (auto& a : args) argv.push_back(a.data());
    argv.push_back(nullptr);
    ::execv(binary.c_str(), argv.data());
    ::_exit(127);
  }
  ::close(err_pipe[1]);
  BinaryResult out;
  if (child < 0) {
    ::close(err_pipe[0]);
    return out;
  }
  char buf[256];
  for (;;) {
    const ssize_t n = ::read(err_pipe[0], buf, sizeof(buf));
    if (n > 0) {
      out.stderr_output.append(buf, static_cast<std::size_t>(n));
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    break;
  }
  ::close(err_pipe[0]);
  int status = 0;
  while (::waitpid(child, &status, 0) < 0 && errno == EINTR) {
  }
  out.exit_code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
  return out;
}

// REQ-SAFE-30, REQ-OPS-33: SpawnProcess rejects empty args cleanly, and
// CloseOnExecPipe relocates ends below fd 3 so closed stdout/stderr never get
// hijacked by lifetime or wakeup pipes.
TEST(LauncherAdversarial, SpawnRejectsEmptyArgsAndRelocatesPipesAboveStdFds) {
  std::string error;
  EXPECT_EQ(SpawnProcess({}, error), -1);
  EXPECT_FALSE(error.empty());
  error.clear();
  EXPECT_EQ(SpawnProcess({""}, error), -1);
  EXPECT_FALSE(error.empty());

  // Fork so closing fd 1 and fd 2 does not disturb the gtest runner.
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    ::close(STDOUT_FILENO);
    ::close(STDERR_FILENO);
    int fds[2]{-1, -1};
    if (!CloseOnExecPipe(fds)) ::_exit(2);
    const bool ok = fds[0] >= 3 && fds[1] >= 3;
    ::close(fds[0]);
    ::close(fds[1]);
    ::_exit(ok ? 0 : 3);
  }
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
}

// REQ-SAFE-30, REQ-OPS-11, REQ-OPS-33: The guardian must close every inherited
// descriptor except lifetime[0] before closing errors[1], so EOF on errors[0]
// (when SpawnProcess returns) guarantees no inherited pipe write end or flock
// descriptor stays open in the guardian once the child exits or execs.
TEST(LauncherAdversarial, SpawnGuardianClosesInheritedFdsBeforeReturn) {
  // Open extra descriptors before the test pipe so any race window between
  // closing errors[1] and CloseDescriptorsExcept is consistently exposed.
  std::vector<int> padding_fds;
  const int devnull = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
  ASSERT_GE(devnull, 0);
  padding_fds.push_back(devnull);
  for (int i = 0; i < 64; ++i) {
    const int dup_fd = ::fcntl(devnull, F_DUPFD_CLOEXEC, 3);
    if (dup_fd < 0) break;
    padding_fds.push_back(dup_fd);
  }
  struct FdCloser {
    std::vector<int>& fds;
    ~FdCloser() {
      for (const int fd : fds) ::close(fd);
    }
  } close_padding{padding_fds};

  for (const bool cloexec : {true, false}) {
    SCOPED_TRACE(cloexec ? "FD_CLOEXEC extra pipe" : "inherited extra pipe");
    for (int iter = 0; iter < 30; ++iter) {
      SCOPED_TRACE("iteration " + std::to_string(iter));
      int extra[2]{-1, -1};
      if (cloexec) {
        ASSERT_TRUE(CloseOnExecPipe(extra));
      } else {
        ASSERT_EQ(::pipe(extra), 0);
      }
      const int read_flags = ::fcntl(extra[0], F_GETFL, 0);
      ASSERT_GE(read_flags, 0);
      ASSERT_EQ(::fcntl(extra[0], F_SETFL, read_flags | O_NONBLOCK), 0);

      std::string error;
      const pid_t pid = SpawnProcess({"/bin/sh", "-c", "exit 0"}, error);
      ASSERT_GT(pid, 0) << error;

      ::close(extra[1]);
      int status = 0;
      if (!cloexec) {
        while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
        }
      }

      // Immediately after SpawnProcess returns (and child exits for non-CLOEXEC
      // pipes), neither the child nor the guardian may hold extra[1].
      struct pollfd pfd {
        extra[0], POLLIN, 0
      };
      const int ready = ::poll(&pfd, 1, 0);
      char byte = 0;
      const ssize_t got = ::read(extra[0], &byte, 1);
      const int read_err = errno;
      ::close(extra[0]);

      if (cloexec) {
        while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
        }
      }
      FinishProcessGroup(pid);

      ASSERT_GT(ready, 0) << "extra pipe write end still held after return";
      ASSERT_NE(pfd.revents & POLLHUP, 0) << "revents=" << pfd.revents;
      ASSERT_EQ(got, 0) << "expected immediate EOF, got=" << got
                        << " errno=" << read_err;
    }
  }
}

// REQ-SAFE-30, REQ-OPS-11, REQ-OPS-33: the guardian keeps no inherited
// descriptor wherever it lies in the table. macOS's guardian closes the
// descriptors the kernel lists for it, not every number up to the limit, so
// the two layouts a list could miss are held here: a descriptor numbered far
// above every other, and one among more open descriptors than the list holds
// (kGuardianListedDescriptors; the guardian then closes every number). The
// member outlives the check and the write end is close-on-exec, so only the
// guardian, which never execs, could still hold it.
TEST(LauncherAdversarial, SpawnGuardianClosesAHighDescriptorAndAFullTable) {
  // Above the padded table (kGuardianListedDescriptors + 64 descriptors) and
  // below 10240, the per-process descriptor limit of a small macOS host
  // (kern.maxfilesperproc), which a raised RLIMIT_NOFILE does not lift.
  constexpr int kHighDescriptor = 8000;
  constexpr int kTableSize = 8192;
  static_assert(kHighDescriptor > kGuardianListedDescriptors + 64 + 16);
  rlimit original{};
  ASSERT_EQ(::getrlimit(RLIMIT_NOFILE, &original), 0);
  ASSERT_TRUE(original.rlim_max == RLIM_INFINITY ||
              original.rlim_max >= static_cast<rlim_t>(kTableSize))
      << "RLIMIT_NOFILE's hard limit " << original.rlim_max
      << " cannot hold descriptor " << kHighDescriptor;
  rlimit raised = original;
  if (raised.rlim_cur < static_cast<rlim_t>(kTableSize)) {
    raised.rlim_cur = kTableSize;
  }
  ASSERT_EQ(::setrlimit(RLIMIT_NOFILE, &raised), 0);
  struct RestoreLimit {
    rlimit limit;
    ~RestoreLimit() { ::setrlimit(RLIMIT_NOFILE, &limit); }
  } restore{original};

  std::vector<int> padding_fds;
  struct FdCloser {
    std::vector<int>& fds;
    ~FdCloser() {
      for (const int fd : fds) ::close(fd);
    }
  } close_padding{padding_fds};
  const int devnull = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
  ASSERT_GE(devnull, 0);
  padding_fds.push_back(devnull);

  for (const int padding : {0, kGuardianListedDescriptors + 64}) {
    SCOPED_TRACE(std::to_string(padding) + " other open descriptors");
    for (int i = 0; i < padding; ++i) {
      const int dup_fd = ::fcntl(devnull, F_DUPFD_CLOEXEC, 3);
      ASSERT_GE(dup_fd, 0) << "descriptor " << i << ": errno " << errno;
      ASSERT_LT(dup_fd, kHighDescriptor);
      padding_fds.push_back(dup_fd);
    }
    int extra[2]{-1, -1};
    ASSERT_TRUE(CloseOnExecPipe(extra));
    const int high = ::fcntl(extra[1], F_DUPFD_CLOEXEC, kHighDescriptor);
    ASSERT_GE(high, kHighDescriptor) << "errno " << errno;
    ::close(extra[1]);

    std::string error;
    const pid_t pid = SpawnProcess({"/bin/sh", "-c", "exec sleep 30"}, error);
    if (pid <= 0) {
      ::close(high);
      ::close(extra[0]);
      FAIL() << error;
    }
    ::close(high);
    struct pollfd pfd {
      extra[0], POLLIN, 0
    };
    const int ready = ::poll(&pfd, 1, 0);
    char byte = 0;
    const ssize_t got = ready > 0 ? ::read(extra[0], &byte, 1) : -1;
    ::close(extra[0]);
    SignalProcessGroup(pid, SIGKILL);
    int status = 0;
    while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
    }
    FinishProcessGroup(pid);

    ASSERT_GT(ready, 0) << "descriptor " << high
                        << " is still open in the guardian";
    EXPECT_EQ(got, 0);
  }
}

// REQ-OPS-01: ProbeDescribe with an invalid (closed) stop_fd must not block
// forever inside read(): the probe still ends at its deadline.
TEST(LauncherAdversarial, ProbeDescribeHandlesAnInvalidStopFd) {
  const fs::path dir = FreshDir("probe");
  // The probe blocks opening a FIFO nobody writes, so it never answers or
  // exits on its own: a probe that hung on read() would hang the test, not
  // return when a timed stub happened to exit.
  const fs::path fifo = dir / "never_written";
  ASSERT_EQ(::mkfifo(fifo.c_str(), 0600), 0);
  int fds[2]{-1, -1};
  ASSERT_EQ(::pipe(fds), 0);
  const int closed_fd = fds[0];
  ::close(fds[0]);
  ::close(fds[1]);

  introspect::Description out;
  std::string error;
  // With a closed stop_fd (POLLNVAL) the probe must still time out cleanly
  // at its 50 ms deadline.
  const bool ok =
      ProbeDescribe({"/bin/sh", "-c", "read never < '" + fifo.string() + "'"},
                    std::chrono::milliseconds{50}, out, error, 0, closed_fd);
  EXPECT_FALSE(ok);
  EXPECT_NE(error.find("50ms"), std::string::npos) << error;

  std::error_code ec;
  fs::remove_all(dir, ec);
}

// REQ-OPS-01, REQ-OPS-14: Launcher refuses non-positive describe_timeout_ms,
// handles ELOOP in --replay-inputs cleanly without throwing, and CLI rejects
// negative/trailing-garbage integer flags.
TEST(LauncherAdversarial, RefusesBadCliFlagsAndReplaySymlinkLoops) {
  const fs::path dir = FreshDir("cli");
  const fs::path cfg = dir / "robot.toml";
  std::ofstream{cfg} << "[robot]\nperiod_us = 5000\n";

  // Non-positive describe_timeout_ms is refused cleanly.
  {
    LauncherOptions options;
    options.config_path = cfg.string();
    options.output_dir = (dir / "logs").string();
    options.describe_only = true;
    options.describe_timeout_ms = 0;
    Launcher launcher{std::move(options)};
    EXPECT_EQ(launcher.Run(), 1);
  }

  // Symlink loop passed to --replay-inputs or --output-dir during replay must
  // return 1, not throw filesystem_error.
  const fs::path loop_a = dir / "rloop_a";
  const fs::path loop_b = dir / "rloop_b";
  fs::create_symlink(loop_b, loop_a);
  fs::create_symlink(loop_a, loop_b);
  const fs::path real_replay = dir / "real_replay";
  fs::create_directories(real_replay);
  {
    LauncherOptions options;
    options.config_path = cfg.string();
    options.output_dir = (dir / "out").string();
    options.replay_inputs = loop_a.string();
    options.only = "alpha";
    Launcher launcher{std::move(options)};
    EXPECT_NO_THROW({ EXPECT_EQ(launcher.Run(), 1); });
  }
  {
    LauncherOptions options;
    options.config_path = cfg.string();
    options.output_dir = loop_a.string();
    options.replay_inputs = real_replay.string();
    options.only = "alpha";
    Launcher launcher{std::move(options)};
    EXPECT_NO_THROW({ EXPECT_EQ(launcher.Run(), 1); });
  }

  // CLI binary rejects negative session_id, negative duration_s, non-positive
  // describe_timeout_ms, and trailing garbage on numeric flags.
  std::string rf_error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &rf_error));
  ASSERT_NE(runfiles, nullptr) << rf_error;
  const char* env_bin = std::getenv("TALOS_LAUNCHER");
  ASSERT_NE(env_bin, nullptr);
  const std::string binary = runfiles->Rlocation(env_bin);

  const std::vector<std::vector<std::string>> bad_invocations{
      {"--config", cfg.string(), "--describe-only", "--session-id", "-1"},
      {"--config", cfg.string(), "--describe-only", "--session-id", "42xyz"},
      {"--config", cfg.string(), "--describe-only", "--duration-s", "-5"},
      {"--config", cfg.string(), "--describe-only", "--duration-s", "5abc"},
      {"--config", cfg.string(), "--describe-only", "--max-restarts", "0foo"},
      {"--config", cfg.string(), "--describe-only", "--describe-timeout-ms",
       "0"},
      {"--config", cfg.string(), "--describe-only", "--describe-timeout-ms",
       "-10"},
  };
  for (const auto& args : bad_invocations) {
    const BinaryResult result = RunBinary(binary, args);
    EXPECT_EQ(result.exit_code, 1);
    EXPECT_NE(result.stderr_output.find("invalid value for"), std::string::npos)
        << result.stderr_output;
  }

  std::error_code ec;
  fs::remove_all(dir, ec);
}

}  // namespace
}  // namespace talos::launcher
