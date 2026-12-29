#include "talOS/launcher/spawn.h"

#include <fcntl.h>
#include <poll.h>
#include <sched.h>
#include <sys/wait.h>
#include <unistd.h>

#include "talOS/launcher/console_line.h"
#ifdef __linux__
#include <sys/prctl.h>
#include <sys/syscall.h>
#endif
#ifdef __APPLE__
#include <libproc.h>
#include <sys/proc_info.h>
#endif

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <map>
#include <thread>
#include <utility>

#include "talOS/process/process.h"

namespace talos::launcher {
namespace {

// The launcher alone holds each lifetime pipe's writer. A tiny guardian in the
// child's group kills the group on EOF, including when the launcher is
// SIGKILLed. Writers are close-on-exec and a guardian keeps no descriptor but
// its own pipe's reader, so no node or guardian owns a writer.
std::map<pid_t, int>& ProcessLifetimes() {
  static std::map<pid_t, int> lifetimes;
  return lifetimes;
}

// Closes every descriptor except `keep_a` and `keep_b`. System calls only, so
// it is safe in a forked child of a multithreaded process.
void CloseDescriptorsExcept(int keep_a, int keep_b) {
#if defined(__APPLE__)
  // macOS has no close_range, and the loop below makes one close() per
  // number up to the descriptor limit, which `bazel run` raises to
  // kern.maxfilesperproc (92160 on the Mac mini: 8 ms a spawn). The kernel
  // lists this process's open descriptors instead: proc_pidinfo is the stub
  // of one system call (proc_info), into a buffer on this stack. A forked
  // child has one thread, so nothing opens a descriptor behind the list, and
  // a list that fills the buffer may be cut short, so only a shorter one is
  // taken as every open descriptor.
  struct proc_fdinfo open_fds[kGuardianListedDescriptors];
  const int listed = ::proc_pidinfo(::getpid(), PROC_PIDLISTFDS, 0, open_fds,
                                    static_cast<int>(sizeof open_fds));
  if (listed > 0 && static_cast<std::size_t>(listed) < sizeof open_fds) {
    const std::size_t count =
        static_cast<std::size_t>(listed) / sizeof open_fds[0];
    for (std::size_t i = 0; i < count; ++i) {
      const int fd = open_fds[i].proc_fd;
      if (fd != keep_a && fd != keep_b) ::close(fd);
    }
    return;
  }
#endif
#if defined(__linux__) && defined(SYS_close_range)
  // Linux 5.9+: at most three calls, however high RLIMIT_NOFILE is.
  const unsigned lo = static_cast<unsigned>(keep_a < keep_b ? keep_a : keep_b);
  const unsigned hi = static_cast<unsigned>(keep_a < keep_b ? keep_b : keep_a);
  if ((lo == 0 || ::syscall(SYS_close_range, 0u, lo - 1, 0u) == 0) &&
      (hi <= lo + 1 || ::syscall(SYS_close_range, lo + 1, hi - 1, 0u) == 0) &&
      ::syscall(SYS_close_range, hi + 1, ~0u, 0u) == 0)
    return;
#endif
  const int limit = ::getdtablesize();
  for (int fd = 0; fd < limit; ++fd) {
    if (fd != keep_a && fd != keep_b) ::close(fd);
  }
}

// In a forked child: one write of `report`, async-signal-safe as every call
// between a fork and an exec must be (the fork copied whatever locks other
// threads held). Nothing can be done if it fails.
void WriteChildReport(int errors, const ChildReport& report) {
  [[maybe_unused]] const ssize_t written =
      ::write(errors, &report, sizeof report);
}

// In a forked child, before its exec: reports `step` and errno to the
// launcher, then exits 127, a shell's status for a command it cannot run.
[[noreturn]] void ReportChildFailure(int errors, ChildStep step) {
  ChildReport report;
  report.step = step;
  report.code = errno;
  report.fatal = true;
  WriteChildReport(errors, report);
  ::_exit(127);
}

// In a forked child: every catchable signal back to its default disposition,
// then nothing blocked. An ignored disposition and the mask survive exec, and
// the launcher may hold either: it ignores SIGPIPE itself, `nohup` ignores
// SIGHUP, `&` from a non-interactive shell ignores SIGINT and SIGQUIT, and the
// spawning thread may block signals. Dispositions go first, so a signal the
// unblocking delivers meets its default. sigaction, sigemptyset and
// sigprocmask are async-signal-safe; sigaction refuses (EINVAL) the numbers
// a C library reserves for itself, which keep theirs.
void DefaultSignals() {
  struct sigaction action {};
  action.sa_handler = SIG_DFL;
  sigemptyset(&action.sa_mask);
  for (int signal = 1; signal < NSIG; ++signal) {
    if (signal == SIGKILL || signal == SIGSTOP) continue;
    ::sigaction(signal, &action, nullptr);
  }
  sigset_t none;
  sigemptyset(&none);
  ::sigprocmask(SIG_SETMASK, &none, nullptr);
}

// In the forked guardian: ignores `signal`. Async-signal-safe.
void IgnoreSignal(int signal) {
  struct sigaction action {};
  action.sa_handler = SIG_IGN;
  sigemptyset(&action.sa_mask);
  ::sigaction(signal, &action, nullptr);
}

// How SpawnProcess names a child's failed step.
std::string ChildStepName(ChildStep step, const std::string& program) {
  switch (step) {
    case ChildStep::kProcessGroup:
      return "setpgid";
    case ChildStep::kDeathSignal:
      return "prctl(PR_SET_PDEATHSIG)";
    case ChildStep::kGuardian:
      return std::string{kGuardianForkStep};
    case ChildStep::kOutput:
      return "redirect output";
    case ChildStep::kExec:
      return "execv " + program;
  }
  return "child setup";
}

}  // namespace

std::mutex& SpawnMutex() {
  static std::mutex mutex;
  return mutex;
}

void SignalProcessGroup(pid_t pid, int signal) {
  if (pid > 1) ::kill(-pid, signal);
}

void FinishProcessGroup(pid_t pid) {
  SignalProcessGroup(pid, SIGKILL);
  const std::lock_guard lock{SpawnMutex()};
  auto& lifetimes = ProcessLifetimes();
  const auto found = lifetimes.find(pid);
  if (found != lifetimes.end()) {
    ::close(found->second);
    lifetimes.erase(found);
  }
}

bool CloseOnExecPipe(int (&fds)[2]) {
  if (::pipe(fds) != 0) return false;
  for (int& fd : fds) {
    if (fd < 3) {
      const int moved = ::fcntl(fd, F_DUPFD_CLOEXEC, 3);
      if (moved < 0) {
        const int error = errno;
        ::close(fds[0]);
        ::close(fds[1]);
        fds[0] = -1;
        fds[1] = -1;
        errno = error;
        return false;
      }
      ::close(fd);
      fd = moved;
    } else if (::fcntl(fd, F_SETFD, FD_CLOEXEC) != 0) {
      const int error = errno;
      ::close(fds[0]);
      ::close(fds[1]);
      fds[0] = -1;
      fds[1] = -1;
      errno = error;
      return false;
    }
  }
  return true;
}

bool IsTransientSpawnFailure(const SpawnFailure& failure) {
  return (failure.step == kForkStep || failure.step == kGuardianForkStep) &&
         (failure.code == EAGAIN || failure.code == ENOMEM);
}

bool EnterOwnProcessGroup(ChildReport& report) {
  report = ChildReport{};
  report.step = ChildStep::kProcessGroup;
  const pid_t self = ::getpid();
  for (int attempt = 1;; ++attempt) {
    if (::setpgid(0, 0) == 0) return true;
    report.code = errno;
    report.attempts = attempt;
    report.pid = self;
    report.pgrp = ::getpgrp();
    report.sid = ::getsid(0);
    report.ppid = ::getppid();
    if (report.pgrp == self) return true;
    if (report.code != EPERM || attempt == kProcessGroupAttempts) break;
    ::sched_yield();
  }
  if (report.code != EPERM) return false;
  if (::setsid() >= 0) {
    report.new_session = true;
    return true;
  }
  report.session_code = errno;
  return ::getpgrp() == self;
}

std::string DescribeProcessGroupRefusal(const ChildReport& report,
                                        int launcher_code) {
  std::string text = "attempt " + std::to_string(report.attempts) + " of " +
                     std::to_string(kProcessGroupAttempts) + "; pid " +
                     std::to_string(report.pid) + ", pgrp " +
                     std::to_string(report.pgrp) + ", sid " +
                     std::to_string(report.sid) + ", ppid " +
                     std::to_string(report.ppid);
  if (report.session_code != 0)
    text += "; setsid: " + std::string{std::strerror(report.session_code)};
  text += "; launcher's setpgid: ";
  text += launcher_code == 0 ? std::string{"ok"}
                             : std::string{std::strerror(launcher_code)};
  return text;
}

std::optional<ChildReport> ReadChildReports(int errors,
                                            const std::string& program,
                                            pid_t pid, int launcher_code,
                                            std::ostream& notes) {
  for (;;) {
    ChildReport report;
    ssize_t got = 0;
    while ((got = ::read(errors, &report, sizeof report)) < 0 &&
           errno == EINTR) {
    }
    if (got != static_cast<ssize_t>(sizeof report)) return std::nullopt;
    if (report.fatal) return report;
    ConsoleLine(notes) << "[launcher] " << program << " (pid " << pid
                       << "): setpgid: " << std::strerror(report.code) << " ("
                       << DescribeProcessGroupRefusal(report, launcher_code)
                       << (report.new_session
                               ? "); it leads a new session instead\n"
                               : "); it leads its own group\n");
  }
}

pid_t SpawnProcess(std::vector<std::string> args, std::string& error,
                   SpawnOutput output, int* reader, SpawnFailure* failure,
                   bool hold_stop) {
  const auto fail = [&error, failure](std::string_view step, int code) {
    error = std::string{step} + ": " + std::strerror(code);
    if (failure != nullptr) *failure = {std::string{step}, code};
    return pid_t{-1};
  };
  if (args.empty() || args.front().empty()) return fail("execv", EINVAL);
  if (output != SpawnOutput::kInherit && reader == nullptr)
    return fail("output pipe", EINVAL);
  std::vector<char*> c_args;
  c_args.reserve(args.size() + 1);
  for (auto& arg : args) c_args.push_back(arg.data());
  c_args.push_back(nullptr);
  // Built here: the child only passes it to sigprocmask.
  sigset_t held;
  sigemptyset(&held);
  if (hold_stop) {
    for (const int signal : process::kHeldStopSignals) sigaddset(&held, signal);
  }
  // No stdio flush first: the child never flushes the buffers it copies (it
  // execs or _exits), and a flush here could wait on the launcher's stdout.
  const pid_t parent = ::getpid();
  int lifetime[2];
  int errors[2];
  int child_output[2]{-1, -1};
  std::unique_lock spawning{SpawnMutex()};
  if (!CloseOnExecPipe(lifetime)) return fail("pipe", errno);
  if (!CloseOnExecPipe(errors)) {
    const int code = errno;
    ::close(lifetime[0]);
    ::close(lifetime[1]);
    return fail("pipe", code);
  }
  if (output != SpawnOutput::kInherit && !CloseOnExecPipe(child_output)) {
    const int code = errno;
    for (const int fd : {lifetime[0], lifetime[1], errors[0], errors[1]})
      ::close(fd);
    return fail("pipe", code);
  }
#if defined(__linux__) && defined(F_SETPIPE_SZ)
  // Best effort: the default 64 KiB still never blocks a child that writes
  // less than that between two of the drain thread's reads.
  if (output == SpawnOutput::kPipe)
    ::fcntl(child_output[1], F_SETPIPE_SZ, kChildOutputPipeBytes);
#endif
  const pid_t pid = ::fork();
  if (pid < 0) {
    const int code = errno;
    for (const int fd : {lifetime[0], lifetime[1], errors[0], errors[1],
                         child_output[0], child_output[1]})
      if (fd >= 0) ::close(fd);
    return fail(kForkStep, code);
  }
  if (pid > 0) {
    ::close(lifetime[0]);
    ::close(errors[1]);
    if (child_output[1] >= 0) ::close(child_output[1]);
    // Both sides establish the group. The child's own call is the one that
    // counts: this returns only after the child's exec or death, so nothing
    // signals the group before it exists. This one may let a child whose call
    // is refused find itself its group's leader (EnterOwnProcessGroup); its
    // result goes with any refusal the child reports, since whether it races
    // the child's call into that refusal is not known (TODO.md INC-5).
    const int launcher_group = ::setpgid(pid, pid) == 0 ? 0 : errno;
    ProcessLifetimes().emplace(pid, lifetime[1]);
    spawning.unlock();
    const std::optional<ChildReport> report = ReadChildReports(
        errors[0], args.front(), pid, launcher_group, std::cerr);
    ::close(errors[0]);
    if (!report) {
      if (reader != nullptr) *reader = child_output[0];
      return pid;
    }
    const ChildReport failure = *report;
    if (child_output[0] >= 0) ::close(child_output[0]);
    while (::waitpid(pid, nullptr, 0) < 0 && errno == EINTR) {
    }
    FinishProcessGroup(pid);
    const pid_t failed =
        fail(ChildStepName(failure.step, args.front()), failure.code);
    if (failure.step == ChildStep::kProcessGroup)
      error +=
          " (" + DescribeProcessGroupRefusal(failure, launcher_group) + ")";
    return failed;
  }
  // The child: only async-signal-safe calls from here to the exec.
  ChildReport own_group;
  if (!EnterOwnProcessGroup(own_group)) {
    own_group.fatal = true;
    WriteChildReport(errors[1], own_group);
    ::_exit(127);
  }
  if (own_group.code != 0) WriteChildReport(errors[1], own_group);
#ifdef __linux__
  if (::prctl(PR_SET_PDEATHSIG, SIGKILL) != 0)
    ReportChildFailure(errors[1], ChildStep::kDeathSignal);
#endif
  // The launcher died first, so nothing reads a report.
  if (::getppid() != parent) ::_exit(127);
  DefaultSignals();
  const pid_t group = ::getpid();
  const pid_t guardian = ::fork();
  if (guardian < 0) ReportChildFailure(errors[1], ChildStep::kGuardian);
  if (guardian == 0) {
    // Graceful group signals belong to the node; the guardian waits for EOF.
    // Ignored before the launcher can see this spawn finish and signal the
    // group: it waits for every copy of the error pipe's writer to close.
    IgnoreSignal(SIGINT);
    IgnoreSignal(SIGTERM);
    IgnoreSignal(SIGHUP);
    // Unlike the node it never execs, so any other descriptor of the
    // launcher's process, close-on-exec or not, would stay open for as long
    // as the node runs: another thread's registry lock would stay locked.
    // Close them before releasing errors[1] so EOF on errors[0] strictly
    // guarantees the guardian holds only lifetime[0] when SpawnProcess returns.
    CloseDescriptorsExcept(lifetime[0], errors[1]);
    ::close(errors[1]);
    char unused;
    for (;;) {
      const ssize_t got = ::read(lifetime[0], &unused, 1);
      if (got == 0 || (got < 0 && errno != EINTR)) break;
    }
    SignalProcessGroup(group, SIGKILL);
    ::_exit(0);
  }
  ::close(lifetime[0]);
  // After the guardian's fork, so the guardian's mask stays empty. Nothing
  // the launcher sends reaches the group before the exec (this returns to it
  // only then), so every stop it sends the member meets the mask.
  ::sigprocmask(SIG_BLOCK, &held, nullptr);
  // dup2 clears close-on-exec on the copies; the pipe's own descriptors close
  // at the exec. The writer stays blocking: see ChildOutput for why.
  if (output != SpawnOutput::kInherit) {
    if (::dup2(child_output[1], STDOUT_FILENO) < 0 ||
        (output == SpawnOutput::kPipe &&
         ::dup2(child_output[1], STDERR_FILENO) < 0))
      ReportChildFailure(errors[1], ChildStep::kOutput);
  }
  ::execv(c_args[0], c_args.data());
  ReportChildFailure(errors[1], ChildStep::kExec);
}

std::string SignalText(int signal) {
  struct Named {
    int signal;
    const char* name;
  };
  static constexpr Named kNames[] = {
      {SIGHUP, "SIGHUP"},   {SIGINT, "SIGINT"},   {SIGQUIT, "SIGQUIT"},
      {SIGILL, "SIGILL"},   {SIGTRAP, "SIGTRAP"}, {SIGABRT, "SIGABRT"},
      {SIGBUS, "SIGBUS"},   {SIGFPE, "SIGFPE"},   {SIGKILL, "SIGKILL"},
      {SIGUSR1, "SIGUSR1"}, {SIGSEGV, "SIGSEGV"}, {SIGUSR2, "SIGUSR2"},
      {SIGPIPE, "SIGPIPE"}, {SIGALRM, "SIGALRM"}, {SIGTERM, "SIGTERM"},
      {SIGXCPU, "SIGXCPU"}, {SIGXFSZ, "SIGXFSZ"}, {SIGSYS, "SIGSYS"},
  };
  std::string text = std::to_string(signal);
  for (const auto& named : kNames) {
    if (named.signal == signal) return text + " " + named.name;
  }
  return text;
}

std::string ExitReason(int status) {
  if (WIFSIGNALED(status)) return "signal " + SignalText(WTERMSIG(status));
  return "exit code " +
         std::to_string(WIFEXITED(status) ? WEXITSTATUS(status) : -1);
}

pid_t WaitProcess(pid_t pid, int* status, bool no_hang) {
  return ::waitpid(pid, status, no_hang ? WNOHANG : 0);
}

bool ProcessExitedNormally(int status) noexcept { return WIFEXITED(status); }

int ProcessExitCode(int status) noexcept { return WEXITSTATUS(status); }

bool ProcessSignaled(int status) noexcept { return WIFSIGNALED(status); }

int ProcessTermSignal(int status) noexcept { return WTERMSIG(status); }

SupervisionWakeup::SupervisionWakeup() {
  {
    const std::lock_guard lock{SpawnMutex()};
    if (read_end_.load() < 0) {
      int fds[2];
      if (CloseOnExecPipe(fds)) {
        for (const int fd : fds)
          ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL) | O_NONBLOCK);
        read_end_.store(fds[0]);
        write_end_.store(fds[1]);
      }
    }
  }
  if (read_end_.load() < 0) return;  // Wait() then sleeps, as a poll would.
  struct sigaction action {};
  action.sa_handler = &SupervisionWakeup::OnSignal;
  sigemptyset(&action.sa_mask);
  action.sa_flags = SA_RESTART | SA_NOCLDSTOP;
  installed_ = ::sigaction(SIGCHLD, &action, &previous_) == 0;
}

SupervisionWakeup::~SupervisionWakeup() {
  if (installed_) ::sigaction(SIGCHLD, &previous_, nullptr);
}

bool SupervisionWakeup::Wait(std::chrono::nanoseconds timeout) const {
  using std::chrono::milliseconds;
  using std::chrono::nanoseconds;
  if (!installed_) {
    std::this_thread::sleep_for(
        std::clamp(timeout, nanoseconds::zero(), nanoseconds{kUnwokenWait}));
    return false;
  }
  int wait_ms = -1;  // Until woken.
  if (timeout != nanoseconds::max()) {
    const auto rounded =
        std::chrono::ceil<milliseconds>(std::max(timeout, nanoseconds::zero()))
            .count();
    wait_ms = static_cast<int>(
        std::min<int64_t>(rounded, std::numeric_limits<int>::max()));
  }
  ::pollfd ready{read_end_.load(), POLLIN, 0};
  // A signal that interrupts the poll (EINTR) is one of the wakes, or
  // another signal: either way the caller's next pass looks.
  bool woken = ::poll(&ready, 1, wait_ms) > 0;
  char drained[64];
  while (::read(ready.fd, drained, sizeof drained) > 0) woken = true;
  return woken;
}

void SupervisionWakeup::Wake() {
  const int fd = write_end_.load();
  if (fd < 0) return;
  const int saved = errno;
  const char byte = 0;
  // A full pipe (EAGAIN) already holds a wake.
  [[maybe_unused]] const ssize_t wrote = ::write(fd, &byte, 1);
  errno = saved;
}

void SupervisionWakeup::OnSignal(int /*signal*/) { Wake(); }

}  // namespace talos::launcher
