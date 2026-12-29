#include "talOS/process/process.h"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
// clang-format off
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
// clang-format on
#else
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>

#include "talOS/memory/residency.h"
#include "talOS/process/stop_drain_hook.h"

#if defined(__APPLE__)
#include <dlfcn.h>
#include <mach-o/loader.h>
#include <mach/mach.h>
#include <mach/mach_error.h>
#include <mach/mach_time.h>
#include <mach/thread_policy.h>
#include <pthread/qos.h>
#elif !defined(_WIN32)
#include <sched.h>
#include <sys/syscall.h>
#endif

namespace talos::process {

std::atomic<bool> stop_requested{false};

void (*detail::after_stop_drain_read)() noexcept = nullptr;

namespace {

#if defined(_WIN32)

bool EnsureWinsock() noexcept {
  static const bool initialized = [] {
    WSADATA data{};
    return ::WSAStartup(MAKEWORD(2, 2), &data) == 0;
  }();
  return initialized;
}

SOCKET ToSocket(int fd) noexcept {
  return static_cast<SOCKET>(static_cast<std::uintptr_t>(fd));
}

// Connected loopback UDP socketpair write end (-1 until created).
std::atomic<int> stop_write_fd{-1};
static_assert(std::atomic<int>::is_always_lock_free);

// Manual-reset named Win32 Event ("Local\talos_stop_<pid>") opened by
// InstallStopHandlers(), signaled by the launcher or RequestStop().
std::atomic<void*> stop_event_handle{nullptr};

void WriteStopByte() noexcept {
  const int fd = stop_write_fd.load(std::memory_order_seq_cst);
  if (fd >= 0) {
    const char byte = 1;
    (void)::send(ToSocket(fd), &byte, 1, 0);
  }
  if (void* ev = stop_event_handle.load(std::memory_order_acquire);
      ev != nullptr) {
    ::SetEvent(static_cast<HANDLE>(ev));
  }
}

int CreateStopPipe() noexcept {
  if (!EnsureWinsock()) return -1;
  const SOCKET reader = ::WSASocketW(AF_INET, SOCK_DGRAM, IPPROTO_UDP, nullptr,
                                     0, WSA_FLAG_NO_HANDLE_INHERIT);
  if (reader == INVALID_SOCKET) return -1;
  const SOCKET writer = ::WSASocketW(AF_INET, SOCK_DGRAM, IPPROTO_UDP, nullptr,
                                     0, WSA_FLAG_NO_HANDLE_INHERIT);
  if (writer == INVALID_SOCKET) {
    ::closesocket(reader);
    return -1;
  }

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = ::htonl(INADDR_LOOPBACK);
  addr.sin_port = 0;
  sockaddr_in bound{};
  int bound_len = sizeof(bound);
  u_long non_blocking = 1;
  const bool ok = ::bind(reader, reinterpret_cast<const sockaddr*>(&addr),
                         sizeof(addr)) == 0 &&
                  ::getsockname(reader, reinterpret_cast<sockaddr*>(&bound),
                                &bound_len) == 0 &&
                  ::connect(writer, reinterpret_cast<const sockaddr*>(&bound),
                            sizeof(bound)) == 0 &&
                  ::ioctlsocket(reader, FIONBIO, &non_blocking) == 0 &&
                  ::ioctlsocket(writer, FIONBIO, &non_blocking) == 0;
  if (!ok) {
    ::closesocket(reader);
    ::closesocket(writer);
    return -1;
  }
  stop_write_fd.store(static_cast<int>(writer), std::memory_order_seq_cst);
  if (stop_requested.load(std::memory_order_seq_cst)) WriteStopByte();
  return static_cast<int>(reader);
}

BOOL WINAPI ConsoleCtrlHandler(DWORD ctrl_type) noexcept {
  switch (ctrl_type) {
    case CTRL_C_EVENT:
    case CTRL_BREAK_EVENT:
    case CTRL_CLOSE_EVENT:
    case CTRL_SHUTDOWN_EVENT:
      RequestStop(SIGINT);
      return TRUE;
    default:
      return FALSE;
  }
}

void CALLBACK OnNamedStopEvent(PVOID /*param*/,
                               BOOLEAN /*timer_or_wait_fired*/) noexcept {
  RequestStop(SIGTERM);
}

void EnsureNamedStopEvent() noexcept {
  static const bool initialized = [] {
    const std::string name = StopEventName(::GetCurrentProcessId());
    HANDLE ev = ::CreateEventA(nullptr, TRUE, FALSE, name.c_str());
    if (ev == nullptr) return false;
    stop_event_handle.store(ev, std::memory_order_release);
    // Match POSIX hold_stop: if the launcher already signaled the event before
    // this process reached InstallStopHandlers(), honor it immediately.
    if (::WaitForSingleObject(ev, 0) == WAIT_OBJECT_0) {
      RequestStop(SIGTERM);
    }
    HANDLE wait_handle = nullptr;
    (void)::RegisterWaitForSingleObject(&wait_handle, ev, &OnNamedStopEvent,
                                        nullptr, INFINITE, WT_EXECUTEONLYONCE);
    return true;
  }();
  (void)initialized;
}

#else

// The stop pipe's write end, which the signal handler reads; -1 until the
// pipe exists.
std::atomic<int> stop_write_fd{-1};
static_assert(std::atomic<int>::is_always_lock_free);

// Async-signal-safe: one write(2), errno kept. EAGAIN means the pipe is full,
// and so already readable. seq_cst pairs with CreateStopPipe()'s store to
// stop_write_fd and RequestStop()'s exchange on stop_requested so StoreLoad
// reordering cannot leave stop_requested true with an empty pipe.
void WriteStopByte() noexcept {
  const int fd = stop_write_fd.load(std::memory_order_seq_cst);
  if (fd < 0) return;
  const int saved_errno = errno;
  const char byte = 1;
  while (::write(fd, &byte, 1) < 0 && errno == EINTR) {
  }
  errno = saved_errno;
}

// Both ends non-blocking and close-on-exec. macOS has no pipe2(), so there a
// fork-and-exec on another thread between pipe() and fcntl() (a Python
// node's interpreter may already run threads) can leave a child holding an
// end. Harmless: the child never reads it, and a write end it holds only
// keeps the pipe open, which it always is.
int CreateStopPipe() noexcept {
  int fds[2] = {-1, -1};
#if defined(__linux__)
  if (::pipe2(fds, O_NONBLOCK | O_CLOEXEC) != 0) return -1;
#else
  if (::pipe(fds) != 0) return -1;
  for (const int fd : fds) {
    const int status = ::fcntl(fd, F_GETFL);
    if (::fcntl(fd, F_SETFD, FD_CLOEXEC) == -1 || status == -1 ||
        ::fcntl(fd, F_SETFL, status | O_NONBLOCK) == -1) {
      ::close(fds[0]);
      ::close(fds[1]);
      return -1;
    }
  }
#endif
  stop_write_fd.store(fds[1], std::memory_order_seq_cst);
  // A stop requested before the pipe existed set only the flag.
  if (stop_requested.load(std::memory_order_seq_cst)) WriteStopByte();
  return fds[0];
}

#endif

// The refusals so far, as kStep* bits and as one line. Fixed storage: this
// runs where an allocation failure must not turn into an exception.
class Problems {
 public:
  void add(std::uint8_t step_bit, const char* step, const char* reason) {
    refused_ = static_cast<std::uint8_t>(refused_ | step_bit);
    if (used_ >= sizeof text_) return;
    const int written =
        std::snprintf(text_ + used_, sizeof text_ - used_, "%s%s (%s)",
                      used_ == 0 ? "" : "; ", step, reason);
    if (written > 0) {
      used_ = std::min(sizeof text_, used_ + static_cast<std::size_t>(written));
    }
  }
  bool empty() const { return refused_ == 0; }
  const char* text() const { return text_; }
  std::uint8_t refused() const { return refused_; }

 private:
  std::uint8_t refused_ = 0;
  char text_[256]{};
  std::size_t used_ = 0;
};

#if !defined(_WIN32)
// How much of the loop thread's stack below ConfigureRealtime's frame is
// prefaulted and locked, so a deeper update() than construction reached does
// not fault. Less when the thread's stack has less room (kStackSpare kept).
constexpr std::size_t kStackResidentBytes = std::size_t{256} * 1024;
constexpr std::size_t kStackSpare = std::size_t{64} * 1024;

// The calling thread's stack, [low, high).
bool StackBounds(char*& low, char*& high) {
#if defined(__APPLE__)
  high = static_cast<char*>(::pthread_get_stackaddr_np(::pthread_self()));
  low = high - ::pthread_get_stacksize_np(::pthread_self());
  return true;
#else
  pthread_attr_t attributes{};
  if (::pthread_getattr_np(::pthread_self(), &attributes) != 0) return false;
  void* address = nullptr;
  std::size_t size = 0;
  const int result = ::pthread_attr_getstack(&attributes, &address, &size);
  ::pthread_attr_destroy(&attributes);
  if (result != 0) return false;
  low = static_cast<char*>(address);
  high = low + size;
  return true;
#endif
}

// Prefaults the next kStackResidentBytes of the calling thread's stack by
// writing a frame that size, then locks from there to the stack's top (the
// frames in use, the environment above main's on the main thread).
[[gnu::noinline]] void LockStack(Problems& problems) {
  char* low = nullptr;
  char* high = nullptr;
  if (!StackBounds(low, high)) {
    problems.add(kStepStackLock, "stack lock", "stack bounds unknown");
    return;
  }
  char* const here = static_cast<char*>(__builtin_frame_address(0));
  if (here <= low || here > high ||
      static_cast<std::size_t>(here - low) <= kStackSpare) {
    problems.add(kStepStackLock, "stack lock", "no stack to spare");
    return;
  }
  const std::size_t bytes = std::min(
      kStackResidentBytes, static_cast<std::size_t>(here - low) - kStackSpare);
  auto* window = static_cast<volatile char*>(__builtin_alloca(bytes));
  const auto page = static_cast<std::size_t>(::sysconf(_SC_PAGESIZE));
  for (std::size_t offset = 0; offset < bytes; offset += page) {
    window[offset] = 0;
  }
  window[bytes - 1] = 0;
  char* const start = const_cast<char*>(window) -
                      reinterpret_cast<std::uintptr_t>(window) % page;
  if (::mlock(start, static_cast<std::size_t>(high - start)) != 0) {
    problems.add(kStepStackLock, "stack mlock", std::strerror(errno));
  }
}

#if defined(__APPLE__)

// Prefaults the __TEXT segment of the image holding this code: the node
// binary for a C++ node, libtalos_node.so for a Python one, so the event
// loop, RTMS and devices code the loop runs does not fault on its first
// call. Read, not locked: macOS refuses mlock of executable pages (EPERM),
// even unprivileged within the wired limit. System libraries and the Python
// interpreter are left as they are.
// Not address-sanitized: a page's first byte may fall in the redzone ASan
// pads a global in __TEXT,__cstring with, which ASan would report although
// the page is mapped and the read is meant. Not inlined, so the exemption
// cannot be folded into an instrumented caller.
[[gnu::noinline]] __attribute__((no_sanitize("address"))) void PrefaultText(
    Problems& problems) {
  Dl_info info{};
  if (::dladdr(reinterpret_cast<const void*>(&ConfigureRealtime), &info) == 0 ||
      info.dli_fbase == nullptr) {
    problems.add(kStepTextPrefault, "text prefault", "image unknown");
    return;
  }
  const auto* header = static_cast<const mach_header_64*>(info.dli_fbase);
  const auto* command = reinterpret_cast<const load_command*>(header + 1);
  for (std::uint32_t i = 0; i < header->ncmds; ++i) {
    if (command->cmd == LC_SEGMENT_64) {
      const auto* segment =
          reinterpret_cast<const segment_command_64*>(command);
      if (std::strncmp(segment->segname, SEG_TEXT, sizeof segment->segname) ==
          0) {
        // __TEXT starts at the image header, at file offset 0.
        const auto* text = static_cast<const volatile char*>(info.dli_fbase);
        const auto page = static_cast<std::size_t>(::sysconf(_SC_PAGESIZE));
        for (std::uint64_t offset = 0; offset < segment->vmsize;
             offset += page) {
          (void)text[offset];
        }
        return;
      }
    }
    command = reinterpret_cast<const load_command*>(
        reinterpret_cast<const char*>(command) + command->cmdsize);
  }
  problems.add(kStepTextPrefault, "text prefault", "no __TEXT segment");
}

#endif

#endif  // !defined(_WIN32) (LockStack / StackBounds)

// What ConfigureRealtime keeps resident. Linux: mlockall(MCL_CURRENT |
// MCL_FUTURE), which prefaults and locks every mapping, present and future.
// macOS implements mlockall as a stub that always fails with ENOSYS, so it
// works range by range instead, starting with the image's text (prefaulted
// only). Both then prefault and lock every shared-memory ring, now and as
// mapped later, and the loop thread's stack: redundant on Linux after
// mlockall, except that a ring mapped later is prefaulted for writing too,
// and that when mlockall is refused (past RLIMIT_MEMLOCK) the rings and
// stack are still locked one by one within the limit.
void LockMemory(Problems& problems) {
#if defined(_WIN32)
  const memory::Residency rings = memory::KeepMappingsResident();
  if (rings.failed != 0) {
    char reason[96];
    std::snprintf(reason, sizeof reason, "%zu of %zu: %s", rings.failed,
                  rings.ranges, std::strerror(rings.first_error));
    problems.add(kStepRingLock, "ring lock", reason);
  }
#else
#if defined(__APPLE__)
  PrefaultText(problems);
#else
  if (::mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    problems.add(kStepMlockall, "mlockall", std::strerror(errno));
  }
#endif
  const memory::Residency rings = memory::KeepMappingsResident();
  if (rings.failed != 0) {
    char reason[96];
    std::snprintf(reason, sizeof reason, "%zu of %zu: %s", rings.failed,
                  rings.ranges, std::strerror(rings.first_error));
    problems.add(kStepRingLock, "ring mlock", reason);
  }
  LockStack(problems);
#endif
}

// XNU's admissible THREAD_TIME_CONSTRAINT_POLICY computation quantum bounds
// [50 us, 50 ms] (osfmk/kern/thread_policy.c).
constexpr std::chrono::nanoseconds kMinRtQuantum{std::chrono::microseconds{50}};
constexpr std::chrono::nanoseconds kMaxRtQuantum{std::chrono::milliseconds{50}};

#if defined(_WIN32)

void SetThreadPolicy(const LoopPolicy& loop, Problems& problems) {
  const int priority = loop.time_constraint ? THREAD_PRIORITY_TIME_CRITICAL
                                            : THREAD_PRIORITY_HIGHEST;
  if (::SetThreadPriority(::GetCurrentThread(), priority) == 0) {
    problems.add(kStepPolicy, "SetThreadPriority", "refused");
  }
}

void SetBackground(Problems& problems) {
  if (::SetThreadPriority(::GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL) ==
      0) {
    problems.add(kStepPolicy, "SetThreadPriority", "refused");
  }
}

#elif defined(__APPLE__)

void SetThreadPolicy(const LoopPolicy& loop, Problems& problems) {
  if (!loop.time_constraint) {
    // Timeshare, so below every time-constraint loop and above helper
    // threads (QOS_CLASS_UTILITY).
    const int result =
        ::pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    if (result != 0) {
      problems.add(kStepPolicy, "QOS_CLASS_USER_INTERACTIVE",
                   std::strerror(result));
    }
    return;
  }
  mach_timebase_info_data_t timebase{};
  if (::mach_timebase_info(&timebase) != KERN_SUCCESS || timebase.numer == 0) {
    problems.add(kStepPolicy, "time constraint", "no mach timebase");
    return;
  }
  const auto to_abs = [&](std::chrono::nanoseconds duration) {
    const __int128 scaled = static_cast<__int128>(duration.count()) *
                            timebase.denom / timebase.numer;
    return static_cast<std::uint32_t>(std::clamp<__int128>(
        scaled, 0, std::numeric_limits<std::uint32_t>::max()));
  };
  thread_time_constraint_policy_data_t policy{};
  policy.period = to_abs(loop.period);
  policy.computation = std::clamp(to_abs(loop.computation),
                                  to_abs(kMinRtQuantum), to_abs(kMaxRtQuantum));
  policy.constraint = std::max(to_abs(loop.constraint), policy.computation);
  policy.period = std::max(policy.period, policy.constraint);
  policy.preemptible = TRUE;
  const kern_return_t result = ::thread_policy_set(
      ::pthread_mach_thread_np(::pthread_self()), THREAD_TIME_CONSTRAINT_POLICY,
      reinterpret_cast<thread_policy_t>(&policy),
      THREAD_TIME_CONSTRAINT_POLICY_COUNT);
  if (result != KERN_SUCCESS) {
    problems.add(kStepPolicy, "time constraint", ::mach_error_string(result));
  }
}

#elif defined(__linux__)

void SetThreadPolicy(const LoopPolicy& loop, Problems& problems) {
  const int low = ::sched_get_priority_min(SCHED_FIFO);
  const int high = ::sched_get_priority_max(SCHED_FIFO);
  sched_param param{};
  param.sched_priority = std::clamp(loop.fifo_priority, low, high);
  // SCHED_RESET_ON_FORK: a child process forked from, or a thread created by,
  // this loop thread starts at SCHED_OTHER instead of inheriting SCHED_FIFO.
  if (::sched_setscheduler(0, SCHED_FIFO | SCHED_RESET_ON_FORK, &param) != 0) {
    problems.add(kStepPolicy, "SCHED_FIFO", std::strerror(errno));
  }
}

#else

void SetThreadPolicy(const LoopPolicy& loop, Problems& problems) {
  const int low = ::sched_get_priority_min(SCHED_FIFO);
  const int high = ::sched_get_priority_max(SCHED_FIFO);
  sched_param param{};
  param.sched_priority = std::clamp(loop.fifo_priority, low, high);
  const int result =
      ::pthread_setschedparam(::pthread_self(), SCHED_FIFO, &param);
  if (result != 0) {
    problems.add(kStepPolicy, "SCHED_FIFO", std::strerror(result));
  }
}

#endif

#if !defined(_WIN32)
#if defined(__APPLE__)

// Precedence delta applied when a thread that previously ran under
// THREAD_TIME_CONSTRAINT_POLICY drops back to THREAD_STANDARD_POLICY: XNU
// permanently opts such a thread out of POSIX QoS
// (pthread_set_qos_class_self_np returns EPERM), so lowering Mach precedence
// puts it below default timeshare priority.
constexpr integer_t kBackgroundPrecedence = -16;

bool HasTimeConstraint() noexcept {
  thread_time_constraint_policy_data_t policy{};
  mach_msg_type_number_t count = THREAD_TIME_CONSTRAINT_POLICY_COUNT;
  boolean_t get_default = FALSE;
  const kern_return_t result = ::thread_policy_get(
      ::pthread_mach_thread_np(::pthread_self()), THREAD_TIME_CONSTRAINT_POLICY,
      reinterpret_cast<thread_policy_t>(&policy), &count, &get_default);
  return result == KERN_SUCCESS && get_default == FALSE;
}

bool HasBackgroundPrecedence() noexcept {
  thread_precedence_policy_data_t policy{};
  mach_msg_type_number_t count = THREAD_PRECEDENCE_POLICY_COUNT;
  boolean_t get_default = FALSE;
  const kern_return_t result = ::thread_policy_get(
      ::pthread_mach_thread_np(::pthread_self()), THREAD_PRECEDENCE_POLICY,
      reinterpret_cast<thread_policy_t>(&policy), &count, &get_default);
  return result == KERN_SUCCESS && get_default == FALSE &&
         policy.importance < 0;
}

void SetBackground(Problems& problems) {
  // The kernel refuses a QoS for a thread under an explicit Mach policy, so
  // drop any time-constraint policy before setting QOS_CLASS_UTILITY.
  const bool was_rt = HasTimeConstraint();
  if (was_rt) {
    thread_standard_policy_data_t standard{};
    const kern_return_t dropped = ::thread_policy_set(
        ::pthread_mach_thread_np(::pthread_self()), THREAD_STANDARD_POLICY,
        reinterpret_cast<thread_policy_t>(&standard),
        THREAD_STANDARD_POLICY_COUNT);
    if (dropped != KERN_SUCCESS) {
      problems.add(kStepPolicy, "standard policy",
                   ::mach_error_string(dropped));
    }
  }
  const int result = ::pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
  if (result != 0) {
    if ((was_rt || HasBackgroundPrecedence()) && result == EPERM) {
      // Once a thread has held THREAD_TIME_CONSTRAINT_POLICY, XNU permanently
      // opts it out of POSIX QoS even after THREAD_STANDARD_POLICY; lower its
      // Mach precedence instead so it runs below default timeshare priority.
      thread_precedence_policy_data_t precedence{};
      precedence.importance = kBackgroundPrecedence;
      const kern_return_t lowered = ::thread_policy_set(
          ::pthread_mach_thread_np(::pthread_self()), THREAD_PRECEDENCE_POLICY,
          reinterpret_cast<thread_policy_t>(&precedence),
          THREAD_PRECEDENCE_POLICY_COUNT);
      if (lowered != KERN_SUCCESS) {
        problems.add(kStepPolicy, "precedence policy",
                     ::mach_error_string(lowered));
      }
    } else {
      problems.add(kStepPolicy, "QOS_CLASS_UTILITY", std::strerror(result));
    }
  }
}

#else

bool IsRealtimePolicy(int policy) {
#if defined(__linux__)
  policy &= ~SCHED_RESET_ON_FORK;
#endif
  return policy == SCHED_FIFO || policy == SCHED_RR;
}

void SetBackground(Problems& problems) {
#if defined(__linux__)
  // Query and update the kernel directly: glibc's pthread_getschedparam caches
  // the policy in the thread descriptor across pthread_create even after
  // SCHED_RESET_ON_FORK resets the child in the kernel.
  const int policy = ::sched_getscheduler(0);
  if (policy >= 0 && IsRealtimePolicy(policy)) {
    sched_param param{};
    if (::sched_setscheduler(0, SCHED_OTHER, &param) != 0) {
      problems.add(kStepPolicy, "SCHED_OTHER", std::strerror(errno));
    }
  }
#else
  int policy = SCHED_OTHER;
  sched_param param{};
  if (::pthread_getschedparam(::pthread_self(), &policy, &param) == 0 &&
      IsRealtimePolicy(policy)) {
    param = sched_param{};
    const int result =
        ::pthread_setschedparam(::pthread_self(), SCHED_OTHER, &param);
    if (result != 0)
      problems.add(kStepPolicy, "SCHED_OTHER", std::strerror(result));
  }
#endif
  // Linux keeps a nice value per thread; PRIO_PROCESS with a thread id sets
  // only that thread's. Never lowered: that would need privilege.
  const auto tid = static_cast<id_t>(::syscall(SYS_gettid));
  errno = 0;
  const int nice = ::getpriority(PRIO_PROCESS, tid);
  if (errno == 0 && nice >= kBackgroundNice) return;
  if (::setpriority(PRIO_PROCESS, tid, kBackgroundNice) != 0) {
    problems.add(kStepPolicy, "nice", std::strerror(errno));
  }
}

#endif
#endif  // !defined(_WIN32)

}  // namespace

bool RealtimeRequested(bool simulation) noexcept {
  const char* setting = std::getenv("TALOS_REALTIME");
  if (setting != nullptr && std::strcmp(setting, "0") == 0) return false;
  if (setting != nullptr && std::strcmp(setting, "1") == 0) return true;
  return !simulation;
}

void RequestStop(int /*signal*/) noexcept {
  // Only the first request since the flag was clear writes, so repeated
  // signals cannot fill the pipe.
  if (stop_requested.exchange(true, std::memory_order_seq_cst)) return;
  WriteStopByte();
}

int StopFd() noexcept {
  static const int read_fd = CreateStopPipe();
  return read_fd;
}

bool ConsumeStopWake() noexcept {
  if (stop_requested.load()) return true;
  const int fd = StopFd();
  if (fd >= 0) {
    char stale[64];
    for (;;) {
#if defined(_WIN32)
      const int got = ::recv(ToSocket(fd), stale, sizeof stale, 0);
      if (got > 0) {
        if (detail::after_stop_drain_read != nullptr) {
          detail::after_stop_drain_read();
        }
        continue;
      }
      break;
#else
      const ssize_t got = ::read(fd, stale, sizeof stale);
      if (got > 0) {
        if (detail::after_stop_drain_read != nullptr) {
          detail::after_stop_drain_read();
        }
        continue;
      }
      if (got < 0 && errno == EINTR) continue;
      break;
#endif
    }
  }
#if defined(_WIN32)
  if (void* ev = stop_event_handle.load(std::memory_order_acquire);
      ev != nullptr && !stop_requested.load()) {
    ::ResetEvent(static_cast<HANDLE>(ev));
  }
#endif
  // A byte read above whose stop was requested after the first load: its
  // flag store came before its write, so this load sees it. Put a wake byte
  // back so StopFd() stays readable for every other watcher.
  if (stop_requested.load()) {
    WriteStopByte();
    return true;
  }
  return false;
}

void InstallStopHandlers() {
  StopFd();
#if defined(_WIN32)
  EnsureNamedStopEvent();
  static const bool ctrl_installed =
      ::SetConsoleCtrlHandler(&ConsoleCtrlHandler, TRUE) != 0;
  (void)ctrl_installed;
#else
  struct sigaction action {};
  action.sa_handler = RequestStop;
  sigemptyset(&action.sa_mask);
  action.sa_flags = SA_RESTART;
  sigaction(SIGINT, &action, nullptr);
  sigaction(SIGTERM, &action, nullptr);
  // After the handlers: a stop held since the exec is delivered by this call
  // and must meet RequestStop, not the default action.
  sigset_t held;
  sigemptyset(&held);
  for (const int signal : kHeldStopSignals) sigaddset(&held, signal);
  ::pthread_sigmask(SIG_UNBLOCK, &held, nullptr);
#endif
}

LoopPolicy PolicyFor(const RealtimeOptions& options) noexcept {
  LoopPolicy policy;
  if (options.tier == LoopTier::kBridge) {
    policy.fifo_priority = kBridgeFifoPriority;
  } else if (options.tier == LoopTier::kControl) {
    policy.fifo_priority = kControlFifoPriority;
  } else {
    policy.fifo_priority = kObserverFifoPriority;
    return policy;
  }
  // Up to half the period of work, which must finish within the period,
  // clamped to XNU's admissible RT quantum bounds [50 us, 50 ms] while keeping
  // computation <= constraint <= period.
  policy.time_constraint = true;
  const std::chrono::nanoseconds requested_period =
      options.period.count() > 0
          ? options.period
          : std::chrono::nanoseconds{std::chrono::milliseconds{1}};
  policy.period = std::max(requested_period, kMinRtQuantum);
  policy.computation =
      std::clamp(policy.period / 2, kMinRtQuantum, kMaxRtQuantum);
  policy.constraint = std::max(policy.period, policy.computation);
  return policy;
}

RealtimeOutcome ConfigureRealtime(const RealtimeOptions& options) noexcept {
  RealtimeOutcome outcome{.tier = options.tier};
  const char* setting = std::getenv("TALOS_REALTIME");
  if (setting != nullptr && std::strcmp(setting, "0") == 0) return outcome;

  outcome.requested = true;
  Problems problems;
  LockMemory(problems);
  SetThreadPolicy(PolicyFor(options), problems);
  outcome.refused = problems.refused();
  if (problems.empty()) return outcome;
  // Tests and docs look for this prefix (the bench simulation's support.py,
  // BRINGUP.md).
  std::fprintf(stderr,
               "talos: realtime scheduling incomplete (%s tier, grant %s): "
               "%s\n",
               TierName(options.tier), GrantName(outcome.grant()),
               problems.text());
  return outcome;
}

bool ConfigureBackgroundThread() noexcept {
  Problems problems;
  SetBackground(problems);
  if (problems.empty()) return true;
  std::fprintf(stderr, "talos: background scheduling incomplete: %s\n",
               problems.text());
  return false;
}

bool ThreadIsBackground() noexcept {
#if defined(_WIN32)
  const int priority = ::GetThreadPriority(::GetCurrentThread());
  return priority != THREAD_PRIORITY_ERROR_RETURN &&
         priority <= THREAD_PRIORITY_BELOW_NORMAL;
#elif defined(__APPLE__)
  if (HasTimeConstraint()) return false;
  const qos_class_t qos = ::qos_class_self();
  if (qos != QOS_CLASS_UNSPECIFIED && qos <= QOS_CLASS_UTILITY) return true;
  return HasBackgroundPrecedence();
#elif defined(__linux__)
  const int policy = ::sched_getscheduler(0);
  if (policy < 0 || IsRealtimePolicy(policy)) {
    return false;
  }
  errno = 0;
  const int nice =
      ::getpriority(PRIO_PROCESS, static_cast<id_t>(::syscall(SYS_gettid)));
  return errno == 0 && nice >= kBackgroundNice;
#else
  int policy = SCHED_OTHER;
  sched_param param{};
  if (::pthread_getschedparam(::pthread_self(), &policy, &param) != 0 ||
      IsRealtimePolicy(policy)) {
    return false;
  }
  errno = 0;
  const int nice =
      ::getpriority(PRIO_PROCESS, static_cast<id_t>(::syscall(SYS_gettid)));
  return errno == 0 && nice >= kBackgroundNice;
#endif
}

}  // namespace talos::process
