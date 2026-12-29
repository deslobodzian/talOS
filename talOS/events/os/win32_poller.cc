#include "talOS/events/os/win32_poller.h"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
// clang-format off
#include <winsock2.h>
#include <windows.h>
// clang-format on

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace talos::event {

namespace {

constexpr std::int64_t kNsPerS = 1'000'000'000LL;
constexpr std::int64_t kNsPer100Ns = 100LL;
// CREATE_WAITABLE_TIMER_MANUAL_RESET (0x1) |
// CREATE_WAITABLE_TIMER_HIGH_RESOLUTION (0x2), available on Windows 10 1803+.
constexpr DWORD kHighResManualResetTimerFlags = 0x00000003U;

bool EnsureWinsock() noexcept {
  static const bool initialized = [] {
    WSADATA data{};
    return ::WSAStartup(MAKEWORD(2, 2), &data) == 0;
  }();
  return initialized;
}

std::int64_t QueryQpcFrequencyHz() {
  static const std::int64_t frequency_hz = [] {
    LARGE_INTEGER freq{};
    if (::QueryPerformanceFrequency(&freq) == 0 || freq.QuadPart <= 0) {
      throw std::runtime_error("QueryPerformanceFrequency failed");
    }
    return static_cast<std::int64_t>(freq.QuadPart);
  }();
  return frequency_hz;
}

SOCKET ToSocket(int fd) noexcept {
  return static_cast<SOCKET>(static_cast<std::uintptr_t>(fd));
}

}  // namespace

Win32Poller::Win32Poller() {
  if (!EnsureWinsock()) {
    throw std::system_error(::WSAGetLastError(), std::system_category(),
                            "WSAStartup");
  }
  wake_event_ = ::CreateEventW(nullptr, FALSE, FALSE, nullptr);
  if (wake_event_ == nullptr) {
    throw std::system_error(static_cast<int>(::GetLastError()),
                            std::system_category(), "CreateEventW");
  }
  timer_handle_ = ::CreateWaitableTimerExW(
      nullptr, nullptr, kHighResManualResetTimerFlags, TIMER_ALL_ACCESS);
  if (timer_handle_ == nullptr) {
    timer_handle_ = ::CreateWaitableTimerW(nullptr, TRUE, nullptr);
  }
  if (timer_handle_ == nullptr) {
    const int error = static_cast<int>(::GetLastError());
    ::CloseHandle(wake_event_);
    wake_event_ = nullptr;
    throw std::system_error(error, std::system_category(),
                            "CreateWaitableTimerExW");
  }
}

Win32Poller::~Win32Poller() { close_handles(); }

void Win32Poller::close_handles() noexcept {
  for (int i = 0; i < watched_count_; ++i) {
    if (watched_[i].fd >= 0) {
      ::WSAEventSelect(ToSocket(watched_[i].fd), nullptr, 0);
    }
    if (watched_[i].event != nullptr) {
      ::WSACloseEvent(static_cast<WSAEVENT>(watched_[i].event));
    }
    watched_[i] = {};
  }
  watched_count_ = 0;
  if (timer_handle_ != nullptr) {
    ::CloseHandle(timer_handle_);
    timer_handle_ = nullptr;
  }
  if (wake_event_ != nullptr) {
    ::CloseHandle(wake_event_);
    wake_event_ = nullptr;
  }
}

Win32Poller::Win32Poller(Win32Poller&& other) noexcept
    : wake_event_(std::exchange(other.wake_event_, nullptr)),
      timer_handle_(std::exchange(other.timer_handle_, nullptr)),
      pending_wake_(std::exchange(other.pending_wake_, false)),
      watched_count_(std::exchange(other.watched_count_, 0)),
      readable_count_(std::exchange(other.readable_count_, 0)) {
  for (int i = 0; i < watched_count_; ++i) {
    watched_[i] = std::exchange(other.watched_[i], WatchedSocket{});
  }
  for (int i = 0; i < readable_count_; ++i) {
    readable_[i] = other.readable_[i];
  }
}

Win32Poller& Win32Poller::operator=(Win32Poller&& other) noexcept {
  if (this != &other) {
    close_handles();
    wake_event_ = std::exchange(other.wake_event_, nullptr);
    timer_handle_ = std::exchange(other.timer_handle_, nullptr);
    pending_wake_ = std::exchange(other.pending_wake_, false);
    watched_count_ = std::exchange(other.watched_count_, 0);
    readable_count_ = std::exchange(other.readable_count_, 0);
    for (int i = 0; i < watched_count_; ++i) {
      watched_[i] = std::exchange(other.watched_[i], WatchedSocket{});
    }
    for (int i = 0; i < readable_count_; ++i) {
      readable_[i] = other.readable_[i];
    }
  }
  return *this;
}

MonotonicTime Win32Poller::now() {
  LARGE_INTEGER counter{};
  ::QueryPerformanceCounter(&counter);
  const std::int64_t ticks = static_cast<std::int64_t>(counter.QuadPart);
  const std::int64_t freq_hz = QueryQpcFrequencyHz();
  // Split into whole seconds and remainder so ticks * kNsPerS cannot overflow
  // int64_t over long uptimes.
  const std::int64_t whole_s = ticks / freq_hz;
  const std::int64_t rem_ticks = ticks % freq_hz;
  return MonotonicTime::from_nanos(whole_s * kNsPerS +
                                   (rem_ticks * kNsPerS) / freq_hz);
}

void Win32Poller::wake() {
  if (wake_event_ == nullptr || ::SetEvent(wake_event_) == 0) {
    throw std::system_error(static_cast<int>(::GetLastError()),
                            std::system_category(), "SetEvent wake");
  }
}

void Win32Poller::add_fd(int fd) {
  if (fd < 0) {
    throw std::system_error(EBADF, std::generic_category(), "add_fd invalid");
  }
  for (int i = 0; i < watched_count_; ++i) {
    if (watched_[i].fd == fd) return;
  }
  if (watched_count_ >= kMaxEvents) {
    throw std::system_error(ENOBUFS, std::generic_category(),
                            "Win32Poller watched limit reached");
  }
  WSAEVENT event = ::WSACreateEvent();
  if (event == WSA_INVALID_EVENT) {
    throw std::system_error(::WSAGetLastError(), std::system_category(),
                            "WSACreateEvent");
  }
  if (::WSAEventSelect(ToSocket(fd), event, FD_READ | FD_CLOSE) != 0) {
    const int error = ::WSAGetLastError();
    ::WSACloseEvent(event);
    throw std::system_error(error, std::system_category(), "WSAEventSelect");
  }
  watched_[watched_count_++] = WatchedSocket{.fd = fd, .event = event};
}

void Win32Poller::remove_fd(int fd) {
  for (int i = 0; i < watched_count_; ++i) {
    if (watched_[i].fd != fd) continue;
    ::WSAEventSelect(ToSocket(fd), nullptr, 0);
    if (watched_[i].event != nullptr) {
      ::WSACloseEvent(static_cast<WSAEVENT>(watched_[i].event));
    }
    for (int j = i + 1; j < watched_count_; ++j) {
      watched_[j - 1] = watched_[j];
    }
    watched_[--watched_count_] = {};
    return;
  }
}

bool Win32Poller::reported_readable(int fd) const noexcept {
  return std::find(readable_, readable_ + readable_count_, fd) !=
         readable_ + readable_count_;
}

int Win32Poller::poll_readable_now() noexcept {
  readable_count_ = 0;
  if (watched_count_ == 0) return 0;
  WSAPOLLFD pfds[kMaxEvents]{};
  for (int i = 0; i < watched_count_; ++i) {
    pfds[i].fd = ToSocket(watched_[i].fd);
    pfds[i].events = POLLRDNORM;
    pfds[i].revents = 0;
  }
  const int ready =
      ::WSAPoll(pfds, static_cast<ULONG>(watched_count_), /*timeout=*/0);
  if (ready <= 0) return 0;
  for (int i = 0; i < watched_count_; ++i) {
    if ((pfds[i].revents & (POLLRDNORM | POLLHUP | POLLERR)) != 0) {
      readable_[readable_count_++] = watched_[i].fd;
    }
  }
  return readable_count_;
}

bool Win32Poller::consume_wake_event() noexcept {
  return wake_event_ != nullptr &&
         ::WaitForSingleObject(wake_event_, 0) == WAIT_OBJECT_0;
}

Win32Poller::WakeReason Win32Poller::wait_until(MonotonicTime deadline) {
  readable_count_ = 0;

  if (pending_wake_) {
    pending_wake_ = false;
    if (poll_readable_now() > 0) {
      pending_wake_ = true;
      return WakeReason::READABLE;
    }
    // Collapse any concurrent wake() into this deferred WOKEN wakeup.
    static_cast<void>(consume_wake_event());
    return WakeReason::WOKEN;
  }

  const bool finite = deadline != MonotonicTime::max();
  if (!finite) {
    ::CancelWaitableTimer(timer_handle_);
  }

  for (;;) {
    // Reset socket events BEFORE checking WSAPoll(..., 0): any packet arriving
    // before or during the check is caught by WSAPoll (level-triggered), and
    // any packet arriving afterwards triggers the socket's WSAEVENT.
    for (int i = 0; i < watched_count_; ++i) {
      ::WSAResetEvent(static_cast<WSAEVENT>(watched_[i].event));
    }
    if (poll_readable_now() > 0) {
      if (consume_wake_event()) pending_wake_ = true;
      return WakeReason::READABLE;
    }
    if (consume_wake_event()) {
      return WakeReason::WOKEN;
    }

    if (finite) {
      const MonotonicTime current = now();
      if (current >= deadline) {
        return WakeReason::DEADLINE;
      }
      const std::int64_t left_ns = (deadline - current).count();
      // Round up to 100 ns units so the timer does not fire early; negative
      // value means relative due time.
      const std::int64_t ticks_100ns =
          std::max<std::int64_t>(1, (left_ns + kNsPer100Ns - 1) / kNsPer100Ns);
      LARGE_INTEGER due{};
      due.QuadPart = -ticks_100ns;
      if (::SetWaitableTimer(timer_handle_, &due, 0, nullptr, nullptr, FALSE) ==
          0) {
        throw std::system_error(static_cast<int>(::GetLastError()),
                                std::system_category(), "SetWaitableTimer");
      }
    }

    HANDLE handles[kMaxEvents + 2]{};
    DWORD handle_count = 0;
    handles[handle_count++] = wake_event_;
    if (finite) {
      handles[handle_count++] = timer_handle_;
    }
    for (int i = 0; i < watched_count_; ++i) {
      handles[handle_count++] = watched_[i].event;
    }

    const DWORD result =
        ::WaitForMultipleObjects(handle_count, handles, FALSE, INFINITE);
    if (result == WAIT_FAILED) {
      throw std::system_error(static_cast<int>(::GetLastError()),
                              std::system_category(), "WaitForMultipleObjects");
    }

    const bool woken = (result == WAIT_OBJECT_0) || consume_wake_event();
    if (poll_readable_now() > 0) {
      if (woken) pending_wake_ = true;
      return WakeReason::READABLE;
    }
    if (woken) {
      return WakeReason::WOKEN;
    }
    // Timer fired or spurious socket event: never report DEADLINE early.
    if (finite && now() >= deadline) {
      return WakeReason::DEADLINE;
    }
  }
}

}  // namespace talos::event
