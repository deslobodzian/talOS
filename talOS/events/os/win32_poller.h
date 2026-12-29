#pragma once

#include <cstdint>

#include "talOS/events/time.h"

namespace talos::event {

// Win32 readiness backend for Windows.
//
// Concrete, non-virtual class matching KqueuePoller and EpollPoller so
// poller.h aliases it as `Poller` directly without vtable indirection on the
// control loop's hot path.
//
// Watched fds on Windows are non-blocking Winsock2 SOCKET handles cast to int
// (StopFd(), WakeReceiver::fd(), RuntimeUdpPeer::NativeFd(), UdpLink::fd()).
// Readability is level-triggered via non-blocking WSAPoll checks paired with
// WSAEventSelect handles and a high-resolution Win32 waitable timer inside
// WaitForMultipleObjects.
class Win32Poller {
 public:
  enum class WakeReason { DEADLINE, READABLE, WOKEN };

  // Throws std::system_error if Winsock or the internal Win32 wait handles
  // cannot be created.
  Win32Poller();
  ~Win32Poller();

  Win32Poller(const Win32Poller&) = delete;
  Win32Poller& operator=(const Win32Poller&) = delete;

  Win32Poller(Win32Poller&& other) noexcept;
  Win32Poller& operator=(Win32Poller&& other) noexcept;

  // Blocks until `deadline` (on the timeline returned by now()), until a
  // watched socket becomes readable, or until wake() is called. A deadline of
  // MonotonicTime::max() blocks indefinitely; a deadline already in the past
  // returns DEADLINE immediately without blocking (after reporting any ready
  // socket or pending wake). Never returns DEADLINE before `deadline`.
  WakeReason wait_until(MonotonicTime deadline);

  // Thread-safe. May be called from any thread to break a concurrent or
  // future wait_until(). Multiple calls before the next wait_until() collapse
  // into a single WOKEN wakeup.
  void wake();

  // Watches `fd` (a Winsock2 SOCKET cast to int) for readability. Throws
  // std::system_error on failure.
  void add_fd(int fd);

  // Stops watching `fd`. A no-op if `fd` was not being watched.
  void remove_fd(int fd);

  // Whether the last wait_until() reported `fd` readable.
  bool reported_readable(int fd) const noexcept;

  // Monotonic clock reading (QueryPerformanceCounter) on the same timeline
  // wait_until()'s deadline is measured against.
  static MonotonicTime now();

 private:
  static constexpr int kMaxEvents = 16;

  struct WatchedSocket {
    int fd{-1};
    void* event{nullptr};  // WSAEVENT / HANDLE
  };

  void close_handles() noexcept;
  int poll_readable_now() noexcept;
  bool consume_wake_event() noexcept;

  void* wake_event_{nullptr};    // Auto-reset HANDLE
  void* timer_handle_{nullptr};  // High-resolution manual-reset waitable timer
  bool pending_wake_{false};
  WatchedSocket watched_[kMaxEvents]{};
  int watched_count_{0};
  int readable_[kMaxEvents]{};
  int readable_count_{0};
};

}  // namespace talos::event
