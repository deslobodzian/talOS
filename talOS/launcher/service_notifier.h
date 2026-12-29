#pragma once

#ifndef _WIN32
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#endif

#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <optional>
#include <string_view>

namespace talos::launcher {

// A nonblocking sd_notify transport: a failed or full socket must never stall
// supervision. Only the supervision thread sends watchdog notifications.
// On Windows (no systemd sd_notify), this is a silent no-op.
class ServiceNotifier {
 public:
  ServiceNotifier() {
#ifndef _WIN32
    // systemd sets WATCHDOG_USEC with WatchdogSec=; without a socket to send
    // WATCHDOG=1 on it goes unused.
    const char* watchdog = std::getenv("WATCHDOG_USEC");
    if (watchdog != nullptr) {
      const std::string_view text{watchdog};
      uint64_t usec = 0;
      const auto* const end = text.data() + text.size();
      const auto [ptr, ec] = std::from_chars(text.data(), end, usec);
      if (!text.empty() && ec == std::errc{} && ptr == end && usec >= 2 &&
          usec <= static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) {
        watchdog_ = std::chrono::microseconds{static_cast<int64_t>(usec)};
      }
    }
    const char* path = std::getenv("NOTIFY_SOCKET");
    if (path == nullptr || path[0] == '\0') return;
    const std::size_t size = std::strlen(path);
    if (size >= sizeof(address_.sun_path) || (path[0] != '/' && path[0] != '@'))
      return;
    address_.sun_family = AF_UNIX;
    std::memcpy(address_.sun_path, path, size + 1);
    length_ =
        static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + size + 1);
    if (path[0] == '@') {
      address_.sun_path[0] = '\0';
      --length_;  // Abstract names have no terminating NUL.
    }
    fd_ = ::socket(AF_UNIX, SOCK_DGRAM, 0);
    if (fd_ >= 0 && (::fcntl(fd_, F_SETFD, FD_CLOEXEC) < 0 ||
                     ::fcntl(fd_, F_SETFL, O_NONBLOCK) < 0)) {
      ::close(fd_);
      fd_ = -1;
    }
#endif
  }

  ~ServiceNotifier() {
#ifndef _WIN32
    if (fd_ >= 0) ::close(fd_);
#endif
  }
  ServiceNotifier(const ServiceNotifier&) = delete;
  ServiceNotifier& operator=(const ServiceNotifier&) = delete;

  // How often WATCHDOG=1 must go out at least: half the service's
  // WATCHDOG_USEC, as systemd advises (sd_watchdog_enabled), so a
  // notification sent late still lands inside it; nullopt without a
  // watchdog or a socket.
  std::optional<std::chrono::microseconds> watchdog_interval() const {
    if (fd_ < 0 || !watchdog_) return std::nullopt;
    const auto half = *watchdog_ / 2;
    if (half < std::chrono::microseconds{1}) return std::nullopt;
    return half;
  }

  // Earliest steady_clock deadline at least `interval` after `now`, saturating
  // to time_point::max() instead of overflowing nanoseconds when WATCHDOG_USEC
  // is near INT64_MAX.
  static std::chrono::steady_clock::time_point NextDeadline(
      std::chrono::steady_clock::time_point now,
      std::chrono::microseconds interval) {
    if (interval <= std::chrono::microseconds::zero()) return now;
    constexpr auto kMaxUs =
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::duration::max());
    if (interval >= kMaxUs) return std::chrono::steady_clock::time_point::max();
    const auto delta =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            interval);
    if (now > std::chrono::steady_clock::time_point::max() - delta) {
      return std::chrono::steady_clock::time_point::max();
    }
    return now + delta;
  }

  void Send(std::string_view message) const {
#ifdef _WIN32
    (void)message;
#else
    if (fd_ < 0) return;
    (void)::sendto(fd_, message.data(), message.size(), 0,
                   reinterpret_cast<const sockaddr*>(&address_), length_);
#endif
  }

 private:
  int fd_{-1};
  std::optional<std::chrono::microseconds> watchdog_;
#ifndef _WIN32
  sockaddr_un address_{};
  socklen_t length_{0};
#endif
};

}  // namespace talos::launcher
