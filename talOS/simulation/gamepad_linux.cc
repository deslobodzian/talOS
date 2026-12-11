#include <fcntl.h>
#include <linux/joystick.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>

#include "talOS/simulation/gamepad.h"

namespace talos::simulation {
namespace {

static_assert(JS_EVENT_BUTTON == kJsEventButton);
static_assert(JS_EVENT_AXIS == kJsEventAxis);
static_assert(JS_EVENT_INIT == kJsEventInit);
static_assert(sizeof(js_event) == kLinuxJsEventBytes);

constexpr const char* kAutoDevicePrefix = "/dev/input/js";
constexpr const char* kFallbackDeviceName = "Linux Gamepad";

void CopyName(char (&dst)[driver_station::kMaxNameLength], const char* src) {
  std::memset(dst, 0, sizeof(dst));
  if (src == nullptr || src[0] == '\0') src = kFallbackDeviceName;
  const std::size_t len = std::min(std::strlen(src), sizeof(dst) - 1);
  std::memcpy(dst, src, len);
  dst[len] = '\0';
}

}  // namespace

GamepadReader::GamepadReader(GamepadConfig config)
    : config_{std::move(config)} {}

GamepadReader::~GamepadReader() {
  for (std::size_t port = 0; port < slots_.size(); ++port) {
    CloseSlot(port, /*log_disconnect=*/false);
  }
}

void GamepadReader::CloseSlot(std::size_t port, bool log_disconnect) noexcept {
  if (port >= slots_.size()) return;
  auto& s = slots_[port];
  if (s.fd >= 0) {
    ::close(s.fd);
    s.fd = -1;
    if (log_disconnect) {
      std::fprintf(stderr, "sim_gateway: gamepad port %zu disconnected\n",
                   port);
    }
  }
  s.data = {};
  s.partial = {};
  s.partial_len = 0;
}

void GamepadReader::TryOpenSlot(std::size_t port,
                                const std::string& path) noexcept {
  if (port >= slots_.size() || slots_[port].fd >= 0 || path.empty()) return;
  int fd = -1;
  do {
    fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC | O_NOCTTY);
  } while (fd < 0 && errno == EINTR);
  if (fd < 0) return;

  struct stat st {};
  if (::fstat(fd, &st) != 0 || S_ISDIR(st.st_mode)) {
    ::close(fd);
    return;
  }

  auto& s = slots_[port];
  s.fd = fd;
  s.data = {};
  s.data.connected = true;
  s.partial = {};
  s.partial_len = 0;

  // Query optional kernel joystick metadata; FIFOs/regular files in tests
  // return ENOTTY and simply keep default name and event-derived counts.
  std::array<char, driver_station::kMaxNameLength> name_buf{};
  if (::ioctl(fd, JSIOCGNAME(name_buf.size()), name_buf.data()) >= 0) {
    name_buf.back() = '\0';
    CopyName(s.data.name, name_buf.data());
  } else {
    CopyName(s.data.name, path.c_str());
  }
  uint8_t axes = 0;
  if (::ioctl(fd, JSIOCGAXES, &axes) >= 0) {
    s.data.axis_count = std::min<uint8_t>(axes, driver_station::kMaxAxes);
  }
  uint8_t buttons = 0;
  if (::ioctl(fd, JSIOCGBUTTONS, &buttons) >= 0) {
    s.data.button_count =
        std::min<uint8_t>(buttons, driver_station::kMaxButtons);
  }
  std::fprintf(stderr, "sim_gateway: gamepad port %zu connected (%s: %s)\n",
               port, path.c_str(), s.data.name);
}

void GamepadReader::ProbeDisconnectedSlots(uint64_t now_us) noexcept {
  if (config_.mode == GamepadMode::kNone) return;
  if (probed_once_ && (now_us < last_probe_us_ ||
                       (now_us - last_probe_us_) < kGamepadProbePeriodUs)) {
    return;
  }
  probed_once_ = true;
  last_probe_us_ = now_us;

  if (config_.mode == GamepadMode::kDevicePath) {
    TryOpenSlot(0, config_.device_path);
    return;
  }
  for (std::size_t port = 0; port < kAutoGamepadSlots; ++port) {
    if (slots_[port].fd < 0) {
      TryOpenSlot(port, std::string{kAutoDevicePrefix} + std::to_string(port));
    }
  }
}

void GamepadReader::DrainSlot(std::size_t port) noexcept {
  auto& s = slots_[port];
  if (s.fd < 0) return;

  for (std::size_t events = 0; events < kMaxGamepadEventsPerTick; ++events) {
    const std::size_t needed = kLinuxJsEventBytes - s.partial_len;
    const ssize_t got = ::read(s.fd, s.partial.data() + s.partial_len, needed);
    if (got > 0) {
      s.partial_len += static_cast<std::size_t>(got);
      if (s.partial_len < kLinuxJsEventBytes) {
        continue;
      }
      js_event ev{};
      std::memcpy(&ev, s.partial.data(), sizeof(ev));
      s.partial_len = 0;
      ApplyLinuxJsEvent(ev.type, ev.number, ev.value, s.data);
      continue;
    }
    if (got == 0) {
      CloseSlot(port, /*log_disconnect=*/true);
      return;
    }
    const int err = errno;
    if (err == EINTR) continue;
    if (err == EAGAIN || err == EWOULDBLOCK) return;
    // ENODEV, EIO, EISDIR, EBADF, etc.: close and mark slot disconnected.
    CloseSlot(port, /*log_disconnect=*/true);
    return;
  }
}

void GamepadReader::Poll(uint64_t now_us) noexcept {
  if (config_.mode == GamepadMode::kNone) return;
  ProbeDisconnectedSlots(now_us);
  const std::size_t limit =
      config_.mode == GamepadMode::kAuto ? kAutoGamepadSlots : std::size_t{1};
  for (std::size_t port = 0; port < limit; ++port) {
    if (slots_[port].fd >= 0) {
      DrainSlot(port);
    }
  }
}

uint8_t GamepadReader::ApplyTo(
    std::array<driver_station::JoystickData, driver_station::kMaxJoysticks>&
        joysticks) const noexcept {
  uint8_t mask = 0;
  for (std::size_t port = 0; port < slots_.size(); ++port) {
    if (slots_[port].fd >= 0 && slots_[port].data.connected) {
      joysticks[port] = slots_[port].data;
      mask |= static_cast<uint8_t>(uint8_t{1} << port);
    }
  }
  return mask;
}

uint8_t GamepadReader::connected_mask() const noexcept {
  uint8_t mask = 0;
  for (std::size_t port = 0; port < slots_.size(); ++port) {
    if (slots_[port].fd >= 0 && slots_[port].data.connected) {
      mask |= static_cast<uint8_t>(uint8_t{1} << port);
    }
  }
  return mask;
}

const driver_station::JoystickData& GamepadReader::slot(
    std::size_t port) const noexcept {
  static const driver_station::JoystickData kEmpty{};
  if (port >= slots_.size()) return kEmpty;
  return slots_[port].data;
}

}  // namespace talos::simulation
