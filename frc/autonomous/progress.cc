#include "frc/autonomous/progress.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#if defined(__APPLE__)
#include <sys/sysctl.h>

#include <cstring>
#endif

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>

namespace frc::autonomous {
namespace {

constexpr std::uint64_t kFnv1a64Prime = 1099511628211ULL;
constexpr int kTopNibbleShiftBits = 60;
constexpr int kNibbleBits = 4;
constexpr std::uint64_t kNibbleMask = 0xfu;
constexpr mode_t kProgressShmMode = S_IRUSR | S_IWUSR;

#if defined(__APPLE__)
constexpr std::size_t kBootUuidBufferBytes = 64;
#endif

}  // namespace

std::uint64_t Fnv1a64(std::span<const std::byte> data,
                      std::uint64_t seed) noexcept {
  std::uint64_t hash = seed;
  for (const std::byte byte : data) {
    hash ^= static_cast<unsigned char>(byte);
    hash *= kFnv1a64Prime;
  }
  return hash;
}

std::string ProgressShmName(std::string_view object, std::string_view ns) {
  if (object.starts_with("/~")) return std::string{object};
  std::string_view stripped = object;
  while (stripped.starts_with('/')) {
    stripped.remove_prefix(1);
  }
  std::string result;
  result.reserve(stripped.size() + 1);
  result.push_back('/');
  for (const char c : stripped) {
    result.push_back(c == '/' ? '.' : c);
  }
  if (!ns.empty()) {
    std::uint64_t hash = kFnv1a64OffsetBasis;
    hash = Fnv1a64(std::as_bytes(std::span<const char>{ns}), hash);
    constexpr std::byte kSeparator{0};
    hash = Fnv1a64(std::span<const std::byte, 1>{&kSeparator, 1}, hash);
    hash = Fnv1a64(std::as_bytes(std::span<const char>{result}), hash);
    constexpr char kHex[] = "0123456789abcdef";
    result.assign("/~");
    for (int shift = kTopNibbleShiftBits; shift >= 0; shift -= kNibbleBits) {
      result.push_back(kHex[(hash >> shift) & kNibbleMask]);
    }
  }
  return result;
}

std::string ProgressShmName(std::string_view object) {
  static const std::string kNamespace = [] {
    if (const char* value = std::getenv("TALOS_SHM_NAMESPACE")) {
      return std::string{value};
    }
    if (const char* value = std::getenv("TEST_TMPDIR")) {
      return std::string{value};
    }
    return std::string{};
  }();
  return ProgressShmName(object, kNamespace);
}

std::uint64_t BootId() {
  std::string id;
#if defined(__APPLE__)
  // Per-boot UUID rather than kern.boottime, which moves on NTP clock steps.
  char uuid[kBootUuidBufferBytes] = {};
  std::size_t size = sizeof(uuid) - 1;
  if (::sysctlbyname("kern.bootsessionuuid", uuid, &size, nullptr, 0) == 0) {
    id.assign(uuid, ::strnlen(uuid, sizeof(uuid)));
  }
#else
  std::ifstream file{"/proc/sys/kernel/random/boot_id"};
  std::getline(file, id);
#endif
  if (id.empty()) {
    throw std::runtime_error("autonomous: no boot id");
  }
  const std::uint64_t hash =
      Fnv1a64(std::as_bytes(std::span<const char>{id}), kFnv1a64OffsetBasis);
  return hash | 1ULL;
}

bool UnlinkProgressShm(std::string_view object_name) {
  const std::string name = ProgressShmName(object_name);
  return ::shm_unlink(name.c_str()) == 0;
}

namespace detail {

MappedProgressShm OpenProgressShm(std::string_view object_name,
                                  std::size_t size_bytes) {
  if (size_bytes == 0 || size_bytes > static_cast<std::size_t>(
                                          std::numeric_limits<off_t>::max())) {
    throw std::invalid_argument("autonomous: invalid progress shm size");
  }
  const std::string name = ProgressShmName(object_name);
  int fd = ::shm_open(name.c_str(), O_RDWR | O_CREAT, kProgressShmMode);
  if (fd < 0) {
    throw std::runtime_error("autonomous: open progress failed");
  }
  struct stat status {};
  if (::fstat(fd, &status) != 0) {
    ::close(fd);
    throw std::runtime_error("autonomous: stat progress failed");
  }
  bool damaged = false;
  // macOS rounds shared-memory objects up to a page and only sizes them once,
  // so only a strictly smaller non-empty object indicates an incompatible
  // layout; replace it and report damage.
  if (status.st_size != 0 && status.st_size < static_cast<off_t>(size_bytes)) {
    ::close(fd);
    ::shm_unlink(name.c_str());
    fd = ::shm_open(name.c_str(), O_RDWR | O_CREAT, kProgressShmMode);
    if (fd < 0) {
      throw std::runtime_error("autonomous: open progress failed");
    }
    status.st_size = 0;
    damaged = true;
  }
  if (status.st_size == 0 &&
      ::ftruncate(fd, static_cast<off_t>(size_bytes)) != 0) {
    ::close(fd);
    throw std::runtime_error("autonomous: size progress failed");
  }
  void* memory =
      ::mmap(nullptr, size_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  ::close(fd);
  if (memory == MAP_FAILED) {
    throw std::runtime_error("autonomous: map progress failed");
  }
  return MappedProgressShm{
      .memory = memory,
      .size_bytes = size_bytes,
      .size_damaged = damaged,
  };
}

void CloseProgressShm(void* memory, std::size_t size_bytes) noexcept {
  if (memory != nullptr && size_bytes > 0) {
    ::munmap(memory, size_bytes);
  }
}

bool IsAllZero(std::span<const std::byte> data) noexcept {
  return std::all_of(data.begin(), data.end(),
                     [](std::byte b) { return b == std::byte{0}; });
}

}  // namespace detail

}  // namespace frc::autonomous
