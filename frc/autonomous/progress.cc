#include "frc/autonomous/progress.h"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#if defined(__APPLE__)
#include <sys/sysctl.h>

#include <cstring>
#endif

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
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
#if !defined(_WIN32)
constexpr mode_t kProgressShmMode = S_IRUSR | S_IWUSR;
#endif

#if defined(__APPLE__)
constexpr std::size_t kBootUuidBufferBytes = 64;
#endif

#if defined(_WIN32)
std::filesystem::path ProgressBackingFile(std::string_view mapped_name) {
  std::string_view stripped = mapped_name;
  while (stripped.starts_with('/')) stripped.remove_prefix(1);
  std::filesystem::path dir;
  if (std::getenv("TALOS_SHM_NAMESPACE") == nullptr) {
    if (const char* test = std::getenv("TEST_TMPDIR");
        test != nullptr && *test != '\0') {
      dir = test;
    }
  }
  if (dir.empty()) {
    dir = std::filesystem::temp_directory_path();
  }
  return dir / ("talos-progress-" + std::string{stripped} + ".shm");
}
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
#if defined(_WIN32)
  // NtQuerySystemInformation(SystemTimeOfDayInformation = 3) starts with
  // LARGE_INTEGER BootTime (100 ns ticks), fixed at OS boot for the session.
  struct SystemTimeOfDayInfo {
    LARGE_INTEGER boot_time;
    std::uint8_t rest[40];
  };
  constexpr ULONG kSystemTimeOfDayInformation = 3;
  using NtQuerySystemInformationFn = LONG(WINAPI*)(ULONG, PVOID, ULONG, PULONG);
  if (HMODULE ntdll = ::GetModuleHandleW(L"ntdll.dll"); ntdll != nullptr) {
    const auto query = reinterpret_cast<NtQuerySystemInformationFn>(
        ::GetProcAddress(ntdll, "NtQuerySystemInformation"));
    if (query != nullptr) {
      SystemTimeOfDayInfo info{};
      if (query(kSystemTimeOfDayInformation, &info, sizeof(info), nullptr) >=
              0 &&
          info.boot_time.QuadPart != 0) {
        const auto boot = static_cast<std::uint64_t>(info.boot_time.QuadPart);
        const std::uint64_t hash = Fnv1a64(
            std::as_bytes(std::span<const std::uint64_t, 1>{&boot, 1}),
            kFnv1a64OffsetBasis);
        return hash | 1ULL;
      }
    }
  }
  throw std::runtime_error("autonomous: no boot id");
#else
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
#endif
}

bool UnlinkProgressShm(std::string_view object_name) {
  const std::string name = ProgressShmName(object_name);
#if defined(_WIN32)
  const auto path = ProgressBackingFile(name);
  return ::DeleteFileW(path.c_str()) != 0;
#else
  return ::shm_unlink(name.c_str()) == 0;
#endif
}

namespace detail {

MappedProgressShm OpenProgressShm(std::string_view object_name,
                                  std::size_t size_bytes) {
#if defined(_WIN32)
  if (size_bytes == 0 ||
      size_bytes > static_cast<std::size_t>(std::numeric_limits<LONGLONG>::max())) {
    throw std::invalid_argument("autonomous: invalid progress shm size");
  }
  const std::string name = ProgressShmName(object_name);
  const auto path = ProgressBackingFile(name);
  const DWORD share = FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE;
  HANDLE file = ::CreateFileW(path.c_str(), GENERIC_READ | GENERIC_WRITE, share,
                              nullptr, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL,
                              nullptr);
  if (file == INVALID_HANDLE_VALUE) {
    throw std::runtime_error("autonomous: open progress failed");
  }
  LARGE_INTEGER current_size{};
  if (::GetFileSizeEx(file, &current_size) == 0) {
    ::CloseHandle(file);
    throw std::runtime_error("autonomous: stat progress failed");
  }
  bool damaged = false;
  if (current_size.QuadPart != 0 &&
      static_cast<std::uint64_t>(current_size.QuadPart) < size_bytes) {
    damaged = true;
    current_size.QuadPart = 0;
  }
  if (current_size.QuadPart == 0) {
    LARGE_INTEGER target{};
    target.QuadPart = static_cast<LONGLONG>(size_bytes);
    if (::SetFilePointerEx(file, target, nullptr, FILE_BEGIN) == 0 ||
        ::SetEndOfFile(file) == 0) {
      ::CloseHandle(file);
      throw std::runtime_error("autonomous: size progress failed");
    }
  }
  HANDLE mapping =
      ::CreateFileMappingW(file, nullptr, PAGE_READWRITE, 0, 0, nullptr);
  ::CloseHandle(file);
  if (mapping == nullptr) {
    throw std::runtime_error("autonomous: map progress failed");
  }
  void* memory = ::MapViewOfFile(mapping, FILE_MAP_ALL_ACCESS, 0, 0, size_bytes);
  ::CloseHandle(mapping);
  if (memory == nullptr) {
    throw std::runtime_error("autonomous: map progress failed");
  }
  return MappedProgressShm{
      .memory = memory,
      .size_bytes = size_bytes,
      .size_damaged = damaged,
  };
#else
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
#endif
}

void CloseProgressShm(void* memory, std::size_t size_bytes) noexcept {
  if (memory != nullptr && size_bytes > 0) {
#if defined(_WIN32)
    ::UnmapViewOfFile(memory);
#else
    ::munmap(memory, size_bytes);
#endif
  }
}

bool IsAllZero(std::span<const std::byte> data) noexcept {
  return std::all_of(data.begin(), data.end(),
                     [](std::byte b) { return b == std::byte{0}; });
}

}  // namespace detail

}  // namespace frc::autonomous
