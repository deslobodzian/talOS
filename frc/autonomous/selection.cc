#include "frc/autonomous/selection.h"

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

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <type_traits>

namespace frc::autonomous {
namespace {

#if !defined(_WIN32)
constexpr mode_t kSelectionFileMode = S_IRUSR | S_IWUSR;
#endif
constexpr std::size_t kRecordReservedBytes = 6;
constexpr std::size_t kRecordBytes = 16;
constexpr std::size_t kRecordIndexOffsetBytes = 8;
constexpr std::size_t kRecordInverseOffsetBytes = 9;

constexpr std::uint8_t BitwiseInverse(std::uint8_t value) noexcept {
  return static_cast<std::uint8_t>(~static_cast<unsigned>(value));
}

}  // namespace

struct Selection::Record {
  std::uint64_t signature;
  std::uint8_t index;
  std::uint8_t inverse;
  std::array<std::uint8_t, kRecordReservedBytes> reserved;
};

Selection::Selection(const std::optional<std::filesystem::path>& session,
                     std::uint64_t signature, std::size_t count,
                     std::uint8_t fallback)
    : value_{fallback} {
  static_assert(sizeof(Record) == kRecordBytes);
  static_assert(offsetof(Record, signature) == 0);
  static_assert(offsetof(Record, index) == kRecordIndexOffsetBytes);
  static_assert(offsetof(Record, inverse) == kRecordInverseOffsetBytes);
  static_assert(std::is_trivially_copyable_v<Record>);
  if (!session) return;
  const auto path = *session / kSelectionFilename;
#if defined(_WIN32)
  const DWORD share = FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE;
  HANDLE file = ::CreateFileW(path.c_str(), GENERIC_READ | GENERIC_WRITE, share,
                              nullptr, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL,
                              nullptr);
  if (file == INVALID_HANDLE_VALUE) {
    throw std::runtime_error("autonomous: open selection failed");
  }
  LARGE_INTEGER target{};
  target.QuadPart = static_cast<LONGLONG>(sizeof(Record));
  if (::SetFilePointerEx(file, target, nullptr, FILE_BEGIN) == 0 ||
      ::SetEndOfFile(file) == 0) {
    ::CloseHandle(file);
    throw std::runtime_error("autonomous: size selection failed");
  }
  HANDLE mapping =
      ::CreateFileMappingW(file, nullptr, PAGE_READWRITE, 0, 0, nullptr);
  ::CloseHandle(file);
  if (mapping == nullptr) {
    throw std::runtime_error("autonomous: map selection failed");
  }
  void* memory =
      ::MapViewOfFile(mapping, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(Record));
  ::CloseHandle(mapping);
  if (memory == nullptr) {
    throw std::runtime_error("autonomous: map selection failed");
  }
#else
  const int fd = ::open(path.c_str(), O_RDWR | O_CREAT, kSelectionFileMode);
  if (fd < 0) {
    throw std::runtime_error("autonomous: open selection failed");
  }
  if (::ftruncate(fd, static_cast<off_t>(sizeof(Record))) != 0) {
    ::close(fd);
    throw std::runtime_error("autonomous: size selection failed");
  }
  void* memory = ::mmap(nullptr, sizeof(Record), PROT_READ | PROT_WRITE,
                        MAP_SHARED, fd, 0);
  ::close(fd);
  if (memory == MAP_FAILED) {
    throw std::runtime_error("autonomous: map selection failed");
  }
#endif
  record_ = static_cast<Record*>(memory);
  if (record_->signature == signature &&
      static_cast<std::size_t>(record_->index) < count &&
      record_->inverse == BitwiseInverse(record_->index)) {
    value_ = record_->index;
  }
  record_->signature = signature;
  record_->reserved = {};
  set(value_);
}

Selection::~Selection() {
  if (record_ != nullptr) {
#if defined(_WIN32)
    ::UnmapViewOfFile(record_);
#else
    ::munmap(record_, sizeof(Record));
#endif
  }
}

void Selection::set(std::uint8_t index) noexcept {
  value_ = index;
  if (record_ != nullptr) {
    record_->index = index;
    record_->inverse = BitwiseInverse(index);
  }
}

}  // namespace frc::autonomous
