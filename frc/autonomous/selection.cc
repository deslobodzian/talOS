#include "frc/autonomous/selection.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <type_traits>

namespace frc::autonomous {
namespace {

constexpr mode_t kSelectionFileMode = S_IRUSR | S_IWUSR;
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
    ::munmap(record_, sizeof(Record));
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
