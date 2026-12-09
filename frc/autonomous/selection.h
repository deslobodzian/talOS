#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string_view>

namespace frc::autonomous {

inline constexpr std::string_view kSelectionFilename = "autonomous-selection";

// Session-persistent autonomous routine selector backed by a MAP_SHARED file
// inside the node's session directory. The mapping is opened once at
// construction; get() and set() perform zero heap allocation and zero
// filesystem I/O, while MAP_SHARED retains the selected routine across process
// restarts without waiting on disk writeback.
//
// When `session` is std::nullopt (e.g. unit tests, --describe, --replay), the
// selector operates purely in memory and touches no files.
class Selection {
 public:
  // Opens or creates `<session>/autonomous-selection` when `session` is set.
  // Restores the persisted index only when its 64-bit routine-list signature
  // matches `signature`, its index is strictly less than `count`, and its
  // bitwise-inverse check byte matches; otherwise resets to `fallback`.
  Selection(const std::optional<std::filesystem::path>& session,
            std::uint64_t signature, std::size_t count, std::uint8_t fallback);
  ~Selection();

  Selection(const Selection&) = delete;
  Selection& operator=(const Selection&) = delete;
  Selection(Selection&&) = delete;
  Selection& operator=(Selection&&) = delete;

  bool persisted() const noexcept { return record_ != nullptr; }
  std::uint8_t get() const noexcept { return value_; }
  void set(std::uint8_t index) noexcept;

 private:
  struct Record;

  Record* record_ = nullptr;
  std::uint8_t value_;
};

}  // namespace frc::autonomous
