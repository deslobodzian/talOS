#pragma once

// Internal HTTP/filesystem/formatting utilities for `//studio/auto:auto_api`.

#include <unistd.h>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"

namespace studio::auto_builder::internal {

// RAII wrapper for a POSIX file descriptor.
struct ScopedFd {
  int fd = -1;
  explicit ScopedFd(int f = -1) noexcept : fd(f) {}
  ~ScopedFd() { reset(); }
  ScopedFd(const ScopedFd&) = delete;
  ScopedFd& operator=(const ScopedFd&) = delete;
  ScopedFd(ScopedFd&& other) noexcept : fd(other.release()) {}
  ScopedFd& operator=(ScopedFd&& other) noexcept {
    if (this != &other) reset(other.release());
    return *this;
  }
  void reset(int next = -1) noexcept {
    if (fd >= 0) ::close(fd);
    fd = next;
  }
  int release() noexcept {
    const int out = fd;
    fd = -1;
    return out;
  }
};

Response JsonResponse(int status, const nlohmann::json& payload);
Response PlainResponse(int status, std::string message);

std::string ReadWholeFile(const std::filesystem::path& path);

// Reads a regular file with `O_NOFOLLOW`, rejecting symlinks, non-regular
// files, and payloads exceeding `max_bytes`. Returns std::nullopt and sets
// `out_error` on failure.
std::optional<std::string> ReadRegularFileBounded(
    const std::filesystem::path& path, std::size_t max_bytes,
    std::string& out_error);

std::string TrimCopy(std::string_view sv);
std::vector<std::string> SplitLines(std::string_view text);
std::string FormatFixed(double value, int precision);
std::string EscapeTomlString(std::string_view text);

std::string UrlDecode(std::string_view raw);
std::optional<std::string> QueryParam(std::string_view query,
                                      std::string_view key);

// Returns true iff every component of `candidate_abs` under `canonical_root`
// stays inside `canonical_root` with no escaping or intermediate symlinks.
bool PathStaysInsideDir(const std::filesystem::path& canonical_root,
                        const std::filesystem::path& candidate_abs);

struct AtomicWriteResult {
  bool ok = false;
  int http_status = 500;
  std::string code;
  std::string error;
};

// Atomically writes `content` to `abs_target` via temp file (`O_NOFOLLOW` +
// `O_EXCL`) + full write + `fsync` + `rename` (or `link` when
// `refuse_overwrite` is true so an existing destination returns 409 conflict
// without TOCTOU races).
AtomicWriteResult WriteFileAtomically(const std::filesystem::path& abs_target,
                                      std::string_view display_path,
                                      std::string_view content,
                                      std::uint64_t& save_seq,
                                      bool refuse_overwrite = false);

}  // namespace studio::auto_builder::internal
